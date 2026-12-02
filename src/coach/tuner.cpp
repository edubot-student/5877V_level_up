// Gain tuning tests. Teams do not need to change this file: the gains and test settings
// come from gains.txt on the SD card (see sd/gains.txt).
//
//   brain up / down: choose ALL, TURN, DRIVE or POSE       brain check: run it
//   any brain button while a test is running: stop
//
// ALL (the default) runs every test out and back, so the robot ends up where it started. gains.txt is
// read again before every run, so the card can be edited and put back without restarting the program.
// Every run is recorded on the SD card:
//   tunelog.csv  one row per run: the gains used, time taken, overshoot and resting error
//   trace.csv    the robot's position every 20 ms during the run, for plotting the response
// The run numbers in both files match and restart at 1 each time the program starts, where a new
// header row is also written.
#include "coach/coach.h"

using namespace vex;

namespace {
const char* LOG_FILE = "tunelog.csv";
const char* TRACE_FILE = "trace.csv";

enum Test { TURN, DRIVE, POSE, TEST_COUNT };
const char* testNames[TEST_COUNT] = {"TURN", "DRIVE", "POSE"};
const int MENU_COUNT = TEST_COUNT + 1; // ALL, then each test
const int ALL = 0;

struct Result {
        bool valid;
        Test test;
        bool back; // true for the return leg
        bool aborted; // stopped with a brain button
        bool timedOut; // the motion ran out of time instead of settling
        int time; // how long the motion took, in ms
        float overshoot; // furthest the robot went past the target (degrees or inches)
        float error; // how far from the target it came to rest (degrees or inches)
        float headingError; // POSE test only, in degrees
};

// the robot's position during a run, sampled every 20 ms
struct Sample {
        float x, y, heading, remaining;
};
const int SAMPLE_INTERVAL = 20; // ms
const int MAX_SAMPLES = 300; // 6 seconds
Sample samples[MAX_SAMPLES];
int sampleCount = 0;

Result result = {false, TURN, false, false, false, 0, 0, 0, 0};
bool returning[TEST_COUNT] = {false, false, false}; // which leg of each test runs next
int runNumber = 0;
bool headersWritten = false;
bool logged = false; // the last run was saved to the SD card

// format a number with two decimals. The IQ build of printf has no float support
const char* num(float value) {
    static char buffers[24][16];
    static int next = 0;
    char* buffer = buffers[next];
    next = (next + 1) % 24;
    const int hundredths = (int)roundf(fabsf(value) * 100);
    snprintf(buffer, 16, "%s%d.%02d", (value < 0 && hundredths != 0) ? "-" : "", hundredths / 100, hundredths % 100);
    return buffer;
}

const char* outcome(const Result& r) { return r.aborted ? "aborted" : (r.timedOut ? "timeout" : "ok"); }

void sdLine() {
    Brain.Screen.setCursor(7, 1);
    Brain.Screen.print(config.isLoaded() ? "SD: gains.txt" : "SD: none, defaults");
}

// show one test: its gains and, if it has been run, its result
void show(Test test, const char* title, const char* status) {
    const lemlib::ControllerSettings gains = (test == DRIVE) ? chassis.getLateralSettings() : chassis.getAngularSettings();
    Brain.Screen.clearScreen();
    Brain.Screen.setFont(vex::fontType::mono12);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("%s %s", title, status);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("%s P%s I%s", test == DRIVE ? "lat" : "ang", num(gains.kP), num(gains.kI));
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("    D%s", num(gains.kD));
    if (result.valid) {
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("time %d ms %s", result.time, result.timedOut ? "T/O" : "");
        Brain.Screen.setCursor(5, 1);
        if (test == POSE) Brain.Screen.print("head err %s", num(result.headingError));
        else Brain.Screen.print("overshoot %s", num(result.overshoot));
        Brain.Screen.setCursor(6, 1);
        Brain.Screen.print("error %s", num(result.error));
    }
    sdLine();
}

void showAllReady() {
    Brain.Screen.clearScreen();
    Brain.Screen.setFont(vex::fontType::mono12);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("ALL ready");
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("check: run all tests");
    Brain.Screen.setCursor(4, 1);
    Brain.Screen.print("up/down: one test");
    Brain.Screen.setCursor(6, 1);
    Brain.Screen.print("base v" BASE_VERSION);
    sdLine();
}

// write the header rows once per program start. They also mark where a new session begins
void writeHeaders() {
    if (headersWritten) return;
    headersWritten = true;
    lemlib::appendToFile(LOG_FILE, "run,test,leg,result,time_ms,overshoot,error,heading_error,"
                                   "lat_kP,lat_kI,lat_kD,lat_slew,ang_kP,ang_kI,ang_kD,ang_slew,max_speed,horizontal_drift,lat_min_speed,ang_min_speed,heading_interpolation\n");
    lemlib::appendToFile(TRACE_FILE, "run,test,leg,t_ms,x,y,heading,remaining\n");
}

// save the finished run to both files on the SD card
bool saveRun(float maxSpeed) {
    writeHeaders();
    const lemlib::ControllerSettings lat = chassis.getLateralSettings();
    const lemlib::ControllerSettings ang = chassis.getAngularSettings();
    const char* name = testNames[result.test];
    const char* leg = result.back ? "back" : "out";

    static char text[512];
    snprintf(text, sizeof(text), "%d,%s,%s,%s,%d,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%d,%s,%s,%s,%d\n", runNumber, name, leg,
             outcome(result), result.time, num(result.overshoot), num(result.error), num(result.headingError),
             num(lat.kP), num(lat.kI), num(lat.kD), num(lat.slew), num(ang.kP), num(ang.kI), num(ang.kD), num(ang.slew),
             (int)maxSpeed, num(chassis.getHorizontalDrift()), num(lat.minOutput), num(ang.minOutput),
             lemlib::getHeadingInterpolation() ? 1 : 0);
    if (!lemlib::appendToFile(LOG_FILE, text)) return false;

    // write the trace a block of rows at a time, opening the file once per row would be slow
    size_t used = 0;
    for (int i = 0; i < sampleCount; i++) {
        const Sample& s = samples[i];
        used += snprintf(text + used, sizeof(text) - used, "%d,%s,%s,%d,%s,%s,%s,%s\n", runNumber, name, leg,
                         i * SAMPLE_INTERVAL, num(s.x), num(s.y), num(s.heading), num(s.remaining));
        if (used > sizeof(text) - 80 || i == sampleCount - 1) {
            if (!lemlib::appendToFile(TRACE_FILE, text)) return false;
            used = 0;
        }
    }
    return true;
}

bool anyButton() {
    return Brain.buttonUp.pressing() || Brain.buttonDown.pressing() || Brain.buttonCheck.pressing();
}

// wait for the running motion to end while recording the robot's position
// `remaining` returns the distance left to the target, negative once the robot is past it
void measure(float (*remaining)(), int timeout) {
    const uint32_t start = vex::timer::system();
    bool released = false; // the button that started the run has been let go
    bool moving = true;
    uint32_t stopped = 0;
    result.overshoot = 0;
    result.aborted = false;
    sampleCount = 0;

    // keep recording for 300 ms after the motion ends, to see the robot come to rest
    for (int tick = 0; moving || vex::timer::system() - stopped < 300; tick++) {
        this_thread::sleep_for(10);
        const float left = remaining();
        if (moving) result.overshoot = fmaxf(result.overshoot, -left);
        if (tick % (SAMPLE_INTERVAL / 10) == 0 && sampleCount < MAX_SAMPLES) {
            const lemlib::Pose pose = chassis.getPose();
            const Sample sample = {pose.x, pose.y, pose.theta, left};
            samples[sampleCount++] = sample;
        }
        if (!anyButton()) released = true;
        else if (released && moving) {
            chassis.cancelAllMotions();
            result.aborted = true;
        }
        if (moving && !chassis.isInMotion()) {
            moving = false;
            stopped = vex::timer::system();
            result.time = stopped - start;
        }
    }
    result.timedOut = !result.aborted && result.time >= timeout;
    result.error = remaining();
    result.valid = true;
}

float target = 0; // target of the running TURN or DRIVE test
lemlib::Pose poseTarget(0, 0, 0);

float turnRemaining() { return (target - chassis.getPose().theta) * lemlib::sgn(target); }
float driveRemaining() { return (target - chassis.getPose().y) * lemlib::sgn(target); }
float poseRemaining() { return chassis.getPose().distance(poseTarget); }

// run one leg of a test and record it. Returns false if it was stopped with a button
bool runTest(Test test, const char* title) {
    loadGains();
    result.valid = false;
    show(test, title, "running");
    const int timeout = config.get("timeout", 4000);
    const float maxSpeed = config.get("max_speed", 127);
    const bool back = returning[test];
    returning[test] = !back;
    result.test = test;
    result.back = back;
    result.headingError = 0;
    runNumber++;

    if (test == TURN) {
        // turn by turn_angle, then back the other way on the next run
        chassis.setPose(0, 0, 0);
        target = config.get("turn_angle", 90) * (back ? -1 : 1);
        lemlib::TurnToHeadingParams params;
        params.maxSpeed = maxSpeed;
        chassis.turnToHeading(target, timeout, params);
        measure(turnRemaining, timeout);
    } else if (test == DRIVE) {
        // drive forwards by drive_distance, then backwards on the next run
        chassis.setPose(0, 0, 0);
        target = config.get("drive_distance", 24) * (back ? -1 : 1);
        lemlib::MoveToPointParams params;
        params.maxSpeed = maxSpeed;
        params.forwards = !back;
        chassis.moveToPoint(0, target, timeout, params);
        measure(driveRemaining, timeout);
    } else {
        // drive to a pose with both controllers, then reverse back to the start on the next run
        if (!back) chassis.setPose(0, 0, 0);
        poseTarget = back ? lemlib::Pose(0, 0, 0)
                          : lemlib::Pose(config.get("pose_x", 12), config.get("pose_y", 24), config.get("pose_heading", 90));
        lemlib::MoveToPoseParams params;
        params.maxSpeed = maxSpeed;
        params.forwards = !back;
        chassis.moveToPose(poseTarget.x, poseTarget.y, poseTarget.theta, timeout, params);
        measure(poseRemaining, timeout);
        result.overshoot = 0;
        result.headingError = lemlib::angleError(poseTarget.theta, chassis.getPose().theta, false);
    }

    show(test, title, "saving");
    logged = saveRun(maxSpeed);
    show(test, title, result.aborted ? "STOPPED" : (logged ? "logged" : "NO SD LOG"));
    return !result.aborted;
}

// run every test out and back, then list the results
void runAll() {
    const int total = TEST_COUNT * 2;
    Result results[TEST_COUNT * 2];
    int done = 0;
    bool allLogged = true;
    bool completed = true;

    for (int test = 0; test < TEST_COUNT && completed; test++) {
        returning[test] = false; // always start with the outward leg
        for (int leg = 0; leg < 2 && completed; leg++) {
            char title[16];
            snprintf(title, sizeof(title), "ALL %d/%d %s", done + 1, total, testNames[test]);
            completed = runTest((Test)test, title);
            allLogged = allLogged && logged;
            results[done++] = result;
            this_thread::sleep_for(500);
        }
    }

    // one line per run: test, leg, time and resting error
    Brain.Screen.clearScreen();
    Brain.Screen.setFont(vex::fontType::mono12);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("ALL %s %s", completed ? "done" : "STOPPED", allLogged ? "logged" : "NO SD LOG");
    for (int i = 0; i < done; i++) {
        const Result& r = results[i];
        Brain.Screen.setCursor(i + 2, 1);
        Brain.Screen.print("%s%s %d%s e%s", testNames[r.test], r.back ? "<" : ">", r.time, r.timedOut ? "!" : "",
                           num(r.error));
    }
}

void showReady(int menu) {
    result.valid = false;
    loadGains();
    if (menu == ALL) showAllReady();
    else show((Test)(menu - 1), testNames[menu - 1], "ready");
}
} // namespace

// choose and run the tuning tests with the brain buttons
void tuningLoop() {
    // the tests measure from wherever the robot starts rather than in field coordinates,
    // so they run on odometry alone
    chassis.setKalmanEnabled(false);

    int menu = ALL;
    showReady(menu);
    bool wasUp = false, wasDown = false, wasCheck = false;

    while (true) {
        bool up = Brain.buttonUp.pressing();
        bool down = Brain.buttonDown.pressing();
        bool check = Brain.buttonCheck.pressing();

        if ((up && !wasUp) || (down && !wasDown)) {
            menu = (menu + (up ? MENU_COUNT - 1 : 1)) % MENU_COUNT;
            showReady(menu);
        }
        if (check && !wasCheck) {
            if (menu == ALL) runAll();
            else runTest((Test)(menu - 1), testNames[menu - 1]);
            // a button used to stop a run must be let go before it can do anything else
            up = down = check = true;
        }
        wasUp = up;
        wasDown = down;
        wasCheck = check;

        driverControl(); // to put the robot back in place between tests
        this_thread::sleep_for(20);
    }
}
