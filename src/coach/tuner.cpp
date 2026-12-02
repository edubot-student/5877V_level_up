// Gain tuning tests. Teams do not need to change this file: the gains and test settings
// come from gains.txt on the SD card (see sd/gains.txt).
#include "coach/coach.h"

using namespace vex;

// ---- gain tuning from the SD card -------------------------------------------
// Gains are read from gains.txt on the SD card (see sd/gains.txt) every time a test is selected or run,
// so the file can be edited and the card swapped back in without restarting the program.
//   brain up / down: choose a test       brain check: run it
// Each run alternates direction so the robot ends up back where it started. Results are shown on the
// screen and appended to tunelog.csv on the SD card.

const char* LOG_FILE = "tunelog.csv";

enum Test { TURN, DRIVE, POSE, TEST_COUNT };
const char* testNames[TEST_COUNT] = {"TURN", "DRIVE", "POSE"};

struct Result {
        bool valid;
        int time; // how long the motion took, in ms
        float overshoot; // furthest the robot went past the target (degrees or inches)
        float error; // how far from the target it came to rest (degrees or inches)
        float headingError; // POSE test only, in degrees
};

Result result = {false, 0, 0, 0, 0};
bool returning[TEST_COUNT] = {false, false, false}; // which leg of each test runs next

// format a number with two decimals. The IQ build of printf has no float support
const char* num(float value) {
    static char buffers[8][16];
    static int next = 0;
    char* buffer = buffers[next];
    next = (next + 1) % 8;
    const int hundredths = (int)roundf(fabsf(value) * 100);
    snprintf(buffer, 16, "%s%d.%02d", (value < 0 && hundredths != 0) ? "-" : "", hundredths / 100, hundredths % 100);
    return buffer;
}

void show(Test test, const char* status) {
    const lemlib::ControllerSettings gains = (test == DRIVE) ? chassis.getLateralSettings() : chassis.getAngularSettings();
    Brain.Screen.clearScreen();
    Brain.Screen.setFont(vex::fontType::mono12);
    Brain.Screen.setCursor(1, 1);
    Brain.Screen.print("%s %s", testNames[test], status);
    Brain.Screen.setCursor(2, 1);
    Brain.Screen.print("%s P%s I%s", test == DRIVE ? "lat" : "ang", num(gains.kP), num(gains.kI));
    Brain.Screen.setCursor(3, 1);
    Brain.Screen.print("    D%s", num(gains.kD));
    if (result.valid) {
        Brain.Screen.setCursor(4, 1);
        Brain.Screen.print("time %d ms", result.time);
        Brain.Screen.setCursor(5, 1);
        if (test == POSE) Brain.Screen.print("head err %s", num(result.headingError));
        else Brain.Screen.print("overshoot %s", num(result.overshoot));
        Brain.Screen.setCursor(6, 1);
        Brain.Screen.print("error %s", num(result.error));
    }
    Brain.Screen.setCursor(7, 1);
    Brain.Screen.print(config.isLoaded() ? "SD: gains.txt" : "SD: none, defaults");
}

// wait for the running motion to end while tracking how far the robot goes past its target
// `remaining` returns the distance left to the target, negative once the robot is past it
void measure(float (*remaining)()) {
    const uint32_t start = vex::timer::system();
    result.overshoot = 0;
    do {
        this_thread::sleep_for(10);
        result.overshoot = fmaxf(result.overshoot, -remaining());
    } while (chassis.isInMotion());
    result.time = vex::timer::system() - start;
    this_thread::sleep_for(300); // let the robot come to rest
    result.error = remaining();
    result.valid = true;
}

float target = 0; // target of the running TURN or DRIVE test
lemlib::Pose poseTarget(0, 0, 0);

float turnRemaining() { return (target - chassis.getPose().theta) * lemlib::sgn(target); }
float driveRemaining() { return (target - chassis.getPose().y) * lemlib::sgn(target); }
float poseRemaining() { return chassis.getPose().distance(poseTarget); }

void runTest(Test test) {
    loadGains();
    result.valid = false;
    show(test, "running");
    const int timeout = config.get("timeout", 4000);
    const float maxSpeed = config.get("max_speed", 127);
    const bool back = returning[test];
    returning[test] = !back;

    if (test == TURN) {
        // turn by turn_angle, then back the other way on the next run
        chassis.setPose(0, 0, 0);
        target = config.get("turn_angle", 90) * (back ? -1 : 1);
        lemlib::TurnToHeadingParams params;
        params.maxSpeed = maxSpeed;
        chassis.turnToHeading(target, timeout, params);
        measure(turnRemaining);
    } else if (test == DRIVE) {
        // drive forwards by drive_distance, then backwards on the next run
        chassis.setPose(0, 0, 0);
        target = config.get("drive_distance", 24) * (back ? -1 : 1);
        lemlib::MoveToPointParams params;
        params.maxSpeed = maxSpeed;
        params.forwards = !back;
        chassis.moveToPoint(0, target, timeout, params);
        measure(driveRemaining);
    } else {
        // drive to a pose with both controllers, then reverse back to the start on the next run
        if (!back) chassis.setPose(0, 0, 0);
        poseTarget = back ? lemlib::Pose(0, 0, 0)
                          : lemlib::Pose(config.get("pose_x", 12), config.get("pose_y", 24), config.get("pose_heading", 90));
        lemlib::MoveToPoseParams params;
        params.maxSpeed = maxSpeed;
        params.forwards = !back;
        chassis.moveToPose(poseTarget.x, poseTarget.y, poseTarget.theta, timeout, params);
        measure(poseRemaining);
        result.overshoot = 0;
        result.headingError = lemlib::angleError(poseTarget.theta, chassis.getPose().theta, false);
    }

    // log the run to the SD card
    const lemlib::ControllerSettings gains = (test == DRIVE) ? chassis.getLateralSettings() : chassis.getAngularSettings();
    char line[128];
    snprintf(line, sizeof(line), "%s,kP=%s,kI=%s,kD=%s,time=%d,overshoot=%s,error=%s\n", testNames[test], num(gains.kP),
             num(gains.kI), num(gains.kD), result.time, num(result.overshoot), num(result.error));
    const bool logged = lemlib::appendToFile(LOG_FILE, line);
    show(test, logged ? "logged" : "done");
}

// choose and run the tuning tests with the brain buttons
void tuningLoop() {
    // the tests measure from wherever the robot starts rather than in field coordinates,
    // so they run on odometry alone
    chassis.setKalmanEnabled(false);

    int test = TURN;
    show((Test)test, "ready");
    bool wasUp = false, wasDown = false, wasCheck = false;

    while (true) {
        const bool up = Brain.buttonUp.pressing();
        const bool down = Brain.buttonDown.pressing();
        const bool check = Brain.buttonCheck.pressing();

        if ((up && !wasUp) || (down && !wasDown)) {
            test = (test + (up ? TEST_COUNT - 1 : 1)) % TEST_COUNT;
            result.valid = false;
            loadGains();
            show((Test)test, "ready");
        }
        if (check && !wasCheck) runTest((Test)test);
        wasUp = up;
        wasDown = down;
        wasCheck = check;

        driverControl(); // to put the robot back in place between tests
        this_thread::sleep_for(20);
    }
}
