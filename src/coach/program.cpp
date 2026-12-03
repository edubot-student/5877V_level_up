// Program start-up. Teams do not need to change this file: see main.cpp.
#include "coach/coach.h"

using namespace vex;

lemlib::ConfigFile config;

// read the gains file and apply it. Values missing from the file, or all of them if there is no SD card,
// fall back to the settings in main.cpp
void loadGains() {
    config.load("gains.txt");
    chassis.setLateralSettings(config.getController("lateral", lateralController));
    chassis.setAngularSettings(config.getController("angular", angularController));
    lemlib::setHeadingInterpolation(config.get("heading_interpolation", 1) != 0);
    chassis.setHorizontalDrift(config.get("horizontal_drift", driveBase.horizontalDrift));
}

// run the programming skills routine when the check button is pressed
static void skillsLoop() {
    bool wasCheck = false;
    Brain.Screen.clearScreen();

    while (true) {
        const bool check = Brain.buttonCheck.pressing();
        if (check && !wasCheck) autonomous();
        wasCheck = check;

        // show the robot's position
        lemlib::Pose pose = chassis.getPose();
        Brain.Screen.printAt(2, 20, "X: %d   ", (int)pose.x);
        Brain.Screen.printAt(2, 40, "Y: %d   ", (int)pose.y);
        Brain.Screen.printAt(2, 60, "H: %d   ", (int)pose.theta);
        Brain.Screen.printAt(2, 80, config.isLoaded() ? "SD gains" : "default gains");
        Brain.Screen.printAt(2, 100, "base v" BASE_VERSION);

        // Only drive from the controller while no autonomous motion is running. Motions carry on in the
        // background after autonomous() returns, and driving at the same time makes the two fight over
        // the motors, which shows up as the robot lurching
        if (!chassis.isInMotion()) driverControl();
        this_thread::sleep_for(20);
    }
}

int main() {
    if (USE_DISTANCE_SENSORS) chassis.setDistanceSensors(&leftWallSensor, &rightWallSensor, field);
    chassis.calibrate(); // calibrates the inertial sensor, keep the robot still
    loadGains();

    if (TUNING_MODE) tuningLoop();
    else skillsLoop();
}
