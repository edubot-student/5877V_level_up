// Links main.cpp, which teams edit, to the rest of the program in src/coach.
// Teams do not need to change this file.
#pragma once

#include "vex.h"
#include "lemlib/api.hpp"
#include "coach/version.h"

// ---- provided by main.cpp ----
extern const bool TUNING_MODE;
extern const bool USE_DISTANCE_SENSORS;
void autonomous();
void driverControl();

extern vex::brain Brain;
extern vex::controller Controller;
extern lemlib::Chassis chassis;
extern lemlib::Drivetrain driveBase; // default sizes and horizontal drift
extern lemlib::ControllerSettings lateralController; // default gains, used when the SD card has none
extern lemlib::ControllerSettings angularController;
extern lemlib::DistanceSensor leftWallSensor;
extern lemlib::DistanceSensor rightWallSensor;
extern lemlib::Field field;

// ---- provided by src/coach ----
extern lemlib::ConfigFile config; // gains.txt from the SD card
/** read gains.txt from the SD card and apply it to the chassis */
void loadGains();
/** choose and run the gain tuning tests with the brain buttons. Never returns */
void tuningLoop();
