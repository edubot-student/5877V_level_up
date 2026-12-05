/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       5877V                                                     */
/*    Description:  Everything a team edits for its robot is in this file:    */
/*                    1. MODE            what the program does                */
/*                    2. AUTONOMOUS      the programming skills routine       */
/*                    3. DRIVER CONTROL  how the controller drives the robot  */
/*                    4. ROBOT SETUP     ports, sizes and default gains       */
/*                  The rest of the program is in src/coach and src/lemlib    */
/*                  and does not need to be changed.                          */
/*                                                                            */
/*----------------------------------------------------------------------------*/
#include "coach/coach.h"

using namespace vex;

// ============================================================================
// 1. MODE
// ============================================================================

// true:  run the gain tuning tests (brain up / down picks a test, check runs it)
// false: run autonomous() below when the brain's check button is pressed
// A new robot starts in tuning mode: tune it first (see README.md), then set this to false
const bool TUNING_MODE = false;

// true: correct the robot's position with the two distance sensors (not used while tuning)
const bool USE_DISTANCE_SENSORS = false;

// ============================================================================
// 2. AUTONOMOUS - the programming skills routine
// ============================================================================
// Positions are in inches, headings in degrees (0 is straight ahead at the start, clockwise is positive)
// and timeouts in milliseconds.

void autonomous() {
    chassis.setPose(0, -29, 0); // starting position, in field coordinates
    chassis.moveToPoint(0, -12, 2500);
    chassis.turnToPoint(-12, -6, 1500);
    chassis.turnToPoint(6, -6, 1500);
    chassis.turnToPoint(-12, -6, 1500);
    chassis.moveToPoint(0, 0, 2500);
    chassis.turnToPoint(6, -6, 1500);
    chassis.turnToPoint(8, 4, 1500);
    chassis.turnToPoint(6, 6, 1500);
    chassis.turnToPoint(8, 4, 1500);
}

// ============================================================================
// 3. DRIVER CONTROL
// ============================================================================
// Runs 50 times a second whenever the robot is not running a routine.

void driverControl() {
    // arcade drive: left stick drives, right stick turns
    int throttle = Controller.AxisA.position() * 127 / 100;
    int turn = Controller.AxisC.position() * 127 / 100;
    chassis.arcade(throttle, turn);
}

// ============================================================================
// 4. ROBOT SETUP - change these to match the robot
// ============================================================================

vex::brain Brain;
vex::controller Controller;
vex::inertial BrainInertial; // the inertial sensor built into the IQ brain

// drivetrain motors
// CHANGE: the ports your drive motors are plugged into, and true / false for whether each is reversed.
// Pushing the left stick forward should drive the robot forward: if a side spins backward, flip its true / false
vex::motor leftMotor(PORT10, true);
vex::motor rightMotor(PORT12, false);
vex::motor_group leftMotors(leftMotor);
vex::motor_group rightMotors(rightMotor);

// drivetrain settings (inches)
// CHANGE: measure your robot. Wrong sizes make every distance and turn wrong, and no tuning fixes that
lemlib::Drivetrain driveBase(&leftMotors, &rightMotors,
                              8.5, // track width: distance between the left and right wheels
                              lemlib::Wheel::TRAVEL_200, // wheel: TRAVEL_100, _160, _200 or _250 (mm per turn)
                              240, // wheel rpm: 120 if the motor drives the wheel directly, 240 if geared 1:2 for speed
                              8); // horizontal drift (grip in curves, higher is faster)

// no tracking wheels: odometry uses the drive motors and the brain's inertial sensor
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &BrainInertial);

// lateral (driving) controller. A starting point: tune it for your robot with TUNING_MODE.
// gains.txt on the SD card overrides these values
lemlib::ControllerSettings lateralController(10, // kP
                                             0, // kI
                                             3, // kD
                                             3, // anti windup
                                             0.5, // small error range, in inches
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in inches
                                             500, // large error range timeout, in milliseconds
                                             20, // maximum acceleration (slew)
                                             8); // minimum speed outside the small error range

// angular (turning) controller. A starting point: tune it for your robot with TUNING_MODE.
// gains.txt on the SD card overrides these values
lemlib::ControllerSettings angularController(1, // kP
                                             0, // kI
                                             6, // kD
                                             3, // anti windup
                                             2, // small error range, in degrees
                                             200, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0, // maximum acceleration (slew)
                                             8); // minimum speed outside the small error range

// distance sensors on the left and right sides of the robot, used to correct odometry off the field walls
// Only used when USE_DISTANCE_SENSORS is true
// CHANGE: the ports, and the position of each sensor's face from the center of the robot (inches)
vex::distance leftDistance(PORT2);
vex::distance rightDistance(PORT5);
lemlib::DistanceSensor leftWallSensor(&leftDistance, -4, 0, -90); // 4" left of center, facing left
lemlib::DistanceSensor rightWallSensor(&rightDistance, 4, 0, 90); // 4" right of center, facing right

// field walls, in the same coordinates as the robot's pose
// here (0, 0) is the center of a 6ft x 8ft field with the long walls along the y axis
lemlib::Field field(-36, 36, -48, 48);

lemlib::Chassis chassis(driveBase, lateralController, angularController, sensors);
