/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       seanp15                                                   */
/*    Created:      11/30/2026, 7:21:59 PM                                    */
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
const bool TUNING_MODE = false;

// true: correct the robot's position with the two distance sensors (not used while tuning)
const bool USE_DISTANCE_SENSORS = false;

// ============================================================================
// 2. AUTONOMOUS - the programming skills routine
// ============================================================================
// Positions are in inches, headings in degrees (0 is straight ahead at the start, clockwise is positive)
// and timeouts in milliseconds.

void autonomous() {
    chassis.setPose(0, 0, 0); // starting position, in field coordinates
    chassis.moveToPoint(0, 24, 4000); // drive 24 inches forward
    chassis.turnToHeading(90, 2000);

    // motion settings are passed with a params struct
    lemlib::MoveToPointParams slow;
    slow.maxSpeed = 60;
    chassis.moveToPoint(12, 24, 4000, slow);
    chassis.waitUntilDone();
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

// drivetrain motors - change the ports and reversal to match the robot
vex::motor leftMotor(PORT10, true);
vex::motor rightMotor(PORT12, false);
vex::motor_group leftMotors(leftMotor);
vex::motor_group rightMotors(rightMotor);

// drivetrain settings (inches)
lemlib::Drivetrain driveBase(&leftMotors, &rightMotors,
                              8.5, // track width
                              lemlib::Wheel::TRAVEL_200, // wheel diameter
                              240, // wheel rpm (120 rpm motor geared 1:2 for speed)
                              8); // horizontal drift (grip in curves, higher is faster)

// no tracking wheels: odometry uses the drive motors and the brain's inertial sensor
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &BrainInertial);

// lateral PID controller. These are the defaults: gains.txt on the SD card overrides them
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

// angular PID controller. These are the defaults: gains.txt on the SD card overrides them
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
// change the ports and measure the offsets of each sensor's face from the center of the robot (inches)
vex::distance leftDistance(PORT2);
vex::distance rightDistance(PORT5);
lemlib::DistanceSensor leftWallSensor(&leftDistance, -4, 0, -90); // 4" left of center, facing left
lemlib::DistanceSensor rightWallSensor(&rightDistance, 4, 0, 90); // 4" right of center, facing right

// field walls, in the same coordinates as the robot's pose
// here (0, 0) is the center of a 6ft x 8ft field with the long walls along the y axis
lemlib::Field field(-36, 36, -48, 48);

lemlib::Chassis chassis(driveBase, lateralController, angularController, sensors);
