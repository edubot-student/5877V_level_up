/*----------------------------------------------------------------------------*/
/*                                                                            */
/*    Module:       main.cpp                                                  */
/*    Author:       seanp15                                                   */
/*    Created:      11/30/2026, 7:21:59 PM                                    */
/*    Description:  IQ2 project - LemLib for VEX IQ example                   */
/*                                                                            */
/*----------------------------------------------------------------------------*/
#include "vex.h"
#include "lemlib/api.hpp"

using namespace vex;

vex::brain Brain;
vex::controller Controller;
vex::inertial BrainInertial; // the inertial sensor built into the IQ brain

// drivetrain motors - change the ports and reversal to match the robot
vex::motor leftMotor(PORT1, false);
vex::motor rightMotor(PORT6, true);
vex::motor_group leftMotors(leftMotor);
vex::motor_group rightMotors(rightMotor);

// drivetrain settings (inches)
lemlib::Drivetrain driveBase(&leftMotors, &rightMotors,
                              7.5, // track width
                              lemlib::Wheel::TRAVEL_200, // wheel diameter
                              120, // wheel rpm (120 = direct drive)
                              2); // horizontal drift

// no tracking wheels: odometry uses the drive motors and the brain's inertial sensor
lemlib::OdomSensors sensors(nullptr, nullptr, nullptr, nullptr, &BrainInertial);

// lateral PID controller - tune these for the robot
lemlib::ControllerSettings lateralController(10, // kP
                                             0, // kI
                                             3, // kD
                                             3, // anti windup
                                             1, // small error range, in inches
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in inches
                                             500, // large error range timeout, in milliseconds
                                             20); // maximum acceleration (slew)

// angular PID controller - tune these for the robot
lemlib::ControllerSettings angularController(2, // kP
                                             0, // kI
                                             10, // kD
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0); // maximum acceleration (slew)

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

void autonomous() {
    chassis.setPose(0, 0, 0);
    chassis.moveToPoint(0, 24, 4000); // drive 24 inches forward
    chassis.turnToHeading(90, 2000);

    // motion settings are passed with a params struct
    lemlib::MoveToPointParams slow;
    slow.maxSpeed = 60;
    chassis.moveToPoint(12, 24, 4000, slow);
    chassis.waitUntilDone();
}

int main() {
    chassis.setDistanceSensors(&leftWallSensor, &rightWallSensor, field);
    chassis.setKalmanEnabled(true); // set to false to drive on odometry alone
    chassis.calibrate(); // calibrates the inertial sensor, keep the robot still

    // run the autonomous routine when the brain's check button is pressed
    Brain.buttonCheck.pressed(autonomous);

    while (true) {
        // show the robot's position
        lemlib::Pose pose = chassis.getPose();
        Brain.Screen.printAt(2, 20, "X: %d   ", (int)pose.x);
        Brain.Screen.printAt(2, 40, "Y: %d   ", (int)pose.y);
        Brain.Screen.printAt(2, 60, "H: %d   ", (int)pose.theta);

        // arcade drive: left stick drives, right stick turns
        if (!chassis.isInMotion()) {
            int throttle = Controller.AxisA.position() * 127 / 100;
            int turn = Controller.AxisC.position() * 127 / 100;
            chassis.arcade(throttle, turn);
        }

        this_thread::sleep_for(20);
    }
}
