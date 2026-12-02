#pragma once

#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"

namespace lemlib {
void setSensors(lemlib::OdomSensors sensors, lemlib::Drivetrain drivetrain);
Pose getPose(bool radians = false);
void setPose(Pose pose, bool radians = false);
/**
 * Estimate the heading from the drive encoders between inertial sensor readings, which only arrive every
 * ~60 ms on the IQ brain. On by default. Only applies when heading comes from the inertial sensor, and
 * only while turning faster than about 20 degrees per second
 */
void setHeadingInterpolation(bool enable);
bool getHeadingInterpolation();
Pose getSpeed(bool radians = false);
Pose getLocalSpeed(bool radians = false);
Pose estimatePose(float time, bool radians = false);
/** update the pose, called every 10ms by the tracking thread */
void update();
/** start the tracking thread */
void init();
} // namespace lemlib
