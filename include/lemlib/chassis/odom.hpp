#pragma once

#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"

namespace lemlib {
void setSensors(lemlib::OdomSensors sensors, lemlib::Drivetrain drivetrain);
Pose getPose(bool radians = false);
void setPose(Pose pose, bool radians = false);
Pose getSpeed(bool radians = false);
Pose getLocalSpeed(bool radians = false);
Pose estimatePose(float time, bool radians = false);
/** update the pose, called every 10ms by the tracking thread */
void update();
/** start the tracking thread */
void init();
} // namespace lemlib
