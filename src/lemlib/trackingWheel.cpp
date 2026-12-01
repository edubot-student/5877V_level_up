#include "lemlib/chassis/trackingWheel.hpp"
#include "lemlib/util.hpp"

lemlib::TrackingWheel::TrackingWheel(vex::motor* encoder, float wheelDiameter, float distance, float gearRatio) {
    this->encoder = encoder;
    this->diameter = wheelDiameter;
    this->distance = distance;
    this->gearRatio = gearRatio;
}

lemlib::TrackingWheel::TrackingWheel(vex::motor_group* motors, float wheelDiameter, float distance, float rpm) {
    this->motors = motors;
    this->diameter = wheelDiameter;
    this->distance = distance;
    this->rpm = rpm;
}

void lemlib::TrackingWheel::reset() {
    if (this->encoder != nullptr) this->encoder->resetPosition();
    if (this->motors != nullptr) this->motors->resetPosition();
}

float lemlib::TrackingWheel::getDistanceTraveled() {
    if (this->encoder != nullptr) {
        return (float(this->encoder->position(vex::rotationUnits::rev)) * this->diameter * PI) / this->gearRatio;
    } else if (this->motors != nullptr) {
        return float(this->motors->position(vex::rotationUnits::rev)) * (this->diameter * PI) *
               (this->rpm / IQ_MOTOR_RPM);
    } else {
        return 0;
    }
}

float lemlib::TrackingWheel::getOffset() { return this->distance; }

int lemlib::TrackingWheel::getType() {
    if (this->motors != nullptr) return 1;
    return 0;
}
