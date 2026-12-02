#include "lemlib/pid.hpp"
#include "lemlib/util.hpp"

namespace lemlib {
// with no new reading for this many loops (100 ms), treat the robot as stationary
static const int STALE_TICKS = 10;

PID::PID(float kP, float kI, float kD, float windupRange, bool signFlipReset)
    : kP(kP),
      kI(kI),
      kD(kD),
      windupRange(windupRange),
      signFlipReset(signFlipReset) {}

float PID::update(const float error) {
    // calculate integral
    integral += error;
    if (sgn(error) != sgn((prevError)) && signFlipReset) integral = 0;
    if (fabsf(error) > windupRange && windupRange != 0) integral = 0;

    // calculate derivative: the change in error per loop, measured over the time since the reading last changed
    if (first) {
        first = false;
        changeError = error;
        derivative = 0;
        ticksSinceChange = 0;
    } else {
        ticksSinceChange++;
        if (error != changeError) {
            derivative = (error - changeError) / ticksSinceChange;
            changeError = error;
            ticksSinceChange = 0;
        } else if (ticksSinceChange >= STALE_TICKS) derivative = 0; // the robot has stopped
    }
    prevError = error;

    // calculate output
    return error * kP + integral * kI + derivative * kD;
}

void PID::setGains(float kP, float kI, float kD, float windupRange) {
    this->kP = kP;
    this->kI = kI;
    this->kD = kD;
    this->windupRange = windupRange;
    reset();
}

void PID::reset() {
    integral = 0;
    prevError = 0;
    derivative = 0;
    first = true;
}
} // namespace lemlib
