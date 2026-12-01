#include <stdlib.h>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"

namespace lemlib {

ExpoDriveCurve defaultDriveCurve = ExpoDriveCurve(0, 0, 1);

void Chassis::tank(int left, int right, bool disableDriveCurve) {
    if (disableDriveCurve) {
        moveMotors(drivetrain.leftMotors, left);
        moveMotors(drivetrain.rightMotors, right);
    } else {
        moveMotors(drivetrain.leftMotors, throttleCurve->curve(left));
        moveMotors(drivetrain.rightMotors, throttleCurve->curve(right));
    }
}

void Chassis::arcade(int throttle, int turn, bool disableDriveCurve, float desaturateBias) {
    // use drive curves if they have not been disabled
    if (!disableDriveCurve) {
        throttle = roundf(throttleCurve->curve(throttle));
        turn = roundf(steerCurve->curve(turn));
    }
    // desaturate motors based on joyBias
    if (abs(throttle) + abs(turn) > 127) {
        int oldThrottle = throttle;
        int oldTurn = turn;
        throttle *= (1 - desaturateBias * fabsf(oldTurn / 127.0f));
        turn *= (1 - (1 - desaturateBias) * fabsf(oldThrottle / 127.0f));
        // ensure the sum of the two values is equal to 127
        // this check is necessary because of integer division
        if (abs(turn) + abs(throttle) == 126) {
            if (desaturateBias < 0.5f) throttle += sgn(throttle);
            else turn += sgn(turn);
        }
    }

    int leftPower = throttle + turn;
    int rightPower = throttle - turn;

    // move drive
    moveMotors(drivetrain.leftMotors, leftPower);
    moveMotors(drivetrain.rightMotors, rightPower);
}

void Chassis::curvature(int throttle, int turn, bool disableDriveCurve) {
    // If we're not moving forwards change to arcade drive
    if (throttle == 0) {
        arcade(throttle, turn, disableDriveCurve);
        return;
    }

    // use drive curves if they have not been disabled
    if (!disableDriveCurve) {
        throttle = throttleCurve->curve(throttle);
        turn = steerCurve->curve(turn);
    }

    float leftPower = throttle + (abs(throttle) * turn / 127.0f);
    float rightPower = throttle - (abs(throttle) * turn / 127.0f);

    // desaturate output
    float max = fmaxf(fabsf(leftPower), fabsf(rightPower)) / 127;
    if (max > 1) {
        leftPower /= max;
        rightPower /= max;
    }
    moveMotors(drivetrain.leftMotors, leftPower);
    moveMotors(drivetrain.rightMotors, rightPower);
}
} // namespace lemlib
