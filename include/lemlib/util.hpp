#pragma once

#include <math.h>
#include "lemlib/pose.hpp"

namespace lemlib {

constexpr float PI = 3.14159265358979f;

/** Direction a turn is allowed to take */
enum class AngularDirection {
    CW_CLOCKWISE, /** turn clockwise */
    CCW_COUNTERCLOCKWISE, /** turn counter-clockwise */
    AUTO /** turn in the direction with the shortest distance to target */
};

/** Limit how much `current` may change towards `target`. maxChange of 0 disables the limit */
float slew(float target, float current, float maxChange);

constexpr float radToDeg(float rad) { return rad * 180 / PI; }

constexpr float degToRad(float deg) { return deg * PI / 180; }

/** Bind an angle to [0, 2pi) or [0, 360) */
float sanitizeAngle(float angle, bool radians = true);

/** Error between two angles, respecting the requested turn direction */
float angleError(float target, float position, bool radians = true,
                 AngularDirection direction = AngularDirection::AUTO);

template <typename T> constexpr T sgn(T value) { return value < 0 ? -1 : 1; }

template <typename T> constexpr T clamp(T value, T lo, T hi) { return value < lo ? lo : (value > hi ? hi : value); }

/**
 * Raise an output that is too small to move the robot up to `minOutput`, keeping its sign.
 * Outputs of 0, and outputs while the error is within `deadband`, are left alone so the robot can settle
 */
float applyMinOutput(float output, float error, float minOutput, float deadband);

/** Exponential moving average */
float ema(float current, float previous, float smooth);

/** Curvature of the circle tangent to `pose` that passes through `other` */
float getCurvature(Pose pose, Pose other);
} // namespace lemlib
