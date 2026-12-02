#include "lemlib/util.hpp"

float lemlib::slew(float target, float current, float maxChange) {
    float change = target - current;
    if (maxChange == 0) return target;
    if (change > maxChange) change = maxChange;
    else if (change < -maxChange) change = -maxChange;
    return current + change;
}

float lemlib::sanitizeAngle(float angle, bool radians) {
    const float max = radians ? 2 * PI : 360;
    return fmodf(fmodf(angle, max) + max, max);
}

float lemlib::angleError(float target, float position, bool radians, AngularDirection direction) {
    // bound angles from 0 to 2pi or 0 to 360
    target = sanitizeAngle(target, radians);
    position = sanitizeAngle(position, radians);
    const float max = radians ? 2 * PI : 360;
    const float rawError = target - position;
    switch (direction) {
        case AngularDirection::CW_CLOCKWISE: // turn clockwise
            return rawError < 0 ? rawError + max : rawError; // add max if sign does not match
        case AngularDirection::CCW_COUNTERCLOCKWISE: // turn counter-clockwise
            return rawError > 0 ? rawError - max : rawError; // subtract max if sign does not match
        default: // choose the shortest path
            return remainderf(rawError, max);
    }
}

float lemlib::applyMinOutput(float output, float error, float minOutput, float deadband) {
    if (minOutput <= 0 || output == 0 || fabsf(error) <= deadband) return output;
    if (fabsf(output) < minOutput) return sgn(output) * minOutput;
    return output;
}

float lemlib::ema(float current, float previous, float smooth) {
    return (current * smooth) + (previous * (1 - smooth));
}

float lemlib::getCurvature(Pose pose, Pose other) {
    // calculate whether the pose is on the left or right side of the circle
    float side = lemlib::sgn(sinf(pose.theta) * (other.x - pose.x) - cosf(pose.theta) * (other.y - pose.y));
    // calculate center point and radius
    float a = -tanf(pose.theta);
    float c = tanf(pose.theta) * pose.x - pose.y;
    float x = fabsf(a * other.x + other.y + c) / sqrtf((a * a) + 1);
    float d = hypotf(other.x - pose.x, other.y - pose.y);

    // return curvature
    return side * ((2 * x) / (d * d));
}
