#include <math.h>
#include "lemlib/pose.hpp"

lemlib::Pose::Pose(float x, float y, float theta)
    : x(x),
      y(y),
      theta(theta) {}

lemlib::Pose lemlib::Pose::operator+(const lemlib::Pose& other) const {
    return lemlib::Pose(this->x + other.x, this->y + other.y, this->theta);
}

lemlib::Pose lemlib::Pose::operator-(const lemlib::Pose& other) const {
    return lemlib::Pose(this->x - other.x, this->y - other.y, this->theta);
}

float lemlib::Pose::operator*(const lemlib::Pose& other) const { return this->x * other.x + this->y * other.y; }

lemlib::Pose lemlib::Pose::operator*(const float& other) const {
    return lemlib::Pose(this->x * other, this->y * other, this->theta);
}

lemlib::Pose lemlib::Pose::operator/(const float& other) const {
    return lemlib::Pose(this->x / other, this->y / other, this->theta);
}

lemlib::Pose lemlib::Pose::lerp(lemlib::Pose other, float t) const {
    return lemlib::Pose(this->x + (other.x - this->x) * t, this->y + (other.y - this->y) * t, this->theta);
}

float lemlib::Pose::distance(lemlib::Pose other) const { return hypotf(this->x - other.x, this->y - other.y); }

float lemlib::Pose::angle(lemlib::Pose other) const { return atan2f(other.y - this->y, other.x - this->x); }

lemlib::Pose lemlib::Pose::rotate(float angle) const {
    return lemlib::Pose(this->x * cosf(angle) - this->y * sinf(angle),
                        this->x * sinf(angle) + this->y * cosf(angle), this->theta);
}
