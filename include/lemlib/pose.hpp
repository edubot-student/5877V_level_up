#pragma once

namespace lemlib {
class Pose {
    public:
        float x;
        float y;
        float theta;
        Pose(float x, float y, float theta = 0);
        Pose operator+(const Pose& other) const;
        Pose operator-(const Pose& other) const;
        /** dot product */
        float operator*(const Pose& other) const;
        Pose operator*(const float& other) const;
        Pose operator/(const float& other) const;
        Pose lerp(Pose other, float t) const;
        float distance(Pose other) const;
        float angle(Pose other) const;
        Pose rotate(float angle) const;
};
} // namespace lemlib
