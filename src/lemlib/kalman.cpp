// Kalman filter that corrects odometry with distance sensors looking at the field walls.
//
// The state is the robot's x and y, each filtered independently. Heading comes straight from odometry
// (the inertial sensor), which is what lets a single distance reading be turned into an x or y coordinate.
//  - predict: odometry moves the pose, and the variance grows with the distance driven and angle turned
//  - correct: a sensor facing a wall measures the coordinate perpendicular to that wall

#include <math.h>
#include "lemlib/chassis/kalman.hpp"
#include "lemlib/util.hpp"

namespace {
lemlib::DistanceSensor* sensors[2] = {nullptr, nullptr};
lemlib::Field field(0, 0, 0, 0);
lemlib::KalmanSettings settings;
bool configured = false; // sensors and field have been set
bool enabled = true; // corrections are switched on
float varX = 1;
float varY = 1;
int ticks = 0;

// the sensors only produce a new reading every ~50ms
const int CORRECT_INTERVAL = 5;

// distance along a ray to the wall it is heading for, on one axis
float wallDistance(float position, float direction, float min, float max, float& wall) {
    wall = direction > 0 ? max : min;
    if (fabsf(direction) < 1e-4f) return INFINITY;
    return (wall - position) / direction;
}
} // namespace

lemlib::DistanceSensor::DistanceSensor(vex::distance* sensor, float xOffset, float yOffset, float angle)
    : xOffset(xOffset),
      yOffset(yOffset),
      angle(degToRad(angle)),
      sensor(sensor) {}

float lemlib::DistanceSensor::getDistance() {
    if (!sensor->installed() || !sensor->isObjectDetected()) return -1;
    return sensor->objectDistance(vex::distanceUnits::mm) / 25.4f;
}

void lemlib::setDistanceSensors(DistanceSensor* left, DistanceSensor* right, Field newField,
                                KalmanSettings newSettings) {
    configured = false;
    sensors[0] = left;
    sensors[1] = right;
    field = newField;
    settings = newSettings;
    kalman::reset();
    configured = true;
}

void lemlib::setKalmanEnabled(bool enable) { enabled = enable; }

bool lemlib::isKalmanEnabled() { return configured && enabled; }

lemlib::Pose lemlib::getPoseUncertainty() { return Pose(sqrtf(varX), sqrtf(varY)); }

bool lemlib::kalman::measure(const Field& field, const KalmanSettings& settings, Pose pose, float xOffset,
                             float yOffset, float angle, float reading, Measurement& out) {
    if (reading < settings.minRange || reading > settings.maxRange) return false;

    // sensor position relative to the tracking center, and the direction it faces, in field coordinates
    // heading 0 is +y and clockwise is positive, so forward is (sin, cos) and right is (cos, -sin)
    const float s = sinf(pose.theta);
    const float c = cosf(pose.theta);
    const float sensorX = xOffset * c + yOffset * s;
    const float sensorY = -xOffset * s + yOffset * c;
    const float dirX = sinf(pose.theta + angle);
    const float dirY = cosf(pose.theta + angle);

    // find which wall the sensor should be looking at
    float wallX, wallY;
    const float distX = wallDistance(pose.x + sensorX, dirX, field.xMin, field.xMax, wallX);
    const float distY = wallDistance(pose.y + sensorY, dirY, field.yMin, field.yMax, wallY);
    const float minFacing = cosf(degToRad(settings.maxIncidence));

    if (distX < distY - settings.cornerMargin && fabsf(dirX) >= minFacing) {
        out.isX = true;
        out.value = wallX - reading * dirX - sensorX;
        out.variance = settings.sensorStdDev * settings.sensorStdDev * dirX * dirX;
        return true;
    }
    if (distY < distX - settings.cornerMargin && fabsf(dirY) >= minFacing) {
        out.isX = false;
        out.value = wallY - reading * dirY - sensorY;
        out.variance = settings.sensorStdDev * settings.sensorStdDev * dirY * dirY;
        return true;
    }
    // looking at a corner, or at a wall from too shallow an angle
    return false;
}

void lemlib::kalman::predict(float distance, float degrees) {
    const float growth = settings.driftPerInch * fabsf(distance) + settings.driftPerDegree * fabsf(degrees);
    varX += growth;
    varY += growth;
}

bool lemlib::kalman::correct(Pose& pose, const Measurement& m) {
    float& estimate = m.isX ? pose.x : pose.y;
    float& variance = m.isX ? varX : varY;
    const float residual = m.value - estimate;
    const float total = variance + m.variance;
    // something is between the sensor and the wall
    if (residual * residual > settings.gate * settings.gate * total) return false;
    const float gain = variance / total;
    estimate += gain * residual;
    variance *= 1 - gain;
    return true;
}

void lemlib::kalman::step(Pose& pose, float distance, float degrees) {
    if (!configured) return;
    // keep tracking the uncertainty while disabled, so the sensors are trusted correctly once re-enabled
    predict(distance, degrees);
    if (!enabled) return;
    if (++ticks < CORRECT_INTERVAL) return;
    ticks = 0;
    for (DistanceSensor* sensor : sensors) {
        if (sensor == nullptr) continue;
        Measurement m;
        if (measure(field, settings, pose, sensor->xOffset, sensor->yOffset, sensor->angle, sensor->getDistance(), m))
            correct(pose, m);
    }
}

void lemlib::kalman::reset() {
    varX = settings.initialStdDev * settings.initialStdDev;
    varY = varX;
}
