#pragma once

#include "iq2_cpp.h"
#include "lemlib/pose.hpp"

namespace lemlib {

/** Inside faces of the field walls, in the same coordinates (inches) as the robot's pose */
struct Field {
        Field(float xMin, float xMax, float yMin, float yMax)
            : xMin(xMin),
              xMax(xMax),
              yMin(yMin),
              yMax(yMax) {}
        float xMin;
        float xMax;
        float yMin;
        float yMax;
};

/** A distance sensor that looks at the field walls */
class DistanceSensor {
    public:
        /**
         * @param sensor the distance sensor
         * @param xOffset position of the sensor's face right of the tracking center, in inches. Left is negative
         * @param yOffset position of the sensor's face in front of the tracking center, in inches. Back is negative
         * @param angle direction the sensor faces relative to the front of the robot, in degrees.
         *              -90 for a sensor facing left, 90 for a sensor facing right
         */
        DistanceSensor(vex::distance* sensor, float xOffset, float yOffset, float angle);
        /** @return distance to the detected object in inches, or -1 if there is none */
        float getDistance();
        float xOffset;
        float yOffset;
        float angle; /** radians */
    private:
        vex::distance* sensor;
};

/** Tuning for the Kalman filter. The defaults are a reasonable starting point */
struct KalmanSettings {
        /** how noisy a distance reading is, in inches. Raise to trust the sensors less */
        float sensorStdDev = 0.5;
        /** how sure setPose() is of the position it is given, in inches */
        float initialStdDev = 1;
        /** odometry drift: variance (in^2) gained per inch driven. Raise to trust the sensors more */
        float driftPerInch = 0.05;
        /** odometry drift: variance (in^2) gained per degree turned */
        float driftPerDegree = 0.01;
        /** readings outside of this range are ignored, in inches */
        float minRange = 1;
        float maxRange = 40;
        /** ignore a sensor that is more than this many degrees away from facing a wall head on */
        float maxIncidence = 20;
        /** ignore a sensor that is aimed within this many inches of a field corner */
        float cornerMargin = 4;
        /** ignore readings that disagree with the estimate by more than this many standard deviations
         *  (game objects and other robots in front of the sensor) */
        float gate = 3;
};

/**
 * Correct odometry with distance sensors, using a Kalman filter. Call before or after calibrating.
 * Either sensor may be nullptr.
 */
void setDistanceSensors(DistanceSensor* left, DistanceSensor* right, Field field, KalmanSettings settings = {});

/**
 * Turn the distance sensor corrections on or off. They are on by default once setDistanceSensors() is called.
 * While off, the pose is pure odometry. Can be called at any time, e.g. to ignore the sensors for one motion
 */
void setKalmanEnabled(bool enable);

/** @return true if distance sensors are set up and their corrections are on */
bool isKalmanEnabled();

/** @return how unsure the filter is of the robot's x and y, as standard deviations in inches */
Pose getPoseUncertainty();

namespace kalman {
/** A wall measurement of one coordinate of the robot */
struct Measurement {
        bool isX; /** true if this measures x, false for y */
        float value; /** the measured coordinate of the tracking center */
        float variance;
};

/**
 * Turn a distance reading into a measurement of the robot's x or y
 *
 * @param pose current estimate, theta in radians
 * @return false if the reading can't be used
 */
bool measure(const Field& field, const KalmanSettings& settings, Pose pose, float xOffset, float yOffset, float angle,
             float reading, Measurement& out);

/** grow the uncertainty after the robot moved */
void predict(float distance, float degrees);
/** fuse a measurement into the pose. @return false if it was rejected by the gate */
bool correct(Pose& pose, const Measurement& measurement);
/** run the filter. Called every 10ms by odometry */
void step(Pose& pose, float distance, float degrees);
/** the pose was set by the user, reset the uncertainty */
void reset();
} // namespace kalman
} // namespace lemlib
