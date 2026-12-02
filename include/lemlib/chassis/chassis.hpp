#pragma once

#include "iq2_cpp.h"
#include "lemlib/path.hpp"
#include "lemlib/util.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "lemlib/chassis/kalman.hpp"
#include "lemlib/pose.hpp"
#include "lemlib/pid.hpp"
#include "lemlib/exitcondition.hpp"
#include "lemlib/driveCurve.hpp"

namespace lemlib {

/**
 * Sensors used for odometry. Any pointer may be nullptr.
 * Missing vertical wheels are replaced by the drivetrain motors.
 */
class OdomSensors {
    public:
        OdomSensors(TrackingWheel* vertical1, TrackingWheel* vertical2, TrackingWheel* horizontal1,
                    TrackingWheel* horizontal2, vex::inertial* imu);
        TrackingWheel* vertical1;
        TrackingWheel* vertical2;
        TrackingWheel* horizontal1;
        TrackingWheel* horizontal2;
        vex::inertial* imu;
};

/** PID gains and exit conditions for the lateral or angular controller */
class ControllerSettings {
    public:
        /**
         * @param windupRange integral is reset when the error is outside this range. 0 to disable
         * @param smallError / smallErrorTimeout exit when within smallError for smallErrorTimeout ms
         * @param largeError / largeErrorTimeout exit when within largeError for largeErrorTimeout ms
         * @param slew max change in output per 10ms. 0 to disable
         * @param minOutput smallest output (0-127) used while the error is outside smallError, to overcome
         *                  friction when the PID asks for less than the robot needs to move. 0 to disable
         */
        ControllerSettings(float kP, float kI, float kD, float windupRange, float smallError, float smallErrorTimeout,
                           float largeError, float largeErrorTimeout, float slew, float minOutput = 0)
            : kP(kP),
              kI(kI),
              kD(kD),
              windupRange(windupRange),
              smallError(smallError),
              smallErrorTimeout(smallErrorTimeout),
              largeError(largeError),
              largeErrorTimeout(largeErrorTimeout),
              slew(slew),
              minOutput(minOutput) {}

        float kP;
        float kI;
        float kD;
        float windupRange;
        float smallError;
        float smallErrorTimeout;
        float largeError;
        float largeErrorTimeout;
        float slew;
        float minOutput;
};

class Drivetrain {
    public:
        /**
         * @param trackWidth distance between the left and right wheels, in inches
         * @param wheelDiameter see lemlib::Wheel, in inches
         * @param rpm wheel rpm. 120 for direct drive, 240 for a 2:1 speed-up, etc.
         * @param horizontalDrift grip in turns: 2 for all omni wheels, 8 or more with traction wheels.
         *                        Higher lets moveToPose drive faster through curves
         */
        Drivetrain(vex::motor_group* leftMotors, vex::motor_group* rightMotors, float trackWidth, float wheelDiameter,
                   float rpm, float horizontalDrift);
        vex::motor_group* leftMotors;
        vex::motor_group* rightMotors;
        float trackWidth;
        float wheelDiameter;
        float rpm;
        float horizontalDrift;
};

struct TurnToPointParams {
        bool forwards = true;
        AngularDirection direction = AngularDirection::AUTO;
        int maxSpeed = 127;
        int minSpeed = 0;
        float earlyExitRange = 0;
};

struct TurnToHeadingParams {
        AngularDirection direction = AngularDirection::AUTO;
        int maxSpeed = 127;
        int minSpeed = 0;
        float earlyExitRange = 0;
};

enum class DriveSide {
    LEFT, /** lock the left side of the drivetrain */
    RIGHT /** lock the right side of the drivetrain */
};

struct SwingToPointParams {
        bool forwards = true;
        AngularDirection direction = AngularDirection::AUTO;
        float maxSpeed = 127;
        float minSpeed = 0;
        float earlyExitRange = 0;
};

struct SwingToHeadingParams {
        AngularDirection direction = AngularDirection::AUTO;
        float maxSpeed = 127;
        float minSpeed = 0;
        float earlyExitRange = 0;
};

struct MoveToPoseParams {
        bool forwards = true;
        float horizontalDrift = 0;
        float lead = 0.6;
        float maxSpeed = 127;
        float minSpeed = 0;
        float earlyExitRange = 0;
};

struct MoveToPointParams {
        bool forwards = true;
        float maxSpeed = 127;
        float minSpeed = 0;
        float earlyExitRange = 0;
};

// default drive curve
extern ExpoDriveCurve defaultDriveCurve;

/**
 * Spin a motor group with a LemLib style power.
 *
 * IQ smart motors can only be commanded by velocity: the SDK has a voltage call, but the motors ignore it
 * (tested, the robot does not move), so unlike LemLib on V5 the power here is a target speed.
 *
 * @param power -127 to 127, mapped to -100% to 100% velocity. 0 stops the motors with their brake mode
 */
void moveMotors(vex::motor_group* motors, float power);

/**
 * Chassis class. Positions are in inches, headings in degrees (0 is +y, clockwise positive),
 * timeouts in milliseconds and speeds from -127 to 127, exactly as in LemLib.
 */
class Chassis {
    public:
        Chassis(Drivetrain drivetrain, ControllerSettings linearSettings, ControllerSettings angularSettings,
                OdomSensors sensors, DriveCurve* throttleCurve = &defaultDriveCurve,
                DriveCurve* steerCurve = &defaultDriveCurve);
        /** calibrate the sensors and start odometry. Blocks while the inertial sensor calibrates */
        void calibrate(bool calibrateIMU = true);
        /**
         * Correct odometry with distance sensors that look at the field walls. Either sensor may be nullptr.
         * See lemlib/chassis/kalman.hpp
         */
        void setDistanceSensors(DistanceSensor* left, DistanceSensor* right, Field field, KalmanSettings settings = {});
        /** turn the distance sensor (Kalman filter) corrections on or off. On by default */
        void setKalmanEnabled(bool enable);
        bool isKalmanEnabled();
        void setPose(float x, float y, float theta, bool radians = false);
        void setPose(Pose pose, bool radians = false);
        Pose getPose(bool radians = false, bool standardPos = false);
        /** wait until the robot has traveled `dist` inches (or degrees for turns) in the current motion */
        void waitUntil(float dist);
        void waitUntilDone();
        void setBrakeMode(vex::brakeType mode);
        /**
         * Change the gains, exit conditions and slew of a controller, e.g. after loading them from the SD card.
         * Don't call while a motion is running
         */
        void setLateralSettings(ControllerSettings settings);
        void setAngularSettings(ControllerSettings settings);
        ControllerSettings getLateralSettings() const;
        ControllerSettings getAngularSettings() const;
        /** change the drivetrain's horizontal drift, which limits how fast moveToPose takes curves */
        void setHorizontalDrift(float horizontalDrift);
        float getHorizontalDrift() const;
        void turnToPoint(float x, float y, int timeout, TurnToPointParams params = {}, bool async = true);
        void turnToHeading(float theta, int timeout, TurnToHeadingParams params = {}, bool async = true);
        void swingToHeading(float theta, DriveSide lockedSide, int timeout, SwingToHeadingParams params = {},
                            bool async = true);
        void swingToPoint(float x, float y, DriveSide lockedSide, int timeout, SwingToPointParams params = {},
                          bool async = true);
        void moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params = {}, bool async = true);
        void moveToPoint(float x, float y, int timeout, MoveToPointParams params = {}, bool async = true);
        /** follow a path with pure pursuit. See lemlib/path.hpp */
        void follow(const Path& path, float lookahead, int timeout, bool forwards = true, bool async = true);
        /** driver control. Inputs are -127 to 127 */
        void tank(int left, int right, bool disableDriveCurve = false);
        void arcade(int throttle, int turn, bool disableDriveCurve = false, float desaturateBias = 0.5);
        void curvature(int throttle, int turn, bool disableDriveCurve = false);
        void cancelMotion();
        void cancelAllMotions();
        bool isInMotion() const;
        void resetLocalPosition();
        PID lateralPID;
        PID angularPID;
    protected:
        /** @return false if the motion was cancelled while it was queued */
        bool requestMotionStart();
        void endMotion();

        bool motionRunning = false;
        bool motionQueued = false;

        float distTraveled = 0;

        ControllerSettings lateralSettings;
        ControllerSettings angularSettings;
        Drivetrain drivetrain;
        OdomSensors sensors;
        DriveCurve* throttleCurve;
        DriveCurve* steerCurve;
        vex::brakeType brakeMode = vex::brakeType::brake;

        ExitCondition lateralLargeExit;
        ExitCondition lateralSmallExit;
        ExitCondition angularLargeExit;
        ExitCondition angularSmallExit;
    private:
        vex::mutex mutex;
};
} // namespace lemlib
