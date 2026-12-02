// The implementation below is mostly based off of
// the document written by 5225A (Pilons)
// Here is a link to the original document
// http://thepilons.ca/wp-content/uploads/2018/10/Tracking.pdf

#include <math.h>
#include "iq2_cpp.h"
#include "lemlib/util.hpp"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/kalman.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/trackingWheel.hpp"

// tracking thread
static bool trackingStarted = false;

// global variables
lemlib::OdomSensors odomSensors(nullptr, nullptr, nullptr, nullptr, nullptr); // the sensors to be used for odometry
lemlib::Drivetrain drive(nullptr, nullptr, 0, 0, 0, 0); // the drivetrain to be used for odometry
lemlib::Pose odomPose(0, 0, 0); // the pose of the robot
lemlib::Pose odomSpeed(0, 0, 0); // the speed of the robot
lemlib::Pose odomLocalSpeed(0, 0, 0); // the local speed of the robot

float prevVertical = 0;
float prevVertical1 = 0;
float prevVertical2 = 0;
float prevHorizontal = 0;
float prevHorizontal1 = 0;
float prevHorizontal2 = 0;
float prevImu = 0;

// heading interpolation between inertial sensor readings
bool interpolateHeading = true;
float encoderHeading = 0; // rotation measured by the drive encoders since the last inertial reading
int ticksSinceImu = 0;
// an inertial reading is expected every ~60 ms. Stop trusting the encoders after 100 ms without one
const int MAX_INTERPOLATION_TICKS = 10;
// only interpolate when the last inertial reading moved at least this far: 1.2 degrees in 60 ms, or 20 deg/s
const float FAST_TURN_PER_READING = 1.2f * 3.14159265f / 180;
bool turningFast = false;

void lemlib::setHeadingInterpolation(bool enable) { interpolateHeading = enable; }

bool lemlib::getHeadingInterpolation() { return interpolateHeading; }

void lemlib::setSensors(lemlib::OdomSensors sensors, lemlib::Drivetrain drivetrain) {
    odomSensors = sensors;
    drive = drivetrain;
}

lemlib::Pose lemlib::getPose(bool radians) {
    if (radians) return odomPose;
    else return lemlib::Pose(odomPose.x, odomPose.y, radToDeg(odomPose.theta));
}

void lemlib::setPose(lemlib::Pose pose, bool radians) {
    if (radians) odomPose = pose;
    else odomPose = lemlib::Pose(pose.x, pose.y, degToRad(pose.theta));
    kalman::reset();
}

lemlib::Pose lemlib::getSpeed(bool radians) {
    if (radians) return odomSpeed;
    else return lemlib::Pose(odomSpeed.x, odomSpeed.y, radToDeg(odomSpeed.theta));
}

lemlib::Pose lemlib::getLocalSpeed(bool radians) {
    if (radians) return odomLocalSpeed;
    else return lemlib::Pose(odomLocalSpeed.x, odomLocalSpeed.y, radToDeg(odomLocalSpeed.theta));
}

lemlib::Pose lemlib::estimatePose(float time, bool radians) {
    // get current position and speed
    Pose curPose = getPose(true);
    Pose localSpeed = getLocalSpeed(true);
    // calculate the change in local position
    Pose deltaLocalPose = localSpeed * time;

    // calculate the future pose
    float avgHeading = curPose.theta + deltaLocalPose.theta / 2;
    Pose futurePose = curPose;
    futurePose.x += deltaLocalPose.y * sinf(avgHeading);
    futurePose.y += deltaLocalPose.y * cosf(avgHeading);
    futurePose.x += deltaLocalPose.x * -cosf(avgHeading);
    futurePose.y += deltaLocalPose.x * sinf(avgHeading);
    if (!radians) futurePose.theta = radToDeg(futurePose.theta);

    return futurePose;
}

void lemlib::update() {
    // TODO: add particle filter
    // get the current sensor values
    float vertical1Raw = 0;
    float vertical2Raw = 0;
    float horizontal1Raw = 0;
    float horizontal2Raw = 0;
    float imuRaw = 0;
    if (odomSensors.vertical1 != nullptr) vertical1Raw = odomSensors.vertical1->getDistanceTraveled();
    if (odomSensors.vertical2 != nullptr) vertical2Raw = odomSensors.vertical2->getDistanceTraveled();
    if (odomSensors.horizontal1 != nullptr) horizontal1Raw = odomSensors.horizontal1->getDistanceTraveled();
    if (odomSensors.horizontal2 != nullptr) horizontal2Raw = odomSensors.horizontal2->getDistanceTraveled();
    if (odomSensors.imu != nullptr) imuRaw = degToRad(float(odomSensors.imu->rotation()));

    // calculate the change in sensor values
    float deltaVertical1 = vertical1Raw - prevVertical1;
    float deltaVertical2 = vertical2Raw - prevVertical2;
    float deltaHorizontal1 = horizontal1Raw - prevHorizontal1;
    float deltaHorizontal2 = horizontal2Raw - prevHorizontal2;
    float deltaImu = imuRaw - prevImu;

    // update the previous sensor values
    prevVertical1 = vertical1Raw;
    prevVertical2 = vertical2Raw;
    prevHorizontal1 = horizontal1Raw;
    prevHorizontal2 = horizontal2Raw;
    prevImu = imuRaw;

    // calculate the heading of the robot
    // Priority:
    // 1. Horizontal tracking wheels
    // 2. Vertical tracking wheels
    // 3. Inertial Sensor
    // 4. Drivetrain
    float heading = odomPose.theta;
    // calculate the heading using the horizontal tracking wheels
    if (odomSensors.horizontal1 != nullptr && odomSensors.horizontal2 != nullptr)
        heading -= (deltaHorizontal1 - deltaHorizontal2) /
                   (odomSensors.horizontal1->getOffset() - odomSensors.horizontal2->getOffset());
    // else, if both vertical tracking wheels aren't substituted by the drivetrain, use the vertical tracking wheels
    else if (!odomSensors.vertical1->getType() && !odomSensors.vertical2->getType())
        heading -= (deltaVertical1 - deltaVertical2) /
                   (odomSensors.vertical1->getOffset() - odomSensors.vertical2->getOffset());
    // else, if the inertial sensor exists, use it
    else if (odomSensors.imu != nullptr) {
        // The IQ inertial sensor only reports a new heading every ~60 ms. Between readings the heading is
        // estimated from the drive encoders, and each new reading replaces that estimate
        // This is only done while turning quickly. At low speed the gap between readings costs little, and
        // slack in the drivetrain makes the encoders report turning that isn't happening
        if (deltaImu != 0) {
            heading += deltaImu - encoderHeading;
            encoderHeading = 0;
            ticksSinceImu = 0;
            turningFast = fabsf(deltaImu) >= FAST_TURN_PER_READING;
        } else if (interpolateHeading && turningFast && ++ticksSinceImu <= MAX_INTERPOLATION_TICKS) {
            const float encoderDelta = -(deltaVertical1 - deltaVertical2) /
                                       (odomSensors.vertical1->getOffset() - odomSensors.vertical2->getOffset());
            heading += encoderDelta;
            encoderHeading += encoderDelta;
        } else if (encoderHeading != 0) {
            // no new reading for a while: the robot isn't really turning (the wheels slipped), so go back
            // to the last inertial heading and wait for the next reading
            heading -= encoderHeading;
            encoderHeading = 0;
        }
    }
    // else, use the the substituted tracking wheels
    else
        heading -= (deltaVertical1 - deltaVertical2) /
                   (odomSensors.vertical1->getOffset() - odomSensors.vertical2->getOffset());
    float deltaHeading = heading - odomPose.theta;
    float avgHeading = odomPose.theta + deltaHeading / 2;

    // choose tracking wheels to use
    // Prioritize non-powered tracking wheels
    lemlib::TrackingWheel* verticalWheel = nullptr;
    lemlib::TrackingWheel* horizontalWheel = nullptr;
    if (!odomSensors.vertical1->getType()) verticalWheel = odomSensors.vertical1;
    else if (!odomSensors.vertical2->getType()) verticalWheel = odomSensors.vertical2;
    else verticalWheel = odomSensors.vertical1;
    if (odomSensors.horizontal1 != nullptr) horizontalWheel = odomSensors.horizontal1;
    else if (odomSensors.horizontal2 != nullptr) horizontalWheel = odomSensors.horizontal2;
    float rawVertical = 0;
    float rawHorizontal = 0;
    if (verticalWheel != nullptr) rawVertical = verticalWheel->getDistanceTraveled();
    if (horizontalWheel != nullptr) rawHorizontal = horizontalWheel->getDistanceTraveled();
    float horizontalOffset = 0;
    float verticalOffset = 0;
    if (verticalWheel != nullptr) verticalOffset = verticalWheel->getOffset();
    if (horizontalWheel != nullptr) horizontalOffset = horizontalWheel->getOffset();

    // calculate change in x and y
    float deltaX = 0;
    float deltaY = 0;
    if (verticalWheel != nullptr) deltaY = rawVertical - prevVertical;
    if (horizontalWheel != nullptr) deltaX = rawHorizontal - prevHorizontal;
    prevVertical = rawVertical;
    prevHorizontal = rawHorizontal;

    // calculate local x and y
    float localX = 0;
    float localY = 0;
    if (deltaHeading == 0) { // prevent divide by 0
        localX = deltaX;
        localY = deltaY;
    } else {
        localX = 2 * sinf(deltaHeading / 2) * (deltaX / deltaHeading + horizontalOffset);
        localY = 2 * sinf(deltaHeading / 2) * (deltaY / deltaHeading + verticalOffset);
    }

    // save previous pose
    lemlib::Pose prevPose = odomPose;

    // calculate global x and y
    odomPose.x += localY * sinf(avgHeading);
    odomPose.y += localY * cosf(avgHeading);
    odomPose.x += localX * -cosf(avgHeading);
    odomPose.y += localX * sinf(avgHeading);
    odomPose.theta = heading;

    // calculate speed
    odomSpeed.x = ema((odomPose.x - prevPose.x) / 0.01f, odomSpeed.x, 0.95f);
    odomSpeed.y = ema((odomPose.y - prevPose.y) / 0.01f, odomSpeed.y, 0.95f);
    odomSpeed.theta = ema((odomPose.theta - prevPose.theta) / 0.01f, odomSpeed.theta, 0.95f);

    // calculate local speed
    odomLocalSpeed.x = ema(localX / 0.01f, odomLocalSpeed.x, 0.95f);
    odomLocalSpeed.y = ema(localY / 0.01f, odomLocalSpeed.y, 0.95f);
    odomLocalSpeed.theta = ema(deltaHeading / 0.01f, odomLocalSpeed.theta, 0.95f);

    // correct the pose with the distance sensors, if there are any
    kalman::step(odomPose, hypotf(localX, localY), radToDeg(deltaHeading));
}

static int trackingLoop() {
    while (true) {
        lemlib::update();
        vex::this_thread::sleep_for(10);
    }
    return 0;
}

void lemlib::init() {
    if (!trackingStarted) {
        trackingStarted = true;
        vex::thread task(trackingLoop);
    }
}
