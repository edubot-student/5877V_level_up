#include <math.h>
#include "lemlib/util.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp"
#include "lemlib/chassis/trackingWheel.hpp"

lemlib::OdomSensors::OdomSensors(TrackingWheel* vertical1, TrackingWheel* vertical2, TrackingWheel* horizontal1,
                                 TrackingWheel* horizontal2, vex::inertial* imu)
    : vertical1(vertical1),
      vertical2(vertical2),
      horizontal1(horizontal1),
      horizontal2(horizontal2),
      imu(imu) {}

lemlib::Drivetrain::Drivetrain(vex::motor_group* leftMotors, vex::motor_group* rightMotors, float trackWidth,
                               float wheelDiameter, float rpm, float horizontalDrift)
    : leftMotors(leftMotors),
      rightMotors(rightMotors),
      trackWidth(trackWidth),
      wheelDiameter(wheelDiameter),
      rpm(rpm),
      horizontalDrift(horizontalDrift) {}

lemlib::Chassis::Chassis(Drivetrain drivetrain, ControllerSettings linearSettings, ControllerSettings angularSettings,
                         OdomSensors sensors, DriveCurve* throttleCurve, DriveCurve* steerCurve)
    : lateralPID(linearSettings.kP, linearSettings.kI, linearSettings.kD, linearSettings.windupRange, true),
      angularPID(angularSettings.kP, angularSettings.kI, angularSettings.kD, angularSettings.windupRange, true),
      lateralSettings(linearSettings),
      angularSettings(angularSettings),
      drivetrain(drivetrain),
      sensors(sensors),
      throttleCurve(throttleCurve),
      steerCurve(steerCurve),
      lateralLargeExit(linearSettings.largeError, linearSettings.largeErrorTimeout),
      lateralSmallExit(linearSettings.smallError, linearSettings.smallErrorTimeout),
      angularLargeExit(angularSettings.largeError, angularSettings.largeErrorTimeout),
      angularSmallExit(angularSettings.smallError, angularSettings.smallErrorTimeout) {}

void lemlib::moveMotors(vex::motor_group* motors, float power) {
    power = clamp(power, -127.0f, 127.0f);
    if (power == 0) motors->stop();
    else motors->spin(vex::directionType::fwd, power * (100.0f / 127.0f), vex::velocityUnits::pct);
}

/**
 * @brief calibrate the IMU given a sensors struct
 *
 * If the sensor is missing or fails to calibrate, odometry falls back to the motor encoders
 */
static void calibrateIMU(lemlib::OdomSensors& sensors) {
    if (!sensors.imu->installed()) {
        sensors.imu = nullptr;
        return;
    }
    sensors.imu->calibrate();
    // wait until the IMU is calibrated, for 5 seconds at most
    int waited = 0;
    do {
        vex::this_thread::sleep_for(10);
        waited += 10;
    } while (sensors.imu->isCalibrating() && waited < 5000);
    const float heading = sensors.imu->heading();
    if (sensors.imu->isCalibrating() || isnan(heading) || isinf(heading)) sensors.imu = nullptr;
    else sensors.imu->resetRotation();
}

void lemlib::Chassis::calibrate(bool calibrateImu) {
    // calibrate the IMU if it exists and the user doesn't specify otherwise
    if (sensors.imu != nullptr && calibrateImu) calibrateIMU(sensors);
    // initialize odom
    if (sensors.vertical1 == nullptr)
        sensors.vertical1 = new lemlib::TrackingWheel(drivetrain.leftMotors, drivetrain.wheelDiameter,
                                                      -(drivetrain.trackWidth / 2), drivetrain.rpm);
    if (sensors.vertical2 == nullptr)
        sensors.vertical2 = new lemlib::TrackingWheel(drivetrain.rightMotors, drivetrain.wheelDiameter,
                                                      drivetrain.trackWidth / 2, drivetrain.rpm);
    sensors.vertical1->reset();
    sensors.vertical2->reset();
    if (sensors.horizontal1 != nullptr) sensors.horizontal1->reset();
    if (sensors.horizontal2 != nullptr) sensors.horizontal2->reset();
    setSensors(sensors, drivetrain);
    init();
}

void lemlib::Chassis::setDistanceSensors(DistanceSensor* left, DistanceSensor* right, Field field,
                                         KalmanSettings settings) {
    lemlib::setDistanceSensors(left, right, field, settings);
}

void lemlib::Chassis::setKalmanEnabled(bool enable) { lemlib::setKalmanEnabled(enable); }

bool lemlib::Chassis::isKalmanEnabled() { return lemlib::isKalmanEnabled(); }

void lemlib::Chassis::setPose(float x, float y, float theta, bool radians) {
    lemlib::setPose(lemlib::Pose(x, y, theta), radians);
}

void lemlib::Chassis::setPose(Pose pose, bool radians) { lemlib::setPose(pose, radians); }

lemlib::Pose lemlib::Chassis::getPose(bool radians, bool standardPos) {
    Pose pose = lemlib::getPose(true);
    if (standardPos) pose.theta = PI / 2 - pose.theta;
    if (!radians) pose.theta = radToDeg(pose.theta);
    return pose;
}

void lemlib::Chassis::waitUntil(float dist) {
    // do while to give the thread time to start
    do vex::this_thread::sleep_for(10);
    while (distTraveled <= dist && distTraveled != -1);
}

void lemlib::Chassis::waitUntilDone() {
    do vex::this_thread::sleep_for(10);
    while (distTraveled != -1);
}

bool lemlib::Chassis::requestMotionStart() {
    if (this->isInMotion()) this->motionQueued = true; // indicate a motion is queued
    else this->motionRunning = true; // indicate a motion is running

    // wait until this motion is at front of "queue"
    while (!this->mutex.try_lock()) vex::this_thread::sleep_for(5);

    // this->motionRunning should be true
    // and this->motionQueued should be false
    // indicating this motion is running

    // were all motions cancelled while this one was waiting?
    if (!this->motionRunning) {
        this->mutex.unlock();
        return false;
    }
    return true;
}

void lemlib::Chassis::endMotion() {
    // move the "queue" forward 1
    this->motionRunning = this->motionQueued;
    this->motionQueued = false;

    // permit queued motion to run
    this->mutex.unlock();
}

void lemlib::Chassis::cancelMotion() {
    this->motionRunning = false;
    vex::this_thread::sleep_for(10); // give time for motion to stop
}

void lemlib::Chassis::cancelAllMotions() {
    this->motionRunning = false;
    this->motionQueued = false;
    vex::this_thread::sleep_for(10); // give time for motion to stop
}

bool lemlib::Chassis::isInMotion() const { return this->motionRunning; }

void lemlib::Chassis::resetLocalPosition() {
    float theta = this->getPose().theta;
    lemlib::setPose(lemlib::Pose(0, 0, theta), false);
}

void lemlib::Chassis::setLateralSettings(ControllerSettings settings) {
    lateralSettings = settings;
    lateralPID.setGains(settings.kP, settings.kI, settings.kD, settings.windupRange);
    lateralLargeExit.set(settings.largeError, settings.largeErrorTimeout);
    lateralSmallExit.set(settings.smallError, settings.smallErrorTimeout);
}

void lemlib::Chassis::setAngularSettings(ControllerSettings settings) {
    angularSettings = settings;
    angularPID.setGains(settings.kP, settings.kI, settings.kD, settings.windupRange);
    angularLargeExit.set(settings.largeError, settings.largeErrorTimeout);
    angularSmallExit.set(settings.smallError, settings.smallErrorTimeout);
}

lemlib::ControllerSettings lemlib::Chassis::getLateralSettings() const { return lateralSettings; }

lemlib::ControllerSettings lemlib::Chassis::getAngularSettings() const { return angularSettings; }

void lemlib::Chassis::setHorizontalDrift(float horizontalDrift) { drivetrain.horizontalDrift = horizontalDrift; }

float lemlib::Chassis::getHorizontalDrift() const { return drivetrain.horizontalDrift; }

void lemlib::Chassis::setBrakeMode(vex::brakeType mode) {
    this->brakeMode = mode;
    drivetrain.leftMotors->setStopping(mode);
    drivetrain.rightMotors->setStopping(mode);
}
