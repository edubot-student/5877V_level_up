#include <math.h>
#include <stdlib.h>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/timer.hpp"
#include "lemlib/util.hpp"

namespace {
struct Args {
        lemlib::Chassis* chassis;
        float x, y, theta;
        lemlib::DriveSide lockedSide;
        int timeout;
        lemlib::SwingToPointParams params;
};

int task(void* arg) {
    // copy the arguments off the heap, then run the motion in this thread
    Args* heap = static_cast<Args*>(arg);
    Args a = *heap;
    delete heap;
    a.chassis->swingToPoint(a.x, a.y, a.lockedSide, a.timeout, a.params, false);
    return 0;
}
} // namespace

void lemlib::Chassis::swingToPoint(float x, float y, DriveSide lockedSide, int timeout, SwingToPointParams params, bool async) {
    params.minSpeed = fabsf(params.minSpeed);
    if (!this->requestMotionStart()) return;
    // if the function is async, run it in a new thread
    if (async) {
        vex::thread thread(task, new Args {this, x, y, 0, lockedSide, timeout, params});
        this->endMotion();
        vex::this_thread::sleep_for(10); // delay to give the thread time to start
        return;
    }
    float targetTheta;
    float deltaTheta;
    float motorPower;
    float prevMotorPower = 0;
    float startTheta = getPose().theta;
    bool settling = false;
    bool first = true;
    float prevRawDeltaTheta = 0;
    float prevDeltaTheta = 0;
    distTraveled = 0;
    Timer timer(timeout);
    angularLargeExit.reset();
    angularSmallExit.reset();
    angularPID.reset();
    // hold the locked side of the drivetrain in place
    vex::motor_group* lockedMotors = (lockedSide == DriveSide::LEFT) ? drivetrain.leftMotors : drivetrain.rightMotors;
    lockedMotors->setStopping(vex::brakeType::hold);

    // main loop
    while (!timer.isDone() && !angularLargeExit.getExit() && !angularSmallExit.getExit() && this->motionRunning) {
        // update variables
        Pose pose = getPose();
        pose.theta = (params.forwards) ? fmodf(pose.theta, 360) : fmodf(pose.theta - 180, 360);

        // update completion vars
        distTraveled = fabsf(angleError(pose.theta, startTheta, false));

        targetTheta = fmodf(radToDeg(PI / 2 - atan2f(y - pose.y, x - pose.x)), 360);

        // check if settling
        const float rawDeltaTheta = angleError(targetTheta, pose.theta, false);
        if (first) prevRawDeltaTheta = rawDeltaTheta;
        if (sgn(rawDeltaTheta) != sgn(prevRawDeltaTheta)) settling = true;
        prevRawDeltaTheta = rawDeltaTheta;

        // calculate deltaTheta
        if (settling) deltaTheta = angleError(targetTheta, pose.theta, false);
        else deltaTheta = angleError(targetTheta, pose.theta, false, params.direction);
        if (first) prevDeltaTheta = deltaTheta;
        first = false;

        // motion chaining
        if (params.minSpeed != 0 && fabsf(deltaTheta) < params.earlyExitRange) break;
        if (params.minSpeed != 0 && sgn(deltaTheta) != sgn(prevDeltaTheta)) break;

        // calculate the speed
        motorPower = angularPID.update(deltaTheta);
        angularLargeExit.update(deltaTheta);
        angularSmallExit.update(deltaTheta);

        // cap the speed
        if (motorPower > params.maxSpeed) motorPower = params.maxSpeed;
        else if (motorPower < -params.maxSpeed) motorPower = -params.maxSpeed;
        if (fabsf(deltaTheta) > 20) motorPower = slew(motorPower, prevMotorPower, angularSettings.slew);
        if (motorPower < 0 && motorPower > -params.minSpeed) motorPower = -params.minSpeed;
        else if (motorPower > 0 && motorPower < params.minSpeed) motorPower = params.minSpeed;
        // overcome friction
        motorPower = applyMinOutput(motorPower, deltaTheta, angularSettings.minOutput, angularSettings.smallError);
        prevMotorPower = motorPower;

        // move the drivetrain
        lockedMotors->stop();
        if (lockedSide == DriveSide::LEFT) moveMotors(drivetrain.rightMotors, -motorPower);
        else moveMotors(drivetrain.leftMotors, motorPower);

        vex::this_thread::sleep_for(10);
    }

    // restore the brake mode of the locked side
    lockedMotors->setStopping(this->brakeMode);
    // stop the drivetrain
    moveMotors(drivetrain.leftMotors, 0);
    moveMotors(drivetrain.rightMotors, 0);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}
