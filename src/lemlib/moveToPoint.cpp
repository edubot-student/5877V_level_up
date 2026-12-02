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
        lemlib::MoveToPointParams params;
};

int task(void* arg) {
    // copy the arguments off the heap, then run the motion in this thread
    Args* heap = static_cast<Args*>(arg);
    Args a = *heap;
    delete heap;
    a.chassis->moveToPoint(a.x, a.y, a.timeout, a.params, false);
    return 0;
}
} // namespace

void lemlib::Chassis::moveToPoint(float x, float y, int timeout, MoveToPointParams params, bool async) {
    params.earlyExitRange = fabsf(params.earlyExitRange);
    if (!this->requestMotionStart()) return;
    // if the function is async, run it in a new thread
    if (async) {
        vex::thread thread(task, new Args {this, x, y, 0, DriveSide::LEFT, timeout, params});
        this->endMotion();
        vex::this_thread::sleep_for(10); // delay to give the thread time to start
        return;
    }

    // reset PIDs and exit conditions
    lateralPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();
    angularPID.reset();

    // initialize vars used between iterations
    Pose lastPose = getPose();
    distTraveled = 0;
    Timer timer(timeout);
    bool close = false;
    float prevLateralOut = 0; // previous lateral power
    float prevAngularOut = 0; // previous angular power
    bool first = true;
    bool prevSide = false;

    // calculate target pose in standard form
    Pose target(x, y);
    target.theta = lastPose.angle(target);

    // main loop
    while (!timer.isDone() && ((!lateralSmallExit.getExit() && !lateralLargeExit.getExit()) || !close) &&
           this->motionRunning) {
        // update position
        const Pose pose = getPose(true, true);

        // update distance traveled
        distTraveled += pose.distance(lastPose);
        lastPose = pose;

        // calculate distance to the target point
        const float distTarget = pose.distance(target);

        // check if the robot is close enough to the target to start settling
        if (distTarget < 7.5f && close == false) {
            close = true;
            params.maxSpeed = fmaxf(fabsf(prevLateralOut), 60);
        }

        // motion chaining
        const bool side =
            (pose.y - target.y) * -sinf(target.theta) <= (pose.x - target.x) * cosf(target.theta) + params.earlyExitRange;
        if (first) prevSide = side;
        first = false;
        const bool sameSide = side == prevSide;
        // exit if close
        if (!sameSide && params.minSpeed != 0) break;
        prevSide = side;

        // calculate error
        const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + PI;
        const float angularError = angleError(adjustedRobotTheta, pose.angle(target));
        float lateralError = pose.distance(target) * cosf(angleError(pose.theta, pose.angle(target)));

        // update exit conditions
        lateralSmallExit.update(lateralError);
        lateralLargeExit.update(lateralError);

        // get output from PIDs
        float lateralOut = lateralPID.update(lateralError);
        float angularOut = angularPID.update(radToDeg(angularError));
        if (close) angularOut = 0;

        // apply restrictions on angular speed
        angularOut = clamp(angularOut, -params.maxSpeed, params.maxSpeed);
        angularOut = slew(angularOut, prevAngularOut, angularSettings.slew);

        // apply restrictions on lateral speed
        lateralOut = clamp(lateralOut, -params.maxSpeed, params.maxSpeed);
        // constrain lateral output by max accel
        // but not for decelerating, since that would interfere with settling
        if (!close) lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

        // prevent moving in the wrong direction
        if (params.forwards && !close) lateralOut = fmaxf(lateralOut, 0);
        else if (!params.forwards && !close) lateralOut = fminf(lateralOut, 0);

        // constrain lateral output by the minimum speed
        if (params.forwards && lateralOut < fabsf(params.minSpeed) && lateralOut > 0) lateralOut = fabsf(params.minSpeed);
        if (!params.forwards && -lateralOut < fabsf(params.minSpeed) && lateralOut < 0)
            lateralOut = -fabsf(params.minSpeed);

        // overcome friction
        lateralOut = applyMinOutput(lateralOut, lateralError, lateralSettings.minOutput, lateralSettings.smallError);

        // update previous output
        prevAngularOut = angularOut;
        prevLateralOut = lateralOut;

        // ratio the speeds to respect the max speed
        float leftPower = lateralOut + angularOut;
        float rightPower = lateralOut - angularOut;
        const float ratio = fmaxf(fabsf(leftPower), fabsf(rightPower)) / params.maxSpeed;
        if (ratio > 1) {
            leftPower /= ratio;
            rightPower /= ratio;
        }

        // move the drivetrain
        moveMotors(drivetrain.leftMotors, leftPower);
        moveMotors(drivetrain.rightMotors, rightPower);

        // delay to save resources
        vex::this_thread::sleep_for(10);
    }

    // stop the drivetrain
    moveMotors(drivetrain.leftMotors, 0);
    moveMotors(drivetrain.rightMotors, 0);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    this->endMotion();
}