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
        lemlib::MoveToPoseParams params;
};

int task(void* arg) {
    // copy the arguments off the heap, then run the motion in this thread
    Args* heap = static_cast<Args*>(arg);
    Args a = *heap;
    delete heap;
    a.chassis->moveToPose(a.x, a.y, a.theta, a.timeout, a.params, false);
    return 0;
}
} // namespace

void lemlib::Chassis::moveToPose(float x, float y, float theta, int timeout, MoveToPoseParams params, bool async) {
    if (!this->requestMotionStart()) return;
    // if the function is async, run it in a new thread
    if (async) {
        vex::thread thread(task, new Args {this, x, y, theta, DriveSide::LEFT, timeout, params});
        this->endMotion();
        vex::this_thread::sleep_for(10); // delay to give the thread time to start
        return;
    }

    // reset PIDs and exit conditions
    lateralPID.reset();
    lateralLargeExit.reset();
    lateralSmallExit.reset();
    angularPID.reset();
    angularLargeExit.reset();
    angularSmallExit.reset();

    // calculate target pose in standard form
    Pose target(x, y, PI / 2 - degToRad(theta));
    if (!params.forwards) target.theta = fmodf(target.theta + PI, 2 * PI); // backwards movement

    // use global horizontalDrift is horizontalDrift is 0
    if (params.horizontalDrift == 0) params.horizontalDrift = drivetrain.horizontalDrift;

    // initialize vars used between iterations
    Pose lastPose = getPose();
    distTraveled = 0;
    Timer timer(timeout);
    bool close = false;
    bool lateralSettled = false;
    bool prevSameSide = false;
    float prevLateralOut = 0; // previous lateral power
    float prevAngularOut = 0; // previous angular power

    // main loop
    while (!timer.isDone() &&
           ((!lateralSettled || (!angularLargeExit.getExit() && !angularSmallExit.getExit())) || !close) &&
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

        // check if the lateral controller has settled
        if (lateralLargeExit.getExit() && lateralSmallExit.getExit()) lateralSettled = true;

        // calculate the carrot point
        Pose carrot = target - Pose(cosf(target.theta), sinf(target.theta)) * params.lead * distTarget;
        if (close) carrot = target; // settling behavior

        // calculate if the robot is on the same side as the carrot point
        const bool robotSide =
            (pose.y - target.y) * -sinf(target.theta) <= (pose.x - target.x) * cosf(target.theta) + params.earlyExitRange;
        const bool carrotSide = (carrot.y - target.y) * -sinf(target.theta) <=
                                (carrot.x - target.x) * cosf(target.theta) + params.earlyExitRange;
        const bool sameSide = robotSide == carrotSide;
        // exit if close
        if (!sameSide && prevSameSide && close && params.minSpeed != 0) break;
        prevSameSide = sameSide;

        // calculate error
        const float adjustedRobotTheta = params.forwards ? pose.theta : pose.theta + PI;
        const float angularError =
            close ? angleError(adjustedRobotTheta, target.theta) : angleError(adjustedRobotTheta, pose.angle(carrot));
        float lateralError = pose.distance(carrot);
        // only use cos when settling
        // otherwise just multiply by the sign of cos
        // maxSlipSpeed takes care of lateralOut
        if (close) lateralError *= cosf(angleError(pose.theta, pose.angle(carrot)));
        else lateralError *= sgn(cosf(angleError(pose.theta, pose.angle(carrot))));

        // update exit conditions
        lateralSmallExit.update(lateralError);
        lateralLargeExit.update(lateralError);
        angularSmallExit.update(radToDeg(angularError));
        angularLargeExit.update(radToDeg(angularError));

        // get output from PIDs
        float lateralOut = lateralPID.update(lateralError);
        float angularOut = angularPID.update(radToDeg(angularError));

        // apply restrictions on angular speed
        angularOut = clamp(angularOut, -params.maxSpeed, params.maxSpeed);

        // apply restrictions on lateral speed
        lateralOut = clamp(lateralOut, -params.maxSpeed, params.maxSpeed);

        // constrain lateral output by max accel
        if (!close) lateralOut = slew(lateralOut, prevLateralOut, lateralSettings.slew);

        // constrain lateral output by the max speed it can travel at without
        // slipping
        const float radius = 1 / fabsf(getCurvature(pose, carrot));
        const float maxSlipSpeed(sqrtf(params.horizontalDrift * radius * 9.8f));
        lateralOut = clamp(lateralOut, -maxSlipSpeed, maxSlipSpeed);
        // prioritize angular movement over lateral movement
        const float overturn = fabsf(angularOut) + fabsf(lateralOut) - params.maxSpeed;
        if (overturn > 0) lateralOut -= lateralOut > 0 ? overturn : -overturn;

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
