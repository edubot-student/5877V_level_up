// The implementation below is mostly based off of
// the document written by Dawgma
// Here is a link to the original document
// https://www.chiefdelphi.com/uploads/default/original/3X/b/e/be0e06de00e07db66f97686505c3f4dde2e332dc.pdf

#include <math.h>
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/util.hpp"

namespace {
struct Args {
        lemlib::Chassis* chassis;
        lemlib::Path path;
        float lookahead;
        int timeout;
        bool forwards;
};

int task(void* arg) {
    // copy the arguments off the heap, then run the motion in this thread
    Args* heap = static_cast<Args*>(arg);
    Args a = *heap;
    delete heap;
    a.chassis->follow(a.path, a.lookahead, a.timeout, a.forwards, false);
    return 0;
}

lemlib::Pose toPose(const lemlib::PathPoint& point) { return lemlib::Pose(point.x, point.y, point.speed); }

/**
 * @brief find the closest point on the path to the robot
 *
 * @return int index to the closest point
 */
int findClosest(lemlib::Pose pose, const lemlib::Path& path) {
    int closestPoint = 0;
    float closestDist = INFINITY;

    // loop through all path points
    for (size_t i = 0; i < path.size; i++) {
        const float dist = pose.distance(toPose(path.points[i]));
        if (dist < closestDist) { // new closest point
            closestDist = dist;
            closestPoint = i;
        }
    }

    return closestPoint;
}

/**
 * @brief Function that finds the intersection point between a circle and a line
 *
 * @param p1 start point of the line
 * @param p2 end point of the line
 * @param pose position of the robot
 * @param lookaheadDist radius of the circle
 * @return float how far along the line the intersection is, from 0 to 1. -1 if there is none
 */
float circleIntersect(lemlib::Pose p1, lemlib::Pose p2, lemlib::Pose pose, float lookaheadDist) {
    // calculations
    // uses the quadratic formula to calculate intersection points
    lemlib::Pose d = p2 - p1;
    lemlib::Pose f = p1 - pose;
    float a = d * d;
    float b = 2 * (f * d);
    float c = (f * f) - lookaheadDist * lookaheadDist;
    float discriminant = b * b - 4 * a * c;

    // if a possible intersection was found
    if (discriminant >= 0) {
        discriminant = sqrtf(discriminant);
        float t1 = (-b - discriminant) / (2 * a);
        float t2 = (-b + discriminant) / (2 * a);

        // prioritize further down the path
        if (t2 >= 0 && t2 <= 1) return t2;
        else if (t1 >= 0 && t1 <= 1) return t1;
    }

    // no intersection found
    return -1;
}

/**
 * @brief returns the lookahead point
 *
 * @param lastLookahead - the last lookahead point
 * @param pose - the current position of the robot
 * @param path - the path to follow
 * @param closest - the index of the point closest to the robot
 * @param lookaheadDist - the lookahead distance of the algorithm
 */
lemlib::Pose lookaheadPoint(lemlib::Pose lastLookahead, lemlib::Pose pose, const lemlib::Path& path, int closest,
                            float lookaheadDist) {
    // optimizations applied:
    // only consider intersections that have an index greater than or equal to the point closest
    // to the robot
    // and intersections that have an index greater than or equal to the index of the last
    // lookahead point
    const int start = closest > int(lastLookahead.theta) ? closest : int(lastLookahead.theta);
    for (int i = start; i < int(path.size) - 1; i++) {
        lemlib::Pose lastPathPose = toPose(path.points[i]);
        lemlib::Pose currentPathPose = toPose(path.points[i + 1]);

        float t = circleIntersect(lastPathPose, currentPathPose, pose, lookaheadDist);

        if (t != -1) {
            lemlib::Pose lookahead = lastPathPose.lerp(currentPathPose, t);
            lookahead.theta = i;
            return lookahead;
        }
    }

    // robot deviated from path, use last lookahead point
    return lastLookahead;
}

/**
 * @brief Get the curvature of a circle that intersects the robot and the lookahead point
 *
 * @param pose the position of the robot
 * @param heading the heading of the robot
 * @param lookahead the lookahead point
 * @return float curvature
 */
float findLookaheadCurvature(lemlib::Pose pose, float heading, lemlib::Pose lookahead) {
    pose.theta = heading;
    return lemlib::getCurvature(pose, lookahead);
}
} // namespace

void lemlib::Chassis::follow(const Path& path, float lookahead, int timeout, bool forwards, bool async) {
    if (!this->requestMotionStart()) return;
    // if the function is async, run it in a new thread
    if (async) {
        vex::thread thread(task, new Args {this, path, lookahead, timeout, forwards});
        this->endMotion();
        vex::this_thread::sleep_for(10); // delay to give the thread time to start
        return;
    }

    if (path.points == nullptr || path.size == 0) {
        // set distTraveled to -1 to indicate that the function has finished
        distTraveled = -1;
        // give the mutex back
        this->endMotion();
        return;
    }
    Pose pose = this->getPose(true);
    Pose lastPose = pose;
    Pose lookaheadPose(0, 0, 0);
    Pose lastLookahead = toPose(path.points[0]);
    lastLookahead.theta = 0;
    float curvature;
    float targetVel;
    int closestPoint;
    float prevVel = 0;
    distTraveled = 0;

    // loop until the robot is within the end tolerance
    for (int i = 0; i < timeout / 10 && this->motionRunning; i++) {
        // get the current position of the robot
        pose = this->getPose(true);
        if (!forwards) pose.theta -= PI;

        // update completion vars
        distTraveled += pose.distance(lastPose);
        lastPose = pose;

        // find the closest point on the path to the robot
        closestPoint = findClosest(pose, path);
        // if the robot is at the end of the path, then stop
        if (path.points[closestPoint].speed == 0) break;

        // find the lookahead point
        lookaheadPose = lookaheadPoint(lastLookahead, pose, path, closestPoint, lookahead);
        lastLookahead = lookaheadPose; // update last lookahead position

        // get the curvature of the arc between the robot and the lookahead point
        float curvatureHeading = PI / 2 - pose.theta;
        curvature = findLookaheadCurvature(pose, curvatureHeading, lookaheadPose);

        // get the target velocity of the robot
        targetVel = path.points[closestPoint].speed;
        targetVel = slew(targetVel, prevVel, lateralSettings.slew);
        prevVel = targetVel;

        // calculate target left and right velocities
        float targetLeftVel = targetVel * (2 + curvature * drivetrain.trackWidth) / 2;
        float targetRightVel = targetVel * (2 - curvature * drivetrain.trackWidth) / 2;

        // ratio the speeds to respect the max speed
        float ratio = fmaxf(fabsf(targetLeftVel), fabsf(targetRightVel)) / 127;
        if (ratio > 1) {
            targetLeftVel /= ratio;
            targetRightVel /= ratio;
        }

        // move the drivetrain
        if (forwards) {
            moveMotors(drivetrain.leftMotors, targetLeftVel);
            moveMotors(drivetrain.rightMotors, targetRightVel);
        } else {
            moveMotors(drivetrain.leftMotors, -targetRightVel);
            moveMotors(drivetrain.rightMotors, -targetLeftVel);
        }

        vex::this_thread::sleep_for(10);
    }

    // stop the robot
    moveMotors(drivetrain.leftMotors, 0);
    moveMotors(drivetrain.rightMotors, 0);
    // set distTraveled to -1 to indicate that the function has finished
    distTraveled = -1;
    // give the mutex back
    this->endMotion();
}
