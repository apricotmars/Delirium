#pragma once
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include <cmath>

// =====================================================================
// DRIVE FORWARD / BACKWARD BY A DISTANCE
// ---------------------------------------------------------------------
// Drives straight along the line the robot is facing, using odometry.
// It reads the current pose, projects a target point `inches` ahead along the
// robot's heading (or behind it, if inches is negative), and moveToPoint()s there.
//
//   driveForward(chassis, 24, 100);       // 24 in forward at speed 100 (0-127)
//   driveForward(chassis, -12, 60);       // 12 in backward at speed 60
//   driveBackward(chassis, 12, 60);       // same thing
//   driveForward(chassis, 24, 127, 1500); // custom timeout (ms)
//
// Heading convention ids lemlib's: 0 deg = +y, 90 deg = +x, so the target is
//   x + d*sin(theta), y + d*cos(theta)
// Works in any odom frame (field coords or setPose(0,0,0)), since it is relative to the current pose.
// =====================================================================

// Rough timeout if none is given: 2 s base + 40 ms per inch, longer at low speed.
inline int driveDefaultTimeout(float inches, float velocity) {
    float speed = std::fmax(std::fabs(velocity), 20.0f);
    return (int)(2000 + std::fabs(inches) * 40.0f * (127.0f / speed));
}

// inches: positive = forward, negative = backward.
// velocity: max motor speed, 0-127 (the sign is ignored; direction comes from inches).
// timeout: ms, or -1 to pick one from the distance and speed.
// async: false (default) waits until the move is done, like the rest of the autons.
inline void driveForward(lemlib::Chassis& chassis, float inches, float velocity, int timeout = -1,
                         bool async = false) {
    if (inches == 0) return;
    if (timeout < 0) timeout = driveDefaultTimeout(inches, velocity);

    lemlib::Pose p = chassis.getPose();             // theta in degrees
    float h = p.theta * (float)M_PI / 180.0f;
    float tx = p.x + inches * std::sin(h);
    float ty = p.y + inches * std::cos(h);

    lemlib::MoveToPointParams params;
    params.forwards = inches > 0;                  // backwards: robot keeps facing the same way
    params.maxSpeed = std::fmin(std::fabs(velocity), 127.0f);
    chassis.moveToPoint(tx, ty, timeout, params, async);
}

// Same as driveForward with a negative distance. inches should be positive here.
inline void driveBackward(lemlib::Chassis& chassis, float inches, float velocity, int timeout = -1,
                          bool async = false) {
    driveForward(chassis, -std::fabs(inches), velocity, timeout, async);
}
