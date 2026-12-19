#pragma once
// Every motor, sensor, subsystem and chassis object on the robot. They are defined in src/robotPorts.cpp.
#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep
#include "lemlib/chassis/trackingWheel.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/distanceCorrection.hpp"

// controller
extern pros::Controller controller;

// drivetrain + odometry
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern pros::Imu imu;
extern pros::Rotation verticalEnc;
extern lemlib::TrackingWheel vertical;
extern lemlib::Chassis chassis;

// cascade
extern float stageCascade;
extern char c_LeftMotorPort, c_RightMotorPort, c_LeftMotor2Port, c_RightMotor2Port;
extern char rotationSensorPort, cascadeLimitSwitchPort;
extern cascade Cascade;

// claw
extern claw Claw;

// distance sensor odom correction
extern distanceCorrection DistCorrection;
// adds the field objects that block the distance sensors (call once, from initialize())
void addFieldObstacles();
