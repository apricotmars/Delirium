#include "main.h"
#include "robotPorts.hpp"                     // every motor, sensor and subsystem
#include "autonomous/autonomousRoutines.hpp"  // all the autons, plus the brain screen auton selector
// driver control (opcontrol) is in userController.cpp

// true = brain screen auton selector on.
// false = selector doesn't start and autonomous() always runs alternateAuton().
constexpr bool USE_AUTON_SELECTOR = true;

void initialize() {
    // custom auton selector (don't call pros::lcd::initialize() with it on, it would hide the selector)
    if (USE_AUTON_SELECTOR) {
        autonsRegister(chassis, &Cascade, &Claw);
        autonScreenStart();
    } else {
        pros::lcd::initialize(); // plain PROS text screen, otherwise the screen stays dark
    }

    chassis.calibrate(); // calibrate sensors (also zeroes the tracking wheels)
    Cascade.rotationSensor.reset_position();

    // AI vision sensor (see subsystems/aiVision.hpp)
    Vision.init();
    addFieldTags();
    // Background AprilTag corrections. Same rule as DistCorrection: only with odom in field coordinates.
    // Vision.startAuto();
    // Vision.setAutoEnabled(true);

    // automatic distance resets (see subsystems/distanceCorrection.hpp)
    addFieldObstacles();
    // Only turn auto on when odom is in field coordinates. closeAuton uses setPose(0,0,0), so not there.
    // DistCorrection.startAuto();
    // DistCorrection.setAutoEnabled(true);

    // telemetry thread (rate: lemlib::bufferedStdout().setRate(...), default 50, use 10 for bluetooth/wired)
    pros::Task screenTask([&]() {
        while (true) {
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            lemlib::telemetrySink()->info("Cascade kp: {} ki: {} deg: {} stage: {}", Cascade.pid.kp, Cascade.pid.ki,
                                          Cascade.rotationSensor.get_position() / 100.0f, stageCascade);
            // with the selector off, show the same info on the brain screen
            if (!USE_AUTON_SELECTOR) {
                lemlib::Pose pose = chassis.getPose();
                pros::lcd::print(0, "X: %.2f", pose.x);
                pros::lcd::print(1, "Y: %.2f", pose.y);
                pros::lcd::print(2, "Theta: %.2f", pose.theta);
                pros::lcd::print(3, "Cascade deg: %.1f  stage: %.0f", Cascade.getHeight(), stageCascade);
            }
            pros::delay(50);
        }
    });
}

void disabled() {}
void competition_initialize() {}

// path for pure pursuit (must be outside a function). '.' replaced with '_' to make c++ happy
ASSET(example_txt);

// The alternate auton: runs when the selector is off, and on controller runs (Timed Run / skills) when it's on.
// Swap in farAuton / SkillsAuton / playoffAuton as needed.
// ALTERNATE_ROUTE: its route preview for the Robot info screen (nullptr = raw odom), e.g. &SKILLS_ROUTE for SkillsAuton.
const AutonRoute* const ALTERNATE_ROUTE = nullptr;
void alternateAuton() { closeAuton(chassis, &Cascade, &Claw); }

void autonomous() {
    if (!USE_AUTON_SELECTOR) {
        alternateAuton();
    } else if (autonFromController()) {
        autonShowInfo(ALTERNATE_ROUTE); // started from the controller: show odom / field spot / motor temps
        alternateAuton();
    } else {
        autonRunPicked();
    }
}
