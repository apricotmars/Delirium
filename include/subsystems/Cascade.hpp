#pragma once
#include "pros/motors.hpp"
#include "pros/rotation.hpp"
#include "pros/adi.hpp"
#include "pid.hpp"
#include "pros/rtos.hpp"
#include <cstdlib>
#include <cmath>

// Cascade lift: four motors (two per side), a rotation sensor for height, and a limit switch at the bottom.
// The limit switch goes in a 3-wire (ADI) port on the brain, 'A' through 'H'.
// Whenever the switch is pressed, the rotation sensor is reset to 0, so the cascade
// re-zeroes itself every time it bottoms out. While pressed, the cascade won't drive further down.
class cascade {
    pros::Motor leftMotor;
    pros::Motor rightMotor;
    pros::Motor leftMotor2;
    pros::Motor rightMotor2;
    pros::adi::DigitalIn limitSwitch;
    pros::Task* limitSwitchTask = nullptr; // started the first time the cascade is used

    // Watches the limit switch and zeroes the rotation sensor once it has been pressed for
    // ZERO_DELAY_MS. The cascade comes down fast and keeps settling for a moment after it hits
    // the switch, so waiting lets the rotation sensor stop moving before we zero it.
    void limitSwitchLoop() {
        uint32_t pressedSince = 0; // when the switch was first pressed (0 = not pressed)
        while (true) {
            if (limitSwitch.get_value()) {
                uint32_t now = pros::millis();
                if (pressedSince == 0) pressedSince = now == 0 ? 1 : now;
                if (now - pressedSince >= ZERO_DELAY_MS) {
                    rotationSensor.reset_position();
                }
            } else {
                pressedSince = 0;
            }
            pros::delay(10);
        }
    }

    public:
    static constexpr float DEFAULT_TIMEOUT = 1600; // in ms
    // how long the limit switch has to stay pressed before the rotation sensor is zeroed (ms)
    static constexpr uint32_t ZERO_DELAY_MS = 1000;

    PID& pid;
    pros::Rotation rotationSensor;

    cascade(char port1, char port2, char port3, char limitSwitchPort, PID& pid, char port4, char port5)
        : leftMotor(port1), rightMotor(port2), leftMotor2(port4), rightMotor2(port5), limitSwitch(limitSwitchPort), pid(pid), rotationSensor(port3) {}

    // Starts the background task that zeroes the cascade when the limit switch is hit.
    // Called automatically the first time the cascade moves; you can also call it in initialize().
    // (Tasks can't be started from a global constructor, which is why this isn't done there.)
    void startAutoZero() {
        if (limitSwitchTask == nullptr) {
            limitSwitchTask = new pros::Task([this] { limitSwitchLoop(); }, "cascade auto-zero");
        }
    }

    // True while the cascade is sitting on the limit switch (at the bottom).
    bool atBottom() {
        return limitSwitch.get_value();
    }

    // Current cascade height in DEGREES of the rotation sensor (the same units as heights[] below).
    // The sensor itself reports centidegrees (100 = 1 degree), so this divides by 100.
    float getHeight() {
        return rotationSensor.get_position() / 100.0f;
    }

    // Number of stages in heights[], and the target (in degrees) for one of them. NAN if the stage doesn't exist.
    int stageCount() const { return sizeof(heights) / sizeof(heights[0]); }
    float getStageHeight(int stage) const {
        if (stage < 0 || stage >= stageCount()) return NAN;
        return heights[stage];
    }

    void raiseCascade(float rpm) {
        startAutoZero();

        // Don't drive down into the limit switch once we're at the bottom
        if (rpm < 0 && limitSwitch.get_value()) {
            rpm = 0;
        }

        leftMotor.move(rpm);
        rightMotor.move(-rpm);
        leftMotor2.move(rpm);
        rightMotor2.move(-rpm);
    }

    /*
    starts at stage 0, 1, 2, 3...
    will go up to the stage you give it using PID 
    uses a task so it doesn't have to wait for the PID to continue driving
    timeout (ms) is optional; defaults to DEFAULT_TIMEOUT (1600 ms)
    */
void goToStage(int stage, bool &rising, float timeout = DEFAULT_TIMEOUT, float maxSpeed = 200) {
    rising = true;

    pros::Task([this, stage, &rising, timeout, maxSpeed] {
        float startTime = pros::millis();
        while (true) {
            // Convert centidegrees to degrees
            float currentHeight = rotationSensor.get_position() / 100.0f;
            float heightDiff = heights[stage] - currentHeight;

            // Reached target (10 degrees threshold)
            if (std::abs(heightDiff) <= 10.0f) {
                break;
            }

            // Timed out
            if (pros::millis() - startTime >= timeout) {
                break;
            }

            // PID output, limited to maxSpeed in both directions
            float output = pid.calculatePID(heights[stage], currentHeight);
            output = std::clamp(output, -maxSpeed, maxSpeed);
            raiseCascade(output);

            pros::delay(20);
        }

        raiseCascade(0);
        rising = false;
    });
}

    private:

    // maximum and min safe height of cascade (in degrees)
    const float maxHeight = 0;
    const float minHeight = 0;

    // Stores all stage targets in DEGREES (200500 centidegrees = 2005.0 degrees)
    // Make sure to tune remaining stages in degree values (e.g., 30.0, 60.0, 90.0)
    //index 3 is skills auton start
    const float heights[9] = {0.0f, 700.0f, 1200.0f, 200.0f, 2000.0f, 500.0f, 3000.0f,150.0f,4000.0f};
};