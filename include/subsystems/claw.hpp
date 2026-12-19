#pragma once
#include <atomic>
#include <cmath>
#include <cstdint>
#include <functional>
#include "pros/adi.hpp"
#include "subsystems/cascade.hpp"
#include "pros/distance.hpp"
#include "pros/rtos.hpp"

// Pneumatic claw: one solenoid on a 3-wire (ADI) port on the brain, 'A' through 'H'.
// extended = solenoid on (HIGH), retracted = solenoid off (LOW).
// If the claw opens when it should close, flip the plumbing or pass reversed = true.
//
// Auto-close: a distance sensor (smart port) looks into the claw. When auto-close is on and
// the claw is open, it closes the claw as soon as a pin is seen closer than autoCloseDistanceMM.
//   Claw.setAutoClose(true);   // turn it on
//   Claw.setAutoClose(false);  // turn it off
// After it closes, it won't close again until the claw has been opened AND the sensor sees
// nothing close (so opening the claw to drop a pin doesn't instantly re-grab it).
//
// Speed-based trigger distance: the faster the robot drives, the earlier the claw starts closing
// (the piston takes time to fire, so at speed the pin would otherwise overshoot):
//   trigger distance (mm) = autoCloseDistanceMM + speedKp * |robot velocity|
// The velocity comes from the function you pass in the constructor (e.g. drive motor RPM).
//
// Lift after pickup: once the sensor closes the claw, it waits liftDelayMs and then raises the
// cascade to stage 5 (liftStage). Pick a different stage per call with setAutoClose(true, stage).
class claw {
    pros::adi::DigitalOut piston;
    char adiPort;
    bool reversed;
    std::atomic<bool> extended{false};

    pros::Distance distanceSensor;
    pros::Task* autoCloseTask = nullptr;   // started the first time auto-close is turned on
    std::atomic<bool> autoCloseEnabled{false};
    std::atomic<bool> autoClosed{false};      // true while the claw is closed because the sensor closed it
    std::atomic<bool> autoCloseEvent{false};  // set each time the sensor closes the claw, cleared when read

    cascade* lift = nullptr;                  // cascade to raise after a pickup (nullptr = don't lift)
    std::function<float()> getVelocity;       // robot speed (any units; speedKp converts it to mm)
    std::atomic<int> nextLiftStage{-1};       // stage for the next pickup (-1 = use liftStage)
    bool liftRisingInternal = false;          // used when no external "rising" flag is given
    bool* liftRising = &liftRisingInternal;   // goToStage writes this while the cascade is moving

    // waits liftDelayMs (in its own task so the sensor loop keeps running), then raises the cascade
    void liftAfterPickup() {
        if (lift == nullptr || !liftAfterPickupEnabled) return;
        int stage = nextLiftStage.load();
        if (stage < 0) stage = liftStage;
        pros::Task([this, stage] {
            pros::delay(liftDelayMs);
            if (isClosed()) lift->goToStage(stage, *liftRising);  // skip if the claw was opened meanwhile
        }, "claw lift");
    }
    void write() {
        piston.set_value(extended != reversed);
        if (!isClosed()) autoClosed = false;  // opening the claw (any way) clears the auto-close flag
    }

    bool isClosed() const { return extended == closeExtends; }

    // Background loop. Runs forever once started; does nothing while auto-close is off.
    void autoCloseLoop() {
        bool armed = true;   // allowed to close on the next pin it sees
        int nearTimeMs = 0;  // how long the pin has been continuously seen close

        while (true) {
            if (!autoCloseEnabled || isClosed()) {
                // claw is closed (or we're off): wait for it to open + clear before closing again
                if (isClosed()) armed = false;
                nearTimeMs = 0;
            } else {
                std::int32_t mm = distanceSensor.get_distance();
                // PROS_ERR / 9999 / 0 = unplugged, nothing seen, or bad reading
                bool valid = mm > 0 && mm < 9999;
                int triggerMM = getTriggerDistance();
                bool near = valid && mm <= triggerMM;

                if (!near) {
                    nearTimeMs = 0;
                    // only re-arm once the pin has clearly left (hysteresis stops flicker)
                    if (!valid || mm > triggerMM + rearmMarginMM) armed = true;
                } else if (armed) {
                    nearTimeMs += loopDelayMs;
                    if (nearTimeMs >= confirmTimeMs) {
                        close();
                        autoClosed = true;
                        autoCloseEvent = true;
                        armed = false;
                        nearTimeMs = 0;
                        liftAfterPickup();
                    }
                }
            }
            pros::delay(loopDelayMs);
        }
    }

public:
    // ---------------- auto-close tuning (change these freely) ----------------
    int autoCloseDistanceMM = 60;  // base trigger distance when the robot is stopped (mm)
    float speedKp = 0.0f;          // mm of extra trigger distance per unit of robot velocity
    int maxAutoCloseDistanceMM = 400; // cap on the speed-adjusted trigger distance (mm)
    // ---------------- lift after pickup ----------------
    bool liftAfterPickupEnabled = true; // raise the cascade after the sensor closes the claw
    int liftDelayMs = 65;         // wait this long after closing before lifting (ms)
    int liftStage = 5;             // default stage to lift to
    int rearmMarginMM = 200;        // pin must move this much farther than the trigger distance before it can trigger again
    int confirmTimeMs = 20;        // pin must be seen this long before closing (filters out noise; 0 = instant)
    int loopDelayMs = 10;          // how often the sensor is checked
    bool closeExtends = false;     // false: retract() closes the claw, extend() opens it. Set true if that's ever flipped

    // port: 3-wire port for the solenoid ('A'-'H'). distancePort: smart port for the distance sensor.
    // lift: cascade to raise after a pickup (nullptr = don't lift).
    // speedKp: extra trigger distance (mm) per unit of velocity; velocity: returns the robot's speed.
    // startExtended: where the claw goes when the program starts
    claw(char port, std::uint8_t distancePort, cascade* lift = nullptr, float speedKp = 0.0f,
         std::function<float()> velocity = nullptr, bool startExtended = false, bool reversed = false)
        : piston(port, startExtended != reversed), adiPort(port), reversed(reversed), extended(startExtended),
          distanceSensor(distancePort), lift(lift), getVelocity(velocity), speedKp(speedKp) {}

    // Current trigger distance: autoCloseDistanceMM + speedKp * |velocity|, capped at maxAutoCloseDistanceMM.
    int getTriggerDistance() {
        float v = getVelocity ? std::fabs(getVelocity()) : 0.0f;
        int d = autoCloseDistanceMM + static_cast<int>(speedKp * v);
        return d > maxAutoCloseDistanceMM ? maxAutoCloseDistanceMM : d;
    }

    void setCascade(cascade* c) { lift = c; }
    void setVelocitySource(std::function<float()> velocity) { getVelocity = velocity; }
    // Optional: share the "cascade is moving" flag with driver control so it doesn't fight the lift.
    void setLiftRisingFlag(bool& rising) { liftRising = &rising; }

    // extends piston
    void extend() {
        extended = true;
        write();
    }
    // retracts piston
    void retract() {
        extended = false;
        write();
    }
    void set(bool extend) { extend ? this->extend() : retract(); }
    void toggle() { set(!extended); }

    void close() { set(closeExtends); }
    void open() { set(!closeExtends); }

    // Turn auto-close on or off. Safe to call as often as you like (e.g. from a button).
    // liftToStage (optional): stage to raise the cascade to after a pickup. Leave out for liftStage (5).
    void setAutoClose(bool on, int liftToStage = -1) {
        nextLiftStage = liftToStage;
        if (on && autoCloseTask == nullptr) {
            autoCloseTask = new pros::Task([this] { autoCloseLoop(); }, "claw auto-close");
        }
        autoCloseEnabled = on;
    }
    void toggleAutoClose() { setAutoClose(!autoCloseEnabled); }
    bool isAutoCloseOn() const { return autoCloseEnabled; }

    // True while the claw is closed because the distance sensor closed it.
    // Goes back to false as soon as the claw is opened. A manual close() does NOT make this true.
    //   if (Claw.getAutoClose()) { /* holding a pin it grabbed by itself */ }
    bool getAutoClose() const { return autoClosed; }

    // True ONCE each time the sensor closes the claw, then false until it auto-closes again.
    // Good for one-shot reactions, e.g. rumbling the controller:
    //   if (Claw.autoClosedJustNow()) master.rumble(".");
    bool autoClosedJustNow() { return autoCloseEvent.exchange(false); }

    // Is the claw closed right now (by anything: button, auton, or auto-close)?
    bool isClawClosed() const { return isClosed(); }

    // change the trigger distance at runtime (mm)
    void setAutoCloseDistance(int mm) { autoCloseDistanceMM = mm; }

    // raw sensor reading in mm (9999 = nothing seen). Handy for picking autoCloseDistanceMM.
    std::int32_t getDistance() { return distanceSensor.get_distance(); }

    bool isExtended() const { return extended; }
    char getPort() const { return adiPort; }
};