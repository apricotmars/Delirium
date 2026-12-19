#pragma once
#include <atomic>
#include <cstdint>
#include "pros/adi.hpp"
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
                bool near = valid && mm <= autoCloseDistanceMM;

                if (!near) {
                    nearTimeMs = 0;
                    // only re-arm once the pin has clearly left (hysteresis stops flicker)
                    if (!valid || mm > autoCloseDistanceMM + rearmMarginMM) armed = true;
                } else if (armed) {
                    nearTimeMs += loopDelayMs;
                    if (nearTimeMs >= confirmTimeMs) {
                        close();
                        autoClosed = true;
                        autoCloseEvent = true;
                        armed = false;
                        nearTimeMs = 0;
                    }
                }
            }
            pros::delay(loopDelayMs);
        }
    }

public:
    // ---------------- auto-close tuning (change these freely) ----------------
    int autoCloseDistanceMM = 60;  // close when the pin is this close to the sensor (mm)
    int rearmMarginMM = 50;        // pin must move this much farther than the trigger distance before it can trigger again
    int confirmTimeMs = 20;        // pin must be seen this long before closing (filters out noise; 0 = instant)
    int loopDelayMs = 10;          // how often the sensor is checked
    bool closeExtends = false;     // false: retract() closes the claw, extend() opens it. Set true if that's ever flipped

    // port: 3-wire port for the solenoid ('A'-'H'). distancePort: smart port for the distance sensor.
    // startExtended: where the claw goes when the program starts
    claw(char port, std::uint8_t distancePort, bool startExtended = false, bool reversed = false)
        : piston(port, startExtended != reversed), adiPort(port), reversed(reversed), extended(startExtended),
          distanceSensor(distancePort) {}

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
    void setAutoClose(bool on) {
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