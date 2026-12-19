#pragma once
#include "lemlib/chassis/chassis.hpp"
#include "pros/distance.hpp"
#include <cmath>
#include <cstdint>

// =====================================================================
// DISTANCE SENSOR ODOM RESET
// ---------------------------------------------------------------------
// reset(sensor, axis) sets that odom axis to the distance from the wall the sensor sees.
// Nothing else: no wall positions, no heading checks, no limits.
//
//   DistCorrection.reset(SensorSide::Left, OdomAxis::X);  // x = distance to the wall on the left
//   DistCorrection.reset(SensorSide::Front, OdomAxis::Y); // y = distance to the wall in front
//
// The value is measured from the robot's tracking center: sensor reading + how far the sensor face
// is from the tracking center (|right| for left/right sensors, |forward| for front/back).
// Set the offsets to 0 if you want the raw sensor reading instead.
// Only the chosen axis changes; the other axis and the heading are kept.
// Returns false (and leaves odom alone) only if the sensor is off or has no valid reading.
// =====================================================================

enum class SensorSide { Left = 0, Right = 1, Front = 2, Back = 3 };
enum class OdomAxis { X, Y };

// One distance sensor. port 0 = not plugged in.
// forward / right: inches from the robot's tracking center to the FACE of the sensor.
struct DistanceSensorSetup {
    std::uint8_t port = 0;
    float forward = 0;
    float right = 0;
};

class distanceCorrection {
    struct Sensor {
        pros::Distance* sensor = nullptr; // nullptr = not used
        float forward = 0;
        float right = 0;
        float angle = 0; // which way it points, degrees from the front (for the brain screen)
    };

    lemlib::Chassis& chassis;
    Sensor sensors[4];

    static Sensor makeSensor(const DistanceSensorSetup& s, float angle) {
        Sensor out;
        if (s.port != 0) out.sensor = new pros::Distance(s.port);
        out.forward = s.forward;
        out.right = s.right;
        out.angle = angle;
        return out;
    }

    // Reading in inches, or NAN if there's nothing valid
    float readInches(const Sensor& s) {
        if (s.sensor == nullptr) return NAN;
        int32_t mm = s.sensor->get_distance(); // 9999 = nothing seen, PROS_ERR = unplugged
        if (mm == PROS_ERR || mm <= 0 || mm >= 9999) return NAN;
        return mm / 25.4f;
    }

    public:
    float lastReading = NAN;  // raw sensor reading (inches) from the last reset()
    float lastValue = NAN;    // what the axis was set to on the last reset()
    const char* lastError = ""; // why the last reset() returned false ("" if it worked)

    distanceCorrection(lemlib::Chassis& chassis, DistanceSensorSetup left = {}, DistanceSensorSetup right = {},
                       DistanceSensorSetup front = {}, DistanceSensorSetup back = {})
        : chassis(chassis) {
        sensors[0] = makeSensor(left, -90);
        sensors[1] = makeSensor(right, 90);
        sensors[2] = makeSensor(front, 0);
        sensors[3] = makeSensor(back, 180);
    }

    // Set `axis` to the distance from the wall this sensor sees.
    bool reset(SensorSide side, OdomAxis axis) {
        const Sensor& s = sensors[(int)side];
        lastError = "";
        if (s.sensor == nullptr) { lastError = "that sensor is off (port 0)"; return false; }

        float reading = readInches(s);
        lastReading = reading;
        if (std::isnan(reading)) { lastError = "no valid reading (nothing seen or unplugged)"; return false; }

        bool sideSensor = (side == SensorSide::Left || side == SensorSide::Right);
        float value = reading + std::fabs(sideSensor ? s.right : s.forward);
        lastValue = value;

        lemlib::Pose p = chassis.getPose();
        if (axis == OdomAxis::X) chassis.setPose(value, p.y, p.theta);
        else                     chassis.setPose(p.x, value, p.theta);
        return true;
    }

    // Raw reading from one sensor in inches (NAN if off / nothing seen)
    float read(SensorSide side) { return readInches(sensors[(int)side]); }

    // For the brain screen: 0 = left, 1 = right, 2 = front, 3 = back. False if that sensor is off.
    static constexpr int SENSOR_COUNT = 4;
    bool sensorInfo(int i, float& forward, float& right, float& angle) const {
        if (i < 0 || i >= SENSOR_COUNT || sensors[i].sensor == nullptr) return false;
        forward = sensors[i].forward;
        right = sensors[i].right;
        angle = sensors[i].angle;
        return true;
    }
};
