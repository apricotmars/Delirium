#pragma once
#include "lemlib/chassis/chassis.hpp"
#include "pros/distance.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <cmath>
#include <cstdint>
#include <vector>

// =====================================================================
// DISTANCE SENSOR ODOM RESET
// ---------------------------------------------------------------------
// Two ways to use it:
//
// 1. MANUAL (heading-aware, so the robot doesn't have to be square; details at reset() below):
//      DistCorrection.reset(SensorSide::Left, OdomAxis::X);             // x = distance from center to that wall
//      DistCorrection.resetToWall(SensorSide::Left, OdomAxis::X, -24);  // that wall is at x = -24 in your frame
//      DistCorrection.resetToField(SensorSide::Left);                   // field coordinates, wall from settings
//
// 2. AUTOMATIC (needs odom in FIELD coordinates: (0,0) = field center, walls at settings.wallPosX etc.,
//    0 deg = facing +y, 90 deg = facing +x, the same frame the brain screen draws in):
//      DistCorrection.addRect("goal", -10, -3, 10, 3);  // things on the field that block a sensor
//      DistCorrection.addCircle("post", 0, 24, 2);
//      DistCorrection.startAuto();             // starts the background task (call once, e.g. in initialize)
//      DistCorrection.setAutoEnabled(true);    // turn on once odom is in field coordinates
//      DistCorrection.setAutoEnabled(false);   // e.g. for an auton that uses setPose(0,0,0)
//
//    Every cycle, for each plugged-in sensor, it raycasts from where odom thinks the sensor is:
//      - the beam must hit a field WALL first (not an obstacle) within minRange..effectiveMaxRange()
//        (see USABLE RANGE below),
//      - the beam must be within maxBeamAngle of square to that wall,
//      - the edges of the sensor's cone (+/- coneHalfAngle) must hit the same wall, with no obstacle,
//        so a nearby obstacle or the corner can't be what the sensor actually sees.
//    If the robot is also still or slow (maxLinearSpeed, maxTurnSpeed), it takes `samples` reads
//    (default 3) spaced sampleSpacingMs apart and averages them. If the reads agree with each other
//    (maxSpread) and with the map (maxDisagree), it moves that wall's axis (x for the left/right walls,
//    y for the top/bottom walls). Heading and the other axis are untouched.
//
//    It averages (reading - expected) instead of the raw reading, so slow driving during the
//    3 reads doesn't smear the result.
//
// USABLE RANGE (effectiveMaxRange): the auto resets ignore a wall further away than the SMALLEST of
//   1. settings.maxRange: hard cap. The sensor's spec range is 20-2000 mm (~78.7").
//   2. Accuracy: VEX spec is about +/-15 mm under 200 mm, and about 5% of the distance beyond that.
//      Past the distance where that error would be more than settings.maxSensorError, a reset could
//      make odom WORSE, not better. 5% of d <= maxSensorError  ->  d <= maxSensorError / 0.05.
//      (default 2.5" -> 50")
//   3. Field of view: the beam is a cone (+/- coneHalfAngle). At distance d the cone is d*tan(half)
//      tall above the sensor's center line, so past (wallHeight - sensor height) / tan(half) the top
//      of the cone goes OVER the wall and the sensor can pick up whatever is behind it (people,
//      other fields). With a 12 deg cone, a 4" high sensor and a 12" wall that's ~37.6".
//      Set each sensor's .height (inches, floor to the middle of the sensor face). 0 = skip this check.
//   predictedError(d) gives the expected sensor error at a distance, in inches.
//
// Obstacles are rectangles (axis-aligned, by corners) and circles, in field inches.
// Draw them a little BIGGER than the real thing: the sensor cone is wide.
// =====================================================================

enum class SensorSide { Left = 0, Right = 1, Front = 2, Back = 3 };
enum class OdomAxis { X, Y };

// One distance sensor. port 0 = not plugged in.
// forward / right: inches from the robot's tracking center to the FACE of the sensor.
// height: inches from the floor to the middle of the sensor face (0 = unknown, skip the wall-top check).
struct DistanceSensorSetup {
    std::uint8_t port = 0;
    float forward = 0;
    float right = 0;
    float height = 0;
};

// Something on the field that blocks a sensor. Field inches.
struct FieldRect {
    const char* name;
    float minX, minY, maxX, maxY;
};
struct FieldCircle {
    const char* name;
    float x, y, radius;
};

// Which field wall. None = the beam hit an obstacle (or nothing).
enum class FieldWall { None = -1, PosX = 0, NegX = 1, PosY = 2, NegY = 3 };

// Result of a raycast
struct RayHit {
    float distance = INFINITY;     // inches along the beam to the first thing hit
    FieldWall wall = FieldWall::None; // which wall, if a wall was hit first
    const char* obstacle = nullptr;   // the obstacle's name, if an obstacle was hit first
};

// Tuning for the automatic resets
struct AutoResetSettings {
    // Where each wall's inside face is, in field inches. Change one to move just that wall,
    // or call DistCorrection.setFieldHalf(h) to put all four at +/- h.
    float wallPosX = 140.4f / 2.0f;  // right wall   (x = +70.2)
    float wallNegX = -140.4f / 2.0f; // left wall    (x = -70.2)
    float wallPosY = 140.4f / 2.0f;  // far wall     (y = +70.2)
    float wallNegY = -140.4f / 2.0f; // near wall    (y = -70.2)
    float maxManualAngle = 30.0f;    // degrees. manual resets refuse beams more than this far from square
    float minRange = 2.0f;           // inches. closer than this is unreliable
    float maxRange = 70.0f;          // inches. hard cap (spec max is 2000 mm ~ 78.7"). See USABLE RANGE above
    float maxBeamAngle = 10.0f;      // degrees. how far from square to the wall the beam may be
    float coneHalfAngle = 12.0f;     // degrees. half the sensor's detection cone (VEX only says "narrow";
                                     // ~12 deg is the commonly measured value). Used for the clearance check
                                     // and the wall-top range limit
    // accuracy model, from the VEX spec: +/-15 mm under 200 mm, ~5% of the distance beyond that
    float nearErrorInches = 15.0f / 25.4f; // ~0.59"
    float nearErrorLimit = 200.0f / 25.4f; // ~7.9"
    float farErrorFraction = 0.05f;
    float maxSensorError = 2.5f;     // inches. don't auto-reset from a wall whose predicted error is bigger
    float wallHeight = 12.0f;        // inches. floor to top of the field perimeter wall. MEASURE YOUR FIELD
    float maxLinearSpeed = 3.0f;     // inches/second. "moving very slow"
    float maxTurnSpeed = 15.0f;      // degrees/second
    int samples = 3;                 // reads to average
    std::uint32_t sampleSpacingMs = 40; // the sensor only updates every ~33 ms, so don't read faster
    float maxSpread = 1.0f;          // inches. the reads must agree with each other this well
    float maxDisagree = 4.0f;        // inches. average read vs. map. bigger = something else is in the way
    std::uint32_t cooldownMs = 250;  // wait after a reset before that sensor starts again
};

class distanceCorrection {
    struct Sensor {
        pros::Distance* sensor = nullptr; // nullptr = not used
        float forward = 0;
        float right = 0;
        float angle = 0; // which way it points, degrees from the front
        float height = 0; // floor to sensor center, inches (0 = unknown)

        // automatic reset state
        int count = 0;
        float residualSum = 0, residualMin = 0, residualMax = 0;
        FieldWall wall = FieldWall::None;
        std::uint32_t lastSample = 0;
        std::uint32_t cooldownUntil = 0;
        const char* status = "";
    };

    lemlib::Chassis& chassis;
    Sensor sensors[4];
    std::vector<FieldRect> rects;
    std::vector<FieldCircle> circles;

    std::atomic<bool> autoEnabled{false};
    pros::Task* autoTask = nullptr;
    bool havePrev = false;
    lemlib::Pose prevPose{0, 0, 0};
    std::uint32_t prevTime = 0;

    static constexpr float DEG = 3.14159265358979f / 180.0f;

    static Sensor makeSensor(const DistanceSensorSetup& s, float angle) {
        Sensor out;
        if (s.port != 0) out.sensor = new pros::Distance(s.port);
        out.forward = s.forward;
        out.right = s.right;
        out.angle = angle;
        out.height = s.height;
        return out;
    }

    // Reading in inches, or NAN if there's nothing valid
    float readInches(const Sensor& s) {
        if (s.sensor == nullptr) return NAN;
        int32_t mm = s.sensor->get_distance(); // 9999 = nothing seen, PROS_ERR = unplugged
        if (mm == PROS_ERR || mm <= 0 || mm >= 9999) return NAN;
        return mm / 25.4f;
    }

    // Where the sensor face is on the field, and its beam heading (degrees)
    static void sensorPose(const Sensor& s, const lemlib::Pose& p, float& sx, float& sy, float& beamDeg) {
        float h = p.theta * DEG;
        sx = p.x + s.forward * std::sin(h) + s.right * std::cos(h);
        sy = p.y + s.forward * std::cos(h) - s.right * std::sin(h);
        beamDeg = p.theta + s.angle;
    }

    static void clearSamples(Sensor& s) {
        s.count = 0;
        s.residualSum = 0;
        s.wall = FieldWall::None;
    }

    // Is this sensor's view of a wall clean right now? Fills `hit` with the center ray.
    bool cleanView(Sensor& s, const lemlib::Pose& p, RayHit& hit) {
        float sx, sy, beam;
        sensorPose(s, p, sx, sy, beam);
        hit = raycast(sx, sy, beam);

        if (hit.wall == FieldWall::None) { s.status = hit.obstacle ? "blocked by obstacle" : "no wall"; return false; }
        if (hit.distance < settings.minRange) { s.status = "too close"; return false; }
        if (hit.distance > maxRangeFor(s)) {
            s.status = hit.distance > settings.maxRange      ? "too far"
                     : hit.distance > accuracyLimit()        ? "too far: inaccurate"
                                                             : "too far: cone over wall";
            return false;
        }

        // beam square enough to the wall?
        float b = beam * DEG;
        bool xWall = hit.wall == FieldWall::PosX || hit.wall == FieldWall::NegX;
        float toward = std::fabs(xWall ? std::sin(b) : std::cos(b)); // cos(angle off square)
        if (toward < std::cos(settings.maxBeamAngle * DEG)) { s.status = "angled to wall"; return false; }

        // both edges of the cone have to see the same wall, with nothing in between
        for (float side : {-1.0f, 1.0f}) {
            RayHit edge = raycast(sx, sy, beam + side * settings.coneHalfAngle);
            if (edge.wall != hit.wall) { s.status = edge.obstacle ? "obstacle in cone" : "corner in cone"; return false; }
        }
        s.status = "clean";
        return true;
    }

    // Farthest wall distance where the predicted error is still <= maxSensorError
    float accuracyLimit() const {
        if (settings.maxSensorError < settings.nearErrorInches) return 0; // can't even trust close reads
        if (settings.farErrorFraction <= 0) return INFINITY;
        return std::fmax(settings.nearErrorLimit, settings.maxSensorError / settings.farErrorFraction);
    }

    // Farthest wall distance before the top of the cone goes over the wall (INFINITY if height unknown)
    float fovLimit(const Sensor& s) const {
        if (s.height <= 0) return INFINITY;
        float above = settings.wallHeight - s.height;
        if (above <= 0) return 0; // sensor is above the wall: it can't see it properly
        float t = std::tan(settings.coneHalfAngle * DEG);
        return t > 1e-6f ? above / t : INFINITY;
    }

    float maxRangeFor(const Sensor& s) const {
        return std::fmin(settings.maxRange, std::fmin(accuracyLimit(), fovLimit(s)));
    }

    // One cycle of the automatic resets
    void autoStep() {
        std::uint32_t now = pros::millis();
        lemlib::Pose p = chassis.getPose();

        // speed from how far the pose moved since last cycle
        bool slow = false;
        if (havePrev && now > prevTime) {
            float dt = (now - prevTime) / 1000.0f;
            float lin = std::hypot(p.x - prevPose.x, p.y - prevPose.y) / dt;
            float dTheta = std::remainder(p.theta - prevPose.theta, 360.0f);
            float ang = std::fabs(dTheta) / dt;
            slow = lin <= settings.maxLinearSpeed && ang <= settings.maxTurnSpeed;
        }
        havePrev = true;
        prevPose = p;
        prevTime = now;

        for (int i = 0; i < SENSOR_COUNT; i++) {
            Sensor& s = sensors[i];
            if (s.sensor == nullptr) continue;
            if (now < s.cooldownUntil) { s.status = "cooldown"; continue; }
            if (!slow) { clearSamples(s); s.status = "moving"; continue; }

            RayHit hit;
            if (!cleanView(s, p, hit)) { clearSamples(s); continue; }
            if (hit.wall != s.wall) { clearSamples(s); s.wall = hit.wall; }
            if (s.count > 0 && now - s.lastSample < settings.sampleSpacingMs) continue;

            float reading = readInches(s);
            if (std::isnan(reading)) { clearSamples(s); s.status = "no reading"; continue; }

            // how much longer the real reading is than the map says it should be
            float residual = reading - hit.distance;
            if (s.count == 0) s.residualMin = s.residualMax = residual;
            s.residualMin = std::fmin(s.residualMin, residual);
            s.residualMax = std::fmax(s.residualMax, residual);
            s.residualSum += residual;
            s.count++;
            s.lastSample = now;
            if (s.count < settings.samples) { s.status = "sampling"; continue; }

            // got enough reads: check them, then move the axis
            float mean = s.residualSum / s.count;
            FieldWall wall = s.wall;
            bool spreadOk = s.residualMax - s.residualMin <= settings.maxSpread;
            clearSamples(s);
            if (!spreadOk) { s.status = "reads disagree"; continue; }
            if (std::fabs(mean) > settings.maxDisagree) { s.status = "map disagrees"; continue; }

            // reading longer than expected = the sensor is really further from the wall, so move away from it
            float sx, sy, beam;
            sensorPose(s, p, sx, sy, beam);
            float b = beam * DEG;
            lemlib::Pose cur = chassis.getPose();
            bool xWall = wall == FieldWall::PosX || wall == FieldWall::NegX;
            float shift = -mean * (xWall ? std::sin(b) : std::cos(b));
            if (xWall) chassis.setPose(cur.x + shift, cur.y, cur.theta);
            else       chassis.setPose(cur.x, cur.y + shift, cur.theta);
            prevPose = chassis.getPose(); // don't count our own jump as movement

            lastAutoSensor = i;
            lastAutoShift = shift;
            lastAutoAxis = xWall ? OdomAxis::X : OdomAxis::Y;
            autoResetCount++;
            s.cooldownUntil = now + settings.cooldownMs;
            s.status = "reset";
        }
    }

    // Shared part of the manual resets: reads the sensor and works out, for `axis`,
    // c   = how much of the beam points along +axis (cos of the angle off square, with sign)
    // off = how far the sensor face is from the tracking center along that axis
    bool manualMeasure(SensorSide side, OdomAxis axis, float& reading, float& c, float& off) {
        const Sensor& s = sensors[(int)side];
        lastError = "";
        if (s.sensor == nullptr) { lastError = "that sensor is off (port 0)"; return false; }

        lemlib::Pose p = chassis.getPose();
        float sx, sy, beam;
        sensorPose(s, p, sx, sy, beam);
        float b = beam * DEG;
        c = axis == OdomAxis::X ? std::sin(b) : std::cos(b);
        off = axis == OdomAxis::X ? sx - p.x : sy - p.y;
        if (std::fabs(c) < std::cos(settings.maxManualAngle * DEG)) {
            lastError = "sensor isn't facing a wall on that axis (check heading / axis)";
            return false;
        }

        reading = readInches(s);
        lastReading = reading;
        if (std::isnan(reading)) { lastError = "no valid reading (nothing seen or unplugged)"; return false; }
        return true;
    }

    bool applyAxis(OdomAxis axis, float value) {
        lemlib::Pose p = chassis.getPose();
        lastValue = value;
        lastShift = value - (axis == OdomAxis::X ? p.x : p.y);
        if (axis == OdomAxis::X) chassis.setPose(value, p.y, p.theta);
        else                     chassis.setPose(p.x, value, p.theta);
        prevPose = chassis.getPose(); // so the auto task doesn't read this jump as the robot moving
        return true;
    }

    public:
    AutoResetSettings settings;

    // Put all four walls at +/- half (field inches from the center)
    void setFieldHalf(float half) {
        settings.wallPosX = half;
        settings.wallNegX = -half;
        settings.wallPosY = half;
        settings.wallNegY = -half;
    }

    float lastReading = NAN;  // raw sensor reading (inches) from the last reset()
    float lastValue = NAN;    // what the axis was set to on the last reset()
    float lastShift = NAN;    // how far the last manual reset moved the axis (inches)
    const char* lastError = ""; // why the last reset() returned false ("" if it worked)

    // last automatic reset (for the screen / debugging)
    int lastAutoSensor = -1;      // 0 = left, 1 = right, 2 = front, 3 = back
    OdomAxis lastAutoAxis = OdomAxis::X;
    float lastAutoShift = 0;      // inches the axis was moved
    int autoResetCount = 0;

    distanceCorrection(lemlib::Chassis& chassis, DistanceSensorSetup left = {}, DistanceSensorSetup right = {},
                       DistanceSensorSetup front = {}, DistanceSensorSetup back = {})
        : chassis(chassis) {
        sensors[0] = makeSensor(left, -90);
        sensors[1] = makeSensor(right, 90);
        sensors[2] = makeSensor(front, 0);
        sensors[3] = makeSensor(back, 180);
    }

    // ---------------- manual reset ----------------
    //
    // All three use the robot's heading, so the robot doesn't have to be square to the wall:
    // the reading is turned into a perpendicular distance (reading * cos(angle off square)), and the
    // sensor's offset from the tracking center is rotated by the heading too (with its sign, so a
    // sensor mounted off to one side is handled right). They refuse if the beam is more than
    // settings.maxManualAngle from square to `axis`, since then it isn't really measuring that axis.
    //
    //   reset(side, axis)            axis = distance from the tracking center to the wall (always positive).
    //                                Same numbers as the old version when the robot is square.
    //                                Use it when your odom has that wall at 0 and the robot on the + side.
    //   resetToWall(side, axis, w)   axis = the real coordinate, given the wall is at `w` on that axis
    //                                (in whatever frame your auton uses). Works on either side of the wall.
    //   resetToField(side)           field coordinates: picks x or y from the heading and uses the wall
    //                                positions in settings (wallPosX ... wallNegY). Refuses if the map says an
    //                                obstacle is in the way.
    //
    // Afterwards: lastReading (raw inches), lastValue (what the axis was set to), lastShift (how far it
    // moved), lastError ("" if it worked).

    bool reset(SensorSide side, OdomAxis axis) {
        float c, off, reading;
        if (!manualMeasure(side, axis, reading, c, off)) return false;
        // distance from the tracking center to the wall, measured square to the wall
        float value = (reading * c + off) * (c > 0 ? 1.0f : -1.0f);
        return applyAxis(axis, value);
    }

    bool resetToWall(SensorSide side, OdomAxis axis, float wall) {
        float c, off, reading;
        if (!manualMeasure(side, axis, reading, c, off)) return false;
        // sensor face + reading along the beam lands on the wall: center + off + reading*c = wall
        return applyAxis(axis, wall - reading * c - off);
    }
    bool resetToField(SensorSide side) {
        const Sensor& s = sensors[(int)side];
        if (s.sensor == nullptr) { lastError = "that sensor is off (port 0)"; return false; }
        float sx, sy, beam;
        sensorPose(s, chassis.getPose(), sx, sy, beam);
        float b = beam * DEG;
        OdomAxis axis = std::fabs(std::sin(b)) >= std::fabs(std::cos(b)) ? OdomAxis::X : OdomAxis::Y;

        RayHit hit = raycast(sx, sy, beam);
        if (hit.wall == FieldWall::None && hit.obstacle) { lastError = "blocked by obstacle (field map)"; return false; }

        float c = axis == OdomAxis::X ? std::sin(b) : std::cos(b);
        float wall = axis == OdomAxis::X ? (c > 0 ? settings.wallPosX : settings.wallNegX)
                                         : (c > 0 ? settings.wallPosY : settings.wallNegY);
        return resetToWall(side, axis, wall);
    }

    // ---------------- field map ----------------

    // Add a rectangle obstacle by two opposite corners (field inches, any order)
    void addRect(const char* name, float x1, float y1, float x2, float y2) {
        rects.push_back({name, std::fmin(x1, x2), std::fmin(y1, y2), std::fmax(x1, x2), std::fmax(y1, y2)});
    }
    // Add a round obstacle (field inches)
    void addCircle(const char* name, float x, float y, float radius) { circles.push_back({name, x, y, radius}); }
    void clearObstacles() { rects.clear(); circles.clear(); }
    const std::vector<FieldRect>& getRects() const { return rects; }
    const std::vector<FieldCircle>& getCircles() const { return circles; }

    // First thing a ray from (x, y) heading `headingDeg` hits (0 = +y, 90 = +x, like odom).
    RayHit raycast(float x, float y, float headingDeg) const {
        RayHit out;
        float h = headingDeg * DEG;
        float dx = std::sin(h), dy = std::cos(h);
        const AutoResetSettings& w = settings;

        // field walls
        if (dx > 1e-6f)  { float t = (w.wallPosX - x) / dx; if (t < out.distance) { out.distance = t; out.wall = FieldWall::PosX; } }
        if (dx < -1e-6f) { float t = (w.wallNegX - x) / dx; if (t < out.distance) { out.distance = t; out.wall = FieldWall::NegX; } }
        if (dy > 1e-6f)  { float t = (w.wallPosY - y) / dy; if (t < out.distance) { out.distance = t; out.wall = FieldWall::PosY; } }
        if (dy < -1e-6f) { float t = (w.wallNegY - y) / dy; if (t < out.distance) { out.distance = t; out.wall = FieldWall::NegY; } }
        out.distance = std::fmax(out.distance, 0.0f);

        // rectangles (slab method). Starting inside one counts as blocked at 0.
        for (const FieldRect& r : rects) {
            float tmin = -INFINITY, tmax = INFINITY;
            bool miss = false;
            float o[2] = {x, y}, d[2] = {dx, dy}, lo[2] = {r.minX, r.minY}, hi[2] = {r.maxX, r.maxY};
            for (int a = 0; a < 2 && !miss; a++) {
                if (std::fabs(d[a]) < 1e-6f) {
                    if (o[a] < lo[a] || o[a] > hi[a]) miss = true;
                } else {
                    float t1 = (lo[a] - o[a]) / d[a], t2 = (hi[a] - o[a]) / d[a];
                    tmin = std::fmax(tmin, std::fmin(t1, t2));
                    tmax = std::fmin(tmax, std::fmax(t1, t2));
                }
            }
            if (miss || tmax < 0 || tmin > tmax) continue;
            float t = std::fmax(tmin, 0.0f);
            if (t < out.distance) { out.distance = t; out.wall = FieldWall::None; out.obstacle = r.name; }
        }

        // circles
        for (const FieldCircle& c : circles) {
            float ox = x - c.x, oy = y - c.y;
            float b = ox * dx + oy * dy;
            float cc = ox * ox + oy * oy - c.radius * c.radius;
            float disc = b * b - cc;
            if (disc < 0) continue;
            float t = cc <= 0 ? 0.0f : -b - std::sqrt(disc); // inside = blocked at 0
            if (t < 0) continue;
            if (t < out.distance) { out.distance = t; out.wall = FieldWall::None; out.obstacle = c.name; }
        }
        return out;
    }

    // Raycast from one sensor at the current odom pose
    RayHit raycastSensor(SensorSide side) {
        float sx, sy, beam;
        sensorPose(sensors[(int)side], chassis.getPose(), sx, sy, beam);
        return raycast(sx, sy, beam);
    }

    // Would this sensor get a clean wall read at the current odom pose? (ignores speed)
    bool canReset(SensorSide side) {
        Sensor& s = sensors[(int)side];
        if (s.sensor == nullptr) return false;
        RayHit hit;
        return cleanView(s, chassis.getPose(), hit);
    }

    // ---------------- automatic resets ----------------

    // Start the background task (once). It does nothing until setAutoEnabled(true).
    void startAuto(std::uint32_t periodMs = 10) {
        if (autoTask) return;
        autoTask = new pros::Task([this, periodMs]() {
            while (true) {
                if (autoEnabled) autoStep();
                pros::delay(periodMs);
            }
        });
    }

    // Only enable while odom is in field coordinates (see the top of this file).
    void setAutoEnabled(bool on) {
        if (on && !autoEnabled) {
            havePrev = false;
            for (Sensor& s : sensors) { clearSamples(s); s.cooldownUntil = 0; }
        }
        autoEnabled = on;
    }
    bool isAutoEnabled() const { return autoEnabled; }

    // Or call this yourself every loop instead of startAuto() (e.g. from your own task)
    void updateAuto() { autoStep(); }

    // Expected sensor error (inches) for a reading at `distance` inches, from the VEX accuracy spec
    float predictedError(float distance) const {
        if (distance <= settings.nearErrorLimit) return settings.nearErrorInches;
        return std::fmax(settings.nearErrorInches, distance * settings.farErrorFraction);
    }

    // Farthest wall (inches along the beam) the auto resets will use for this sensor: the smallest of
    // settings.maxRange, the accuracy limit and the field-of-view (cone over the wall) limit.
    // 0 = left, 1 = right, 2 = front, 3 = back. 0 if that sensor is off.
    float effectiveMaxRange(int i) const {
        if (i < 0 || i >= SENSOR_COUNT || sensors[i].sensor == nullptr) return 0;
        return maxRangeFor(sensors[i]);
    }
    float effectiveMaxRange(SensorSide side) const { return effectiveMaxRange((int)side); }

    // What the automatic reset is doing with a sensor ("clean", "moving", "blocked by obstacle", "reset", ...)
    const char* autoStatus(SensorSide side) const { return sensors[(int)side].status; }

    // ---------------- misc ----------------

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