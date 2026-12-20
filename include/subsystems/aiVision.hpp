#pragma once
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/chassis/odom.hpp"
#include "pros/ai_vision.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <optional>
#include <vector>

// =====================================================================
// AI VISION SENSOR + LEMLIB ODOM
// ---------------------------------------------------------------------
// Everything here uses the same field frame as the rest of the code (see distanceCorrection.hpp):
//   field inches, (0,0) = field center, +y = top of the field image, walls at +/-70.2,
//   heading 0 deg = facing +y, 90 deg = facing +x (LemLib's frame).
//
// 1. WHERE AM I (AprilTags). Needs the tag map (addTag) and odom heading (the IMU) to be right:
//      auto est = Vision.estimatePose();          // std::optional<VisionPoseEstimate>, doesn't touch odom
//      Vision.correctOdom();                      // estimate + sanity checks, then moves odom x/y
//    Identical tags (e.g. the same id on all 4 sides of a goal): Vision.addGoalTags(...). Each sighting is matched
//    to the side whose face points at the camera (and is turned the way the picture shows), then the copy that
//    puts the robot closest to odom. So odom has to be roughly right already (within a couple of inches when
//    the camera sees a goal corner-on); it corrects drift, it can't find the robot from nothing.
//      Vision.startAuto(); Vision.setAutoEnabled(true);   // keep correcting in the background
//
// 2. LOCK ONTO A TAG (turns the robot so its front points at tag `id`):
//      Vision.lockOnTag(5, 1500);                 // blocking, true = locked on
//      chassis.arcade(fwd, Vision.aimAtTag(5, turn));   // driver aim assist: hold a button, call every loop
//
// 3. FIELD OBJECTS (cups, pin stacks). Describe each with a VisionTarget (see robotPorts.cpp), then:
//    The sensor's AI model finds the pieces by itself; Vision.printDetections() shows what it reports.
//      Vision.lockOnObject(CUP, 1500);            // turn the robot onto the closest cup (live, own loop)
//      Vision.turnToObject(CUP, 1000);            // OR: work out its field point, LemLib turnToPoint
//      Vision.driveToObject(CUP, 3000, {.stopShort = 8});  // work out its field point, LemLib moveToPoint
//      auto p = Vision.objectFieldPoint(PIN_STACK);         // just the field point, to feed LemLib yourself
//
// HOW DISTANCE IS MEASURED: pinhole camera. Something W inches wide that is W_px pixels wide in the
// picture is focalPx * W / W_px inches in front of the camera. focalPx comes from the horizontal field
// of view (settings.horizontalFov), or measure it with calibrateFocal() (more accurate).
//   - AprilTags use the tag's VERTICAL edges (they don't shrink when the tag is seen at an angle).
//   - Objects use the box WIDTH (it doesn't change with how tall a pin stack is).
// Mount the camera LEVEL (not tilted up/down). A tilt makes the distances read short.
//
// LATENCY: the camera picture is a few frames old. Every sighting is matched with where odom said the robot
// was settings.latencyMs ago (a small pose history is recorded in the background), so turning while looking
// doesn't smear the result. Pose corrections still only run when the robot is slow (settings.maxLinearSpeed).
// =====================================================================

// Where the camera is on the robot. Offsets are inches from the tracking center to the camera lens.
struct VisionCameraSetup {
    std::uint8_t port = 0;
    float forward = 0; // + = in front of the tracking center
    float right = 0;   // + = right of the tracking center
    float yaw = 0;     // degrees the camera is turned from the robot's front, + = turned right (180 = looks backwards)
};

// An AprilTag on the field. x, y: field inches of the CENTER of the tag. size: edge of the black square, inches.
// facing: which way the printed side points, as a heading (0 = toward +y, 90 = toward +x). NAN = unknown.
// The same id can be in the map more than once (e.g. 4 identical tags around a goal, see addGoalTags):
// each sighting is matched to the copy whose face points back at the camera and that puts the robot
// closest to where odom says it is.
struct FieldTag {
    int id;
    float x, y;
    float size;
    float facing = NAN;
};

// What kind of detection a field object comes from.
//   AIObject: the sensor's built-in AI model, which recognizes the game pieces by itself (no color setup).
//             Match by className (the name the sensor reports, e.g. "Pin") or by id (the model's class id).
//             Vision.printDetections() prints both for everything in view.
//   Color:    a color signature (id 1-7, set in the AI Vision Utility or with Vision.setColor)
//   Code:     a color code (id from set_code)
enum class VisionKind : std::uint8_t { AIObject, Color, Code };

// One kind of field object to look for.
struct VisionTarget {
    const char* name = "";
    VisionKind kind = VisionKind::AIObject;
    std::uint8_t id = 0;
    const char* className = nullptr; // AIObject only: match the model's class name instead of id (ignores case).
                                     // nullptr = match by id
    float width = 0;          // real width in inches, as the camera sees it (diameter for round things). MEASURE IT
    float minAspect = 0;      // box height / width must be in [minAspect, maxAspect]. Tells a 3-pin stack (tall)
    float maxAspect = 100;    //   from a single pin (short), or a standing cup from a tipped one
    std::uint16_t minScore = 0;    // AI model confidence (0-100) below this is ignored. AIObject only
    std::uint16_t minWidthPx = 6;  // smaller boxes are noise / too far to trust
};

// One field object the camera sees, already worked out into field coordinates.
struct VisionDetection {
    const VisionTarget* target = nullptr;
    float cx = 0, cy = 0, w = 0, h = 0; // picture pixels: box center and size
    bool clipped = false;     // box touches the edge of the picture: width (and distance) not trustworthy
    float distance = 0;       // inches, from the tracking center to the object's center
    float bearing = 0;        // degrees from the robot's front to the object, + = right
    float x = 0, y = 0;       // field inches of the object's center
};

// One AprilTag the camera sees.
struct TagSighting {
    int id = -1;
    float cx = 0, cy = 0;     // picture pixels: tag center
    float heightPx = 0;       // average length of the tag's vertical edges
    float skew = 0;           // (right edge - left edge) / heightPx. + = tag turned clockwise from facing the camera square
    bool clipped = false;
    float distance = 0;       // inches, camera to tag, along the floor
    float cameraBearing = 0;  // degrees from the camera's center line, + = right
    bool known = false;       // in the tag map
    float robotX = 0, robotY = 0; // where this one tag says the robot is (only if known)
    // tags with the same id in more than one place (e.g. the 4 sides of a goal):
    int candidates = 0;       // map copies whose face could be seen from this angle
    bool ambiguous = false;   // 2+ of them put the robot near odom: can't tell which one, not used for pose
    float tagX = 0, tagY = 0; // the copy it was matched to
    float odomError = 0;      // inches between robotX/Y and odom (when the picture was taken)
};

struct VisionPoseEstimate {
    float x = 0, y = 0;   // field inches (tracking center)
    float theta = 0;      // the heading used (odom / IMU heading; tags only set x and y)
    int tagsUsed = 0;
    float spread = 0;     // inches between the most different single-tag estimates (0 with one tag)
    float closest = 0;    // inches to the closest tag used
    std::uint32_t time = 0;
};

// Live turning (lockOnTag, lockOnObject, aimAt...). The loop is a PD on heading error, like LemLib's
// angular controller, so the defaults are the same numbers as angularController in robotPorts.cpp.
struct VisionLockParams {
    float kP = 3.6f;
    float kD = 14.0f;          // per 10 ms, like LemLib
    float maxSpeed = 127;      // 0-127
    float minSpeed = 12;       // 0-127. smallest turn power while outside tolerance (beats friction)
    float tolerance = 1.5f;    // degrees. locked on when the error stays inside this...
    std::uint32_t settleMs = 120;   // ...for this long
    std::uint32_t lostMs = 600;     // give up after not seeing it for this long (keeps turning to the
                                    // last known spot until then)
    float smoothing = 0.5f;    // 0-1. how much of each new sighting to take (1 = no smoothing)
};

// driveToObject
struct VisionApproachParams {
    float stopShort = 0;       // inches. stop this far before the object's center (e.g. tracking center to claw mouth)
    bool forwards = true;
    float maxSpeed = 127;
    float minSpeed = 0;
    float earlyExitRange = 0;
    std::uint32_t searchMs = 300;   // how long to look for the object before giving up
    bool refine = true;        // keep looking while driving and re-aim if the estimate moves
    float refineThreshold = 3; // inches. re-aim if the new goal is this far from the old one
    float refineMinDistance = 14; // inches. stop re-aiming closer than this (the object fills/leaves the picture)
};

struct VisionSettings {
    // picture size the sensor reports in, and its horizontal field of view
    float imageWidth = 320, imageHeight = 240;
    float horizontalFov = 74.0f;  // degrees. Only used if focalPx is 0. calibrateFocal() is better
    float focalPx = 0;            // pixels. 0 = work it out from horizontalFov
    std::uint32_t latencyMs = 60; // how old a picture is when we get it
    int edgeMarginPx = 2;         // a box this close to the picture edge counts as clipped
    // AprilTags
    pros::AivisionTagFamily tagFamily = pros::AivisionTagFamily::tag_21H7;
    float maxTagDistance = 100;   // inches. ignore tags further than this (too few pixels to trust)
    float minTagHeightPx = 10;
    float maxTagViewAngle = 70;   // degrees. a tag can't be read from further off its face than this. Used to
                                  // tell apart identical tags on different sides of a goal (see addGoalTags)
    float minTagSkew = 0.04f;     // one edge of a tag this much taller than the other (fraction of its height)
                                  // = clearly turned that way: rules out the goal sides turned the other way
    float tagMatchMargin = 2.0f;  // inches. identical tags: the best match has to beat the next one by this
                                  // much (in distance from odom), or the sighting is skipped as ambiguous
    // pose corrections (correctOdom and the background task)
    int minTags = 1;              // tags needed for a correction
    float maxSpread = 4;          // inches. tags that disagree more than this are rejected
    float maxJump = 12;           // inches. ignore estimates this far from odom (probably a bad read)
    float blend = 1.0f;           // 0-1 for correctOdom(): how far to move odom toward the estimate
    float autoBlend = 0.25f;      // same, for the background task (smaller = smoother)
    float maxLinearSpeed = 6;     // inches/second. only correct when slower than this
    float maxTurnSpeed = 30;      // degrees/second
    std::uint32_t autoPeriodMs = 50;
};

class aiVision {
  public:
    pros::AIVision sensor;
    VisionCameraSetup camera;
    VisionSettings settings;
    const char* status = "not started"; // last thing correctOdom / the auto task decided (for debugging)

    aiVision(lemlib::Chassis& chassis, VisionCameraSetup camera)
        : sensor(camera.port), camera(camera), chassis(chassis) {}

    // Call once from initialize(), AFTER chassis.calibrate(). Turns on tags, colors and AI objects,
    // sets the tag family, and starts the small pose-history task.
    void init() {
        sensor.enable_detection_types(pros::AivisionModeType::tags, pros::AivisionModeType::colors,
                                      pros::AivisionModeType::objects);
        sensor.set_tag_family(settings.tagFamily);
        loadClassNames();
        if (historyTask == nullptr) {
            historyTask = new pros::Task([this] {
                while (true) {
                    recordPose();
                    pros::delay(10);
                }
            });
        }
    }

    bool connected() { return sensor.is_installed(); }

    // ------------------------------------------------------------------ tag map
    void addTag(int id, float x, float y, float size, float facing = NAN) { tags.push_back({id, x, y, size, facing}); }

    // A goal with the same tag on each of its 4 sides. (cx, cy): goal center. goalWidth: side to side across
    // the faces the tags are on, inches. rotation: heading the first face points (0 = toward +y); the others
    // are +90, +180, +270. Adds 4 tags with the same id, each facing out from its side.
    void addGoalTags(int id, float cx, float cy, float goalWidth, float tagSize, float rotation = 0) {
        for (int k = 0; k < 4; k++) {
            float f = rotation + 90.0f * k;
            addTag(id, cx + goalWidth / 2.0f * std::sin(f * DEG), cy + goalWidth / 2.0f * std::cos(f * DEG),
                   tagSize, f);
        }
    }
    void clearTags() { tags.clear(); }
    const FieldTag* findTagInMap(int id) const {
        for (const FieldTag& t : tags)
            if (t.id == id) return &t;
        return nullptr;
    }

    // Color signature (id 1-7), if you'd rather set it in code than in the AI Vision Utility
    void setColor(std::uint8_t id, std::uint8_t r, std::uint8_t g, std::uint8_t b, float hueRange = 10,
                  float saturationRange = 0.2f) {
        pros::AIVision::Color c{id, r, g, b, hueRange, saturationRange};
        sensor.set_color(c);
    }

    // The AI model's name for class `id` ("" if unknown). Read from the sensor once and kept.
    std::string className(int id) {
        if (classNames.empty()) loadClassNames();
        return id >= 0 && id < (int)classNames.size() ? classNames[id] : std::string();
    }

    // Prints everything the sensor sees right now to the PROS terminal (pros terminal / VS Code):
    // type, id, AI class name, confidence and box. Use it to find the ids / names for your VisionTargets,
    // and the box height / width (h/w) for the pin vs. pin stack limits. Returns how many it saw.
    int printDetections() {
        auto objs = readObjects();
        printf("--- AI Vision: %d detections ---\n", (int)objs.size());
        for (const pros::AIVision::Object& o : objs) {
            if (pros::AIVision::is_type(o, pros::AivisionDetectType::object)) {
                const auto& e = o.object.element;
                printf("AI object  id %3d  \"%s\"  score %3d  box x %3d y %3d w %3d h %3d  h/w %.2f\n", o.id,
                       className(o.id).c_str(), e.score, e.xoffset, e.yoffset, e.width, e.height,
                       e.width ? (float)e.height / e.width : 0.0f);
            } else if (pros::AIVision::is_type(o, pros::AivisionDetectType::tag)) {
                TagSighting t = tagGeometry(o);
                printf("tag        id %3d  center %.0f,%.0f  height %.1f px\n", o.id, t.cx, t.cy, t.heightPx);
            } else {
                const auto& c = o.object.color;
                bool code = pros::AIVision::is_type(o, pros::AivisionDetectType::code);
                printf("%s id %3d  box x %3d y %3d w %3d h %3d  h/w %.2f\n", code ? "color code" : "color     ",
                       o.id, c.xoffset, c.yoffset, c.width, c.height, c.width ? (float)c.height / c.width : 0.0f);
            }
        }
        return (int)objs.size();
    }

    float focal() const {
        if (settings.focalPx > 0) return settings.focalPx;
        return (settings.imageWidth / 2.0f) / std::tan(settings.horizontalFov * DEG / 2.0f);
    }

    // Put the CENTER of the tag's black square straight in front of the camera, exactly `distance` inches away
    // (lens to tag, along the floor), then call this. Returns the focal length in pixels (0 = tag not seen) and
    // uses it from now on. Put the number in settings.focalPx in robotPorts.cpp so it sticks.
    float calibrateFocal(int tagId, float distance, float tagSize) {
        auto s = findTag(tagId);
        if (!s || s->heightPx <= 0) return 0;
        settings.focalPx = s->heightPx * distance / tagSize;
        return settings.focalPx;
    }

    // ------------------------------------------------------------------ 1. where am I
    // Every AprilTag the camera sees right now. Tags in the map also get the robot position they imply.
    std::vector<TagSighting> seeTags() {
        std::vector<TagSighting> out;
        lemlib::Pose pose = poseAt(pros::millis() - settings.latencyMs);
        float th = pose.theta * DEG;
        // camera -> tracking center, in the field
        float offX = camera.forward * std::sin(th) + camera.right * std::cos(th);
        float offY = camera.forward * std::cos(th) - camera.right * std::sin(th);
        for (const pros::AIVision::Object& o : readObjects()) {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::tag)) continue;
            TagSighting s = tagGeometry(o);
            // heading of the ray from the camera to the tag. Doesn't depend on where the robot is
            float rayDeg = pose.theta + camera.yaw + s.cameraBearing;
            float ray = rayDeg * DEG;
            float best = INFINITY, second = INFINITY;
            for (const FieldTag& t : tags) {
                if (t.id != s.id) continue;
                s.known = true;
                if (s.heightPx < settings.minTagHeightPx) continue;
                // a tag can only be read from in front: its face has to point back along the ray
                if (!std::isnan(t.facing)) {
                    float turned = std::remainder(t.facing - (rayDeg + 180.0f), 360.0f); // + = clockwise
                    if (std::fabs(turned) > settings.maxTagViewAngle) continue;
                    // clearly turned one way in the picture, but this copy would be turned the other way.
                    // Edge heights go with depth along the camera's center line, so this is measured against
                    // the camera's heading, not the ray to the tag
                    float turnedAxis = std::remainder(t.facing - (pose.theta + camera.yaw + 180.0f), 360.0f);
                    if (std::fabs(s.skew) >= settings.minTagSkew && std::fabs(turnedAxis) > 10.0f &&
                        (turnedAxis > 0) != (s.skew > 0))
                        continue;
                }
                float dist = focal() * t.size / s.heightPx / std::cos(s.cameraBearing * DEG);
                float rx = t.x - dist * std::sin(ray) - offX;
                float ry = t.y - dist * std::cos(ray) - offY;
                float err = std::hypot(rx - pose.x, ry - pose.y);
                s.candidates++;
                if (err < best) {
                    second = best;
                    best = err;
                    s.distance = dist;
                    s.robotX = rx;
                    s.robotY = ry;
                    s.tagX = t.x;
                    s.tagY = t.y;
                } else if (err < second) {
                    second = err;
                }
            }
            if (s.candidates > 0) {
                s.odomError = best;
                s.ambiguous = second - best < settings.tagMatchMargin;
            }
            out.push_back(s);
        }
        return out;
    }

    // Where the robot is, from all the known tags in view (closer tags count more). Heading comes from odom.
    // Doesn't change odom. nullopt = no usable tag.
    std::optional<VisionPoseEstimate> estimatePose() {
        std::vector<TagSighting> seen = seeTags();
        VisionPoseEstimate e;
        float wSum = 0;
        std::vector<const TagSighting*> used;
        for (const TagSighting& s : seen) {
            if (!s.known || s.candidates == 0 || s.ambiguous || s.clipped) continue;
            if (s.distance <= 0 || s.distance > settings.maxTagDistance) continue;
            float w = 1.0f / (s.distance * s.distance); // pixel error grows with distance squared
            e.x += w * s.robotX;
            e.y += w * s.robotY;
            wSum += w;
            used.push_back(&s);
        }
        if (used.empty()) return std::nullopt;
        e.x /= wSum;
        e.y /= wSum;
        e.tagsUsed = (int)used.size();
        e.closest = INFINITY;
        for (const TagSighting* a : used) {
            e.closest = std::fmin(e.closest, a->distance);
            for (const TagSighting* b : used)
                e.spread = std::fmax(e.spread, std::hypot(a->robotX - b->robotX, a->robotY - b->robotY));
        }
        e.theta = poseAt(pros::millis() - settings.latencyMs).theta;
        e.time = pros::millis();
        return e;
    }

    // estimatePose(), sanity checks, then moves odom's x/y (heading is left alone).
    // blend: 0-1, how far toward the estimate (negative = settings.blend). Returns true if odom moved.
    bool correctOdom(float blend = -1) {
        if (blend < 0) blend = settings.blend;
        if (!slowEnough()) { status = "moving"; return false; }
        auto e = estimatePose();
        if (!e) { status = "no known tags"; return false; }
        if (e->tagsUsed < settings.minTags) { status = "not enough tags"; return false; }
        if (e->spread > settings.maxSpread) { status = "tags disagree"; return false; }
        // compare with where odom was when the picture was taken, then shift the CURRENT pose by the difference
        lemlib::Pose then = poseAt(e->time - settings.latencyMs);
        float dx = e->x - then.x, dy = e->y - then.y;
        if (std::hypot(dx, dy) > settings.maxJump) { status = "jump too big"; return false; }
        lemlib::Pose now = chassis.getPose();
        chassis.setPose(now.x + blend * dx, now.y + blend * dy, now.theta);
        clearHistory(); // old poses are in the old frame now
        status = "corrected";
        return true;
    }

    // Background corrections, like DistCorrection. startAuto() once, then setAutoEnabled(true) only while
    // odom is in field coordinates.
    void startAuto() {
        if (autoTask != nullptr) return;
        autoTask = new pros::Task([this] {
            while (true) {
                if (autoEnabled.load()) correctOdom(settings.autoBlend);
                pros::delay(settings.autoPeriodMs);
            }
        });
    }
    void setAutoEnabled(bool on) { autoEnabled.store(on); }
    bool isAutoEnabled() const { return autoEnabled.load(); }

    // ------------------------------------------------------------------ 2. lock onto a tag
    // The tag with this id, if the camera sees it right now (any tag, even one not in the map).
    // If it sees more than one (identical tags on a goal), the closest one.
    std::optional<TagSighting> findTag(int id) {
        std::optional<TagSighting> best;
        for (const pros::AIVision::Object& o : readObjects()) {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::tag) || o.id != id) continue;
            TagSighting s = tagGeometry(o);
            if (best && s.heightPx <= best->heightPx) continue; // same id seen twice: keep the closest (biggest)
            if (const FieldTag* t = findTagInMap(id); t != nullptr && s.heightPx > 0) {
                s.known = true; // copies of an id are identical, so any copy's size works
                s.distance = focal() * t->size / s.heightPx / std::cos(s.cameraBearing * DEG);
            }
            best = s;
        }
        return best;
    }

    // Turns the robot until its front points at tag `id`. Blocking. true = locked on, false = timed out / lost it.
    // Tags in the map are aimed at from the tracking center (so an off-center camera still lines the robot up);
    // unknown tags just get centered in the picture.
    bool lockOnTag(int id, std::uint32_t timeoutMs, VisionLockParams params = {}) {
        return lockLoop([this, id] { return tagAimPoint(id); }, timeoutMs, params);
    }

    // Driver aim assist. Call every opcontrol loop while a button is held, and use the result as the turn input:
    //   chassis.arcade(forward, held ? Vision.aimAtTag(5, turn) : turn);
    // Returns driverTurn when the tag isn't in view.
    int aimAtTag(int id, int driverTurn, VisionLockParams params = {}) {
        return aimStep([this, id] { return tagAimPoint(id); }, driverTurn, params);
    }

    // ------------------------------------------------------------------ 3. field objects
    // Every object of this kind the camera sees right now, closest first.
    std::vector<VisionDetection> seeObjects(const VisionTarget& target) {
        std::vector<VisionDetection> out;
        lemlib::Pose pose = poseAt(pros::millis() - settings.latencyMs);
        for (const pros::AIVision::Object& o : readObjects()) {
            float left, top, w, h;
            if (!matches(o, target, left, top, w, h)) continue;
            if (w < target.minWidthPx || w <= 0) continue;
            float aspect = h / w;
            if (aspect < target.minAspect || aspect > target.maxAspect) continue;

            VisionDetection d;
            d.target = &target;
            d.w = w;
            d.h = h;
            d.cx = left + w / 2.0f;
            d.cy = top + h / 2.0f;
            float m = settings.edgeMarginPx;
            d.clipped = left <= m || top <= m || left + w >= settings.imageWidth - m ||
                        top + h >= settings.imageHeight - m;
            float camBearing = std::atan2(d.cx - settings.imageWidth / 2.0f, focal()) / DEG;
            // depth to the front face, plus half the width to get to the center (round things)
            float depth = focal() * target.width / w + target.width / 2.0f;
            float range = depth / std::cos(camBearing * DEG);
            placeFromCamera(pose, camBearing, range, d.x, d.y);
            d.distance = std::hypot(d.x - pose.x, d.y - pose.y);
            d.bearing = std::remainder(std::atan2(d.x - pose.x, d.y - pose.y) / DEG - pose.theta, 360.0f);
            out.push_back(d);
        }
        std::sort(out.begin(), out.end(), [](const VisionDetection& a, const VisionDetection& b) {
            if (a.clipped != b.clipped) return !a.clipped; // trust unclipped boxes first
            return a.distance < b.distance;
        });
        return out;
    }

    // The closest object of this kind, or nullopt
    std::optional<VisionDetection> findObject(const VisionTarget& target) {
        auto all = seeObjects(target);
        if (all.empty()) return std::nullopt;
        return all.front();
    }

    // The closest object's field point (theta = heading from the robot to it), to feed LemLib yourself:
    //   if (auto p = Vision.objectFieldPoint(CUP)) chassis.moveToPoint(p->x, p->y, 2000);
    // Waits up to searchMs for one to show up.
    std::optional<lemlib::Pose> objectFieldPoint(const VisionTarget& target, std::uint32_t searchMs = 0) {
        auto d = waitForObject(target, searchMs);
        if (!d) return std::nullopt;
        lemlib::Pose p = chassis.getPose();
        return lemlib::Pose(d->x, d->y, std::atan2(d->x - p.x, d->y - p.y) / DEG);
    }

    // Turns the robot onto the closest object of this kind with the live loop (keeps re-aiming as it turns).
    // Blocking. true = locked on.
    bool lockOnObject(const VisionTarget& target, std::uint32_t timeoutMs, VisionLockParams params = {}) {
        return lockLoop([this, &target] { return objectAimPoint(target); }, timeoutMs, params);
    }

    // Driver aim assist for objects (same as aimAtTag)
    int aimAtObject(const VisionTarget& target, int driverTurn, VisionLockParams params = {}) {
        return aimStep([this, &target] { return objectAimPoint(target); }, driverTurn, params);
    }

    // Works out the closest object's field point once, then LemLib turnToPoint. Blocking unless async.
    // false = nothing seen (no motion started).
    bool turnToObject(const VisionTarget& target, int timeoutMs, lemlib::TurnToPointParams params = {},
                      std::uint32_t searchMs = 300, bool async = false) {
        auto p = objectFieldPoint(target, searchMs);
        if (!p) return false;
        chassis.turnToPoint(p->x, p->y, timeoutMs, params, async);
        return true;
    }

    // Works out the closest object's field point, then LemLib moveToPoint to `stopShort` inches before it.
    // With refine on, keeps watching while driving and re-aims if the estimate moves more than refineThreshold.
    // Blocking. false = nothing seen (no motion started).
    bool driveToObject(const VisionTarget& target, int timeoutMs, VisionApproachParams params = {}) {
        std::uint32_t start = pros::millis();
        auto d = waitForObject(target, params.searchMs);
        if (!d) return false;

        float gx, gy;
        approachGoal(*d, params.stopShort, gx, gy);
        lemlib::MoveToPointParams mp{params.forwards, params.maxSpeed, params.minSpeed, params.earlyExitRange};
        auto remaining = [&] { return std::max(1, timeoutMs - (int)(pros::millis() - start)); };
        chassis.moveToPoint(gx, gy, remaining(), mp, true);

        while (params.refine && chassis.isInMotion()) {
            pros::delay(50);
            auto n = findObject(target);
            if (!n || n->clipped || n->distance < params.refineMinDistance) continue;
            float nx, ny;
            approachGoal(*n, params.stopShort, nx, ny);
            if (std::hypot(nx - gx, ny - gy) < params.refineThreshold) continue;
            gx = nx;
            gy = ny;
            chassis.cancelMotion();
            chassis.moveToPoint(gx, gy, remaining(), mp, true);
        }
        chassis.waitUntilDone();
        return true;
    }

  private:
    static constexpr float DEG = M_PI / 180.0f;
    static constexpr int HISTORY = 48; // 10 ms apart -> ~0.5 s

    lemlib::Chassis& chassis;
    std::vector<FieldTag> tags;
    std::vector<std::string> classNames;
    pros::Task* historyTask = nullptr;
    pros::Task* autoTask = nullptr;
    std::atomic<bool> autoEnabled{false};

    struct Stamped {
        std::uint32_t time = 0;
        lemlib::Pose pose{0, 0, 0};
    };
    Stamped history[HISTORY];
    int historyHead = 0, historyCount = 0;
    pros::Mutex historyMutex;

    // aim assist state
    std::uint32_t aimLastCall = 0;
    std::optional<lemlib::Pose> aimPoint;
    std::uint32_t aimLastSeen = 0;
    float aimPrevError = 0;

    // ---------------- sensor reads
    void loadClassNames() {
        classNames.clear();
        char buf[AIVISION_MAX_CLASSNAME_COUNT + 1] = {};
        int n = sensor.get_class_name(-1, buf); // -1 = how many classes the model has
        if (n == PROS_ERR || n <= 0) return;    // not plugged in yet: try again next time
        n = std::min(n, AIVISION_MAX_CLASSNAME_COUNT);
        for (int i = 0; i < n; i++) {
            buf[0] = 0;
            if (sensor.get_class_name(i, buf) == PROS_ERR) buf[0] = 0;
            buf[AIVISION_MAX_CLASSNAME_COUNT] = 0;
            classNames.emplace_back(buf);
        }
    }

    static bool sameName(const std::string& a, const char* b) {
        std::size_t n = std::strlen(b);
        if (a.size() != n || n == 0) return false;
        for (std::size_t i = 0; i < n; i++)
            if (std::tolower((unsigned char)a[i]) != std::tolower((unsigned char)b[i])) return false;
        return true;
    }

    std::vector<pros::AIVision::Object> readObjects() {
        int n = sensor.get_object_count();
        if (n == PROS_ERR || n <= 0) return {};
        return sensor.get_all_objects();
    }

    TagSighting tagGeometry(const pros::AIVision::Object& o) {
        const auto& t = o.object.tag;
        float px[4] = {(float)t.x0, (float)t.x1, (float)t.x2, (float)t.x3};
        float py[4] = {(float)t.y0, (float)t.y1, (float)t.y2, (float)t.y3};
        TagSighting s;
        s.id = o.id;
        float vSum = 0, allSum = 0;
        int vCount = 0;
        float m = settings.edgeMarginPx;
        for (int i = 0; i < 4; i++) {
            s.cx += px[i] / 4.0f;
            s.cy += py[i] / 4.0f;
            int j = (i + 1) % 4;
            float dx = px[j] - px[i], dy = py[j] - py[i];
            float len = std::hypot(dx, dy);
            allSum += len;
            if (std::fabs(dy) > std::fabs(dx)) { vSum += len; vCount++; } // a vertical edge
            if (px[i] <= m || py[i] <= m || px[i] >= settings.imageWidth - m || py[i] >= settings.imageHeight - m)
                s.clipped = true;
        }
        s.heightPx = vCount > 0 ? vSum / vCount : allSum / 4.0f;
        // which vertical edge is taller tells which way the tag is turned (the nearer edge looks bigger)
        float leftX = INFINITY, rightX = -INFINITY, leftH = 0, rightH = 0;
        for (int i = 0; i < 4; i++) {
            int j = (i + 1) % 4;
            float dx = px[j] - px[i], dy = py[j] - py[i];
            if (std::fabs(dy) <= std::fabs(dx)) continue;
            float mx = (px[i] + px[j]) / 2.0f, len = std::hypot(dx, dy);
            if (mx < leftX) { leftX = mx; leftH = len; }
            if (mx > rightX) { rightX = mx; rightH = len; }
        }
        if (vCount == 2 && s.heightPx > 0) s.skew = (rightH - leftH) / s.heightPx;
        s.cameraBearing = std::atan2(s.cx - settings.imageWidth / 2.0f, focal()) / DEG;
        return s;
    }

    bool matches(const pros::AIVision::Object& o, const VisionTarget& t, float& left, float& top, float& w, float& h) {
        switch (t.kind) {
        case VisionKind::AIObject: {
            if (!pros::AIVision::is_type(o, pros::AivisionDetectType::object)) return false;
            if (t.className != nullptr ? !sameName(className(o.id), t.className) : o.id != t.id) return false;
            const auto& e = o.object.element;
            if (e.score < t.minScore) return false;
            left = e.xoffset; top = e.yoffset; w = e.width; h = e.height;
            return true;
        }
        case VisionKind::Color:
        case VisionKind::Code: {
            if (o.id != t.id) return false;
            auto type = t.kind == VisionKind::Color ? pros::AivisionDetectType::color : pros::AivisionDetectType::code;
            if (!pros::AIVision::is_type(o, type)) return false;
            const auto& c = o.object.color;
            left = c.xoffset; top = c.yoffset; w = c.width; h = c.height;
            return true;
        }
        }
        return false;
    }

    // ---------------- geometry
    // A point `range` inches from the camera at `camBearing` degrees off the camera's center line -> field x/y
    void placeFromCamera(const lemlib::Pose& pose, float camBearing, float range, float& x, float& y) {
        float th = pose.theta * DEG;
        float camX = pose.x + camera.forward * std::sin(th) + camera.right * std::cos(th);
        float camY = pose.y + camera.forward * std::cos(th) - camera.right * std::sin(th);
        float ray = (pose.theta + camera.yaw + camBearing) * DEG;
        x = camX + range * std::sin(ray);
        y = camY + range * std::cos(ray);
    }

    void approachGoal(const VisionDetection& d, float stopShort, float& gx, float& gy) {
        lemlib::Pose p = chassis.getPose();
        float dx = d.x - p.x, dy = d.y - p.y;
        float len = std::hypot(dx, dy);
        float k = len > stopShort && len > 1e-3f ? (len - stopShort) / len : 0;
        gx = p.x + dx * k;
        gy = p.y + dy * k;
    }

    std::optional<VisionDetection> waitForObject(const VisionTarget& target, std::uint32_t searchMs) {
        std::uint32_t end = pros::millis() + searchMs;
        while (true) {
            auto d = findObject(target);
            if (d || pros::millis() >= end) return d;
            pros::delay(20);
        }
    }

    // Field point to aim the robot's front at, for tag `id`. Tags in the map: the point at the measured distance.
    // Unknown tags (no size, so no distance): a point far away along the camera ray, which centers it in the picture.
    std::optional<lemlib::Pose> tagAimPoint(int id) {
        auto s = findTag(id);
        if (!s) return std::nullopt;
        lemlib::Pose pose = poseAt(pros::millis() - settings.latencyMs);
        // where the CAMERA sees it (not the map), so it still locks on if odom is off
        float range = s->known && s->distance > 0 ? s->distance : 1000.0f;
        float x, y;
        placeFromCamera(pose, s->cameraBearing, range, x, y);
        return lemlib::Pose(x, y, 0);
    }

    std::optional<lemlib::Pose> objectAimPoint(const VisionTarget& target) {
        auto d = findObject(target);
        if (!d) return std::nullopt;
        return lemlib::Pose(d->x, d->y, 0);
    }

    // Heading error (degrees, + = turn right) from the robot's front to a field point
    float headingErrorTo(const lemlib::Pose& point) {
        lemlib::Pose p = chassis.getPose();
        float want = std::atan2(point.x - p.x, point.y - p.y) / DEG;
        return std::remainder(want - p.theta, 360.0f);
    }

    float pdOutput(float error, float prevError, const VisionLockParams& params) {
        float out = params.kP * error + params.kD * (error - prevError);
        out = std::clamp(out, -params.maxSpeed, params.maxSpeed);
        if (std::fabs(error) > params.tolerance && std::fabs(out) < params.minSpeed)
            out = std::copysign(params.minSpeed, error);
        return out;
    }

    void smoothInto(std::optional<lemlib::Pose>& kept, const lemlib::Pose& fresh, float alpha) {
        if (!kept) { kept = fresh; return; }
        kept->x += alpha * (fresh.x - kept->x);
        kept->y += alpha * (fresh.y - kept->y);
    }

    // The live turning loop. sight() returns the field point to aim at (nullopt = not seen right now).
    // Vision only moves the point; odom closes the loop at 100 Hz, so it keeps turning to the last
    // known spot through a dropped frame.
    template <class Sight> bool lockLoop(Sight sight, std::uint32_t timeoutMs, const VisionLockParams& params) {
        chassis.cancelAllMotions();
        std::uint32_t start = pros::millis(), lastSeen = 0, inTolSince = 0;
        std::optional<lemlib::Pose> point;
        float prevError = 0;
        bool first = true, locked = false;
        while (pros::millis() - start < timeoutMs) {
            std::uint32_t now = pros::millis();
            if (auto fresh = sight()) {
                smoothInto(point, *fresh, params.smoothing);
                lastSeen = now;
            }
            if (!point) {
                if (now - start > params.lostMs) break; // never saw it
                chassis.arcade(0, 0, true);
                pros::delay(10);
                continue;
            }
            if (now - lastSeen > params.lostMs) break;
            float error = headingErrorTo(*point);
            if (first) { prevError = error; first = false; }
            if (std::fabs(error) < params.tolerance) {
                if (inTolSince == 0) inTolSince = now;
                if (now - inTolSince >= params.settleMs) { locked = true; break; }
            } else {
                inTolSince = 0;
            }
            chassis.arcade(0, (int)std::lround(pdOutput(error, prevError, params)), true);
            prevError = error;
            pros::delay(10);
        }
        chassis.arcade(0, 0, true);
        return locked;
    }

    // One step of driver aim assist
    template <class Sight> int aimStep(Sight sight, int driverTurn, const VisionLockParams& params) {
        std::uint32_t now = pros::millis();
        if (now - aimLastCall > 200) { aimPoint.reset(); aimLastSeen = 0; } // button was let go: start fresh
        aimLastCall = now;
        if (auto fresh = sight()) {
            bool start = !aimPoint;
            smoothInto(aimPoint, *fresh, params.smoothing);
            aimLastSeen = now;
            if (start) aimPrevError = headingErrorTo(*aimPoint);
        }
        if (!aimPoint || now - aimLastSeen > params.lostMs) return driverTurn;
        float error = headingErrorTo(*aimPoint);
        float out = std::fabs(error) < params.tolerance ? 0 : pdOutput(error, aimPrevError, params);
        aimPrevError = error;
        return (int)std::lround(out);
    }

    // ---------------- pose history (to match a picture with where the robot was when it was taken)
    void recordPose() {
        lemlib::Pose p = chassis.getPose();
        historyMutex.take();
        history[historyHead] = {pros::millis(), p};
        historyHead = (historyHead + 1) % HISTORY;
        historyCount = std::min(historyCount + 1, HISTORY);
        historyMutex.give();
    }

    void clearHistory() {
        historyMutex.take();
        historyCount = 0;
        historyMutex.give();
    }

    // Odom pose at `time` (closest recorded one; the current pose if the history doesn't go back that far)
    lemlib::Pose poseAt(std::uint32_t time) {
        lemlib::Pose best = chassis.getPose();
        std::uint32_t bestGap = 0xFFFFFFFF;
        historyMutex.take();
        for (int i = 0; i < historyCount; i++) {
            const Stamped& s = history[(historyHead - 1 - i + HISTORY) % HISTORY];
            std::uint32_t gap = s.time > time ? s.time - time : time - s.time;
            if (gap < bestGap) { bestGap = gap; best = s.pose; }
        }
        historyMutex.give();
        return best;
    }

    bool slowEnough() {
        lemlib::Pose v = lemlib::getSpeed();
        return std::hypot(v.x, v.y) <= settings.maxLinearSpeed && std::fabs(v.theta) <= settings.maxTurnSpeed;
    }
};
