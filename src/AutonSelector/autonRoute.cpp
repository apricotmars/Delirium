#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "AutonSelector/autonScreen.hpp"

/////
// ROUTE PREVIEW MATH
// Turns an AutonRoute (the route:: steps in autonomousRoutines.hpp) into the path the brain screen animates.
// It pretends to be the robot: speeds up, drives, turns, swings, and slows down like a LemLib motion would.
// It's a prediction, not a recording. Nothing here moves the real robot.
/////

// ---------------------------------------------------------------------
// PREVIEW SETTINGS (these only change the drawing and the animation, never the real robot)
// ---------------------------------------------------------------------
namespace route {
const double ROBOT_LENGTH = 15.0;  // inches, front to back. PLACEHOLDER: measure your robot
const double ROBOT_WIDTH = 15.0;   // inches, side to side. PLACEHOLDER: measure your robot
}  // namespace route

namespace {
const double TRACK_WIDTH = 12.5;  // inches from the left wheels to the right wheels. Same as lemlib::Drivetrain in main.cpp
const double TOP_SPEED = 52.0;    // inches per second at speed 127. 3.25" wheels at 360 rpm is 61.3 on paper, real robots are slower
const double DRIVE_ACCEL = 90.0;  // inches per second, per second (how fast it speeds up and slows down)
const double TURN_ACCEL = 900.0;  // degrees per second, per second
const double SETTLE_TIME = 0.1;   // seconds the robot sits still at the end of each motion. Same as the 100 ms small error timeout in main.cpp

// To make the animation's timing match the real robot: time a real run with a stopwatch, then
// raise TOP_SPEED / DRIVE_ACCEL if the preview is slower, or lower them if it's faster.

// ---------------------------------------------------------------------
// Everything below here does the work. You shouldn't need to change it
// ---------------------------------------------------------------------
const double CLOSE = 7.5;            // inches. Like LemLib, moveToPoint and moveToPose stop steering this close to the target
const double STEER_GAIN = 6.0;       // degrees per second of turning for each degree the robot is pointed off
const double STEER_ACCEL = 3000.0;   // how fast the turn rate can change while driving (degrees per second, per second)
const double MAX_ROUTE_TIME = 90.0;  // seconds. The preview stops here no matter what
const double DT = 0.005;             // seconds per simulation tick
const int TICKS_PER_SAMPLE = 4;      // ROUTE_SAMPLE_TIME / DT

const double DEG = M_PI / 180.0;
const double RAD = 180.0 / M_PI;

double inchesPerSecond(double speed) { return std::min(std::fabs(speed), 127.0) / 127.0 * TOP_SPEED; }

// The fastest you can go with `remaining` left and still stop in time (signed like remaining)
double brakingSpeed(double remaining, double maxSpeed, double accel) {
  return std::copysign(std::min(maxSpeed, std::sqrt(2.0 * accel * std::fabs(remaining))), remaining);
}

// Moves `current` toward `target`, but by no more than maxChange
double approach(double current, double target, double maxChange) {
  if (target > current) return std::min(target, current + maxChange);
  return std::max(target, current - maxChange);
}

// How far to turn from `current` to reach `target`, like LemLib's AngularDirection
double turnAmount(double current, double target, lemlib::AngularDirection direction) {
  double shortest = std::remainder(target - current, 360.0);  // -180 to 180
  switch (direction) {
    case lemlib::AngularDirection::CW_CLOCKWISE:
      return shortest < 0 ? shortest + 360.0 : shortest;
    case lemlib::AngularDirection::CCW_COUNTERCLOCKWISE:
      return shortest > 0 ? shortest - 360.0 : shortest;
    default:  // AUTO
      return shortest;
  }
}

bool isMotion(const RouteStep& s) {
  switch (s.type) {
    case RouteStep::MOVE_TO_POINT:
    case RouteStep::MOVE_TO_POSE:
    case RouteStep::TURN_TO_HEADING:
    case RouteStep::TURN_TO_POINT:
    case RouteStep::SWING_TO_HEADING:
    case RouteStep::SWING_TO_POINT:
    case RouteStep::FOLLOW:
      return true;
    default:
      return false;
  }
}

struct FieldPoint {
  double x, y;
};

// How odom lines up with the field: the odom pose (ox, oy, ot) is the field pose (fx, fy, fh)
struct Frame {
  double ox = 0, oy = 0, ot = 0;
  double fx = 0, fy = 0, fh = 0;
};

RoutePose odomToField(const Frame& f, double x, double y, double heading) {
  double turn = (f.fh - f.ot) * DEG;
  double dx = x - f.ox, dy = y - f.oy;
  RoutePose out;
  out.x = f.fx + dx * std::cos(turn) + dy * std::sin(turn);
  out.y = f.fy - dx * std::sin(turn) + dy * std::cos(turn);
  out.heading = heading + f.fh - f.ot;
  return out;
}

// The other way: a field pose to odom
RoutePose fieldToOdom(const Frame& f, double x, double y, double heading) {
  double turn = (f.fh - f.ot) * DEG;
  double dx = x - f.fx, dy = y - f.fy;
  RoutePose out;
  out.x = f.ox + dx * std::cos(turn) - dy * std::sin(turn);
  out.y = f.oy + dx * std::sin(turn) + dy * std::cos(turn);
  out.heading = heading - (f.fh - f.ot);
  return out;
}

Frame startFrame(const AutonRoute& route) {
  RoutePose o = routeOdomStart(route);
  return {o.x, o.y, o.heading, route.start.x, route.start.y, route.start.heading};
}

class RouteSim {
 public:
  RouteSim(const AutonRoute& r) : route(r), frame(startFrame(r)) {
    x = r.start.x;
    y = r.start.y;
    h = r.start.heading;
    record();
  }

  RoutePlan run() {
    for (size_t i = 0; i < route.steps.size(); i++) {
      if (seconds() >= MAX_ROUTE_TIME) break;
      step = (int)i;
      const RouteStep& s = route.steps[i];
      if (isMotion(s)) {
        // a motion can't start before the code gets to it, or before the motion before it is done (LemLib queues them)
        holdUntil(codeTime);
        double start = seconds();
        plan.stepStart.push_back((float)start);
        progress.clear();
        travelled = 0;
        doMotion(s);
        motionEnd = seconds();
        plan.stepEnd.push_back((float)motionEnd);
        // async: the lines after it run right away, while the robot is still moving
        codeTime = s.async ? start : motionEnd;
      } else {
        plan.stepStart.push_back((float)codeTime);
        doCode(s);
        plan.stepEnd.push_back((float)codeTime);
      }
      // where the next motion would start from (it waits for this one to finish)
      RoutePose end = poseAt(std::max(codeTime, motionEnd));
      plan.stepEndOdom.push_back(fieldToOdom(frame, end.x, end.y, end.heading));
    }
    holdUntil(codeTime);  // a delay at the very end still takes time
    // keep the step lists the same length as the route, even if the time limit cut it short
    while (plan.stepStart.size() < route.steps.size()) plan.stepStart.push_back((float)seconds());
    while (plan.stepEnd.size() < route.steps.size()) plan.stepEnd.push_back((float)seconds());
    while (plan.stepEndOdom.size() < route.steps.size()) plan.stepEndOdom.push_back(fieldToOdom(frame, x, y, h));
    if (ticks % TICKS_PER_SAMPLE != 0) record();  // the very end
    plan.duration = (float)seconds();
    return plan;
  }

 private:
  struct Progress {
    double time, amount;
  };

  const AutonRoute& route;
  Frame frame;
  RoutePlan plan;
  double x = 0, y = 0, h = 0;  // field inches and degrees (h keeps counting past 360, like the IMU)
  double v = 0;                // inches per second, + = forward
  double w = 0;                // degrees per second, + = clockwise
  long ticks = 0;
  int step = 0;

  double codeTime = 0;   // seconds: where the auton code is. Behind the robot while an async motion runs
  double motionEnd = 0;  // seconds: when the last motion finished
  bool angleProgress = false;   // the motion's progress is in degrees (turns) instead of inches
  double travelled = 0;         // how far the current motion has gone, like LemLib's waitUntil() distance
  std::vector<Progress> progress;  // travelled over time, for waitUntil()

  double seconds() const { return ticks * DT; }

  void record() { plan.samples.push_back({(float)x, (float)y, (float)h, step}); }

  // Moves the robot one tick at speed newV while turning at newW
  void tick(double newV, double newW) {
    double mid = (h + newW * DT / 2.0) * DEG;  // heading halfway through the tick
    x += newV * DT * std::sin(mid);
    y += newV * DT * std::cos(mid);
    h += newW * DT;
    v = newV;
    w = newW;
    ticks++;
    travelled += angleProgress ? std::fabs(newW * DT) : std::fabs(newV * DT);
    progress.push_back({seconds(), travelled});
    if (ticks % TICKS_PER_SAMPLE == 0) record();
  }

  void holdUntil(double time) {
    while (seconds() < time - DT / 2.0 && seconds() < MAX_ROUTE_TIME) tick(0, 0);
  }

  void settle() {
    v = 0;
    w = 0;
    holdUntil(seconds() + SETTLE_TIME);
  }

  // The robot's field pose at `time` (from the saved samples if it's in the past)
  RoutePose poseAt(double time) const {
    if (time >= seconds() - 1e-9 || plan.samples.empty()) return {x, y, h};
    double exact = time / ROUTE_SAMPLE_TIME;
    int i = std::clamp((int)exact, 0, (int)plan.samples.size() - 1);
    int j = std::min(i + 1, (int)plan.samples.size() - 1);
    double f = std::clamp(exact - i, 0.0, 1.0);
    const RouteSample& a = plan.samples[i];
    const RouteSample& b = plan.samples[j];
    return {a.x + (b.x - a.x) * f, a.y + (b.y - a.y) * f, a.heading + (b.heading - a.heading) * f};
  }

  // A motion that runs out of time stops where it is, like LemLib. Counted if it wasn't there yet
  bool timeUp(double start, int timeout, bool notThere) {
    if (seconds() - start < timeout / 1000.0 && seconds() < MAX_ROUTE_TIME) return false;
    if (notThere) plan.timedOutSteps++;
    v = 0;
    w = 0;
    return true;
  }

  FieldPoint toField(double ox, double oy) const {
    RoutePose f = odomToField(frame, ox, oy, 0);
    return {f.x, f.y};
  }
  double toFieldHeading(double theta) const { return theta + frame.fh - frame.ot; }

  void addMarker(const std::string& label) {
    RoutePose p = poseAt(codeTime);
    plan.markers.push_back({(float)p.x, (float)p.y, (float)codeTime, label});
  }

  // Lines that don't drive. They happen at codeTime, which can be in the middle of an async motion
  void doCode(const RouteStep& s) {
    switch (s.type) {
      case RouteStep::DELAY:
        addMarker(s.label.empty() ? "Wait" : s.label);
        codeTime += s.amount / 1000.0;
        break;
      case RouteStep::ACTION:
        addMarker(s.label);
        break;
      case RouteStep::WAIT_UNTIL: {
        // until the last motion has gone this far, or it's done
        double until = motionEnd;
        for (const Progress& p : progress) {
          if (p.amount >= s.amount) {
            until = p.time;
            break;
          }
        }
        codeTime = std::max(codeTime, until);
        break;
      }
      case RouteStep::WAIT_UNTIL_DONE:
        codeTime = std::max(codeTime, motionEnd);
        break;
      case RouteStep::SET_POSE: {
        RoutePose here = poseAt(codeTime);
        frame = {s.x, s.y, s.theta, here.x, here.y, here.heading};
        break;
      }
      default:
        break;
    }
  }

  void doMotion(const RouteStep& s) {
    double start = seconds();
    switch (s.type) {
      case RouteStep::MOVE_TO_POINT:
        angleProgress = false;
        moveToPoint(s, start);
        break;
      case RouteStep::MOVE_TO_POSE:
        angleProgress = false;
        moveToPose(s, start);
        break;
      case RouteStep::TURN_TO_HEADING:
        angleProgress = true;
        turnBy(turnAmount(h, toFieldHeading(s.theta), s.direction), s, false, start);
        break;
      case RouteStep::SWING_TO_HEADING:
        angleProgress = true;
        turnBy(turnAmount(h, toFieldHeading(s.theta), s.direction), s, true, start);
        break;
      case RouteStep::TURN_TO_POINT:
      case RouteStep::SWING_TO_POINT: {
        angleProgress = true;
        FieldPoint p = toField(s.x, s.y);
        double target = std::atan2(p.x - x, p.y - y) * RAD;
        if (!s.forwards) target += 180.0;
        turnBy(turnAmount(h, target, s.direction), s, s.type == RouteStep::SWING_TO_POINT, start);
        break;
      }
      case RouteStep::FOLLOW:
        angleProgress = false;
        follow(s, start);
        break;
      default:
        break;
    }
  }

  // Turn in place (turnTo...) or swing with one side locked (swingTo...) by `amount` degrees
  void turnBy(double amount, const RouteStep& s, bool isSwing, double start) {
    double goal = h + amount;
    double sideSpeed = inchesPerSecond(s.maxSpeed);
    double minSide = inchesPerSecond(s.minSpeed);
    bool chain = s.minSpeed > 0;  // motion chaining: don't slow down below minSpeed, and move on early

    // fastest turn rate, and how many inches the robot moves forward per degree of turning
    double perInch = (isSwing ? 1.0 : 2.0) / TRACK_WIDTH * RAD;
    double maxTurn = sideSpeed * perInch, minTurn = minSide * perInch;
    double inchesPerDegree = 0;
    // the right side moving (left locked) turning right (clockwise) drives backward; the left side moving drives forward
    if (isSwing) inchesPerDegree = TRACK_WIDTH / 2.0 * DEG * (s.lockedSide == lemlib::DriveSide::LEFT ? -1.0 : 1.0);

    double lastRemaining = amount;
    while (true) {
      double remaining = goal - h;
      if (chain && (std::fabs(remaining) < s.earlyExitRange || remaining * lastRemaining < 0)) return;  // keeps turning into the next motion
      lastRemaining = remaining;
      if (!chain && std::fabs(remaining) < 0.3 && std::fabs(w) < 10.0) break;
      if (timeUp(start, s.timeout, std::fabs(remaining) > 1.0)) return;
      double target = brakingSpeed(remaining, maxTurn, TURN_ACCEL);
      if (chain) target = std::copysign(std::max(std::fabs(target), minTurn), remaining);
      double newW = approach(w, target, TURN_ACCEL * DT);
      tick(newW * inchesPerDegree, newW);
    }
    h = goal;
    settle();
  }

  // One tick of steering toward the aim point (ax, ay), driving forward (dir 1) or backward (dir -1).
  // remaining = inches left to go, so it slows down in time. minV = slowest it's allowed to go (motion chaining)
  void steerTick(double ax, double ay, double dir, double top, double remaining, double minV) {
    double bearing = std::atan2(ax - x, ay - y) * RAD;
    if (dir < 0) bearing += 180.0;  // driving backward: point the back at it
    double error = std::remainder(bearing - h, 360.0);  // + = aim point is to the right
    double maxTurn = top * 2.0 / TRACK_WIDTH * RAD;
    double lineUp = std::max(0.0, std::cos(error * DEG));

    // curve along the arc that passes through the aim point, so the turn rate grows with speed
    double aimDist = std::max(std::hypot(ax - x, ay - y), CLOSE / 2.0);
    double arcTurn = std::fabs(v) * 2.0 * std::sin(error * DEG) / aimDist * RAD;
    // pointed well away from the aim point (like at the start): turn toward it, mostly in place
    double spinTurn = STEER_GAIN * error * (1.0 - lineUp);
    double newW = approach(w, std::clamp(arcTurn + spinTurn, -maxTurn, maxTurn), STEER_ACCEL * DT);

    // slow way down while pointed the wrong way, like LemLib scales speed by how far off the heading is
    double targetV = std::max(minV, std::min(top, std::sqrt(2.0 * DRIVE_ACCEL * remaining))) * lineUp * lineUp;
    // turning uses up some of the wheels' speed
    double room = std::max(0.0, top - std::fabs(newW) * DEG * TRACK_WIDTH / 2.0);
    targetV = dir * std::min(targetV, room);
    tick(approach(v, targetV, DRIVE_ACCEL * DT), newW);
  }

  // Close to the target: stop steering and roll straight to the spot closest to (tx, ty), like LemLib.
  // True when done (stopped there, or with minV > 0, rolled past it)
  bool finishTick(double tx, double ty, double top, double minV) {
    double ahead = (tx - x) * std::sin(h * DEG) + (ty - y) * std::cos(h * DEG);  // + = in front of the robot
    if (minV > 0 && ahead * v <= 0 && std::fabs(v) > 0) return true;
    if (std::fabs(ahead) < 0.1 && std::fabs(v) < 3.0 && std::fabs(w) < 10.0) return true;
    double target = brakingSpeed(ahead, top, DRIVE_ACCEL);
    if (minV > 0) target = std::copysign(std::max(std::fabs(target), minV), ahead);
    tick(approach(v, target, DRIVE_ACCEL * DT), approach(w, 0, STEER_ACCEL * DT));
    return false;
  }

  // Motion chaining (minSpeed): move on once it's within earlyExitRange, or past the target going (dx, dy)
  bool chainDone(const RouteStep& s, double tx, double ty, double dx, double dy) const {
    if (s.minSpeed <= 0) return false;
    if (std::hypot(tx - x, ty - y) < s.earlyExitRange) return true;
    return (tx - x) * dx + (ty - y) * dy < 0;
  }

  void moveToPoint(const RouteStep& s, double start) {
    FieldPoint p = toField(s.x, s.y);
    double dir = s.forwards ? 1.0 : -1.0;
    double top = inchesPerSecond(s.maxSpeed), minV = inchesPerSecond(s.minSpeed);
    double dx = p.x - x, dy = p.y - y;  // the way to the target from the start
    bool close = false;
    while (true) {
      double dist = std::hypot(p.x - x, p.y - y);
      if (chainDone(s, p.x, p.y, dx, dy)) return;  // keeps its speed into the next motion
      if (timeUp(start, s.timeout, dist > 1.0)) return;
      if (dist < CLOSE) close = true;
      if (close) {
        if (finishTick(p.x, p.y, top, minV)) break;
      } else {
        steerTick(p.x, p.y, dir, top, dist, minV);
      }
    }
    if (s.minSpeed <= 0) settle();
  }

  // Boomerang: aims at a carrot point in front of the target so the robot arrives facing the target's angle
  void moveToPose(const RouteStep& s, double start) {
    FieldPoint p = toField(s.x, s.y);
    double heading = toFieldHeading(s.theta);
    double dir = s.forwards ? 1.0 : -1.0;
    double top = inchesPerSecond(s.maxSpeed), minV = inchesPerSecond(s.minSpeed);
    double dx = dir * std::sin(heading * DEG), dy = dir * std::cos(heading * DEG);  // the way it's going at the end
    bool close = false;
    while (true) {
      double dist = std::hypot(p.x - x, p.y - y);
      if (chainDone(s, p.x, p.y, dx, dy)) return;
      if (timeUp(start, s.timeout, dist > 1.0)) return;
      if (dist < CLOSE) close = true;
      if (close) {
        if (finishTick(p.x, p.y, top, minV)) break;
      } else {
        double lead = s.lead * dist;
        steerTick(p.x - lead * dx, p.y - lead * dy, dir, top, dist, minV);
      }
    }
    if (s.minSpeed > 0) return;
    // it ends facing the target's angle
    double error = turnAmount(h, heading, lemlib::AngularDirection::AUTO);
    if (std::fabs(error) > 1.0) {
      RouteStep turn = s;
      turn.minSpeed = 0;
      turnBy(error, turn, false, start);  // turnBy settles at the end
      return;
    }
    settle();
  }

  // Pure pursuit: follows the lines through the path's points, aiming `lookahead` inches ahead
  void follow(const RouteStep& s, double start) {
    if (s.points.empty()) return;
    std::vector<FieldPoint> path = {{x, y}};
    for (const RoutePose& p : s.points) path.push_back(toField(p.x, p.y));
    const FieldPoint& end = path.back();
    double dir = s.forwards ? 1.0 : -1.0;
    double top = inchesPerSecond(s.maxSpeed);
    double lookahead = std::max(1.0f, s.lookahead);
    size_t seg = 0;  // the robot is following the line from path[seg] to path[seg + 1]

    while (true) {
      double toEnd = std::hypot(end.x - x, end.y - y);
      if (timeUp(start, s.timeout, toEnd > 1.0)) return;
      // closest spot on the current line; move to the next line once the robot is past this one's end
      double t = 0, ax = 0, ay = 0, bx = 0, by = 0;
      while (true) {
        ax = path[seg].x, ay = path[seg].y, bx = path[seg + 1].x, by = path[seg + 1].y;
        double len2 = (bx - ax) * (bx - ax) + (by - ay) * (by - ay);
        t = len2 > 1e-9 ? ((x - ax) * (bx - ax) + (y - ay) * (by - ay)) / len2 : 1.0;
        bool nearCorner = std::hypot(x - bx, y - by) < lookahead;
        if ((t >= 1.0 || nearCorner) && seg + 2 < path.size()) {
          seg++;
          continue;
        }
        break;
      }
      t = std::clamp(t, 0.0, 1.0);
      double cx = ax + t * (bx - ax), cy = ay + t * (by - ay);

      // inches left along the path
      double remaining = std::hypot(bx - cx, by - cy);
      for (size_t i = seg + 2; i < path.size(); i++) remaining += std::hypot(path[i].x - path[i - 1].x, path[i].y - path[i - 1].y);

      if (remaining < 3.0 && toEnd < 3.0) {
        if (finishTick(end.x, end.y, top, 0)) break;
        continue;
      }

      // look-ahead point: `lookahead` inches farther along the path. Near the end it keeps going past the
      // end in a straight line, so the robot doesn't swerve at the last point
      double lx = cx, ly = cy, need = lookahead;
      bool found = false;
      for (size_t i = seg + 1; i < path.size(); i++) {
        double sx = path[i].x - lx, sy = path[i].y - ly, len = std::hypot(sx, sy);
        if (len >= need) {
          lx += sx * need / len;
          ly += sy * need / len;
          found = true;
          break;
        }
        need -= len;
        lx = path[i].x;
        ly = path[i].y;
      }
      if (!found) {
        double sx = end.x - path[path.size() - 2].x, sy = end.y - path[path.size() - 2].y, len = std::hypot(sx, sy);
        if (len > 1e-6) {
          lx += sx * need / len;
          ly += sy * need / len;
        }
      }
      steerTick(lx, ly, dir, top, std::max(remaining, toEnd), 0);
    }
    settle();
  }
};

// A number for the screen: up to 2 decimals, without extra zeros (24, 4.75, -0.5)
std::string number(double n, int decimals = 2) {
  char buf[24];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, n);
  std::string s = buf;
  s.erase(s.find_last_not_of('0') + 1);
  if (s.back() == '.') s.pop_back();
  if (s == "-0") s = "0";
  return s;
}

std::string pointText(double x, double y) { return "(" + number(x) + ", " + number(y) + ")"; }

std::string directionText(lemlib::AngularDirection d) {
  if (d == lemlib::AngularDirection::CW_CLOCKWISE) return " CW";
  if (d == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE) return " CCW";
  return "";
}

std::string lockedText(lemlib::DriveSide side) { return side == lemlib::DriveSide::LEFT ? " (left locked)" : " (right locked)"; }

// For code: up to 3 decimals, so numbers like 116.647 come back out the way they went in
std::string code(double n) { return number(n, 3); }

std::string quoted(const std::string& text) {
  std::string out = "\"";
  for (char c : text) {
    if (c == '"' || c == '\\') out += '\\';
    out += c;
  }
  return out + "\"";
}

// The params struct, with only the ones that aren't LemLib's defaults, in the order LemLib declares them: {.forwards = false}
std::string paramsCode(const RouteStep& s, bool hasForwards, bool hasDirection, bool hasLead) {
  std::vector<std::string> p;
  if (hasForwards && !s.forwards) p.push_back(".forwards = false");
  if (hasDirection && s.direction == lemlib::AngularDirection::CW_CLOCKWISE) p.push_back(".direction = lemlib::AngularDirection::CW_CLOCKWISE");
  if (hasDirection && s.direction == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE)
    p.push_back(".direction = lemlib::AngularDirection::CCW_COUNTERCLOCKWISE");
  if (hasLead && std::fabs(s.lead - 0.6f) > 1e-4f) p.push_back(".lead = " + code(s.lead));
  if (s.maxSpeed != 127) p.push_back(".maxSpeed = " + code(s.maxSpeed));
  if (s.minSpeed != 0) p.push_back(".minSpeed = " + code(s.minSpeed));
  if (s.earlyExitRange != 0) p.push_back(".earlyExitRange = " + code(s.earlyExitRange));
  std::string out = "{";
  for (size_t i = 0; i < p.size(); i++) out += (i > 0 ? ", " : "") + p[i];
  return out + "}";
}

// The end of a motion call: ", {params}, false)" or ", {params})" or ")"
std::string callEnd(const RouteStep& s, const std::string& params) {
  if (!s.async) return ", " + params + ", false)";
  if (params != "{}") return ", " + params + ")";
  return ")";
}

std::string sideCode(lemlib::DriveSide side) { return side == lemlib::DriveSide::LEFT ? "lemlib::DriveSide::LEFT" : "lemlib::DriveSide::RIGHT"; }

RouteStep motion(RouteStep::Type type, float x, float y, float theta, int timeout, bool forwards, float maxSpeed, float minSpeed,
                 float earlyExitRange, bool async) {
  RouteStep s;
  s.type = type;
  s.x = x;
  s.y = y;
  s.theta = theta;
  s.timeout = timeout;
  s.forwards = forwards;
  s.maxSpeed = maxSpeed;
  s.minSpeed = minSpeed;
  s.earlyExitRange = earlyExitRange;
  s.async = async;
  return s;
}
}  // namespace

// ---------------------------------------------------------------------
// route:: step helpers
// ---------------------------------------------------------------------
namespace route {
RouteStep setPose(double x, double y, double theta) {
  RouteStep s;
  s.type = RouteStep::SET_POSE;
  s.x = x;
  s.y = y;
  s.theta = theta;
  return s;
}

RouteStep moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams p, bool async) {
  return motion(RouteStep::MOVE_TO_POINT, x, y, 0, timeout, p.forwards, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
}

RouteStep moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams p, bool async) {
  RouteStep s = motion(RouteStep::MOVE_TO_POSE, x, y, theta, timeout, p.forwards, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
  s.lead = p.lead;
  return s;
}

RouteStep turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams p, bool async) {
  RouteStep s = motion(RouteStep::TURN_TO_HEADING, 0, 0, theta, timeout, true, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
  s.direction = p.direction;
  return s;
}

RouteStep turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams p, bool async) {
  RouteStep s = motion(RouteStep::TURN_TO_POINT, x, y, 0, timeout, p.forwards, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
  s.direction = p.direction;
  return s;
}

RouteStep swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeout, lemlib::SwingToHeadingParams p, bool async) {
  RouteStep s = motion(RouteStep::SWING_TO_HEADING, 0, 0, theta, timeout, true, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
  s.direction = p.direction;
  s.lockedSide = lockedSide;
  return s;
}

RouteStep swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout, lemlib::SwingToPointParams p, bool async) {
  RouteStep s = motion(RouteStep::SWING_TO_POINT, x, y, 0, timeout, p.forwards, p.maxSpeed, p.minSpeed, p.earlyExitRange, async);
  s.direction = p.direction;
  s.lockedSide = lockedSide;
  return s;
}

// Reads the path file the same way LemLib does: one "x, y, speed" per line, up to "endData"
RouteStep follow(const asset& path, float lookahead, int timeout, bool forwards, bool async) {
  RouteStep s = motion(RouteStep::FOLLOW, 0, 0, 0, timeout, forwards, 0, 0, 0, async);
  s.lookahead = lookahead;
  std::string text((const char*)path.buf, path.size);
  size_t at = 0;
  while (at < text.size()) {
    size_t end = text.find('\n', at);
    if (end == std::string::npos) end = text.size();
    std::string line = text.substr(at, end - at);
    at = end + 1;
    if (line.rfind("endData", 0) == 0) break;
    double px, py, speed;
    if (std::sscanf(line.c_str(), "%lf, %lf, %lf", &px, &py, &speed) != 3) continue;
    s.points.push_back({px, py, 0});
    s.maxSpeed = std::max(s.maxSpeed, (float)speed);
  }
  if (s.maxSpeed <= 0) s.maxSpeed = 127;
  if (!s.points.empty()) {
    s.x = s.points.back().x;
    s.y = s.points.back().y;
  }
  return s;
}

RouteStep waitUntil(float dist) {
  RouteStep s;
  s.type = RouteStep::WAIT_UNTIL;
  s.amount = dist;
  return s;
}

RouteStep waitUntilDone() {
  RouteStep s;
  s.type = RouteStep::WAIT_UNTIL_DONE;
  return s;
}

RouteStep delay(int milliseconds, std::string label) {
  RouteStep s;
  s.type = RouteStep::DELAY;
  s.amount = milliseconds;
  s.label = label;
  return s;
}

RouteStep action(std::string label) {
  RouteStep s;
  s.type = RouteStep::ACTION;
  s.label = label;
  return s;
}
}  // namespace route

// ---------------------------------------------------------------------
// Used by the screen
// ---------------------------------------------------------------------
RoutePlan routeSimulate(const AutonRoute& route) {
  RouteSim sim(route);
  return sim.run();
}

RoutePose routeOdomStart(const AutonRoute& route) {
  for (const RouteStep& s : route.steps) {
    if (s.type == RouteStep::SET_POSE) return {s.x, s.y, s.theta};
    if (isMotion(s)) break;
  }
  return {};
}

RoutePose routeOdomToField(const AutonRoute& route, double x, double y, double heading) {
  return odomToField(startFrame(route), x, y, heading);
}

std::string routeStepText(const RouteStep& s) {
  const std::string deg = "\xC2\xB0";
  switch (s.type) {
    case RouteStep::SET_POSE:
      return "Set pose (" + number(s.x) + ", " + number(s.y) + ", " + number(s.theta) + deg + ")";
    case RouteStep::MOVE_TO_POINT:
      return std::string(s.forwards ? "Move to " : "Back up to ") + pointText(s.x, s.y);
    case RouteStep::MOVE_TO_POSE:
      return std::string(s.forwards ? "Move to " : "Back up to ") + "(" + number(s.x) + ", " + number(s.y) + ", " + number(s.theta) + deg + ")";
    case RouteStep::TURN_TO_HEADING:
      return "Turn to " + number(s.theta) + deg + directionText(s.direction);
    case RouteStep::TURN_TO_POINT:
      return std::string(s.forwards ? "Turn to face " : "Turn back to ") + pointText(s.x, s.y) + directionText(s.direction);
    case RouteStep::SWING_TO_HEADING:
      return "Swing to " + number(s.theta) + deg + lockedText(s.lockedSide);
    case RouteStep::SWING_TO_POINT:
      return std::string(s.forwards ? "Swing to face " : "Swing back to ") + pointText(s.x, s.y) + lockedText(s.lockedSide);
    case RouteStep::FOLLOW:
      if (s.points.empty()) return "Follow path (empty)";
      return std::string(s.forwards ? "Follow " : "Back along ") + std::to_string(s.points.size()) + " points to " + pointText(s.x, s.y);
    case RouteStep::DELAY:
      return (s.label.empty() ? "Wait" : s.label) + " (" + number(s.amount) + " ms)";
    case RouteStep::WAIT_UNTIL:
      return "Wait until " + number(s.amount) + " traveled";
    case RouteStep::WAIT_UNTIL_DONE:
      return "Wait until done";
    case RouteStep::ACTION:
      return s.label;
  }
  return "";
}

std::string routeStepCall(const RouteStep& s) {
  std::string xy = code(s.x) + ", " + code(s.y) + ", ";
  std::string timeout = std::to_string(s.timeout);
  switch (s.type) {
    case RouteStep::SET_POSE:
      return "setPose(" + xy + code(s.theta) + ")";
    case RouteStep::MOVE_TO_POINT:
      return "moveToPoint(" + xy + timeout + callEnd(s, paramsCode(s, true, false, false));
    case RouteStep::MOVE_TO_POSE:
      return "moveToPose(" + xy + code(s.theta) + ", " + timeout + callEnd(s, paramsCode(s, true, false, true));
    case RouteStep::TURN_TO_HEADING:
      return "turnToHeading(" + code(s.theta) + ", " + timeout + callEnd(s, paramsCode(s, false, true, false));
    case RouteStep::TURN_TO_POINT:
      return "turnToPoint(" + xy + timeout + callEnd(s, paramsCode(s, true, true, false));
    case RouteStep::SWING_TO_HEADING:
      return "swingToHeading(" + code(s.theta) + ", " + sideCode(s.lockedSide) + ", " + timeout + callEnd(s, paramsCode(s, false, true, false));
    case RouteStep::SWING_TO_POINT:
      return "swingToPoint(" + xy + sideCode(s.lockedSide) + ", " + timeout + callEnd(s, paramsCode(s, true, true, false));
    case RouteStep::FOLLOW: {
      std::string end = ")";
      if (!s.async) end = std::string(", ") + (s.forwards ? "true" : "false") + ", false)";
      else if (!s.forwards) end = ", false)";
      return "follow(path_txt, " + code(s.lookahead) + ", " + timeout + end;
    }
    case RouteStep::DELAY:
      return "delay(" + code(s.amount) + (s.label.empty() ? "" : ", " + quoted(s.label)) + ")";
    case RouteStep::WAIT_UNTIL:
      return "waitUntil(" + code(s.amount) + ")";
    case RouteStep::WAIT_UNTIL_DONE:
      return "waitUntilDone()";
    case RouteStep::ACTION:
      return "action(" + quoted(s.label) + ")";
  }
  return "";
}
