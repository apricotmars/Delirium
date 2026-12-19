#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>

#include "main.h"
#include "AutonSelector/autonEdit.hpp"

/////
// TEST RUNS
// The auton editor's Run button. Drives an AutonRoute (the blocks on the screen) for real, one chassis call per step,
// in its own task. Matches never use this: autonomous() runs the C++ function.
/////

extern lemlib::Chassis chassis;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;

namespace {
std::vector<AutonAction>& actions() {
  static std::vector<AutonAction> list;
  return list;
}
std::function<void()> stopMechanisms;

std::atomic<bool> running{false};
std::atomic<bool> stopRequested{false};
std::atomic<bool> finished{false};
std::atomic<int> currentStep{-1};
TestRunResult result;  // written by the run task before `finished` is set

// follow() reads its path while it drives, so the paths have to stay around until the next run
std::deque<std::string> pathTexts;
std::deque<asset> pathAssets;

bool stopping() { return stopRequested || pros::competition::is_connected(); }

void waitMs(double ms) {
  uint32_t end = pros::millis() + (uint32_t)std::max(0.0, ms);
  while (pros::millis() < end && !stopping()) pros::delay(10);
}

// Every motion starts async (so the run can be stopped at any time), then this waits for it when the
// step isn't async. Waits for queued motions too, like chassis.waitUntilDone()
void waitMotion() {
  while (chassis.isInMotion() && !stopping()) pros::delay(10);
}

// The step's points as a LemLib path file: "x, y, speed" lines, then "endData"
const asset& pathAsset(const RouteStep& s) {
  std::string text;
  for (const RoutePose& p : s.points) {
    char line[64];
    std::snprintf(line, sizeof(line), "%.3f, %.3f, %.1f\n", p.x, p.y, s.maxSpeed);
    text += line;
  }
  text += "endData\n";
  pathTexts.push_back(text);
  pathAssets.push_back({(uint8_t*)pathTexts.back().data(), pathTexts.back().size()});
  return pathAssets.back();
}

void runStep(const RouteStep& s) {
  switch (s.type) {
    case RouteStep::SET_POSE:
      chassis.setPose(s.x, s.y, s.theta);
      return;
    case RouteStep::MOVE_TO_POINT:
      chassis.moveToPoint(s.x, s.y, s.timeout, {.forwards = s.forwards, .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed,
                                                .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::MOVE_TO_POSE:
      chassis.moveToPose(s.x, s.y, s.theta, s.timeout, {.forwards = s.forwards, .lead = s.lead, .maxSpeed = s.maxSpeed,
                                                        .minSpeed = s.minSpeed, .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::TURN_TO_HEADING:
      chassis.turnToHeading(s.theta, s.timeout, {.direction = s.direction, .maxSpeed = (int)std::lround(s.maxSpeed),
                                                 .minSpeed = (int)std::lround(s.minSpeed), .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::TURN_TO_POINT:
      chassis.turnToPoint(s.x, s.y, s.timeout, {.forwards = s.forwards, .direction = s.direction, .maxSpeed = (int)std::lround(s.maxSpeed),
                                                .minSpeed = (int)std::lround(s.minSpeed), .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::SWING_TO_HEADING:
      chassis.swingToHeading(s.theta, s.lockedSide, s.timeout, {.direction = s.direction, .maxSpeed = s.maxSpeed, .minSpeed = s.minSpeed,
                                                                .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::SWING_TO_POINT:
      chassis.swingToPoint(s.x, s.y, s.lockedSide, s.timeout, {.forwards = s.forwards, .direction = s.direction, .maxSpeed = s.maxSpeed,
                                                               .minSpeed = s.minSpeed, .earlyExitRange = s.earlyExitRange}, true);
      break;
    case RouteStep::FOLLOW:
      if (s.points.empty()) return;
      chassis.follow(pathAsset(s), s.lookahead, s.timeout, s.forwards, true);
      break;
    case RouteStep::DELAY:
      waitMs(s.amount);
      return;
    case RouteStep::WAIT_UNTIL:
      chassis.waitUntil(s.amount);
      return;
    case RouteStep::WAIT_UNTIL_DONE:
      waitMotion();
      return;
    case RouteStep::ACTION:
      if (const AutonAction* a = findAction(s.label); a != nullptr && a->run) a->run();
      return;
  }
  if (!s.async) waitMotion();
}

void runRoute(const AutonRoute& route) {
  uint32_t start = pros::millis();
  pathTexts.clear();
  pathAssets.clear();
  for (size_t i = 0; i < route.steps.size() && !stopping(); i++) {
    currentStep = (int)i;
    runStep(route.steps[i]);
  }
  waitMotion();  // the last motion might still be driving (async)

  result = TestRunResult();
  result.stopped = stopping();
  result.stoppedAt = currentStep;
  if (result.stopped) {
    chassis.cancelAllMotions();
    leftMotors.brake();
    rightMotors.brake();
    if (stopMechanisms) stopMechanisms();
  }
  result.seconds = (pros::millis() - start) / 1000.0f;
  lemlib::Pose pose = chassis.getPose();
  result.endPose = {pose.x, pose.y, pose.theta};

  currentStep = -1;
  finished = true;
  running = false;
}
}  // namespace

// ---------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------
void autonActionsAdd(std::vector<AutonAction> list) {
  for (const AutonAction& a : list) actions().push_back(a);
}

void autonOnStop(std::function<void()> stop) { stopMechanisms = stop; }

bool autonTestRunning() { return running; }

void autonTestStop() {
  if (!running) return;
  stopRequested = true;
  chassis.cancelAllMotions();  // the run task notices within 10 ms, this just makes the drive stop right now
}

// ---------------------------------------------------------------------
// Used by the editor
// ---------------------------------------------------------------------
const std::vector<AutonAction>& autonActions() { return actions(); }

const AutonAction* findAction(const std::string& name) {
  for (const AutonAction& a : actions())
    if (a.name == name) return &a;
  return nullptr;
}

bool testRunStart(const AutonRoute& route) {
  if (running || pros::competition::is_connected()) return false;
  stopRequested = false;
  finished = false;
  currentStep = -1;
  running = true;
  pros::Task([route] { runRoute(route); });
  return true;
}

int testRunStep() { return currentStep; }

bool testRunFinished(TestRunResult& out) {
  if (!finished.exchange(false)) return false;
  out = result;
  return true;
}
