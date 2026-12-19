#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

#include "lemlib/asset.hpp"
#include "lemlib/chassis/chassis.hpp"

// =====================================================================
// BRAIN SCREEN: auton selector, sensor screen, and route preview
// ---------------------------------------------------------------------
// When the program starts, the brain shows the auton selector. Tap an auton to pick it.
//   - Plugged into a competition switch (or a field): the next screen shows live sensors
//     (odom position, IMU, motors, distance sensors), a "Reset sensors" button, and a back button.
//   - Not plugged in: the next screen draws the field and animates the auton's predicted route.
// The pick is saved to the SD card (if there is one), so it's still picked after a restart.
//
// Autons live in include/autonomous/autonomousRoutines.hpp. Each auton can have a route preview (an AutonRoute,
// written next to the auton). Autons without one still run, they just have no animation.
// Screen code: src/AutonSelector/autonScreen.cpp. Route math and preview timing: src/AutonSelector/autonRoute.cpp.
//
// Note: the screen stays out of the way while pros::lcd is turned on, so don't call pros::lcd::initialize().
// =====================================================================

// A spot on the field.
//   x, y: inches from the center of the field. +x is the right side of the screen, +y is the top.
//   heading: degrees. 0 = facing the top of the screen, 90 = facing right (same direction as LemLib and the IMU).
struct RoutePose {
  double x = 0;
  double y = 0;
  double heading = 0;
};

// One line of a route preview. Make these with the route:: helpers below, not by hand.
struct RouteStep {
  enum Type {
    SET_POSE,
    MOVE_TO_POINT,
    MOVE_TO_POSE,
    TURN_TO_HEADING,
    TURN_TO_POINT,
    SWING_TO_HEADING,
    SWING_TO_POINT,
    FOLLOW,
    DELAY,
    WAIT_UNTIL,
    WAIT_UNTIL_DONE,
    ACTION
  };
  Type type = DELAY;
  double x = 0, y = 0, theta = 0;  // target, in the same odom inches and degrees as the chassis call
  double amount = 0;               // milliseconds (DELAY), inches or degrees (WAIT_UNTIL)
  int timeout = 0;                 // milliseconds, same as the chassis call
  bool async = true;
  bool forwards = true;
  float maxSpeed = 127;  // 0 to 127, same as the chassis call
  float minSpeed = 0;
  float earlyExitRange = 0;
  float lead = 0.6f;     // moveToPose only
  float lookahead = 0;   // follow only
  lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO;
  lemlib::DriveSide lockedSide = lemlib::DriveSide::LEFT;
  std::vector<RoutePose> points;  // follow only: the path's points (odom inches)
  std::string label;              // text shown on the screen for DELAY and ACTION
};

// The route preview for one auton.
struct AutonRoute {
  RoutePose start;               // where the robot starts on the field
  std::vector<RouteStep> steps;  // one line per chassis call in the auton, in the same order
  double seconds = 15;           // time limit. The preview warns if the route takes longer (use 60 for skills)
};

// Route preview steps. Each one copies a chassis call, so you can copy the line straight across
// (drop "chassis." and put "route::" in front, then end the line with a comma instead of a semicolon):
//   chassis.setPose(0, 0, 90);                                   ->  route::setPose(0, 0, 90),
//   chassis.moveToPoint(10, 24, 2000);                           ->  route::moveToPoint(10, 24, 2000),
//   chassis.moveToPoint(10, 24, 2000, {.forwards = false}, false);  ->  route::moveToPoint(10, 24, 2000, {.forwards = false}, false),
//   chassis.moveToPose(10, 24, 90, 2000, {.lead = 0.4});         ->  route::moveToPose(10, 24, 90, 2000, {.lead = 0.4}),
//   chassis.turnToHeading(90, 1000);                             ->  route::turnToHeading(90, 1000),
//   chassis.turnToPoint(24, 24, 1000, {.forwards = false});      ->  route::turnToPoint(24, 24, 1000, {.forwards = false}),
//   chassis.swingToHeading(45, lemlib::DriveSide::LEFT, 1000);   ->  route::swingToHeading(45, lemlib::DriveSide::LEFT, 1000),
//   chassis.swingToPoint(24, 24, lemlib::DriveSide::RIGHT, 1000);  ->  route::swingToPoint(24, 24, lemlib::DriveSide::RIGHT, 1000),
//   chassis.follow(path_txt, 10, 4000);                          ->  route::follow(path_txt, 10, 4000),
//   chassis.waitUntil(10);                                       ->  route::waitUntil(10),
//   chassis.waitUntilDone();                                     ->  route::waitUntilDone(),
//   pros::delay(750);                                            ->  route::delay(750, "Claw open"),
//   Claw.extend();  (anything that doesn't drive)                ->  route::action("Claw"),
// Motions are async by default, just like LemLib: the lines after one run while the robot is still driving,
// and the preview draws their dots where the robot is at that moment. Odom x and y are the same as the chassis calls.
namespace route {
RouteStep setPose(double x, double y, double theta);
RouteStep moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params = {}, bool async = true);
RouteStep moveToPose(float x, float y, float theta, int timeout, lemlib::MoveToPoseParams params = {}, bool async = true);
RouteStep turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params = {}, bool async = true);
RouteStep turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params = {}, bool async = true);
RouteStep swingToHeading(float theta, lemlib::DriveSide lockedSide, int timeout, lemlib::SwingToHeadingParams params = {},
                         bool async = true);
RouteStep swingToPoint(float x, float y, lemlib::DriveSide lockedSide, int timeout, lemlib::SwingToPointParams params = {},
                       bool async = true);
RouteStep follow(const asset& path, float lookahead, int timeout, bool forwards = true, bool async = true);
RouteStep waitUntil(float dist);
RouteStep waitUntilDone();
RouteStep delay(int milliseconds, std::string label = "");
RouteStep action(std::string label);

// Robot size for drawing it on the field (inches). Set in src/AutonSelector/autonRoute.cpp
extern const double ROBOT_LENGTH;
extern const double ROBOT_WIDTH;
}  // namespace route

// One auton for the selector: {"Name", function} or {"Name", function, itsRoute}.
// A name like "Title\n\nDescription" shows the title big and the description small.
struct AutonEntry {
  std::string name;
  std::function<void()> run;
  AutonRoute route = {};
};

// Adds autons to the selector, in the order they show up on the screen.
void autonsAdd(std::vector<AutonEntry> autons);

// Starts the brain screen. Call it in initialize(), after autonsAdd().
void autonScreenStart();

// Runs the auton picked on the brain screen. autonomous() calls this.
// It always runs the C++ function. Edits made on the brain are only for testing (see below).
void autonRunPicked();

// Controller runs: the V5 controller's Timed Run (15 s auton + driver) and skills runs start the program and
// go straight into autonomous. autonomous() uses this to run the alternate auton instead of the picked one.
// True when autonomous starts less than CONTROLLER_RUN_MS after the program started and there's no field control.
// If it's ever wrong for you, change CONTROLLER_RUN_MS (initialize() has to finish before autonomous starts,
// so it must be longer than chassis.calibrate() takes).
inline constexpr uint32_t CONTROLLER_RUN_MS = 10000;
bool autonFromController();

// Leaves the selector (or whatever screen is up) for the Robot info screen: odom, the spot on the field,
// the cascade, and every motor's temperature. route = the running auton's route, so the field spot starts
// where it starts (nullptr = show odom as field inches straight). Safe to call from autonomous().
void autonShowInfo(const AutonRoute* route = nullptr);

// ---------------------------------------------------------------------
// Auton editor (brain screen, only when no competition switch is plugged in)
// ---------------------------------------------------------------------
// The route preview has an Edit button. It turns the auton's route into blocks you can change, add, and
// delete right on the brain, then Run to drive them for real. Edits are saved to the SD card, but matches
// still run the C++ function: use "Print code" in the editor, then paste the output into autonomousRoutines.hpp.

// Something an auton does that isn't driving (claw, cascade...). The editor's Action block picks from these,
// and Run calls them. name matches route::action("name"). code is what "Print code" writes for it.
struct AutonAction {
  std::string name;
  std::string code;  // like "claw.extend();"
  std::function<void()> run;
};
void autonActionsAdd(std::vector<AutonAction> actions);

// Called when a test run is stopped early, to stop the mechanisms (the drive stops on its own)
void autonOnStop(std::function<void()> stopMechanisms);

// True while the editor's Run button is driving the robot. opcontrol() leaves the motors alone while it is.
bool autonTestRunning();
// Stops a test run (the STOP button and controller B do this)
void autonTestStop();

// ---------------------------------------------------------------------
// Used by the screen code. You don't need these in autons.
// ---------------------------------------------------------------------
inline constexpr double ROUTE_SAMPLE_TIME = 0.02;  // seconds between saved robot positions

struct RouteSample {
  float x, y, heading;  // field inches and degrees
  int step;             // which step the robot is on
};

struct RouteMarker {
  float x, y;  // where the robot is when it happens
  float time;  // seconds after the start
  std::string label;
};

struct RoutePlan {
  std::vector<RouteSample> samples;  // one every ROUTE_SAMPLE_TIME seconds, starting at 0
  std::vector<float> stepStart;      // seconds when each step starts
  std::vector<float> stepEnd;        // seconds when each step ends
  std::vector<RouteMarker> markers;  // delays and actions
  std::vector<RoutePose> stepEndOdom;  // where odom says the robot is once each step is done (odom inches and degrees)
  float duration = 0;                // seconds
  int timedOutSteps = 0;             // motions that hit their timeout before they got there
};

RoutePlan routeSimulate(const AutonRoute& route);
std::string routeStepText(const RouteStep& step);
// The step as code, without "chassis." or "route::" in front: moveToPoint(10, 24, 2000, {.forwards = false}, false)
std::string routeStepCall(const RouteStep& step);
// Where odom starts: the first route::setPose before the robot moves, or (0, 0, 0) if there isn't one
RoutePose routeOdomStart(const AutonRoute& route);
// Odom coordinates (from the start of the route) to field coordinates
RoutePose routeOdomToField(const AutonRoute& route, double x, double y, double heading);
