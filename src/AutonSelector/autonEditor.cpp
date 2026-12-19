#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

#include "main.h"
#include "AutonSelector/autonEdit.hpp"
#include "AutonSelector/autonUi.hpp"
#include "liblvgl/lvgl.h"

/////
// 3. AUTON EDITOR (only when no competition switch is plugged in)
// The route preview's Edit button opens it. The auton's route shows up as a list of blocks:
//   - tap a block to pick it, tap it again (or the pencil) to change its numbers
//   - + Add puts a new block after the picked one. The arrows move it, and there's copy and delete
//   - Run drives the blocks for real. Tap anywhere on the screen (or press B on the controller) to stop
//   - Pose puts odom back at the start, so you can push the robot back and run again. Hold it to recalibrate
// Every change is saved to the SD card (src/AutonSelector/autonStore.cpp). Matches still run the C++ code,
// so use More > Print code and paste what it prints into autonomousRoutines.hpp.
// Like the rest of the brain screen, all of this runs inside the uiTick timer in autonScreen.cpp.
/////

extern lemlib::Chassis chassis;
extern pros::Imu imu;

using namespace ui;

namespace {
// ---------------------------------------------------------------------
// EDITOR SETTINGS
// ---------------------------------------------------------------------
const uint32_t COUNTDOWN_MS = 2000;  // after tapping GO, time to get your hands off the robot
const double NEW_MOVE = 12.0;        // a new Move block starts this many inches in front of where the robot will be
const int MOVE_TIMEOUT = 1000;       // ms, for new Move blocks
const int TURN_TIMEOUT = 800;        // ms, for new Turn and Swing blocks
const int NEW_WAIT = 250;            // ms, for new Wait blocks
const uint32_t SAVE_AFTER = 600;     // ms after the last change before it saves to the SD card (holding + makes lots of changes)

// block colors, like Scratch (actions are pink, like the preview's action dots)
const uint32_t C_MOVE = 0x4C97FF;
const uint32_t C_TURN = 0x9966FF;
const uint32_t C_WAIT = 0xFFAB19;

// ---------------------------------------------------------------------
// Everything below here does the work. You shouldn't need to change it
// ---------------------------------------------------------------------
const std::string DEG_SIGN = "\xC2\xB0";

// What's open
int edAuton = -1;      // index into autons()
AutonRoute edRoute;    // the route being edited (a copy of the code's route until something changes)
RoutePlan edPlan;      // its predicted path
int selected = -1;     // the picked block: -1 = START, 0 and up = edRoute.steps
bool needSim = true;   // edRoute changed: simulate it again
bool needList = true;  // rebuild the block list
uint32_t saveAt = 0;   // when to save to the SD card (0 = nothing to save)
bool countingDown = false;
uint32_t countdownEnd = 0;

bool busy() { return countingDown || autonTestRunning(); }

// ---------------------------------------------------------------------
// Blocks
// ---------------------------------------------------------------------
const char* blockName(RouteStep::Type type) {
  switch (type) {
    case RouteStep::SET_POSE: return "Set pose";
    case RouteStep::MOVE_TO_POINT: return "Move to point";
    case RouteStep::MOVE_TO_POSE: return "Move to pose";
    case RouteStep::TURN_TO_HEADING: return "Turn to heading";
    case RouteStep::TURN_TO_POINT: return "Turn to point";
    case RouteStep::SWING_TO_HEADING: return "Swing to heading";
    case RouteStep::SWING_TO_POINT: return "Swing to point";
    case RouteStep::FOLLOW: return "Follow path";
    case RouteStep::DELAY: return "Wait";
    case RouteStep::WAIT_UNTIL: return "Wait until";
    case RouteStep::WAIT_UNTIL_DONE: return "Wait until done";
    case RouteStep::ACTION: return "Action";
  }
  return "";
}

uint32_t typeColor(RouteStep::Type type) {
  switch (type) {
    case RouteStep::MOVE_TO_POINT:
    case RouteStep::MOVE_TO_POSE:
    case RouteStep::FOLLOW:
      return C_MOVE;
    case RouteStep::TURN_TO_HEADING:
    case RouteStep::TURN_TO_POINT:
    case RouteStep::SWING_TO_HEADING:
    case RouteStep::SWING_TO_POINT:
      return C_TURN;
    case RouteStep::DELAY:
    case RouteStep::WAIT_UNTIL:
    case RouteStep::WAIT_UNTIL_DONE:
      return C_WAIT;
    case RouteStep::ACTION:
      return C_MARK;
    default:
      return C_ACCENT;
  }
}

// Red for an action that isn't in autonActionsAdd (Run can't do it)
uint32_t blockColor(const RouteStep& s) {
  if (s.type == RouteStep::ACTION && findAction(s.label) == nullptr) return C_BAD;
  return typeColor(s.type);
}

bool isMotion(const RouteStep& s) { return typeColor(s.type) == C_MOVE || typeColor(s.type) == C_TURN; }

bool usesXY(RouteStep::Type t) {
  return t == RouteStep::SET_POSE || t == RouteStep::MOVE_TO_POINT || t == RouteStep::MOVE_TO_POSE || t == RouteStep::TURN_TO_POINT ||
         t == RouteStep::SWING_TO_POINT;
}

bool usesTheta(RouteStep::Type t) {
  return t == RouteStep::SET_POSE || t == RouteStep::MOVE_TO_POSE || t == RouteStep::TURN_TO_HEADING || t == RouteStep::SWING_TO_HEADING;
}

// ---------------------------------------------------------------------
// Numbers and text
// ---------------------------------------------------------------------
// Up to `decimals` decimals, without extra zeros (24, 4.75, -0.5)
std::string numText(double n, int decimals) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.*f", decimals, n);
  std::string s = buf;
  if (s.find('.') != std::string::npos) {
    s.erase(s.find_last_not_of('0') + 1);
    if (s.back() == '.') s.pop_back();
  }
  if (s == "-0") s = "0";
  return s;
}

std::string poseText(const RoutePose& p) {
  return "(" + numText(p.x, 1) + ", " + numText(p.y, 1) + ", " + numText(p.heading, 0) + DEG_SIGN + ")";
}

double roundTo(double v, double step) { return std::round(v / step) * step; }

double wrap180(double degrees) { return std::remainder(degrees, 360.0); }

// ---------------------------------------------------------------------
// The numbers and switches on each block
// ---------------------------------------------------------------------
enum class Field {
  X, Y, THETA, TIMEOUT, FORWARDS, WAIT, DIRECTION, SIDE, MAX_SPEED, MIN_SPEED, EARLY_EXIT, LEAD, LOOKAHEAD, MS, DIST, ACTION, LABEL,
  START_X, START_Y, START_H, SECONDS
};
enum class Kind { NUMBER, SWITCH, CHOICE, PICK, TEXT };

struct FieldInfo {
  Field field;
  Kind kind;
  const char* name;
  double fine = 0, coarse = 0;  // NUMBER only: how much - and + change it (Fine / Coarse)
  double min = 0, max = 0;
  int decimals = 0;
};

const FieldInfo FIELDS[] = {
    {Field::X, Kind::NUMBER, "X (in)", 0.5, 6, -300, 300, 3},
    {Field::Y, Kind::NUMBER, "Y (in)", 0.5, 6, -300, 300, 3},
    {Field::THETA, Kind::NUMBER, "Heading (\xC2\xB0)", 1, 15, -720, 720, 2},
    {Field::TIMEOUT, Kind::NUMBER, "Timeout (ms)", 50, 250, 0, 15000, 0},
    {Field::FORWARDS, Kind::SWITCH, "Forwards"},
    {Field::WAIT, Kind::SWITCH, "Wait to finish"},
    {Field::DIRECTION, Kind::CHOICE, "Turn direction"},
    {Field::SIDE, Kind::CHOICE, "Locked side"},
    {Field::MAX_SPEED, Kind::NUMBER, "Max speed", 5, 20, 0, 127, 0},
    {Field::MIN_SPEED, Kind::NUMBER, "Min speed", 5, 20, 0, 127, 0},
    {Field::EARLY_EXIT, Kind::NUMBER, "Early exit range", 0.5, 2, 0, 48, 2},
    {Field::LEAD, Kind::NUMBER, "Lead", 0.05, 0.2, 0, 1, 2},
    {Field::LOOKAHEAD, Kind::NUMBER, "Lookahead (in)", 1, 4, 1, 48, 1},
    {Field::MS, Kind::NUMBER, "Wait (ms)", 50, 250, 0, 60000, 0},
    {Field::DIST, Kind::NUMBER, "Distance (in or \xC2\xB0)", 1, 6, 0, 500, 2},
    {Field::ACTION, Kind::PICK, "Action"},
    {Field::LABEL, Kind::TEXT, "Label"},
    {Field::START_X, Kind::NUMBER, "Field X (in)", 0.5, 6, -72, 72, 2},
    {Field::START_Y, Kind::NUMBER, "Field Y (in)", 0.5, 6, -72, 72, 2},
    {Field::START_H, Kind::NUMBER, "Facing (\xC2\xB0)", 1, 15, -360, 360, 2},
    {Field::SECONDS, Kind::NUMBER, "Time limit (s)", 1, 15, 1, 120, 0},
};

const char* const DIRECTION_MAP[] = {"Auto", "CW", "CCW", ""};
const char* const SIDE_MAP[] = {"Left", "Right", ""};

const FieldInfo& info(Field f) {
  for (const FieldInfo& i : FIELDS)
    if (i.field == f) return i;
  return FIELDS[0];
}

// The rows on a block, common ones first
std::vector<Field> fieldsFor(int step) {
  using F = Field;
  if (step < 0) return {F::START_X, F::START_Y, F::START_H, F::SECONDS};
  switch (edRoute.steps[step].type) {
    case RouteStep::SET_POSE: return {F::X, F::Y, F::THETA};
    case RouteStep::MOVE_TO_POINT: return {F::X, F::Y, F::TIMEOUT, F::FORWARDS, F::WAIT, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::MOVE_TO_POSE:
      return {F::X, F::Y, F::THETA, F::TIMEOUT, F::FORWARDS, F::WAIT, F::LEAD, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::TURN_TO_HEADING: return {F::THETA, F::TIMEOUT, F::WAIT, F::DIRECTION, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::TURN_TO_POINT:
      return {F::X, F::Y, F::TIMEOUT, F::FORWARDS, F::WAIT, F::DIRECTION, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::SWING_TO_HEADING:
      return {F::THETA, F::SIDE, F::TIMEOUT, F::WAIT, F::DIRECTION, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::SWING_TO_POINT:
      return {F::X, F::Y, F::SIDE, F::TIMEOUT, F::FORWARDS, F::WAIT, F::DIRECTION, F::MAX_SPEED, F::MIN_SPEED, F::EARLY_EXIT};
    case RouteStep::FOLLOW: return {F::LOOKAHEAD, F::TIMEOUT, F::FORWARDS, F::WAIT};
    case RouteStep::DELAY: return {F::MS, F::LABEL};
    case RouteStep::WAIT_UNTIL: return {F::DIST};
    case RouteStep::WAIT_UNTIL_DONE: return {};
    case RouteStep::ACTION: return {F::ACTION};
  }
  return {};
}

double getValue(int step, Field f) {
  if (step < 0) {
    switch (f) {
      case Field::START_X: return edRoute.start.x;
      case Field::START_Y: return edRoute.start.y;
      case Field::START_H: return edRoute.start.heading;
      case Field::SECONDS: return edRoute.seconds;
      default: return 0;
    }
  }
  const RouteStep& s = edRoute.steps[step];
  switch (f) {
    case Field::X: return s.x;
    case Field::Y: return s.y;
    case Field::THETA: return s.theta;
    case Field::TIMEOUT: return s.timeout;
    case Field::FORWARDS: return s.forwards;
    case Field::WAIT: return !s.async;
    case Field::DIRECTION:
      return s.direction == lemlib::AngularDirection::CW_CLOCKWISE ? 1 : s.direction == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE ? 2 : 0;
    case Field::SIDE: return s.lockedSide == lemlib::DriveSide::RIGHT ? 1 : 0;
    case Field::MAX_SPEED: return s.maxSpeed;
    case Field::MIN_SPEED: return s.minSpeed;
    case Field::EARLY_EXIT: return s.earlyExitRange;
    case Field::LEAD: return s.lead;
    case Field::LOOKAHEAD: return s.lookahead;
    case Field::MS:
    case Field::DIST: return s.amount;
    default: return 0;
  }
}

// Numbers get kept inside their limits and rounded to their decimals
void setValue(int step, Field f, double v) {
  const FieldInfo& fi = info(f);
  if (fi.kind == Kind::NUMBER) {
    double scale = std::pow(10.0, fi.decimals);
    v = std::round(std::clamp(v, fi.min, fi.max) * scale) / scale;
  }
  if (step < 0) {
    switch (f) {
      case Field::START_X: edRoute.start.x = v; break;
      case Field::START_Y: edRoute.start.y = v; break;
      case Field::START_H: edRoute.start.heading = v; break;
      case Field::SECONDS: edRoute.seconds = v; break;
      default: break;
    }
    return;
  }
  RouteStep& s = edRoute.steps[step];
  switch (f) {
    case Field::X: s.x = v; break;
    case Field::Y: s.y = v; break;
    case Field::THETA: s.theta = v; break;
    case Field::TIMEOUT: s.timeout = (int)v; break;
    case Field::FORWARDS: s.forwards = v != 0; break;
    case Field::WAIT: s.async = v == 0; break;
    case Field::DIRECTION:
      s.direction = v == 1 ? lemlib::AngularDirection::CW_CLOCKWISE
                    : v == 2 ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE
                             : lemlib::AngularDirection::AUTO;
      break;
    case Field::SIDE: s.lockedSide = v == 1 ? lemlib::DriveSide::RIGHT : lemlib::DriveSide::LEFT; break;
    case Field::MAX_SPEED: s.maxSpeed = (float)v; break;
    case Field::MIN_SPEED: s.minSpeed = (float)v; break;
    case Field::EARLY_EXIT: s.earlyExitRange = (float)v; break;
    case Field::LEAD: s.lead = (float)v; break;
    case Field::LOOKAHEAD: s.lookahead = (float)v; break;
    case Field::MS:
    case Field::DIST: s.amount = v; break;
    default: break;
  }
}

std::string valueText(int step, Field f) {
  const FieldInfo& fi = info(f);
  if (fi.kind == Kind::NUMBER) return numText(getValue(step, f), fi.decimals);
  if (step >= 0 && (fi.kind == Kind::PICK || fi.kind == Kind::TEXT)) {
    const std::string& label = edRoute.steps[step].label;
    return label.empty() ? "(none)" : label;
  }
  return "";
}

// ---------------------------------------------------------------------
// Saving and simulating
// ---------------------------------------------------------------------
lv_obj_t* edStatus = nullptr;

void flash(const std::string& text, uint32_t color) { setText(edStatus, color, text); }

// Call after every change to edRoute. It becomes the brain edits, and gets simulated and saved soon
void changed() {
  if (edAuton < 0) return;
  edits()[edAuton].has = true;
  edits()[edAuton].route = edRoute;
  planChanged();
  needSim = true;
  needList = true;
  saveAt = std::max<uint32_t>(1, pros::millis() + SAVE_AFTER);
}

void saveNow() {
  saveAt = 0;
  if (edAuton < 0 || !hasEdits(edAuton)) return;
  if (!storeSave(titleOf(edAuton), edRoute) && pros::usd::is_installed()) flash("Couldn't save to the SD card", C_BAD);
}

// Where odom says the robot will be once block `step` is done (the start if it's -1)
RoutePose poseAfter(int step) {
  if (step >= 0 && step < (int)edPlan.stepEndOdom.size()) return edPlan.stepEndOdom[step];
  return routeOdomStart(edRoute);
}

// ---------------------------------------------------------------------
// Popups (one at a time, over whichever screen is up)
// ---------------------------------------------------------------------
lv_obj_t* overlay = nullptr;
lv_style_t stDisabled;

void closeOverlay() {
  if (overlay == nullptr) return;
  lv_obj_delete_async(overlay);  // it might be the popup whose button is being tapped right now
  overlay = nullptr;
}

void onCloseOverlay(lv_event_t*) { closeOverlay(); }

// A card in the middle of the screen, over a dark backdrop that blocks taps to the screen under it
lv_obj_t* openOverlay(lv_obj_t* screen, int w, int h, const std::string& title) {
  closeOverlay();
  overlay = lv_obj_create(screen);
  lv_obj_remove_style_all(overlay);
  lv_obj_set_size(overlay, 480, 240);
  lv_obj_set_style_bg_color(overlay, col(0x000000), 0);
  lv_obj_set_style_bg_opa(overlay, LV_OPA_60, 0);
  lv_obj_add_flag(overlay, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(overlay, LV_OBJ_FLAG_SCROLLABLE);

  lv_obj_t* card = lv_obj_create(overlay);
  lv_obj_remove_style_all(card);
  lv_obj_set_style_bg_color(card, col(C_BG), 0);
  lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);
  lv_obj_set_style_border_color(card, col(C_CARD_HI), 0);
  lv_obj_set_style_border_width(card, 2, 0);
  lv_obj_set_style_radius(card, 10, 0);
  lv_obj_set_size(card, w, h);
  lv_obj_center(card);
  lv_obj_remove_flag(card, LV_OBJ_FLAG_SCROLLABLE);
  if (!title.empty()) makeLabel(card, 10, 6, w - 24, &stText16, title.c_str());
  return card;
}

void disable(lv_obj_t* obj, bool off) {
  if (off)
    lv_obj_add_state(obj, LV_STATE_DISABLED);
  else
    lv_obj_remove_state(obj, LV_STATE_DISABLED);
}

// ---------------------------------------------------------------------
// The editor screen
// ---------------------------------------------------------------------
lv_obj_t* edScreen = nullptr;
lv_obj_t *edTitle, *edTime, *edList, *edStopLayer, *edCountdown;
FieldView edMap;
std::vector<lv_obj_t*> edBlocks;  // edBlocks[0] is START, edBlocks[i + 1] is step i
int edLit = -2;                   // the block lit up right now (the picked one, or the one a test run is on)
bool poseHeld = false;            // the Pose button was held down (recalibrate) instead of tapped

void openStep(int step);
void openPalette(bool more);

void onBlockTapped(lv_event_t* e) {
  if (busy()) return;
  int i = (int)(intptr_t)lv_event_get_user_data(e);
  if (i == selected) {
    openStep(i);  // tapped the picked block again
    return;
  }
  selected = i;
}

lv_obj_t* makeBlock(int index) {
  bool start = index < 0;
  const RouteStep* s = start ? nullptr : &edRoute.steps[index];
  lv_obj_t* b = lv_button_create(edList);
  lv_obj_add_style(b, &stBtn, 0);
  lv_obj_add_style(b, &stBtnPressed, LV_STATE_PRESSED);
  lv_obj_add_style(b, &stBtnPicked, LV_STATE_CHECKED);
  lv_obj_set_style_pad_all(b, 0, 0);
  lv_obj_set_style_radius(b, 6, 0);
  lv_obj_set_size(b, 244, 30);
  lv_obj_remove_flag(b, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(b, onBlockTapped, LV_EVENT_CLICKED, (void*)(intptr_t)index);

  // the colored stripe on the left, like a Scratch block
  lv_obj_t* stripe = lv_obj_create(b);
  lv_obj_remove_style_all(stripe);
  lv_obj_remove_flag(stripe, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
  lv_obj_set_style_bg_color(stripe, col(start ? C_START : blockColor(*s)), 0);
  lv_obj_set_style_bg_opa(stripe, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(stripe, 4, 0);
  lv_obj_set_pos(stripe, 0, 0);
  lv_obj_set_size(stripe, 6, 26);

  std::string text;
  if (start)
    text = "START  (" + numText(edRoute.start.x, 1) + ", " + numText(edRoute.start.y, 1) + ") " + numText(edRoute.start.heading, 0) +
           DEG_SIGN + "   " + numText(edRoute.seconds, 0) + " s";
  else
    text = std::to_string(index + 1) + "  " + routeStepText(*s);
  makeLabel(b, 12, 5, 206, &stText14, text.c_str());

  // "->" = the next block starts right away (async). "?" = an action that isn't in autonActionsAdd
  const char* mark = "";
  if (!start && isMotion(*s) && s->async) mark = LV_SYMBOL_RIGHT;
  if (!start && s->type == RouteStep::ACTION && findAction(s->label) == nullptr) mark = "?";
  makeLabel(b, 224, 6, 0, &stMuted12, mark);
  return b;
}

void buildList() {
  needList = false;
  lv_obj_clean(edList);
  edBlocks.clear();
  for (int i = -1; i < (int)edRoute.steps.size(); i++) edBlocks.push_back(makeBlock(i));
  edLit = -2;  // lightUp() marks it again
}

// The picked block, or during a test run, the block it's on
void lightUp() {
  int running = testRunStep();
  int lit = autonTestRunning() && running >= 0 ? running : selected;
  if (lit == edLit) return;
  edLit = lit;
  for (size_t k = 0; k < edBlocks.size(); k++) {
    if ((int)k - 1 == lit)
      lv_obj_add_state(edBlocks[k], LV_STATE_CHECKED);
    else
      lv_obj_remove_state(edBlocks[k], LV_STATE_CHECKED);
  }
  if (lit + 1 >= 0 && lit + 1 < (int)edBlocks.size()) {
    lv_obj_update_layout(edList);
    lv_obj_scroll_to_view(edBlocks[lit + 1], LV_ANIM_OFF);
  }
  edMap.highlightStep = lit;
  lv_obj_invalidate(edMap.obj);
}

void simulate() {
  needSim = false;
  edPlan = edRoute.steps.empty() ? RoutePlan() : routeSimulate(edRoute);
  planVersion++;
  edMap.start = edRoute.start;
  lv_obj_invalidate(edMap.obj);
}

void headerTexts() {
  std::string title = titleOf(edAuton);
  if (hasEdits(edAuton))
    setText(edTitle, C_WARN, title + "  " LV_SYMBOL_EDIT " edited");
  else
    setText(edTitle, C_ACCENT, title);
  uint32_t color = edPlan.duration > edRoute.seconds ? C_BAD : edPlan.timedOutSteps > 0 ? C_WARN : C_MUTED;
  setText(edTime, color, fmtNum("%.1f", edPlan.duration) + " s / " + fmtNum("%.0f", edRoute.seconds) + " s");
}

// Where odom says the robot is, rounded. False while the IMU isn't ready
bool robotPose(RoutePose& out) {
  if (imu.is_calibrating() || resetSensorsBusy()) return false;
  lemlib::Pose p = chassis.getPose();
  if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta)) return false;
  out = {roundTo(p.x, 0.01), roundTo(p.y, 0.01), roundTo(wrap180(p.theta), 0.1)};
  return true;
}

// The robot on the map, where odom says it is. Only redraws when it moved
void liveRobot() {
  lemlib::Pose p = chassis.getPose();
  RoutePose robot = routeOdomToField(edRoute, p.x, p.y, p.theta);
  bool ok = std::isfinite(robot.x) && std::isfinite(robot.y) && std::isfinite(robot.heading);
  bool moved = std::hypot(robot.x - edMap.robot.x, robot.y - edMap.robot.y) > 0.3 || std::fabs(robot.heading - edMap.robot.heading) > 1.0;
  if (ok == edMap.showRobot && (!ok || !moved)) return;
  edMap.showRobot = ok;
  if (ok) edMap.robot = robot;
  lv_obj_invalidate(edMap.obj);
}

// ---------------------------------------------------------------------
// Adding blocks
// ---------------------------------------------------------------------
struct PaletteItem {
  RouteStep::Type type;
  const char* text;
};
const PaletteItem MAIN_BLOCKS[] = {
    {RouteStep::MOVE_TO_POINT, "Move to point"}, {RouteStep::TURN_TO_HEADING, "Turn to heading"},
    {RouteStep::DELAY, "Wait"},                  {RouteStep::ACTION, "Action"},
    {RouteStep::SET_POSE, "Set pose"},
};
const PaletteItem MORE_BLOCKS[] = {
    {RouteStep::MOVE_TO_POSE, "Move to pose"},       {RouteStep::TURN_TO_POINT, "Turn to point"},
    {RouteStep::SWING_TO_HEADING, "Swing to heading"}, {RouteStep::SWING_TO_POINT, "Swing to point"},
    {RouteStep::WAIT_UNTIL, "Wait until"},           {RouteStep::WAIT_UNTIL_DONE, "Wait until done"},
};

// A new block starts where the robot will be by then: moves 12" ahead of it, turns at the heading it has
void addBlock(RouteStep::Type type) {
  if (needSim) simulate();
  RoutePose p = poseAfter(selected);
  double h = roundTo(wrap180(p.heading), 1);
  double ax = roundTo(p.x + NEW_MOVE * std::sin(h * M_PI / 180.0), 0.5);
  double ay = roundTo(p.y + NEW_MOVE * std::cos(h * M_PI / 180.0), 0.5);
  RouteStep s;
  switch (type) {
    case RouteStep::SET_POSE: s = route::setPose(roundTo(p.x, 0.5), roundTo(p.y, 0.5), h); break;
    case RouteStep::MOVE_TO_POINT: s = route::moveToPoint(ax, ay, MOVE_TIMEOUT, {}, false); break;
    case RouteStep::MOVE_TO_POSE: s = route::moveToPose(ax, ay, h, MOVE_TIMEOUT, {}, false); break;
    case RouteStep::TURN_TO_HEADING: s = route::turnToHeading(h, TURN_TIMEOUT, {}, false); break;
    case RouteStep::TURN_TO_POINT: s = route::turnToPoint(ax, ay, TURN_TIMEOUT, {}, false); break;
    case RouteStep::SWING_TO_HEADING: s = route::swingToHeading(h, lemlib::DriveSide::LEFT, TURN_TIMEOUT, {}, false); break;
    case RouteStep::SWING_TO_POINT: s = route::swingToPoint(ax, ay, lemlib::DriveSide::LEFT, TURN_TIMEOUT, {}, false); break;
    case RouteStep::DELAY: s = route::delay(NEW_WAIT); break;
    case RouteStep::WAIT_UNTIL: s = route::waitUntil(6); break;
    case RouteStep::WAIT_UNTIL_DONE: s = route::waitUntilDone(); break;
    case RouteStep::ACTION: s = route::action(autonActions().empty() ? "Action" : autonActions()[0].name); break;
    default: return;
  }
  int at = selected + 1;
  edRoute.steps.insert(edRoute.steps.begin() + at, s);
  selected = at;
  changed();
  closeOverlay();
  if (!fieldsFor(at).empty()) openStep(at);  // straight to its numbers
}

void onPaletteTapped(lv_event_t* e) {
  int type = (int)(intptr_t)lv_event_get_user_data(e);
  if (type < 0)
    openPalette(true);
  else
    addBlock((RouteStep::Type)type);
}

// A button with a thick colored left edge, like the block it adds
lv_obj_t* blockButton(lv_obj_t* parent, int x, int y, int w, const char* text, uint32_t color, int data) {
  lv_obj_t* b = makeButton(parent, x, y, w, 36, text, onPaletteTapped, (void*)(intptr_t)data);
  lv_obj_add_style(lv_obj_get_child(b, 0), &stText14, 0);
  lv_obj_set_style_border_color(b, col(color), 0);
  lv_obj_set_style_border_side(b, LV_BORDER_SIDE_LEFT, 0);
  lv_obj_set_style_border_width(b, 8, 0);
  return b;
}

void openPalette(bool more) {
  std::string where = selected < 0 ? "at the top" : "after block " + std::to_string(selected + 1);
  lv_obj_t* card = openOverlay(edScreen, 336, 214, (more ? "More blocks, " : "Add a block ") + where);
  const PaletteItem* items = more ? MORE_BLOCKS : MAIN_BLOCKS;
  int count = more ? 6 : 5;
  for (int i = 0; i < count; i++)
    blockButton(card, 8 + (i % 2) * 162, 32 + (i / 2) * 42, 154, items[i].text, typeColor(items[i].type), (int)items[i].type);
  if (!more) blockButton(card, 170, 32 + 2 * 42, 154, "More...", C_MUTED, -1);
  makeButton(card, 8, 32 + 3 * 42, 316, 36, "Cancel", onCloseOverlay);
}

void onAdd(lv_event_t*) {
  if (!busy()) openPalette(false);
}

// ---------------------------------------------------------------------
// The picked block's tools
// ---------------------------------------------------------------------
void onUp(lv_event_t*) {
  if (busy() || selected <= 0) return;
  std::swap(edRoute.steps[selected], edRoute.steps[selected - 1]);
  selected--;
  changed();
}

void onDown(lv_event_t*) {
  if (busy() || selected < 0 || selected >= (int)edRoute.steps.size() - 1) return;
  std::swap(edRoute.steps[selected], edRoute.steps[selected + 1]);
  selected++;
  changed();
}

void onEditBlock(lv_event_t*) { openStep(selected); }

void copyBlock() {
  RouteStep copy = edRoute.steps[selected];
  edRoute.steps.insert(edRoute.steps.begin() + selected + 1, copy);
  selected++;
  changed();
}

void deleteBlock() {
  edRoute.steps.erase(edRoute.steps.begin() + selected);
  selected = std::min(selected, (int)edRoute.steps.size() - 1);  // the block after it, or the one before if it was last
  changed();
}

void onCopy(lv_event_t*) {
  if (!busy() && selected >= 0) copyBlock();
}

void onDelete(lv_event_t*) {
  if (!busy() && selected >= 0) deleteBlock();
}

// ---------------------------------------------------------------------
// Bottom bar: back, Pose, More, Run
// ---------------------------------------------------------------------
void onBack(lv_event_t*) {
  if (busy()) return;
  closeOverlay();
  if (saveAt != 0) saveNow();
  showPreview();
}

void onPosePressed(lv_event_t*) { poseHeld = false; }

void onPoseLong(lv_event_t*) {
  if (busy()) return;
  poseHeld = true;
  if (resetSensorsAsync(routeOdomStart(edRoute))) flash("Calibrating... keep the robot still", C_WARN);
}

void onPoseTapped(lv_event_t*) {
  if (poseHeld || busy()) return;
  if (resetSensorsBusy()) {
    flash("Still calibrating", C_WARN);
    return;
  }
  RoutePose p = routeOdomStart(edRoute);
  chassis.setPose(p.x, p.y, p.heading);
  flash("Odom at " + poseText(p) + ". Hold to recalibrate", C_GOOD);
}

void confirm(const std::string& title, const std::string& text, const char* yes, lv_event_cb_t onYes) {
  lv_obj_t* card = openOverlay(edScreen, 340, 160, title);
  makeLabel(card, 10, 34, 316, &stText14, text.c_str(), 3);
  makeButton(card, 8, 112, 156, 36, "Cancel", onCloseOverlay);
  lv_obj_t* b = makeButton(card, 172, 112, 156, 36, yes, onYes);
  lv_obj_set_style_border_color(b, col(C_BAD), 0);
}

void onPrintCode(lv_event_t*) {
  closeOverlay();
  std::string file = storeExport(titleOf(edAuton), edRoute);
  flash(file.empty() ? "Printed to the terminal (USB)" : "Printed (terminal + SD card)", C_GOOD);
}

void onRevert(lv_event_t*) {
  closeOverlay();
  edits()[edAuton] = EditState();
  storeDelete(titleOf(edAuton));
  saveAt = 0;
  edRoute = autons()[edAuton].route;
  if (edRoute.steps.empty()) edRoute.steps.push_back(route::setPose(0, 0, 0));
  selected = -1;
  planChanged();
  needSim = true;
  needList = true;
  flash("Back to the code's version", C_GOOD);
}

void onRevertAsk(lv_event_t*) {
  confirm("Revert " + titleOf(edAuton) + "?", "Throws away the blocks edited on the brain and goes back to the route in the code.", "Revert",
          onRevert);
}

void onClear(lv_event_t*) {
  closeOverlay();
  edRoute.steps.clear();
  selected = -1;
  changed();
}

void onClearAsk(lv_event_t*) { confirm("Clear all blocks?", "Deletes every block (START stays). Revert gets the code's version back.", "Clear", onClear); }

void onMore(lv_event_t*) {
  if (busy()) return;
  lv_obj_t* card = openOverlay(edScreen, 300, 210, "More");
  makeButton(card, 8, 32, 280, 36, LV_SYMBOL_LIST " Print code", onPrintCode);
  lv_obj_t* revert = makeButton(card, 8, 74, 280, 36, LV_SYMBOL_LOOP " Revert to the code", onRevertAsk);
  lv_obj_add_style(revert, &stDisabled, LV_STATE_DISABLED);
  disable(revert, !hasEdits(edAuton));
  makeButton(card, 8, 116, 280, 36, LV_SYMBOL_TRASH " Clear all blocks", onClearAsk);
  makeButton(card, 8, 158, 280, 36, "Cancel", onCloseOverlay);
}

// ---------------------------------------------------------------------
// Test runs
// ---------------------------------------------------------------------
void showRunLayer(bool on) {
  if (on)
    lv_obj_remove_flag(edStopLayer, LV_OBJ_FLAG_HIDDEN);
  else
    lv_obj_add_flag(edStopLayer, LV_OBJ_FLAG_HIDDEN);
}

// The whole screen is the STOP button during a run (pressed, not clicked, so it stops the moment it's touched)
void onStop(lv_event_t*) {
  if (countingDown) {
    countingDown = false;
    showRunLayer(false);
    flash("Run cancelled", C_WARN);
    return;
  }
  autonTestStop();
}

void onGo(lv_event_t*) {
  closeOverlay();
  countingDown = true;
  countdownEnd = pros::millis() + COUNTDOWN_MS;
  lv_obj_remove_flag(edCountdown, LV_OBJ_FLAG_HIDDEN);
  showRunLayer(true);
}

// True if a Set pose comes before the robot first moves
bool setsPose() {
  for (const RouteStep& s : edRoute.steps) {
    if (s.type == RouteStep::SET_POSE) return true;
    if (isMotion(s)) return false;
  }
  return false;
}

void onRun(lv_event_t*) {
  if (busy()) return;
  if (pros::competition::is_connected()) {
    flash("Unplug the competition switch first", C_BAD);
    return;
  }
  if (edRoute.steps.empty()) {
    flash("Add some blocks first", C_WARN);
    return;
  }
  if (resetSensorsBusy()) {
    flash("Still calibrating", C_WARN);
    return;
  }
  std::string text = setsPose() ? "Put the robot at the start. The Set pose block puts odom at " + poseText(routeOdomStart(edRoute)) + "."
                                : "No Set pose block, so odom starts wherever it is now (Pose resets it).";
  text += " Tap anywhere or press B to stop.";
  lv_obj_t* card = openOverlay(edScreen, 340, 170, "Run " + titleOf(edAuton) + "?");
  makeLabel(card, 10, 32, 316, &stText14, text.c_str(), 4);
  makeButton(card, 8, 122, 156, 36, "Cancel", onCloseOverlay);
  lv_obj_t* go = makeButton(card, 172, 122, 156, 36, LV_SYMBOL_PLAY " GO", onGo);
  lv_obj_set_style_border_color(go, col(C_ACCENT), 0);
}

// How the run went, compared to the plan
void runResult(const TestRunResult& r) {
  if (r.stopped) {
    flash("Stopped at block " + std::to_string(r.stoppedAt + 1) + " (" + fmtNum("%.1f", r.seconds) + " s)", C_WARN);
    return;
  }
  std::string text = "Done " + fmtNum("%.1f", r.seconds) + " s (plan " + fmtNum("%.1f", edPlan.duration) + ")";
  if (!edPlan.stepEndOdom.empty()) {
    RoutePose want = edPlan.stepEndOdom.back();
    text += "\n" + fmtNum("%.1f", std::hypot(r.endPose.x - want.x, r.endPose.y - want.y)) + "\" off the plan";
  }
  flash(text, C_GOOD);
}

void runUpdate() {
  if (countingDown) {
    int32_t left = (int32_t)(countdownEnd - pros::millis());
    if (pros::competition::is_connected()) {
      countingDown = false;
      showRunLayer(false);
    } else if (left <= 0) {
      countingDown = false;
      lv_obj_add_flag(edCountdown, LV_OBJ_FLAG_HIDDEN);
      if (testRunStart(edRoute)) {
        flash("Running...", C_ACCENT);
      } else {
        showRunLayer(false);
        flash("Couldn't start the run", C_BAD);
      }
    } else {
      setText(edCountdown, "Starting in " + fmtNum("%.1f", left / 1000.0));
    }
  }
  TestRunResult result;
  if (testRunFinished(result)) {
    showRunLayer(false);
    runResult(result);
  }
}

void buildEditor() {
  edScreen = makeScreen();
  edTitle = makeLabel(edScreen, 8, 5, 290, &stText16, "");
  edTime = makeLabel(edScreen, 300, 7, 172, &stText12, "");
  lv_obj_set_style_text_align(edTime, LV_TEXT_ALIGN_RIGHT, 0);

  // the blocks
  edList = lv_obj_create(edScreen);
  lv_obj_remove_style_all(edList);
  lv_obj_set_pos(edList, 4, 28);
  lv_obj_set_size(edList, 258, 172);
  lv_obj_set_flex_flow(edList, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(edList, 3, 0);
  lv_obj_set_scroll_dir(edList, LV_DIR_VER);

  // the picked block's tools
  const char* tools[] = {LV_SYMBOL_UP, LV_SYMBOL_DOWN, LV_SYMBOL_EDIT, LV_SYMBOL_COPY, LV_SYMBOL_TRASH};
  lv_event_cb_t toolTapped[] = {onUp, onDown, onEditBlock, onCopy, onDelete};
  for (int i = 0; i < 5; i++) makeButton(edScreen, 266, 28 + i * 35, 36, 32, tools[i], toolTapped[i]);

  makeField(edScreen, edMap, 306, 28, 170);
  edMap.plan = &edPlan;
  edMap.showStart = true;

  // bottom bar
  makeButton(edScreen, 4, 204, 48, 32, LV_SYMBOL_LEFT, onBack);
  makeButton(edScreen, 56, 204, 68, 32, LV_SYMBOL_PLUS " Add", onAdd);
  lv_obj_t* pose = makeButton(edScreen, 128, 204, 80, 32, LV_SYMBOL_REFRESH " Pose", onPoseTapped);
  lv_obj_add_event_cb(pose, onPosePressed, LV_EVENT_PRESSED, nullptr);
  lv_obj_add_event_cb(pose, onPoseLong, LV_EVENT_LONG_PRESSED, nullptr);
  makeButton(edScreen, 212, 204, 44, 32, LV_SYMBOL_BARS, onMore);
  edStatus = makeLabel(edScreen, 262, 206, 126, &stText12, "", 2);
  lv_obj_t* run = makeButton(edScreen, 392, 204, 84, 32, LV_SYMBOL_PLAY " Run", onRun);
  lv_obj_set_style_border_color(run, col(C_ACCENT), 0);

  // during a countdown or a run: covers everything, and any touch stops it
  edStopLayer = lv_obj_create(edScreen);
  lv_obj_remove_style_all(edStopLayer);
  lv_obj_set_size(edStopLayer, 480, 240);
  lv_obj_add_flag(edStopLayer, LV_OBJ_FLAG_CLICKABLE);
  lv_obj_remove_flag(edStopLayer, LV_OBJ_FLAG_SCROLLABLE);
  lv_obj_add_event_cb(edStopLayer, onStop, LV_EVENT_PRESSED, nullptr);
  lv_obj_t* bar = lv_obj_create(edStopLayer);
  lv_obj_remove_style_all(bar);
  lv_obj_remove_flag(bar, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
  lv_obj_set_pos(bar, 4, 204);
  lv_obj_set_size(bar, 472, 32);
  lv_obj_set_style_bg_color(bar, col(C_BAD), 0);
  lv_obj_set_style_bg_opa(bar, LV_OPA_COVER, 0);
  lv_obj_set_style_radius(bar, 8, 0);
  lv_obj_t* stop = lv_label_create(bar);
  lv_obj_add_style(stop, &stText16, 0);
  lv_label_set_text(stop, LV_SYMBOL_STOP "  STOP   (tap anywhere, or B on the controller)");
  lv_obj_center(stop);
  edCountdown = lv_label_create(edStopLayer);
  lv_obj_add_style(edCountdown, &stText20, 0);
  lv_obj_set_style_text_font(edCountdown, &lv_font_montserrat_24, 0);
  lv_obj_set_style_bg_color(edCountdown, col(C_BG), 0);
  lv_obj_set_style_bg_opa(edCountdown, LV_OPA_90, 0);
  lv_obj_set_style_pad_all(edCountdown, 12, 0);
  lv_obj_set_style_radius(edCountdown, 8, 0);
  lv_label_set_text(edCountdown, "");
  lv_obj_align(edCountdown, LV_ALIGN_CENTER, 0, -20);
  showRunLayer(false);
}

// ---------------------------------------------------------------------
// The block editor screen: one block's numbers
// ---------------------------------------------------------------------
lv_obj_t* bkScreen = nullptr;
lv_obj_t *bkTitle, *bkSummary, *bkRows, *bkFine, *bkCoarse, *bkTeach, *bkCopy, *bkDelete;
std::vector<Field> bkFields;      // the rows, in order
std::vector<lv_obj_t*> bkValues;  // each row's value label (nullptr for switches and choices)
bool coarse = false;              // - and + take big steps
Field keyField = Field::X;        // the field the keypad is typing into
lv_obj_t* keyArea = nullptr;

void refreshRows() {
  for (size_t r = 0; r < bkFields.size(); r++)
    if (bkValues[r] != nullptr) setText(bkValues[r], valueText(selected, bkFields[r]));
}

void stepTexts() {
  std::string time = "   " + fmtNum("%.1f", edPlan.duration) + " s / " + fmtNum("%.0f", edRoute.seconds) + " s";
  if (selected < 0) {
    setText(bkTitle, C_START, "START");
    setText(bkSummary, C_MUTED, "Where the robot starts on the field (for the map), and the time limit." + time);
    return;
  }
  const RouteStep& s = edRoute.steps[selected];
  setText(bkTitle, blockColor(s), std::string(blockName(s.type)) + "   block " + std::to_string(selected + 1));
  setText(bkSummary, C_MUTED, routeStepText(s) + time);
}

bool teachable(int step) { return step >= 0 && (usesXY(edRoute.steps[step].type) || usesTheta(edRoute.steps[step].type)); }

// "Use robot pose" shows where the robot is now, and greys out when it can't be used
void teachTexts() {
  lv_obj_t* label = lv_obj_get_child(bkTeach, 0);
  RoutePose p;
  if (!teachable(selected)) {
    setText(label, LV_SYMBOL_GPS " Use robot pose");
    disable(bkTeach, true);
    return;
  }
  if (!robotPose(p)) {
    setText(label, LV_SYMBOL_GPS " IMU not ready");
    disable(bkTeach, true);
    return;
  }
  disable(bkTeach, false);
  RouteStep::Type t = edRoute.steps[selected].type;
  if (!usesXY(t))
    setText(label, LV_SYMBOL_GPS " Use robot " + numText(p.heading, 0) + DEG_SIGN);
  else if (!usesTheta(t))
    setText(label, LV_SYMBOL_GPS " Use robot (" + numText(p.x, 1) + ", " + numText(p.y, 1) + ")");
  else
    setText(label, LV_SYMBOL_GPS " Use robot " + poseText(p));
}

void onTeach(lv_event_t*) {
  RoutePose p;
  if (!teachable(selected) || !robotPose(p)) return;
  RouteStep& s = edRoute.steps[selected];
  if (usesXY(s.type)) {
    s.x = p.x;
    s.y = p.y;
  }
  if (usesTheta(s.type)) s.theta = p.heading;
  changed();
  refreshRows();
}

void onNudge(lv_event_t* e) {
  int data = (int)(intptr_t)lv_event_get_user_data(e);
  Field f = bkFields[data / 2];
  const FieldInfo& fi = info(f);
  double step = coarse ? fi.coarse : fi.fine;
  setValue(selected, f, getValue(selected, f) + (data % 2 == 1 ? step : -step));
  changed();
  refreshRows();
}

void onSwitch(lv_event_t* e) {
  int row = (int)(intptr_t)lv_event_get_user_data(e);
  setValue(selected, bkFields[row], lv_obj_has_state(lv_event_get_target_obj(e), LV_STATE_CHECKED) ? 1 : 0);
  changed();
}

void onChoice(lv_event_t* e) {
  int row = (int)(intptr_t)lv_event_get_user_data(e);
  uint32_t b = lv_buttonmatrix_get_selected_button(lv_event_get_target_obj(e));
  if (b == LV_BUTTONMATRIX_BUTTON_NONE) return;
  setValue(selected, bkFields[row], b);
  changed();
}

void onKeyDone(lv_event_t*) {
  std::string text = lv_textarea_get_text(keyArea);
  if (info(keyField).kind == Kind::TEXT) {
    edRoute.steps[selected].label = text;
    changed();
  } else if (!text.empty()) {
    char* end = nullptr;
    double v = std::strtod(text.c_str(), &end);
    if (end != text.c_str()) {
      setValue(selected, keyField, v);
      changed();
    }
  }
  closeOverlay();
  refreshRows();
}

// Number keypad (or a keyboard, for labels) to type an exact value
void openKeyboard(Field f) {
  keyField = f;
  const FieldInfo& fi = info(f);
  bool text = fi.kind == Kind::TEXT;
  lv_obj_t* card = openOverlay(bkScreen, 476, 236, "");
  makeLabel(card, 8, 12, 150, &stText16, fi.name);

  keyArea = lv_textarea_create(card);
  lv_obj_set_pos(keyArea, 160, 4);
  lv_obj_set_size(keyArea, 300, 40);
  lv_textarea_set_one_line(keyArea, true);
  lv_textarea_set_max_length(keyArea, text ? 24 : 12);
  if (text) {
    lv_textarea_set_text(keyArea, edRoute.steps[selected].label.c_str());
  } else {
    lv_textarea_set_accepted_chars(keyArea, "0123456789.-+");
    lv_textarea_set_text(keyArea, "");
    lv_textarea_set_placeholder_text(keyArea, valueText(selected, f).c_str());  // empty + OK keeps it
  }
  lv_obj_set_style_bg_color(keyArea, col(C_CARD_HI), 0);
  lv_obj_set_style_text_color(keyArea, col(C_TEXT), 0);
  lv_obj_set_style_text_font(keyArea, &lv_font_montserrat_16, 0);
  lv_obj_set_style_border_color(keyArea, col(C_ACCENT), 0);
  lv_obj_add_state(keyArea, LV_STATE_FOCUSED);  // shows the cursor

  lv_obj_t* kb = lv_keyboard_create(card);
  lv_keyboard_set_mode(kb, text ? LV_KEYBOARD_MODE_TEXT_LOWER : LV_KEYBOARD_MODE_NUMBER);
  lv_obj_set_pos(kb, 0, 50);
  lv_obj_set_size(kb, 472, 180);
  lv_keyboard_set_textarea(kb, keyArea);
  lv_obj_set_style_bg_color(kb, col(C_BG), 0);
  lv_obj_set_style_bg_color(kb, col(C_CARD_HI), LV_PART_ITEMS);
  lv_obj_set_style_text_color(kb, col(C_TEXT), LV_PART_ITEMS);
  lv_obj_set_style_text_font(kb, &lv_font_montserrat_16, LV_PART_ITEMS);
  lv_obj_add_event_cb(kb, onKeyDone, LV_EVENT_READY, nullptr);
  lv_obj_add_event_cb(kb, onCloseOverlay, LV_EVENT_CANCEL, nullptr);
}

void onActionPicked(lv_event_t* e) {
  int i = (int)(intptr_t)lv_event_get_user_data(e);
  if (selected >= 0 && i >= 0 && i < (int)autonActions().size()) {
    edRoute.steps[selected].label = autonActions()[i].name;
    changed();
  }
  closeOverlay();
  refreshRows();
}

void openActionPicker() {
  lv_obj_t* card = openOverlay(bkScreen, 320, 230, "Pick an action");
  if (autonActions().empty())
    makeLabel(card, 10, 34, 296, &stText14, "No actions yet. Add them with autonActionsAdd() in autonomousRoutines.hpp", 3);
  lv_obj_t* list = lv_obj_create(card);
  lv_obj_remove_style_all(list);
  lv_obj_set_pos(list, 6, 30);
  lv_obj_set_size(list, 304, 152);
  lv_obj_set_flex_flow(list, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(list, 4, 0);
  lv_obj_set_scroll_dir(list, LV_DIR_VER);
  for (size_t i = 0; i < autonActions().size(); i++)
    makeButton(list, 0, 0, 290, 32, autonActions()[i].name.c_str(), onActionPicked, (void*)(intptr_t)i);
  makeButton(card, 6, 186, 304, 36, "Cancel", onCloseOverlay);
}

void onValueTapped(lv_event_t* e) {
  int row = (int)(intptr_t)lv_event_get_user_data(e);
  if (info(bkFields[row]).kind == Kind::PICK)
    openActionPicker();
  else
    openKeyboard(bkFields[row]);
}

lv_obj_t* makeRow() {
  lv_obj_t* row = lv_obj_create(bkRows);
  lv_obj_remove_style_all(row);
  lv_obj_set_size(row, 460, 34);
  lv_obj_remove_flag(row, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
  return row;
}

void buildRows() {
  lv_obj_clean(bkRows);
  bkFields = fieldsFor(selected);
  bkValues.assign(bkFields.size(), nullptr);
  if (bkFields.empty()) makeLabel(makeRow(), 4, 9, 450, &stMuted12, "Nothing to change on this block.");

  for (size_t r = 0; r < bkFields.size(); r++) {
    Field f = bkFields[r];
    const FieldInfo& fi = info(f);
    lv_obj_t* row = makeRow();
    makeLabel(row, 4, 9, 178, &stText14, fi.name);
    void* rowData = (void*)(intptr_t)r;
    switch (fi.kind) {
      case Kind::NUMBER: {
        // tap - or + for one step, hold it to keep going. Tap the number to type one in
        void* down = (void*)(intptr_t)(r * 2);
        void* up = (void*)(intptr_t)(r * 2 + 1);
        lv_obj_t* minus = makeButton(row, 186, 1, 52, 32, LV_SYMBOL_MINUS, nullptr);
        lv_obj_add_event_cb(minus, onNudge, LV_EVENT_SHORT_CLICKED, down);
        lv_obj_add_event_cb(minus, onNudge, LV_EVENT_LONG_PRESSED_REPEAT, down);
        lv_obj_t* value = makeButton(row, 242, 1, 124, 32, "", onValueTapped, rowData);
        bkValues[r] = lv_obj_get_child(value, 0);
        lv_obj_t* plus = makeButton(row, 370, 1, 52, 32, LV_SYMBOL_PLUS, nullptr);
        lv_obj_add_event_cb(plus, onNudge, LV_EVENT_SHORT_CLICKED, up);
        lv_obj_add_event_cb(plus, onNudge, LV_EVENT_LONG_PRESSED_REPEAT, up);
        break;
      }
      case Kind::SWITCH: {
        lv_obj_t* sw = lv_switch_create(row);
        lv_obj_set_pos(sw, 242, 4);
        lv_obj_set_size(sw, 60, 26);
        lv_obj_set_style_bg_color(sw, col(C_CARD_HI), LV_PART_MAIN);
        lv_obj_set_style_bg_color(sw, col(C_ACCENT), (lv_style_selector_t)LV_PART_INDICATOR | LV_STATE_CHECKED);
        if (getValue(selected, f) != 0) lv_obj_add_state(sw, LV_STATE_CHECKED);
        lv_obj_add_event_cb(sw, onSwitch, LV_EVENT_VALUE_CHANGED, rowData);
        break;
      }
      case Kind::CHOICE: {
        lv_obj_t* m = lv_buttonmatrix_create(row);
        lv_buttonmatrix_set_map(m, f == Field::DIRECTION ? DIRECTION_MAP : SIDE_MAP);
        lv_buttonmatrix_set_button_ctrl_all(m, LV_BUTTONMATRIX_CTRL_CHECKABLE);
        lv_buttonmatrix_set_one_checked(m, true);
        lv_buttonmatrix_set_button_ctrl(m, (uint32_t)getValue(selected, f), LV_BUTTONMATRIX_CTRL_CHECKED);
        lv_obj_set_pos(m, 186, 1);
        lv_obj_set_size(m, 236, 32);
        lv_obj_set_style_bg_opa(m, LV_OPA_TRANSP, 0);
        lv_obj_set_style_border_width(m, 0, 0);
        lv_obj_set_style_pad_all(m, 0, 0);
        lv_obj_set_style_pad_column(m, 4, 0);
        lv_obj_set_style_bg_color(m, col(C_CARD), LV_PART_ITEMS);
        lv_obj_set_style_text_color(m, col(C_TEXT), LV_PART_ITEMS);
        lv_obj_set_style_text_font(m, &lv_font_montserrat_14, LV_PART_ITEMS);
        lv_obj_set_style_bg_color(m, col(C_PICKED), (lv_style_selector_t)LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_border_color(m, col(C_ACCENT), (lv_style_selector_t)LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_set_style_border_width(m, 2, (lv_style_selector_t)LV_PART_ITEMS | LV_STATE_CHECKED);
        lv_obj_add_event_cb(m, onChoice, LV_EVENT_VALUE_CHANGED, rowData);
        break;
      }
      case Kind::PICK:
      case Kind::TEXT: {
        lv_obj_t* value = makeButton(row, 186, 1, 236, 32, "", onValueTapped, rowData);
        bkValues[r] = lv_obj_get_child(value, 0);
        break;
      }
    }
  }
  refreshRows();
  stepTexts();
  teachTexts();
  disable(bkCopy, selected < 0);
  disable(bkDelete, selected < 0);
}

void markStepSize() {
  if (coarse) {
    lv_obj_add_state(bkCoarse, LV_STATE_CHECKED);
    lv_obj_remove_state(bkFine, LV_STATE_CHECKED);
  } else {
    lv_obj_add_state(bkFine, LV_STATE_CHECKED);
    lv_obj_remove_state(bkCoarse, LV_STATE_CHECKED);
  }
}

void onFine(lv_event_t*) {
  coarse = false;
  markStepSize();
}

void onCoarse(lv_event_t*) {
  coarse = true;
  markStepSize();
}

void onStepDone(lv_event_t*) {
  closeOverlay();
  page = Page::EDITOR;
  needList = true;
  lv_screen_load(edScreen);
}

void onStepCopy(lv_event_t*) {
  if (selected < 0) return;
  copyBlock();
  buildRows();  // now on the copy
}

void onStepDelete(lv_event_t*) {
  if (selected < 0) return;
  deleteBlock();
  onStepDone(nullptr);
}

void openStep(int step) {
  if (busy() || step < -1 || step >= (int)edRoute.steps.size()) return;
  selected = step;
  closeOverlay();
  buildRows();
  markStepSize();
  page = Page::STEP;
  lv_screen_load(bkScreen);
}

void buildStepEditor() {
  bkScreen = makeScreen();
  bkTitle = makeLabel(bkScreen, 8, 6, 300, &stText16, "");
  bkFine = makeButton(bkScreen, 316, 2, 78, 28, "Fine", onFine);
  bkCoarse = makeButton(bkScreen, 398, 2, 78, 28, "Coarse", onCoarse);
  for (lv_obj_t* b : {bkFine, bkCoarse}) {
    lv_obj_add_style(b, &stBtnPicked, LV_STATE_CHECKED);
    lv_obj_add_style(lv_obj_get_child(b, 0), &stText14, 0);
  }
  bkSummary = makeLabel(bkScreen, 8, 32, 464, &stMuted12, "");

  bkRows = lv_obj_create(bkScreen);
  lv_obj_remove_style_all(bkRows);
  lv_obj_set_pos(bkRows, 4, 48);
  lv_obj_set_size(bkRows, 472, 152);
  lv_obj_set_flex_flow(bkRows, LV_FLEX_FLOW_COLUMN);
  lv_obj_set_style_pad_row(bkRows, 2, 0);
  lv_obj_set_scroll_dir(bkRows, LV_DIR_VER);

  makeButton(bkScreen, 4, 204, 84, 32, LV_SYMBOL_OK " Done", onStepDone);
  bkTeach = makeButton(bkScreen, 92, 204, 236, 32, LV_SYMBOL_GPS " Use robot pose", onTeach);
  lv_obj_add_style(lv_obj_get_child(bkTeach, 0), &stText14, 0);
  bkCopy = makeButton(bkScreen, 332, 204, 68, 32, LV_SYMBOL_COPY, onStepCopy);
  bkDelete = makeButton(bkScreen, 404, 204, 72, 32, LV_SYMBOL_TRASH, onStepDelete);
  for (lv_obj_t* b : {bkTeach, bkCopy, bkDelete}) lv_obj_add_style(b, &stDisabled, LV_STATE_DISABLED);
}
}  // namespace

// ---------------------------------------------------------------------
// Used by autonScreen.cpp
// ---------------------------------------------------------------------
namespace ui {
void editorBuild() {
  lv_style_init(&stDisabled);
  lv_style_set_text_color(&stDisabled, col(C_MUTED));
  lv_style_set_border_color(&stDisabled, col(C_CARD));
  lv_style_set_bg_color(&stDisabled, col(C_BG));
  buildEditor();
  buildStepEditor();
}

void editorShow(int auton) {
  if (edScreen == nullptr || auton < 0 || auton >= (int)autons().size() || pros::competition::is_connected()) return;
  if (auton != edAuton) selected = -1;
  edAuton = auton;
  edRoute = routeFor(auton);
  if (edRoute.steps.empty() && !hasEdits(auton)) edRoute.steps.push_back(route::setPose(0, 0, 0));  // somewhere to start
  selected = std::min(selected, (int)edRoute.steps.size() - 1);
  needSim = true;
  needList = true;
  TestRunResult old;
  testRunFinished(old);  // from a run that got stopped when the editor was left
  closeOverlay();
  if (!pros::usd::is_installed())
    flash("No SD card: edits last until restart", C_WARN);
  else
    flash("Tap a block, tap again to edit", C_MUTED);
  page = Page::EDITOR;
  editorUpdate();
  lv_screen_load(edScreen);
}

void editorUpdate() {
  if (edScreen == nullptr || edAuton < 0) return;
  if (needSim) simulate();
  if (needList) buildList();
  if (saveAt != 0 && pros::millis() >= saveAt) saveNow();
  runUpdate();
  lightUp();
  headerTexts();
  liveRobot();
  if (resetSensorsDone()) flash(LV_SYMBOL_OK " Sensors reset", C_GOOD);
  if (page == Page::STEP) {
    stepTexts();
    teachTexts();
  }
}

void editorLeave() {
  autonTestStop();
  countingDown = false;
  if (edStopLayer != nullptr) showRunLayer(false);
  closeOverlay();
  if (saveAt != 0) saveNow();
}

std::vector<lv_obj_t*> editorScreens() { return {edScreen, bkScreen}; }
}  // namespace ui
