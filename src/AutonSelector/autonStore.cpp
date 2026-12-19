#include <cctype>
#include <cstdio>
#include <cstdlib>

#include "main.h"
#include "AutonSelector/autonEdit.hpp"

/////
// BRAIN EDITS ON THE SD CARD
// Each auton edited on the brain gets a text file on the SD card, /usd/ae_<title>.txt, one line per block:
//   start x=-48 y=-24 h=53 seconds=15
//   moveToPoint x=10.3 y=8.9 timeout=1000 async=0
//   delay amount=1000 label=Claw
// Anything left out keeps its default. label= always goes last and takes the rest of the line.
// "Print code" turns a route back into C++ for autonomousRoutines.hpp.
/////

namespace {
struct TypeName {
  RouteStep::Type type;
  const char* name;
};
const TypeName TYPE_NAMES[] = {
    {RouteStep::SET_POSE, "setPose"},           {RouteStep::MOVE_TO_POINT, "moveToPoint"},
    {RouteStep::MOVE_TO_POSE, "moveToPose"},     {RouteStep::TURN_TO_HEADING, "turnToHeading"},
    {RouteStep::TURN_TO_POINT, "turnToPoint"},   {RouteStep::SWING_TO_HEADING, "swingToHeading"},
    {RouteStep::SWING_TO_POINT, "swingToPoint"}, {RouteStep::FOLLOW, "follow"},
    {RouteStep::DELAY, "delay"},                 {RouteStep::WAIT_UNTIL, "waitUntil"},
    {RouteStep::WAIT_UNTIL_DONE, "waitUntilDone"}, {RouteStep::ACTION, "action"},
};

// "Test Auton" -> "test_auton", short enough for the SD card
std::string slug(const std::string& title) {
  std::string s;
  for (char c : title) {
    if (s.size() >= 16) break;
    s += std::isalnum((unsigned char)c) ? (char)std::tolower((unsigned char)c) : '_';
  }
  return s.empty() ? "auton" : s;
}

std::string pathFor(const std::string& title) { return "/usd/ae_" + slug(title) + ".txt"; }

// Up to 3 decimals, without extra zeros
std::string num(double n) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%.3f", n);
  std::string s = buf;
  s.erase(s.find_last_not_of('0') + 1);
  if (s.back() == '.') s.pop_back();
  if (s == "-0") s = "0";
  return s;
}

std::string readFile(const std::string& path) {
  FILE* f = std::fopen(path.c_str(), "r");
  if (f == nullptr) return "";
  std::string text;
  char buf[512];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) text.append(buf, n);
  std::fclose(f);
  return text;
}

bool writeFile(const std::string& path, const std::string& text) {
  if (!pros::usd::is_installed()) return false;
  FILE* f = std::fopen(path.c_str(), "w");
  if (f == nullptr) return false;
  bool ok = std::fwrite(text.data(), 1, text.size(), f) == text.size();
  std::fclose(f);
  return ok;
}

// ---------------------------------------------------------------------
// Writing and reading one step
// ---------------------------------------------------------------------
std::string stepLine(const RouteStep& s) {
  const RouteStep d;  // defaults: these get left out
  std::string line = "?";
  for (const TypeName& t : TYPE_NAMES)
    if (t.type == s.type) line = t.name;
  auto add = [&](const char* key, double value, double def) {
    if (value != def) line += std::string(" ") + key + "=" + num(value);
  };
  add("x", s.x, d.x);
  add("y", s.y, d.y);
  add("theta", s.theta, d.theta);
  add("amount", s.amount, d.amount);
  add("timeout", s.timeout, d.timeout);
  add("async", s.async, d.async);
  add("forwards", s.forwards, d.forwards);
  add("maxSpeed", s.maxSpeed, d.maxSpeed);
  add("minSpeed", s.minSpeed, d.minSpeed);
  add("exit", s.earlyExitRange, d.earlyExitRange);
  add("lead", s.lead, d.lead);
  add("lookahead", s.lookahead, d.lookahead);
  if (s.direction == lemlib::AngularDirection::CW_CLOCKWISE) line += " dir=cw";
  if (s.direction == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE) line += " dir=ccw";
  if (s.lockedSide == lemlib::DriveSide::RIGHT) line += " side=right";
  if (!s.points.empty()) {
    line += " points=";
    for (size_t i = 0; i < s.points.size(); i++) line += (i > 0 ? ";" : "") + num(s.points[i].x) + "," + num(s.points[i].y);
  }
  if (!s.label.empty()) line += " label=" + s.label;
  return line;
}

void setKey(RouteStep& s, const std::string& key, const std::string& value) {
  double n = std::strtod(value.c_str(), nullptr);
  if (key == "x") s.x = n;
  else if (key == "y") s.y = n;
  else if (key == "theta") s.theta = n;
  else if (key == "amount") s.amount = n;
  else if (key == "timeout") s.timeout = (int)n;
  else if (key == "async") s.async = n != 0;
  else if (key == "forwards") s.forwards = n != 0;
  else if (key == "maxSpeed") s.maxSpeed = (float)n;
  else if (key == "minSpeed") s.minSpeed = (float)n;
  else if (key == "exit") s.earlyExitRange = (float)n;
  else if (key == "lead") s.lead = (float)n;
  else if (key == "lookahead") s.lookahead = (float)n;
  else if (key == "dir")
    s.direction = value == "cw" ? lemlib::AngularDirection::CW_CLOCKWISE
                  : value == "ccw" ? lemlib::AngularDirection::CCW_COUNTERCLOCKWISE
                                   : lemlib::AngularDirection::AUTO;
  else if (key == "side") s.lockedSide = value == "right" ? lemlib::DriveSide::RIGHT : lemlib::DriveSide::LEFT;
  else if (key == "points") {
    size_t at = 0;
    while (at < value.size()) {
      size_t end = value.find(';', at);
      if (end == std::string::npos) end = value.size();
      double px, py;
      if (std::sscanf(value.substr(at, end - at).c_str(), "%lf,%lf", &px, &py) == 2) s.points.push_back({px, py, 0});
      at = end + 1;
    }
  }
}

// "x=1 y=2 label=Some text" -> calls set(key, value) for each one
template <typename F>
void eachKey(const std::string& text, F set) {
  std::string rest = text;
  size_t labelAt = rest.find("label=");
  if (labelAt != std::string::npos) {
    set(std::string("label"), rest.substr(labelAt + 6));
    rest = rest.substr(0, labelAt);
  }
  size_t at = 0;
  while (at < rest.size()) {
    size_t end = rest.find(' ', at);
    if (end == std::string::npos) end = rest.size();
    std::string word = rest.substr(at, end - at);
    size_t eq = word.find('=');
    if (eq != std::string::npos) set(word.substr(0, eq), word.substr(eq + 1));
    at = end + 1;
  }
}
}  // namespace

// ---------------------------------------------------------------------
// Used by the editor
// ---------------------------------------------------------------------
bool storeLoad(const std::string& title, AutonRoute& route) {
  if (!pros::usd::is_installed()) return false;
  std::string text = readFile(pathFor(title));
  AutonRoute r;
  bool found = false;  // a file with no "start" line was reverted (see storeDelete)
  size_t at = 0;
  while (at < text.size()) {
    size_t end = text.find('\n', at);
    if (end == std::string::npos) end = text.size();
    std::string line = text.substr(at, end - at);
    at = end + 1;
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;

    size_t space = line.find(' ');
    std::string type = line.substr(0, space);
    std::string rest = space == std::string::npos ? "" : line.substr(space + 1);
    if (type == "start") {
      found = true;
      eachKey(rest, [&](const std::string& key, const std::string& value) {
        double n = std::strtod(value.c_str(), nullptr);
        if (key == "x") r.start.x = n;
        else if (key == "y") r.start.y = n;
        else if (key == "h") r.start.heading = n;
        else if (key == "seconds") r.seconds = n;
      });
      continue;
    }
    RouteStep s;
    bool known = false;
    for (const TypeName& t : TYPE_NAMES) {
      if (type == t.name) {
        s.type = t.type;
        known = true;
      }
    }
    if (!known) continue;
    eachKey(rest, [&](const std::string& key, const std::string& value) {
      if (key == "label") s.label = value;
      else setKey(s, key, value);
    });
    r.steps.push_back(s);
  }
  if (!found) return false;
  route = r;
  return true;
}

bool storeSave(const std::string& title, const AutonRoute& route) {
  std::string text = "# " + title + ", edited on the brain. One line per block (see src/AutonSelector/autonStore.cpp)\n";
  text += "start x=" + num(route.start.x) + " y=" + num(route.start.y) + " h=" + num(route.start.heading) + " seconds=" + num(route.seconds) + "\n";
  for (const RouteStep& s : route.steps) text += stepLine(s) + "\n";
  return writeFile(pathFor(title), text);
}

// An empty file means "no edits" (writing over it works on every SD card, deleting files might not)
void storeDelete(const std::string& title) { writeFile(pathFor(title), ""); }

std::string storeExport(const std::string& title, const AutonRoute& route) {
  std::string name = slug(title);
  std::string routeName;
  for (char c : name) routeName += (char)std::toupper((unsigned char)c);
  routeName += "_ROUTE";

  std::string text = "// ===== " + title + " (edited on the brain) =====\n";
  text += "// The auton function's body:\n";
  for (const RouteStep& s : route.steps) {
    if (s.type == RouteStep::ACTION) {
      const AutonAction* a = findAction(s.label);
      text += a != nullptr ? "    " + a->code + "\n" : "    // " + s.label + "  (not in autonActionsAdd)\n";
    } else if (s.type == RouteStep::DELAY) {
      text += "    pros::delay(" + num(s.amount) + ");\n";
    } else if (s.type == RouteStep::FOLLOW) {
      text += "    // chassis." + routeStepCall(s) + ";  (put your path's name in)\n";
    } else {
      text += "    chassis." + routeStepCall(s) + ";\n";
    }
  }
  text += "\n// Its route preview:\n";
  text += "inline const AutonRoute " + routeName + " = {\n";
  text += "    .start = {" + num(route.start.x) + ", " + num(route.start.y) + ", " + num(route.start.heading) + "},\n";
  text += "    .steps = {\n";
  for (const RouteStep& s : route.steps)
    text += std::string(s.type == RouteStep::FOLLOW ? "        // route::" : "        route::") + routeStepCall(s) + ",\n";
  text += "    },\n";
  if (route.seconds != 15) text += "    .seconds = " + num(route.seconds) + ",\n";
  text += "};\n";

  // the terminal (pros terminal, or the VS Code PROS terminal) shows this when the brain is plugged in by USB
  std::printf("\n%s\n", text.c_str());
  std::fflush(stdout);

  std::string file = "/usd/ae_" + name + "_code.txt";
  return writeFile(file, text) ? file : "";
}
