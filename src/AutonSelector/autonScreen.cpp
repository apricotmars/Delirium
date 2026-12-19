#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include "main.h"
#include "AutonSelector/autonEdit.hpp"
#include "AutonSelector/autonScreen.hpp"
#include "AutonSelector/autonUi.hpp"
#include "AutonSelector/fieldImage.hpp"
#include "lemlib/chassis/trackingWheel.hpp"
#include "liblvgl/lvgl.h"
#include "liblvgl/llemu.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/distanceCorrection.hpp"

/////

/*
Credits:
288V - Auton Selector, path visualizations, and sensor screens
288D - Auton Editor
*/


// BRAIN SCREEN
// 1. Auton selector: tap an auton to pick it (saved to the SD card if there is one).
// 2a. Competition switch plugged in: live sensor screen with "Autons" and "Reset sensors" buttons.
// 2b. No competition switch: the field, with an animation of the picked auton's predicted route.
//     Its Edit button opens 3. the auton editor (src/AutonSelector/autonEditor.cpp).
// If the competition switch gets plugged in or unplugged while 2a or 2b is up, it swaps to the other one.
//
// All screen drawing happens inside one LVGL timer (uiTick), so it runs in the screen's own task and
// never fights with it. Don't call lv_ functions from autons or opcontrol.
// The editor uses the helpers in here too, so they're in namespace ui (see include/AutonSelector/autonUi.hpp).
/////

// ---------------------------------------------------------------------
// The robot (defined in main.cpp). The sensor screen reads these, so its ports always match main.cpp
// ---------------------------------------------------------------------
extern lemlib::Chassis chassis;
extern pros::MotorGroup leftMotors;
extern pros::MotorGroup rightMotors;
extern pros::Imu imu;
extern pros::Rotation verticalEnc;
extern lemlib::TrackingWheel vertical;
extern cascade Cascade;
extern char c_LeftMotorPort;
extern char c_RightMotorPort;
extern char c_LeftMotor2Port;
extern char c_RightMotor2Port;
extern claw Claw;
extern distanceCorrection DistCorrection;

// ---------------------------------------------------------------------
// SCREEN SETTINGS
// ---------------------------------------------------------------------
namespace ui {
const char* TEAM = "Pumpkin Spice";

// Names for the distance sensors on the sensor screen. Every distance sensor that's plugged in shows up
// on its own; this table just gives them names. Ports that aren't listed show as "Port N".
// Example:  {17, "Claw"},
struct PortName {
  int port;
  const char* name;
};
const std::vector<PortName> DISTANCE_NAMES = {
};

const double HOT_MOTOR = 55.0;  // degrees C. V5 motors start slowing themselves down at 55

// true = draw the real field picture (src/AutonSelector/fieldImage.cpp) under the routes. false = plain gray tiles
const bool FIELD_PICTURE = true;

// Extra things to draw on the field, like goals or game elements. Same x/y inches as RoutePose
// (from the center of the field, +y = top of the screen). size is the dot's width in inches.
// Example:  {0, 0, 8, 0xFFD400},  draws an 8" yellow dot in the middle of the field
struct FieldMarker {
  double x, y, size;
  uint32_t color;
};
const std::vector<FieldMarker> FIELD_MARKERS = {
};

// ---------------------------------------------------------------------
// Everything below here does the work. You shouldn't need to change it
// ---------------------------------------------------------------------
const double FIELD_HALF = 140.4 / 2.0;  // inches from the center of the field to a wall
const double DEG = M_PI / 180.0;
const float END_PAUSE = 1.5f;      // seconds the animation holds at the end before it starts over
const float ACTION_SHOW = 1.2f;    // seconds an action's name stays up after it happens
const uint32_t SENSOR_MS = 100;    // how often the sensor screen updates
const uint32_t DEVICE_MS = 500;    // how often it checks for unplugged devices

// (the colors are in include/AutonSelector/autonUi.hpp)
lv_color_t col(uint32_t hex) { return lv_color_hex(hex); }

// ---------------------------------------------------------------------
// Autons, the saved pick, and edits made on the brain
// ---------------------------------------------------------------------
std::vector<AutonEntry>& autons() {
  static std::vector<AutonEntry> list;
  return list;
}
std::atomic<int> picked{0};

std::vector<EditState>& edits() {
  static std::vector<EditState> list;
  if (list.size() < autons().size()) list.resize(autons().size());
  return list;
}

bool hasEdits(int i) { return i >= 0 && i < (int)autons().size() && edits()[i].has; }

const AutonRoute& routeFor(int i) { return hasEdits(i) ? edits()[i].route : autons()[i].route; }

const char* SAVE_FILE = "/usd/auton_pick.txt";

std::string loadPick() {
  if (!pros::usd::is_installed()) return "";
  FILE* f = std::fopen(SAVE_FILE, "r");
  if (f == nullptr) return "";
  char buf[256];
  size_t n = std::fread(buf, 1, sizeof(buf) - 1, f);
  std::fclose(f);
  buf[n] = '\0';
  return buf;
}

void savePick(const std::string& name) {
  if (!pros::usd::is_installed()) return;
  FILE* f = std::fopen(SAVE_FILE, "w");
  if (f == nullptr) return;
  std::fputs(name.c_str(), f);
  std::fclose(f);
}

bool hasRoute(int i) { return i >= 0 && i < (int)autons().size() && !autons()[i].route.steps.empty(); }

// "Title\n\nDescription" -> title and description
void splitName(const std::string& name, std::string& title, std::string& desc) {
  size_t nl = name.find('\n');
  title = name.substr(0, nl);
  desc = nl == std::string::npos ? "" : name.substr(nl);
  size_t first = desc.find_first_not_of("\n ");
  desc = first == std::string::npos ? "" : desc.substr(first);
  std::replace(desc.begin(), desc.end(), '\n', ' ');
}

std::string titleOf(int i) {
  if (i < 0 || i >= (int)autons().size()) return "No auton";
  std::string title, desc;
  splitName(autons()[i].name, title, desc);
  return title;
}

// ---------------------------------------------------------------------
// Styles and little helpers
// ---------------------------------------------------------------------
lv_style_t stScreen, stBtn, stBtnPressed, stBtnPicked, stPanel;
lv_style_t stText12, stText14, stText16, stText20, stMuted12, stAccent16;

void textStyle(lv_style_t* s, const lv_font_t* font, uint32_t color) {
  lv_style_init(s);
  lv_style_set_text_font(s, font);
  lv_style_set_text_color(s, col(color));
}

void initStyles() {
  lv_style_init(&stScreen);
  lv_style_set_bg_color(&stScreen, col(C_BG));
  lv_style_set_bg_opa(&stScreen, LV_OPA_COVER);
  lv_style_set_text_color(&stScreen, col(C_TEXT));
  lv_style_set_border_width(&stScreen, 0);
  lv_style_set_pad_all(&stScreen, 0);

  lv_style_init(&stBtn);
  lv_style_set_bg_color(&stBtn, col(C_CARD));
  lv_style_set_bg_opa(&stBtn, LV_OPA_COVER);
  lv_style_set_border_color(&stBtn, col(C_CARD_HI));
  lv_style_set_border_width(&stBtn, 2);
  lv_style_set_radius(&stBtn, 8);
  lv_style_set_shadow_width(&stBtn, 0);
  lv_style_set_pad_all(&stBtn, 6);
  lv_style_set_text_color(&stBtn, col(C_TEXT));

  lv_style_init(&stBtnPressed);
  lv_style_set_bg_color(&stBtnPressed, col(C_CARD_HI));

  lv_style_init(&stBtnPicked);
  lv_style_set_bg_color(&stBtnPicked, col(C_PICKED));
  lv_style_set_border_color(&stBtnPicked, col(C_ACCENT));

  lv_style_init(&stPanel);
  lv_style_set_bg_opa(&stPanel, LV_OPA_TRANSP);
  lv_style_set_border_width(&stPanel, 0);
  lv_style_set_pad_all(&stPanel, 0);

  textStyle(&stText12, &lv_font_montserrat_12, C_TEXT);
  textStyle(&stText14, &lv_font_montserrat_14, C_TEXT);
  textStyle(&stText16, &lv_font_montserrat_16, C_TEXT);
  textStyle(&stText20, &lv_font_montserrat_20, C_TEXT);
  textStyle(&stMuted12, &lv_font_montserrat_12, C_MUTED);
  textStyle(&stAccent16, &lv_font_montserrat_16, C_ACCENT);
}

// A label at x, y. width > 0 makes it one line that ends in "..." if it's too long.
// lines > 1 makes it wrap onto up to that many lines instead.
lv_obj_t* makeLabel(lv_obj_t* parent, int x, int y, int width, lv_style_t* style, const char* text, int lines) {
  lv_obj_t* l = lv_label_create(parent);
  lv_obj_add_style(l, style, 0);
  lv_obj_remove_flag(l, LV_OBJ_FLAG_SCROLLABLE);  // long text gets cut off instead of growing a scroll bar
  lv_obj_set_pos(l, x, y);
  if (width > 0) {
    int32_t lineHeight = lv_font_get_line_height(lv_obj_get_style_text_font(l, LV_PART_MAIN));
    lv_obj_set_size(l, width, lineHeight * lines);
    lv_label_set_long_mode(l, lines > 1 ? LV_LABEL_LONG_WRAP : LV_LABEL_LONG_DOT);
  }
  lv_label_set_text(l, text);
  return l;
}

// Only touches the label if the text changed, so the screen doesn't redraw for nothing
void setText(lv_obj_t* label, const std::string& text) {
  const char* old = lv_label_get_text(label);
  if (old != nullptr && std::strcmp(old, text.c_str()) == 0) return;
  lv_label_set_text(label, text.c_str());
}

lv_obj_t* makeButton(lv_obj_t* parent, int x, int y, int w, int h, const char* text, lv_event_cb_t onClick, void* data) {
  lv_obj_t* b = lv_button_create(parent);
  lv_obj_add_style(b, &stBtn, 0);
  lv_obj_add_style(b, &stBtnPressed, LV_STATE_PRESSED);
  lv_obj_set_pos(b, x, y);
  lv_obj_set_size(b, w, h);
  if (onClick != nullptr) lv_obj_add_event_cb(b, onClick, LV_EVENT_CLICKED, data);
  lv_obj_t* l = lv_label_create(b);
  lv_obj_add_style(l, &stText16, 0);
  lv_label_set_text(l, text);
  lv_obj_center(l);
  return b;
}

lv_obj_t* makeScreen() {
  lv_obj_t* s = lv_obj_create(nullptr);
  lv_obj_add_style(s, &stScreen, 0);
  lv_obj_remove_flag(s, LV_OBJ_FLAG_SCROLLABLE);
  return s;
}

std::string fmtNum(const char* format, double value) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), format, value);
  return buf;
}

// A sensor number, or "--" when the sensor didn't give one (unplugged, or still starting up)
std::string num(const char* format, double value) { return std::isfinite(value) ? fmtNum(format, value) : "--"; }

// Sets the label's text and its color. (PROS's LVGL is built without lv_label_set_recolor,
// so a label is one color; labels that show good/bad news take the color of the worst news.)
void setText(lv_obj_t* label, uint32_t color, const std::string& text) {
  if (!lv_color_eq(lv_obj_get_style_text_color(label, LV_PART_MAIN), col(color))) lv_obj_set_style_text_color(label, col(color), 0);
  setText(label, text);
}

// ---------------------------------------------------------------------
// Field drawing (FieldView is in include/AutonSelector/autonUi.hpp)
// ---------------------------------------------------------------------
int planVersion = 0;

// Field inches to screen pixels
struct Mapper {
  int32_t left, top;
  double scale;  // pixels per inch
  lv_point_t pt(double x, double y) const {
    lv_point_t p;
    p.x = (int32_t)std::lround(left + (x + FIELD_HALF) * scale);
    p.y = (int32_t)std::lround(top + (FIELD_HALF - y) * scale);
    return p;
  }
};

void drawLine(lv_layer_t* layer, lv_point_t a, lv_point_t b, uint32_t color, int width, lv_opa_t opa = LV_OPA_COVER) {
  if (a.x == b.x && a.y == b.y) return;
  lv_draw_line_dsc_t d;
  lv_draw_line_dsc_init(&d);
  d.color = col(color);
  d.width = width;
  d.opa = opa;
  d.p1.x = a.x;
  d.p1.y = a.y;
  d.p2.x = b.x;
  d.p2.y = b.y;
  lv_draw_line(layer, &d);
}

void drawDot(lv_layer_t* layer, lv_point_t c, int radius, uint32_t color, lv_opa_t opa = LV_OPA_COVER) {
  lv_draw_rect_dsc_t d;
  lv_draw_rect_dsc_init(&d);
  d.bg_color = col(color);
  d.bg_opa = opa;
  d.radius = LV_RADIUS_CIRCLE;
  lv_area_t a = {c.x - radius, c.y - radius, c.x + radius, c.y + radius};
  lv_draw_rect(layer, &d, &a);
}

void drawTriangle(lv_layer_t* layer, lv_point_t a, lv_point_t b, lv_point_t c, uint32_t color, lv_opa_t opa) {
  lv_draw_triangle_dsc_t d;
  lv_draw_triangle_dsc_init(&d);
  d.bg_color = col(color);
  d.bg_opa = opa;
  d.p[0].x = a.x;
  d.p[0].y = a.y;
  d.p[1].x = b.x;
  d.p[1].y = b.y;
  d.p[2].x = c.x;
  d.p[2].y = c.y;
  lv_draw_triangle(layer, &d);
}

// Distance sensor rays: from each sensor (port 0 = off, not drawn) out to the wall it should see.
// Bright = the wall is in the sensor's range, dim = too far for it to see.
const double RAY_MAX_MM = 2000;  // the V5 distance sensor sees about 2 m
const uint32_t C_RAY = 0x00E5FF;
const uint32_t C_RAY_OFF = 0x7A7A7A;

void drawDistanceRays(lv_layer_t* layer, const Mapper& m, const RoutePose& p) {
  double h = p.heading * DEG;
  for (int i = 0; i < distanceCorrection::SENSOR_COUNT; i++) {
    float forward, right, angle;
    if (!DistCorrection.sensorInfo(i, forward, right, angle)) continue;

    // where the sensor is, and which way it points
    double sx = p.x + forward * std::sin(h) + right * std::cos(h);
    double sy = p.y + forward * std::cos(h) - right * std::sin(h);
    double beam = (p.heading + angle) * DEG;
    double dx = std::sin(beam), dy = std::cos(beam);

    // distance along the beam to the first wall it hits
    double tx = dx > 1e-6 ? (FIELD_HALF - sx) / dx : dx < -1e-6 ? (-FIELD_HALF - sx) / dx : INFINITY;
    double ty = dy > 1e-6 ? (FIELD_HALF - sy) / dy : dy < -1e-6 ? (-FIELD_HALF - sy) / dy : INFINITY;
    double t = std::max(0.0, std::min(tx, ty));
    if (!std::isfinite(t)) continue;

    bool usable = t * 25.4 <= RAY_MAX_MM;  // close enough for the sensor to see the wall
    uint32_t color = usable ? C_RAY : C_RAY_OFF;

    lv_point_t from = m.pt(sx, sy);
    lv_point_t to = m.pt(sx + dx * t, sy + dy * t);
    drawLine(layer, from, to, color, 1, usable ? LV_OPA_COVER : LV_OPA_60);
    drawDot(layer, from, 2, color);
    drawDot(layer, to, 2, color);
  }
}

void drawRobot(lv_layer_t* layer, const Mapper& m, const RoutePose& p, uint32_t color, bool filled) {
  if (filled) drawDistanceRays(layer, m, p);

  double h = p.heading * DEG;
  double fx = std::sin(h), fy = std::cos(h);   // forward
  double rx = std::cos(h), ry = -std::sin(h);  // right
  double l = route::ROBOT_LENGTH / 2.0, w = route::ROBOT_WIDTH / 2.0;
  lv_point_t corners[4] = {
      m.pt(p.x + fx * l - rx * w, p.y + fy * l - ry * w),  // front left
      m.pt(p.x + fx * l + rx * w, p.y + fy * l + ry * w),  // front right
      m.pt(p.x - fx * l + rx * w, p.y - fy * l + ry * w),  // back right
      m.pt(p.x - fx * l - rx * w, p.y - fy * l - ry * w),  // back left
  };
  if (filled) {
    drawTriangle(layer, corners[0], corners[1], corners[2], color, LV_OPA_50);
    drawTriangle(layer, corners[0], corners[2], corners[3], color, LV_OPA_50);
  }
  for (int i = 0; i < 4; i++) drawLine(layer, corners[i], corners[(i + 1) % 4], color, filled ? 2 : 1);
  if (filled) {
    drawLine(layer, corners[0], corners[1], 0xFFFFFF, 3);                      // front edge
    drawLine(layer, m.pt(p.x, p.y), m.pt(p.x + fx * l, p.y + fy * l), 0xFFFFFF, 2);  // heading line
  }
}

// Works out the route in pixels, keeping only points at least 3 pixels apart
void cachePath(FieldView& v, double scale) {
  v.pathPoints.clear();
  v.pathSample.clear();
  v.cachedVersion = planVersion;
  if (v.plan == nullptr || v.plan->samples.empty()) return;
  const std::vector<RouteSample>& s = v.plan->samples;
  Mapper local{0, 0, scale};
  int last = (int)s.size() - 1;
  for (int i = 0; i <= last; i++) {
    lv_point_t p = local.pt(s[i].x, s[i].y);
    if (i > 0 && i < last) {
      const lv_point_t& prev = v.pathPoints.back();
      if (std::abs(p.x - prev.x) + std::abs(p.y - prev.y) < 3) continue;
    }
    v.pathPoints.push_back(p);
    v.pathSample.push_back(i);
  }
}

// Draws the cached route up to sample `upTo` (or all of it), then on to the exact spot `endAt` if given
void drawPath(lv_layer_t* layer, const FieldView& v, const lv_area_t& area, int upTo, uint32_t color, int width, const lv_point_t* endAt,
              lv_opa_t opa = LV_OPA_COVER) {
  if (v.pathPoints.empty()) return;
  lv_point_t last = {v.pathPoints[0].x + area.x1, v.pathPoints[0].y + area.y1};
  for (size_t k = 1; k < v.pathPoints.size() && v.pathSample[k] <= upTo; k++) {
    lv_point_t p = {v.pathPoints[k].x + area.x1, v.pathPoints[k].y + area.y1};
    drawLine(layer, last, p, color, width, opa);
    last = p;
  }
  if (endAt != nullptr) drawLine(layer, last, *endAt, color, width, opa);
}

void fieldDrawEvent(lv_event_t* e) {
  FieldView* v = (FieldView*)lv_event_get_user_data(e);
  lv_layer_t* layer = lv_event_get_layer(e);
  lv_area_t area;
  lv_obj_get_coords(v->obj, &area);
  int size = std::min(lv_area_get_width(&area), lv_area_get_height(&area));
  Mapper m{area.x1, area.y1, (size - 1) / (2.0 * FIELD_HALF)};
  lv_area_t fieldArea = {area.x1, area.y1, area.x1 + size - 1, area.y1 + size - 1};

  // the field picture, or plain tiles if it's turned off (or this size isn't available)
  const uint32_t* pixels = nullptr;
#if LV_COLOR_DEPTH == 32  // the picture's pixels are stored the way 32-bit LVGL colors are laid out
  if (FIELD_PICTURE) pixels = fieldImagePixels(size);
#endif
  if (pixels != nullptr) {
    v->picture.header.magic = LV_IMAGE_HEADER_MAGIC;
    v->picture.header.cf = LV_COLOR_FORMAT_XRGB8888;
    v->picture.header.flags = 0;
    v->picture.header.w = size;
    v->picture.header.h = size;
    v->picture.header.stride = size * sizeof(uint32_t);
    v->picture.data_size = (uint32_t)size * size * sizeof(uint32_t);
    v->picture.data = (const uint8_t*)pixels;
    lv_draw_image_dsc_t d;
    lv_draw_image_dsc_init(&d);
    d.src = &v->picture;
    lv_draw_image(layer, &d, &fieldArea);
  } else {
    lv_draw_rect_dsc_t floor;
    lv_draw_rect_dsc_init(&floor);
    floor.bg_color = col(C_FIELD);
    floor.bg_opa = LV_OPA_COVER;
    lv_draw_rect(layer, &floor, &fieldArea);

    // tile seams (6 x 6 tiles)
    for (int i = 1; i < 6; i++) {
      double t = -FIELD_HALF + i * (2.0 * FIELD_HALF / 6.0);
      drawLine(layer, m.pt(t, -FIELD_HALF), m.pt(t, FIELD_HALF), C_TILE_LINE, 1);
      drawLine(layer, m.pt(-FIELD_HALF, t), m.pt(FIELD_HALF, t), C_TILE_LINE, 1);
    }
  }

  for (const FieldMarker& f : FIELD_MARKERS)
    drawDot(layer, m.pt(f.x, f.y), std::max(2, (int)std::lround(f.size * m.scale / 2.0)), f.color);

  // walls
  lv_draw_rect_dsc_t walls;
  lv_draw_rect_dsc_init(&walls);
  walls.bg_opa = LV_OPA_TRANSP;
  walls.border_color = col(C_WALL);
  walls.border_width = 2;
  walls.border_opa = LV_OPA_COVER;
  lv_draw_rect(layer, &walls, &fieldArea);

  if (v->showStart) drawRobot(layer, m, v->start, C_START, false);

  if (v->plan != nullptr && !v->plan->samples.empty()) {
    if (v->cachedVersion != planVersion) cachePath(*v, m.scale);
    int last = (int)v->plan->samples.size() - 1;
    if (v->progress < 0) {
      drawPath(layer, *v, area, last, C_ACCENT, 2, nullptr);
    } else {
      drawPath(layer, *v, area, last, C_ACCENT, 2, nullptr, LV_OPA_50);  // still to drive: see-through
      lv_point_t robotAt = m.pt(v->robot.x, v->robot.y);
      drawPath(layer, *v, area, std::min(v->progress, last), C_ACCENT, 3, v->showRobot ? &robotAt : nullptr);
    }
    // the highlighted step: brighter, with an outline of the robot where it ends
    int hl = v->highlightStep;
    const std::vector<RouteSample>& s = v->plan->samples;
    if (hl >= 0 && hl < (int)v->plan->stepEnd.size()) {
      for (size_t k = 1; k < v->pathPoints.size(); k++) {
        if (s[v->pathSample[k]].step != hl) continue;
        lv_point_t a = {v->pathPoints[k - 1].x + area.x1, v->pathPoints[k - 1].y + area.y1};
        lv_point_t b = {v->pathPoints[k].x + area.x1, v->pathPoints[k].y + area.y1};
        drawLine(layer, a, b, 0xFFFFFF, 4);
      }
      const RouteSample& e = s[std::clamp((int)std::lround(v->plan->stepEnd[hl] / ROUTE_SAMPLE_TIME), 0, last)];
      drawRobot(layer, m, {e.x, e.y, e.heading}, 0xFFFFFF, false);
    }
    for (const RouteMarker& mk : v->plan->markers) {
      bool passed = v->progress < 0 || v->progressTime >= mk.time;
      lv_point_t at = m.pt(mk.x, mk.y);
      drawDot(layer, at, 4, C_BG);  // dark ring so it stands out on the field picture
      drawDot(layer, at, 3, C_MARK, passed ? LV_OPA_COVER : LV_OPA_40);
    }
  }

  if (v->showRobot) drawRobot(layer, m, v->robot, C_ACCENT, true);
}

lv_obj_t* makeField(lv_obj_t* parent, FieldView& view, int x, int y, int size) {
  lv_obj_t* f = lv_obj_create(parent);
  lv_obj_remove_style_all(f);
  lv_obj_remove_flag(f, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
  lv_obj_set_pos(f, x, y);
  lv_obj_set_size(f, size, size);
  view.obj = f;
  lv_obj_add_event_cb(f, fieldDrawEvent, LV_EVENT_DRAW_MAIN, &view);
  return f;
}

// ---------------------------------------------------------------------
// Screen state
// ---------------------------------------------------------------------
bool built = false;
Page page = Page::SELECTOR;
bool compConnected = false;

RoutePlan plan;            // the picked auton's simulated route
int planFor = -1;          // which auton `plan` belongs to
bool planEdited = false;   // true = `plan` is of the brain edits (preview), false = of the code (sensors)

// The sensor screen shows the route in the code (what a match runs). The preview shows the brain edits, if any
void makePlan(bool edited) {
  edited = edited && hasEdits(picked);
  if (planFor == picked && planEdited == edited) return;
  plan = RoutePlan();
  if (picked >= 0 && picked < (int)autons().size()) {
    const AutonRoute& r = edited ? edits()[picked].route : autons()[picked].route;
    if (!r.steps.empty()) plan = routeSimulate(r);
  }
  planFor = picked;
  planEdited = edited;
  planVersion++;
}

void planChanged() { planFor = -1; }

// ---------------------------------------------------------------------
// 1. Auton selector
// ---------------------------------------------------------------------
lv_obj_t* selScreen = nullptr;
lv_obj_t* selMode = nullptr;
lv_obj_t* selFooter = nullptr;
std::vector<lv_obj_t*> selButtons;
std::vector<lv_obj_t*> selChecks;
std::vector<lv_obj_t*> selEdited;

void selectorRefresh() {
  bool anyEdits = false;
  for (size_t i = 0; i < selButtons.size(); i++) {
    if ((int)i == picked) {
      lv_obj_add_state(selButtons[i], LV_STATE_CHECKED);
      lv_obj_remove_flag(selChecks[i], LV_OBJ_FLAG_HIDDEN);
    } else {
      lv_obj_remove_state(selButtons[i], LV_STATE_CHECKED);
      lv_obj_add_flag(selChecks[i], LV_OBJ_FLAG_HIDDEN);
    }
    if (hasEdits((int)i)) {
      lv_obj_remove_flag(selEdited[i], LV_OBJ_FLAG_HIDDEN);
      anyEdits = true;
    } else {
      lv_obj_add_flag(selEdited[i], LV_OBJ_FLAG_HIDDEN);
    }
  }
  if (compConnected)
    setText(selMode, C_ACCENT, "COMP SWITCH  next: sensors");
  else
    setText(selMode, C_WARN, "NO COMP SWITCH  next: route preview");
  if (autons().empty())
    setText(selFooter, C_TEXT, "No autons yet. Add them in autonomousRoutines.hpp");
  else if (anyEdits)
    setText(selFooter, C_WARN, LV_SYMBOL_EDIT " = edited on the brain. Matches run the code. Picked: " + titleOf(picked));
  else
    setText(selFooter, C_TEXT, "Tap an auton to pick it.   Picked now: " + titleOf(picked));
}

void onAutonTapped(lv_event_t* e) {
  int i = (int)(intptr_t)lv_event_get_user_data(e);
  if (i < 0 || i >= (int)autons().size()) return;
  picked = i;  // autonomous() runs this one
  savePick(autons()[i].name);
  if (pros::competition::is_connected())
    showSensors();
  else
    showPreview();
}

void showInfo();  // the Robot info screen, further down
void onInfoTapped(lv_event_t*) { showInfo(); }

void buildSelector() {
  selScreen = makeScreen();
  lv_obj_t* title = makeLabel(selScreen, 10, 7, 0, &stText20, "");
  setText(title, C_ACCENT, TEAM);

  selMode = makeLabel(selScreen, 230, 11, 240, &stText12, "");
  lv_obj_set_style_text_align(selMode, LV_TEXT_ALIGN_RIGHT, 0);

  // the auton buttons: 2 across, scrolls if there are more than 6
  lv_obj_t* list = lv_obj_create(selScreen);
  lv_obj_remove_style_all(list);
  lv_obj_set_pos(list, 6, 36);
  lv_obj_set_size(list, 468, 166);
  lv_obj_set_flex_flow(list, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_style_pad_row(list, 6, 0);
  lv_obj_set_style_pad_column(list, 6, 0);
  lv_obj_set_scroll_dir(list, LV_DIR_VER);

  for (size_t i = 0; i < autons().size(); i++) {
    std::string name, desc;
    splitName(autons()[i].name, name, desc);

    lv_obj_t* b = lv_button_create(list);
    lv_obj_add_style(b, &stBtn, 0);
    lv_obj_add_style(b, &stBtnPressed, LV_STATE_PRESSED);
    lv_obj_add_style(b, &stBtnPicked, LV_STATE_CHECKED);
    lv_obj_set_size(b, 231, 52);
    lv_obj_add_event_cb(b, onAutonTapped, LV_EVENT_CLICKED, (void*)(intptr_t)i);

    makeLabel(b, 4, desc.empty() ? 9 : 0, 195, &stText16, name.c_str());
    if (!desc.empty()) makeLabel(b, 4, 21, 195, &stMuted12, desc.c_str());

    // check mark, only shown on the picked auton (see selectorRefresh)
    lv_obj_t* check = lv_label_create(b);
    lv_obj_add_style(check, &stAccent16, 0);
    lv_label_set_text(check, LV_SYMBOL_OK);
    lv_obj_align(check, LV_ALIGN_RIGHT_MID, 0, 0);
    lv_obj_add_flag(check, LV_OBJ_FLAG_HIDDEN);

    // pencil, only shown on autons edited on the brain
    lv_obj_t* edited = lv_label_create(b);
    lv_obj_add_style(edited, &stText12, 0);
    lv_obj_set_style_text_color(edited, col(C_WARN), 0);
    lv_label_set_text(edited, LV_SYMBOL_EDIT);
    lv_obj_align(edited, LV_ALIGN_TOP_RIGHT, 0, -4);
    lv_obj_add_flag(edited, LV_OBJ_FLAG_HIDDEN);

    selButtons.push_back(b);
    selChecks.push_back(check);
    selEdited.push_back(edited);
  }

  selFooter = makeLabel(selScreen, 10, 216, 340, &stText14, "");

  // live odom, field position, cascade and motor temps (works with or without a competition switch)
  makeButton(selScreen, 356, 206, 118, 30, LV_SYMBOL_GPS " Robot info", onInfoTapped);
}

void showSelector() {
  page = Page::SELECTOR;
  selectorRefresh();
  lv_screen_load(selScreen);
}

// ---------------------------------------------------------------------
// 2a. Sensor screen (competition switch plugged in)
// ---------------------------------------------------------------------
lv_obj_t* senScreen = nullptr;
lv_obj_t *senName, *senTop, *senOdom, *senImu, *senMech, *senDist, *senMotors, *senDevices, *senStatus;
FieldView senMap;
uint32_t senLastUpdate = 0, senLastDeviceCheck = 0, senStatusUntil = 0;
std::string senMissing;  // unplugged devices, from the last check
int senMissingCount = 0;

// "Reset sensors" runs in its own task (calibrating takes a few seconds), and tells the screen when it's done
std::atomic<bool> resetRunning{false};
std::atomic<bool> resetDone{false};

struct ExpectedDevice {
  int port;
  pros::DeviceType type;
  std::string name;
};
std::vector<ExpectedDevice> expectedDevices;

int portOf(char port) { return std::abs((int)(int8_t)port); }

// Every device the code uses, read from the real objects so the ports always match main.cpp
void listExpectedDevices() {
  expectedDevices.clear();
  for (int8_t p : leftMotors.get_port_all()) expectedDevices.push_back({std::abs(p), pros::DeviceType::motor, "Drive L"});
  for (int8_t p : rightMotors.get_port_all()) expectedDevices.push_back({std::abs(p), pros::DeviceType::motor, "Drive R"});
  expectedDevices.push_back({portOf(c_LeftMotorPort), pros::DeviceType::motor, "Cascade L"});
  expectedDevices.push_back({portOf(c_RightMotorPort), pros::DeviceType::motor, "Cascade R"});
  expectedDevices.push_back({portOf(c_LeftMotor2Port), pros::DeviceType::motor, "Cascade L2"});
  expectedDevices.push_back({portOf(c_RightMotor2Port), pros::DeviceType::motor, "Cascade R2"});
  expectedDevices.push_back({(int)Cascade.rotationSensor.get_port(), pros::DeviceType::rotation, "Cascade sensor"});
  // the claw is pneumatic on a 3-wire port, and the brain can't tell if a solenoid is plugged in, so it isn't checked
  expectedDevices.push_back({(int)verticalEnc.get_port(), pros::DeviceType::rotation, "Tracking wheel"});
  expectedDevices.push_back({(int)imu.get_port(), pros::DeviceType::imu, "IMU"});
}

void checkDevices() {
  senMissing.clear();
  senMissingCount = 0;
  for (const ExpectedDevice& d : expectedDevices) {
    bool badPort = d.port < 1 || d.port > 21;
    if (badPort || pros::Device::get_plugged_type(d.port) != d.type) {
      if (senMissingCount > 0) senMissing += ", ";
      senMissing += "P" + std::to_string(d.port) + " " + d.name + (badPort ? " (bad port)" : "");
      senMissingCount++;
    }
  }
}

// A motor temperature. Hot ones get a "!", and `worst` turns warn or bad for the whole label
std::string tempText(double c, uint32_t& worst) {
  if (!std::isfinite(c)) {
    worst = C_BAD;
    return "--";
  }
  std::string t = fmtNum("%.0f", c);
  if (c >= HOT_MOTOR) {
    worst = C_BAD;
    return t + "!";
  }
  if (c >= HOT_MOTOR - 10) {
    if (worst != C_BAD) worst = C_WARN;
    return t + "!";
  }
  return t;
}

double hottest(const pros::MotorGroup& motors) {
  std::vector<double> temps = motors.get_temperature_all();
  double hot = -1000;
  for (double t : temps) {
    if (!std::isfinite(t)) return t;  // unplugged motor
    hot = std::max(hot, t);
  }
  return temps.empty() ? NAN : hot;
}

double motorTemp(char port) { return pros::c::motor_get_temperature((int8_t)portOf(port)); }

const char* distanceName(int port) {
  for (const PortName& p : DISTANCE_NAMES)
    if (p.port == port) return p.name;
  return nullptr;
}

// Set by autonShowInfo() for a controller run: the field spot uses this route's start instead of the picked auton's.
// infoRouteSet with a null infoRoute = no route, show odom as field inches straight.
std::atomic<bool> infoRouteSet{false};
std::atomic<const AutonRoute*> infoRoute{nullptr};
std::atomic<bool> infoRequested{false};  // autonShowInfo() was called, uiTick switches screens

// Where odom thinks the robot is, on the field (uses the picked auton's start spot)
RoutePose livePose() {
  lemlib::Pose pose = chassis.getPose();
  if (infoRouteSet) {
    const AutonRoute* r = infoRoute;
    if (r == nullptr) return {pose.x, pose.y, pose.theta};
    return routeOdomToField(*r, pose.x, pose.y, pose.theta);
  }
  if (autons().empty()) return {pose.x, pose.y, pose.theta};
  return routeOdomToField(autons()[picked].route, pose.x, pose.y, pose.theta);
}

void flashStatus(const std::string& text, uint32_t color) {
  setText(senStatus, color, text);
  senStatusUntil = pros::millis() + 2000;
}

void sensorsUpdate() {
  uint32_t now = pros::millis();
  if (now - senLastDeviceCheck >= DEVICE_MS || senLastDeviceCheck == 0) {
    senLastDeviceCheck = now;
    checkDevices();
  }

  // top right: battery and device check
  double battery = pros::battery::get_capacity();
  std::string top = std::isfinite(battery) ? "Battery " + fmtNum("%.0f%%", battery) : "Battery --";
  top += "   " + (senMissingCount == 0 ? std::string("All devices OK") : std::to_string(senMissingCount) + " unplugged");
  setText(senTop, senMissingCount == 0 ? C_GOOD : C_BAD, top);
  if (senMissingCount > 0)
    setText(senDevices, C_BAD, "Unplugged: " + senMissing);
  else if (hasEdits(picked))
    setText(senDevices, C_WARN, LV_SYMBOL_EDIT " Brain edits NOT in code. A match runs the code");
  else
    setText(senDevices, "");

  // odom
  lemlib::Pose pose = chassis.getPose();
  setText(senOdom, "X: " + num("%.1f", pose.x) + "\nY: " + num("%.1f", pose.y) + "\nAngle: " + num("%.1f", pose.theta) + "\xC2\xB0");

  // IMU
  std::string imuText;
  uint32_t imuColor = C_TEXT;
  if (pros::Device::get_plugged_type(imu.get_port()) != pros::DeviceType::imu) {
    imuText = "IMU not found\nCheck port " + std::to_string(imu.get_port());
    imuColor = C_BAD;
  } else {
    imuText = "Heading: " + num("%.1f", imu.get_heading()) + "\xC2\xB0\n";
    imuText += "Pitch " + num("%.1f", imu.get_pitch()) + "  Roll " + num("%.1f", imu.get_roll()) + "\n";
    if (imu.is_calibrating()) {
      imuText += "Calibrating...";
      imuColor = C_WARN;
    } else if (std::isfinite(imu.get_rotation())) {
      imuText += "Calibrated";
    } else {
      imuText += "Not calibrated";
      imuColor = C_BAD;
    }
  }
  setText(senImu, imuColor, imuText);

  // cascade and tracking wheel
  setText(senMech, "Cascade " + num("%.0f", Cascade.rotationSensor.get_position() / 100.0) + "\xC2\xB0  Wheel " +
                       num("%.1f", vertical.getDistanceTraveled()) + "\"");

  // every distance sensor that's plugged in
  std::string dist;
  int found = 0;
  for (int port = 1; port <= 21; port++) {
    if (pros::Device::get_plugged_type(port) != pros::DeviceType::distance) continue;
    if (found >= 5) {
      dist += "\n(more not shown)";
      break;
    }
    const char* name = distanceName(port);
    std::string label = name != nullptr ? std::string(name) + " (" + std::to_string(port) + ")" : "Port " + std::to_string(port);
    int32_t mm = pros::c::distance_get(port);
    std::string value = (mm == PROS_ERR || mm >= 9999 || mm < 0) ? "--" : fmtNum("%.1f", mm / 25.4);
    if (found > 0) dist += "\n";
    dist += label + ":  " + value;
    found++;
  }
  if (found == 0)
    setText(senDist, C_MUTED, "None plugged in");
  else
    setText(senDist, C_TEXT, dist);

  // motor temperatures
  uint32_t tempColor = C_TEXT;
  std::string temps = "Drive L " + tempText(hottest(leftMotors), tempColor) + "  R " + tempText(hottest(rightMotors), tempColor);
  temps += "\nCascade " + tempText(motorTemp(c_LeftMotorPort), tempColor) + " / " + tempText(motorTemp(c_RightMotorPort), tempColor);
  temps += "\nCascade 2 " + tempText(motorTemp(c_LeftMotor2Port), tempColor) + " / " + tempText(motorTemp(c_RightMotor2Port), tempColor);
  temps += std::string("\nClaw (") + Claw.getPort() + "): " + (Claw.isExtended() ? "extended" : "retracted");
  setText(senMotors, tempColor, temps);

  // the field map: odom's position plus the picked auton's route
  senMap.robot = livePose();
  senMap.showRobot = std::isfinite(senMap.robot.x) && std::isfinite(senMap.robot.y) && std::isfinite(senMap.robot.heading);
  senMap.plan = plan.samples.size() > 1 ? &plan : nullptr;
  lv_obj_invalidate(senMap.obj);

  if (resetSensorsDone()) flashStatus(LV_SYMBOL_OK " Sensors reset", C_GOOD);
  if (senStatusUntil != 0 && now > senStatusUntil) {
    setText(senStatus, C_WARN, resetRunning ? "Calibrating..." : "");
    senStatusUntil = 0;
  }
}

void onSensorsBack(lv_event_t*) { showSelector(); }

bool resetSensorsAsync(RoutePose start) {
  if (resetRunning.exchange(true)) return false;  // already going
  pros::Task([start] {
    chassis.calibrate();
    chassis.setPose(start.x, start.y, start.heading);
    resetRunning = false;
    resetDone = true;
  });
  return true;
}

bool resetSensorsBusy() { return resetRunning; }

bool resetSensorsDone() { return resetDone.exchange(false); }

void onResetSensors(lv_event_t*) {
  if (pros::competition::is_autonomous() && !pros::competition::is_disabled()) {
    flashStatus("Not during auton", C_BAD);
    return;
  }
  // recalibrate the IMU and tracking wheel, then put odom where the picked auton starts
  RoutePose start = autons().empty() ? RoutePose() : routeOdomStart(autons()[picked].route);
  if (!resetSensorsAsync(start)) return;  // already going
  setText(senStatus, C_WARN, "Calibrating...");
  senStatusUntil = 0;
}

void buildSensors() {
  senScreen = makeScreen();
  senName = makeLabel(senScreen, 8, 6, 210, &stAccent16, "");
  senTop = makeLabel(senScreen, 222, 8, 250, &stText12, "");
  lv_obj_set_style_text_align(senTop, LV_TEXT_ALIGN_RIGHT, 0);

  // column 1: odom, IMU, cascade and tracking wheel
  makeLabel(senScreen, 8, 30, 150, &stMuted12, "ODOM (inches)");
  senOdom = makeLabel(senScreen, 8, 45, 150, &stText16, "", 3);
  makeLabel(senScreen, 8, 106, 150, &stMuted12, "IMU");
  senImu = makeLabel(senScreen, 8, 121, 150, &stText14, "", 3);
  senMech = makeLabel(senScreen, 8, 178, 155, &stText12, "");

  // column 2: distance sensors and motors
  makeLabel(senScreen, 166, 30, 156, &stMuted12, "DISTANCE (inches)");
  senDist = makeLabel(senScreen, 166, 45, 156, &stText14, "", 5);
  makeLabel(senScreen, 166, 130, 156, &stMuted12, "MOTOR TEMP (\xC2\xB0" "C)");
  senMotors = makeLabel(senScreen, 166, 145, 156, &stText14, "", 3);

  // column 3: field map and device warnings
  makeField(senScreen, senMap, 328, 30, 144);
  senDevices = makeLabel(senScreen, 328, 176, 146, &stText12, "", 2);

  // buttons
  makeButton(senScreen, 8, 204, 112, 32, LV_SYMBOL_LEFT " Autons", onSensorsBack);
  makeButton(senScreen, 128, 204, 168, 32, LV_SYMBOL_REFRESH " Reset sensors", onResetSensors);
  senStatus = makeLabel(senScreen, 304, 212, 172, &stText14, "");

  listExpectedDevices();
}

void showSensors() {
  page = Page::SENSORS;
  makePlan(false);
  setText(senName, std::string(TEAM) + "  " + titleOf(picked));
  senMap.showStart = hasRoute(picked);
  if (senMap.showStart) senMap.start = autons()[picked].route.start;
  senLastDeviceCheck = 0;
  sensorsUpdate();
  senLastUpdate = pros::millis();
  lv_screen_load(senScreen);
}

// ---------------------------------------------------------------------
// Robot info (the "Robot info" button on the selector)
// Odom, where that puts the robot on the field, the cascade, and every motor's temperature.
// ---------------------------------------------------------------------
lv_obj_t* infScreen = nullptr;
lv_obj_t *infAuton, *infOdom, *infField, *infCascade, *infStage, *infTemps, *infBattery, *infNote;
FieldView infMap;
uint32_t infLastUpdate = 0;

// Every motor in a group, in port order: "41 43!" (hot ones get a "!", like the sensor screen)
std::string groupTemps(const pros::MotorGroup& motors, uint32_t& worst) {
  std::string out;
  for (double t : motors.get_temperature_all()) {
    if (!out.empty()) out += " ";
    out += tempText(t, worst);
  }
  return out.empty() ? "--" : out;
}

void infoUpdate() {
  // odom, straight from LemLib
  lemlib::Pose pose = chassis.getPose();
  setText(infOdom, "X: " + num("%.1f", pose.x) + "\"\nY: " + num("%.1f", pose.y) + "\"\nHeading: " + num("%.1f", pose.theta) + "\xC2\xB0");

  // the same pose on the field (inches from the field's center, +y = top of the screen),
  // assuming the robot started where the picked auton starts
  RoutePose field = livePose();
  bool fieldOk = std::isfinite(field.x) && std::isfinite(field.y) && std::isfinite(field.heading);
  if (fieldOk)
    setText(infField, C_TEXT, "(" + fmtNum("%.1f", field.x) + ", " + fmtNum("%.1f", field.y) + ")\nFacing " + fmtNum("%.0f", field.heading) + "\xC2\xB0");
  else
    setText(infField, C_BAD, "--\nOdom isn't ready");

  // cascade, in degrees of the rotation sensor (the same units as heights[] in subsystems/cascade.hpp)
  float deg = Cascade.getHeight();
  setText(infCascade, num("%.1f", deg) + "\xC2\xB0");
  int closest = -1;
  for (int s = 0; s < Cascade.stageCount(); s++)
    if (closest < 0 || std::fabs(Cascade.getStageHeight(s) - deg) < std::fabs(Cascade.getStageHeight(closest) - deg)) closest = s;
  std::string stage = "Raw " + std::to_string((int)Cascade.rotationSensor.get_position()) + " cdeg";
  if (closest >= 0 && std::isfinite(deg))
    stage = "Near stage " + std::to_string(closest) + " (" + fmtNum("%.0f", Cascade.getStageHeight(closest)) + "\xC2\xB0)\n" + stage;
  if (Cascade.atBottom()) stage += "  bottom";
  setText(infStage, stage);

  // every motor's temperature
  uint32_t tempColor = C_TEXT;
  std::string temps = "Drive L  " + groupTemps(leftMotors, tempColor);
  temps += "\nDrive R  " + groupTemps(rightMotors, tempColor);
  temps += "\nCascade  " + tempText(motorTemp(c_LeftMotorPort), tempColor) + " " + tempText(motorTemp(c_RightMotorPort), tempColor);
  temps += "\nCascade2 " + tempText(motorTemp(c_LeftMotor2Port), tempColor) + " " + tempText(motorTemp(c_RightMotor2Port), tempColor);
  setText(infTemps, tempColor, temps);

  double battery = pros::battery::get_capacity();
  setText(infBattery, std::isfinite(battery) ? "Battery " + fmtNum("%.0f%%", battery) : "Battery --");

  infMap.robot = field;
  infMap.showRobot = fieldOk;
  lv_obj_invalidate(infMap.obj);
}

void onInfoBack(lv_event_t*) { showSelector(); }

void buildInfo() {
  infScreen = makeScreen();
  makeLabel(infScreen, 8, 6, 150, &stAccent16, "Robot info");
  infAuton = makeLabel(infScreen, 160, 8, 312, &stText12, "");
  lv_obj_set_style_text_align(infAuton, LV_TEXT_ALIGN_RIGHT, 0);

  // column 1: odom and field position
  makeLabel(infScreen, 8, 30, 150, &stMuted12, "ODOM (inches)");
  infOdom = makeLabel(infScreen, 8, 45, 150, &stText16, "", 3);
  makeLabel(infScreen, 8, 116, 150, &stMuted12, "ON THE FIELD (inches)");
  infField = makeLabel(infScreen, 8, 131, 150, &stText16, "", 2);

  // column 2: cascade and motor temps
  makeLabel(infScreen, 166, 30, 156, &stMuted12, "CASCADE (sensor deg)");
  infCascade = makeLabel(infScreen, 166, 45, 156, &stText20, "");
  infStage = makeLabel(infScreen, 166, 72, 156, &stText12, "", 2);
  makeLabel(infScreen, 166, 116, 156, &stMuted12, "MOTOR TEMP (\xC2\xB0" "C)");
  infTemps = makeLabel(infScreen, 166, 131, 156, &stText14, "", 3);

  // column 3: the robot on the field
  makeField(infScreen, infMap, 328, 30, 144);
  infBattery = makeLabel(infScreen, 328, 180, 144, &stText12, "");

  makeButton(infScreen, 8, 204, 112, 32, LV_SYMBOL_LEFT " Autons", onInfoBack);
  infNote = makeLabel(infScreen, 128, 206, 344, &stMuted12, "", 2);
}

void showInfo() {
  page = Page::INFO;
  infMap.plan = nullptr;
  if (infoRouteSet) {
    // controller run (Timed Run / skills): the alternate auton is running, not the picked one
    const AutonRoute* r = infoRoute;
    setText(infAuton, "Controller run: alternate auton");
    setText(infNote, r ? "Field spot assumes the robot started where the alternate auton starts"
                       : "No route for the alternate auton: field spot is raw odom");
    infMap.showStart = r != nullptr && !r->steps.empty();
    if (infMap.showStart) infMap.start = r->start;
  } else {
    setText(infAuton, "Picked: " + titleOf(picked));
    setText(infNote, "Field spot assumes the robot started where " + titleOf(picked) + " starts");
    infMap.showStart = hasRoute(picked);
    if (infMap.showStart) infMap.start = autons()[picked].route.start;
  }
  infoUpdate();
  infLastUpdate = pros::millis();
  lv_screen_load(infScreen);
}

// ---------------------------------------------------------------------
// 2b. Route preview (no competition switch)
// ---------------------------------------------------------------------
lv_obj_t* preScreen = nullptr;
lv_obj_t *preName, *preStart, *preStepNum, *preStep, *preAction, *preTime, *preBar, *preNote, *prePlay;
FieldView preField;
float animTime = 0;
float lastDrawn = -1;
bool playing = true;
uint32_t lastFrame = 0;

// The preview shows the brain edits, if there are any
bool previewHasRoute() { return picked >= 0 && picked < (int)autons().size() && !routeFor(picked).steps.empty(); }

void previewTexts() {
  if (!previewHasRoute()) {
    setText(preStart, "");
    setText(preStepNum, "");
    setText(preStep, "No route preview yet");
    setText(preAction, "");
    setText(preTime, "");
    lv_bar_set_value(preBar, 0, LV_ANIM_OFF);
    setText(preNote, C_TEXT, "Tap Edit to build one on the brain, or add one in autonomousRoutines.hpp.");
    return;
  }
  const AutonRoute& r = routeFor(picked);
  setText(preStart, "Start (" + fmtNum("%.1f", r.start.x) + ", " + fmtNum("%.1f", r.start.y) + ")  facing " + fmtNum("%.0f", r.start.heading) + "\xC2\xB0");

  std::string note;
  uint32_t color = C_GOOD;
  if (plan.duration > r.seconds) {
    note = "Takes " + fmtNum("%.1f", plan.duration) + " s, over the " + fmtNum("%.0f", r.seconds) + " s limit";
    color = C_BAD;
  } else {
    note = "Fits in " + fmtNum("%.0f", r.seconds) + " s (" + fmtNum("%.1f", r.seconds - plan.duration) + " s to spare)";
  }
  if (plan.timedOutSteps > 0) {
    note += "\n" + std::to_string(plan.timedOutSteps) + " motion(s) hit their timeout. Check them";
    if (color != C_BAD) color = C_WARN;
  }
  setText(preNote, color, note);
}

// The step to show at time t: the last one that's still running, or else the last one that started
int stepAt(float t) {
  int running = -1, started = 0;
  for (size_t i = 0; i < plan.stepStart.size(); i++) {
    if (plan.stepStart[i] > t) continue;
    started = (int)i;
    if (i < plan.stepEnd.size() && plan.stepEnd[i] > t) running = (int)i;
  }
  return running >= 0 ? running : started;
}

void previewFrame() {
  const std::vector<RouteSample>& s = plan.samples;
  if (s.empty() || !previewHasRoute()) return;
  float t = std::min(animTime, plan.duration);
  if (t == lastDrawn) return;
  lastDrawn = t;

  // robot position, blended between the two closest samples so it moves smoothly
  float exact = t / (float)ROUTE_SAMPLE_TIME;
  int i = std::min((int)exact, (int)s.size() - 1);
  float frac = i >= (int)s.size() - 1 ? 0.0f : exact - i;
  const RouteSample& a = s[i];
  const RouteSample& b = s[std::min(i + 1, (int)s.size() - 1)];
  preField.robot = {a.x + (b.x - a.x) * frac, a.y + (b.y - a.y) * frac, a.heading + (b.heading - a.heading) * frac};
  preField.progress = i;
  preField.progressTime = t;
  lv_obj_invalidate(preField.obj);

  const std::vector<RouteStep>& steps = routeFor(picked).steps;
  int step = std::clamp(stepAt(t), 0, (int)steps.size() - 1);
  setText(preStepNum, "STEP " + std::to_string(step + 1) + " OF " + std::to_string(steps.size()));
  setText(preStep, routeStepText(steps[step]));

  // the most recent delay or action, for a moment after it happens
  std::string action;
  for (const RouteMarker& mk : plan.markers) {
    if (mk.time > t) continue;
    bool inDelay = steps[step].type == RouteStep::DELAY && step < (int)plan.stepStart.size() && mk.time >= plan.stepStart[step];
    if (t - mk.time <= ACTION_SHOW || inDelay) action = mk.label;
  }
  setText(preAction, action.empty() ? "" : LV_SYMBOL_BELL " " + action);

  setText(preTime, fmtNum("%.1f", t) + " s  /  " + fmtNum("%.1f", plan.duration) + " s");
  lv_bar_set_value(preBar, plan.duration > 0 ? (int)(1000.0f * t / plan.duration) : 0, LV_ANIM_OFF);
}

void previewUpdate() {
  uint32_t now = pros::millis();
  uint32_t dt = now - lastFrame;
  lastFrame = now;
  if (dt > 200) dt = 40;  // first frame, or the screen was busy
  if (playing && plan.samples.size() > 1) {
    animTime += dt / 1000.0f;
    if (animTime > plan.duration + END_PAUSE) animTime = 0;  // start over
  }
  previewFrame();
}

void setPlayLabel() { lv_label_set_text(lv_obj_get_child(prePlay, 0), playing ? LV_SYMBOL_PAUSE : LV_SYMBOL_PLAY); }

void onPreviewBack(lv_event_t*) { showSelector(); }

void onPlayPause(lv_event_t*) {
  playing = !playing;
  if (playing && animTime >= plan.duration) animTime = 0;
  setPlayLabel();
}

void onRestart(lv_event_t*) {
  animTime = 0;
  playing = true;
  setPlayLabel();
  previewFrame();
}

void onEdit(lv_event_t*) {
  if (pros::competition::is_connected() || autons().empty()) return;  // no editing on a field
  editorShow(picked);
}

void buildPreview() {
  preScreen = makeScreen();
  makeField(preScreen, preField, 4, 4, 232);

  preName = makeLabel(preScreen, 244, 4, 230, &stText20, "");
  preStart = makeLabel(preScreen, 244, 30, 230, &stMuted12, "");
  preStepNum = makeLabel(preScreen, 244, 52, 230, &stMuted12, "");
  preStep = makeLabel(preScreen, 244, 67, 230, &stText16, "", 2);
  preAction = makeLabel(preScreen, 244, 112, 230, &stText14, "");
  lv_obj_set_style_text_color(preAction, col(C_MARK), 0);
  preTime = makeLabel(preScreen, 244, 136, 230, &stText14, "");

  preBar = lv_bar_create(preScreen);
  lv_obj_set_pos(preBar, 244, 158);
  lv_obj_set_size(preBar, 230, 8);
  lv_bar_set_range(preBar, 0, 1000);
  lv_obj_set_style_bg_color(preBar, col(C_CARD_HI), LV_PART_MAIN);
  lv_obj_set_style_bg_opa(preBar, LV_OPA_COVER, LV_PART_MAIN);  // the theme makes the track see-through
  lv_obj_set_style_bg_color(preBar, col(C_ACCENT), LV_PART_INDICATOR);

  preNote = makeLabel(preScreen, 244, 172, 230, &stText12, "", 2);

  makeButton(preScreen, 244, 204, 56, 32, LV_SYMBOL_LEFT, onPreviewBack);
  prePlay = makeButton(preScreen, 304, 204, 48, 32, LV_SYMBOL_PAUSE, onPlayPause);
  makeButton(preScreen, 356, 204, 48, 32, LV_SYMBOL_REFRESH, onRestart);
  makeButton(preScreen, 408, 204, 68, 32, LV_SYMBOL_EDIT " Edit", onEdit);
}

void showPreview() {
  page = Page::PREVIEW;
  makePlan(true);
  setText(preName, titleOf(picked) + (hasEdits(picked) ? "  " LV_SYMBOL_EDIT : ""));
  bool route = previewHasRoute();
  preField.plan = route ? &plan : nullptr;
  preField.showRobot = route;
  preField.showStart = route;
  if (route) {
    preField.start = routeFor(picked).start;
    preField.robot = preField.start;
  }
  preField.progress = route ? 0 : -1;
  animTime = 0;
  lastDrawn = -1;
  playing = true;
  lastFrame = pros::millis();
  setPlayLabel();
  previewTexts();
  previewFrame();
  lv_obj_invalidate(preField.obj);
  lv_screen_load(preScreen);
}

// ---------------------------------------------------------------------
// The one timer that runs the whole screen (in LVGL's own task)
// ---------------------------------------------------------------------
bool llemuWasOn = false;

void uiTick(lv_timer_t*) {
  // other code using pros::lcd has the screen right now: leave it alone
  if (pros::lcd::is_initialized()) {
    llemuWasOn = true;
    return;
  }

  if (!built) {
    initStyles();
    compConnected = pros::competition::is_connected();
    buildSelector();
    buildSensors();
    buildPreview();
    buildInfo();
    editorBuild();
    built = true;
    llemuWasOn = false;
    // a controller run can start the auton before the screen is built: go straight to Robot info
    if (infoRequested.exchange(false))
      showInfo();
    else
      showSelector();
    return;
  }

  // pros::lcd just gave the screen back. It turns the screen it was drawn on gray, so undo that
  if (llemuWasOn) {
    llemuWasOn = false;
    std::vector<lv_obj_t*> screens = editorScreens();
    screens.insert(screens.end(), {selScreen, senScreen, preScreen, infScreen});
    for (lv_obj_t* s : screens) {
      if (s == nullptr) continue;
      lv_obj_remove_local_style_prop(s, LV_STYLE_BG_COLOR, 0);
      lv_obj_invalidate(s);
    }
  }

  // autonShowInfo() was called (controller Timed Run / skills run): leave whatever screen is up for Robot info
  if (infoRequested.exchange(false)) {
    if (page == Page::EDITOR || page == Page::STEP) editorLeave();
    showInfo();
  }

  std::vector<lv_obj_t*> editor = editorScreens();  // {editor, block editor}
  lv_obj_t* current = page == Page::SELECTOR  ? selScreen
                      : page == Page::SENSORS ? senScreen
                      : page == Page::PREVIEW ? preScreen
                      : page == Page::INFO    ? infScreen
                      : page == Page::EDITOR  ? editor[0]
                                              : editor[1];
  if (lv_screen_active() != current) lv_screen_load(current);

  // competition switch plugged in or unplugged: swap to the screen that goes with it
  bool comp = pros::competition::is_connected();
  if (comp != compConnected) {
    compConnected = comp;
    if (page == Page::SENSORS && !comp)
      showPreview();
    else if (page == Page::PREVIEW && comp)
      showSensors();
    else if ((page == Page::EDITOR || page == Page::STEP) && comp) {
      editorLeave();  // no editing on a field
      showSensors();
    } else if (page == Page::SELECTOR)
      selectorRefresh();
  }

  if (page == Page::SENSORS && pros::millis() - senLastUpdate >= SENSOR_MS) {
    senLastUpdate = pros::millis();
    sensorsUpdate();
  } else if (page == Page::INFO && pros::millis() - infLastUpdate >= SENSOR_MS) {
    infLastUpdate = pros::millis();
    infoUpdate();
  } else if (page == Page::PREVIEW) {
    previewUpdate();
  } else if (page == Page::EDITOR || page == Page::STEP) {
    editorUpdate();
  }
}
}  // namespace ui

using namespace ui;

// ---------------------------------------------------------------------
// Public
// ---------------------------------------------------------------------
void autonsAdd(std::vector<AutonEntry> list) {
  for (const AutonEntry& a : list) autons().push_back(a);
}

void autonRunPicked() {
  // a test run from the editor can't still be driving when the real auton starts
  autonTestStop();
  for (int wait = 0; wait < 50 && autonTestRunning(); wait++) pros::delay(10);

  int i = picked;
  if (i < 0 || i >= (int)autons().size() || !autons()[i].run) return;
  autons()[i].run();
}

bool autonFromController() {
  // On a real field (or a match with a competition switch) the program has been running for a long time,
  // disabled, before autonomous starts. A controller Timed Run / skills run starts autonomous right after
  // initialize(). Field control is never treated as a controller run, so a brownout restart during a real
  // match still runs the picked auton.
  if (pros::competition::is_field_control()) return false;
  return pros::millis() < CONTROLLER_RUN_MS;
}

void autonShowInfo(const AutonRoute* route) {
  infoRoute = route;
  infoRouteSet = true;
  infoRequested = true;  // uiTick (LVGL's task) does the screen change
}

void autonScreenStart() {
  static bool started = false;
  if (started) return;
  started = true;

  // start on the auton that was picked last time (saved on the SD card)
  std::string saved = loadPick();
  picked = 0;
  for (size_t i = 0; i < autons().size(); i++)
    if (autons()[i].name == saved) picked = (int)i;

  // autons edited on the brain last time (saved on the SD card)
  for (size_t i = 0; i < autons().size(); i++) edits()[i].has = storeLoad(titleOf((int)i), edits()[i].route);

  lv_timer_create(uiTick, 40, nullptr);
}
