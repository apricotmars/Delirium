#pragma once
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

#include "AutonSelector/autonScreen.hpp"
#include "liblvgl/lvgl.h"

// =====================================================================
// Shared by the brain screen code: src/AutonSelector/autonScreen.cpp (selector, sensors, preview, and the
// definitions of everything here) and src/AutonSelector/autonEditor.cpp (the auton editor).
// You don't need any of this in autons.
// =====================================================================
namespace ui {
// ---------------------------------------------------------------------
// Colors
// ---------------------------------------------------------------------
inline constexpr uint32_t C_BG = 0x101418;
inline constexpr uint32_t C_CARD = 0x232A33;
inline constexpr uint32_t C_CARD_HI = 0x323B47;
inline constexpr uint32_t C_TEXT = 0xE8ECF1;
inline constexpr uint32_t C_MUTED = 0x8D98A5;
inline constexpr uint32_t C_ACCENT = 0x19C3A6;
inline constexpr uint32_t C_PICKED = 0x123A35;
inline constexpr uint32_t C_WARN = 0xF5A524;
inline constexpr uint32_t C_BAD = 0xF0514B;
inline constexpr uint32_t C_GOOD = 0x3DD68C;
inline constexpr uint32_t C_FIELD = 0x2A3038;
inline constexpr uint32_t C_TILE_LINE = 0x3D4550;
inline constexpr uint32_t C_WALL = 0xAEB8C4;
inline constexpr uint32_t C_MARK = 0xFF6AD5;  // delays and actions: pink, because the field is full of yellow, red, and blue pieces
inline constexpr uint32_t C_START = 0xB8C0CA;

lv_color_t col(uint32_t hex);

enum class Page { SELECTOR, SENSORS, PREVIEW, EDITOR, STEP, INFO };
extern Page page;

// ---------------------------------------------------------------------
// Autons, the saved pick, and edits made on the brain
// ---------------------------------------------------------------------
std::vector<AutonEntry>& autons();
extern std::atomic<int> picked;  // index into autons(). Set by the screen, read by autonomous()
std::string titleOf(int i);
void splitName(const std::string& name, std::string& title, std::string& desc);

struct EditState {
  bool has = false;  // edited on the brain (and not put back into the code yet, as far as the brain knows)
  AutonRoute route;
};
std::vector<EditState>& edits();  // one per auton
bool hasEdits(int i);
const AutonRoute& routeFor(int i);  // the brain edits if there are any, otherwise the route in the code
void planChanged();                 // a route changed: the preview and sensor screens work out their path again

// ---------------------------------------------------------------------
// Styles and little helpers
// ---------------------------------------------------------------------
extern lv_style_t stScreen, stBtn, stBtnPressed, stBtnPicked, stPanel;
extern lv_style_t stText12, stText14, stText16, stText20, stMuted12, stAccent16;

lv_obj_t* makeLabel(lv_obj_t* parent, int x, int y, int width, lv_style_t* style, const char* text, int lines = 1);
void setText(lv_obj_t* label, const std::string& text);
void setText(lv_obj_t* label, uint32_t color, const std::string& text);
// onClick can be nullptr. data is passed to it (lv_event_get_user_data)
lv_obj_t* makeButton(lv_obj_t* parent, int x, int y, int w, int h, const char* text, lv_event_cb_t onClick, void* data = nullptr);
lv_obj_t* makeScreen();
std::string fmtNum(const char* format, double value);

// ---------------------------------------------------------------------
// Field drawing
// ---------------------------------------------------------------------
struct FieldView {
  lv_obj_t* obj = nullptr;
  const RoutePlan* plan = nullptr;  // route to draw, or nullptr
  int progress = -1;                // sample the animation is on (-1 = draw the path all one color)
  float progressTime = 0;           // seconds into the animation
  bool showStart = false;
  RoutePose start;
  bool showRobot = false;
  RoutePose robot;
  int highlightStep = -1;  // step to draw brighter, with an outline of the robot where it ends (-1 = none)

  // The route in pixels (from the field's top-left corner), worked out once per route, not every frame
  int cachedVersion = -1;
  std::vector<lv_point_t> pathPoints;
  std::vector<int> pathSample;  // which sample each point came from

  lv_image_dsc_t picture = {};  // the field picture at this view's size
};

extern int planVersion;  // goes up every time a route plan changes, so the field views redo their pixel paths
lv_obj_t* makeField(lv_obj_t* parent, FieldView& view, int x, int y, int size);

// ---------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------
void showSelector();
void showSensors();
void showPreview();

// Recalibrates the IMU and tracking wheel in its own task, then puts odom at `start`. False if it's already going
bool resetSensorsAsync(RoutePose start);
bool resetSensorsBusy();
bool resetSensorsDone();  // true once after it finishes

// The auton editor (autonEditor.cpp)
void editorBuild();
void editorShow(int auton);
void editorUpdate();
void editorLeave();  // a competition switch got plugged in: stop any test run and save
std::vector<lv_obj_t*> editorScreens();
}  // namespace ui
