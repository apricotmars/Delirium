#pragma once
#include <string>
#include <vector>

#include "AutonSelector/autonScreen.hpp"

// =====================================================================
// Used by the auton editor (src/AutonSelector/autonEditor.cpp). You don't need these in autons.
// Runner: src/AutonSelector/autonRunner.cpp. SD card: src/AutonSelector/autonStore.cpp.
// =====================================================================

// ---------------------------------------------------------------------
// Test runs (the editor's Run button)
// ---------------------------------------------------------------------
struct TestRunResult {
  bool stopped = false;  // stopped early (STOP, controller B, or a competition switch got plugged in)
  int stoppedAt = -1;    // the step it was on when it stopped
  float seconds = 0;
  RoutePose endPose;     // odom when it finished
};

// Starts driving the route in its own task. False if one is already running or a competition switch is plugged in
bool testRunStart(const AutonRoute& route);
// The step the test run is on, or -1
int testRunStep();
// True once after a test run ends, with how it went
bool testRunFinished(TestRunResult& result);

const std::vector<AutonAction>& autonActions();
const AutonAction* findAction(const std::string& name);

// ---------------------------------------------------------------------
// Brain edits on the SD card (one file per auton, named after its title)
// ---------------------------------------------------------------------
bool storeLoad(const std::string& title, AutonRoute& route);
bool storeSave(const std::string& title, const AutonRoute& route);
void storeDelete(const std::string& title);
// Prints the route as C++ (the auton function and its route) to the terminal and saves it to the SD card.
// Returns the file it saved, or "" if there's no SD card
std::string storeExport(const std::string& title, const AutonRoute& route);
