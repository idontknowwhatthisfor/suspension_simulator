#pragma once

#include <optional>

#include "core/scenario.hpp"
#include "viewer/suspension_art.hpp"
#include "viewer/window.hpp"

namespace susp {

// What the driving view is showing.
struct RunViewState {
  double time = 0;          // s simulated
  double playbackRate = 1;  // 1 is real time
  bool playing = true;
  bool finished = false;
  WheelStyle wheels = WheelStyle::Solid;
  bool manual = false;  // the user is driving
  int charts = 0;       // which set of charts is shown, or -1 for none
  DriverInput input;    // pedals and steering of a vehicle
};

// Runs a scenario live in a 3D window. `at` (s) sets the moment shown in a
// screenshot. When given, `state` is kept up to date every frame.
void viewRun(const Scenario& scenario, const WindowOptions& window, double at,
             RunViewState* state = nullptr);

// The same in a window that is already open, with a way back to the menu. False
// if the user closed the window instead.
bool viewRun(const Scenario& scenario, Window& window, RunViewState* state = nullptr);

}  // namespace susp
