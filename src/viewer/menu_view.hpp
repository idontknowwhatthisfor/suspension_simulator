#pragma once

#include <string>

#include "viewer/run_view.hpp"
#include "viewer/window.hpp"

namespace susp {

// What the menu is showing.
struct MenuViewState {
  std::string vehicle, terrain, maneuver;  // names of starter files
  double speed = 0;     // m/s at the start
  std::string message;  // why the last pick could not be driven
  int starts = 0;       // how often Start was chosen
  RunViewState run;     // of the last drive
};

// Lets the user pick a car, an environment and a maneuver from the starter files,
// shows the drive in the same window and comes back for another. When given,
// `state` is kept up to date every frame.
void viewMenu(const WindowOptions& window, MenuViewState* state = nullptr);

}  // namespace susp
