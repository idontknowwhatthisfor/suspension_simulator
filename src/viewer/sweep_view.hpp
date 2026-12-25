#pragma once

#include <optional>
#include <string>

#include "core/sweep.hpp"
#include "viewer/suspension_art.hpp"
#include "viewer/window.hpp"

namespace susp {

// What the sweep viewer is showing.
struct SweepViewState {
  SweepMode mode = SweepMode::Heave;
  double value = 0;  // m, wheel or rack travel
  bool playing = true;
  WheelStyle wheels = WheelStyle::Solid;
};

// Shows a suspension moving through its travel, with charts of its alignment.
// `position` (m) freezes it there at first; otherwise it starts moving. When
// given, `state` is kept up to date every frame.
void viewSweep(Assembly& assembly, const std::string& title, const SweepOptions& options,
               const WindowOptions& window, std::optional<double> position,
               SweepViewState* state = nullptr);

}  // namespace susp
