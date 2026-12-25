// Moves a suspension through its travel or steering range with the chassis
// held still, and measures the wheel alignment at each position.
#pragma once

#include <limits>
#include <string>
#include <vector>

#include "core/assembly.hpp"
#include "core/kinematics.hpp"

namespace susp {

inline constexpr double kNone = std::numeric_limits<double>::quiet_NaN();

struct WheelGeometry {
  double travel = 0;           // m, wheel centre above its design height (bump positive)
  double camber = 0;           // rad, negative = top leaning towards the car
  double toe = 0;              // rad, positive = toe-in
  double caster = kNone;       // rad, steering axis leaning back; none without steering
  double kingpin = kNone;      // rad, steering axis leaning towards the car
  double halfTrackChange = 0;  // m, contact point moving outwards
  double wheelbaseChange = 0;  // m, wheel centre moving forwards
  double springLength = kNone;  // m
  double motionRatio = kNone;   // spring shortening per unit of wheel travel
};

struct SweepRow {
  double input = 0;                   // m: wheel travel, or rack travel for Steer
  double rack = 0;                    // m
  std::vector<WheelGeometry> wheels;  // same order as Assembly::wheels
  double rollCenter = kNone;          // m above the ground
  std::vector<Pose> poses;
};

enum class SweepMode {
  Heave,   // all wheels move together
  Roll,    // right wheel moves opposite to the left
  Single,  // only the left wheel moves
  Steer,   // the rack moves, the wheels stay at a fixed height
};

struct SweepOptions {
  SweepMode mode = SweepMode::Heave;
  double from = -0.08, to = 0.08;  // m
  int points = 17;
  double rack = 0;                 // m, held during travel sweeps
  double travel = 0;               // m, held during steering sweeps
};

struct SweepResult {
  std::vector<SweepRow> rows;  // from smallest to largest input
  double maxError = 0;         // largest joint error at any row, m or rad
  // Set when the linkage locks before the end of the requested range.
  bool stoppedLow = false, stoppedHigh = false;
  double low = 0, high = 0;    // range actually reached, m
};

// `assembly` must have a fixed chassis. Its steering rack is left at zero.
SweepResult runSweep(Assembly& assembly, const SweepOptions& options);

// The geometry at the design position.
SweepRow measureDesign(Assembly& assembly);

}  // namespace susp
