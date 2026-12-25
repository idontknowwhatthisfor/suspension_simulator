// How a tire turns sliding into grip.
//
// The grip curve is Pacejka's "magic formula" in its simplest form: force rises
// with slip, peaks, then falls a little. Drive, braking and cornering share one
// limit. The slip builds up over a short rolling distance instead of at once,
// so a tire at a standstill acts as a spring and can hold a car on a slope.
#pragma once

#include <Eigen/Dense>

#include "core/suspension_spec.hpp"

namespace susp {

// Slip felt by the tread: along the wheel (positive drives forwards) and
// across it (positive pushes to the left).
struct TireSlip {
  double x = 0, y = 0;
};

struct TireInput {
  double load = 0;     // N
  double surface = 1;  // grip of the ground
  double lean = 0;     // rad, wheel leaning to its left
  double rolling = 0;  // m/s, speed of the wheel along its heading, not negative
  double slideX = 0, slideY = 0;  // m/s, speed of the contact over the ground
  double timeStep = 0.001;        // s
};

struct TireGrip {
  double x = 0, y = 0;  // N
  Eigen::Matrix2d perSlide = Eigen::Matrix2d::Zero();  // change with slideX, slideY
};

// The grip over the coming step, given the slip at its start.
TireGrip evaluateGrip(const TireSpec& tire, const TireSlip& slip, const TireInput& in);

// The slip at the end of the step, given the sliding speed there.
TireSlip advanceSlip(const TireSpec& tire, const TireSlip& slip, const TireInput& in);

// Largest grip force per unit load at a given load, on a surface of grip 1:
// along the wheel (x) and across it (y).
Eigen::Vector2d peakFriction(const TireSpec& tire, double load);

// Vertical force of a tire squashed by `depth`, and its stiffness. Without a
// measured curve, the rim takes over beyond 70% of the sidewall, and the tire
// becomes far stiffer.
double squashForce(const WheelSpec& wheel, double depth, double* stiffness);

}  // namespace susp
