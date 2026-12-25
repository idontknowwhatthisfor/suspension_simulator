#include "core/tire.hpp"

#include <algorithm>

namespace susp {

namespace {

// Below this speed a little extra damping stops the tread from ringing like a
// spring when the car comes to rest.
constexpr double kSlowSpeed = 3.0;    // m/s
constexpr double kSlowDamping = 0.02;  // s

double slowDamping(double rolling) { return kSlowDamping * (1 - smoothstep(rolling / kSlowSpeed)); }

// Slip in units where the two directions are equivalent and the curve starts
// with slope 1.
Eigen::Vector2d normalised(const TireSpec& tire, double mu, double x, double y) {
  return {x * tire.slipStiffness / mu, y * tire.corneringStiffness / mu};
}

// Slip after one step. Sliding stretches the tread, and rolling renews it, so
// the slip approaches sliding speed / rolling speed. A leaning wheel settles at
// a little side slip even when it does not slide, which is its camber thrust.
TireSlip rolledSlip(const TireSpec& tire, const TireSlip& slip, const TireInput& in) {
  const double share = in.timeStep / tire.relaxationLength;
  const double settle = 1 / (1 + share * in.rolling);
  const double fromLean = in.lean * tire.camberStiffness / tire.corneringStiffness;
  return {(slip.x - share * in.slideX) * settle,
          (slip.y - share * (in.slideY - in.rolling * fromLean)) * settle};
}

}  // namespace

double peakFriction(const TireSpec& tire, double load) {
  const double change = tire.loadSensitivity * (load - tire.nominalLoad) / tire.nominalLoad;
  return tire.friction * std::clamp(1 - change, 0.3, 1.0 + tire.loadSensitivity);
}

double squashForce(const WheelSpec& wheel, double depth, double* stiffness) {
  const double k = wheel.tire.stiffness, rim = 0.7 * wheel.sidewall();
  const double beyond = std::max(0.0, depth - rim);
  if (stiffness) *stiffness = beyond > 0 ? 9 * k : k;
  return k * depth + 8 * k * beyond;
}

TireGrip evaluateGrip(const TireSpec& tire, const TireSlip& slip, const TireInput& in) {
  TireGrip out;
  const double mu = std::max(1e-3, peakFriction(tire, in.load) * in.surface);
  const double sigma = tire.relaxationLength;
  const double settle = 1 / (1 + in.timeStep * in.rolling / sigma);
  const double damping = slowDamping(in.rolling) / sigma;
  const TireSlip coming = rolledSlip(tire, slip, in);
  const double x = coming.x - damping * in.slideX;
  const double y = coming.y - damping * in.slideY;

  const Eigen::Vector2d s = normalised(tire, mu, x, y);
  const double size = s.norm(), c = tire.shape;
  const double angle = c * std::atan(size / c);
  // Grip per unit of slip, and the slope of the curve along the slip.
  const double ratio = size > 1e-9 ? std::sin(angle) / size : 1.0;
  const double slope = std::cos(angle) / (1 + (size / c) * (size / c));
  const Eigen::Vector2d force = mu * in.load * ratio * s;
  out.x = force.x();
  out.y = force.y();

  // Past the peak the true slope is negative, which would push the solution
  // away from balance; zero is used there instead.
  const Eigen::Vector2d along = size > 1e-9 ? Eigen::Vector2d(s / size) : Eigen::Vector2d(1, 0);
  const Eigen::Matrix2d radial = along * along.transpose();
  const Eigen::Matrix2d perSlip =
      mu * in.load * (ratio * (Eigen::Matrix2d::Identity() - radial) + std::max(slope, 0.0) * radial);
  const double perSpeed = in.timeStep / sigma * settle + damping;
  out.perSlide = -perSlip * Eigen::Vector2d(tire.slipStiffness, tire.corneringStiffness).asDiagonal() *
                 (perSpeed / mu);
  return out;
}

TireSlip advanceSlip(const TireSpec& tire, const TireSlip& slip, const TireInput& in) {
  TireSlip next = rolledSlip(tire, slip, in);
  // A sliding tread cannot stretch without limit. It may reach the slip that
  // matches how fast it slides now, and always a little past its peak.
  const double mu = std::max(1e-3, peakFriction(tire, in.load) * in.surface);
  const double peak = tire.shape * std::tan(std::min(0.5 * kPi / tire.shape, 1.5));
  const double sliding =
      normalised(tire, mu, in.slideX, in.slideY).norm() / std::max(in.rolling, 1e-3);
  const double most = std::max(1.5 * peak, std::min(sliding, 60.0));
  const double size = normalised(tire, mu, next.x, next.y).norm();
  if (size > most) {
    next.x *= most / size;
    next.y *= most / size;
  }
  return next;
}

}  // namespace susp
