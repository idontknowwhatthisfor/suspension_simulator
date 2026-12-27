#include "core/scenario.hpp"

#include <algorithm>
#include <limits>
#include <stdexcept>

namespace susp {

Scenario::Scenario(const SuspensionSpec& suspension, std::shared_ptr<const Terrain> terrain, Options options)
    : name_(suspension.name),
      build_([suspension] { return buildTestRig(suspension); }),
      terrain_(std::move(terrain)),
      options_(options) {
  plan();
}

Scenario::Scenario(const VehicleSpec& vehicle, ManeuverSpec maneuver, std::shared_ptr<const Terrain> terrain,
                   Options options)
    : name_(vehicle.name),
      build_([vehicle] { return buildVehicle(vehicle); }),
      terrain_(std::move(terrain)),
      vehicle_(vehicle),
      options_(options) {
  if (options_.speed > 0) {
    maneuver.speed = options_.speed;
    maneuver.speedPlan.reset();
  }
  maneuver.speed = std::min(maneuver.speed, vehicle.topSpeed);
  options_.speed = maneuver.speed;
  if (options_.duration <= 0) options_.duration = maneuver.duration;
  maneuver_ = std::move(maneuver);
  plan();
}

void Scenario::plan() {
  startX_ = terrain_ ? terrain_->spec().startX : 0;
  endX_ = terrain_ ? terrain_->spec().length - 1 : std::numeric_limits<double>::infinity();
  duration_ = options_.duration;
  if (duration_ > 0) return;
  duration_ = vehicle_ ? 10 : 5;
  // Vehicles slow down on hills and bumps, so allow for that.
  const double spare = vehicle_ ? 1.5 : 1;
  if (terrain_ && options_.speed > 0) {
    duration_ = std::min(120.0, spare * (endX_ - startX_) / options_.speed);
  }
}

std::unique_ptr<Run> Scenario::start() const {
  std::shared_ptr<const Ground> ground = terrain_;
  if (!ground) ground = std::make_shared<FlatGround>(0.9);
  auto simulation = std::make_unique<Simulation>(build_(), ground, options_.timeStep);
  simulation->placeAt(startX_, 0);
  const SimulationState placed = simulation->state();
  if (!simulation->settle().converged) {
    simulation->editState() = placed;
    if (!simulation->letDown()) {
      throw std::runtime_error("no resting position was found for '" + name_ +
                               "'; its springs may be too soft for the weight, or the ground too steep to stand on");
    }
  }
  if (onSettled) onSettled(*simulation);
  if (options_.drop != 0) {
    for (auto& p : simulation->editState().poses) p.p.z() += options_.drop;
  }
  // Parked, the tires keep what holds them in place.
  if (options_.speed > 0 || options_.drop != 0) simulation->setSpeed(options_.speed);
  auto driver = vehicle_ ? std::make_unique<Driver>(*vehicle_, *maneuver_) : nullptr;
  return std::make_unique<Run>(std::move(simulation), std::move(driver));
}

bool Scenario::rolledOver(const Simulation& s) {
  return s.state().poses[static_cast<size_t>(s.assembly().chassis)].R(2, 2) < 0.2;
}

bool Scenario::finished(const Simulation& s) const {
  return s.state().time >= duration_ - 0.5 * s.timeStep() ||
         s.state().poses[static_cast<size_t>(s.assembly().chassis)].p.x() >= endX_ || rolledOver(s);
}

}  // namespace susp
