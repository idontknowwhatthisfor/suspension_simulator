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
  startX_ = terrain_ ? terrain_->spec().startX : 0;
  endX_ = terrain_ ? terrain_->spec().length - 1 : std::numeric_limits<double>::infinity();
  duration_ = options.duration;
  if (duration_ <= 0) {
    duration_ = 5;
    if (terrain_ && options.speed > 0) duration_ = std::min(120.0, (endX_ - startX_) / options.speed);
  }
}

std::unique_ptr<Simulation> Scenario::start() const {
  std::shared_ptr<const Ground> ground = terrain_;
  if (!ground) ground = std::make_shared<FlatGround>();
  auto simulation = std::make_unique<Simulation>(build_(), ground, options_.timeStep);
  simulation->placeAt(startX_, 0);
  if (!simulation->settle().converged) {
    throw std::runtime_error("no resting position was found for '" + name_ +
                             "'; its springs may be too soft for the weight");
  }
  if (onSettled) onSettled(*simulation);
  if (options_.drop != 0) {
    for (auto& p : simulation->editState().poses) p.p.z() += options_.drop;
  }
  simulation->setSpeed(options_.speed);
  return simulation;
}

bool Scenario::finished(const Simulation& simulation) const {
  const auto& state = simulation.state();
  return state.time >= duration_ - 0.5 * simulation.timeStep() ||
         state.poses[static_cast<size_t>(simulation.assembly().chassis)].p.x() >= endX_;
}

}  // namespace susp
