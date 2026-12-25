// Everything needed to start a simulation, so it can be restarted at will.
#pragma once

#include <functional>
#include <memory>
#include <string>

#include "core/simulation.hpp"
#include "core/terrain.hpp"

namespace susp {

class Scenario {
 public:
  struct Options {
    double speed = 0;     // m/s at the start
    double drop = 0;      // m above the resting position at the start
    double duration = 0;  // s; 0 picks one that suits the terrain and speed
    double timeStep = 0.001;
  };

  // A suspension on the test rig. Without a terrain it stands on flat ground.
  Scenario(const SuspensionSpec& suspension, std::shared_ptr<const Terrain> terrain, Options options);

  // A new simulation at rest in its starting place, then set moving. Throws
  // std::runtime_error if no resting position exists.
  std::unique_ptr<Simulation> start() const;

  // Called with the simulation while it is still at rest, by start().
  std::function<void(const Simulation&)> onSettled;

  // True once the time is up or the end of the terrain is reached.
  bool finished(const Simulation& simulation) const;

  const std::string& name() const { return name_; }
  const Terrain* terrain() const { return terrain_.get(); }  // null for plain flat ground
  const Options& options() const { return options_; }
  double duration() const { return duration_; }

 private:
  std::string name_;
  std::function<Assembly()> build_;
  std::shared_ptr<const Terrain> terrain_;
  Options options_;
  double duration_ = 0, startX_ = 0, endX_ = 0;
};

}  // namespace susp
