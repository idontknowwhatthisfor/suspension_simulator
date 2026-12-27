// Everything needed to start a simulation, so it can be restarted at will.
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <string>

#include "core/driver.hpp"
#include "core/simulation.hpp"
#include "core/terrain.hpp"

namespace susp {

// One simulation in progress, with its driver if it is a vehicle.
class Run {
 public:
  Run(std::unique_ptr<Simulation> simulation, std::unique_ptr<Driver> driver)
      : simulation_(std::move(simulation)), driver_(std::move(driver)) {}

  // Advances one time step. `manual` input overrides the driver.
  void step(const std::optional<DriverInput>& manual = std::nullopt) {
    if (driver_) driver_->drive(*simulation_, manual);
    simulation_->step();
  }

  const Simulation& simulation() const { return *simulation_; }
  const Driver* driver() const { return driver_.get(); }  // null on the test rig

 private:
  std::unique_ptr<Simulation> simulation_;
  std::unique_ptr<Driver> driver_;
};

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
  // A vehicle performing a maneuver, whose speed and duration are replaced by
  // those in `options` when they are not zero. It starts no faster than its top
  // speed.
  Scenario(const VehicleSpec& vehicle, ManeuverSpec maneuver, std::shared_ptr<const Terrain> terrain,
           Options options);

  // A new simulation, at rest in its starting place and then set moving.
  // Throws std::runtime_error if no resting position exists.
  std::unique_ptr<Run> start() const;

  // Called with the simulation while it is still at rest, by start().
  std::function<void(const Simulation&)> onSettled;

  // True once the time is up, the end of the terrain is reached, or the
  // vehicle has rolled over.
  bool finished(const Simulation& simulation) const;
  static bool rolledOver(const Simulation& simulation);

  const std::string& name() const { return name_; }
  const Terrain* terrain() const { return terrain_.get(); }  // null for plain flat ground
  const std::optional<VehicleSpec>& vehicle() const { return vehicle_; }
  const std::optional<ManeuverSpec>& maneuver() const { return maneuver_; }
  const Options& options() const { return options_; }
  double duration() const { return duration_; }

 private:
  void plan();

  std::string name_;
  std::function<Assembly()> build_;
  std::shared_ptr<const Terrain> terrain_;
  std::optional<VehicleSpec> vehicle_;
  std::optional<ManeuverSpec> maneuver_;
  Options options_;
  double duration_ = 0, startX_ = 0, endX_ = 0;
};

}  // namespace susp
