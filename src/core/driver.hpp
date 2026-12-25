// Turns a maneuver, or a person at the keyboard, into controls.
#pragma once

#include <optional>

#include "core/simulation.hpp"
#include "core/vehicle_spec.hpp"

namespace susp {

struct DriverInput {
  double throttle = 0;  // 0 to 1
  double brake = 0;     // 0 to 1
  double steer = 0;     // -1 full right to 1 full left
};

class Driver {
 public:
  Driver(const VehicleSpec& vehicle, const ManeuverSpec& maneuver);

  // Decides what to do now and passes it to the vehicle. Call before each step.
  // A `manual` input replaces the maneuver.
  void drive(Simulation& simulation, const std::optional<DriverInput>& manual = std::nullopt);

  const DriverInput& input() const { return input_; }

 private:
  void holdSpeed(const Simulation& simulation, double speed);
  double engineTorque(const Simulation& simulation) const;  // N m at the wheels, at full throttle
  void followRoad(const Simulation& simulation, double speed);

  VehicleSpec vehicle_;
  ManeuverSpec maneuver_;
  double totalMass_ = 0, wheelbase_ = 1, wheelRadius_ = 0.3;
  DriverInput input_;
  double speedError_ = 0;  // m, integral of the speed error
};

}  // namespace susp
