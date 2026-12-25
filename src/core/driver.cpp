#include "core/driver.hpp"

#include <algorithm>
#include <cmath>

namespace susp {

Driver::Driver(const VehicleSpec& vehicle, const ManeuverSpec& maneuver)
    : vehicle_(vehicle), maneuver_(maneuver) {
  totalMass_ = vehicle.mass;
  double front = -1e9, rear = 1e9;
  for (const auto& a : vehicle.axles) {
    const SuspensionSpec& s = a.suspension;
    const int sides = s.mirror ? 2 : 1;
    totalMass_ += sides * s.wheel.mass;
    for (const auto& b : s.bodies) totalMass_ += (b.shared ? 1 : sides) * b.mass;
    front = std::max(front, a.x);
    rear = std::min(rear, a.x);
    wheelRadius_ = s.wheel.radius;
  }
  wheelbase_ = front - rear;
}

// Full torque up to the speed where power runs out.
double Driver::engineTorque(const Simulation& s) const {
  double spin = 0;
  for (const auto& axle : s.assembly().suspensions) {
    for (int w : axle.wheels) {
      spin += axle.driveShare * std::abs(s.wheelSpin(w)) / static_cast<double>(axle.wheels.size());
    }
  }
  return std::min(vehicle_.maxDriveTorque, vehicle_.maxPower / std::max(spin, 1.0));
}

void Driver::holdSpeed(const Simulation& s, double speed) {
  const auto& plan = maneuver_.speedPlan;
  const double time = s.state().time;
  const double error = (plan ? plan->at(time) : maneuver_.speed) - speed;
  speedError_ = std::clamp(speedError_ + error * s.timeStep(), -3.0, 3.0);
  const double wanted =
      std::clamp((plan ? plan->slopeAt(time) : 0) + 1.5 * error + 0.6 * speedError_, -7.0, 5.0);  // m/s^2
  const double torque = totalMass_ * wanted * wheelRadius_;
  const double available = engineTorque(s);
  input_.throttle = available > 0 ? std::clamp(torque / available, 0.0, 1.0) : 0;
  // Small corrections are left to rolling resistance instead of the brakes.
  input_.brake = vehicle_.maxBrakeTorque > 0 && wanted < -0.3
                     ? std::clamp(-torque / vehicle_.maxBrakeTorque, 0.0, 1.0)
                     : 0;
}

void Driver::followRoad(const Simulation& s, double speed) {
  // Aim for a point some way ahead on the middle of the road.
  const Pose& chassis = s.state().poses[static_cast<size_t>(s.assembly().chassis)];
  const Vec3 heading = chassis.R.col(0);
  const double ahead = std::max(5.0, 0.9 * speed);
  const double bearing = std::atan2(-chassis.p.y(), ahead) - std::atan2(heading.y(), heading.x());
  const double curvature = 2 * std::sin(bearing) / ahead;
  double lock = 0;
  for (const auto& a : s.assembly().suspensions) lock = std::max(lock, std::abs(a.fullLockAngle));
  if (lock <= 0) return;
  input_.steer = std::clamp(std::atan(curvature * wheelbase_) * (1 + 0.002 * speed * speed) / lock, -1.0, 1.0);
}

void Driver::drive(Simulation& s, const std::optional<DriverInput>& manual) {
  const Assembly& a = s.assembly();
  const Pose& chassis = s.state().poses[static_cast<size_t>(a.chassis)];
  const double speed = chassis.R.col(0).dot(s.linearVelocity(a.chassis));
  const double time = s.state().time;
  if (manual) {
    input_ = *manual;
    speedError_ = 0;
  } else {
    if (maneuver_.throttle || maneuver_.brake) {
      input_.throttle = maneuver_.throttle ? maneuver_.throttle->at(time) : 0;
      input_.brake = maneuver_.brake ? maneuver_.brake->at(time) : 0;
    } else {
      holdSpeed(s, speed);
    }
    if (maneuver_.steer) {
      input_.steer = maneuver_.steer->at(time);
    } else {
      followRoad(s, speed);
    }
  }

  const double engine = input_.throttle * engineTorque(s);
  for (size_t k = 0; k < a.suspensions.size(); ++k) {
    const SuspensionMount& axle = a.suspensions[k];
    // An open differential gives both wheels of an axle the same torque.
    for (int w : axle.wheels) {
      const size_t i = static_cast<size_t>(w);
      const double each = 1.0 / static_cast<double>(axle.wheels.size());
      s.controls.drive[i] = engine * axle.driveShare * each;
      s.controls.brake[i] = input_.brake * vehicle_.maxBrakeTorque * axle.brakeShare * each;
    }
    s.controls.rack[k] = input_.steer * axle.fullLock;
  }
}

}  // namespace susp
