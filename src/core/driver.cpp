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

// Full torque up to the speed where power runs out, and none at the top speed.
double Driver::engineTorque(const Simulation& s) const {
  double spin = 0;
  for (const auto& axle : s.assembly().suspensions) {
    for (int w : axle.wheels) {
      spin += axle.driveShare * std::abs(s.wheelSpin(w)) / static_cast<double>(axle.wheels.size());
    }
  }
  const double torque = std::min(vehicle_.maxDriveTorque, vehicle_.maxPower / std::max(spin, 1.0));
  // It fades over the last 5%. What counts is how fast the wheels turn, as in a car
  // whose engine runs out of revs.
  return torque * std::clamp(20 * (1 - treadSpeed(s) / vehicle_.topSpeed), 0.0, 1.0);
}

double Driver::treadSpeed(const Simulation& s) const {
  double speed = 0;
  for (const auto& axle : s.assembly().suspensions) {
    for (int w : axle.wheels) {
      speed += axle.driveShare * s.wheelSpin(w) * rollingRadius_[static_cast<size_t>(w)] / static_cast<double>(axle.wheels.size());
    }
  }
  return speed;
}

void Driver::holdSpeed(const Simulation& s, double target, double rising, double speed) {
  // How hard to push: m/s^2 for each m/s too slow and for each metre behind, and
  // at most. The lowest gear hardly lets the wheels slow down, and can lift the
  // car up a wall.
  struct Push {
    double perSpeed, perMetre, mostMetres, least, most;
  };
  const Push push = maneuver_.crawl ? Push{12, 12, 1, -12, 12} : Push{1.5, 0.6, 3, -7, 5};
  const double error = target - (maneuver_.crawl ? treadSpeed(s) : speed);
  speedError_ = std::clamp(speedError_ + error * s.timeStep(), -push.mostMetres, push.mostMetres);
  const double wanted = std::clamp(rising + push.perSpeed * error + push.perMetre * speedError_, push.least, push.most);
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
  if (rollingRadius_.empty()) {
    for (size_t i = 0; i < a.wheels.size(); ++i) {
      rollingRadius_.push_back(a.wheels[i].spec.radius - s.wheels()[i].contact.depth);
    }
  }
  const Pose& chassis = s.state().poses[static_cast<size_t>(a.chassis)];
  const double speed = chassis.R.col(0).dot(s.linearVelocity(a.chassis));
  const double time = s.state().time;
  if (manual && maneuver_.crawl) {
    // In the lowest gear the throttle sets the speed of the wheels. Without it the
    // engine holds the car where it is.
    holdSpeed(s, manual->brake > 0 ? 0 : 2 * maneuver_.speed * manual->throttle, 0, speed);
    input_.brake = std::max(input_.brake, manual->brake);
    input_.steer = manual->steer;
  } else if (manual) {
    input_ = *manual;
    speedError_ = 0;
  } else {
    if (maneuver_.throttle || maneuver_.brake) {
      input_.throttle = maneuver_.throttle ? maneuver_.throttle->at(time) : 0;
      input_.brake = maneuver_.brake ? maneuver_.brake->at(time) : 0;
    } else if (const auto& plan = maneuver_.speedPlan) {
      holdSpeed(s, plan->at(time), plan->slopeAt(time), speed);
    } else {
      holdSpeed(s, maneuver_.speed, 0, speed);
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
    // An open differential gives both wheels of an axle the same torque. A
    // locked one shares it out again in the simulation.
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
