#include "core/telemetry.hpp"

#include <algorithm>

namespace susp {

Vec3 chassisAngles(const Simulation& simulation) {
  const Mat3& r = simulation.state().poses[static_cast<size_t>(simulation.assembly().chassis)].R;
  return {std::atan2(r(2, 1), r(2, 2)), std::asin(std::clamp(-r(2, 0), -1.0, 1.0)),
          std::atan2(r(1, 0), r(0, 0))};
}

Telemetry::Telemetry(const Simulation& simulation, const Driver* driver) : simulation_(simulation) {
  const Assembly& a = simulation.assembly();
  const auto& bodies = a.system.bodies();
  const int chassis = a.chassis;
  const auto chassisPose = [this, chassis]() -> const Pose& {
    return simulation_.state().poses[static_cast<size_t>(chassis)];
  };

  if (a.freeVehicle) {
    // Movement as the driver feels it: along and across the car, but level.
    const auto level = [chassisPose](int axis) {
      Vec3 u = chassisPose().R.col(axis);
      u.z() = 0;
      return Vec3(u.normalized());
    };
    add("speed_kmh", "Speed", "km/h",
        [this, chassis, level] { return 3.6 * level(0).dot(simulation_.linearVelocity(chassis)); });
    add("x_m", "Position forwards", "m", [chassisPose] { return chassisPose().p.x(); });
    add("y_m", "Position to the left", "m", [chassisPose] { return chassisPose().p.y(); });
    add("heading_deg", "Heading", "deg", [this] { return chassisAngles(simulation_).z() / kDeg; });
    add("accel_x_g", "Forward acceleration", "g",
        [this, chassis, level] { return level(0).dot(simulation_.acceleration(chassis)) / kGravity; });
    add("accel_y_g", "Sideways acceleration", "g",
        [this, chassis, level] { return level(1).dot(simulation_.acceleration(chassis)) / kGravity; });
    add("yaw_rate_degps", "Turning rate", "deg/s",
        [this, chassis] { return simulation_.angularVelocity(chassis).z() / kDeg; });
    add("pitch_deg", "Pitch", "deg", [this] { return chassisAngles(simulation_).y() / kDeg; });
  }
  if (driver) {
    add("throttle", "Throttle", "", [driver] { return driver->input().throttle; });
    add("brake", "Brake", "", [driver] { return driver->input().brake; });
    add("steer", "Steering", "", [driver] { return driver->input().steer; });
  }
  const double designHeight = bodies[static_cast<size_t>(chassis)].designCom.z();
  add("body_height_mm", "Body height", "mm", [=, this] {
    const Vec3& p = chassisPose().p;
    return (p.z() - simulation_.ground().height(p.x(), p.y()) - designHeight) / kMm;
  });
  add("body_accel_z_g", "Vertical acceleration", "g",
      [this, chassis] { return simulation_.acceleration(chassis).z() / kGravity; });
  for (size_t i = 0; i < a.sensors.size(); ++i) {
    std::string label = a.sensors[i].name;
    std::replace(label.begin(), label.end(), '_', ' ');
    add(a.sensors[i].name + "_accel_z_g", "Vertical acceleration", "g",
        [this, i] { return simulation_.sensors()[i] / kGravity; }, -1, label);
  }
  add("roll_deg", "Roll", "deg", [this] { return chassisAngles(simulation_).x() / kDeg; });

  for (size_t i = 0; i < a.wheels.size(); ++i) {
    const WheelMount& w = a.wheels[i];
    const int index = static_cast<int>(i);
    std::string prefix = w.name + "_";
    std::replace(prefix.begin(), prefix.end(), ' ', '_');
    const auto wheelPose = [this, &w]() -> const Pose& {
      return simulation_.state().poses[static_cast<size_t>(w.center.body)];
    };
    const Vec3 designOffset = w.designCenter - bodies[static_cast<size_t>(chassis)].designCom;
    add(prefix + "travel_mm", "Wheel travel", "mm",
        [=, &w] {
          const Vec3 local = chassisPose().R.transpose() * (wheelPose().toWorld(w.center.local) - chassisPose().p);
          return (local - designOffset).z() / kMm;
        },
        index, w.name);
    add(prefix + "load_N", "Wheel load", "N", [this, i] { return simulation_.wheels()[i].load; }, index,
        w.name);
    add(prefix + "camber_deg", "Camber", "deg",  // from vertical
        [=, &w] {
          const Vec3 outboard = w.side * (wheelPose().R * w.axis);
          return -std::asin(std::clamp(outboard.z(), -1.0, 1.0)) / kDeg;
        },
        index, w.name);
    add(prefix + "grip_x_N", "Drive and brake grip", "N", [this, i] { return simulation_.wheels()[i].gripX; },
        index, w.name);
    add(prefix + "grip_y_N", "Side grip", "N", [this, i] { return simulation_.wheels()[i].gripY; }, index,
        w.name);
    // The first spring that belongs to this wheel.
    for (size_t f = 0; f < a.forces.size(); ++f) {
      const ForceMount& m = a.forces[f];
      const bool sprung = m.spec.type == ForceType::SpringDamper &&
                          (m.spec.stiffness > 0 || !m.spec.springCurve.empty());
      if (!sprung || m.suspension != w.suspension || (m.side != 0 && m.side != w.side)) continue;
      add(prefix + "spring_mm", "Spring length", "mm",
          [this, f] { return simulation_.forces()[f].length / kMm; }, index, w.name);
      add(prefix + "spring_N", "Spring and damper force", "N",
          [this, f] { return simulation_.forces()[f].force; }, index, w.name);
      break;
    }
  }
}

void Telemetry::add(const std::string& csvName, const std::string& measure, const std::string& unit,
                    std::function<double()> get, int wheel, const std::string& label) {
  channels_.push_back({csvName, measure, unit, label, wheel, {}});
  readers_.push_back(std::move(get));
}

void Telemetry::sample() {
  time_.push_back(simulation_.state().time);
  for (size_t i = 0; i < channels_.size(); ++i) channels_[i].values.push_back(readers_[i]());
}

void Telemetry::clear() {
  time_.clear();
  for (auto& c : channels_) c.values.clear();
}

const Channel* Telemetry::find(const std::string& csvName) const {
  for (const auto& c : channels_) {
    if (c.csvName == csvName) return &c;
  }
  return nullptr;
}

}  // namespace susp
