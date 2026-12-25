#include "core/telemetry.hpp"

#include <algorithm>

namespace susp {

Vec3 chassisAngles(const Simulation& simulation) {
  const Mat3& r = simulation.state().poses[static_cast<size_t>(simulation.assembly().chassis)].R;
  return {std::atan2(r(2, 1), r(2, 2)), std::asin(std::clamp(-r(2, 0), -1.0, 1.0)),
          std::atan2(r(1, 0), r(0, 0))};
}

Telemetry::Telemetry(const Simulation& simulation) : simulation_(simulation) {
  const Assembly& a = simulation.assembly();
  const auto& bodies = a.system.bodies();
  const int chassis = a.chassis;
  const auto chassisPose = [this, chassis]() -> const Pose& {
    return simulation_.state().poses[static_cast<size_t>(chassis)];
  };

  const double designHeight = bodies[static_cast<size_t>(chassis)].designCom.z();
  add("body_height_mm", "Body height", "mm", [=] { return (chassisPose().p.z() - designHeight) / kMm; });
  add("body_accel_z_g", "Vertical acceleration", "g",
      [this, chassis] { return simulation_.acceleration(chassis).z() / kGravity; });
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
    add(prefix + "camber_deg", "Camber to the road", "deg",
        [=, this, &w] {
          const Vec3 outboard = w.side * (wheelPose().R * w.axis);
          return -std::asin(std::clamp(outboard.dot(simulation_.wheels()[i].contact.normal), -1.0, 1.0)) / kDeg;
        },
        index, w.name);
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
