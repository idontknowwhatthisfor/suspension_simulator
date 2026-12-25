// Records what a simulation does over time, for CSV files and live charts.
#pragma once

#include <functional>
#include <string>
#include <vector>

#include "core/driver.hpp"
#include "core/simulation.hpp"

namespace susp {

// One recorded quantity.
struct Channel {
  std::string csvName;  // "front_left_load_N"
  std::string measure;  // "Wheel load"; channels sharing it belong on one chart
  std::string unit;     // "N"
  std::string label;    // "front left"; empty for quantities of the whole body
  int wheel = -1;       // index of the wheel it belongs to, or -1
  std::vector<double> values;
};

class Telemetry {
 public:
  // `driver` adds the pedals and steering of a vehicle; may be null.
  explicit Telemetry(const Simulation& simulation, const Driver* driver = nullptr);

  void sample();  // adds the current state to every channel
  void clear();

  const std::vector<double>& time() const { return time_; }
  const std::vector<Channel>& channels() const { return channels_; }
  const Channel* find(const std::string& csvName) const;

 private:
  void add(const std::string& csvName, const std::string& measure, const std::string& unit,
           std::function<double()> get, int wheel = -1, const std::string& label = "");

  const Simulation& simulation_;
  std::vector<double> time_;
  std::vector<Channel> channels_;
  std::vector<std::function<double()>> readers_;  // same order as channels_
};

// Angles of the chassis in radians: roll (right side down), pitch (nose down)
// and yaw (turned left).
Vec3 chassisAngles(const Simulation& simulation);

}  // namespace susp
