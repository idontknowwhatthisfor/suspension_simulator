// What vehicle and maneuver files say, after checking and conversion to SI
// units. See docs/vehicle-format.md for the file formats themselves.
#pragma once

#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "core/curve.hpp"
#include "core/suspension_spec.hpp"

namespace susp {

struct AxleSpec {
  std::string name;       // "front"
  SuspensionSpec suspension;
  double x = 0;           // m ahead of the vehicle's origin
  double steerRatio = 0;  // rack travel relative to the steering; 0 when not steered
  double driveShare = 0;  // of the engine's torque
  double brakeShare = 0;  // of the braking torque
  bool locked = false;    // its differential is locked, so both wheels turn together
};

// An accelerometer fixed to the body.
struct SensorSpec {
  std::string name;        // "driver_seat"
  Vec3 at = Vec3::Zero();  // m
  double filter = 0;       // Hz of its low-pass filter; 0 for none
};

struct VehicleSpec {
  std::string file;
  std::string name;
  double mass = 0;                  // kg, without suspension parts and wheels
  Vec3 com = Vec3::Zero();          // m
  Mat3 inertia = Mat3::Identity();  // kg m^2 about com
  std::vector<AxleSpec> axles;
  double rackTravel = 0.06;  // m each way at full lock
  double maxDriveTorque = 0;  // N m at the wheels, all together
  double maxPower = 0;        // W
  double topSpeed = std::numeric_limits<double>::infinity();  // m/s, where the engine stops pulling
  bool centerLocked = false;  // the driven axles turn together
  double maxBrakeTorque = 0;  // N m at the wheels, all together
  // Outline of the body, for drawing and for contact with the ground.
  Vec3 bodySize = Vec3::Zero();  // m: length, width, height
  double bodyFront = 0;          // m, x of the front bumper
  double clearance = 0;          // m between the body and the ground
  bool skidPlate = false;        // the whole underside can hit the ground, not only its corners
  bool buggy = false;            // drawn as an open tube frame
  std::vector<SensorSpec> sensors;
};

// Straight lines between (time, value) points; steady before and after.
struct Schedule {
  Curve points;  // time (s) -> value
  std::optional<double> constant;
  double at(double time) const;
  double slopeAt(double time) const;  // change per second
};

struct ManeuverSpec {
  std::string file;
  std::string name;
  double speed = 0;     // m/s at the start
  std::optional<Schedule> speedPlan;  // m/s to keep to over time, instead of the starting speed
  bool crawl = false;   // hold the speed of the wheels, as the lowest gear does, not that of the car
  double duration = 0;  // s; 0 to pick one that suits the terrain
  // Missing throttle and brake: hold the starting speed. Missing steer: keep
  // to the middle of the road.
  std::optional<Schedule> throttle, brake;  // 0 to 1
  std::optional<Schedule> steer;            // -1 (full right) to 1 (full left)
};

}  // namespace susp
