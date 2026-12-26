// Turns suspension files into a System, remembering what each part means.
#pragma once

#include <string>
#include <vector>

#include "core/suspension_spec.hpp"
#include "core/system.hpp"
#include "core/vehicle_spec.hpp"

namespace susp {

// A point fixed in a body, as an offset from its centre of mass.
struct BodyPoint {
  int body = kGround;
  Vec3 local = Vec3::Zero();
};

struct WheelMount {
  std::string name;  // "left", "right", or "front left" in a vehicle
  int side = 1;      // +1 left of the centre-line (y > 0), -1 right
  BodyPoint center;
  Vec3 axis = Vec3::UnitY();  // unit spin axis in body axes; points left on both sides
  Vec3 designCenter = Vec3::Zero();
  WheelSpec spec;
  int suspension = 0;  // index into Assembly::suspensions
};

// A force element placed on its bodies. Anti-roll bars use a and b for the
// left and right attachment; everything else pushes b away from a.
struct ForceMount {
  std::string name;
  int side = 0;  // +1 left, -1 right, 0 for parts that exist once
  BodyPoint a, b;
  Vec3 axis = Vec3::UnitY();  // torsion_spring, in both bodies' axes
  double designLength = 0;    // m between a and b at the design position
  ForceSpec spec;
  int suspension = 0;
};

// A bushing joint in a model that treats it as a stiff spring.
struct BushingMount {
  std::string name;
  int bodyA = kGround, bodyB = kGround;
  Vec3 localA = Vec3::Zero(), localB = Vec3::Zero();
  Vec3 axis = Vec3::UnitY();
  BushingSpec spec;
};

// Where a joint is, for drawing and reports. Positions are at the design ride
// height; `to` differs from `from` for links and for joints with an axis.
struct JointMount {
  std::string name;
  JointType type = JointType::Spherical;
  int bodyA = kGround, bodyB = kGround;
  Vec3 from = Vec3::Zero(), to = Vec3::Zero();
  const LinkConstraint* link = nullptr;  // links only; owned by the System
  int suspension = 0;
};

// A hard part that can hit the ground: a ball, or a round bar.
struct SkidMount {
  std::string name;
  BodyPoint from, to;  // the same for a ball
  double radius = 0;   // m
};

// A point of a body that cannot sink into the ground. Skids are covered in them.
struct HardPoint {
  BodyPoint at;
  bool steel = false;  // a skid; the rest of a body dents more easily
};

// A locked differential: a stiff shaft that keeps wheels, or axles, turning together.
struct ShaftLock {
  struct End {
    int wheel = 0;
    double share = 0;  // +1 and -1 for the wheels of an axle; for two axles, the mean of each
  };
  std::vector<End> ends;  // it twists at the sum of share x speed
};

// One suspension file placed in the model: a corner, or both sides of an axle.
struct SuspensionMount {
  std::string name;
  std::vector<int> wheels;                 // indices into Assembly::wheels, left first
  std::vector<LinkConstraint*> steerLinks;  // owned by the System
  // In a vehicle: rack travel (m) at full left lock, and the wheel angle (rad)
  // it gives; and this axle's share of drive and braking torque.
  double fullLock = 0, fullLockAngle = 0;
  double driveShare = 0, brakeShare = 0;
};

// An accelerometer fixed to the body.
struct SensorMount {
  std::string name;
  BodyPoint at;
  double filter = 0;  // Hz; 0 for none
};

struct Assembly {
  System system;
  int chassis = 0;
  std::vector<SuspensionMount> suspensions;
  std::vector<WheelMount> wheels;
  std::vector<ForceMount> forces;
  std::vector<BushingMount> bushings;
  std::vector<JointMount> joints;
  // Rails that steer the chassis on a test rig, or hold a vehicle in place
  // while its resting position is found. Owned by the System.
  GuideConstraint* guide = nullptr;
  bool freeVehicle = false;  // the guide lets go once the simulation starts
  std::vector<SkidMount> skids;
  // Where the ground can be hit: the corners of the body, and every skid.
  std::vector<HardPoint> hardPoints;
  std::vector<ShaftLock> locks;
  std::vector<SensorMount> sensors;

  // Moves the steering rack of one suspension.
  void setRack(int suspension, double travel, double rate = 0);
};

struct BuildOptions {
  // Treat bushings as ideal ball joints (for geometry) or as springs (for dynamics).
  bool rigidBushings = true;
};

// Adds a suspension whose x = 0 sits at `axleX`. `prefix` goes in front of part
// names, e.g. "front_".
void addSuspension(Assembly& assembly, const SuspensionSpec& spec, double axleX,
                   const std::string& prefix, const BuildOptions& options);

// A suspension on a chassis that is held still.
Assembly buildFixedChassis(const SuspensionSpec& spec);

// A suspension carrying a weight that can only rise and fall, and roll if
// there are two wheels. The file's `rig` section gives the weight.
Assembly buildTestRig(const SuspensionSpec& spec);

// A complete vehicle, free to move in every way.
Assembly buildVehicle(const VehicleSpec& spec);

}  // namespace susp
