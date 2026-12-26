// What a suspension file says, after checking and conversion to SI units.
// See docs/suspension-format.md for the file format itself.
#pragma once

#include <algorithm>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "core/curve.hpp"
#include "core/math.hpp"

namespace susp {

inline const std::string kChassis = "chassis";

// "lower_arm.spring_low": a named point, considered as part of a body.
struct PointRef {
  std::string body;
  std::string point;
};

struct BodySpec {
  std::string name;
  double mass = 0;                 // kg
  Vec3 com = Vec3::Zero();         // m, at design position
  Mat3 inertia = Mat3::Identity(); // kg m^2 about the centre of mass
  bool shared = false;             // one body spanning both sides, e.g. a solid axle
  int line = 0;
};

enum class JointType { Spherical, Revolute, Slider, Cylindrical, Fixed, Link, Bushing };

struct BushingSpec {
  double radial = 0;       // N/m, across the axis
  double axial = 0;        // N/m, along the axis
  double twist = 0;        // N m/rad, about the axis
  double tilt = 0;         // N m/rad, across the axis
  double dampingTime = 0;  // s; damping = dampingTime * stiffness
};

struct JointSpec {
  JointType type = JointType::Spherical;
  std::string name;
  bool mirror = true;
  int line = 0;

  std::string bodyA, bodyB;      // every type; for links, taken from from/to
  std::string at;                // spherical, fixed, bushing
  std::string axisFrom, axisTo;  // revolute, slider, cylindrical, bushing
  PointRef from, to;             // link
  bool steer = false;            // link whose 'from' end is moved by the steering rack or ram
  Vec3 steerDirection = Vec3::UnitY();
  BushingSpec bushing;
};

enum class ForceType { SpringDamper, BumpStop, AntiRollBar, TorsionSpring };

struct ForceSpec {
  ForceType type = ForceType::SpringDamper;
  std::string name;
  bool mirror = true;
  int line = 0;

  PointRef from, to;             // spring_damper, bump_stop
  std::string bodyA, bodyB;      // every type
  std::string axisFrom, axisTo;  // torsion_spring
  PointRef at;                   // anti_roll_bar

  double stiffness = 0;               // N/m, or N m/rad for torsion_spring
  double damping = 0;                 // N s/m or N m s/rad (bump_stop, torsion_spring)
  std::optional<double> freeLength;   // m
  std::optional<double> preload;      // N (or N m) at design position
  Curve springCurve;                  // compression (m) -> force (N)
  double bumpDamping = 0;             // N s/m while shortening
  double reboundDamping = 0;          // N s/m while lengthening
  Curve damperCurve;                  // shortening speed (m/s) -> force (N)
  Curve quickDamperCurve;             // the same at the start of a movement...
  double damperLag = 0;               // s ...which changes into damperCurve over this time
  std::optional<double> minLength;    // m; bump_stop pushes back below this
  std::optional<double> maxLength;    // m; bump_stop pulls back above this
  double solidAfter = 0.06;           // m past the limit where a bump_stop with a stiffness is solid
  Curve stopCurve;                    // m past the limit -> force (N), instead of stiffness
};

// A hard part that can hit the ground, such as an axle housing: a ball around
// one point of a body, or a round bar between two.
struct SkidSpec {
  std::string name;
  PointRef from, to;  // the same point for a ball
  double radius = 0;  // m
  bool mirror = true;
  int line = 0;
};

struct TireSpec {
  std::string name = "road_default";
  double stiffness = 220000;       // N/m, vertical
  Curve loadCurve;                 // squash on flat ground (m) -> load (N), instead of stiffness
  double damping = 300;            // N s/m, vertical
  double friction = 1.0;           // peak grip coefficient at the nominal load
  std::optional<double> sideFriction;  // the same for cornering, when it differs
  double nominalLoad = 4000;       // N
  double loadSensitivity = 0.10;   // fraction of grip lost when load doubles
  double corneringStiffness = 16;  // side force per unit load, per radian of slip angle
  double slipStiffness = 22;       // drive/brake force per unit load, per unit of slip
  double camberStiffness = 0.8;    // side force per unit load, per radian of camber
  double shape = 1.4;              // Pacejka C: higher means a sharper drop past the peak
  double relaxationLength = 0.30;  // m rolled before the tire reacts fully
  double rollingResistance = 0.012;
};

struct WheelSpec {
  std::string body;
  std::string center;           // point name
  double radius = 0.3;          // m
  double width = 0.2;           // m
  double rimRadius = 0;         // m; 0 for one that is typical of the tire's size
  double mass = 20;             // kg, tire + rim + rotating brake parts
  double spinInertia = 1.0;     // kg m^2 about the axle
  double camber = 0;            // rad at design position, negative = top leaning in
  double toe = 0;               // rad at design position, positive = toe-in
  bool driveReactsOnBody = false;  // live axle: drive torque reacts on the wheel's body
  TireSpec tire;
  int line = 0;

  // Height of the rubber between rim and road.
  double sidewall() const {
    return rimRadius > 0 ? radius - rimRadius : std::min(0.36 * radius, 0.55 * width);
  }
};

struct SuspensionSpec {
  std::string file;
  std::string name;
  bool mirror = false;
  std::map<std::string, Vec3> points;  // m
  std::vector<BodySpec> bodies;
  std::vector<JointSpec> joints;
  std::vector<ForceSpec> forces;
  std::vector<SkidSpec> skids;
  WheelSpec wheel;
  // Used when the suspension is run on its own instead of in a vehicle.
  double rigSprungMass = 350;  // kg per wheel
  double rigComHeight = 0.5;   // m

  const BodySpec* findBody(const std::string& wanted) const {
    for (const auto& b : bodies) {
      if (b.name == wanted) return &b;
    }
    return nullptr;
  }
};

// Words used in files and messages.
const char* toString(JointType type);
const char* toString(ForceType type);

}  // namespace susp
