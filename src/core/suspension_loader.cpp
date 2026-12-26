#include "core/suspension_loader.hpp"

#include <algorithm>
#include <set>

namespace susp {

const char* toString(JointType type) {
  switch (type) {
    case JointType::Spherical: return "spherical";
    case JointType::Revolute: return "revolute";
    case JointType::Slider: return "slider";
    case JointType::Cylindrical: return "cylindrical";
    case JointType::Fixed: return "fixed";
    case JointType::Link: return "link";
    case JointType::Bushing: return "bushing";
  }
  return "?";
}

const char* toString(ForceType type) {
  switch (type) {
    case ForceType::SpringDamper: return "spring_damper";
    case ForceType::BumpStop: return "bump_stop";
    case ForceType::AntiRollBar: return "anti_roll_bar";
    case ForceType::TorsionSpring: return "torsion_spring";
  }
  return "?";
}

namespace {

// Two points closer than this cannot define a direction or a length.
constexpr double kMinDistance = 1e-3;  // m

std::vector<TireSpec> tirePresets() {
  TireSpec road;

  TireSpec allTerrain;
  allTerrain.name = "all_terrain";
  allTerrain.stiffness = 180000;
  allTerrain.damping = 500;
  allTerrain.friction = 0.85;
  allTerrain.corneringStiffness = 11;
  allTerrain.slipStiffness = 16;
  allTerrain.shape = 1.25;
  allTerrain.relaxationLength = 0.45;
  allTerrain.rollingResistance = 0.020;

  TireSpec slick;
  slick.name = "race_slick";
  slick.stiffness = 260000;
  slick.damping = 350;
  slick.friction = 1.6;
  slick.nominalLoad = 3000;
  slick.loadSensitivity = 0.14;
  slick.corneringStiffness = 26;
  slick.slipStiffness = 34;
  slick.camberStiffness = 1.2;
  slick.shape = 1.5;
  slick.relaxationLength = 0.22;
  slick.rollingResistance = 0.015;

  return {road, allTerrain, slick};
}

// A list of number pairs. `fromZero` curves must begin with [0, 0].
Curve readCurve(MapReader& map, const std::string& key, double xScale, const std::string& shape,
                bool fromZero = false) {
  Curve curve;
  const YAML::Node node = map.child(key);
  bool ok = node.IsSequence() && node.size() >= 2;
  if (ok) {
    for (const auto& row : node) {
      const auto x = row.IsSequence() && row.size() == 2 ? parseNumber(row[0]) : std::nullopt;
      const auto y = row.IsSequence() && row.size() == 2 ? parseNumber(row[1]) : std::nullopt;
      if (!x || !y) {
        ok = false;
        break;
      }
      curve.x.push_back(*x * xScale);
      curve.y.push_back(*y);
    }
  }
  if (!ok) {
    map.errorAt(key, "'" + key + "' must be a list of at least two " + shape + " pairs");
    return {};
  }
  if (fromZero && (curve.x[0] != 0 || curve.y[0] != 0)) {
    map.errorAt(key, "'" + key + "' must start with [0, 0]");
    return {};
  }
  for (size_t i = 1; i < curve.x.size(); ++i) {
    if (curve.x[i] <= curve.x[i - 1]) {
      map.errorAt(key, "the first number of each '" + key + "' pair must increase down the list");
      return {};
    }
    if (curve.y[i] < curve.y[i - 1]) {
      map.warningAt(key, "force drops as '" + key + "' goes on, which can be unstable");
      break;
    }
  }
  return curve;
}

class Loader {
 public:
  Loader(const YamlDocument& doc, Diagnostics& diag) : doc_(doc), diag_(diag) {}

  std::optional<SuspensionSpec> run() {
    const int errorsBefore = diag_.errorCount();
    spec_.file = doc_.name;
    MapReader root(doc_.root, "suspension file", doc_.name, diag_);
    readHeader(root, "suspension");
    spec_.name = root.text("name", "suspension");
    spec_.mirror = root.boolean("mirror", false);
    readPoints(root);
    readBodies(root);
    readJoints(root);
    readForces(root);
    readSkids(root);
    readWheel(root);
    if (root.has("rig")) {
      MapReader rig(root.child("rig"), "rig", doc_.name, diag_);
      spec_.rigSprungMass = rig.number("sprung_mass", spec_.rigSprungMass, Range::Positive);
      spec_.rigComHeight = rig.number("com_height", spec_.rigComHeight / kMm, Range::Positive) * kMm;
      rig.finish();
    }
    root.finish();
    if (diag_.errorCount() == errorsBefore) checkUsage();
    if (diag_.errorCount() != errorsBefore) return std::nullopt;
    return spec_;
  }

 private:
  // ---- names ----------------------------------------------------------------

  std::vector<std::string> pointNames() const {
    std::vector<std::string> out;
    for (const auto& [name, position] : spec_.points) out.push_back(name);
    return out;
  }
  std::vector<std::string> bodyNames() const {
    std::vector<std::string> out{kChassis};
    for (const auto& b : spec_.bodies) out.push_back(b.name);
    return out;
  }
  // Names that failed to parse are kept, so they are not reported twice.
  bool checkPoint(MapReader& map, const std::string& key, const std::string& name) {
    if (name.empty()) return false;
    usedPoints_.insert(name);
    if (spec_.points.count(name)) return true;
    if (!badPoints_.count(name)) {
      map.errorAt(key, "there is no point called '" + name + "'" + didYouMean(name, pointNames()));
    }
    return false;
  }
  bool checkBody(MapReader& map, const std::string& key, const std::string& name) {
    if (name.empty()) return false;
    usedBodies_.insert(name);
    if (name == kChassis || spec_.findBody(name)) return true;
    if (!badBodies_.count(name)) {
      map.errorAt(key, "there is no body called '" + name + "'" + didYouMean(name, bodyNames()));
    }
    return false;
  }

  PointRef readRef(MapReader& map, const std::string& key) {
    const std::string value = map.requireText(key);
    if (value.empty()) return {};
    const size_t dot = value.find('.');
    if (dot == std::string::npos || dot == 0 || dot + 1 == value.size()) {
      const std::string example = spec_.points.count(value) ? value : "some_point";
      map.errorAt(key, "'" + key + "' must be written as body.point, for example " + kChassis +
                           "." + example);
      return {};
    }
    PointRef ref{value.substr(0, dot), value.substr(dot + 1)};
    const bool bodyOk = checkBody(map, key, ref.body);
    const bool pointOk = checkPoint(map, key, ref.point);
    return bodyOk && pointOk ? ref : PointRef{};
  }

  void readBodyPair(MapReader& map, std::string& a, std::string& b) {
    const auto names = map.names("bodies", 2, true);
    if (!names) return;
    const bool okA = checkBody(map, "bodies", (*names)[0]);
    const bool okB = checkBody(map, "bodies", (*names)[1]);
    if (!okA || !okB) return;
    a = (*names)[0];
    b = (*names)[1];
    if (a == b) map.errorAt("bodies", "a body cannot be joined to itself");
  }

  void readAxis(MapReader& map, bool required, std::string& from, std::string& to) {
    const auto names = map.names("axis", 2, required);
    if (!names) return;
    const bool okA = checkPoint(map, "axis", (*names)[0]);
    const bool okB = checkPoint(map, "axis", (*names)[1]);
    if (!okA || !okB) return;
    from = (*names)[0];
    to = (*names)[1];
    if ((spec_.points.at(from) - spec_.points.at(to)).norm() < kMinDistance) {
      map.errorAt("axis", "the two axis points are in the same place, so they give no direction");
    }
  }

  // ---- sections -------------------------------------------------------------

  void readPoints(MapReader& root) {
    if (!root.has("points")) {
      root.error("missing 'points'");
      return;
    }
    MapReader points(root.child("points"), "points", doc_.name, diag_);
    if (!points.valid()) return;
    for (const auto& item : root.child("points")) {
      const std::string name = item.first.IsScalar() ? item.first.Scalar() : "";
      const int line = lineOf(item.first);
      if (!isUsableName(name)) {
        diag_.error(doc_.name, line,
                    "points: '" + name + "' is not a usable name (use letters, digits, _ and -)");
        continue;
      }
      const auto p = points.vec3(name, true);
      if (!p) {
        badPoints_.insert(name);
        continue;
      }
      pointLines_[name] = line;
      spec_.points[name] = *p * kMm;
    }
  }

  void readBodies(MapReader& root) {
    if (!root.has("bodies")) {
      root.error("missing 'bodies'");
      return;
    }
    MapReader bodies(root.child("bodies"), "bodies", doc_.name, diag_);
    if (!bodies.valid()) return;
    for (const auto& item : root.child("bodies")) {
      const std::string name = item.first.IsScalar() ? item.first.Scalar() : "";
      const int line = lineOf(item.first);
      if (!isUsableName(name) || name == kChassis) {
        diag_.error(doc_.name, line,
                    name == kChassis
                        ? "bodies: 'chassis' always exists, so it must not be listed here"
                        : "bodies: '" + name + "' is not a usable name (use letters, digits, _ and -)");
        continue;
      }
      const int errorsBefore = diag_.errorCount();
      MapReader map(item.second, "body '" + name + "'", doc_.name, diag_);
      BodySpec body;
      body.name = name;
      body.line = line;
      body.mass = map.requireNumber("mass", "kg", Range::Positive);
      if (const auto com = map.vec3("com", true)) body.com = *com * kMm;
      body.inertia = readInertia(map);
      body.shared = map.boolean("shared", false);
      if (body.shared && !spec_.mirror) {
        map.warningAt("shared", "'shared' has no effect unless the file has mirror: true");
      }
      map.finish();
      if (diag_.errorCount() != errorsBefore) badBodies_.insert(name);
      spec_.bodies.push_back(body);
    }
  }

  // [Ixx, Iyy, Izz], optionally followed by [Ixy, Ixz, Iyz].
  Mat3 readInertia(MapReader& map) {
    const YAML::Node node = map.child("inertia");
    const bool full = node.IsDefined() && node.IsSequence() && node.size() == 6;
    const auto v = map.numbers("inertia", full ? 6 : 3, true);
    if (!v) return Mat3::Identity();
    Mat3 inertia = Vec3((*v)[0], (*v)[1], (*v)[2]).asDiagonal();
    if (full) {
      inertia(0, 1) = inertia(1, 0) = (*v)[3];
      inertia(0, 2) = inertia(2, 0) = (*v)[4];
      inertia(1, 2) = inertia(2, 1) = (*v)[5];
    }
    const Vec3 principal = Eigen::SelfAdjointEigenSolver<Mat3>(inertia).eigenvalues();
    if (principal.minCoeff() <= 0) {
      map.errorAt("inertia", "'inertia' values must be greater than zero");
    } else if (principal[0] + principal[1] < principal[2] * (1 - 1e-6)) {
      map.warningAt("inertia",
                    "no real object has this inertia (the largest value cannot exceed the sum of "
                    "the other two)");
    }
    return inertia;
  }

  void readJoints(MapReader& root) {
    const YAML::Node list = root.child("joints");
    if (!list.IsDefined() || !list.IsSequence() || list.size() == 0) {
      root.errorAt("joints", "'joints' must be a list with at least one joint");
      return;
    }
    int index = 0;
    for (const auto& node : list) {
      JointSpec joint;
      MapReader map(node, "joint " + std::to_string(++index), doc_.name, diag_);
      if (!map.valid()) continue;
      joint.line = map.line();
      const std::string type = map.requireText("type");
      joint.name = map.text("name", type + std::to_string(index));
      map.rename("joint '" + joint.name + "'");
      if (!checkName(map, joint.name)) continue;
      joint.mirror = map.boolean("mirror", true);

      if (type == "link") {
        joint.type = JointType::Link;
        joint.from = readRef(map, "from");
        joint.to = readRef(map, "to");
        joint.bodyA = joint.from.body;
        joint.bodyB = joint.to.body;
        joint.steer = map.boolean("steer", false);
        if (const auto d = map.vec3("steer_direction", false)) {
          if (d->norm() < 1e-9) {
            map.errorAt("steer_direction", "'steer_direction' cannot be zero");
          } else {
            joint.steerDirection = d->normalized();
          }
          if (!joint.steer) {
            map.warningAt("steer_direction", "'steer_direction' has no effect without steer: true");
          }
        }
        checkSpan(map, joint.from, joint.to);
        if (joint.steer && !joint.from.body.empty() && joint.from.body != kChassis) {
          // A steering ram can also sit on a solid axle, which exists once.
          const BodySpec* carrier = spec_.findBody(joint.from.body);
          if (!carrier || !carrier->shared) {
            map.errorAt("steer", "a steering link must start on the chassis (from: chassis.point), or on "
                                 "a part marked shared: true, such as a solid axle");
          }
        }
      } else if (type == "spherical" || type == "fixed" || type == "bushing") {
        joint.type = type == "spherical" ? JointType::Spherical
                     : type == "fixed"   ? JointType::Fixed
                                         : JointType::Bushing;
        readBodyPair(map, joint.bodyA, joint.bodyB);
        joint.at = map.requireText("at");
        checkPoint(map, "at", joint.at);
        if (joint.type == JointType::Bushing) readBushing(map, joint);
      } else if (type == "revolute" || type == "slider" || type == "cylindrical") {
        joint.type = type == "revolute" ? JointType::Revolute
                     : type == "slider" ? JointType::Slider
                                        : JointType::Cylindrical;
        readBodyPair(map, joint.bodyA, joint.bodyB);
        readAxis(map, true, joint.axisFrom, joint.axisTo);
      } else {
        if (!type.empty()) {
          const std::vector<std::string> types{"spherical", "revolute", "slider", "cylindrical",
                                               "fixed",     "link",     "bushing"};
          map.errorAt("type", "unknown joint type '" + type + "'" + didYouMean(type, types) +
                                  "; the types are " + joinNames(types));
        }
        continue;  // the other keys cannot be judged without a type
      }
      map.finish();
      checkSides(map, joint.mirror, joint.bodyA, joint.bodyB);
      spec_.joints.push_back(joint);
    }
  }

  void readBushing(MapReader& map, JointSpec& joint) {
    readAxis(map, false, joint.axisFrom, joint.axisTo);
    joint.bushing.dampingTime = map.number("damping_time", 0.0015, Range::NonNegative);
    if (!map.has("stiffness")) {
      map.error("missing 'stiffness', e.g. {radial: 8e6, axial: 1e6, twist: 60, tilt: 900}");
      return;
    }
    MapReader k(map.child("stiffness"), map.what() + " stiffness", doc_.name, diag_);
    joint.bushing.radial = k.requireNumber("radial", "N/m", Range::Positive);
    joint.bushing.axial = k.number("axial", joint.bushing.radial, Range::Positive);
    joint.bushing.twist = k.number("twist", 0, Range::NonNegative);
    joint.bushing.tilt = k.number("tilt", joint.bushing.twist, Range::NonNegative);
    k.finish();
    if (joint.axisFrom.empty() && (joint.bushing.axial != joint.bushing.radial ||
                                   joint.bushing.tilt != joint.bushing.twist)) {
      map.error("a bushing with different stiffness along and across its axis needs 'axis'");
    }
  }

  void readForces(MapReader& root) {
    const YAML::Node list = root.child("forces");
    if (!list.IsDefined()) return;  // a bare linkage is fine for sweeps
    if (!list.IsSequence()) {
      root.errorAt("forces", "'forces' must be a list");
      return;
    }
    int index = 0;
    for (const auto& node : list) {
      ForceSpec force;
      MapReader map(node, "force " + std::to_string(++index), doc_.name, diag_);
      if (!map.valid()) continue;
      force.line = map.line();
      const std::string type = map.requireText("type");
      force.name = map.text("name", type + std::to_string(index));
      map.rename("force '" + force.name + "'");
      if (!checkName(map, force.name)) continue;
      force.mirror = map.boolean("mirror", true);

      if (type == "spring_damper") {
        readSpringDamper(map, force);
      } else if (type == "bump_stop") {
        readBumpStop(map, force);
      } else if (type == "anti_roll_bar") {
        force.type = ForceType::AntiRollBar;
        force.at = readRef(map, "at");
        force.bodyA = kChassis;
        force.bodyB = force.at.body;
        force.stiffness = map.requireNumber("stiffness", "N/m", Range::NonNegative);
        if (!spec_.mirror) {
          map.error("an anti-roll bar joins the left and right sides, so the file needs mirror: true");
        }
        if (force.at.body == kChassis) {
          map.errorAt("at", "the bar must push on a moving part, not on the chassis");
        }
      } else if (type == "torsion_spring") {
        force.type = ForceType::TorsionSpring;
        readBodyPair(map, force.bodyA, force.bodyB);
        readAxis(map, true, force.axisFrom, force.axisTo);
        force.stiffness = map.requireNumber("stiffness", "N m/rad", Range::NonNegative);
        force.damping = map.number("damping", 0, Range::NonNegative);
        force.preload = map.number("preload", 0);
      } else {
        if (!type.empty()) {
          const std::vector<std::string> types{"spring_damper", "bump_stop", "anti_roll_bar",
                                               "torsion_spring"};
          map.errorAt("type", "unknown force type '" + type + "'" + didYouMean(type, types) +
                                  "; the types are " + joinNames(types));
        }
        continue;
      }
      map.finish();
      if (force.type != ForceType::AntiRollBar) {
        checkSides(map, force.mirror, force.bodyA, force.bodyB);
      }
      spec_.forces.push_back(force);
    }
  }

  void readSpringDamper(MapReader& map, ForceSpec& force) {
    force.type = ForceType::SpringDamper;
    force.from = readRef(map, "from");
    force.to = readRef(map, "to");
    force.bodyA = force.from.body;
    force.bodyB = force.to.body;
    checkSpan(map, force.from, force.to);

    const bool hasDamper = map.has("damper_curve") || map.has("bump_damping");
    if (map.has("spring_curve")) {
      if (map.has("stiffness")) {
        map.errorAt("stiffness", "give either 'stiffness' or 'spring_curve', not both");
      }
      force.springCurve = readCurve(map, "spring_curve", kMm, "[compression mm, force N]");
    } else if (map.has("stiffness") || !hasDamper) {
      force.stiffness = map.requireNumber("stiffness", "N/m", Range::NonNegative);
    }
    // A damper without a spring has no free length.
    const bool hasSpring = map.has("spring_curve") || map.has("stiffness");
    if (map.has("free_length") && map.has("preload")) {
      map.error("give either 'free_length' or 'preload', not both");
    } else if (hasSpring && !map.has("free_length") && !map.has("preload")) {
      map.error("missing 'free_length' (mm) or 'preload' (N at the design position)");
    }
    if (map.has("free_length")) force.freeLength = map.number("free_length", 1, Range::Positive) * kMm;
    if (map.has("preload")) {
      force.preload = map.number("preload", 0);
      if (!force.springCurve.empty()) {
        map.errorAt("preload", "'spring_curve' needs 'free_length' instead of 'preload'");
      } else if (force.stiffness <= 0 && *force.preload != 0) {
        map.errorAt("preload", "'preload' needs a 'stiffness' greater than zero");
      }
    }

    if (map.has("damper_curve")) {
      if (map.has("bump_damping") || map.has("rebound_damping")) {
        map.errorAt("damper_curve",
                    "give either 'damper_curve' or 'bump_damping'/'rebound_damping', not both");
      }
      force.damperCurve = readCurve(map, "damper_curve", 1.0, "[shortening speed m/s, force N]");
    }
    force.bumpDamping = map.number("bump_damping", 0, Range::NonNegative);
    force.reboundDamping = map.number("rebound_damping", force.bumpDamping, Range::NonNegative);
    force.damperLag = map.number("damper_lag", 0, Range::NonNegative) * 1e-3;
    if (map.has("damper_lag") && !hasDamper) {
      map.errorAt("damper_lag", "'damper_lag' has no effect without a damper");
    }
    if (map.has("quick_damper_curve")) {
      if (force.damperLag <= 0) {
        map.errorAt("quick_damper_curve", "'quick_damper_curve' needs a 'damper_lag', the time it lasts, in ms");
      }
      force.quickDamperCurve = readCurve(map, "quick_damper_curve", 1.0, "[shortening speed m/s, force N]");
    }
  }

  void readBumpStop(MapReader& map, ForceSpec& force) {
    force.type = ForceType::BumpStop;
    force.from = readRef(map, "from");
    force.to = readRef(map, "to");
    force.bodyA = force.from.body;
    force.bodyB = force.to.body;
    const auto length = checkSpan(map, force.from, force.to);
    if (map.has("curve")) {
      if (map.has("stiffness")) map.errorAt("stiffness", "give either 'stiffness' or 'curve', not both");
      force.stopCurve = readCurve(map, "curve", kMm, "[mm past the limit, force N]", true);
    } else {
      force.stiffness = map.requireNumber("stiffness", "N/m", Range::Positive);
    }
    force.damping = map.number("damping", 0, Range::NonNegative);
    if (map.has("min_length")) force.minLength = map.number("min_length", 1, Range::Positive) * kMm;
    if (map.has("max_length")) force.maxLength = map.number("max_length", 1, Range::Positive) * kMm;
    if (!force.minLength && !force.maxLength) {
      map.error("needs 'min_length' and/or 'max_length' (mm)");
    }
    if (map.has("solid_after")) {
      force.solidAfter = map.number("solid_after", 1, Range::Positive) * kMm;
      if (map.has("curve")) {
        map.errorAt("solid_after", "'solid_after' goes with 'stiffness'; a 'curve' says itself how hard the stop gets");
      }
    } else if (force.minLength) {
      force.solidAfter = std::min(force.solidAfter, 0.5 * *force.minLength);
    }
    if (force.minLength && force.maxLength && *force.minLength >= *force.maxLength) {
      map.errorAt("min_length", "'min_length' must be smaller than 'max_length'");
    } else if (length && ((force.minLength && *length < *force.minLength) ||
                          (force.maxLength && *length > *force.maxLength))) {
      map.warningAt("type", "the stop is already pressing at the design position (length " +
                                std::to_string(static_cast<int>(std::lround(*length / kMm))) + " mm)");
    }
  }

  void readSkids(MapReader& root) {
    const YAML::Node list = root.child("skids");
    if (!list.IsDefined()) return;
    if (!list.IsSequence()) {
      root.errorAt("skids", "'skids' must be a list, e.g. - {at: axle.diff, radius: 150}");
      return;
    }
    int index = 0;
    for (const auto& node : list) {
      SkidSpec skid;
      MapReader map(node, "skid " + std::to_string(++index), doc_.name, diag_);
      if (!map.valid()) continue;
      skid.line = map.line();
      skid.name = map.text("name", "skid" + std::to_string(index));
      map.rename("skid '" + skid.name + "'");
      if (!checkName(map, skid.name)) continue;
      skid.mirror = map.boolean("mirror", true);
      const bool ball = map.has("at"), bar = map.has("from") || map.has("to");
      if (ball == bar) {
        map.error("give either 'at' for a ball, or 'from' and 'to' for a bar");
      } else if (ball) {
        skid.from = skid.to = readRef(map, "at");
      } else {
        skid.from = readRef(map, "from");
        skid.to = readRef(map, "to");
        if (!skid.from.body.empty() && !skid.to.body.empty() && skid.from.body != skid.to.body) {
          map.errorAt("to", "both ends must be on the same part, not on '" + skid.from.body + "' and '" +
                                skid.to.body + "'");
        }
      }
      skid.radius = map.requireNumber("radius", "mm", Range::Positive) * kMm;
      map.finish();
      checkSides(map, skid.mirror, skid.from.body, skid.to.body);
      spec_.skids.push_back(skid);
    }
  }

  void readWheel(MapReader& root) {
    if (!root.has("wheel")) {
      root.error("missing 'wheel'");
      return;
    }
    MapReader map(root.child("wheel"), "wheel", doc_.name, diag_);
    if (!map.valid()) return;
    WheelSpec& w = spec_.wheel;
    w.line = map.line();
    w.body = map.requireText("body");
    checkBody(map, "body", w.body);
    if (w.body == kChassis) map.errorAt("body", "the wheel must be on a moving part, not the chassis");
    w.center = map.requireText("center");
    const bool centerOk = checkPoint(map, "center", w.center);
    w.radius = map.requireNumber("radius", "mm", Range::Positive) * kMm;
    w.width = map.requireNumber("width", "mm", Range::Positive) * kMm;
    if (map.has("rim_radius")) {
      w.rimRadius = map.number("rim_radius", 1, Range::Positive) * kMm;
      if (w.rimRadius >= w.radius) map.errorAt("rim_radius", "'rim_radius' must be smaller than the tire's 'radius'");
    }
    w.mass = map.number("mass", 20, Range::Positive);
    // Default: mass concentrated at 75% of the radius.
    w.spinInertia = map.number("spin_inertia", 0.5625 * w.mass * w.radius * w.radius, Range::Positive);
    w.camber = map.number("camber", 0) * kDeg;
    w.toe = map.number("toe", 0) * kDeg;
    if (std::abs(w.camber) > 45 * kDeg) map.errorAt("camber", "'camber' is in degrees, from -45 to 45");
    if (std::abs(w.toe) > 45 * kDeg) map.errorAt("toe", "'toe' is in degrees, from -45 to 45");
    const std::string reaction = map.text("drive_reaction", "chassis");
    if (reaction != "chassis" && reaction != "body") {
      map.errorAt("drive_reaction", "'drive_reaction' must be chassis or body");
    }
    w.driveReactsOnBody = reaction == "body";
    if (map.has("tire")) w.tire = readTire(map.child("tire"), doc_.name, diag_);
    map.finish();

    if (!centerOk) return;
    const Vec3 c = spec_.points.at(w.center);
    if (spec_.mirror && std::abs(c.y()) < kMinDistance) {
      map.errorAt("center", "the wheel is on the car's centre-line, so mirror: true would put two "
                            "wheels in the same place");
    }
    if (c.z() < w.radius * 0.5 || c.z() > w.radius * 1.5) {
      map.warningAt("center", "the wheel centre is " +
                                  std::to_string(static_cast<int>(std::lround(c.z() / kMm))) +
                                  " mm above the ground (z = 0) but the radius is " +
                                  std::to_string(static_cast<int>(std::lround(w.radius / kMm))) + " mm");
    }
  }

  // ---- checks ---------------------------------------------------------------

  bool checkName(MapReader& map, const std::string& name) {
    if (!isUsableName(name)) {
      if (map.has("name")) {
        map.errorAt("name", "'" + name + "' is not a usable name (use letters, digits, _ and -)");
      }
      return !map.has("name");
    }
    if (!elementNames_.insert(name).second) {
      map.errorAt("name", "the name '" + name + "' is already used");
    }
    return true;
  }

  // Distance between two referenced points, reporting a zero length.
  std::optional<double> checkSpan(MapReader& map, const PointRef& from, const PointRef& to) {
    if (from.point.empty() || to.point.empty()) return std::nullopt;
    if (from.body == to.body) {
      map.error("both ends are on '" + from.body + "', so it would do nothing");
      return std::nullopt;
    }
    const double length = (spec_.points.at(from.point) - spec_.points.at(to.point)).norm();
    if (length < kMinDistance) {
      map.error("both ends are in the same place, so it has no length");
      return std::nullopt;
    }
    return length;
  }

  // A part that is not mirrored can only touch things that exist once.
  void checkSides(MapReader& map, bool mirror, const std::string& a, const std::string& b) {
    if (!spec_.mirror || mirror) return;
    for (const auto& name : {a, b}) {
      const BodySpec* body = spec_.findBody(name);
      if (body && !body->shared) {
        map.errorAt("mirror", "with mirror: false it can only connect the chassis and bodies marked "
                              "shared: true, but '" + name + "' exists on both sides");
      }
    }
  }

  void checkUsage() {
    for (const auto& [name, position] : spec_.points) {
      if (!usedPoints_.count(name)) {
        diag_.warning(doc_.name, pointLines_[name], "points: '" + name + "' is never used");
      }
    }
    // Every body must be reachable from the chassis through joints.
    std::set<std::string> connected{kChassis};
    for (bool grew = true; grew;) {
      grew = false;
      for (const auto& j : spec_.joints) {
        const bool a = connected.count(j.bodyA) > 0, b = connected.count(j.bodyB) > 0;
        if (a != b) {
          connected.insert(a ? j.bodyB : j.bodyA);
          grew = true;
        }
      }
    }
    for (const auto& b : spec_.bodies) {
      if (!connected.count(b.name)) {
        diag_.error(doc_.name, b.line,
                    "body '" + b.name + "': no chain of joints connects it to the chassis");
      }
    }
  }

  const YamlDocument& doc_;
  Diagnostics& diag_;
  SuspensionSpec spec_;
  std::map<std::string, int> pointLines_;
  std::set<std::string> usedPoints_, usedBodies_, badPoints_, badBodies_, elementNames_;
};

}  // namespace

std::vector<std::string> tirePresetNames() {
  std::vector<std::string> out;
  for (const auto& t : tirePresets()) out.push_back(t.name);
  return out;
}

TireSpec readTire(const YAML::Node& node, const std::string& file, Diagnostics& diag) {
  const auto preset = [&](const std::string& name, int line) {
    for (const auto& t : tirePresets()) {
      if (t.name == name) return t;
    }
    diag.error(file, line, "wheel: there is no tire called '" + name + "'" +
                               didYouMean(name, tirePresetNames()) + "; the presets are " +
                               joinNames(tirePresetNames()));
    return TireSpec{};
  };
  if (node.IsScalar()) return preset(node.Scalar(), lineOf(node));

  MapReader map(node, "tire", file, diag);
  if (!map.valid()) return {};
  TireSpec t = preset(map.text("preset", "road_default"), map.lineOfKey("preset"));
  t.stiffness = map.number("stiffness", t.stiffness, Range::Positive);
  if (map.has("load_curve")) {
    if (map.has("stiffness")) map.errorAt("stiffness", "give either 'stiffness' or 'load_curve', not both");
    t.loadCurve = readCurve(map, "load_curve", kMm, "[squash mm, load N]", true);
  }
  t.damping = map.number("damping", t.damping, Range::NonNegative);
  t.friction = map.number("friction", t.friction, Range::NonNegative);
  if (map.has("side_friction")) t.sideFriction = map.number("side_friction", 0, Range::NonNegative);
  t.nominalLoad = map.number("nominal_load", t.nominalLoad, Range::Positive);
  t.loadSensitivity = map.number("load_sensitivity", t.loadSensitivity, Range::NonNegative);
  t.corneringStiffness = map.number("cornering_stiffness", t.corneringStiffness, Range::Positive);
  t.slipStiffness = map.number("slip_stiffness", t.slipStiffness, Range::Positive);
  t.camberStiffness = map.number("camber_stiffness", t.camberStiffness, Range::NonNegative);
  t.shape = map.number("shape", t.shape, Range::Positive);
  t.relaxationLength = map.number("relaxation_length", t.relaxationLength * 1000, Range::Positive) * kMm;
  t.rollingResistance = map.number("rolling_resistance", t.rollingResistance, Range::NonNegative);
  if (t.shape < 1 || t.shape > 1.9) map.errorAt("shape", "'shape' must be between 1 and 1.9");
  if (t.loadSensitivity > 0.5) {
    map.errorAt("load_sensitivity", "'load_sensitivity' must be between 0 and 0.5");
  }
  map.finish();
  return t;
}

std::optional<SuspensionSpec> loadSuspension(const YamlDocument& doc, Diagnostics& diag) {
  return Loader(doc, diag).run();
}

}  // namespace susp
