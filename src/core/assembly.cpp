#include "core/assembly.hpp"

#include "core/sweep.hpp"

#include <map>

namespace susp {

namespace {

Vec3 mirrored(const Vec3& v) { return {v.x(), -v.y(), v.z()}; }

struct MassProperties {
  double mass = 0;
  Vec3 com = Vec3::Zero();
  Mat3 inertia = Mat3::Zero();  // about com

  void add(double m, const Vec3& c, const Mat3& i) {
    const double total = mass + m;
    const Vec3 newCom = (mass * com + m * c) / total;
    const auto shifted = [&](double mi, const Vec3& ci, const Mat3& ii) -> Mat3 {
      const Vec3 d = ci - newCom;
      return ii + mi * (d.squaredNorm() * Mat3::Identity() - d * d.transpose());
    };
    inertia = (mass > 0 ? shifted(mass, com, inertia) : Mat3(Mat3::Zero())) + shifted(m, c, i);
    mass = total;
    com = newCom;
  }
};

// Points spread over the lower half of a skid, close enough together that only
// the tip of a rock could get between them.
std::vector<Vec3> skidSurface(const Vec3& from, const Vec3& to, double radius) {
  constexpr double spacing = 0.075;  // m
  constexpr double around = 75 * kDeg;
  std::vector<Vec3> out;
  const Vec3 along = to - from;
  if (along.norm() < 1e-6) {
    out.push_back(from - radius * Vec3::UnitZ());
    for (double tilt : {0.5 * around, around}) {
      for (int i = 0; i < 8; ++i) {
        const double turn = 0.25 * kPi * i;
        out.push_back(from + radius * Vec3(std::sin(tilt) * std::cos(turn), std::sin(tilt) * std::sin(turn),
                                           -std::cos(tilt)));
      }
    }
    return out;
  }
  const Vec3 u = along.normalized();
  const bool upright = std::abs(u.z()) > 0.95;  // has no lower side, so go all the way round
  const Vec3 down = upright ? anyPerpendicular(u) : Vec3((u.z() * u - Vec3::UnitZ()).normalized());
  const Vec3 side = u.cross(down);
  const int sections = std::max(1, static_cast<int>(std::ceil(along.norm() / spacing)));
  for (int i = 0; i <= sections; ++i) {
    for (double a : upright ? std::vector<double>{0, 0.5 * kPi, kPi, 1.5 * kPi}
                            : std::vector<double>{-around, 0, around}) {
      out.push_back(from + along * i / sections + radius * (std::cos(a) * down + std::sin(a) * side));
    }
  }
  return out;
}

class Builder {
 public:
  Builder(Assembly& assembly, const SuspensionSpec& spec, double axleX, std::string prefix,
          const BuildOptions& options)
      : out_(assembly), spec_(spec), axleX_(axleX), prefix_(std::move(prefix)), options_(options) {
    describedSide_ = spec.points.at(spec.wheel.center).y() < 0 ? -1 : 1;
    if (spec.mirror) {
      sides_ = {1, -1};  // left first
    } else {
      sides_ = {describedSide_};
    }
  }

  void run() {
    index_ = static_cast<int>(out_.suspensions.size());
    out_.suspensions.emplace_back();
    out_.suspensions.back().name = spec_.name;
    addBodies();
    for (const auto& joint : spec_.joints) {
      for (int side : sidesOf(joint.mirror)) addJoint(joint, side);
    }
    for (const auto& force : spec_.forces) {
      if (force.type == ForceType::AntiRollBar) {
        addAntiRollBar(force);
      } else {
        for (int side : sidesOf(force.mirror)) addForce(force, side);
      }
    }
    for (const auto& skid : spec_.skids) {
      for (int side : sidesOf(skid.mirror)) addSkid(skid, side);
    }
    addWheels();
  }

 private:
  std::vector<int> sidesOf(bool mirror) const {
    return mirror ? sides_ : std::vector<int>{describedSide_};
  }
  bool flipped(int side) const { return side != describedSide_; }

  // Part names carry their side only when there are two.
  std::string label(const std::string& name, int side) const {
    return prefix_ + name + (spec_.mirror ? (side > 0 ? "_L" : "_R") : "");
  }

  Vec3 point(const std::string& name, int side) const {
    const Vec3 p = spec_.points.at(name);
    return (flipped(side) ? mirrored(p) : p) + Vec3(axleX_, 0, 0);
  }

  // Shared bodies are stored once, under side 0.
  int bodyIndex(const std::string& name, int side) const {
    if (name == kChassis) return out_.chassis;
    const auto it = bodies_.find({name, side});
    return it != bodies_.end() ? it->second : bodies_.at({name, 0});
  }
  BodyPoint bodyPoint(int body, const Vec3& p) const {
    return {body, p - out_.system.bodies()[static_cast<size_t>(body)].designCom};
  }

  Vec3 wheelAxis(int side) const {
    // Spin axis pointing outboard, tilted by the static camber and toe, then
    // turned round so it points left on both sides.
    const double camber = spec_.wheel.camber, toe = spec_.wheel.toe;
    const Vec3 outboard(std::sin(toe) * std::cos(camber), side * std::cos(toe) * std::cos(camber),
                        -std::sin(camber));
    return side * outboard;
  }

  void addBodies() {
    for (const auto& body : spec_.bodies) {
      const bool once = body.shared || !spec_.mirror;
      for (int side : once ? std::vector<int>{describedSide_} : sides_) {
        MassProperties total;
        Mat3 inertia = body.inertia;
        Vec3 com = body.com;
        if (flipped(side)) {
          com = mirrored(com);
          const Mat3 flip = Vec3(1, -1, 1).asDiagonal();
          inertia = flip * inertia * flip;
        }
        total.add(body.mass, com + Vec3(axleX_, 0, 0), inertia);
        if (body.name == spec_.wheel.body) {
          // The wheel moves with this body in every way except spin, so it
          // adds its mass and its resistance to being tilted or turned.
          const WheelSpec& w = spec_.wheel;
          const double transverse = 0.5 * w.spinInertia + w.mass * w.width * w.width / 12.0;
          for (int wheelSide : once ? sides_ : std::vector<int>{side}) {
            const Vec3 axis = wheelAxis(wheelSide);
            total.add(w.mass, point(w.center, wheelSide),
                      transverse * (Mat3::Identity() - axis * axis.transpose()));
          }
        }
        Body b;
        b.name = body.shared ? prefix_ + body.name : label(body.name, side);
        b.mass = total.mass;
        b.inertia = total.inertia;
        b.designCom = total.com;
        bodies_[{body.name, once ? 0 : side}] = out_.system.addBody(b);
      }
    }
  }

  void addJoint(const JointSpec& joint, int side) {
    const int a = bodyIndex(joint.bodyA, side), b = bodyIndex(joint.bodyB, side);
    const std::string name = label(joint.name, side);

    if (joint.type == JointType::Link) {
      const Vec3 from = point(joint.from.point, side), to = point(joint.to.point, side);
      auto& link = out_.system.addConstraint<LinkConstraint>(
          name, a, b, bodyPoint(a, from).local, bodyPoint(b, to).local, (to - from).norm());
      if (joint.steer) {
        link.steered = true;
        link.steerDirection = joint.steerDirection;  // the rack moves both sides the same way
        out_.suspensions.back().steerLinks.push_back(&link);
      }
      out_.joints.push_back({name, joint.type, a, b, from, to, &link, index_});
      return;
    }

    const std::string& origin = joint.at.empty() ? joint.axisFrom : joint.at;
    const Vec3 p = point(origin, side);
    Vec3 axis = Vec3::UnitY();
    if (!joint.axisFrom.empty()) {
      axis = (point(joint.axisTo, side) - point(joint.axisFrom, side)).normalized();
    }
    const Vec3 localA = bodyPoint(a, p).local, localB = bodyPoint(b, p).local;
    const Vec3 end = joint.axisFrom.empty() || !joint.at.empty() ? p : point(joint.axisTo, side);
    out_.joints.push_back({name, joint.type, a, b, p, end, nullptr, index_});

    if (joint.type == JointType::Bushing && !options_.rigidBushings) {
      out_.bushings.push_back({name, a, b, localA, localB, axis, joint.bushing});
      return;
    }
    using P = JointConstraint::Position;
    using R = JointConstraint::Rotation;
    P position = P::SamePoint;
    R rotation = R::Free;
    switch (joint.type) {
      case JointType::Revolute: rotation = R::AboutAxis; break;
      case JointType::Cylindrical: position = P::OnAxis, rotation = R::AboutAxis; break;
      case JointType::Slider: position = P::OnAxis, rotation = R::Locked; break;
      case JointType::Fixed: rotation = R::Locked; break;
      default: break;  // spherical, and bushings treated as ball joints
    }
    out_.system.addConstraint<JointConstraint>(name, a, b, localA, localB, axis, position, rotation);
  }

  void addForce(const ForceSpec& force, int side) {
    ForceMount m;
    m.name = label(force.name, side);
    m.side = spec_.mirror && !force.mirror ? 0 : side;
    m.spec = force;
    m.suspension = index_;
    const int a = bodyIndex(force.bodyA, side), b = bodyIndex(force.bodyB, side);
    if (force.type == ForceType::TorsionSpring) {
      const Vec3 from = point(force.axisFrom, side), to = point(force.axisTo, side);
      m.a = bodyPoint(a, from);
      m.b = bodyPoint(b, from);
      // A mirrored rotation runs the other way about the mirrored axis;
      // reversing the axis keeps the file's signs valid on both sides.
      m.axis = (flipped(side) ? Vec3(from - to) : Vec3(to - from)).normalized();
    } else {
      const Vec3 from = point(force.from.point, side), to = point(force.to.point, side);
      m.a = bodyPoint(a, from);
      m.b = bodyPoint(b, to);
      m.designLength = (to - from).norm();
    }
    out_.forces.push_back(m);
  }

  void addAntiRollBar(const ForceSpec& force) {
    ForceMount m;
    m.name = prefix_ + force.name;
    m.spec = force;
    m.suspension = index_;
    m.a = bodyPoint(bodyIndex(force.at.body, 1), point(force.at.point, 1));
    m.b = bodyPoint(bodyIndex(force.at.body, -1), point(force.at.point, -1));
    out_.forces.push_back(m);
  }

  void addSkid(const SkidSpec& skid, int side) {
    const int body = bodyIndex(skid.from.body, side);
    const Vec3 from = point(skid.from.point, side), to = point(skid.to.point, side);
    // In the middle of a part that exists once, a skid is its own mirror image.
    const bool middle = std::abs(from.y()) < 1e-9 && std::abs(to.y()) < 1e-9;
    if (flipped(side) && middle && body == bodyIndex(skid.from.body, describedSide_)) return;
    out_.skids.push_back({label(skid.name, side), bodyPoint(body, from), bodyPoint(body, to), skid.radius});
    for (const Vec3& p : skidSurface(from, to, skid.radius)) out_.hardPoints.push_back({bodyPoint(body, p), true});
  }

  void addWheels() {
    for (int side : sides_) {
      WheelMount w;
      w.side = side;
      w.name = side > 0 ? "left" : "right";
      w.axis = wheelAxis(side);
      w.designCenter = point(spec_.wheel.center, side);
      w.center = bodyPoint(bodyIndex(spec_.wheel.body, side), w.designCenter);
      w.spec = spec_.wheel;
      w.suspension = index_;
      out_.suspensions.back().wheels.push_back(static_cast<int>(out_.wheels.size()));
      out_.wheels.push_back(w);
    }
  }

  Assembly& out_;
  const SuspensionSpec& spec_;
  double axleX_;
  std::string prefix_;
  BuildOptions options_;
  int describedSide_ = 1;  // the side the file gives coordinates for
  std::vector<int> sides_;
  int index_ = 0;
  std::map<std::pair<std::string, int>, int> bodies_;
};

}  // namespace

void Assembly::setRack(int suspension, double travel, double rate) {
  for (auto* link : suspensions[static_cast<size_t>(suspension)].steerLinks) {
    link->steer = travel;
    link->steerRate = rate;
  }
}

void addSuspension(Assembly& assembly, const SuspensionSpec& spec, double axleX,
                   const std::string& prefix, const BuildOptions& options) {
  Builder(assembly, spec, axleX, prefix, options).run();
}

Assembly buildFixedChassis(const SuspensionSpec& spec) {
  Assembly assembly;
  Body chassis;
  chassis.name = kChassis;
  chassis.fixed = true;
  assembly.chassis = assembly.system.addBody(chassis);
  addSuspension(assembly, spec, 0, "", {});
  return assembly;
}

Assembly buildTestRig(const SuspensionSpec& spec) {
  Assembly assembly;
  const int wheels = spec.mirror ? 2 : 1;
  const double halfTrack = std::abs(spec.points.at(spec.wheel.center).y());
  Body chassis;
  chassis.name = kChassis;
  chassis.mass = wheels * spec.rigSprungMass;
  chassis.designCom = Vec3(0, 0, spec.rigComHeight);
  // Only the roll inertia matters; the rails hold every other rotation.
  const double radius = 0.45 * std::max(halfTrack, 0.3);  // m, typical for a car body
  chassis.inertia = chassis.mass * radius * radius * Mat3::Identity();
  assembly.chassis = assembly.system.addBody(chassis);

  auto& guide = assembly.system.addConstraint<GuideConstraint>("rig", assembly.chassis);
  guide.holdPosition[0] = guide.holdPosition[1] = true;
  guide.holdRotation[0] = wheels == 1;
  guide.holdRotation[1] = guide.holdRotation[2] = true;
  guide.position = chassis.designCom;
  assembly.guide = &guide;

  addSuspension(assembly, spec, 0, "", {.rigidBushings = false});
  return assembly;
}

Assembly buildVehicle(const VehicleSpec& spec) {
  Assembly assembly;
  assembly.freeVehicle = true;
  Body chassis;
  chassis.name = kChassis;
  chassis.mass = spec.mass;
  chassis.designCom = spec.com;
  chassis.inertia = spec.inertia;
  assembly.chassis = assembly.system.addBody(chassis);

  auto& guide = assembly.system.addConstraint<GuideConstraint>("hold", assembly.chassis);
  guide.holdPosition[0] = guide.holdPosition[1] = true;
  guide.holdRotation[2] = true;
  guide.position = spec.com;
  assembly.guide = &guide;

  for (const auto& axle : spec.axles) {
    const size_t firstWheel = assembly.wheels.size();
    addSuspension(assembly, axle.suspension, axle.x, axle.name + "_", {.rigidBushings = false});
    for (size_t i = firstWheel; i < assembly.wheels.size(); ++i) {
      assembly.wheels[i].name = axle.name + " " + assembly.wheels[i].name;
    }
    SuspensionMount& mount = assembly.suspensions.back();
    mount.name = axle.name;
    mount.driveShare = axle.driveShare;
    mount.brakeShare = axle.brakeShare;
    if (axle.steerRatio != 0) {
      // Which way the rack must move for a left turn depends on the design, so
      // measure it: steer a fixed copy and see where the wheels point.
      Assembly fixed = buildFixedChassis(axle.suspension);
      SweepOptions o;
      o.mode = SweepMode::Steer;
      const double travel = spec.rackTravel * std::abs(axle.steerRatio);
      o.from = -travel;
      o.to = travel;
      o.points = 3;
      const SweepResult sweep = runSweep(fixed, o);
      const auto leftAngle = [&](const SweepRow& row) {
        double angle = 0;
        for (size_t i = 0; i < row.wheels.size(); ++i) angle -= fixed.wheels[i].side * row.wheels[i].toe;
        return angle / static_cast<double>(row.wheels.size());
      };
      const double turn = 0.5 * (leftAngle(sweep.rows.back()) - leftAngle(sweep.rows.front()));
      const double reached = 0.5 * (sweep.high - sweep.low);  // less than asked if the linkage locks
      const double direction = (turn >= 0 ? 1 : -1) * (axle.steerRatio > 0 ? 1 : -1);
      mount.fullLock = direction * reached;
      mount.fullLockAngle = std::abs(turn) * (axle.steerRatio > 0 ? 1 : -1);
    }
  }

  const SuspensionMount* firstDriven = nullptr;
  for (size_t i = 0; i < spec.axles.size(); ++i) {
    const SuspensionMount& axle = assembly.suspensions[i];
    if (spec.axles[i].locked) assembly.locks.push_back({{{axle.wheels[0], 1}, {axle.wheels[1], -1}}});
    if (!spec.centerLocked || axle.driveShare <= 0) continue;
    if (!firstDriven) {
      firstDriven = &axle;
      continue;
    }
    ShaftLock center;
    for (int w : firstDriven->wheels) center.ends.push_back({w, 1.0 / static_cast<double>(firstDriven->wheels.size())});
    for (int w : axle.wheels) center.ends.push_back({w, -1.0 / static_cast<double>(axle.wheels.size())});
    assembly.locks.push_back(center);
  }

  for (double x : {spec.bodyFront, spec.bodyFront - spec.bodySize.x()}) {
    for (double y : {-0.5, 0.5}) {
      for (double z : {spec.clearance, spec.bodySize.z()}) {
        const Vec3 corner(x, y * spec.bodySize.y(), z);
        assembly.hardPoints.push_back({{assembly.chassis, corner - spec.com}, false});
      }
    }
  }
  if (spec.skidPlate) {
    constexpr double spacing = 0.15;  // m
    const int nx = static_cast<int>(std::ceil(spec.bodySize.x() / spacing));
    const int ny = static_cast<int>(std::ceil(spec.bodySize.y() / spacing));
    for (int i = 0; i <= nx; ++i) {
      for (int j = 0; j <= ny; ++j) {
        const Vec3 p(spec.bodyFront - spec.bodySize.x() * i / nx, spec.bodySize.y() * (0.5 - 1.0 * j / ny), spec.clearance);
        assembly.hardPoints.push_back({{assembly.chassis, p - spec.com}, true});
      }
    }
  }
  for (const auto& s : spec.sensors) {
    assembly.sensors.push_back({s.name, {assembly.chassis, s.at - spec.com}, s.filter});
  }
  return assembly;
}

}  // namespace susp
