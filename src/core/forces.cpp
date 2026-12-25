#include "core/forces.hpp"

#include <algorithm>
#include <cmath>

namespace susp {

namespace {

// A damper's push at a shortening speed, and its slope.
std::pair<double, double> damperPush(const ForceSpec& s, double shortening) {
  if (!s.damperCurve.empty()) return {s.damperCurve.value(shortening), s.damperCurve.slope(shortening)};
  const double c = shortening > 0 ? s.bumpDamping : s.reboundDamping;
  return {c * shortening, c};
}

PushLaw springDamperPush(const ForceMount& m, double length, double speed, double settled) {
  const ForceSpec& s = m.spec;
  PushLaw law;
  const bool curved = !s.springCurve.empty();
  if (curved || s.stiffness > 0) {
    const double freeLength =
        s.freeLength ? *s.freeLength : m.designLength + s.preload.value_or(0) / s.stiffness;
    const double compression = freeLength - length;
    // A coil spring is not fastened at its ends, so it cannot pull.
    if (compression > 0) {
      law.force = curved ? s.springCurve.value(compression) : s.stiffness * compression;
      law.perLength = curved ? -s.springCurve.slope(compression) : -s.stiffness;
    }
  }
  if (s.damperLag <= 0) {
    const auto [push, slope] = damperPush(s, -speed);
    law.force += push;
    law.perSpeed = -slope;
    return law;
  }
  // The part of the speed the damper is used to follows the normal curve, and
  // the rest the quick one. That part is never more than the whole, nor the
  // other way, so the damper always resists.
  const double used = speed > 0 ? std::clamp(settled, 0.0, speed) : std::clamp(settled, speed, 0.0);
  const auto [push, slope] = damperPush(s, -used);
  law.force += push;
  if (used == speed) {
    law.perSpeed = -slope;
  } else if (!s.quickDamperCurve.empty()) {
    law.force += s.quickDamperCurve.value(-speed) - s.quickDamperCurve.value(-used);
    law.perSpeed = -s.quickDamperCurve.slope(-speed);
  }
  return law;
}

// Metal on metal, where a stop or a spring cannot be squeezed any further. The
// harder the hit, the more of its energy is lost.
PushLaw solidPush(double depth, double pressing) {  // m, and how fast that grows
  constexpr double stiffness = 2e7;  // N/m, typical of the places where parts bolt onto a body
  constexpr double loss = 0.2;       // s/m
  const double share = 1 + loss * pressing;
  if (depth <= 0 || share <= 0) return {};
  return {stiffness * depth * share, -stiffness * share, -stiffness * depth * loss};
}

PushLaw bumpStopPush(const ForceMount& m, double length, double speed) {
  const ForceSpec& s = m.spec;
  const auto press = [&](double depth, double pressing) {
    PushLaw law;
    if (s.stopCurve.empty()) {
      law = solidPush(depth - s.solidAfter, pressing);
      law.force += s.stiffness * depth;
      law.perLength -= s.stiffness;
    } else {
      law.force = s.stopCurve.value(depth);
      law.perLength = -s.stopCurve.slope(depth);
    }
    law.force += s.damping * pressing;
    law.perSpeed -= s.damping;
    return law.force > 0 ? law : PushLaw{};
  };
  if (s.minLength && length < *s.minLength) return press(*s.minLength - length, -speed);
  if (s.maxLength && length > *s.maxLength) {
    PushLaw law = press(length - *s.maxLength, speed);
    law.force = -law.force;
    return law;
  }
  return {};
}

}  // namespace

PushLaw evaluatePush(const ForceMount& mount, double length, double speed, double settled) {
  PushLaw law = mount.spec.type == ForceType::BumpStop ? bumpStopPush(mount, length, speed)
                                                       : springDamperPush(mount, length, speed, settled);
  // Coils or tubes meet before the two ends do. Without this, a hard hit could
  // push one end past the other and turn the suspension inside out.
  constexpr double closest = 0.25;  // of the design length
  const PushLaw solid = solidPush(closest * mount.designLength - length, -speed);
  law.force += solid.force;
  law.perLength += solid.perLength;
  law.perSpeed += solid.perSpeed;
  return law;
}

void followSpeed(const Assembly& assembly, const std::vector<ForceOutput>& outputs, double timeStep,
                 std::vector<double>& settled) {
  for (size_t i = 0; i < settled.size(); ++i) {
    const double lag = assembly.forces[i].spec.damperLag;
    if (lag > 0) settled[i] += (outputs[i].speed - settled[i]) * -std::expm1(-timeStep / lag);
  }
}

void applyForceElements(const Assembly& assembly, const std::vector<Pose>& poses,
                        const std::vector<double>& settled, StepEquations& equations,
                        std::vector<ForceOutput>& outputs) {
  static const Pose ground;
  const auto pose = [&](int body) -> const Pose& {
    return body == kGround ? ground : poses[static_cast<size_t>(body)];
  };
  const auto place = [&](const BodyPoint& p) { return pose(p.body).toWorld(p.local); };
  outputs.resize(assembly.forces.size());

  for (size_t i = 0; i < assembly.forces.size(); ++i) {
    const ForceMount& m = assembly.forces[i];
    ForceOutput& out = outputs[i];
    const Vec3 pa = place(m.a), pb = place(m.b);
    switch (m.spec.type) {
      case ForceType::SpringDamper:
      case ForceType::BumpStop: {
        const Vec3 gap = pb - pa;
        const double length = std::max(gap.norm(), 1e-6);
        const Vec3 n = gap / length;
        const double speed =
            n.dot(equations.pointVelocity(m.b.body, pb) - equations.pointVelocity(m.a.body, pa));
        const PushLaw law = evaluatePush(m, length, speed, settled[i]);
        out = {length, speed, law.force};
        if (law.force == 0 && law.perLength == 0 && law.perSpeed == 0) break;
        const Mat3 along = n * n.transpose();
        equations.addForce(m.a.body, pa, m.b.body, pb, law.force * n,
                           law.perLength * along + law.force / length * (Mat3::Identity() - along),
                           law.perSpeed * along, 0.5);
        break;
      }
      case ForceType::AntiRollBar: {
        // Twist: how much further the left end has risen than the right.
        const Pose& chassis = pose(assembly.chassis);
        const Vec3 up = chassis.R.col(2);
        const auto& bodies = assembly.system.bodies();
        const auto designHeight = [&](const BodyPoint& p) {
          return (p.local + bodies[static_cast<size_t>(p.body)].designCom).z();
        };
        const double twist =
            up.dot(pa - pb) - (designHeight(m.a) - designHeight(m.b));
        const std::vector<StepEquations::Part> parts{{m.a.body, pa, up},
                                                     {assembly.chassis, pa, -up},
                                                     {m.b.body, pb, -up},
                                                     {assembly.chassis, pb, up}};
        double speed = 0;
        for (const auto& p : parts) speed += p.direction.dot(equations.pointVelocity(p.body, p.point));
        out = {twist, speed, -m.spec.stiffness * twist};
        equations.addAlong(parts, out.force, -m.spec.stiffness, 0, 0.5);
        break;
      }
      case ForceType::TorsionSpring: {
        const Pose &a = pose(m.a.body), &b = pose(m.b.body);
        const Quat rel = a.q.conjugate() * b.q;
        const double angle = 2 * std::atan2(rel.vec().dot(m.axis), rel.w());
        const double wrapped = std::remainder(angle, 2 * kPi);
        const Vec3 axis = a.R * m.axis;
        const double speed =
            axis.dot(equations.angularVelocity(m.b.body) - equations.angularVelocity(m.a.body));
        const double torque =
            m.spec.preload.value_or(0) - m.spec.stiffness * wrapped - m.spec.damping * speed;
        out = {wrapped, speed, torque};
        const Mat3 along = axis * axis.transpose();
        equations.addTorque(m.a.body, m.b.body, torque * axis, -m.spec.stiffness * along,
                            -m.spec.damping * along, 0.5);
        break;
      }
    }
  }

  for (const auto& m : assembly.bushings) {
    const Pose &a = pose(m.bodyA), &b = pose(m.bodyB);
    const Vec3 pa = a.toWorld(m.localA), pb = b.toWorld(m.localB);
    const Vec3 u = a.R * m.axis;
    const Mat3 along = u * u.transpose(), across = Mat3::Identity() - along;
    // A little extra weight on the end of the step settles the very fast,
    // unimportant vibration of a light part on stiff rubber.
    constexpr double theta = 0.6;
    const Mat3 k = m.spec.axial * along + m.spec.radial * across;
    const Vec3 slip = equations.pointVelocity(m.bodyB, pb) - equations.pointVelocity(m.bodyA, pb);
    // Both sides are pushed at the same point, so no stray moment appears.
    equations.addForce(m.bodyA, pb, m.bodyB, pb, -(k * (pb - pa)) - m.spec.dampingTime * (k * slip), -k,
                       -m.spec.dampingTime * k, theta);
    const Mat3 kt = m.spec.twist * along + m.spec.tilt * across;
    if (kt.trace() > 0) {
      const Vec3 angle = a.R * rotationVector(a.q.conjugate() * b.q);
      const Vec3 rate = equations.angularVelocity(m.bodyB) - equations.angularVelocity(m.bodyA);
      equations.addTorque(m.bodyA, m.bodyB, -(kt * angle) - m.spec.dampingTime * (kt * rate), -kt,
                          -m.spec.dampingTime * kt, theta);
    }
  }
}

}  // namespace susp
