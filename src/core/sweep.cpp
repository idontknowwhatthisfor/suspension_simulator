#include "core/sweep.hpp"

#include <algorithm>
#include <memory>

namespace susp {

namespace {

// Largest change of input solved in one go. Small steps keep the solver on the
// same branch when a linkage could be assembled in more than one way.
constexpr double kSolveStep = 0.002;  // m

class Sweeper {
 public:
  Sweeper(Assembly& assembly, const SweepOptions& options)
      : assembly_(assembly), system_(assembly.system), options_(options) {
    joints_ = system_.constraints();
    for (const auto& w : assembly_.wheels) {
      const auto& chassis = system_.bodies()[static_cast<size_t>(assembly_.chassis)];
      drives_.push_back(std::make_unique<AxisDrive>("travel", assembly_.chassis, w.center.body,
                                                    w.designCenter - chassis.designCom,
                                                    w.center.local, Vec3::UnitZ()));
    }
    driven_ = joints_;
    for (const auto& d : drives_) driven_.push_back(d.get());
    for (const auto& f : assembly_.forces) {
      if (f.spec.type != ForceType::SpringDamper) continue;
      // Prefer a part with a spring over a bare damper.
      const bool sprung = f.spec.stiffness > 0 || !f.spec.springCurve.empty();
      for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
        const WheelMount& w = assembly_.wheels[i];
        if (w.suspension != f.suspension || (f.side != 0 && f.side != w.side)) continue;
        springs_.resize(assembly_.wheels.size(), nullptr);
        if (!springs_[i] || (sprung && !springIsSprung(i))) springs_[i] = &f;
      }
    }
    springs_.resize(assembly_.wheels.size(), nullptr);
    design_ = system_.designPoses();
  }

  SweepResult run() {
    SweepResult result;
    std::vector<double> inputs;
    const int n = std::max(2, options_.points);
    for (int i = 0; i < n; ++i) {
      double v = options_.from + (options_.to - options_.from) * i / (n - 1);
      if (std::abs(v) < 1e-9) v = 0;
      inputs.push_back(v);
    }

    // Start from the design position, moved to the held rack or travel, and
    // work outwards in both directions.
    std::vector<Pose> start = design_;
    if (!approachStart(start)) return result;
    result.low = result.high = 0;
    std::vector<SweepRow> below, above;
    std::vector<Pose> poses = start;
    double at = 0;
    for (auto it = inputs.rbegin(); it != inputs.rend(); ++it) {
      if (*it >= 0) continue;
      if (!advance(poses, at, *it)) {
        result.stoppedLow = true;
        break;
      }
      below.push_back(measure(*it, poses, result));
    }
    result.low = at;
    poses = start;
    at = 0;
    for (double v : inputs) {
      if (v < 0) continue;
      if (!advance(poses, at, v)) {
        result.stoppedHigh = true;
        break;
      }
      above.push_back(measure(v, poses, result));
    }
    result.high = at;
    result.rows.assign(below.rbegin(), below.rend());
    result.rows.insert(result.rows.end(), above.begin(), above.end());
    setRacks(0, 0);
    return result;
  }

 private:
  bool springIsSprung(size_t wheel) const {
    const ForceSpec& s = springs_[wheel]->spec;
    return s.stiffness > 0 || !s.springCurve.empty();
  }

  void setRacks(double travel, double rate) {
    for (size_t s = 0; s < assembly_.suspensions.size(); ++s) {
      assembly_.setRack(static_cast<int>(s), travel, rate);
    }
  }

  // How far each wheel follows the input: +1 with it, -1 against it, 0 not at all.
  double share(size_t wheel) const {
    switch (options_.mode) {
      case SweepMode::Heave: return 1;
      case SweepMode::Roll: return assembly_.wheels[wheel].side;
      case SweepMode::Single: return wheel == 0 ? 1 : 0;
      case SweepMode::Steer: return 0;
    }
    return 0;
  }

  void setInput(double value) {
    const bool steering = options_.mode == SweepMode::Steer;
    setRacks(steering ? value : options_.rack, 0);
    for (size_t i = 0; i < drives_.size(); ++i) {
      drives_[i]->target = steering ? options_.travel : value * share(i);
      drives_[i]->targetRate = 0;
    }
  }

  bool approachStart(std::vector<Pose>& poses) {
    const double held = options_.mode == SweepMode::Steer ? options_.travel : options_.rack;
    const int steps = 1 + static_cast<int>(std::abs(held) / kSolveStep);
    for (int i = 1; i <= steps; ++i) {
      setInput(0);
      const double part = held * i / steps;
      if (options_.mode == SweepMode::Steer) {
        for (auto& d : drives_) d->target = part;
      } else {
        setRacks(part, 0);
      }
      if (!solvePositions(system_, driven_, poses).converged) return false;
    }
    return true;
  }

  // Solves at one input value, rejecting sudden jumps to another assembly of
  // the same linkage.
  bool solveAt(double value, double change, std::vector<Pose>& poses) {
    setInput(value);
    std::vector<Pose> next = poses;
    if (!solvePositions(system_, driven_, next).converged) return false;
    const double limit = 0.002 + 15 * std::abs(change);
    for (size_t b = 0; b < poses.size(); ++b) {
      if ((next[b].p - poses[b].p).norm() > limit) return false;
      if (rotationVector(poses[b].q.conjugate() * next[b].q).norm() > 10 * limit) return false;
    }
    poses = next;
    return true;
  }

  // Moves from input `at` to `target`. When the linkage locks on the way,
  // returns false with `at` as far as it got.
  bool advance(std::vector<Pose>& poses, double& at, double target) {
    while (at != target) {
      double step = std::clamp(target - at, -kSolveStep, kSolveStep);
      double next = std::abs(target - at) <= kSolveStep ? target : at + step;
      if (solveAt(next, next - at, poses)) {
        at = next;
        continue;
      }
      // Close in on the point where it locks.
      for (int i = 0; i < 12; ++i) {
        step *= 0.5;
        if (solveAt(at + step, step, poses)) at += step;
      }
      return false;
    }
    return true;
  }

  struct Motion {
    Vec3 linear, angular;  // world axes
  };
  Motion motionOf(int body, const VecX& v, const std::vector<Pose>& poses) const {
    const int at = system_.offset(body);
    if (at < 0) return {Vec3::Zero(), Vec3::Zero()};
    return {v.segment<3>(at), poses[static_cast<size_t>(body)].R * v.segment<3>(at + 3)};
  }
  Vec3 pointVelocity(const BodyPoint& p, const VecX& v, const std::vector<Pose>& poses) const {
    const Motion m = motionOf(p.body, v, poses);
    if (p.body == kGround) return Vec3::Zero();
    return m.linear + m.angular.cross(poses[static_cast<size_t>(p.body)].R * p.local);
  }
  static Vec3 at(const BodyPoint& p, const std::vector<Pose>& poses) {
    return p.body == kGround ? p.local : poses[static_cast<size_t>(p.body)].toWorld(p.local);
  }

  // Direction from the wheel centre to the lowest point of the wheel.
  static Vec3 downInWheel(const Vec3& axis) {
    return -(Vec3::UnitZ() - axis.z() * axis).normalized();
  }

  SweepRow measure(double input, const std::vector<Pose>& poses, SweepResult& result) {
    setInput(input);
    SweepRow row;
    row.input = input;
    row.rack = options_.mode == SweepMode::Steer ? input : options_.rack;
    row.poses = poses;

    StackedConstraints stacked;
    stackConstraints(system_, joints_, poses, stacked);
    if (stacked.error.size()) {
      result.maxError = std::max(result.maxError, stacked.error.lpNorm<Eigen::Infinity>());
    }

    for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
      const WheelMount& w = assembly_.wheels[i];
      const Vec3 axis = poses[static_cast<size_t>(w.center.body)].R * w.axis;
      const Vec3 outboard = w.side * axis;
      const Vec3 center = at(w.center, poses);
      const Vec3 designContact = w.designCenter + w.spec.radius * downInWheel(w.axis);
      WheelGeometry g;
      g.travel = center.z() - w.designCenter.z();
      g.camber = -std::asin(std::clamp(outboard.z(), -1.0, 1.0));
      g.toe = std::atan2(outboard.x(), w.side * outboard.y());
      g.halfTrackChange =
          w.side * ((center + w.spec.radius * downInWheel(axis)).y() - designContact.y());
      g.wheelbaseChange = center.x() - w.designCenter.x();
      if (springs_[i]) {
        g.springLength = (at(springs_[i]->b, poses) - at(springs_[i]->a, poses)).norm();
      }
      row.wheels.push_back(g);
    }
    measureMotionRatios(poses, row);
    measureSteeringAxes(poses, row);
    row.rollCenter = rollCenter(poses);
    return row;
  }

  void measureMotionRatios(const std::vector<Pose>& poses, SweepRow& row) {
    // Push the wheels the way the sweep does (together, when only steering).
    const bool roll = options_.mode == SweepMode::Roll;
    for (size_t i = 0; i < drives_.size(); ++i) {
      drives_[i]->targetRate = roll ? assembly_.wheels[i].side : 1.0;
    }
    const VecX v = solveVelocities(system_, driven_, poses);
    for (size_t i = 0; i < drives_.size(); ++i) {
      if (springs_[i]) {
        const ForceMount& s = *springs_[i];
        const Vec3 along = (at(s.b, poses) - at(s.a, poses)).normalized();
        const double lengthRate =
            along.dot(pointVelocity(s.b, v, poses) - pointVelocity(s.a, v, poses));
        row.wheels[i].motionRatio = -lengthRate / drives_[i]->targetRate;
      }
    }
    for (auto& d : drives_) d->targetRate = 0;
  }

  // The steering axis is the line the wheel turns about when the rack moves
  // and the springs keep their length. It needs no physical kingpin.
  void measureSteeringAxes(const std::vector<Pose>& poses, SweepRow& row) {
    bool steered = false;
    for (const auto& s : assembly_.suspensions) steered |= !s.steerLinks.empty();
    if (!steered) return;

    std::vector<const Constraint*> held = joints_;
    std::vector<std::unique_ptr<LinkConstraint>> locks;
    for (size_t i = 0; i < drives_.size(); ++i) {
      if (springs_[i] && springIsSprung(i)) {
        const ForceMount& s = *springs_[i];
        locks.push_back(std::make_unique<LinkConstraint>("lock", s.a.body, s.b.body, s.a.local,
                                                         s.b.local, row.wheels[i].springLength));
        held.push_back(locks.back().get());
      } else {
        held.push_back(drives_[i].get());
      }
    }
    for (auto& s : assembly_.suspensions) {
      for (auto* link : s.steerLinks) link->steerRate = 1;
    }
    const VecX v = solveVelocities(system_, held, poses);
    for (auto& s : assembly_.suspensions) {
      for (auto* link : s.steerLinks) link->steerRate = 0;
    }
    for (size_t i = 0; i < drives_.size(); ++i) {
      const WheelMount& w = assembly_.wheels[i];
      if (assembly_.suspensions[static_cast<size_t>(w.suspension)].steerLinks.empty()) continue;
      Vec3 axis = motionOf(w.center.body, v, poses).angular;
      if (axis.norm() < 1e-9) continue;
      if (axis.z() < 0) axis = -axis;
      row.wheels[i].caster = std::atan2(-axis.x(), axis.z());
      row.wheels[i].kingpin = std::atan2(-w.side * axis.y(), axis.z());
    }
  }

  // Height of the point the chassis rolls about: where the ground would have
  // to pivot, seen from the chassis, for both contact points to follow it.
  double rollCenter(const std::vector<Pose>& poses) {
    if (assembly_.suspensions.size() != 1) return kNone;
    const size_t n = assembly_.wheels.size();
    for (size_t i = 0; i < n; ++i) drives_[i]->targetRate = assembly_.wheels[i].side;
    const VecX v = solveVelocities(system_, driven_, poses);
    for (auto& d : drives_) d->targetRate = 0;

    double sideways = 0, liftDifference = 0, spread = 0;
    for (size_t i = 0; i < n; ++i) {
      const WheelMount& w = assembly_.wheels[i];
      const Motion m = motionOf(w.center.body, v, poses);
      const Vec3 axis = poses[static_cast<size_t>(w.center.body)].R * w.axis;
      const Vec3 toContact = w.spec.radius * downInWheel(axis);
      // The lowest point does not turn with the wheel's rotation about its axle.
      const Vec3 tilt = m.angular - m.angular.dot(axis) * axis;
      const Vec3 velocity = pointVelocity(w.center, v, poses) + tilt.cross(toContact);
      sideways += velocity.y() / static_cast<double>(n);
      liftDifference += w.side * velocity.z();
      spread += w.side * (at(w.center, poses) + toContact).y();
    }
    if (std::abs(spread) < 1e-6 || std::abs(liftDifference) < 1e-9) return kNone;
    return sideways * spread / liftDifference;
  }

  Assembly& assembly_;
  const System& system_;
  SweepOptions options_;
  std::vector<const Constraint*> joints_, driven_;
  std::vector<std::unique_ptr<AxisDrive>> drives_;  // one per wheel
  std::vector<const ForceMount*> springs_;          // one per wheel, may be null
  std::vector<Pose> design_;
};

}  // namespace

SweepResult runSweep(Assembly& assembly, const SweepOptions& options) {
  return Sweeper(assembly, options).run();
}

SweepRow measureDesign(Assembly& assembly) {
  SweepOptions options;
  options.from = options.to = 0;
  options.points = 2;
  return runSweep(assembly, options).rows.at(0);
}

}  // namespace susp
