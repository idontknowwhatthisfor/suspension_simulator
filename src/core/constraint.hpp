// Joints, written as equations that must stay zero.
//
// Each constraint connects two bodies and gives, per equation:
//   error  how far the equation is from zero (m or rad)
//   rate   its explicit rate of change, for constraints that move with time
//   Ja, Jb how each body's velocity [linear, world | angular, body] changes it
// so that d(error)/dt = Ja * va + Jb * vb + rate.
#pragma once

#include <string>

#include "core/body.hpp"
#include "core/math.hpp"

namespace susp {

struct ConstraintRows {
  static constexpr int kMax = 6;
  Eigen::Matrix<double, kMax, 1> error, rate;
  Eigen::Matrix<double, kMax, 6> Ja, Jb;
};

class Constraint {
 public:
  Constraint(std::string name, int bodyA, int bodyB)
      : name(std::move(name)), bodyA(bodyA), bodyB(bodyB) {}
  virtual ~Constraint() = default;

  virtual int rows() const = 0;
  // Fills the first rows() rows. `out.rate` arrives as zero.
  virtual void evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const = 0;

  std::string name;
  int bodyA, bodyB;  // indices into System::bodies, or kGround
};

// Spherical, revolute, slider, cylindrical and fixed joints. Each combines a
// rule about position with a rule about rotation.
class JointConstraint : public Constraint {
 public:
  enum class Position { SamePoint, OnAxis };         // 3 or 2 equations
  enum class Rotation { Free, AboutAxis, Locked };   // 0, 2 or 3 equations

  JointConstraint(std::string name, int bodyA, int bodyB, const Vec3& localA, const Vec3& localB,
                  const Vec3& axis, Position position, Rotation rotation);

  int rows() const override;
  void evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const override;

  Vec3 localA, localB;  // the joint point in each body
  Vec3 axis;            // unit joint axis; the same in both bodies' axes
  Position position;
  Rotation rotation;

 private:
  Vec3 n1_, n2_;  // unit vectors that complete the axis to a right angle set
};

// A rigid, massless rod between two points. Its A end can be moved by a
// steering rack.
class LinkConstraint : public Constraint {
 public:
  LinkConstraint(std::string name, int bodyA, int bodyB, const Vec3& localA, const Vec3& localB,
                 double length);

  int rows() const override { return 1; }
  void evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const override;

  Vec3 localA, localB;
  double length;
  bool steered = false;
  Vec3 steerDirection = Vec3::UnitY();
  double steer = 0;      // m, rack travel
  double steerRate = 0;  // m/s
};

// Holds a point of B at a set distance along an axis of A. Used to push a
// wheel through its travel.
class AxisDrive : public Constraint {
 public:
  AxisDrive(std::string name, int bodyA, int bodyB, const Vec3& localA, const Vec3& localB,
            const Vec3& axis);

  int rows() const override { return 1; }
  void evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const override;

  Vec3 localA, localB, axis;
  double target = 0;      // m
  double targetRate = 0;  // m/s
};

// Holds chosen movements of a body relative to the world, like the rails of a
// test rig. Free movements are left alone.
class GuideConstraint : public Constraint {
 public:
  GuideConstraint(std::string name, int body) : Constraint(std::move(name), kGround, body) {}

  int rows() const override;
  void evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const override;

  bool holdPosition[3] = {false, false, false};  // x, y, z
  bool holdRotation[3] = {false, false, false};  // roll, pitch, yaw
  bool active = true;            // false lets everything go
  Vec3 position = Vec3::Zero();  // where held directions are held; may move
  Vec3 velocity = Vec3::Zero();
};

}  // namespace susp
