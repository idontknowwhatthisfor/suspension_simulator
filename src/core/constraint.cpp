#include "core/constraint.hpp"

namespace susp {

namespace {

// Row giving n . (velocity of a point fixed in a body), n in world axes.
Eigen::Matrix<double, 1, 6> pointRow(const Pose& pose, const Vec3& local, const Vec3& n) {
  Eigen::Matrix<double, 1, 6> row;
  row << n.transpose(), local.cross(pose.R.transpose() * n).transpose();
  return row;
}

// Row giving n . (angular velocity of a body), n in world axes.
Eigen::Matrix<double, 1, 6> spinRow(const Pose& pose, const Vec3& n) {
  Eigen::Matrix<double, 1, 6> row;
  row << 0, 0, 0, (pose.R.transpose() * n).transpose();
  return row;
}

}  // namespace

JointConstraint::JointConstraint(std::string name, int bodyA, int bodyB, const Vec3& localA,
                                 const Vec3& localB, const Vec3& axis, Position position,
                                 Rotation rotation)
    : Constraint(std::move(name), bodyA, bodyB),
      localA(localA),
      localB(localB),
      axis(axis.normalized()),
      position(position),
      rotation(rotation),
      n1_(anyPerpendicular(this->axis)),
      n2_(this->axis.cross(n1_)) {}

int JointConstraint::rows() const {
  const int forPosition = position == Position::SamePoint ? 3 : 2;
  const int forRotation = rotation == Rotation::Free ? 0 : rotation == Rotation::AboutAxis ? 2 : 3;
  return forPosition + forRotation;
}

void JointConstraint::evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const {
  const Vec3 gap = b.toWorld(localB) - a.toWorld(localA);
  int row = 0;

  if (position == Position::SamePoint) {
    for (int k = 0; k < 3; ++k, ++row) {
      const Vec3 e = Vec3::Unit(k);
      out.error[row] = gap[k];
      out.Jb.row(row) = pointRow(b, localB, e);
      out.Ja.row(row) = -pointRow(a, localA, e);
    }
  } else {
    // The point of B may only move along A's axis.
    for (const Vec3& n0 : {n1_, n2_}) {
      const Vec3 n = a.R * n0;
      out.error[row] = n.dot(gap);
      out.Jb.row(row) = pointRow(b, localB, n);
      out.Ja.row(row) = -pointRow(a, localA, n) + spinRow(a, n.cross(gap));
      ++row;
    }
  }

  if (rotation == Rotation::AboutAxis) {
    // A's axis must stay at right angles to two directions fixed in B.
    const Vec3 u = a.R * axis;
    for (const Vec3& n0 : {n1_, n2_}) {
      const Vec3 n = b.R * n0;
      const Vec3 c = n.cross(u);
      out.error[row] = u.dot(n);
      out.Jb.row(row) = spinRow(b, c);
      out.Ja.row(row) = -spinRow(a, c);
      ++row;
    }
  } else if (rotation == Rotation::Locked) {
    // Twice the vector part of the relative quaternion: the rotation error in
    // radians while it is small, and zero exactly when aligned.
    const Quat rel = a.q.conjugate() * b.q;
    const double sign = rel.w() < 0 ? -1.0 : 1.0;
    const Mat3 toError = sign * (rel.w() * Mat3::Identity() + skew(rel.vec()));
    out.error.segment<3>(row) = 2.0 * sign * rel.vec();
    out.Jb.block<3, 3>(row, 0).setZero();
    out.Ja.block<3, 3>(row, 0).setZero();
    out.Jb.block<3, 3>(row, 3) = toError;
    out.Ja.block<3, 3>(row, 3) = -toError * b.R.transpose() * a.R;
  }
}

LinkConstraint::LinkConstraint(std::string name, int bodyA, int bodyB, const Vec3& localA,
                               const Vec3& localB, double length)
    : Constraint(std::move(name), bodyA, bodyB), localA(localA), localB(localB), length(length) {}

void LinkConstraint::evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const {
  const Vec3 endA = localA + steer * steerDirection;
  const Vec3 span = b.toWorld(localB) - a.toWorld(endA);
  const double distance = span.norm();
  const Vec3 n = distance > 1e-12 ? Vec3(span / distance) : Vec3::UnitZ();
  out.error[0] = distance - length;
  out.rate[0] = -n.dot(a.R * steerDirection) * steerRate;
  out.Jb.row(0) = pointRow(b, localB, n);
  out.Ja.row(0) = -pointRow(a, endA, n);
}

AxisDrive::AxisDrive(std::string name, int bodyA, int bodyB, const Vec3& localA,
                     const Vec3& localB, const Vec3& axis)
    : Constraint(std::move(name), bodyA, bodyB),
      localA(localA),
      localB(localB),
      axis(axis.normalized()) {}

void AxisDrive::evaluate(const Pose& a, const Pose& b, ConstraintRows& out) const {
  const Vec3 gap = b.toWorld(localB) - a.toWorld(localA);
  const Vec3 n = a.R * axis;
  out.error[0] = n.dot(gap) - target;
  out.rate[0] = -targetRate;
  out.Jb.row(0) = pointRow(b, localB, n);
  out.Ja.row(0) = -pointRow(a, localA, n) + spinRow(a, n.cross(gap));
}

int GuideConstraint::rows() const {
  if (!active) return 0;
  int n = 0;
  for (int k = 0; k < 3; ++k) n += holdPosition[k] + holdRotation[k];
  return n;
}

void GuideConstraint::evaluate(const Pose&, const Pose& b, ConstraintRows& out) const {
  if (!active) return;
  int row = 0;
  for (int k = 0; k < 3; ++k) {
    if (!holdPosition[k]) continue;
    out.error[row] = b.p[k] - position[k];
    out.rate[row] = -velocity[k];
    out.Jb.row(row).setZero();
    out.Jb(row, k) = 1;
    ++row;
  }
  const double sign = b.q.w() < 0 ? -1.0 : 1.0;
  const Mat3 toError = sign * (b.q.w() * Mat3::Identity() + skew(b.q.vec()));
  for (int k = 0; k < 3; ++k) {
    if (!holdRotation[k]) continue;
    out.error[row] = 2.0 * sign * b.q.vec()[k];
    out.Jb.row(row) << 0, 0, 0, toError.row(k);
    ++row;
  }
}

}  // namespace susp
