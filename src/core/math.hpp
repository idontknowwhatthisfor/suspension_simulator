// Vector types and small rotation helpers.
//
// Axes everywhere: x forward, y left, z up (right-handed). Units are SI
// inside the program; the file loaders convert mm to m.
#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <numbers>

namespace susp {

using Vec3 = Eigen::Vector3d;
using Mat3 = Eigen::Matrix3d;
using VecX = Eigen::VectorXd;
using MatX = Eigen::MatrixXd;
using Quat = Eigen::Quaterniond;

inline constexpr double kPi = std::numbers::pi;
inline constexpr double kGravity = 9.81;       // m/s^2
inline constexpr double kMm = 1e-3;            // metres in a millimetre
inline constexpr double kDeg = kPi / 180.0;    // radians in a degree

// skew(a) * b == a.cross(b)
inline Mat3 skew(const Vec3& v) {
  Mat3 m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}

// Quaternion for a rotation of |w| radians about the direction of w.
inline Quat quatFromRotationVector(const Vec3& w) {
  const double angle = w.norm();
  // sin(a/2)/a, with its series near zero.
  const double s = angle < 1e-8 ? 0.5 - angle * angle / 48.0 : std::sin(0.5 * angle) / angle;
  return Quat(std::cos(0.5 * angle), s * w.x(), s * w.y(), s * w.z()).normalized();
}

// Inverse of quatFromRotationVector, for angles up to pi.
inline Vec3 rotationVector(const Quat& q) {
  const double sign = q.w() < 0 ? -1.0 : 1.0;
  const Vec3 v = sign * q.vec();
  const double n = v.norm();
  if (n < 1e-10) return 2.0 * v;
  return v * (2.0 * std::atan2(n, sign * q.w()) / n);
}

// Some unit vector at right angles to u (which need not be normalised).
inline Vec3 anyPerpendicular(const Vec3& u) {
  const Vec3 a = u.cwiseAbs();
  const Vec3 other = a.x() <= a.y() && a.x() <= a.z() ? Vec3::UnitX()
                     : a.y() <= a.z()                 ? Vec3::UnitY()
                                                      : Vec3::UnitZ();
  return u.cross(other).normalized();
}

// Smooth 0-to-1 ramp for t in [0, 1].
inline double smoothstep(double t) {
  t = t < 0 ? 0 : (t > 1 ? 1 : t);
  return t * t * (3 - 2 * t);
}

}  // namespace susp
