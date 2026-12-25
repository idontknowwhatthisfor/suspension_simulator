#pragma once

#include <string>

#include "core/math.hpp"

namespace susp {

inline constexpr int kGround = -1;  // body index meaning "fixed to the world"

// Where a body is: its centre of mass in the world, and its rotation. Every
// body has zero rotation at the design position, so body axes and vehicle axes
// coincide there.
struct Pose {
  Vec3 p = Vec3::Zero();
  Quat q = Quat::Identity();
  Mat3 R = Mat3::Identity();  // always matches q

  void setRotation(const Quat& rotation) {
    q = rotation.normalized();
    R = q.toRotationMatrix();
  }
  Vec3 toWorld(const Vec3& local) const { return p + R * local; }

  // Moves by a world-frame translation and a body-frame rotation vector.
  void advance(const Vec3& translation, const Vec3& rotation) {
    p += translation;
    setRotation(q * quatFromRotationVector(rotation));
  }
};

struct Body {
  std::string name;
  double mass = 1;                   // kg
  Mat3 inertia = Mat3::Identity();   // kg m^2 about the centre of mass, body axes
  Vec3 designCom = Vec3::Zero();     // centre of mass at the design position, m
  bool fixed = false;                // held still, e.g. the chassis during a sweep
};

}  // namespace susp
