// Draws an Assembly: bodies, joints, springs and wheels.
#pragma once

#include <vector>

#include "core/assembly.hpp"
#include "viewer/render.hpp"

namespace susp {

// Moves the whole model before drawing it.
struct Placement {
  Mat3 rotation = Mat3::Identity();
  Vec3 offset = Vec3::Zero();
  Vec3 operator()(const Vec3& p) const { return rotation * p + offset; }
};

enum class WheelStyle { Solid, SeeThrough, Hidden };

class SuspensionArt {
 public:
  explicit SuspensionArt(const Assembly& assembly);
  ~SuspensionArt();
  SuspensionArt(const SuspensionArt&) = delete;
  SuspensionArt& operator=(const SuspensionArt&) = delete;

  // `racks` holds the steering rack position of each suspension, `spin` the
  // rolled angle of each wheel.
  void draw(Renderer& r, const std::vector<Pose>& poses, const std::vector<double>& racks,
            const std::vector<double>& spin, const Placement& place, WheelStyle style) const;

  // Soft shadows for the wheels.
  std::vector<GroundShadow> shadows(const std::vector<Pose>& poses, const Placement& place) const;

 private:
  struct Tube {
    int body;
    Vec3 a, b;  // in body axes
    double radius;
    Color color;
  };
  struct WheelMeshes {
    Mesh tire, rim;
  };

  void shapeBody(int body);
  void shapeChassis(int suspension);
  BodyPoint fixedTo(int body, const Vec3& designPosition) const;

  const Assembly& assembly_;
  std::vector<Tube> tubes_;
  std::vector<WheelMeshes> wheels_;  // one per suspension
};

// Lowest point of a wheel, in the same axes as `poses`.
Vec3 lowestPoint(const WheelMount& wheel, const std::vector<Pose>& poses);

}  // namespace susp
