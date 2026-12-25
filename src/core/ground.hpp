// What the wheels roll on.
#pragma once

#include <array>
#include <optional>
#include <vector>

#include "core/math.hpp"

namespace susp {

class Ground {
 public:
  virtual ~Ground() = default;
  // Height of the surface, for placing vehicles and drawing. Leaves out models
  // that can overhang.
  virtual double height(double x, double y) const = 0;
  // Distance to the first surface met by a ray, if that is within `reach`. A
  // ray that starts underground hits at once.
  virtual std::optional<double> raycast(const Vec3& from, const Vec3& direction, double reach) const = 0;
  virtual double frictionAt(const Vec3& point) const = 0;
};

// Level ground at z = 0.
class FlatGround : public Ground {
 public:
  explicit FlatGround(double friction = 1.0) : friction_(friction) {}
  double height(double, double) const override { return 0; }
  std::optional<double> raycast(const Vec3& from, const Vec3& direction, double reach) const override;
  double frictionAt(const Vec3&) const override { return friction_; }

 private:
  double friction_;
};

// Where and how hard a wheel presses into the ground.
struct WheelContact {
  double depth = 0;              // m the tire is squashed; 0 when airborne
  Vec3 point = Vec3::Zero();     // world, centre of the contact
  Vec3 normal = Vec3::UnitZ();   // direction the ground pushes
  double friction = 1;           // surface grip, multiplies the tire's own
};

// Feels the ground around a wheel with a fan of spokes, in three slices across
// its width. A spoke that reaches the ground early is squashed, and pushes back
// along itself. So a kerb pushes the wheel backwards as well as up, a pothole
// narrower than the tire is bridged, and a leaning wheel presses on its edge.
// The belt under the tread ties the spokes together: a dent draws in the tread
// beside it, so even a narrow obstacle carries a good share of the load.
class WheelProbe {
 public:
  WheelProbe(double radius, double width);
  // `axle` is the unit spin axis.
  WheelContact find(const Ground& ground, const Vec3& center, const Vec3& axle) const;

  // Length of tread that rests on flat ground when squashed by `depth`.
  double footprint(double depth) const;

 private:
  using Dents = std::array<double, 85>;  // m each spoke is squashed, from back to front
  void drawIn(Dents& dents) const;
  double depthFromPush(double push) const;

  double radius_, width_;
  std::vector<double> cos_, sin_;  // spoke angles from straight down
  std::vector<double> depths_, push_;  // total push at a range of depths on flat ground
};

}  // namespace susp
