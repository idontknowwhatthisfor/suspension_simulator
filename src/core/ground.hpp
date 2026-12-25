// What the wheels roll on.
#pragma once

#include "core/math.hpp"

namespace susp {

// Where and how hard a wheel presses into the ground.
struct WheelContact {
  double depth = 0;                   // m the tire is squashed; 0 when airborne
  Vec3 point = Vec3::Zero();          // world, centre of the contact
  Vec3 normal = Vec3::UnitZ();        // direction the ground pushes
  double friction = 1;                // surface grip, multiplies the tire's own
};

class Ground {
 public:
  virtual ~Ground() = default;
  // Height of the surface, for placing vehicles and drawing.
  virtual double height(double x, double y) const = 0;
  // `axle` is the unit spin axis.
  virtual WheelContact contact(const Vec3& center, const Vec3& axle, double radius,
                               double width) const = 0;
};

// Level ground at z = 0.
class FlatGround : public Ground {
 public:
  double height(double, double) const override { return 0; }
  WheelContact contact(const Vec3& center, const Vec3& axle, double radius,
                       double width) const override;
};

}  // namespace susp
