#include "core/ground.hpp"

namespace susp {

WheelContact FlatGround::contact(const Vec3& center, const Vec3& axle, double radius, double) const {
  const Vec3 up = (Vec3::UnitZ() - axle.z() * axle).normalized();
  const Vec3 lowest = center - radius * up;
  WheelContact c;
  c.depth = std::max(0.0, -lowest.z());
  c.point = Vec3(lowest.x(), lowest.y(), 0);
  return c;
}

}  // namespace susp
