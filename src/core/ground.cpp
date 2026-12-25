#include "core/ground.hpp"

#include <algorithm>

namespace susp {

namespace {
constexpr double kSpokeStep = 2.5 * kDeg;
constexpr int kSpokesEachSide = 42;         // up to 105 degrees from straight down
constexpr double kSlices[3] = {-0.35, 0.0, 0.35};  // of the wheel's width
constexpr int kDepths = 400;
}  // namespace

std::optional<double> FlatGround::raycast(const Vec3& from, const Vec3& direction, double reach) const {
  if (from.z() <= 0) return 0;
  if (from.z() + reach * direction.z() > 0) return std::nullopt;
  return -from.z() / direction.z();
}

WheelProbe::WheelProbe(double radius, double width) : radius_(radius), width_(width) {
  for (int i = -kSpokesEachSide; i <= kSpokesEachSide; ++i) {
    cos_.push_back(std::cos(i * kSpokeStep));
    sin_.push_back(std::sin(i * kSpokeStep));
  }
  // The push of all spokes on flat ground, for turning any push into the depth
  // that would cause it there. This makes the tire's stiffness exactly the one
  // in the file.
  for (int k = 0; k < kDepths; ++k) {
    // Closely spaced near zero, where the push changes most sharply.
    const double part = static_cast<double>(k) / (kDepths - 1);
    const double depth = 0.95 * radius_ * part * part, height = radius_ - depth;
    double push = 0;
    for (double c : cos_) {
      if (c > 1e-3 && height / c < radius_) push += (radius_ - height / c) * c;
    }
    depths_.push_back(depth);
    push_.push_back(push);
  }
}

double WheelProbe::depthFromPush(double push) const {
  const auto it = std::lower_bound(push_.begin() + 1, push_.end() - 1, push);
  const size_t i = static_cast<size_t>(it - push_.begin());
  const double t = (push - push_[i - 1]) / (push_[i] - push_[i - 1]);
  return depths_[i - 1] + t * (depths_[i] - depths_[i - 1]);
}

WheelContact WheelProbe::find(const Ground& ground, const Vec3& center, const Vec3& axle) const {
  Vec3 up = Vec3::UnitZ() - axle.z() * axle;
  if (up.norm() < 1e-6) return {};  // lying flat on its side
  up.normalize();
  const Vec3 forward = axle.cross(up);

  WheelContact out;
  double total = 0, friction = 0, tilt = 0, span = 0;
  Vec3 push = Vec3::Zero(), point = Vec3::Zero();
  for (double share : kSlices) {
    const double offset = share * width_;
    const Vec3 middle = center + offset * axle;
    double alongUp = 0, alongForward = 0, deepest = 0;
    Vec3 deepestPoint = Vec3::Zero();
    for (size_t i = 0; i < cos_.size(); ++i) {
      const Vec3 spoke = sin_[i] * forward - cos_[i] * up;
      const std::optional<double> distance = ground.raycast(middle, spoke, radius_);
      if (!distance) continue;
      const double squash = radius_ - *distance;
      alongUp += squash * cos_[i];
      alongForward -= squash * sin_[i];
      if (squash > deepest) {
        deepest = squash;
        deepestPoint = middle + *distance * spoke;
      }
    }
    span += offset * offset;
    const double size = std::hypot(alongUp, alongForward);
    if (size <= 0) continue;
    const double depth = depthFromPush(size);
    const Vec3 direction = (alongUp * up + alongForward * forward) / size;
    total += depth;
    tilt += offset * depth;
    push += depth * direction;
    point += depth * (middle - (radius_ - depth) * direction);
    friction += depth * ground.frictionAt(deepestPoint);
  }
  if (total <= 0) return out;
  out.depth = total / 3;
  out.point = point / total;
  out.friction = friction / total;
  // The spokes only feel directions within the wheel's plane. Ground that is
  // higher under one edge of the tire than the other also pushes sideways,
  // e.g. when the wheel leans or the road slopes across.
  const double sideways = std::clamp(tilt / span, -1.0, 1.0);
  out.normal = (push.normalized() - sideways * axle).normalized();
  return out;
}

}  // namespace susp
