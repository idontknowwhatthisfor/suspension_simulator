#include "viewer/body_art.hpp"

#include <rlgl.h>

#include <vector>

namespace susp {

BodyArt::BodyArt(const VehicleSpec& v)
    : halfLength_(0.5 * v.bodySize.x()), halfWidth_(0.5 * v.bodySize.y()) {
  const double length = v.bodySize.x(), top = v.bodySize.z(), low = v.clearance, tall = top - low;
  middle_ = Vec3(v.bodyFront - 0.5 * length, 0, 0) - v.com;

  // Side view from the nose over the roof to the tail: share of the length
  // from the front, share of the height from the bottom.
  struct Point {
    double back, up;
  };
  const std::vector<Point> outline{{0.03, 0.00}, {0.00, 0.14}, {0.01, 0.36}, {0.05, 0.44}, {0.27, 0.54},
                                   {0.42, 0.97}, {0.50, 1.00}, {0.66, 0.99}, {0.86, 0.62}, {0.97, 0.58},
                                   {1.00, 0.48}, {1.00, 0.16}, {0.97, 0.00}};
  const double waist = 0.56;
  const auto place = [&](const Point& p, double side) -> Vec3 {
    // The cabin narrows above the waist.
    const double above = std::max(0.0, (p.up - waist) / (1 - waist));
    const double width = halfWidth_ * (1 - 0.24 * above);
    return Vec3(v.bodyFront - p.back * length, side * width, low + p.up * tall) - v.com;
  };
  MeshBuilder b;
  const auto flat = [&](const Vec3& p, const Vec3& q, const Vec3& r, const Vec3& outward) {
    Vec3 n = (q - p).cross(r - p).normalized();
    if (n.dot(outward) < 0) {
      b.triangle({p, r, q}, {-n, -n, -n});
    } else {
      b.triangle({p, q, r}, {n, n, n});
    }
  };
  const Vec3 inside = Vec3(v.bodyFront - 0.5 * length, 0, low + 0.3 * tall) - v.com;
  for (size_t i = 0; i < outline.size(); ++i) {
    const Point &p = outline[i], &q = outline[(i + 1) % outline.size()];
    const Vec3 pl = place(p, 1), pr = place(p, -1), ql = place(q, 1), qr = place(q, -1);
    const Vec3 outward = 0.25 * (pl + pr + ql + qr) - inside;
    flat(pl, pr, qr, outward);
    flat(pl, qr, ql, outward);
    // The sides, as a fan around a point at waist height.
    const Point center{0.5, 0.35};
    flat(place(center, 1), pl, ql, Vec3::UnitY());
    flat(place(center, -1), pr, qr, -Vec3::UnitY());
  }
  shell_ = b.upload();
}

BodyArt::~BodyArt() { UnloadMesh(shell_); }

void BodyArt::draw(Renderer& r, const Pose& chassis) const {
  rlDrawRenderBatchActive();
  rlDisableDepthMask();
  // The far side first, then the near side over it.
  rlEnableBackfaceCulling();
  rlSetCullFace(RL_CULL_FACE_FRONT);
  r.mesh(shell_, chassis.p, chassis.R, Vec3::Ones(), {96, 128, 168, 34});
  rlSetCullFace(RL_CULL_FACE_BACK);
  r.mesh(shell_, chassis.p, chassis.R, Vec3::Ones(), {120, 152, 192, 74});
  rlDisableBackfaceCulling();
  rlEnableDepthMask();
}

GroundShadow BodyArt::shadow(const Pose& chassis) const {
  GroundShadow s;
  s.center = chassis.toWorld(middle_);
  const Vec3 forward = chassis.R.col(0);
  s.yaw = std::atan2(forward.y(), forward.x());
  s.halfLength = 0.8 * halfLength_;
  s.halfWidth = 0.7 * halfWidth_;
  s.softness = 0.7;
  s.strength = 0.38;
  return s;
}

}  // namespace susp
