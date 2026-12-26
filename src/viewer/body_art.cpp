#include "viewer/body_art.hpp"

#include <rlgl.h>

#include <iterator>
#include <vector>

namespace susp {

namespace {

void addQuad(MeshBuilder& b, const Vec3& p, const Vec3& q, const Vec3& r, const Vec3& s, const Vec3& outward) {
  Vec3 n = (q - p).cross(r - p).normalized();
  if (n.dot(outward) < 0) n = -n;
  b.triangle({p, q, r}, {n, n, n});
  b.triangle({p, r, s}, {n, n, n});
}

// A tube with rounded shading, long enough to close the corner with the next one.
void addTube(MeshBuilder& b, const Vec3& from, const Vec3& to, double radius) {
  constexpr int sides = 10;
  const Vec3 u = (to - from).normalized(), v = anyPerpendicular(u), w = u.cross(v);
  const Vec3 a = from - 0.5 * radius * u, c = to + 0.5 * radius * u;
  for (int i = 0; i < sides; ++i) {
    const double t0 = 2 * kPi * i / sides, t1 = 2 * kPi * (i + 1) / sides;
    const Vec3 n0 = std::cos(t0) * v + std::sin(t0) * w, n1 = std::cos(t1) * v + std::sin(t1) * w;
    b.triangle({a + radius * n0, a + radius * n1, c + radius * n1}, {n0, n1, n1});
    b.triangle({a + radius * n0, c + radius * n1, c + radius * n0}, {n0, n1, n0});
    b.triangle({a, a + radius * n1, a + radius * n0}, {-u, -u, -u});
    b.triangle({c, c + radius * n0, c + radius * n1}, {u, u, u});
  }
}

void addBox(MeshBuilder& b, const Vec3& low, const Vec3& high) {
  const Vec3 middle = 0.5 * (low + high), half = 0.5 * (high - low);
  for (int axis = 0; axis < 3; ++axis) {
    for (double side : {-1.0, 1.0}) {
      const Vec3 n = side * Vec3::Unit(axis);
      const Vec3 u = half[(axis + 1) % 3] * Vec3::Unit((axis + 1) % 3), v = half[(axis + 2) % 3] * Vec3::Unit((axis + 2) % 3);
      const Vec3 c = middle + half[axis] * n;
      addQuad(b, c - u - v, c + u - v, c + u + v, c - u + v, n);
    }
  }
}

}  // namespace

BodyArt::BodyArt(const VehicleSpec& v)
    : buggy_(v.buggy), halfLength_(0.5 * v.bodySize.x()), halfWidth_(0.5 * v.bodySize.y()) {
  middle_ = Vec3(v.bodyFront - halfLength_, 0, 0) - v.com;
  if (buggy_) {
    shapeBuggy(v);
  } else {
    shapeCar(v);
  }
}

// A roll cage of tubes, with the engine ahead of two seats.
void BodyArt::shapeBuggy(const VehicleSpec& v) {
  // Share of the length from the front, of the height from the bottom, and of
  // half the width.
  const auto place = [&](double back, double up, double side) -> Vec3 {
    return Vec3(v.bodyFront - back * v.bodySize.x(), side * halfWidth_, v.clearance + up * (v.bodySize.z() - v.clearance)) - v.com;
  };
  struct Node {
    double back, up, side;
  };
  enum { NoseLow, NoseTop, Tower, Dash, RoofFront, RoofRear, RearTower, TailTop, TailLow, FloorRear, FloorFront, FrontLow, Shoulder };
  const Node nodes[] = {{0.01, 0.12, 0.56}, {0.02, 0.36, 0.56}, {0.15, 0.61, 0.88}, {0.33, 0.65, 0.98}, {0.42, 0.98, 0.78},
                        {0.64, 0.98, 0.78}, {0.90, 0.61, 0.88}, {0.99, 0.47, 0.62}, {0.97, 0.18, 0.62}, {0.67, 0.02, 0.86},
                        {0.31, 0.02, 0.86}, {0.16, 0.05, 0.56}, {0.655, 0.56, 1.0}};
  constexpr int tubes[][2] = {
      {NoseLow, NoseTop},     {NoseTop, Tower},      {Tower, Dash},          {Dash, RoofFront},      {RoofFront, RoofRear},
      {RoofRear, RearTower},  {RearTower, TailTop},  {TailTop, TailLow},     {TailLow, FloorRear},   {FloorRear, FloorFront},
      {FloorFront, FrontLow}, {FrontLow, NoseLow},   {Dash, FloorFront},     {RoofRear, Shoulder},   {Shoulder, FloorRear},
      {Dash, Shoulder},       {FrontLow, Tower},     {Tower, FloorFront},    {Shoulder, RearTower},  {RearTower, FloorRear},
      {RearTower, TailLow},   {FloorFront, Shoulder}};
  constexpr double radius = 0.022;  // m
  const auto at = [&](int node, double side) { return place(nodes[node].back, nodes[node].up, side * nodes[node].side); };
  MeshBuilder frame;
  for (const auto& [from, to] : tubes) {
    for (double side : {-1.0, 1.0}) addTube(frame, at(from, side), at(to, side), radius);
  }
  for (int node = 0; node < static_cast<int>(std::size(nodes)); ++node) addTube(frame, at(node, -1), at(node, 1), radius);
  addTube(frame, at(RoofFront, 1), at(RoofRear, -1), radius);
  shell_ = frame.upload();

  MeshBuilder b;
  const auto box = [&](double back0, double back1, double up0, double up1, double side0, double side1) {
    const Vec3 p = place(back0, up0, side0), q = place(back1, up1, side1);
    addBox(b, p.cwiseMin(q), p.cwiseMax(q));
  };
  box(0.17, 0.30, 0.10, 0.46, -0.44, 0.44);  // engine
  box(0.18, 0.29, 0.46, 0.53, -0.38, -0.12);  // with a rocker cover on each side
  box(0.18, 0.29, 0.46, 0.53, 0.12, 0.38);
  box(0.30, 0.55, 0.05, 0.20, -0.20, 0.20);  // gearbox
  for (double side : {-1.0, 1.0}) {
    box(0.47, 0.60, 0.12, 0.24, side * 0.16, side * 0.84);  // seat
    box(0.60, 0.635, 0.12, 0.70, side * 0.16, side * 0.84);
  }
  box(0.70, 0.82, 0.24, 0.50, -0.55, 0.55);      // fuel tank
  box(0.31, 0.67, -0.005, 0.01, -0.86, 0.86);  // skid plate
  fittings_ = b.upload();
}

void BodyArt::shapeCar(const VehicleSpec& v) {
  const double length = v.bodySize.x(), top = v.bodySize.z(), low = v.clearance, tall = top - low;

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

BodyArt::~BodyArt() {
  UnloadMesh(shell_);
  if (buggy_) UnloadMesh(fittings_);
}

void BodyArt::draw(Renderer& r, const Pose& chassis) const {
  if (buggy_) {
    r.mesh(shell_, chassis.p, chassis.R, Vec3::Ones(), {62, 104, 160, 255});
    r.mesh(fittings_, chassis.p, chassis.R, Vec3::Ones(), {92, 98, 106, 255});
    return;
  }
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
