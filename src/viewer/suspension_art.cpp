#include "viewer/suspension_art.hpp"

#include <rlgl.h>

#include <algorithm>
#include <limits>

#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr double kSame = 1e-3;  // m; points closer than this are one point

void addUnique(std::vector<Vec3>& points, const Vec3& p) {
  for (const auto& q : points) {
    if ((p - q).norm() < kSame) return;
  }
  points.push_back(p);
}

Vec3 closestOnSegment(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 ab = b - a;
  const double t = std::clamp((p - a).dot(ab) / std::max(ab.squaredNorm(), 1e-12), 0.0, 1.0);
  return a + t * ab;
}

bool hasAxis(JointType t) {
  return t == JointType::Revolute || t == JointType::Cylindrical || t == JointType::Slider;
}

// The blocks of an off-road tread: a staggered row down the middle, and one on
// each shoulder that wraps on to the sidewall.
void addLugs(MeshBuilder& b, double base, double radius, double width) {
  constexpr int count = 20;
  const double w = 0.5 * width, pitch = 2 * kPi / count;
  const auto block = [&](double angle, double y0, double y1, double drop) {
    // Corners as (across, around, outwards), each 0 or 1. The outer end of a
    // shoulder block sits `drop` lower.
    const auto corner = [&](int across, int around, int out) -> Vec3 {
      const double a = angle + (around ? 0.27 : -0.27) * pitch;
      const double r = (out ? radius : base - 0.01) - (across ? drop : 0);
      return {r * std::cos(a), across ? y1 : y0, r * std::sin(a)};
    };
    const auto face = [&](const Vec3& p, const Vec3& q, const Vec3& r, const Vec3& s, const Vec3& outward) {
      Vec3 n = (q - p).cross(r - p).normalized();
      if (n.dot(outward) < 0) n = -n;
      b.triangle({p, q, r}, {n, n, n});
      b.triangle({p, r, s}, {n, n, n});
    };
    const Vec3 up(std::cos(angle), 0, std::sin(angle)), round(-up.z(), 0, up.x());
    face(corner(0, 0, 1), corner(1, 0, 1), corner(1, 1, 1), corner(0, 1, 1), up);
    face(corner(0, 0, 0), corner(1, 0, 0), corner(1, 0, 1), corner(0, 0, 1), -round);
    face(corner(0, 1, 0), corner(1, 1, 0), corner(1, 1, 1), corner(0, 1, 1), round);
    face(corner(0, 0, 0), corner(0, 1, 0), corner(0, 1, 1), corner(0, 0, 1), Vec3(0, y0 - y1, 0));
    face(corner(1, 0, 0), corner(1, 1, 0), corner(1, 1, 1), corner(1, 0, 1), Vec3(0, y1 - y0, 0));
  };
  for (int i = 0; i < count; ++i) {
    const double at = i * pitch;
    block(at, -0.05 * w, 0.40 * w, 0);
    block(at + 0.5 * pitch, 0.05 * w, -0.40 * w, 0);
    block(at + 0.5 * pitch, 0.50 * w, 1.02 * w, 0.030);
    block(at, -0.50 * w, -1.02 * w, 0.030);
  }
}

Mesh makeTire(double outside, double rim, double width) {
  // Tires with a tall sidewall are made for rough ground.
  const bool lugs = outside - rim > 0.45 * outside;
  const double radius = lugs ? outside - 0.018 : outside;
  const double h = radius - rim, w = 0.5 * width;
  MeshBuilder b;
  if (lugs) addLugs(b, radius, outside, width);
  b.revolve({{rim, -0.80 * w},
             {rim + 0.12 * h, -0.95 * w},
             {rim + 0.50 * h, -w},
             {rim + 0.85 * h, -0.93 * w},
             {radius - 0.03 * h, -0.78 * w},
             {radius, -0.60 * w},
             {radius, 0.60 * w},
             {radius - 0.03 * h, 0.78 * w},
             {rim + 0.85 * h, 0.93 * w},
             {rim + 0.50 * h, w},
             {rim + 0.12 * h, 0.95 * w},
             {rim, 0.80 * w}},
            56);
  return b.upload();
}

// Rim with five spokes near its +y face.
Mesh makeRim(double rim, double width) {
  const double w = 0.5 * width;
  MeshBuilder b;
  b.revolve({{rim, 0.80 * w}, {0.94 * rim, 0.72 * w}, {0.90 * rim, 0}, {0.94 * rim, -0.72 * w},
             {rim, -0.80 * w}},
            48);
  const double front = 0.55 * w, back = 0.38 * w;
  for (int i = 0; i < 5; ++i) {
    const double angle = 2 * kPi * i / 5;
    const Vec3 along(std::cos(angle), 0, std::sin(angle)), across(-std::sin(angle), 0, std::cos(angle));
    const auto corner = [&](double r, double side, double y) -> Vec3 {
      return r * along + side * across + Vec3(0, y, 0);
    };
    const double r0 = 0.12 * rim, r1 = 0.93 * rim, s0 = 0.13 * rim, s1 = 0.08 * rim;
    const Vec3 up = Vec3::UnitY();
    const auto quad = [&](const Vec3& p, const Vec3& q, const Vec3& r, const Vec3& s, const Vec3& n) {
      b.triangle({p, q, r}, {n, n, n});
      b.triangle({p, r, s}, {n, n, n});
    };
    quad(corner(r0, s0, front), corner(r1, s1, front), corner(r1, -s1, front), corner(r0, -s0, front), up);
    quad(corner(r0, -s0, back), corner(r1, -s1, back), corner(r1, s1, back), corner(r0, s0, back), -up);
    quad(corner(r0, s0, back), corner(r1, s1, back), corner(r1, s1, front), corner(r0, s0, front), across);
    quad(corner(r0, -s0, front), corner(r1, -s1, front), corner(r1, -s1, back), corner(r0, -s0, back), -across);
  }
  return b.upload();
}

}  // namespace

Vec3 lowestPoint(const WheelMount& wheel, const std::vector<Pose>& poses) {
  const Pose& p = poses[static_cast<size_t>(wheel.center.body)];
  const Vec3 axis = p.R * wheel.axis;
  const Vec3 up = (Vec3::UnitZ() - axis.z() * axis).normalized();
  return p.toWorld(wheel.center.local) - wheel.spec.radius * up;
}

SuspensionArt::SuspensionArt(const Assembly& assembly) : assembly_(assembly) {
  for (size_t b = 0; b < assembly.system.bodies().size(); ++b) {
    if (static_cast<int>(b) != assembly.chassis) shapeBody(static_cast<int>(b));
  }
  for (const auto& s : assembly.skids) tubes_.push_back({s.from.body, s.from.local, s.to.local, s.radius, theme::kPart});
  for (size_t s = 0; s < assembly.suspensions.size(); ++s) {
    shapeChassis(static_cast<int>(s));
    const WheelSpec& w = assembly.wheels[static_cast<size_t>(assembly.suspensions[s].wheels[0])].spec;
    const double rim = w.radius - w.sidewall();
    wheels_.push_back({makeTire(w.radius, rim, w.width), makeRim(rim, w.width)});
  }
}

SuspensionArt::~SuspensionArt() {
  for (auto& w : wheels_) {
    UnloadMesh(w.tire);
    UnloadMesh(w.rim);
  }
}

BodyPoint SuspensionArt::fixedTo(int body, const Vec3& p) const {
  return {body, p - assembly_.system.bodies()[static_cast<size_t>(body)].designCom};
}

// Works out tubes that join a body's attachment points into one plausible part.
void SuspensionArt::shapeBody(int body) {
  std::vector<Vec3> points;
  std::vector<std::pair<Vec3, Vec3>> axes;      // pivots about which this body swings
  std::vector<std::pair<Vec3, Vec3>> kingpins;  // pivots about which something swings on it
  std::vector<std::pair<Vec3, int>> hubs;       // wheel centres, moved to the rim's inner side
  for (const auto& j : assembly_.joints) {
    if (j.bodyA != body && j.bodyB != body) continue;
    if (j.type == JointType::Link) {
      if (j.link->steered && j.bodyA == body) continue;  // held by the ram, drawn separately
      addUnique(points, j.bodyA == body ? j.from : j.to);
      continue;
    }
    addUnique(points, j.from);
    if (j.type == JointType::Revolute && (j.to - j.from).norm() > kSame) {
      addUnique(points, j.to);
      const bool onChassis = j.bodyA == assembly_.chassis || j.bodyB == assembly_.chassis;
      (onChassis ? axes : kingpins).emplace_back(j.from, j.to);
    }
  }
  for (const auto& f : assembly_.forces) {
    if (f.spec.type == ForceType::TorsionSpring) continue;
    const auto& bodies = assembly_.system.bodies();
    for (const BodyPoint* end : {&f.a, &f.b}) {
      if (end->body == body) addUnique(points, end->local + bodies[static_cast<size_t>(body)].designCom);
    }
  }
  for (const auto& w : assembly_.wheels) {
    if (w.center.body != body) continue;
    const Vec3 hub = w.designCenter - w.side * 0.38 * w.spec.width * w.axis;
    hubs.emplace_back(hub, w.side);
  }

  std::vector<std::pair<Vec3, Vec3>> drawn;
  const auto add = [&](const Vec3& a, const Vec3& b, double radius) {
    if ((a - b).norm() < kSame) return;
    drawn.emplace_back(a, b);
    tubes_.push_back({body, fixedTo(body, a).local, fixedTo(body, b).local, radius, theme::kPart});
  };

  double radius = 0.012;
  if (hubs.size() == 2) {
    add(hubs[0].first, hubs[1].first, 0.036);  // solid axle
    radius = 0.017;
  } else if (hubs.empty() && kingpins.size() == 2) {
    // A solid axle whose wheels steer: a beam between the kingpins.
    add(0.5 * (kingpins[0].first + kingpins[0].second), 0.5 * (kingpins[1].first + kingpins[1].second), 0.036);
    for (const auto& [p, q] : kingpins) add(p, q, 0.026);
    radius = 0.017;
  } else if (!axes.empty()) {
    // An arm: from both ends of its pivot to the point farthest from it.
    const auto [p, q] = axes[0];
    if (hubs.size() == 1) points.push_back(hubs[0].first);
    const auto reach = [&](const Vec3& v) { return (v - closestOnSegment(v, p, q)).norm(); };
    const Vec3 tip = *std::max_element(points.begin(), points.end(), [&](const Vec3& a, const Vec3& b) {
      return reach(a) < reach(b);
    });
    radius = hubs.empty() ? 0.014 : 0.024;
    add(p, tip, radius);
    add(q, tip, radius);
    if (reach(tip) > 0.12) add(p, q, 0.8 * radius);
  } else if (hubs.size() == 1) {
    // An upright: a star from the wheel hub.
    radius = 0.018;
    for (const auto& p : points) add(hubs[0].first, p, radius);
  } else if (points.size() >= 2) {
    // Anything else: a bar between its two farthest points.
    size_t a = 0, b = 1;
    for (size_t i = 0; i < points.size(); ++i) {
      for (size_t j = i + 1; j < points.size(); ++j) {
        if ((points[i] - points[j]).norm() > (points[a] - points[b]).norm()) a = i, b = j;
      }
    }
    add(points[a], points[b], radius);
  }
  // Join whatever is left to the nearest part already drawn.
  for (const auto& p : points) {
    double best = std::numeric_limits<double>::infinity();
    Vec3 at = p;
    for (const auto& [a, b] : drawn) {
      const Vec3 c = closestOnSegment(p, a, b);
      if ((c - p).norm() < best) best = (c - p).norm(), at = c;
    }
    if (std::isfinite(best) && best > 0.006) add(at, p, 0.8 * radius);
  }
}

// A light frame through the points where a suspension meets the chassis.
void SuspensionArt::shapeChassis(int suspension) {
  std::vector<Vec3> points;
  for (const auto& j : assembly_.joints) {
    if (j.suspension != suspension || (j.bodyA != assembly_.chassis && j.bodyB != assembly_.chassis)) {
      continue;
    }
    if (j.type == JointType::Link) {
      if (j.link->steered) continue;  // held by the rack, drawn separately
      addUnique(points, j.bodyA == assembly_.chassis ? j.from : j.to);
    } else {
      addUnique(points, j.from);
      if (hasAxis(j.type)) addUnique(points, j.to);
    }
  }
  const Vec3& com = assembly_.system.bodies()[static_cast<size_t>(assembly_.chassis)].designCom;
  for (const auto& f : assembly_.forces) {
    if (f.suspension != suspension || f.spec.type == ForceType::TorsionSpring) continue;
    for (const BodyPoint* end : {&f.a, &f.b}) {
      if (end->body == assembly_.chassis) addUnique(points, end->local + com);
    }
  }
  // Shortest set of tubes that connects them all.
  std::vector<Vec3> joined;
  if (!points.empty()) {
    joined.push_back(points.back());
    points.pop_back();
  }
  while (!points.empty()) {
    size_t from = 0, to = 0;
    double best = std::numeric_limits<double>::infinity();
    for (size_t i = 0; i < joined.size(); ++i) {
      for (size_t j = 0; j < points.size(); ++j) {
        const double d = (joined[i] - points[j]).norm();
        if (d < best) best = d, from = i, to = j;
      }
    }
    tubes_.push_back({assembly_.chassis, joined[from] - com, points[to] - com, 0.011, theme::kFrame});
    joined.push_back(points[to]);
    points.erase(points.begin() + static_cast<long>(to));
  }
}

void SuspensionArt::draw(Renderer& r, const std::vector<Pose>& poses, const std::vector<double>& racks,
                         const std::vector<double>& spin, const Placement& place,
                         WheelStyle style) const {
  const auto& bodies = assembly_.system.bodies();
  const auto pose = [&](int body) -> const Pose& { return poses[static_cast<size_t>(body)]; };
  const auto onBody = [&](int body, const Vec3& design) {
    return place(pose(body).toWorld(design - bodies[static_cast<size_t>(body)].designCom));
  };
  const auto at = [&](const BodyPoint& p) { return place(pose(p.body).toWorld(p.local)); };

  for (const auto& t : tubes_) {
    const Vec3 a = place(pose(t.body).toWorld(t.a)), b = place(pose(t.body).toWorld(t.b));
    r.rod(a, b, t.radius, t.color);
    r.ball(a, t.radius, t.color);
    r.ball(b, t.radius, t.color);
  }

  std::vector<std::vector<Vec3>> rackEnds(assembly_.suspensions.size()), ramEnds = rackEnds;
  for (const auto& j : assembly_.joints) {
    if (j.type == JointType::Link) {
      Vec3 a = j.from;
      if (j.link->steered) a += racks[static_cast<size_t>(j.suspension)] * j.link->steerDirection;
      const Vec3 p = onBody(j.bodyA, a), q = onBody(j.bodyB, j.to);
      r.rod(p, q, 0.009, j.link->steered ? theme::kSteering : theme::kLink);
      r.ball(p, 0.015, theme::kJoint);
      r.ball(q, 0.015, theme::kJoint);
      if (j.link->steered) rackEnds[static_cast<size_t>(j.suspension)].push_back(p);
      // On an axle, the rod runs through a hydraulic cylinder that stays put.
      if (j.link->steered && j.bodyA != assembly_.chassis) {
        ramEnds[static_cast<size_t>(j.suspension)].push_back(onBody(j.bodyA, j.from));
      }
    } else if (j.type == JointType::Revolute || j.type == JointType::Cylindrical) {
      const Vec3 p = onBody(j.bodyA, j.from), q = onBody(j.bodyA, j.to);
      const Vec3 along = (q - p).normalized();
      const double half = std::min(0.018, 0.25 * (q - p).norm());
      r.rod(p - half * along, p + half * along, 0.021, theme::kJoint);
      r.rod(q - half * along, q + half * along, 0.021, theme::kJoint);
    } else if (j.type != JointType::Slider) {
      r.ball(onBody(j.bodyA, j.from), 0.021, theme::kJoint);
    }
  }
  for (const auto& ends : rackEnds) {
    if (ends.size() == 2) r.rod(ends[0], ends[1], 0.013, theme::kFrame);
  }
  for (const auto& ends : ramEnds) {
    if (ends.size() != 2) continue;
    const Vec3 inset = 0.22 * (ends[1] - ends[0]);
    r.rod(ends[0] + inset, ends[1] - inset, 0.030, theme::kDamper);
  }

  for (const auto& f : assembly_.forces) {
    if (f.spec.type == ForceType::SpringDamper) {
      const Vec3 a = at(f.a), b = at(f.b);
      const Vec3 up = (a - b).normalized();
      const bool spring = f.spec.stiffness > 0 || !f.spec.springCurve.empty();
      const bool damper = f.spec.bumpDamping > 0 || f.spec.reboundDamping > 0 || !f.spec.damperCurve.empty();
      if (damper) {
        const double tube = 0.52 * f.designLength;
        r.rod(b, b + tube * up, 0.021, theme::kDamper);
        r.rod(b + tube * up, a, 0.009, theme::kRim);
      }
      if (spring) {
        // With a damper inside, the lower seat is fixed part-way up its tube.
        const Vec3 seat = damper ? Vec3(b + 0.30 * f.designLength * up) : b;
        const double radius = std::clamp((damper ? 0.115 : 0.17) * f.designLength, 0.030, 0.060);
        r.coil(seat, a, radius, theme::kSpring);
        r.rod(seat - 0.006 * up, seat, 1.12 * radius, theme::kDamper);
        r.rod(a, a + 0.006 * up, 1.12 * radius, theme::kDamper);
      }
    } else if (f.spec.type == ForceType::AntiRollBar) {
      // The file only says where the bar pushes, so its middle is drawn at a
      // typical place on the chassis.
      const Vec3 left = at(f.a), right = at(f.b);
      const Vec3 com = bodies[static_cast<size_t>(assembly_.chassis)].designCom;
      const auto corner = [&](const BodyPoint& end) {
        Vec3 p = end.local + bodies[static_cast<size_t>(end.body)].designCom;
        p.x() += 0.17;
        p.y() *= 0.90;
        p.z() += 0.02;
        return place(pose(assembly_.chassis).toWorld(p - com));
      };
      const Vec3 cl = corner(f.a), cr = corner(f.b);
      r.rod(left, cl, 0.009, theme::kBar);
      r.rod(cl, cr, 0.009, theme::kBar);
      r.rod(cr, right, 0.009, theme::kBar);
      r.ball(cl, 0.009, theme::kBar);
      r.ball(cr, 0.009, theme::kBar);
    }
  }

  if (style == WheelStyle::Hidden) return;
  if (style == WheelStyle::SeeThrough) {
    rlDrawRenderBatchActive();
    rlDisableDepthMask();
  }
  const unsigned char alpha = style == WheelStyle::SeeThrough ? 70 : 255;
  for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
    const WheelMount& w = assembly_.wheels[i];
    const Mat3 carrier = place.rotation * pose(w.center.body).R;
    const Mat3 aligned = carrier * Quat::FromTwoVectors(Vec3::UnitY(), w.axis).toRotationMatrix();
    Mat3 turned = aligned * Eigen::AngleAxisd(spin.empty() ? 0.0 : spin[i], Vec3::UnitY()).toRotationMatrix();
    // The rim's face is modelled on the left; turn it round for right wheels.
    if (w.side < 0) turned = turned * Eigen::AngleAxisd(kPi, Vec3::UnitZ()).toRotationMatrix();
    const Vec3 c = at(w.center);
    const WheelMeshes& m = wheels_[static_cast<size_t>(w.suspension)];
    Color tire = theme::kTire, rim = theme::kRim, cap = theme::kSeries[i % 4];
    tire.a = rim.a = alpha;
    r.mesh(m.tire, c, turned, Vec3::Ones(), tire);
    r.mesh(m.rim, c, turned, Vec3::Ones(), rim);
    const Vec3 outboard = w.side * (aligned * Vec3::UnitY());
    r.rod(c + 0.16 * w.spec.width * outboard, c + 0.31 * w.spec.width * outboard, 0.20 * w.spec.radius, cap);
  }
  if (style == WheelStyle::SeeThrough) {
    rlDrawRenderBatchActive();
    rlEnableDepthMask();
  }
}

std::vector<GroundShadow> SuspensionArt::shadows(const std::vector<Pose>& poses,
                                                 const Placement& place) const {
  std::vector<GroundShadow> out;
  for (const auto& w : assembly_.wheels) {
    const Vec3 axis = place.rotation * (poses[static_cast<size_t>(w.center.body)].R * w.axis);
    GroundShadow s;
    s.center = place(lowestPoint(w, poses));
    s.yaw = std::atan2(-axis.x(), axis.y());
    s.halfLength = 0.25 * w.spec.radius;
    s.halfWidth = 0.35 * w.spec.width;
    s.softness = 0.75 * w.spec.radius;
    s.strength = 0.55;
    out.push_back(s);
  }
  return out;
}

}  // namespace susp
