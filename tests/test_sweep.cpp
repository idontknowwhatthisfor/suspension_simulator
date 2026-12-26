#include <algorithm>

#include "core/sweep.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;

namespace {

// Where a rod from `a` (length ra) meets a rod from `b` (length rb), in the
// y-z plane; `near` picks between the two answers.
Eigen::Vector2d circleMeet(const Eigen::Vector2d& a, double ra, const Eigen::Vector2d& b, double rb,
                           const Eigen::Vector2d& near) {
  const Eigen::Vector2d ab = b - a;
  const double d = ab.norm();
  const double along = (ra * ra - rb * rb + d * d) / (2 * d);
  const double across = std::sqrt(ra * ra - along * along);
  const Eigen::Vector2d u = ab / d, n(-u.y(), u.x());
  const Eigen::Vector2d p = a + along * u + across * n, q = a + along * u - across * n;
  return (p - near).norm() < (q - near).norm() ? p : q;
}

Eigen::Vector2d rotated(const Eigen::Vector2d& v, double angle) {
  return Eigen::Rotation2Dd(angle) * v;
}

// Double wishbone whose pivots all run straight ahead, so it is a planar
// four-bar linkage. The tie rod copies the lower arm, so the wheel cannot steer.
const char* kPlanarWishbone = R"(
version: 1
name: planar
points:
  l1: [ 200, 350, 200]
  l2: [-200, 350, 200]
  lb: [   0, 700, 180]
  u1: [ 200, 420, 400]
  u2: [-200, 420, 400]
  ub: [   0, 660, 440]
  t1: [-150, 350, 200]
  t2: [-150, 700, 180]
  s1: [   0, 450, 600]
  s2: [   0, 560, 188]
  wc: [   0, 760, 310]
bodies:
  arm: {mass: 4, com: [0, 500, 190], inertia: [0.05, 0.04, 0.08]}
  hub: {mass: 12, com: [0, 710, 300], inertia: [0.2, 0.15, 0.2]}
joints:
  - {type: revolute, bodies: [chassis, arm], axis: [l1, l2]}
  - {type: spherical, bodies: [arm, hub], at: lb}
  - {type: link, from: chassis.u1, to: hub.ub}
  - {type: link, from: chassis.u2, to: hub.ub}
  - {type: link, from: chassis.t1, to: hub.t2, steer: true}
forces:
  - {type: spring_damper, from: chassis.s1, to: arm.s2, stiffness: 50000, free_length: 500}
wheel: {body: hub, center: wc, radius: 310, width: 200}
)";

struct FourBar {
  double travel, camber, contactY, springLength;
};

// The same linkage solved by hand for a lower arm angle, in metres.
FourBar solveFourBar(double angle) {
  using V = Eigen::Vector2d;  // (y, z)
  const V l(0.350, 0.200), lb(0.700, 0.180), u(0.420, 0.400), ub(0.660, 0.440);
  const V s1(0.450, 0.600), s2(0.560, 0.188), wc(0.760, 0.310);
  const V lower = l + rotated(lb - l, angle);
  const V upper = circleMeet(u, (ub - u).norm(), lower, (ub - lb).norm(), ub);
  const V before = ub - lb, after = upper - lower;
  const double turn = std::atan2(after.y(), after.x()) - std::atan2(before.y(), before.x());
  const V center = lower + rotated(wc - lb, turn);
  // Positive turn (about x, from y towards z) tips the top of the left wheel inwards.
  const V contact = center + rotated(V(0, -0.310), turn);
  return {center.y() - wc.y(), -turn, contact.x(), (l + rotated(s2 - l, angle) - s1).norm()};
}

WheelGeometry geometryAt(Assembly& a, double travel, size_t wheel = 0) {
  SweepOptions o;
  o.from = std::min(travel, 0.0) - 0.001;
  o.to = std::max(travel, 0.0) + 0.001;
  // Two points: sweep exactly to the wanted travel at one end.
  if (travel < 0) o.from = travel;
  else o.to = travel;
  o.points = 2;
  const SweepResult r = runSweep(a, o);
  REQUIRE(r.rows.size() == 2);
  return (travel < 0 ? r.rows.front() : r.rows.back()).wheels[wheel];
}

}  // namespace

TEST_CASE("a planar wishbone matches the hand-solved four-bar linkage") {
  Assembly a = buildFixedChassis(suspension(kPlanarWishbone));
  for (double angle : {-0.22, -0.13, -0.05, 0.04, 0.11, 0.21}) {
    const FourBar hand = solveFourBar(angle);
    const WheelGeometry g = geometryAt(a, hand.travel);
    INFO("arm angle " << angle << " rad, travel " << hand.travel * 1000 << " mm");
    CHECK(std::abs(g.travel - hand.travel) < 1e-10);
    CHECK(std::abs(g.camber - hand.camber) < 1e-9);
    CHECK(std::abs(g.halfTrackChange - (hand.contactY - 0.760)) < 1e-9);
    CHECK(std::abs(g.springLength - hand.springLength) < 1e-9);
    CHECK(std::abs(g.toe) < 1e-9);
    // Motion ratio: compare with the slope of the hand solution.
    const FourBar up = solveFourBar(angle + 1e-5), down = solveFourBar(angle - 1e-5);
    const double slope = -(up.springLength - down.springLength) / (up.travel - down.travel);
    CHECK(std::abs(g.motionRatio - slope) < 1e-7);
  }
}

TEST_CASE("the roll centre matches the drawing-board construction") {
  // Extend both arms to where they cross, then join that point to the contact
  // patch; the roll centre is where that line crosses the car's middle.
  Assembly a = buildFixedChassis(suspension(kPlanarWishbone));
  using V = Eigen::Vector3d;
  const V lower = V(0.350, 0.200, 1).cross(V(0.700, 0.180, 1));
  const V upper = V(0.420, 0.400, 1).cross(V(0.660, 0.440, 1));
  const V crossing = lower.cross(upper);
  const V line = crossing.cross(V(0.760, 0, 1));  // contact patch at y = 0.76, z = 0
  const double expected = -line.z() / line.y();
  SweepOptions o;
  o.points = 3;
  const SweepResult r = runSweep(a, o);
  REQUIRE(r.rows.size() == 3);
  CHECK(r.rows[1].rollCenter == Approx(expected).epsilon(1e-9));
}

TEST_CASE("a solid axle rolls about its Panhard bar") {
  // Rods straight along x carry no side load, so only the bar matters. It
  // crosses the car's middle at a height of 390 mm.
  const std::string text = R"(
name: axle
mirror: true
points:
  la: [600, 450, 300]
  lb: [  0, 450, 300]
  ua: [600,   0, 500]
  ub: [  0,   0, 500]
  pa: [  0, 500, 410]
  pb: [  0, -500, 370]
  wc: [  0, 760, 340]
bodies:
  axle: {mass: 80, com: [0, 0, 340], inertia: [18, 2, 18], shared: true}
joints:
  - {type: link, from: chassis.la, to: axle.lb}
  - {type: link, from: chassis.ua, to: axle.ub, mirror: false}
  - {type: link, from: chassis.pa, to: axle.pb, mirror: false}
wheel: {body: axle, center: wc, radius: 340, width: 200}
)";
  Assembly a = buildFixedChassis(suspension(text));
  SweepOptions o;
  o.mode = SweepMode::Roll;
  o.points = 3;
  const SweepResult r = runSweep(a, o);
  REQUIRE(r.rows.size() == 3);
  CHECK(r.rows[1].rollCenter == Approx(0.390).epsilon(1e-9));
  // One wheel up, the other down by the same amount.
  CHECK(r.rows[2].wheels[0].travel == Approx(0.08));
  CHECK(r.rows[2].wheels[1].travel == Approx(-0.08));
}

TEST_CASE("a four-link axle rolls about the line through the points where its links meet") {
  for (const char* name : {"crawler_front", "crawler_rear"}) {
    INFO(name);
    const SuspensionSpec spec = suspensionTemplate(name);
    // A link and its mirror image cross in the middle of the car.
    const auto meet = [&](const std::string& link) -> Vec3 {
      const Vec3 a = spec.points.at(link + "_axle"), b = spec.points.at(link + "_frame");
      return a + (b - a) * a.y() / (a.y() - b.y());
    };
    const Vec3 lower = meet("lower_link"), upper = meet("upper_link");
    const double aboveAxle = lower.z() + (upper.z() - lower.z()) * -lower.x() / (upper.x() - lower.x());
    Assembly a = buildFixedChassis(spec);
    CHECK(measureDesign(a).rollCenter == Approx(aboveAxle).epsilon(1e-9));
  }
}

TEST_CASE("a steering ram on the axle keeps bumps out of the steering") {
  Assembly a = buildFixedChassis(suspensionTemplate("crawler_front"));
  size_t axle = 0;
  while (a.system.bodies()[axle].name != "axle") ++axle;
  // Angle between each wheel and the axle.
  const auto steered = [&](const SweepRow& row, size_t wheel) {
    const Pose& hub = row.poses[static_cast<size_t>(a.wheels[wheel].center.body)];
    return rotationVector(row.poses[axle].q.conjugate() * hub.q).norm() / kDeg;
  };
  for (double rack : {0.0, 0.08}) {
    for (auto mode : {SweepMode::Heave, SweepMode::Roll}) {
      SweepOptions o;
      o.mode = mode;
      o.rack = rack;
      o.from = -0.2;
      o.to = mode == SweepMode::Heave ? 0.14 : 0.2;
      const SweepResult r = runSweep(a, o);
      REQUIRE(r.rows.size() == 17);
      for (const auto& row : r.rows) {
        for (size_t wheel : {0u, 1u}) {
          CHECK(steered(row, wheel) == Approx(steered(r.rows[0], wheel)).margin(1e-7));
          CHECK(steered(row, wheel) >= (rack > 0 ? 24 : 0));
        }
        if (rack == 0) CHECK(std::abs(row.wheels[0].toe) < 0.6 * kDeg);  // from the axle's own swing
      }
    }
  }
}

TEST_CASE("a trailing arm swings its wheel in a circle") {
  Assembly a = buildFixedChassis(suspensionTemplate("trailing_arm"));
  for (double travel : {-0.07, 0.05, 0.08}) {
    const WheelGeometry g = geometryAt(a, travel);
    // Pivot 0.42 m ahead of the wheel and level with it.
    CHECK(g.wheelbaseChange == Approx(0.42 - std::sqrt(0.42 * 0.42 - travel * travel)));
    CHECK(std::abs(g.camber) < 1e-9);
    CHECK(std::abs(g.toe) < 1e-9);
    CHECK(std::isnan(g.caster));
  }
}

TEST_CASE("the steering axis passes through both ball joints") {
  struct Case {
    const char* name;
    Vec3 lower, upper;
  };
  for (const Case& c : {Case{"double_wishbone", {5, 690, 180}, {-10, 660, 430}},
                        Case{"macpherson", {0, 720, 180}, {-35, 590, 850}},
                        Case{"pushrod", {5, 720, 125}, {-10, 690, 320}},
                        Case{"crawler_front", {13, 718, 383}, {-13, 682, 633}}}) {
    INFO(c.name);
    Assembly a = buildFixedChassis(suspensionTemplate(c.name));
    const Vec3 axis = c.upper - c.lower;
    const WheelGeometry left = geometryAt(a, 0, 0), right = geometryAt(a, 0, 1);
    CHECK(left.caster == Approx(std::atan2(-axis.x(), axis.z())).epsilon(1e-9));
    CHECK(left.kingpin == Approx(std::atan2(-axis.y(), axis.z())).epsilon(1e-9));
    CHECK(right.caster == Approx(left.caster).epsilon(1e-9));
    CHECK(right.kingpin == Approx(left.kingpin).epsilon(1e-9));
  }
}

TEST_CASE("joints stay closed to better than a thousandth of a millimetre") {
  for (const auto& name : templateNames("suspension")) {
    Assembly a = buildFixedChassis(suspensionTemplate(name));
    for (auto mode : {SweepMode::Heave, SweepMode::Roll, SweepMode::Single, SweepMode::Steer}) {
      if (mode == SweepMode::Steer && a.suspensions[0].steerLinks.empty()) continue;
      INFO(name << " mode " << static_cast<int>(mode));
      SweepOptions o;
      o.mode = mode;
      // The racing car has far less travel than the others.
      if (name == "pushrod" || mode == SweepMode::Steer) o.from = -0.04, o.to = 0.04;
      const SweepResult r = runSweep(a, o);
      CHECK(r.rows.size() == 17);
      CHECK(r.maxError < 1e-9);  // m; the target is 1e-6
      CHECK_FALSE(r.stoppedLow);
      CHECK_FALSE(r.stoppedHigh);
    }
  }
}

TEST_CASE("left and right wheels behave as mirror images") {
  for (const auto& name : templateNames("suspension")) {
    if (name == "solid_axle") continue;  // its Panhard bar is not symmetric
    INFO(name);
    Assembly a = buildFixedChassis(suspensionTemplate(name));
    SweepOptions o;
    if (name == "pushrod") o.from = -0.04, o.to = 0.04;
    const SweepResult heave = runSweep(a, o);
    for (const auto& row : heave.rows) {
      CHECK(row.wheels[0].camber == Approx(row.wheels[1].camber).margin(1e-10));
      CHECK(row.wheels[0].toe == Approx(row.wheels[1].toe).margin(1e-10));
      CHECK(row.wheels[0].halfTrackChange == Approx(row.wheels[1].halfTrackChange).margin(1e-10));
      CHECK(row.wheels[0].motionRatio == Approx(row.wheels[1].motionRatio).margin(1e-9));
    }
    if (a.suspensions[0].steerLinks.empty()) continue;
    // Steering one way must mirror steering the other way.
    o.mode = SweepMode::Steer;
    o.from = -0.04;
    o.to = 0.04;
    const SweepResult steer = runSweep(a, o);
    const size_t n = steer.rows.size();
    for (size_t i = 0; i < n; ++i) {
      CHECK(steer.rows[i].wheels[0].toe == Approx(steer.rows[n - 1 - i].wheels[1].toe).margin(1e-10));
    }
  }
}

TEST_CASE("static alignment appears in the results") {
  Assembly a = buildFixedChassis(suspensionTemplate("multilink"));  // camber -1.0, toe 0.15
  const WheelGeometry g = geometryAt(a, 0, 1);
  CHECK(g.camber == Approx(-1.0 * kDeg));
  CHECK(g.toe == Approx(0.15 * kDeg));
}

TEST_CASE("a linkage that locks stops the sweep at the right place") {
  // A 0.42 m arm level with its pivot can only lift the wheel by 0.42 m.
  Assembly a = buildFixedChassis(suspensionTemplate("trailing_arm"));
  SweepOptions o;
  o.from = -0.6;
  o.to = 0.6;
  o.points = 25;
  const SweepResult r = runSweep(a, o);
  CHECK(r.stoppedLow);
  CHECK(r.stoppedHigh);
  CHECK(r.high == Approx(0.42).margin(0.002));
  CHECK(r.low == Approx(-0.42).margin(0.002));
}

TEST_CASE("a pushrod locks when it lines up with its rocker arm") {
  // Solve by hand, in the y-z plane, for the wheel drop at which the rocker
  // pivot is exactly pushrod + rocker arm away from the pushrod's lower end.
  using V = Eigen::Vector2d;
  const V armPivot(0.250, 0.130), ball(0.720, 0.125), rodLow(0.660, 0.145), rodTop(0.310, 0.460),
      rocker(0.250, 0.430);
  const double reach = (rodTop - rodLow).norm() + (rodTop - rocker).norm();
  double low = -0.4, high = 0;  // lower arm angle, rad
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (low + high);
    const V end = armPivot + rotated(rodLow - armPivot, mid);
    ((end - rocker).norm() > reach ? low : high) = mid;
  }
  const double ballDrop = (armPivot + rotated(ball - armPivot, low) - ball).y();

  Assembly a = buildFixedChassis(suspensionTemplate("pushrod"));
  SweepOptions o;
  o.from = -0.1;
  o.to = 0.04;
  const SweepResult r = runSweep(a, o);
  CHECK(r.stoppedLow);
  CHECK_FALSE(r.stoppedHigh);
  // The wheel centre moves almost exactly as far as the lower ball joint.
  CHECK(r.low == Approx(ballDrop).margin(0.0015));
}
