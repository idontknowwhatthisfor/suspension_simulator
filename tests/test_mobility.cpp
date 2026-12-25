#include <catch2/matchers/catch_matchers_string.hpp>
#include <random>

#include "core/mobility.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Matchers::ContainsSubstring;

namespace {

Vec3 randomVector(std::mt19937& rng, double size) {
  std::uniform_real_distribution<double> d(-size, size);
  const double x = d(rng), y = d(rng), z = d(rng);
  return {x, y, z};
}

Pose randomPose(std::mt19937& rng) {
  Pose pose;
  pose.advance(randomVector(rng, 1.0), randomVector(rng, 0.9));
  return pose;
}

// Compares the analytic Jacobian with central differences of the error.
void checkJacobian(const Constraint& c, std::mt19937& rng) {
  const Pose a = randomPose(rng), b = randomPose(rng);
  ConstraintRows rows;
  c.evaluate(a, b, rows);
  constexpr double eps = 1e-6;
  for (int which = 0; which < 2; ++which) {
    for (int column = 0; column < 6; ++column) {
      Eigen::Matrix<double, 6, 1> step = Eigen::Matrix<double, 6, 1>::Zero();
      step[column] = eps;
      Pose plus = which ? b : a, minus = plus;
      plus.advance(step.head<3>(), step.tail<3>());
      minus.advance(-step.head<3>(), -step.tail<3>());
      ConstraintRows up, down;
      c.evaluate(which ? a : plus, which ? plus : b, up);
      c.evaluate(which ? a : minus, which ? minus : b, down);
      for (int r = 0; r < c.rows(); ++r) {
        const double numeric = (up.error[r] - down.error[r]) / (2 * eps);
        const double analytic = (which ? rows.Jb : rows.Ja)(r, column);
        INFO(c.name << " body " << (which ? "B" : "A") << " row " << r << " column " << column);
        CHECK(std::abs(numeric - analytic) < 1e-7);
      }
    }
  }
}

std::string verdict(const std::string& text) {
  const SuspensionSpec spec = suspension(text);
  const Assembly a = buildFixedChassis(spec);
  Diagnostics diag;
  judgeMobility(a, analyseMobility(a), "test.yaml", diag);
  return diag.toString();
}

}  // namespace

TEST_CASE("joint equations agree with finite differences") {
  std::mt19937 rng(3);
  using P = JointConstraint::Position;
  using R = JointConstraint::Rotation;
  for (int repeat = 0; repeat < 10; ++repeat) {
    const Vec3 la = randomVector(rng, 0.5), lb = randomVector(rng, 0.5), u = randomVector(rng, 1);
    checkJacobian(JointConstraint("spherical", 0, 1, la, lb, u, P::SamePoint, R::Free), rng);
    checkJacobian(JointConstraint("revolute", 0, 1, la, lb, u, P::SamePoint, R::AboutAxis), rng);
    checkJacobian(JointConstraint("cylindrical", 0, 1, la, lb, u, P::OnAxis, R::AboutAxis), rng);
    checkJacobian(JointConstraint("slider", 0, 1, la, lb, u, P::OnAxis, R::Locked), rng);
    checkJacobian(JointConstraint("fixed", 0, 1, la, lb, u, P::SamePoint, R::Locked), rng);
    LinkConstraint link("link", 0, 1, la, lb, 0.4);
    link.steer = 0.03;
    checkJacobian(link, rng);
    checkJacobian(AxisDrive("drive", 0, 1, la, lb, u), rng);
  }
}

TEST_CASE("the explicit rate of moving constraints is right") {
  std::mt19937 rng(5);
  const Pose a = randomPose(rng), b = randomPose(rng);
  constexpr double eps = 1e-6, speed = 0.7;

  LinkConstraint link("link", 0, 1, randomVector(rng, 0.5), randomVector(rng, 0.5), 0.4);
  link.steer = 0.02;
  link.steerRate = speed;
  ConstraintRows rows, later;
  link.evaluate(a, b, rows);
  link.steer += eps * speed;
  link.evaluate(a, b, later);
  CHECK(std::abs((later.error[0] - rows.error[0]) / eps - rows.rate[0]) < 1e-5);

  AxisDrive drive("drive", 0, 1, randomVector(rng, 0.5), randomVector(rng, 0.5), Vec3::UnitZ());
  drive.targetRate = speed;
  drive.evaluate(a, b, rows);
  drive.target += eps * speed;
  drive.evaluate(a, b, later);
  CHECK(std::abs((later.error[0] - rows.error[0]) / eps - rows.rate[0]) < 1e-5);
}

TEST_CASE("every template lets each wheel move in exactly one way") {
  for (const auto& name : templateNames("suspension")) {
    INFO(name);
    const Assembly a = buildFixedChassis(suspensionTemplate(name));
    const Mobility m = analyseMobility(a);
    CHECK(a.wheels.size() == 2);
    CHECK(m.wheelMotions == 2);
    CHECK(m.idle() == 0);
    CHECK(m.redundant == 0);
    CHECK(m.canTravel == std::vector<bool>{true, true});
    Diagnostics diag;
    judgeMobility(a, m, name, diag);
    CHECK(diag.all().empty());
  }
}

TEST_CASE("the count matches a hand calculation") {
  // Two bodies a side: 24 unknowns. Revolute 5 + spherical 3 + three links = 11 a side.
  const Mobility m = analyseMobility(buildFixedChassis(suspensionTemplate("double_wishbone")));
  CHECK(m.unknowns == 24);
  CHECK(m.equations == 22);
  CHECK(m.freedoms() == 2);
}

TEST_CASE("linkages that cannot work are explained") {
  const std::string base = templateText("suspension", "double_wishbone");

  SECTION("missing tie rod: the wheel can also steer by itself") {
    const std::string text = edited(
        base, "  - {type: link, name: tie_rod, from: chassis.tie_inner, to: upright.tie_outer, steer: true}\n",
        "");
    CHECK_THAT(verdict(text), ContainsSubstring("can move in 4 independent ways"));
  }
  SECTION("one rod too many: nothing moves") {
    const std::string text = edited(
        base, "\nforces:", "\n  - {type: link, from: chassis.spring_top, to: upright.tie_outer}\nforces:");
    CHECK_THAT(verdict(text), ContainsSubstring("the left wheel cannot move up and down"));
  }
  SECTION("a repeated joint only draws a warning") {
    const std::string text = edited(
        base, "\nforces:", "\n  - {type: spherical, bodies: [lower_arm, upright], at: lca_ball}\nforces:");
    const std::string v = verdict(text);
    CHECK_THAT(v, ContainsSubstring("6 joint equation(s) repeat"));
    CHECK_THAT(v, !ContainsSubstring("error"));
  }
  SECTION("two bushings on one arm are not a mistake") {
    const std::string bushing = "axis: [lca_front, lca_rear], stiffness: {radial: 8.0e6}}";
    const std::string text = edited(
        base, "  - {type: revolute,  bodies: [chassis, lower_arm], axis: [lca_front, lca_rear]}",
        "  - {type: bushing, bodies: [chassis, lower_arm], at: lca_front, " + bushing +
            "\n  - {type: bushing, bodies: [chassis, lower_arm], at: lca_rear, " + bushing);
    CHECK(verdict(text).empty());
  }
  SECTION("a part that spins freely is harmless") {
    // A strut rod on a cylindrical joint can turn about its own axis.
    const std::string strut = templateText("suspension", "macpherson");
    const std::string text = edited(strut, "type: slider,   ", "type: cylindrical,");
    const Mobility m = analyseMobility(buildFixedChassis(suspension(text)));
    CHECK(m.wheelMotions == 2);
    CHECK(m.idle() == 2);
    CHECK(m.idleBodies == std::vector<std::string>{"strut_rod_L", "strut_rod_R"});
  }
}

TEST_CASE("the right side is a mirror image of the left") {
  const Assembly a = buildFixedChassis(suspensionTemplate("macpherson"));
  const auto& bodies = a.system.bodies();
  const Vec3 flip(1, -1, 1);
  REQUIRE(bodies.size() == 7);  // chassis + 3 a side
  for (size_t i = 1; i < bodies.size(); i += 2) {
    CHECK(bodies[i].mass == bodies[i + 1].mass);
    CHECK(bodies[i + 1].designCom.isApprox(bodies[i].designCom.cwiseProduct(flip)));
    CHECK(bodies[i + 1].inertia.isApprox(flip.asDiagonal() * bodies[i].inertia * flip.asDiagonal()));
  }
  // Both spin axes point left, so the mirrored one is reversed as well.
  CHECK(a.wheels[1].axis.isApprox(-a.wheels[0].axis.cwiseProduct(flip)));
}

TEST_CASE("the wheel's mass is carried by the part it is on") {
  const Assembly a = buildFixedChassis(suspensionTemplate("double_wishbone"));
  CHECK(std::abs(a.system.bodies()[3].mass - 30.0) < 1e-12);  // upright 12 + wheel 18
  const Assembly axle = buildFixedChassis(suspensionTemplate("solid_axle"));
  CHECK(std::abs(axle.system.bodies()[1].mass - 128.0) < 1e-12);  // axle 80 + 2 x 24
  // Two wheels 1.52 m apart add 2 * 24 * 0.76^2 = 27.7 kg m^2 to the roll inertia.
  CHECK(axle.system.bodies()[1].inertia(0, 0) > 18 + 27.7);
}
