#include <array>
#include <functional>

#include "core/simulation.hpp"
#include "core/sweep.hpp"
#include "core/telemetry.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;

namespace {

using P = JointConstraint::Position;
using R = JointConstraint::Rotation;

Body makeBody(const std::string& name, double mass, const Vec3& com, const Vec3& inertia) {
  Body b;
  b.name = name;
  b.mass = mass;
  b.designCom = com;
  b.inertia = inertia.asDiagonal();
  return b;
}

// A model whose body 0 is the fixed chassis at the origin.
Assembly emptyModel() {
  Assembly a;
  Body chassis;
  chassis.name = "chassis";
  chassis.fixed = true;
  a.chassis = a.system.addBody(chassis);
  return a;
}

Simulation simulate(Assembly a, double h = 0.001) {
  return Simulation(std::move(a), std::make_shared<FlatGround>(), h);
}

// Kinetic energy plus height energy of every body.
double mechanicalEnergy(const Simulation& s) {
  double e = 0;
  const auto& bodies = s.assembly().system.bodies();
  for (size_t i = 0; i < bodies.size(); ++i) {
    const int at = s.assembly().system.offset(static_cast<int>(i));
    if (at < 0) continue;
    const Vec3 v = s.state().velocity.segment<3>(at), w = s.state().velocity.segment<3>(at + 3);
    e += 0.5 * bodies[i].mass * v.squaredNorm() + 0.5 * w.dot(bodies[i].inertia * w) -
         bodies[i].mass * s.gravity.dot(s.state().poses[i].p);
  }
  return e;
}

// Complete elliptic integral K(k), by the arithmetic-geometric mean.
double ellipticK(double k) {
  double a = 1, b = std::sqrt(1 - k * k);
  while (std::abs(a - b) > 1e-15) {
    const double next = 0.5 * (a + b);
    b = std::sqrt(a * b);
    a = next;
  }
  return kPi / (2 * a);
}

// A rod swinging about the x axis, released at rest from `angle`.
Assembly pendulum(double length, double inertia, double angle) {
  Assembly a = emptyModel();
  const Vec3 com = length * Vec3(0, std::sin(angle), -std::cos(angle));
  const int rod = a.system.addBody(makeBody("rod", 2.0, com, {inertia, inertia, 0.001}));
  a.system.addConstraint<JointConstraint>("pivot", 0, rod, Vec3::Zero(), -com, Vec3::UnitX(),
                                          P::SamePoint, R::AboutAxis);
  return a;
}

// Average time between downward crossings of the vertical.
double measurePeriod(Simulation& s, int body, int periods) {
  double first = -1, last = -1;
  int count = 0;
  double before = s.state().poses[static_cast<size_t>(body)].p.y();
  while (count <= periods) {
    s.step();
    const double y = s.state().poses[static_cast<size_t>(body)].p.y();
    if (before > 0 && y <= 0) {
      const double t = s.state().time - s.timeStep() * y / (y - before);
      if (count++ == 0) first = t;
      last = t;
    }
    before = y;
  }
  return (last - first) / periods;
}

}  // namespace

TEST_CASE("a pendulum keeps exact time, even at large swings") {
  const double length = 0.7, inertia = 0.05, mass = 2.0;
  const double small = 2 * kPi * std::sqrt((inertia + mass * length * length) / (mass * kGravity * length));
  for (double degrees : {5.0, 60.0, 120.0}) {
    const double angle = degrees * kDeg;
    const double exact = small * ellipticK(std::sin(angle / 2)) / (kPi / 2);
    Simulation s = simulate(pendulum(length, inertia, angle));
    INFO("released from " << degrees << " degrees; exact period " << exact << " s");
    CHECK(measurePeriod(s, 1, 5) == Approx(exact).epsilon(1e-5));
  }
}

TEST_CASE("a pendulum neither gains nor loses energy") {
  Simulation s = simulate(pendulum(0.7, 0.05, 100 * kDeg));
  const double start = mechanicalEnergy(s);
  const double scale = 2.0 * kGravity * 0.7;
  double worst = 0;
  for (int i = 0; i < 30000; ++i) {
    s.step();
    worst = std::max(worst, std::abs(mechanicalEnergy(s) - start) / scale);
    REQUIRE(s.jointError() < 1e-9);
  }
  CHECK(worst < 2e-5);  // over 30 s
}

TEST_CASE("a chain of three links tumbling in 3D keeps its energy") {
  const auto worstDrift = [](double h) {
    Assembly a = emptyModel();
    int previous = 0;
    Vec3 joint(0, 0, 0);
    Vec3 previousCom = Vec3::Zero();
    for (int i = 0; i < 3; ++i) {
      const Vec3 along = i == 1 ? Vec3(0.1, 0.3, 0.05) : Vec3(0.3, 0.05, -0.1);
      const Vec3 com = joint + along;
      const int link = a.system.addBody(makeBody("link", 1.0 + i, com, {0.02, 0.05, 0.04}));
      a.system.addConstraint<JointConstraint>("ball", previous, link, joint - previousCom, joint - com,
                                              Vec3::UnitX(), P::SamePoint, R::Free);
      previous = link;
      previousCom = com;
      joint = com + along;
    }
    Simulation s = simulate(std::move(a), h);
    const double start = mechanicalEnergy(s);
    double worst = 0, fastest = 0;
    while (s.state().time < 5) {
      s.step();
      worst = std::max(worst, std::abs(mechanicalEnergy(s) - start));
      fastest = std::max(fastest, s.linearVelocity(3).norm());
    }
    CHECK(fastest > 2);  // it really is moving
    CHECK(s.jointError() < 1e-9);
    return worst;
  };
  const double coarse = worstDrift(0.001), fine = worstDrift(0.0005);
  INFO("largest energy error " << coarse << " J, then " << fine << " J with half the step");
  CHECK(coarse < 0.1);  // about 70 J is exchanged
  CHECK(fine < 0.35 * coarse);
}

TEST_CASE("a mass on a spring and damper follows the textbook solution") {
  // m x'' + c x' + k x = 0 about the balance point, held upright by rails.
  const double m = 50, k = 20000, c = 200, x0 = 0.02;
  Assembly a = emptyModel();
  const int block = a.system.addBody(makeBody("block", m, {0, 0, 0.5}, {1, 1, 1}));
  auto& rails = a.system.addConstraint<GuideConstraint>("rails", block);
  rails.holdPosition[0] = rails.holdPosition[1] = true;
  for (bool& hold : rails.holdRotation) hold = true;
  ForceMount spring;
  spring.a = {0, Vec3(0, 0, 0)};
  spring.b = {block, Vec3::Zero()};
  spring.designLength = 0.5;
  spring.spec.type = ForceType::SpringDamper;
  spring.spec.stiffness = k;
  spring.spec.freeLength = 0.5 + m * kGravity / k;  // balances at 0.5 m
  spring.spec.bumpDamping = spring.spec.reboundDamping = c;
  a.forces.push_back(spring);

  const double zeta = c / (2 * std::sqrt(k * m)), w0 = std::sqrt(k / m), wd = w0 * std::sqrt(1 - zeta * zeta);
  const auto exact = [&](double t) {
    return std::exp(-zeta * w0 * t) * x0 * (std::cos(wd * t) + zeta * w0 / wd * std::sin(wd * t));
  };
  // Halving the step should cut the error by about four: second-order accuracy.
  std::vector<double> errors;
  for (double h : {0.002, 0.001, 0.0005}) {
    Assembly copy = emptyModel();
    copy.system.addBody(makeBody("block", m, {0, 0, 0.5}, {1, 1, 1}));
    auto& g = copy.system.addConstraint<GuideConstraint>("rails", 1);
    g = rails;
    copy.forces = a.forces;
    Simulation s = simulate(std::move(copy), h);
    s.editState().poses[1].p.z() += x0;
    s.refresh();
    double worst = 0;
    while (s.state().time < 2.0 - 1e-9) {
      s.step();
      worst = std::max(worst, std::abs(s.state().poses[1].p.z() - 0.5 - exact(s.state().time)));
    }
    errors.push_back(worst);
  }
  INFO("errors " << errors[0] << " " << errors[1] << " " << errors[2]);
  CHECK(errors[1] < 0.002 * x0);
  CHECK(errors[0] / errors[1] == Approx(4).margin(0.4));
  CHECK(errors[1] / errors[2] == Approx(4).margin(0.4));
}

TEST_CASE("a damper with a lag starts on its quick curve and settles onto the normal one") {
  ForceMount m;
  m.spec.type = ForceType::SpringDamper;
  m.spec.damperCurve = {{-1, 0, 1}, {-9000, 0, 5000}};  // against shortening speed
  m.spec.quickDamperCurve = {{-1, 0, 1}, {-3000, 0, 4000}};
  m.spec.damperLag = 0.04;
  // Lengthening at 0.5 m/s, when it is used to standing still, to that speed,
  // and to part of it.
  CHECK(evaluatePush(m, 0.5, 0.5, 0).force == Approx(-1500));
  CHECK(evaluatePush(m, 0.5, 0.5, 0.5).force == Approx(-4500));
  CHECK(evaluatePush(m, 0.5, 0.5, 0.2).force == Approx(-1800 - 900));
  CHECK(evaluatePush(m, 0.5, -0.5, -0.5).force == Approx(2500));

  for (double speed : {-1.0, -0.2, 0.2, 1.0}) {
    for (double settled : {-2.0, -0.5, 0.0, 0.1, 0.5, 2.0}) {
      INFO("moving at " << speed << " m/s, used to " << settled);
      const PushLaw law = evaluatePush(m, 0.5, speed, settled);
      CHECK(law.force * speed < 0);  // whatever it did before, it resists
      constexpr double e = 1e-6;
      const double slope = (evaluatePush(m, 0.5, speed + e, settled).force -
                            evaluatePush(m, 0.5, speed - e, settled).force) / (2 * e);
      CHECK(law.perSpeed == Approx(slope).epsilon(1e-6));
    }
  }

  // At a steady speed it covers 63% of the difference within its lag.
  Assembly a = emptyModel();
  a.forces.push_back(m);
  std::vector<double> settled{0};
  const std::vector<ForceOutput> moving{{0.5, 0.5, 0}};
  for (int i = 0; i < 40; ++i) followSpeed(a, moving, 0.001, settled);
  CHECK(settled[0] == Approx(0.5 * (1 - std::exp(-1))));
}

TEST_CASE("stops can follow a measured curve at both ends of the travel") {
  ForceMount m;
  m.spec.type = ForceType::BumpStop;
  m.spec.minLength = 0.3;
  m.spec.maxLength = 0.5;
  m.spec.stopCurve = {{0, 0.01, 0.02}, {0, 1000, 4000}};
  CHECK(evaluatePush(m, 0.4, 1, 0).force == 0);
  CHECK(evaluatePush(m, 0.285, 0, 0).force == Approx(2500));
  CHECK(evaluatePush(m, 0.515, 0, 0).force == Approx(-2500));
  CHECK(evaluatePush(m, 0.285, 0, 0).perLength == Approx(-300000));
  CHECK(evaluatePush(m, 0.515, 0, 0).perLength == Approx(-300000));
  // Damping adds to the push going in, and can only reduce it to zero coming out.
  m.spec.damping = 5000;
  CHECK(evaluatePush(m, 0.285, -0.1, 0).force == Approx(3000));
  CHECK(evaluatePush(m, 0.515, 0.1, 0).force == Approx(-3000));
  CHECK(evaluatePush(m, 0.285, 1, 0).force == 0);
}

TEST_CASE("stops and springs go solid once they are squeezed flat") {
  ForceMount m;
  m.spec.type = ForceType::BumpStop;
  m.spec.minLength = 0.3;
  m.spec.maxLength = 0.5;
  m.spec.stiffness = 300000;
  m.spec.solidAfter = 0.06;
  CHECK(evaluatePush(m, 0.25, 0, 0).force == Approx(15000));  // rubber
  CHECK(evaluatePush(m, 0.23, 0, 0).force == Approx(21000 + 200000));  // and 10 mm into metal
  CHECK(evaluatePush(m, 0.57, 0, 0).force == Approx(-21000 - 200000));
  // Metal gives back less than it took: it pushes harder going in than coming out.
  CHECK(evaluatePush(m, 0.23, -2, 0).force > 1.2 * evaluatePush(m, 0.23, 0, 0).force);
  CHECK(evaluatePush(m, 0.23, 2, 0).force < 0.8 * evaluatePush(m, 0.23, 0, 0).force);
  CHECK(evaluatePush(m, 0.23, 100, 0).force >= 0);  // but it never pulls

  // A spring without a stop does not close up completely either.
  ForceMount spring;
  spring.spec.stiffness = 30000;
  spring.designLength = 0.4;
  CHECK(evaluatePush(spring, 0.11, 0, 0).force == Approx(30000 * 0.29));
  CHECK(evaluatePush(spring, 0.09, 0, 0).force == Approx(30000 * 0.31 + 200000));

  // The slopes used by the time steps are the true ones.
  const double e = 1e-7;
  for (const ForceMount& f : {m, spring}) {
    for (double length : {0.05, 0.09, 0.23, 0.57}) {
      for (double speed : {-3.0, -0.5, 0.5, 3.0}) {
        INFO("length " << length << ", speed " << speed);
        const PushLaw law = evaluatePush(f, length, speed, 0);
        CHECK(law.perLength == Approx((evaluatePush(f, length + e, speed, 0).force -
                                       evaluatePush(f, length - e, speed, 0).force) / (2 * e)).margin(1));
        CHECK(law.perSpeed == Approx((evaluatePush(f, length, speed + e, 0).force -
                                      evaluatePush(f, length, speed - e, 0).force) / (2 * e)).margin(1));
      }
    }
  }
}

TEST_CASE("a spinning wheel on an arm turns sideways instead of falling") {
  // A gyroscope with its axle level precesses at m g L / (I spin).
  const double m = 20, arm = 0.3, spinInertia = 1.0, spin = 150;
  const Vec3 pivot(0, 0, 1);  // well clear of the ground
  Assembly a = emptyModel();
  const int hub = a.system.addBody(makeBody("hub", m, pivot + Vec3(0, arm, 0), {0.5, 1e-3, 0.5}));
  a.system.addConstraint<JointConstraint>("pivot", 0, hub, pivot, Vec3(0, -arm, 0), Vec3::UnitX(),
                                          P::SamePoint, R::Free);
  WheelMount w;
  w.center = {hub, Vec3::Zero()};
  w.designCenter = pivot + Vec3(0, arm, 0);
  w.spec.spinInertia = spinInertia;
  a.wheels.push_back(w);
  a.suspensions.emplace_back();
  Simulation s = simulate(std::move(a));
  const double rate = m * kGravity * arm / (spinInertia * spin);
  s.editState().velocity << Vec3(0, 0, rate).cross(Vec3(0, arm, 0)), Vec3(0, 0, rate), spin;
  s.refresh();
  double lowest = 1;
  while (s.state().time < 4.0 - 1e-9) {
    s.step();
    lowest = std::min(lowest, s.state().poses[1].p.z());
  }
  const Vec3 p = s.state().poses[1].p;
  CHECK(std::atan2(-p.x(), p.y()) == Approx(std::remainder(rate * 4.0, 2 * kPi)).margin(2e-3));
  CHECK(lowest > 1 - 1e-3);
  CHECK(s.wheelSpin(0) == Approx(spin).epsilon(1e-9));
}

TEST_CASE("a tumbling free body keeps its angular momentum") {
  Assembly a = emptyModel();
  const Vec3 inertia(0.10, 0.25, 0.32);
  a.system.addBody(makeBody("block", 3, Vec3::Zero(), inertia));
  Simulation s = simulate(std::move(a));
  s.gravity.setZero();
  s.editState().velocity << 0, 0, 0, 0.2, 9.0, 0.1;  // near the unstable middle axis
  s.refresh();
  const auto momentum = [&] {
    return Vec3(s.state().poses[1].R * inertia.cwiseProduct(s.state().velocity.segment<3>(3)));
  };
  const Vec3 before = momentum();
  const double energy = mechanicalEnergy(s);
  bool flipped = false;
  for (int i = 0; i < 6000; ++i) {
    s.step();
    flipped |= s.state().velocity[4] < -5;
  }
  CHECK(flipped);  // the well-known flip about the middle axis did happen
  CHECK((momentum() - before).norm() < 2e-3 * before.norm());
  CHECK(mechanicalEnergy(s) == Approx(energy).epsilon(1e-3));
}

namespace {

// A wheel that slides straight up and down, so theory is easy.
const char* kSlider = R"(
name: slider
points:
  rail_low:  [0, 700, 200]
  rail_top:  [0, 700, 600]
  center:    [0, 700, 300]
bodies:
  hub: {mass: 15, com: [0, 700, 300], inertia: [0.3, 0.3, 0.3]}
joints:
  - {type: slider, bodies: [chassis, hub], axis: [rail_low, rail_top]}
forces:
  - {type: spring_damper, from: chassis.rail_top, to: hub.rail_low,
     stiffness: 25000, free_length: 560, bump_damping: 1500, rebound_damping: 1500}
wheel: {body: hub, center: center, radius: 300, width: 200, mass: 20,
        tire: {stiffness: 200000, damping: 0}}
rig: {sprung_mass: 300}
)";

}  // namespace

TEST_CASE("a quarter car matches an independent solution") {
  const double ms = 300, mu = 35, ks = 25000, cs = 1500, kt = 200000;
  Simulation s = simulate(buildTestRig(suspension(kSlider)));
  REQUIRE(s.settle().converged);
  const double zs0 = s.state().poses[0].p.z(), zu0 = s.state().poses[1].p.z();
  s.editState().velocity[2] = 0.4;  // kick the body upwards
  s.refresh();

  // The same system as two coupled equations, solved with small Runge-Kutta steps.
  using V = std::array<double, 4>;  // zs, zu, vs, vu, from balance
  const auto rate = [&](const V& y) {
    const double f = -ks * (y[0] - y[1]) - cs * (y[2] - y[3]);
    return V{y[2], y[3], f / ms, (-f - kt * y[1]) / mu};
  };
  V y{0, 0, 0.4, 0};
  const double dt = 0.0001;
  double worstBody = 0, worstWheel = 0, largest = 0;
  for (int i = 0; i < 2000; ++i) {
    s.step();
    for (int j = 0; j < 10; ++j) {
      const V k1 = rate(y);
      const auto at = [&](const V& k, double f) {
        V r = y;
        for (size_t n = 0; n < 4; ++n) r[n] += f * dt * k[n];
        return r;
      };
      const V k2 = rate(at(k1, 0.5)), k3 = rate(at(k2, 0.5)), k4 = rate(at(k3, 1));
      for (size_t n = 0; n < 4; ++n) y[n] += dt / 6 * (k1[n] + 2 * k2[n] + 2 * k3[n] + k4[n]);
    }
    largest = std::max(largest, std::abs(y[0]));
    worstBody = std::max(worstBody, std::abs(s.state().poses[0].p.z() - zs0 - y[0]));
    worstWheel = std::max(worstWheel, std::abs(s.state().poses[1].p.z() - zu0 - y[1]));
  }
  CHECK(largest > 0.02);
  CHECK(worstBody < 1e-3 * largest);
  CHECK(worstWheel < 1e-3 * largest);
}

TEST_CASE("the static solver balances every starter design") {
  for (const auto& name : templateNames("suspension")) {
    INFO(name);
    const SuspensionSpec spec = suspensionTemplate(name);
    Simulation s = simulate(buildTestRig(spec));
    const SettleResult r = s.settle();
    CHECK(r.converged);
    double weight = 0;
    for (const auto& b : s.assembly().system.bodies()) weight += b.mass * kGravity;
    double load = 0;
    for (const auto& w : s.wheels()) load += w.load;
    CHECK(load == Approx(weight).epsilon(1e-6));
    CHECK(s.wheels()[0].load == Approx(s.wheels()[1].load).epsilon(0.02));

    // Balanced means it stays put when time starts.
    const double z = s.state().poses[0].p.z();
    for (int i = 0; i < 500; ++i) s.step();
    CHECK(s.state().poses[0].p.z() == Approx(z).margin(1e-6));
    CHECK(s.state().velocity.lpNorm<Eigen::Infinity>() < 1e-5);
  }
}

TEST_CASE("the starter designs rest at their design position") {
  for (const auto& name : templateNames("suspension")) {
    INFO(name);
    Simulation s = simulate(buildTestRig(suspensionTemplate(name)));
    REQUIRE(s.settle().converged);
    Telemetry t(s);
    t.sample();
    CHECK(std::abs(t.find("left_travel_mm")->values[0]) < 0.8);
    CHECK(std::abs(t.find("right_travel_mm")->values[0]) < 0.8);
  }
}

TEST_CASE("a dropped rig bounces and returns to where the static solver says") {
  for (const auto& name : templateNames("suspension")) {
    INFO(name);
    Simulation still = simulate(buildTestRig(suspensionTemplate(name)));
    REQUIRE(still.settle().converged);
    Simulation s = simulate(buildTestRig(suspensionTemplate(name)));
    REQUIRE(s.settle().converged);
    for (auto& p : s.editState().poses) p.p.z() += 0.05;
    // The wheels must roll: a stationary tire grips sideways and would hold the
    // car up, which is why a car is rolled after being let down from a jack.
    s.setSpeed(8);
    double lowest = 1, highest = 0;
    for (int i = 0; i < 5000; ++i) {
      s.step();
      REQUIRE(s.jointError() < 1e-6);
      lowest = std::min(lowest, s.state().poses[0].p.z());
      if (i > 300) highest = std::max(highest, s.state().poses[0].p.z());
    }
    const double rest = still.state().poses[0].p.z();
    CHECK(lowest < rest - 0.004);
    CHECK(highest > rest);
    // Toe and camber make rolling tires push sideways, which shifts the height
    // by a millimetre or two.
    CHECK(s.state().poses[0].p.z() == Approx(rest).margin(3e-3));
  }
}

TEST_CASE("no landing is hard enough to turn a suspension inside out") {
  for (const auto& name : templateNames("suspension")) {
    INFO(name);
    Simulation s = simulate(buildTestRig(suspensionTemplate(name)));
    REQUIRE(s.settle().converged);
    const Assembly& a = s.assembly();
    // From one end of a spring, damper or stop to the other, as seen from the body.
    const auto reach = [&](const ForceMount& m) -> Vec3 {
      const auto& poses = s.state().poses;
      return poses[0].R.transpose() * (poses[static_cast<size_t>(m.b.body)].toWorld(m.b.local) -
                                       poses[static_cast<size_t>(m.a.body)].toWorld(m.a.local));
    };
    std::vector<Vec3> before;
    for (const auto& m : a.forces) before.push_back(reach(m).normalized());
    for (auto& p : s.editState().poses) p.p.z() += 3;
    s.setSpeed(8);
    double most = 1, shortest = 1;
    for (int i = 0; i < 1500; ++i) {
      s.step();
      for (size_t k = 0; k < a.forces.size(); ++k) {
        const ForceMount& m = a.forces[k];
        if (m.spec.type != ForceType::SpringDamper && m.spec.type != ForceType::BumpStop) continue;
        most = std::min(most, reach(m).normalized().dot(before[k]));
        shortest = std::min(shortest, reach(m).norm() / m.designLength);
      }
    }
    CHECK(most > 0.7);  // never leans 45 degrees away from its place
    CHECK(shortest > 0.25);
  }
}

TEST_CASE("an anti-roll bar resists roll but not heave") {
  const std::string base = templateText("suspension", "double_wishbone");
  const std::string without =
      edited(edited(base, "  - {type: anti_roll_bar, at: lower_arm.arb_link, stiffness: 15000}\n", ""),
             "  arb_link:     [  60, 600, 190]   # where the anti-roll bar pushes\n", "");
  // Height of the rig, and its roll angle under a twisting moment.
  const auto settled = [](const std::string& text, double moment) {
    Assembly a = buildTestRig(suspension(text));
    ForceMount twist;
    twist.a.body = kGround;
    twist.b.body = a.chassis;
    twist.axis = Vec3::UnitX();
    twist.spec.type = ForceType::TorsionSpring;
    twist.spec.preload = moment;
    a.forces.push_back(twist);
    Simulation s = simulate(std::move(a));
    REQUIRE(s.settle().converged);
    return std::pair(s.state().poses[0].p.z(), rotationVector(s.state().poses[0].q).x());
  };
  CHECK(settled(base, 0).first == Approx(settled(without, 0).first).margin(1e-9));

  const double moment = 200;  // N m, small enough to stay linear
  const double stiffWith = moment / settled(base, moment).second;
  const double stiffWithout = moment / settled(without, moment).second;
  // Theory: the bar adds k * (bar travel per wheel travel)^2 * track^2, softened
  // by the tires, which are in series with it.
  Assembly fixed = buildFixedChassis(suspension(base));
  SweepOptions o;
  o.mode = SweepMode::Roll;
  o.from = -0.001;
  o.to = 0.001;
  o.points = 3;
  const SweepResult sweep = runSweep(fixed, o);
  const auto barHeight = [&](const SweepRow& row) {
    const ForceMount& bar = fixed.forces.back();
    REQUIRE(bar.spec.type == ForceType::AntiRollBar);
    return row.poses[static_cast<size_t>(bar.a.body)].toWorld(bar.a.local).z();
  };
  const double ratio = (barHeight(sweep.rows[2]) - barHeight(sweep.rows[0])) / 0.002;
  const double track = 1.5, tires = 0.5 * 220000 * track * track;  // N m/rad
  const auto withoutTires = [&](double total) { return 1 / (1 / total - 1 / tires); };
  const double added = withoutTires(stiffWith) - withoutTires(stiffWithout);
  CHECK(added == Approx(15000 * ratio * ratio * track * track).epsilon(0.05));
}

TEST_CASE("a torsion spring holds the static load like the theory says") {
  // A trailing arm sprung by a torsion bar: the bar carries the body's weight
  // at the full length of the arm, and the arm's own weight at half of it.
  const std::string text = R"(
name: torsion
points:
  a: [420, 500, 300]
  b: [420, 600, 300]
  c: [0, 700, 300]
bodies:
  arm: {mass: 10, com: [210, 600, 300], inertia: [0.2, 0.5, 0.5]}
joints:
  - {type: revolute, bodies: [chassis, arm], axis: [a, b]}
forces:
  - {type: torsion_spring, bodies: [chassis, arm], axis: [a, b], stiffness: 9000, preload: -1100, damping: 300}
wheel: {body: arm, center: c, radius: 300, width: 200}
rig: {sprung_mass: 300}
)";
  // The axis points left (+y), so lifting the wheel turns the arm positively
  // and the spring must push back with a negative torque.
  for (bool mirror : {false, true}) {
    INFO("mirrored: " << mirror);
    Simulation s = simulate(buildTestRig(
        suspension(mirror ? "mirror: true\n" + text : text)));
    REQUIRE(s.settle().converged);
    for (size_t i = 0; i < s.forces().size(); ++i) {
      const Vec3 arm = s.state().poses[1 + i].R * Vec3(0.42, 0, 0);
      const double expected = (300 + 0.5 * 10) * kGravity * arm.x();
      CHECK(-s.forces()[i].force == Approx(expected).epsilon(1e-6));
    }
  }
}

TEST_CASE("rubber bushings behave like slightly soft joints") {
  const std::string base = templateText("suspension", "double_wishbone");
  const auto withBushings = [&](const std::string& twist) {
    const std::string settings = "axis: [lca_front, lca_rear],\n     stiffness: {radial: 8.0e6, axial: 1.0e6, " +
                                 twist + "}}";
    return edited(base,
                  "  - {type: revolute,  bodies: [chassis, lower_arm], axis: [lca_front, lca_rear]}",
                  "  - {type: bushing, bodies: [chassis, lower_arm], at: lca_front, " + settings +
                      "\n  - {type: bushing, bodies: [chassis, lower_arm], at: lca_rear, " + settings);
  };
  const auto height = [](const std::string& text) {
    Simulation s = simulate(buildTestRig(suspension(text)));
    REQUIRE(s.settle().converged);
    return s.state().poses[0].p.z();
  };
  const double rigid = height(base);
  // Squashing the rubber lets the body down a little...
  const double squashed = height(withBushings("twist: 0"));
  CHECK(squashed < rigid);
  CHECK(squashed > rigid - 0.002);
  // ...and once extra weight has swung the arms away from their design
  // position, its resistance to twisting helps to hold the body up.
  const auto overloaded = [&](const std::string& twist) {
    return height(edited(withBushings(twist), "sprung_mass: 350", "sprung_mass: 550"));
  };
  CHECK(overloaded("twist: 600") > overloaded("twist: 0") + 0.002);

  // Very stiff parts must not make the simulation blow up.
  Simulation s = simulate(buildTestRig(suspension(withBushings("twist: 60, tilt: 900"))));
  REQUIRE(s.settle().converged);
  for (auto& p : s.editState().poses) p.p.z() += 0.04;
  s.refresh();
  for (int i = 0; i < 3000; ++i) s.step();
  CHECK(s.state().velocity.lpNorm<Eigen::Infinity>() < 0.05);

  // The geometry solver treats them as ideal joints: same alignment as before.
  Assembly soft = buildFixedChassis(suspension(withBushings("twist: 60")));
  Assembly hard = buildFixedChassis(suspension(base));
  SweepOptions o;
  o.points = 5;
  const SweepResult a = runSweep(soft, o), b = runSweep(hard, o);
  for (size_t i = 0; i < 5; ++i) {
    CHECK(a.rows[i].wheels[0].camber == Approx(b.rows[i].wheels[0].camber).margin(1e-9));
  }
}

TEST_CASE("linearised forces agree with finite differences") {
  // The Balance matrix is M - h^2 dF/dx, so dF/dx can be read back from it.
  const std::string base = templateText("suspension", "macpherson");
  const std::string text = edited(
      edited(base, "  - {type: revolute,  bodies: [chassis, lower_arm], axis: [lca_front, lca_rear]}",
             "  - {type: bushing, bodies: [chassis, lower_arm], at: lca_front, axis: [lca_front, lca_rear],\n"
             "     stiffness: {radial: 80000, axial: 20000, twist: 600, tilt: 900}}\n"
             "  - {type: bushing, bodies: [chassis, lower_arm], at: lca_rear, axis: [lca_front, lca_rear],\n"
             "     stiffness: {radial: 80000, axial: 20000, twist: 600, tilt: 900}}"),
      "  - {type: anti_roll_bar, at: upright.arb_link, stiffness: 9000}\n",
      "  - {type: torsion_spring, bodies: [chassis, lower_arm], axis: [lca_front, lca_rear], stiffness: 500, preload: 40}\n");
  const Assembly a = buildTestRig(suspension(edited(text, "  arb_link:     [ -10, 640, 420]\n", "")));
  std::vector<Pose> poses = a.system.designPoses();
  for (size_t i = 0; i < poses.size(); ++i) {
    const double f = static_cast<double>(i + 1);
    poses[i].advance(Vec3(0.002, -0.001, 0.003) * f, Vec3(0.004, 0.003, -0.005) * f);
  }
  const int n = a.system.velocityCount();
  const VecX rest = VecX::Zero(n);
  const double h = 0.01;
  std::vector<ForceOutput> outputs;
  const auto build = [&](const std::vector<Pose>& at) {
    StepEquations e;
    e.begin(a.system, {}, at, rest, Vec3::Zero(), h, StepEquations::Purpose::Balance);
    const MatX mass = e.matrix();
    applyForceElements(a, at, std::vector<double>(a.forces.size()), e, outputs);
    return std::pair<VecX, MatX>(e.rhs() / h, (mass - e.matrix()) / (h * h));
  };
  const MatX analytic = build(poses).second;
  MatX numeric(n, n);
  const double eps = 1e-6;
  for (int c = 0; c < n; ++c) {
    std::vector<Pose> up = poses, down = poses;
    for (size_t b = 0; b < poses.size(); ++b) {
      const int at = a.system.offset(static_cast<int>(b));
      Eigen::Matrix<double, 6, 1> d = Eigen::Matrix<double, 6, 1>::Zero();
      if (c >= at && c < at + 6) d[c - at] = eps;
      up[b].advance(d.head<3>(), d.tail<3>());
      down[b].advance(-d.head<3>(), -d.tail<3>());
    }
    numeric.col(c) = (build(up).first - build(down).first) / (2 * eps);
  }
  // The bushing slopes leave out small terms that vanish with its deflection.
  const double scale = numeric.cwiseAbs().maxCoeff();
  CHECK((analytic - numeric).cwiseAbs().maxCoeff() < 0.02 * scale);
}
