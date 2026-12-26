// A suspension rolling over terrain on the test rig.
#include "core/simulation.hpp"
#include "core/telemetry.hpp"
#include "core/terrain.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;

namespace {

std::shared_ptr<const Ground> ground(const std::string& layers, double length = 100) {
  Diagnostics diag;
  const auto t = Terrain::build(
      terrain("size: {length: " + std::to_string(length) + ", width: 10}\nstart_x: 3\nlayers:\n" + layers), diag);
  INFO(diag.toString());
  REQUIRE(t);
  return t;
}

Simulation rollingRig(const std::string& name, std::shared_ptr<const Ground> on, double speed,
                      double step = 0.001) {
  Simulation s(buildTestRig(suspensionTemplate(name)), std::move(on), step);
  s.placeAt(3, 0);
  REQUIRE(s.settle().converged);
  s.setSpeed(speed);
  return s;
}

double averageLoad(const Simulation& s) {
  double load = 0;
  for (const auto& w : s.wheels()) load += w.load / static_cast<double>(s.wheels().size());
  return load;
}

struct RollResult {
  double peakLoad = 0, leastLoad = 1e9, meanLoad = 0, peakTravel = -1e9, leastTravel = 1e9;
  double worstJoint = 0;
};

RollResult roll(Simulation& s, double untilX) {
  RollResult r;
  int n = 0;
  Telemetry t(s);
  while (s.state().poses[0].p.x() < untilX) {
    s.step();
    if (++n % 5 == 0) t.sample();
    for (const auto& w : s.wheels()) {
      r.peakLoad = std::max(r.peakLoad, w.load);
      r.leastLoad = std::min(r.leastLoad, w.load);
    }
    r.meanLoad += averageLoad(s);
    r.worstJoint = std::max(r.worstJoint, s.jointError());
    REQUIRE(s.state().velocity.allFinite());
  }
  r.meanLoad /= n;
  for (double v : t.find("left_travel_mm")->values) {
    r.peakTravel = std::max(r.peakTravel, v);
    r.leastTravel = std::min(r.leastTravel, v);
  }
  return r;
}

double weightPerWheel(const Simulation& s) {
  double weight = 0;
  for (const auto& b : s.assembly().system.bodies()) weight += b.mass * kGravity;
  return weight / static_cast<double>(s.wheels().size());
}

}  // namespace

TEST_CASE("wheels roll freely without slipping") {
  Simulation s = rollingRig("trailing_arm", std::make_shared<FlatGround>(), 12);
  for (int i = 0; i < 2000; ++i) s.step();
  const auto& w = s.wheels()[0];
  const double radius = 0.3 - w.contact.depth;
  CHECK(s.wheelSpin(0) * radius == Approx(12).epsilon(2e-3));
  // The only drag is rolling resistance: 1.2% of the load.
  CHECK(-w.gripX == Approx(0.012 * w.load).epsilon(0.02));
  CHECK(averageLoad(s) == Approx(weightPerWheel(s)).epsilon(2e-3));
}

TEST_CASE("the static load equals the weight on any ground") {
  for (const char* layer : {"  - {type: slope, x: 0, length: 50, angle: 10}\n",
                            "  - {type: iso8608, class: F, seed: 3}\n",
                            "  - {type: bump, x: 2.8, length: 0.4, height: 0.05}\n",
                            "  - {type: sine, x: 0, length: 40, amplitude: 0.08, wavelength: 6, side_phase: 180}\n"}) {
    INFO(layer);
    Simulation s(buildTestRig(suspensionTemplate("macpherson")), ground(layer));
    s.placeAt(12, 0);
    REQUIRE(s.settle().converged);
    // Only the upward part of the push carries weight; the rails take the rest.
    double upward = 0;
    for (const auto& w : s.wheels()) upward += w.force.z();
    CHECK(upward == Approx(2 * weightPerWheel(s)).epsilon(1e-6));
  }
}

TEST_CASE("a rig rolls over every kind of layer") {
  const std::string examples = std::string(SUSP_TEST_DATA) + "/../../examples/";
  struct Case {
    std::string name, layer;
    double speed;
    double expectedPeak;  // times the static load, at least
  };
  const Case cases[] = {
      {"iso8608", "  - {type: iso8608, class: D, seed: 1}\n", 15, 1.2},
      {"bump", "  - {type: bump, x: 10, length: 0.6, height: 0.07}\n", 8, 1.5},
      {"half-round", "  - {type: half_round, x: 10, radius: 0.06}\n", 6, 1.5},
      {"step up", "  - {type: step, x: 10, height: 0.08}\n", 6, 1.5},
      {"step down", "  - {type: step, x: 10, height: -0.15}\n", 6, 1.3},
      {"slope", "  - {type: slope, x: 10, length: 10, angle: 12}\n", 8, 1.1},
      {"sine", "  - {type: sine, x: 8, length: 14, amplitude: 0.05, wavelength: 3, side_phase: 180}\n", 6, 1.2},
      {"pothole", "  - {type: pothole, x: 10, y: 0.75, length: 0.9, width: 0.7, depth: 0.08}\n", 8, 1.4},
      {"ditch", "  - {type: ditch, x: 10, length: 3, depth: 0.25}\n", 6, 1.3},
      {"side slope", "  - {type: side_slope, x: 8, length: 14, angle: 12}\n", 5, 1.1},
      {"rocks", "  - {type: rocks, x: 8, length: 14, size: [0.1, 0.3], cover: 0.5}\n", 2, 1.2},
      {"boulder", "  - {type: boulder, x: 10, y: 0.75, size: 0.8, height: 0.12}\n", 3, 1.2},
      {"heightmap", "  - {type: heightmap, file: " + examples + "rocks.png, x: 8, max_height: 0.1}\n", 3, 1.2},
      {"profile", "  - {type: profile, file: " + examples + "measured_road.csv, x: 5}\n", 10, 1.1},
      {"mesh", "  - {type: mesh, file: " + examples + "log.obj, position: [12, 0, 0]}\n", 4, 1.5},
  };
  for (const char* design : {"double_wishbone", "solid_axle"}) {
    for (const Case& c : cases) {
      INFO(design << " over " << c.name);
      Simulation s = rollingRig(design, ground(c.layer), c.speed);
      const double still = averageLoad(s);
      const RollResult r = roll(s, 28);
      CHECK(r.peakLoad > c.expectedPeak * still);
      CHECK(r.peakLoad < 12 * still);
      CHECK(r.worstJoint < 1e-6);
      CHECK(r.peakTravel < 160);  // the bump stops held
      CHECK(r.leastTravel > -160);
      // The wheels stayed on top of the ground.
      for (const auto& w : s.assembly().wheels) {
        const Vec3 p = s.state().poses[static_cast<size_t>(w.center.body)].toWorld(w.center.local);
        CHECK(p.z() - s.ground().height(p.x(), p.y()) > 0.6 * w.spec.radius);
      }
    }
  }
}

TEST_CASE("a hard kerb strike does not break the simulation") {
  // 14 cm at 54 km/h: the tire bottoms out on its rim and the wheel flies off.
  for (const auto& name : templateNames("suspension")) {
    if (name == "pushrod") continue;  // a racing car would lose its nose
    INFO(name);
    Simulation s = rollingRig(name, ground("  - {type: step, x: 10, height: 0.14}\n"), 15);
    const RollResult r = roll(s, 40);
    CHECK(r.peakLoad > 3 * weightPerWheel(s));
    CHECK(r.worstJoint < 1e-5);
    CHECK(averageLoad(s) == Approx(weightPerWheel(s)).epsilon(0.25));
  }
}

TEST_CASE("results do not depend on the time step") {
  const auto on = ground("  - {type: iso8608, class: C, seed: 4}\n  - {type: bump, x: 12, length: 0.8, height: 0.06}\n");
  Simulation coarse = rollingRig("macpherson", on, 10, 0.001), fine = rollingRig("macpherson", on, 10, 0.00025);
  const RollResult a = roll(coarse, 25), b = roll(fine, 25);
  CHECK(a.peakLoad == Approx(b.peakLoad).epsilon(0.02));
  CHECK(a.peakTravel == Approx(b.peakTravel).epsilon(0.02));
  CHECK(a.leastTravel == Approx(b.leastTravel).epsilon(0.02));
}

TEST_CASE("an axle can rest on a rock between its wheels") {
  // 34 cm high, where the differential has 35 cm minus the squash of the tires.
  Simulation s(buildTestRig(suspensionTemplate("crawler_rear")),
               ground("  - {type: half_round, x: 11.66, radius: 0.34, width: 0.5}\n"));
  s.placeAt(12, 0);
  REQUIRE(s.settle().converged);
  double upward = 0;
  for (const auto& w : s.wheels()) upward += w.force.z();
  CHECK(s.skidContact() > 2000);
  CHECK(upward + s.skidContact() == Approx(2 * weightPerWheel(s)).epsilon(1e-3));
  CHECK(s.bodyContact() == 0);
}

TEST_CASE("a hard part that meets a wall is stopped by it, not thrown over it") {
  Assembly a;
  Body block;
  block.mass = 500;
  block.inertia = 50 * Mat3::Identity();
  a.chassis = a.system.addBody(block);
  a.hardPoints.push_back({{a.chassis, Vec3(0.2, 0, 0)}, true});
  Simulation s(std::move(a), ground("  - {type: step, x: 10, height: 0.6}\n"));
  s.gravity.setZero();
  s.editState().poses[0].p = Vec3(9, 0, 0.3);
  s.editState().velocity[0] = 1.5;
  s.refresh();
  double furthest = 0;
  while (s.state().time < 1.2) {
    s.step();
    furthest = std::max(furthest, s.state().poses[0].p.x() + 0.2);
  }
  CHECK(furthest > 10);
  CHECK(furthest < 10.05);
  CHECK(s.linearVelocity(0).x() < 0);
  CHECK(std::abs(s.linearVelocity(0).z()) < 0.4);
}
