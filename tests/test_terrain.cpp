#include <algorithm>
#include <catch2/generators/catch_generators.hpp>
#include <random>

#include "core/ground.hpp"
#include "core/terrain.hpp"
#include "core/tire.hpp"
#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

const std::string kData = SUSP_TEST_DATA;

std::shared_ptr<const Terrain> buildTerrain(const std::string& layers, const std::string& extra = "") {
  const TerrainSpec spec = terrain(
      "size: {length: 100, width: 10}\ndefault_surface: {friction: 0.9}\nlayers:\n" + layers + extra);
  Diagnostics diag;
  auto t = Terrain::build(spec, diag);
  INFO(diag.toString());
  REQUIRE(t);
  return t;
}

std::string problemsBuilding(const std::string& layer) {
  Diagnostics diag;
  const auto doc = YamlDocument::fromText("size: {length: 100, width: 10}\nlayers:\n" + layer, "test.yaml", diag);
  if (const auto spec = loadTerrain(*doc, diag)) CHECK_FALSE(Terrain::build(*spec, diag));
  return diag.toString();
}

}  // namespace

TEST_CASE("each terrain layer has the shape its settings describe") {
  SECTION("bump") {
    const auto t = buildTerrain("  - {type: bump, x: 30, length: 0.5, height: 0.08}\n");
    CHECK(t->height(29.9, 0) == 0);
    CHECK(t->height(30.25, 0) == Approx(0.08));
    CHECK(t->height(30.25, 4.9) == Approx(0.08));
    CHECK(t->height(30.6, 0) == 0);
  }
  SECTION("bump on one side") {
    const auto t = buildTerrain("  - {type: bump, x: 30, length: 0.5, height: 0.08, y: 2, width: 2}\n");
    CHECK(t->height(30.25, 2) == Approx(0.08));
    CHECK(t->height(30.25, 0.9) == 0);
    CHECK(t->height(30.25, -2) == 0);
  }
  SECTION("half-round") {
    const auto t = buildTerrain("  - {type: half_round, x: 30, radius: 0.1}\n");
    CHECK(t->height(29.99, 0) == 0);
    CHECK(t->height(30.1, 0) == Approx(0.1));
    CHECK(t->height(30.16, 4.9) == Approx(0.08));  // 3-4-5 triangle
    CHECK(t->height(30.21, 0) == 0);
    const auto left = buildTerrain("  - {type: half_round, x: 30, radius: 0.1, y: 2, width: 1}\n");
    CHECK(left->height(30.1, 2.4) == Approx(0.1));
    CHECK(left->height(30.1, 1.4) == 0);
  }
  SECTION("step up and down") {
    const auto t = buildTerrain("  - {type: step, x: 10, height: 0.1}\n  - {type: step, x: 20, height: -0.1}\n");
    CHECK(t->height(9.99, 0) == 0);
    CHECK(t->height(10.03, 0) == Approx(0.1));
    CHECK(t->height(19, 0) == Approx(0.1));
    CHECK(t->height(21, 0) == Approx(0).margin(1e-12));
  }
  SECTION("slope") {
    const auto t = buildTerrain("  - {type: slope, x: 10, length: 20, angle: 10}\n");
    CHECK((t->height(21, 0) - t->height(19, 0)) / 2 == Approx(std::tan(10 * kDeg)));
    CHECK(t->height(90, 0) == Approx(19 * std::tan(10 * kDeg)));  // 1 m of the length is easing
  }
  SECTION("sine with the sides out of step") {
    const auto t = buildTerrain("  - {type: sine, x: 0, length: 60, amplitude: 0.1, wavelength: 6, side_phase: 180}\n");
    double left = 0, right = 0;
    for (double x = 20; x < 32; x += 0.01) {
      left = std::max(left, t->height(x, 0.75));
      right = std::max(right, t->height(x, -0.75));
      CHECK(t->height(x, 0.75) == Approx(-t->height(x, -0.75)).margin(1e-9));
    }
    CHECK(left == Approx(0.1).margin(1e-4));
    CHECK(right == Approx(0.1).margin(1e-4));
  }
  SECTION("side slope") {
    const auto t = buildTerrain("  - {type: side_slope, x: 20, length: 20, angle: 25}\n");
    CHECK(t->height(30, 2) == Approx(2 * std::tan(25 * kDeg)));  // the left side is higher
    CHECK(t->height(30, -2) == Approx(-2 * std::tan(25 * kDeg)));
    CHECK(t->height(30, 0) == 0);
    CHECK(t->height(19.9, 2) == 0);
    CHECK(t->height(40.1, 2) == 0);
  }
  SECTION("boulder") {
    for (const auto& [size, height] : {std::pair(1.6, 0.5), std::pair(0.6, 0.6), std::pair(1.0, 0.2)}) {
      for (int seed = 1; seed <= 8; ++seed) {
        INFO(size << " m across, " << height << " m high, seed " << seed);
        const auto t = buildTerrain("  - {type: boulder, x: 30, y: 1, size: " + std::to_string(size) + ", height: " +
                                    std::to_string(height) + ", seed: " + std::to_string(seed) + "}\n");
        CHECK(t->height(30 + 0.5 * size, 1) == Approx(height).epsilon(0.02));
        CHECK(t->heightWithoutRocks(30 + 0.5 * size, 1) == 0);
        for (double a = 0; a < 2 * kPi; a += 0.1) {
          const auto at = [&](double r) { return t->height(30 + 0.5 * size + r * std::cos(a), 1 + r * std::sin(a)); };
          CHECK(at(0.5 * size + 0.03) == 0);  // it ends within its circle...
          CHECK(at(0.30 * size) > 0);         // ...and fills most of it
          CHECK(at(0.2 * size) <= height * 1.02);
        }
      }
    }
  }
  SECTION("pothole and ditch") {
    const auto t = buildTerrain("  - {type: pothole, x: 10, y: 0.7, length: 1, width: 0.6, depth: 0.08}\n"
                                "  - {type: ditch, x: 20, length: 2, depth: 0.3}\n");
    CHECK(t->height(10.5, 0.7) == Approx(-0.08));
    CHECK(t->height(10.5, 0.3) == 0);
    CHECK(t->height(10.5, -0.7) == 0);
    CHECK(t->height(21, -3) == Approx(-0.3));
  }
  SECTION("layers add up, and edges carry on outwards") {
    const auto t = buildTerrain("  - {type: step, x: 10, height: 0.1}\n  - {type: bump, x: 20, length: 1, height: 0.05}\n");
    CHECK(t->height(20.5, 0) == Approx(0.15));
    CHECK(t->height(500, 0) == Approx(0.1));
    CHECK(t->height(20.5, 80) == Approx(0.15));
  }
}

TEST_CASE("random roads have the ISO 8608 roughness of their class") {
  // Measure the spectrum of straight tracks and compare it with
  // G(n) = G0 (n / 0.1)^-2, averaging over seeds and tracks.
  const auto density = [](char roadClass, double low, double high) {
    double total = 0;
    int tracks = 0;
    for (int seed = 1; seed <= 6; ++seed) {
      const auto t = buildTerrain("  - {type: iso8608, class: " + std::string(1, roadClass) +
                                  ", seed: " + std::to_string(seed) + "}\n");
      for (double y : {-3.0, -1.0, 1.0, 3.0}) {
        constexpr int n = 1000;
        constexpr double dx = 0.1;
        std::vector<double> z(n);
        for (int i = 0; i < n; ++i) {
          // A smooth window keeps the long waves from leaking into the rest.
          z[static_cast<size_t>(i)] = t->height(i * dx, y) * (1 - std::cos(2 * kPi * i / n));
        }
        double power = 0;
        int lines = 0;
        for (int k = static_cast<int>(low * n * dx); k <= static_cast<int>(high * n * dx); ++k, ++lines) {
          double c = 0, s = 0;
          for (int i = 0; i < n; ++i) {
            c += z[static_cast<size_t>(i)] * std::cos(2 * kPi * k * i / n);
            s += z[static_cast<size_t>(i)] * std::sin(2 * kPi * k * i / n);
          }
          const double wave = k / (n * dx);
          power += 2 * dx / n * (c * c + s * s) / 1.5 * (wave / 0.1) * (wave / 0.1);
        }
        total += power / lines;
        ++tracks;
      }
    }
    return total / tracks;
  };
  // Class C: G0 = 256e-6 m^3, in three separate ranges of wavelength.
  CHECK(density('C', 0.05, 0.2) == Approx(256e-6).epsilon(0.25));
  CHECK(density('C', 0.2, 0.8) == Approx(256e-6).epsilon(0.2));
  CHECK(density('C', 0.8, 2.0) == Approx(256e-6).epsilon(0.2));
  CHECK(density('E', 0.2, 0.8) == Approx(4096e-6).epsilon(0.2));

  // Same seed, same road; another seed, another road.
  const auto a = buildTerrain("  - {type: iso8608, class: C, seed: 5}\n");
  const auto b = buildTerrain("  - {type: iso8608, class: C, seed: 5}\n");
  const auto c = buildTerrain("  - {type: iso8608, class: C, seed: 6}\n");
  CHECK(a->height(33.3, 1.2) == b->height(33.3, 1.2));
  CHECK(a->height(33.3, 1.2) != c->height(33.3, 1.2));
}

TEST_CASE("rocks cover the share of the ground that their layer says") {
  const auto field = [](double cover, int seed, const std::string& more = "") {
    return buildTerrain("  - {type: rocks, x: 20, length: 30, y: 1, width: 6, size: [0.2, 0.8], cover: " + std::to_string(cover) +
                        ", seed: " + std::to_string(seed) + more + "}\n");
  };
  for (double cover : {0.2, 0.45, 0.65}) {
    for (int seed : {1, 2, 3}) {
      INFO("cover " << cover << ", seed " << seed);
      const auto t = field(cover, seed);
      int hidden = 0, all = 0;
      double highest = 0;
      for (double x = 20; x < 50; x += 0.05) {
        for (double y = -2; y < 4; y += 0.05, ++all) {
          const double h = t->height(x, y);
          hidden += h > 0.01;
          highest = std::max(highest, h);
          // Rocks have the grip of rock, and the ground between them its own.
          if (h > 0.01) CHECK(t->frictionAt({x, y, h}) == Approx(0.9));
        }
      }
      CHECK(static_cast<double>(hidden) / all == Approx(cover).epsilon(0.12));
      CHECK(highest > 0.3 * 0.7);   // at least one large rock
      CHECK(highest < 0.65 * 0.8 + 0.01);
      for (double y = -5; y <= 5; y += 0.1) {
        CHECK(t->height(19.95, y) == 0);
        CHECK(t->height(50.05, y) == 0);
      }
      for (double x = 0; x <= 100; x += 0.1) {
        CHECK(t->height(x, -2.05) == 0);
        CHECK(t->height(x, 4.05) == 0);
      }
    }
  }

  // Same seed, same rocks; another seed, other rocks.
  const auto a = field(0.6, 5), b = field(0.6, 5), c = field(0.6, 6);
  double same = 0, other = 0;
  for (double x = 20; x < 50; x += 0.1) {
    same += std::abs(a->height(x, 1) - b->height(x, 1));
    other += std::abs(a->height(x, 1) - c->height(x, 1));
  }
  CHECK(same == 0);
  CHECK(other > 5);

  // A patch lies on top of the rocks, and rocks can be slippery by themselves.
  const auto iced = buildTerrain("  - {type: boulder, x: 30, size: 1}\n  - {type: boulder, x: 40, size: 1, friction: 0.3}\n",
                                 "patches:\n  - {x: [30.4, 35], friction: 0.1}\n");
  CHECK(iced->frictionAt({30.3, 0, 0}) == 0.9);
  CHECK(iced->frictionAt({30.5, 0, 0}) == 0.1);
  CHECK(iced->frictionAt({40.5, 0, 0}) == 0.3);
  CHECK(iced->frictionAt({45, 0, 0}) == 0.9);
  CHECK(iced->frictionWithoutRocks(40.5, 0) == 0.9);
  CHECK(iced->boulders().size() == 2);
}

TEST_CASE("pictures become height") {
  // Brightness rises from left to right, and the top half is twice as bright.
  const auto t = buildTerrain("  - {type: heightmap, file: " + kData + "/ramp16.png, x: 40, length: 8, width: 6, max_height: 0.4}\n");
  CHECK(t->height(39.9, 0) == 0);
  CHECK(t->height(40, 2.9) == Approx(0).margin(1e-6));
  CHECK(t->height(48, 2.9) == Approx(0.4).epsilon(1e-4));   // top of the picture = left of the road
  CHECK(t->height(48, -2.9) == Approx(0.2).epsilon(1e-4));
  CHECK(t->height(44, 2.9) == Approx(0.2).epsilon(1e-4));
  CHECK(t->height(44, 4) == 0);
}

TEST_CASE("measured profiles are followed on both sides") {
  const TerrainSpec spec = terrain("size: {length: 60, width: 8}\nlayers:\n"
                                   "  - {type: profile, file: " + kData + "/../../examples/measured_road.csv, x: 10}\n");
  Diagnostics diag;
  const auto t = Terrain::build(spec, diag);
  INFO(diag.toString());
  REQUIRE(t);
  // The trench at 12 m along the file is deeper on the left.
  CHECK(t->height(22, 0.75) < -0.02);
  CHECK(t->height(22, 0.75) < t->height(22, -0.75));
  CHECK(t->height(5, 0) == Approx(0).margin(1e-6));
}

TEST_CASE("bad data files are explained") {
  CHECK_THAT(problemsBuilding("  - {type: profile, file: " + kData + "/bad_profile.csv}\n"),
             ContainsSubstring("bad_profile.csv:4: error: x must increase"));
  CHECK_THAT(problemsBuilding("  - {type: profile, file: " + kData + "/bad_words.csv}\n"),
             ContainsSubstring("bad_words.csv:3: error: expected only numbers"));
  CHECK_THAT(problemsBuilding("  - {type: mesh, file: " + kData + "/bad_face.obj, position: [0, 0, 0]}\n"),
             ContainsSubstring("bad_face.obj:4: error: face refers to a vertex that does not exist: '9'"));
  CHECK_THAT(problemsBuilding("  - {type: heightmap, file: " + kData + "/not_a_picture.png, x: 0, max_height: 1}\n"),
             ContainsSubstring("cannot read this as a picture"));
}

TEST_CASE("rays find the first surface they meet") {
  std::mt19937 rng(11);
  std::uniform_real_distribution<double> u(-1, 1);

  const auto onGround = [&](const std::shared_ptr<const Terrain>& t) {
    int hits = 0;
    for (int k = 0; k < 2000; ++k) {
      const double x = 50 + 3 * u(rng), y = 2 * u(rng);
      const Vec3 from(x, y, t->height(x, y) + 0.25 + 0.05 * u(rng));
      const Vec3 direction = Vec3(u(rng), 0.3 * u(rng), -1).normalized();
      const auto found = t->raycast(from, direction, 0.3);
      // March along the ray in tiny steps for comparison.
      double expected = -1;
      for (double s = 0; s <= 0.3 && expected < 0; s += 0.0005) {
        const Vec3 p = from + s * direction;
        if (p.z() <= t->height(p.x(), p.y())) expected = s;
      }
      if (expected >= 0 && expected < 0.299) {
        REQUIRE(found);
        CHECK(std::abs(*found - expected) < 0.002);
        ++hits;
      }
    }
    CHECK(hits > 500);
  };
  SECTION("on uneven ground") {
    onGround(buildTerrain("  - {type: iso8608, class: F, seed: 2}\n  - {type: step, x: 50, height: 0.2}\n"));
  }

  SECTION("among many triangles") {
    TriangleMesh soup;
    for (int k = 0; k < 400; ++k) {
      const Vec3 c(3 * u(rng), 3 * u(rng), 3 * u(rng));
      const int at = static_cast<int>(soup.vertices.size());
      for (int i = 0; i < 3; ++i) soup.vertices.push_back(c + 0.5 * Vec3(u(rng), u(rng), u(rng)));
      soup.triangles.push_back({at, at + 1, at + 2});
    }
    const MeshSearch search(soup);
    int hits = 0;
    for (int k = 0; k < 1000; ++k) {
      const Vec3 from(4 * u(rng), 4 * u(rng), 4 * u(rng));
      const Vec3 direction = Vec3(u(rng), u(rng), u(rng)).normalized();
      const auto found = search.raycast(from, direction, 5);
      // Compare with testing every triangle on its own.
      double best = 5;
      for (size_t i = 0; i < soup.triangles.size(); ++i) {
        TriangleMesh one;
        for (int corner : soup.triangles[i]) one.vertices.push_back(soup.vertices[static_cast<size_t>(corner)]);
        one.triangles.push_back({0, 1, 2});
        best = MeshSearch(one).raycast(from, direction, best).value_or(best);
      }
      CHECK(found.has_value() == (best < 5));
      if (found) CHECK(*found == Approx(best));
      hits += found.has_value();
    }
    CHECK(hits > 100);
  }
}

TEST_CASE("a wheel on a plane feels its exact depth and direction") {
  const double radius = 0.3, width = 0.2;
  const WheelProbe probe(radius, width);
  const FlatGround flat;
  for (double depth : {0.001, 0.005, 0.02, 0.06, 0.15}) {
    const WheelContact c = probe.find(flat, {2, 1, radius - depth}, Vec3::UnitY());
    CHECK(c.depth == Approx(depth).epsilon(1e-3));
    CHECK(c.normal.isApprox(Vec3::UnitZ(), 1e-9));
    CHECK((c.point - Vec3(2, 1, 0)).norm() < 1e-4);
  }
  CHECK(probe.find(flat, {0, 0, radius + 0.001}, Vec3::UnitY()).depth == 0);

  // Leaning 4 degrees: the ground still pushes straight up.
  const Vec3 leaning(0, std::cos(4 * kDeg), std::sin(4 * kDeg));
  const WheelContact c = probe.find(flat, {0, 0, radius * std::cos(4 * kDeg) - 0.02}, leaning);
  CHECK(c.normal.isApprox(Vec3::UnitZ(), 0.01));
  CHECK(c.depth == Approx(0.02).epsilon(0.1));

  // On a 12 degree hill the push is square to the hill.
  const auto hill = buildTerrain("  - {type: slope, x: 0, length: 90, angle: 12}\n");
  const Vec3 square(-std::sin(12 * kDeg), 0, std::cos(12 * kDeg));
  const Vec3 on(40, 0, hill->height(40, 0));
  const WheelContact h = probe.find(*hill, on + (radius - 0.02) * square, Vec3::UnitY());
  CHECK(h.normal.isApprox(square, 1e-3));
  CHECK(h.depth == Approx(0.02).epsilon(0.02));
}

TEST_CASE("wheels react to edges and gaps like round, springy objects") {
  const double radius = 0.3;
  const WheelProbe probe(radius, 0.2);
  SECTION("a kerb pushes back and up") {
    const auto t = buildTerrain("  - {type: step, x: 50, height: 0.1, ramp: 0.001}\n");
    const WheelContact c = probe.find(*t, {49.80, 0, radius - 0.01}, Vec3::UnitY());
    CHECK(c.normal.x() < -0.2);
    CHECK(c.normal.z() > 0.2);
    // Rolling up to it, nothing is felt until the tire touches the edge.
    CHECK(probe.find(*t, {49.75, 0, radius + 0.001}, Vec3::UnitY()).depth == 0);
  }
  SECTION("a narrow gap is bridged") {
    const auto t = buildTerrain("  - {type: pothole, x: 50, length: 0.04, width: 4, depth: 0.2, edge: 0.005}\n");
    const WheelContact c = probe.find(*t, {50.02, 0, radius - 0.02}, Vec3::UnitY());
    CHECK(c.depth > 0.012);
    CHECK(c.normal.z() > 0.99);
  }
  SECTION("the underside of a model can be hit from below") {
    TriangleMesh slab;
    slab.vertices = {{-1, -1, 0.5}, {1, -1, 0.5}, {1, 1, 0.5}, {-1, 1, 0.5}};
    slab.triangles = {{0, 1, 2}, {0, 2, 3}};
    const MeshSearch search(slab);
    CHECK(search.raycast({0.2, 0.1, 0.1}, Vec3::UnitZ(), 1).value_or(0) == Approx(0.4));
    CHECK_FALSE(search.raycast({0.2, 0.1, 0.1}, -Vec3::UnitZ(), 1));
  }
}

namespace {

// Ground that only exists where `inside` says; elsewhere there is a deep hole.
struct Plateau : FlatGround {
  double from, to;
  Plateau(double a, double b) : from(a), to(b) {}
  std::optional<double> raycast(const Vec3& at, const Vec3& direction, double reach) const override {
    const auto t = FlatGround::raycast(at, direction, reach);
    if (!t) return t;
    const double x = at.x() + *t * direction.x();
    return x >= from && x <= to ? t : std::nullopt;
  }
};

}  // namespace

TEST_CASE("a tire's footprint is as long as the measured one") {
  // P235/55R19 at 2.3 bar, 24.3 mm of squash (Lee and Taheri, 2019).
  CHECK(WheelProbe(0.374, 0.235).footprint(0.0243) == Approx(0.172).margin(0.004));

  // Only the ground under the footprint matters.
  const WheelProbe probe(0.5, 0.3);
  const double squash = 0.04, half = 0.5 * probe.footprint(squash);
  const auto depthOn = [&](double share) {
    return probe.find(Plateau(-share * half, share * half), Vec3(0, 0, 0.5 - squash), Vec3::UnitY()).depth;
  };
  CHECK(depthOn(10) == Approx(squash).epsilon(1e-6));
  CHECK(depthOn(1.2) == Approx(squash).epsilon(0.01));
  CHECK(depthOn(0.6) < 0.97 * squash);
}

TEST_CASE("a narrow obstacle carries less than flat ground, but not much less") {
  const WheelProbe probe(0.5, 0.3);
  const double squash = 0.05;
  const auto carried = [&](const std::string& layer, double top) {
    const auto t = buildTerrain(layer);
    return probe.find(*t, Vec3(50, 0, 0.5 + top - squash), Vec3::UnitY()).depth / squash;
  };
  const double small = carried("  - {type: half_round, x: 49.9, radius: 0.1}\n", 0.1);
  const double large = carried("  - {type: half_round, x: 49.8, radius: 0.2}\n", 0.2);
  // Spokes that squash one by one, without a belt, would carry 0.53 and 0.66.
  INFO("share of the load on flat ground: " << small << " on 100 mm, " << large << " on 200 mm");
  CHECK(small > 0.62);
  CHECK(large > small);
  CHECK(large < 0.9);
}

TEST_CASE("a tire can follow a measured load curve") {
  WheelSpec w;
  w.tire.loadCurve = {{0, 0.02, 0.05, 0.06}, {0, 3000, 12000, 40000}};
  double stiffness = 0;
  CHECK(squashForce(w, 0.035, &stiffness) == Approx(7500));
  CHECK(stiffness == Approx(300000));
  CHECK(squashForce(w, 0.055, &stiffness) == Approx(26000));
  CHECK(stiffness == Approx(2.8e6));
}

TEST_CASE("grip patches change the surface") {
  const auto t = buildTerrain("  - {type: bump, x: 1, length: 1, height: 0}\n",
                              "patches:\n  - {x: [20, 30], friction: 0.2}\n  - {x: [25, 30], y: [0, 5], friction: 0.1}\n");
  CHECK(t->frictionAt({10, 0, 0}) == 0.9);
  CHECK(t->frictionAt({22, 1, 0}) == 0.2);
  CHECK(t->frictionAt({27, 1, 0}) == 0.1);
  CHECK(t->frictionAt({27, -1, 0}) == 0.2);
}

TEST_CASE("the grip curve has the right start, peak and slide") {
  TireSpec tire;
  tire.friction = 1.0;
  tire.loadSensitivity = 0;
  TireInput in;
  in.load = 4000;
  in.rolling = 20;
  // Side force while sliding steadily at the speed that keeps this slip.
  const auto side = [&](double slip) {
    in.slideY = -slip * in.rolling;
    return evaluateGrip(tire, {0, slip}, in).y;
  };
  CHECK(side(0) == 0);
  CHECK(side(1e-4) / 1e-4 == Approx(4000 * tire.corneringStiffness).epsilon(1e-3));
  double most = 0;
  for (double s = 0; s < 1; s += 0.001) most = std::max(most, side(s));
  CHECK(most == Approx(4000).epsilon(1e-4));
  CHECK(side(3) < 0.9 * most);
  CHECK(side(3) > 0.75 * most);
  CHECK(side(-0.05) == Approx(-side(0.05)));

  // Braking and cornering share one limit.
  in.slideY = 0;
  for (double angle = 0; angle < 2 * kPi; angle += 0.3) {
    const TireGrip g = evaluateGrip(tire, {0.2 * std::cos(angle), 0.2 * std::sin(angle)}, in);
    CHECK(std::hypot(g.x, g.y) <= 4000 * (1 + 1e-9));
  }
  // A surface of grip 0.2 allows a fifth of the force.
  in.surface = 0.2;
  most = 0;
  for (double s = 0; s < 1; s += 0.001) most = std::max(most, side(s));
  CHECK(most == Approx(800).epsilon(1e-3));

  // Truck tires grip less sideways than lengthways.
  in.surface = 1;
  tire.sideFriction = 0.7;
  most = 0;
  double mostAlong = 0;
  for (double s = 0; s < 1; s += 0.001) {
    most = std::max(most, side(s));
    in.slideY = 0;
    in.slideX = -s * in.rolling;
    mostAlong = std::max(mostAlong, evaluateGrip(tire, {s, 0}, in).x);
    in.slideX = 0;
  }
  CHECK(most == Approx(0.7 * 4000).epsilon(1e-3));
  CHECK(mostAlong == Approx(4000).epsilon(1e-3));
  CHECK(side(1e-4) / 1e-4 == Approx(4000 * tire.corneringStiffness).epsilon(1e-3));

  // Doubling the load loses the stated share of grip.
  tire.loadSensitivity = 0.1;
  CHECK(peakFriction(tire, 8000).x() == Approx(0.9 * peakFriction(tire, 4000).x()));
}

TEST_CASE("slip builds up over the relaxation length") {
  TireSpec tire;
  TireInput in;
  in.load = 4000;
  in.rolling = 10;
  in.slideY = -0.4;  // slip angle of 0.04 rad to the left
  TireSlip slip;
  double rolled = 0;
  while (rolled < tire.relaxationLength) {
    slip = advanceSlip(tire, slip, in);
    rolled += in.rolling * in.timeStep;
  }
  CHECK(slip.y == Approx(0.04 * (1 - std::exp(-1))).epsilon(0.03));
  for (int i = 0; i < 1000; ++i) slip = advanceSlip(tire, slip, in);
  CHECK(slip.y == Approx(0.04).epsilon(1e-6));

  // A leaning wheel that rolls straight ends up with its camber thrust...
  in.slideY = 0;
  in.lean = 0.05;
  for (int i = 0; i < 1000; ++i) slip = advanceSlip(tire, slip, in);
  CHECK(evaluateGrip(tire, slip, in).y == Approx(4000 * tire.camberStiffness * 0.05).epsilon(0.01));
  // ...but has none while it stands still.
  in.rolling = 0;
  CHECK(advanceSlip(tire, {}, in).y == 0);
}

TEST_CASE("the slope of the grip curve agrees with finite differences") {
  TireSpec tire;
  tire.sideFriction = GENERATE(1.0, 0.6);
  for (double rolling : {0.0, 1.0, 25.0}) {
    for (double x : {0.0, 0.02, -0.05}) {
      for (double y : {0.0, 0.03, -0.04}) {
        TireInput in;
        in.load = 5000;
        in.lean = 0.02;
        in.rolling = rolling;
        in.slideX = 0.05;
        in.slideY = -0.02;
        const TireSlip slip{x, y};
        const Eigen::Matrix2d exact = evaluateGrip(tire, slip, in).perSlide;
        constexpr double e = 1e-6;
        for (int k = 0; k < 2; ++k) {
          TireInput up = in, down = in;
          (k == 0 ? up.slideX : up.slideY) += e;
          (k == 0 ? down.slideX : down.slideY) -= e;
          const TireGrip a = evaluateGrip(tire, slip, up), b = evaluateGrip(tire, slip, down);
          const Eigen::Vector2d numeric((a.x - b.x) / (2 * e), (a.y - b.y) / (2 * e));
          INFO("rolling " << rolling << " slip " << x << ", " << y << " column " << k);
          CHECK((exact.col(k) - numeric).norm() < 1e-4 * (1 + numeric.norm()));
        }
      }
    }
  }
}
