#include <catch2/catch_approx.hpp>
#include <catch2/matchers/catch_matchers_string.hpp>

#include "helpers.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;
using Catch::Matchers::ContainsSubstring;

namespace {

Diagnostics problemsIn(const std::string& kind, const std::string& text) {
  Diagnostics diag;
  if (const auto doc = YamlDocument::fromText(text, "test.yaml", diag)) {
    if (kind == "suspension") loadSuspension(*doc, diag);
    if (kind == "terrain") loadTerrain(*doc, diag);
  }
  return diag;
}

struct BrokenCase {
  const char* what;     // description
  const char* from;     // text in the template...
  const char* to;       // ...replaced by this
  const char* near;     // text on the line that must be blamed ("" for none)
  const char* message;  // part of the message that must appear
};

void checkBroken(const std::string& kind, const std::string& base, const BrokenCase& c) {
  INFO(c.what);
  const std::string text = edited(base, c.from, c.to);
  const Diagnostics diag = problemsIn(kind, text);
  INFO("messages:\n" << diag.toString());
  REQUIRE(diag.hasErrors());
  const int line = std::string(c.near).empty() ? 0 : lineContaining(text, c.near);
  bool found = false;
  for (const auto& d : diag.all()) {
    if (d.severity == Diagnostic::Severity::Error && d.line == line &&
        d.message.find(c.message) != std::string::npos) {
      found = true;
    }
  }
  INFO("expected on line " << line << ": " << c.message);
  CHECK(found);
}

}  // namespace

TEST_CASE("every starter template loads without a single complaint") {
  REQUIRE(templateNames("suspension").size() >= 5);
  REQUIRE(templateNames("terrain").size() >= 5);
  for (const auto& t : embeddedTemplates()) {
    INFO(t.kind << " " << t.name);
    CHECK_FALSE(t.summary().empty());
    if (t.kind != "suspension" && t.kind != "terrain") continue;
    const Diagnostics diag = problemsIn(t.kind, t.text);
    INFO(diag.toString());
    CHECK(diag.all().empty());
  }
}

TEST_CASE("a suspension file is read in SI units") {
  const SuspensionSpec s = suspensionTemplate("double_wishbone");
  CHECK(s.name == "front_double_wishbone");
  CHECK(s.mirror);
  CHECK(s.points.at("lca_ball").isApprox(Vec3(0.005, 0.690, 0.180)));
  REQUIRE(s.bodies.size() == 2);
  CHECK(s.findBody("upright")->mass == 12.0);
  REQUIRE(s.joints.size() == 5);
  CHECK(s.joints[0].type == JointType::Revolute);
  CHECK(s.joints[4].name == "tie_rod");
  CHECK(s.joints[4].steer);
  CHECK(s.joints[4].from.body == "chassis");
  REQUIRE(s.forces.size() == 3);
  CHECK(s.forces[0].stiffness == 90000);
  CHECK(*s.forces[0].freeLength == Approx(0.466));
  CHECK(*s.forces[1].minLength == Approx(0.350));
  CHECK(s.wheel.radius == Approx(0.300));
  CHECK(s.wheel.camber == Approx(-0.5 * kDeg));
  CHECK(s.wheel.tire.name == "road_default");
  CHECK(s.rigSprungMass == 350);
}

TEST_CASE("broken suspension files are explained, with the right line") {
  const std::string base = templateText("suspension", "double_wishbone");
  const BrokenCase cases[] = {
      {"misspelt point", "axis: [lca_front, lca_rear]", "axis: [lca_frnt, lca_rear]", "lca_frnt",
       "there is no point called 'lca_frnt' (did you mean 'lca_front'?)"},
      {"misspelt body", "bodies: [lower_arm, upright], at", "bodies: [lower_arm, uprite], at",
       "uprite], at", "there is no body called 'uprite' (did you mean 'upright'?)"},
      {"misspelt key", "stiffness: 90000", "stifness: 90000", "stifness",
       "unknown key 'stifness' (did you mean 'stiffness'?)"},
      {"misspelt joint type", "type: spherical", "type: spherecal", "spherecal",
       "unknown joint type 'spherecal' (did you mean 'spherical'?)"},
      {"misspelt force type", "type: bump_stop", "type: bumpstop", "bumpstop",
       "unknown force type 'bumpstop' (did you mean 'bump_stop'?)"},
      {"misspelt section", "\njoints:", "\njionts:", "jionts",
       "unknown key 'jionts' (did you mean 'joints'?)"},
      {"text instead of a number", "mass: 4.0,", "mass: heavy,", "heavy",
       "'mass' must be a number, not 'heavy'"},
      {"negative mass", "mass: 4.0,", "mass: -4.0,", "mass: -4.0", "'mass' must be greater than zero"},
      {"point with two numbers", "[   0, 540, 185]", "[   0, 540]", "spring_low:   [",
       "'spring_low' must be a list of 3 numbers"},
      {"reference without a body", "from: chassis.uca_front", "from: uca_front", "from: uca_front",
       "for example chassis.uca_front"},
      {"key given twice", "  mass: 18\n", "  mass: 18\n  mass: 19\n", "  mass: 19",
       "'mass' is given twice"},
      {"unknown tire", "tire: road_default", "tire: road_defualt", "road_defualt",
       "there is no tire called 'road_defualt' (did you mean 'road_default'?)"},
      {"missing required key", ", min_length: 350", "", "", ""},  // replaced below
      {"camber out of range", "camber: -0.5 ", "camber: -90 ", "camber: -90", "from -45 to 45"},
      {"wrong version", "version: 1", "version: 2", "version: 2", "only version 1"},
      {"wrong kind", "kind: suspension", "kind: terrain", "kind: terrain",
       "this is a terrain file, but a suspension file is needed"},
      {"zero-length axis", "lca_rear:     [-150, 350, 190]", "lca_rear:     [ 150, 350, 190]",
       "axis: [lca_front, lca_rear]", "the two axis points are in the same place"},
      {"both ends on one body", "to: upright.tie_outer", "to: chassis.tie_outer", "chassis.tie_outer",
       "both ends are on 'chassis'"},
      {"wheel on the chassis", "wheel:\n  body: upright", "wheel:\n  body: chassis", "  body: chassis",
       "the wheel must be on a moving part"},
      {"steering from a moving part", "from: chassis.tie_inner", "from: lower_arm.tie_inner",
       "lower_arm.tie_inner", "a steering link must start on the chassis"},
      {"spring with no length given", ", free_length: 466", "", "stiffness: 90000", ""},
      {"unbalanced bracket", "axis: [lca_front, lca_rear]}", "axis: [lca_front, lca_rear}",
       "lca_front, lca_rear}", "not valid YAML"},
  };
  for (const auto& c : cases) {
    if (std::string(c.message).empty()) continue;
    checkBroken("suspension", base, c);
  }

  SECTION("a spring without a free length or preload") {
    const auto diag = problemsIn("suspension", edited(base, ", free_length: 466", ""));
    CHECK_THAT(diag.toString(), ContainsSubstring("missing 'free_length' (mm) or 'preload'"));
  }
  SECTION("a stop with neither limit") {
    const auto diag =
        problemsIn("suspension", edited(base, "min_length: 350, max_length: 432, ", ""));
    CHECK_THAT(diag.toString(), ContainsSubstring("needs 'min_length' and/or 'max_length'"));
  }
  SECTION("one mistake is reported once") {
    // Four joints use this point; the point itself is what is wrong.
    const auto diag = problemsIn("suspension", edited(base, "[ 150, 350, 190]", "[ 150, 350, x]"));
    INFO(diag.toString());
    CHECK(diag.errorCount() == 1);
  }
  SECTION("several mistakes are all reported") {
    std::string text = edited(base, "stiffness: 90000", "stifness: 90000");
    text = edited(text, "mass: 12.0", "mass: 0");
    text = edited(text, "to: upright.tie_outer", "to: upright.tie_outr");
    const auto diag = problemsIn("suspension", text);
    INFO(diag.toString());
    CHECK(diag.errorCount() >= 3);
  }
  SECTION("a body that is not connected to anything") {
    const auto diag = problemsIn(
        "suspension", edited(base, "  upright:   {mass",
                             "  spare:     {mass: 1, com: [0, 500, 300], inertia: [1, 1, 1]}\n"
                             "  upright:   {mass"));
    CHECK_THAT(diag.toString(),
               ContainsSubstring("body 'spare': no chain of joints connects it to the chassis"));
  }
  SECTION("an unused point is only a warning") {
    const auto diag =
        problemsIn("suspension", edited(base, "points: ", "points:\n  extra: [1, 2, 3]  "));
    INFO(diag.toString());
    CHECK_FALSE(diag.hasErrors());
    CHECK_THAT(diag.toString(), ContainsSubstring("warning: points: 'extra' is never used"));
  }
}

TEST_CASE("skids and rims are read") {
  const std::string base = templateText("suspension", "crawler_rear");
  const auto s = suspension(base);
  REQUIRE(s.skids.size() == 2);
  CHECK(s.skids[0].name == "diff_housing");
  CHECK(s.skids[0].from.point == s.skids[0].to.point);  // a ball
  CHECK(s.skids[0].radius == Approx(0.150));
  CHECK(s.skids[1].to.point == "tube_end");
  CHECK(s.wheel.sidewall() == Approx(0.508 - 0.220));
  CHECK(suspension(edited(base, "  rim_radius: 220\n", "")).wheel.sidewall() == Approx(0.36 * 0.508));

  const std::string ball = "at: axle.diff, radius: 150", bar = "to: axle.tube_end";
  const BrokenCase cases[] = {
      {"a skid without a place", ball.c_str(), "radius: 150", "radius: 150",
       "give either 'at' for a ball, or 'from' and 'to' for a bar"},
      {"a ball that is also a bar", ball.c_str(), "at: axle.diff, to: axle.tube_end, radius: 150", "radius: 150",
       "give either 'at' for a ball"},
      {"a skid without a size", ball.c_str(), "at: axle.diff", "at: axle.diff}", "missing 'radius'"},
      {"a bar across two parts", bar.c_str(), "to: chassis.tube_end", "to: chassis.tube_end",
       "both ends must be on the same part, not on 'axle' and 'chassis'"},
      {"a rim outside its tire", "rim_radius: 220", "rim_radius: 520", "rim_radius: 520",
       "must be smaller than the tire's 'radius'"},
  };
  for (const auto& c : cases) checkBroken("suspension", base, c);
  CHECK_THAT(problemsIn("suspension", base + "\nskids: 3\n").toString(), ContainsSubstring("'skids' is given twice"));

  // A ram can ride on an axle, but only on one that both wheels share.
  const std::string front = templateText("suspension", "crawler_front");
  CHECK_THAT(problemsIn("suspension", edited(front, ", shared: true", "")).toString(),
             ContainsSubstring("or on a part marked shared: true, such as a solid axle"));
}

TEST_CASE("sides are checked in mirrored files") {
  const std::string axle = templateText("suspension", "solid_axle");
  SECTION("a one-off joint cannot attach to a part that exists twice") {
    const std::string wishbone = templateText("suspension", "double_wishbone");
    const auto diag = problemsIn(
        "suspension", edited(wishbone, "at: lca_ball}", "at: lca_ball, mirror: false}"));
    CHECK_THAT(diag.toString(), ContainsSubstring("'lower_arm' exists on both sides"));
  }
  SECTION("anti-roll bars need two sides") {
    const std::string wishbone = templateText("suspension", "double_wishbone");
    const auto diag = problemsIn("suspension", edited(wishbone, "mirror: true ", "mirror: false"));
    CHECK_THAT(diag.toString(), ContainsSubstring("the file needs mirror: true"));
  }
  SECTION("a mirrored wheel cannot be on the centre-line") {
    const auto diag = problemsIn("suspension", edited(axle, "[   0, 760, 340]", "[   0, 0, 340]"));
    CHECK_THAT(diag.toString(), ContainsSubstring("two wheels in the same place"));
  }
}

TEST_CASE("tire settings start from a preset") {
  const std::string base = templateText("suspension", "double_wishbone");
  const auto s = suspension(edited(base, "tire: road_default",
                                   "tire: {preset: race_slick, friction: 1.4, relaxation_length: 250}"));
  CHECK(s.wheel.tire.friction == 1.4);
  CHECK(s.wheel.tire.relaxationLength == Approx(0.25));
  CHECK(s.wheel.tire.corneringStiffness == 26);  // kept from the preset
}

TEST_CASE("measured dampers, stops and tires are read") {
  const std::string base = templateText("suspension", "double_wishbone");
  const std::string damping = "bump_damping: 4000, rebound_damping: 7000", stop = "stiffness: 800000, damping: 2000";
  std::string text = edited(base, damping,
                            "damper_curve: [[-1, -9000], [0, 0], [1, 5000]], damper_lag: 40,\n"
                            "     quick_damper_curve: [[-1, -3000], [0, 0], [1, 4000]]");
  text = edited(text, stop, "curve: [[0, 0], [10, 1000], [20, 4000]]");
  text = edited(text, "tire: road_default", "tire: {load_curve: [[0, 0], [20, 4000], [50, 12000]], side_friction: 0.8}");
  const auto s = suspension(text);
  CHECK(s.forces[0].damperLag == Approx(0.04));
  CHECK(s.forces[0].quickDamperCurve.value(-0.5) == Approx(-1500));
  CHECK(s.forces[1].stopCurve.value(0.015) == Approx(2500));
  const auto solidAfter = [&](const std::string& from, const std::string& to) {
    return suspension(edited(base, from, to)).forces[1].solidAfter;
  };
  CHECK(solidAfter(stop, stop) == Approx(0.060));
  CHECK(solidAfter(stop, stop + ", solid_after: 25") == Approx(0.025));
  CHECK(solidAfter("min_length: 350", "min_length: 80") == Approx(0.040));  // half of what is there
  CHECK(s.wheel.tire.loadCurve.value(0.035) == Approx(8000));
  CHECK(s.wheel.tire.sideFriction == 0.8);
  CHECK(s.wheel.tire.friction == 1.0);

  const auto complaint = [&](const std::string& from, const std::string& to) {
    return problemsIn("suspension", edited(base, from, to)).toString();
  };
  CHECK_THAT(complaint(damping, damping + ", quick_damper_curve: [[0, 0], [1, 4000]]"),
             ContainsSubstring("'quick_damper_curve' needs a 'damper_lag'"));
  CHECK_THAT(complaint(", " + damping, ", damper_lag: 40"), ContainsSubstring("'damper_lag' has no effect without a damper"));
  CHECK_THAT(complaint(stop, stop + ", curve: [[0, 0], [10, 1000]]"),
             ContainsSubstring("give either 'stiffness' or 'curve', not both"));
  CHECK_THAT(complaint(stop, "curve: [[0, 500], [10, 1000]]"), ContainsSubstring("'curve' must start with [0, 0]"));
  CHECK_THAT(complaint(stop, "curve: [[0, 0], [10, 1000]], solid_after: 30"),
             ContainsSubstring("'solid_after' goes with 'stiffness'"));
  CHECK_THAT(complaint("tire: road_default", "tire: {stiffness: 1e5, load_curve: [[0, 0], [9, 900]]}"),
             ContainsSubstring("give either 'stiffness' or 'load_curve', not both"));
}

TEST_CASE("curves are read and interpolated") {
  const std::string base = templateText("suspension", "double_wishbone");
  const auto s = suspension(edited(base, "stiffness: 90000, ",
                                   "spring_curve: [[0, 0], [50, 2000], [100, 6000]], "));
  const Curve& c = s.forces[0].springCurve;
  CHECK(c.value(0.025) == Approx(1000));
  CHECK(c.value(0.075) == Approx(4000));
  CHECK(c.value(0.200) == Approx(14000));  // continues at the last slope
  CHECK(c.value(-0.010) == Approx(-400));
  CHECK(c.slope(0.075) == Approx(80000));

  const auto diag = problemsIn(
      "suspension", edited(base, "stiffness: 90000, ", "spring_curve: [[0, 0], [50, 2000], [40, 9]], "));
  CHECK_THAT(diag.toString(), ContainsSubstring("must increase down the list"));
}

TEST_CASE("a terrain file is read") {
  const TerrainSpec t = terrain(templateText("terrain", "rough_road"));
  CHECK(t.length == 200);
  CHECK(t.width == 10);
  CHECK(t.friction == 0.9);
  REQUIRE(t.layers.size() == 3);
  CHECK(std::get<RoughnessLayer>(t.layers[0].shape).seed == 42);
  CHECK(std::get<BumpLayer>(t.layers[1].shape).height == 0.08);
  REQUIRE(t.patches.size() == 1);
  CHECK(t.patches[0].friction == 0.2);
  CHECK(t.patches[0].yMin == -5);
}

TEST_CASE("broken terrain files are explained, with the right line") {
  const std::string base = templateText("terrain", "rough_road");
  const BrokenCase cases[] = {
      {"misspelt layer", "type: bump, x: 30", "type: bmup, x: 30", "bmup",
       "unknown layer type 'bmup' (did you mean 'bump'?)"},
      {"bad road class", "class: C", "class: Z", "class: Z", "from A (very good road) to H"},
      {"fractional seed", "seed: 42", "seed: 4.2", "seed: 4.2", "'seed' must be a whole number"},
      {"missing setting", ", height: 0.08", "", "type: bump, x: 30", "missing 'height'"},
      {"backwards patch", "x: [100, 120]", "x: [120, 100]", "x: [120, 100]", "start before end"},
      {"missing image", "type: bump, x: 30, length: 0.5, height: 0.08",
       "type: heightmap, file: nope.png, x: 60, max_height: 0.3", "nope.png", "cannot find 'nope.png'"},
      {"edge too wide", "depth: 0.07", "depth: 0.07, edge: 0.4", "edge: 0.4", "'edge' cannot be more"},
      {"flat half-round", "type: bump, x: 30, length: 0.5, height: 0.08", "type: half_round, x: 30, radius: 0",
       "radius: 0", "'radius' must be greater than zero"},
      {"rocks of one size", "type: bump, x: 30, length: 0.5, height: 0.08", "type: rocks, x: 30, length: 9, size: 0.4",
       "size: 0.4", "'size' must be a list of 2 numbers"},
      {"rocks the wrong way round", "type: bump, x: 30, length: 0.5, height: 0.08",
       "type: rocks, x: 30, length: 9, size: [0.8, 0.2]", "size: [0.8", "must be [smallest, largest]"},
      {"rocks that do not fit", "type: bump, x: 30, length: 0.5, height: 0.08",
       "type: rocks, x: 30, length: 9, width: 1, size: [0.2, 2]", "size: [0.2", "do not fit in this layer"},
      {"rocks without gaps", "type: bump, x: 30, length: 0.5, height: 0.08",
       "type: rocks, x: 30, length: 9, size: [0.2, 0.5], cover: 65", "cover: 65", "up to 0.9"},
      {"too steep a side slope", "type: bump, x: 30, length: 0.5, height: 0.08",
       "type: side_slope, x: 30, length: 9, angle: 80", "angle: 80", "between -60 and 60 degrees"},
      {"unknown key", "width: 10}", "wdith: 10}", "wdith", "unknown key 'wdith' (did you mean 'width'?)"},
  };
  for (const auto& c : cases) checkBroken("terrain", base, c);
}

TEST_CASE("unreadable input is reported, not crashed on") {
  Diagnostics diag;
  CHECK_FALSE(YamlDocument::fromFile("/no/such/file.yaml", diag));
  CHECK_FALSE(YamlDocument::fromFile("/", diag));
  CHECK_FALSE(YamlDocument::fromText("", "empty.yaml", diag));
  CHECK_FALSE(YamlDocument::fromText("- just\n- a list\n", "list.yaml", diag));
  CHECK(diag.errorCount() == 4);
  CHECK_THAT(diag.toString(), ContainsSubstring("no such file"));
  CHECK_THAT(diag.toString(), ContainsSubstring("the file is empty"));

  // Wrong shapes in every section must produce messages, not exceptions.
  for (const char* text :
       {"points: 3", "points: [1, 2]", "points: {a: b}\nbodies: 4\njoints: {}\nwheel: []",
        "joints: [1, two, [3]]\npoints: {}\nbodies: {}", "version: [1]\nkind: {}\npoints: ~",
        "points: {p: [1, 2, .nan]}\nbodies: {b: ~}\njoints: [{type: [x]}]\nforces: 7\nwheel: ~"}) {
    INFO(text);
    CHECK(problemsIn("suspension", text).hasErrors());
    CHECK(problemsIn("terrain", text).hasErrors());
  }
}
