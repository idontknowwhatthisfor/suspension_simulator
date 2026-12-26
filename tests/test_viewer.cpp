#include <filesystem>

#include "core/vehicle_loader.hpp"
#include "viewer/run_view.hpp"
#include "viewer/sweep_view.hpp"
#include "viewer_robot.hpp"

using namespace susp;
using namespace susp::test;
using Catch::Approx;

TEST_CASE("every starter suspension can be drawn") {
  withDisplay([] {
    for (const auto& name : templateNames("suspension")) {
      INFO(name);
      Assembly a = buildFixedChassis(suspensionTemplate(name));
      SweepOptions o;
      o.from = -0.03;
      o.to = 0.03;
      SweepViewState state;
      state.playing = false;
      viewSweep(a, name, o, Robot().wait(4).options(), std::nullopt, &state);
      CHECK(state.playing);
      CHECK(std::abs(state.value) <= 0.03);
    }
  });
}

TEST_CASE("the sweep viewer's keys, buttons and slider work") {
  withDisplay([] {
    Assembly a = buildFixedChassis(suspensionTemplate("double_wishbone"));
    SweepOptions o;
    SweepViewState now;
    std::vector<SweepViewState> seen;
    const auto note = [&] { seen.push_back(now); };
    // Mode buttons sit in the header panel; the slider track runs along the
    // bottom panel (see SweepView::drawHeader and drawSlider).
    const float buttonY = 94;
    const float track = 0.5f * (1280 - 330 - 14 - 620) + 100, trackWidth = 380;
    const float sliderY = 800 - 96 + 29;
    Robot robot;
    robot.wait(3).key(KEY_SPACE).then(note)                          // 0: paused
        .click(134, buttonY).then(note)                              // 1: roll
        .click(284, buttonY).then(note)                              // 2: steer
        .click(59, buttonY).then(note)                               // 3: heave
        .moveTo(track + 0.5f * trackWidth, sliderY).press()
        .moveTo(track + 0.75f * trackWidth, sliderY).wait(1).release().then(note)  // 4: dragged
        .key(KEY_W).then(note).key(KEY_W).then(note)                 // 5, 6: wheel styles
        .moveTo(1100, 100).press().wait(1).release().then(note)      // 7: picked on a chart
        .moveTo(500, 400).press().moveTo(620, 380).scroll(2).release()  // turn and zoom
        .key(KEY_R).key(KEY_SPACE).wait(5).then(note).wait(1);       // 8: playing again
    viewSweep(a, "test", o, robot.options(), 0.02, &now);

    REQUIRE(seen.size() == 9);
    // The viewer starts paused when given a position, so Space starts it.
    CHECK(seen[0].playing);
    CHECK(seen[1].mode == SweepMode::Roll);
    CHECK(seen[2].mode == SweepMode::Steer);
    CHECK(seen[3].mode == SweepMode::Heave);
    CHECK(seen[4].value == Approx(0.040).margin(0.002));
    CHECK_FALSE(seen[4].playing);
    CHECK(seen[5].wheels == WheelStyle::SeeThrough);
    CHECK(seen[6].wheels == WheelStyle::Hidden);
    CHECK(seen[7].value != Approx(seen[6].value).margin(1e-4));
    CHECK(seen[8].playing);
  });
}

TEST_CASE("the viewer saves pictures") {
  withDisplay([] {
    const auto path = std::filesystem::temp_directory_path() / "susp_sim_sweep_test.png";
    std::filesystem::remove(path);
    Assembly a = buildFixedChassis(suspensionTemplate("macpherson"));
    WindowOptions w;
    w.width = 960;
    w.height = 640;
    w.screenshot = path.string();
    viewSweep(a, "test", {}, w, 0.03);
    Image image = LoadImage(path.string().c_str());
    CHECK(image.width == 960);
    CHECK(image.height == 640);
    CHECK(countColors(image) > 60);  // an empty scene has about ten
    UnloadImage(image);
    std::filesystem::remove(path);

    w.screenshot = "/no/such/folder/picture.png";
    CHECK_THROWS_AS(viewSweep(a, "test", {}, w, 0.03), std::runtime_error);
  });
}

namespace {

Scenario scenario(const std::string& design, const std::string& ground, double speed, double duration = 0) {
  std::shared_ptr<const Terrain> t;
  if (!ground.empty()) {
    Diagnostics diag;
    t = Terrain::build(terrain(ground), diag);
    INFO(diag.toString());
    REQUIRE(t);
  }
  Scenario::Options o;
  o.speed = speed;
  o.duration = duration;
  return Scenario(suspensionTemplate(design), t, o);
}

}  // namespace

TEST_CASE("the driving view runs, pauses, restarts and changes speed") {
  withDisplay([] {
    const Scenario s = scenario("macpherson", templateText("terrain", "speed_bumps"), 8);
    RunViewState now;
    std::vector<RunViewState> seen;
    const auto note = [&] { seen.push_back(now); };
    // See RunView::drawControls and drawCharts.
    const float left = 0.5f * (1280 - 350 - 14 - 420), y = 800 - 88 + 25;
    const float chartsLeft = 1280 - 350 - 14;
    Robot robot;
    robot.wait(20).then(note)                               // 0: running
        .key(KEY_SPACE).then(note).wait(5).then(note)       // 1, 2: paused
        .click(left + 46, y).wait(10).then(note)            // 3: running again
        .key(KEY_PERIOD).then(note)                         // 4: faster
        .click(left + 195, y).click(left + 195, y).then(note)  // 5: slower
        .click(left + 122, y).then(note)                    // 6: restarted
        .key(KEY_W).key(KEY_F).key(KEY_V).then(note)        // 7: see-through wheels
        .moveTo(600, 400).press().moveTo(700, 420).release().scroll(-2).wait(2)
        .click(chartsLeft + 126, 38).then(note)             // 8: body charts
        .click(chartsLeft + 205, 38).then(note)             // 9: grip charts
        .moveTo(chartsLeft + 120, 200).wait(3)              // reading a value off a chart
        .key(KEY_G).then(note).key(KEY_G).then(note);       // 10, 11: hidden and back
    viewRun(s, robot.options(), 0, &now);

    REQUIRE(seen.size() == 12);
    CHECK(seen[0].time > 0);
    CHECK(seen[1].playing == false);
    CHECK(seen[2].time == seen[1].time);
    CHECK(seen[3].playing);
    CHECK(seen[3].time > seen[2].time);
    CHECK(seen[4].playbackRate == 2);
    CHECK(seen[5].playbackRate == 0.5);
    CHECK(seen[6].time < seen[5].time);
    CHECK(seen[7].wheels == WheelStyle::SeeThrough);
    CHECK(seen[7].charts == 0);
    CHECK(seen[8].charts == 1);
    CHECK(seen[9].charts == 2);
    CHECK(seen[10].charts == -1);
    CHECK(seen[11].charts == 2);
  });
}

TEST_CASE("the driving view stops at the end and can show every terrain") {
  withDisplay([] {
    RunViewState now;
    viewRun(scenario("trailing_arm", "", 0, 0.05), Robot().wait(60).options(), 0, &now);
    CHECK(now.finished);
    CHECK(now.time == Approx(0.05).margin(0.002));

    const auto path = std::filesystem::temp_directory_path() / "susp_sim_run_test.png";
    for (const auto& name : templateNames("terrain")) {
      INFO(name);
      WindowOptions w;
      w.width = 800;
      w.height = 500;
      w.screenshot = path.string();
      viewRun(scenario("double_wishbone", templateText("terrain", name), 5), w, 0.5);
      Image image = LoadImage(path.string().c_str());
      CHECK(countColors(image) > 60);
      UnloadImage(image);
    }
    std::filesystem::remove(path);
  });
}

TEST_CASE("a buggy on a steep slope is in full view, with its rocks") {
  withDisplay([] {
    Diagnostics diag;
    const auto car = loadVehicle(*YamlDocument::fromText(templateText("vehicle", "rock_crawler"), "t", diag), diag);
    const auto plan = loadManeuver(*YamlDocument::fromText(templateText("maneuver", "crawl"), "t", diag), diag);
    REQUIRE(car);
    REQUIRE(plan);
    // The camera starts ahead and to the left, where this slope is higher than it.
    const auto slope = Terrain::build(terrain("size: {length: 60, width: 24}\nstart_x: 25\nlayers:\n"
                                              "  - {type: side_slope, x: 5, length: 50, angle: 32}\n"
                                              "  - {type: rocks, x: 27, length: 12, size: [0.2, 0.7], cover: 0.5}\n"), diag);
    REQUIRE(slope);
    const auto path = std::filesystem::temp_directory_path() / "susp_sim_buggy_test.png";
    WindowOptions w;
    w.screenshot = path.string();
    viewRun(Scenario(*car, *plan, slope, {}), w, 0.5);
    Image image = LoadImage(path.string().c_str());
    // Nothing else in the picture has the dull blue of its frame.
    int blue = 0, all = 0;
    for (int y = 0; y < image.height; y += 2) {
      for (int x = 0; x < image.width; x += 2, ++all) {
        const Color c = GetImageColor(image, x, y);
        blue += c.r < 80 && c.b < 180 && c.b > c.r + 30 && c.g > c.r + 10 && c.b > c.g + 15;
      }
    }
    CHECK(static_cast<double>(blue) / all > 0.008);  // twice that when written, and none from inside the hill
    UnloadImage(image);
    std::filesystem::remove(path);
  });
}

TEST_CASE("a car can be driven with the arrow keys") {
  withDisplay([] {
    Diagnostics diag;
    const auto car = loadVehicle(*YamlDocument::fromText(templateText("vehicle", "hatchback"), "t", diag), diag);
    const auto plan = loadManeuver(*YamlDocument::fromText(templateText("maneuver", "cruise"), "t", diag), diag);
    REQUIRE(car);
    REQUIRE(plan);
    const Scenario s(*car, *plan, nullptr, {});
    RunViewState now;
    std::vector<RunViewState> seen;
    const auto note = [&] { seen.push_back(now); };
    Robot robot;
    robot.wait(10).then(note)                              // 0: following the maneuver
        .hold(KEY_LEFT, 40).then(note)                     // 1: steering left by hand
        .wait(60).then(note)                               // 2: let go: wheel straightens
        .hold(KEY_DOWN, 40).then(note)                     // 3: braking
        .hold(KEY_UP, 40).then(note)                       // 4: accelerating
        .hold(KEY_RIGHT, 40).then(note)                    // 5: steering right
        .key(KEY_D).wait(3).then(note)                     // 6: the maneuver takes over again
        .key(KEY_C).key(KEY_C).key(KEY_C).key(KEY_C).key(KEY_B).wait(2);
    viewRun(s, robot.options(), 0, &now);
    REQUIRE(seen.size() == 7);
    CHECK_FALSE(seen[0].manual);
    CHECK(seen[1].manual);
    CHECK(seen[1].input.steer > 0.02);
    CHECK(seen[2].input.steer < seen[1].input.steer);
    CHECK(seen[3].input.brake > 0.1);
    CHECK(seen[4].input.throttle > 0.1);
    CHECK(seen[4].input.brake < seen[3].input.brake);
    CHECK(seen[5].input.steer < -0.02);
    CHECK_FALSE(seen[6].manual);
  });
}
