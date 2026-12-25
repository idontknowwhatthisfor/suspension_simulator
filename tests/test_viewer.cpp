#include <filesystem>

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
