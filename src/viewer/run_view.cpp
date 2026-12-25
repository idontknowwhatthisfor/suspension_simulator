#include "viewer/run_view.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "viewer/terrain_art.hpp"
#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr float kMargin = 14;
constexpr double kRates[] = {0.05, 0.1, 0.25, 0.5, 1, 2, 4};

class RunView {
 public:
  RunView(const Scenario& scenario, const WindowOptions& window, double at)
      : scenario_(scenario),
        window_("susp_sim - " + scenario.name(), window),
        terrainArt_(scenario.terrain()),
        screenshotAt_(at) {
    restart();
    resetView();
  }

  void run(RunViewState* state) {
    window_.run([this](double dt) { update(dt); }, [this](Renderer& r) { scene(r); },
                [this, state](Ui& ui) {
                  interface(ui);
                  if (state) {
                    *state = {simulation_->state().time, kRates[rate_], playing_, finished_, style_};
                  }
                });
  }

 private:
  void restart() {
    art_.reset();  // refers to the old simulation's model
    simulation_ = scenario_.start();
    art_ = std::make_unique<SuspensionArt>(simulation_->assembly());
    behind_ = 0;
    finished_ = false;
    message_.clear();
    follow_ = focus();
  }

  Vec3 focus() const {
    const auto& chassis = simulation_->state().poses[static_cast<size_t>(simulation_->assembly().chassis)];
    return chassis.p;
  }

  void resetView() {
    camera_ = OrbitCamera();
    double track = 0.6;
    for (const auto& w : simulation_->assembly().wheels) track = std::max(track, std::abs(w.designCenter.y()));
    camera_.yaw = 35 * kDeg;
    camera_.pitch = 14 * kDeg;
    camera_.distance = 5.2 * track;
    offset_ = Vec3(0, 0, -0.1);
  }

  void simulate(double seconds) {
    behind_ += seconds;
    const auto start = std::chrono::steady_clock::now();
    try {
      while (behind_ > 0 && !finished_) {
        simulation_->step();
        behind_ -= simulation_->timeStep();
        finished_ = scenario_.finished(*simulation_);
        // Never let the window freeze: if the computer cannot keep up, the
        // picture runs slower than real time instead.
        const std::chrono::duration<double> spent = std::chrono::steady_clock::now() - start;
        if (window_.interactive() && spent.count() > 0.03) {
          behind_ = 0;
          break;
        }
      }
    } catch (const std::runtime_error& e) {
      finished_ = true;
      message_ = e.what();
    }
  }

  void update(double dt) {
    if (!window_.interactive()) {
      simulate(screenshotAt_);
    } else {
      if (IsKeyPressed(KEY_SPACE)) playing_ = !playing_;
      if (IsKeyPressed(KEY_R)) restart();
      if (IsKeyPressed(KEY_V)) resetView();
      if (IsKeyPressed(KEY_F)) arrows_ = !arrows_;
      if (IsKeyPressed(KEY_COMMA)) rate_ = std::max(rate_ - 1, 0);
      if (IsKeyPressed(KEY_PERIOD)) rate_ = std::min(rate_ + 1, static_cast<int>(std::size(kRates)) - 1);
      if (IsKeyPressed(KEY_W)) {
        style_ = style_ == WheelStyle::Solid        ? WheelStyle::SeeThrough
                 : style_ == WheelStyle::SeeThrough ? WheelStyle::Hidden
                                                    : WheelStyle::Solid;
      }
      if (playing_ && !finished_) simulate(dt * kRates[rate_]);
      // The mouse moves the camera relative to the car.
      const Vec3 before = camera_.target;
      camera_.handleInput(!pointerTaken_);
      offset_ += camera_.target - before;
    }
    // Follow closely along the road, but gently up and down, so the body's
    // own movement can be seen.
    const Vec3 to = focus();
    const double ease = window_.interactive() ? 1 - std::exp(-3 * dt) : 1;
    follow_.x() = to.x();
    follow_.y() += (to.y() - follow_.y()) * ease;
    follow_.z() += (to.z() - follow_.z()) * ease;
    camera_.target = follow_ + offset_;
  }

  void scene(Renderer& r) {
    const auto& state = simulation_->state();
    const std::vector<double> racks(simulation_->assembly().suspensions.size(), 0.0);
    r.begin(camera_, 25, 90);
    terrainArt_.draw(r, camera_.target.x(), 95, art_->shadows(state.poses, {}));
    drawLoad(r);
    if (arrows_) {
      for (size_t i = 0; i < simulation_->wheels().size(); ++i) {
        const WheelOutput& w = simulation_->wheels()[i];
        const WheelMount& mount = simulation_->assembly().wheels[i];
        const Vec3 axle = state.poses[static_cast<size_t>(mount.center.body)].R * mount.axis;
        // Beside the wheel, where the tire does not hide it. 1 m stands for 8 kN.
        const Vec3 beside = w.contact.point + mount.side * 0.8 * mount.spec.width * axle;
        if (w.load > 1) drawArrow(r, beside, w.force / 8000);
      }
    }
    art_->draw(r, state.poses, racks, state.wheelAngle, {}, style_);
    r.end();
  }

  // The weight carried by the test rig, with its corner posts.
  void drawLoad(Renderer& r) {
    const Assembly& a = simulation_->assembly();
    const Pose& chassis = simulation_->state().poses[static_cast<size_t>(a.chassis)];
    const auto& body = a.system.bodies()[static_cast<size_t>(a.chassis)];
    double half = 0;
    for (const auto& w : a.wheels) half = std::max(half, std::abs(w.designCenter.y()) - 0.6 * w.spec.width);
    const bool pair = a.wheels.size() > 1;
    const double y = pair ? 0 : a.wheels[0].designCenter.y() * 0.35;
    const double wide = pair ? 0.55 * half : 0.3 * half;
    // A steel plate of the right mass.
    const double height = std::clamp(body.mass / 7850 / (4 * 0.3 * wide), 0.02, 0.4);
    double top = 0;
    for (const auto& f : a.forces) {
      if (f.a.body == a.chassis) top = std::max(top, f.a.local.z() + body.designCom.z());
    }
    const Vec3 center(0, y - body.designCom.y(), top - body.designCom.z() + 0.5 * height + 0.02);
    r.box(chassis.toWorld(center), chassis.R, Vec3(0.3, wide, 0.5 * height), {150, 158, 166, 255});
  }

  void drawArrow(Renderer& r, const Vec3& from, const Vec3& along) {
    const double length = along.norm();
    if (length < 0.02) return;
    const Vec3 u = along / length;
    r.rod(from, from + std::max(0.0, length - 0.08) * u, 0.012, theme::kAccent);
    r.cone(from + std::max(0.0, length - 0.08) * u, from + length * u, 0.035, theme::kAccent);
  }

  void interface(Ui& ui) {
    drawHeader(ui);
    drawControls(ui);
    ui.text("Drag to turn  \u00B7  scroll to zoom  \u00B7  Space pauses  \u00B7  , and . change speed  \u00B7  "
            "R restarts  \u00B7  W wheels  \u00B7  F force arrows  \u00B7  V resets the view",
            kMargin + 2, window_.height() - 26, 13, theme::kInkSoft);
    if (!message_.empty()) {
      const float w = ui.textWidth(message_, 16) + 60;
      const Rectangle r{0.5f * (window_.width() - w), 0.4f * window_.height(), w, 46};
      ui.panel(r);
      DrawCircleV({r.x + 22, r.y + 23}, 8, theme::kCritical);
      ui.text("!", r.x + 22, r.y + 15, 15, theme::kSurface, Ui::Align::Center, true);
      ui.text(message_, r.x + 40, r.y + 15, 16, theme::kInk);
    }
    pointerTaken_ = ui.ownsPointer();
  }

  void drawHeader(Ui& ui) {
    const Terrain* t = scenario_.terrain();
    const std::string where = t ? "on " + t->spec().name : "on flat ground";
    const float width = std::max(270.0f, 28 + std::max(ui.textWidth(scenario_.name(), 19, true), ui.textWidth(where, 14)));
    const Rectangle r{kMargin, kMargin, width, 112};
    ui.panel(r);
    ui.text(scenario_.name(), r.x + 14, r.y + 12, 19, theme::kInk, Ui::Align::Left, true);
    ui.text(where, r.x + 14, r.y + 36, 14, theme::kInkSoft);
    const int chassis = simulation_->assembly().chassis;
    const double speed = simulation_->linearVelocity(chassis).head<2>().norm();
    const auto figure = [&](float x, const std::string& value, const std::string& label) {
      ui.text(value, r.x + x, r.y + 62, 19, theme::kInk, Ui::Align::Left, true);
      ui.text(label, r.x + x, r.y + 86, 13, theme::kInkSoft);
    };
    figure(14, formatNumber(simulation_->state().time, 1) + " s", "time");
    figure(94, formatNumber(3.6 * speed, 0) + " km/h", "speed");
    figure(188, formatNumber(focus().x() - (t ? t->spec().startX : 0), 0) + " m", "distance");
  }

  void drawControls(Ui& ui) {
    const float width = 420;
    const Rectangle r{0.5f * (window_.width() - width), window_.height() - 88, width, 50};
    ui.panel(r);
    if (ui.button({r.x + 10, r.y + 10, 72, 30}, finished_ ? "Again" : playing_ ? "Pause" : "Play", false)) {
      if (finished_) {
        restart();
        playing_ = true;
      } else {
        playing_ = !playing_;
      }
    }
    if (ui.button({r.x + 86, r.y + 10, 72, 30}, "Restart", false)) restart();
    if (ui.button({r.x + 178, r.y + 10, 34, 30}, "\u2212", false)) rate_ = std::max(rate_ - 1, 0);
    const double rate = kRates[rate_];
    const std::string label = rate == 1 ? "real time"
                              : rate < 1 ? formatNumber(1 / rate, 0) + "\u00D7 slower"
                                         : formatNumber(rate, 0) + "\u00D7 faster";
    ui.text(label, r.x + 268, r.y + 17, 15, theme::kInk, Ui::Align::Center);
    if (ui.button({r.x + 324, r.y + 10, 34, 30}, "+", false)) {
      rate_ = std::min(rate_ + 1, static_cast<int>(std::size(kRates)) - 1);
    }
    if (finished_ && message_.empty()) {
      ui.text("done", r.x + width - 16, r.y + 17, 15, theme::kInkSoft, Ui::Align::Right);
    }
  }

  const Scenario& scenario_;
  Window window_;  // before anything that lives on the graphics card
  TerrainArt terrainArt_;
  std::unique_ptr<Simulation> simulation_;
  std::unique_ptr<SuspensionArt> art_;
  OrbitCamera camera_;
  Vec3 follow_ = Vec3::Zero(), offset_ = Vec3::Zero();

  double screenshotAt_ = 0, behind_ = 0;
  int rate_ = 4;
  bool playing_ = true, finished_ = false, arrows_ = true, pointerTaken_ = false;
  WheelStyle style_ = WheelStyle::Solid;
  std::string message_;
};

}  // namespace

void viewRun(const Scenario& scenario, const WindowOptions& window, double at, RunViewState* state) {
  RunView(scenario, window, at).run(state);
}

}  // namespace susp
