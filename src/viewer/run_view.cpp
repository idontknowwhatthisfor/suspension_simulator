#include "viewer/run_view.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "viewer/body_art.hpp"
#include "viewer/terrain_art.hpp"
#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr float kMargin = 14;
constexpr double kRates[] = {0.05, 0.1, 0.25, 0.5, 1, 2, 4};

// Directions to look from, relative to the car: from ahead and to the left,
// from behind, from the side and from above.
struct Viewpoint {
  double yaw, pitch;  // degrees
};
constexpr Viewpoint kViewpoints[] = {{35, 14}, {168, 14}, {90, 5}, {180, 80}};

class RunView {
 public:
  RunView(const Scenario& scenario, const WindowOptions& window, double at)
      : scenario_(scenario),
        window_("susp_sim - " + scenario.name(), window),
        terrainArt_(scenario.terrain()),
        screenshotAt_(at) {
    if (scenario.vehicle()) body_ = std::make_unique<BodyArt>(*scenario.vehicle());
    restart();
    resetView();
  }

  void run(RunViewState* state) {
    window_.run([this](double dt) { update(dt); }, [this](Renderer& r) { scene(r); },
                [this, state](Ui& ui) {
                  interface(ui);
                  if (state) {
                    *state = {simulation_->state().time, kRates[rate_], playing_, finished_, style_,
                              manual_.has_value(),
                              run_->driver() ? run_->driver()->input() : DriverInput{}};
                  }
                });
  }

 private:
  void restart() {
    art_.reset();  // refers to the old simulation's model
    run_ = scenario_.start();
    simulation_ = &run_->simulation();
    art_ = std::make_unique<SuspensionArt>(simulation_->assembly());
    behind_ = 0;
    finished_ = false;
    manual_.reset();
    message_.clear();
    follow_ = focus();
    heading_ = 0;
  }

  const Pose& chassis() const {
    return simulation_->state().poses[static_cast<size_t>(simulation_->assembly().chassis)];
  }

  // The point the camera watches: the middle of the car, or the test rig.
  Vec3 focus() const {
    if (!scenario_.vehicle()) return chassis().p;
    Vec3 middle = Vec3::Zero();
    const auto& wheels = simulation_->assembly().wheels;
    for (const auto& w : wheels) middle += w.designCenter / static_cast<double>(wheels.size());
    return chassis().toWorld(middle - scenario_.vehicle()->com);
  }

  void resetView() {
    camera_ = OrbitCamera();
    double track = 0.6, front = 0, rear = 0;
    for (const auto& w : simulation_->assembly().wheels) {
      track = std::max(track, std::abs(w.designCenter.y()));
      front = std::max(front, w.designCenter.x());
      rear = std::min(rear, w.designCenter.x());
    }
    const Viewpoint& v = kViewpoints[viewpoint_];
    turn_ = v.yaw * kDeg;
    camera_.pitch = v.pitch * kDeg;
    camera_.distance = 5.2 * track + 1.25 * (front - rear);
    offset_ = Vec3(0, 0, scenario_.vehicle() ? 0.15 : -0.1);
  }

  void simulate(double seconds) {
    behind_ += seconds;
    const auto start = std::chrono::steady_clock::now();
    try {
      while (behind_ > 0 && !finished_) {
        run_->step(manual_);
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

  // Arrow keys take over from the maneuver. Pedals and steering move smoothly,
  // and the steering range shrinks with speed, as nobody turns fully at 100 km/h.
  void steerByHand(double dt) {
    if (!run_->driver()) return;
    const bool up = IsKeyDown(KEY_UP), down = IsKeyDown(KEY_DOWN);
    const bool left = IsKeyDown(KEY_LEFT), right = IsKeyDown(KEY_RIGHT);
    if (IsKeyPressed(KEY_D)) manual_.reset();
    if (!manual_ && (up || down || left || right)) manual_ = run_->driver()->input();
    if (!manual_) return;
    const auto approach = [](double& value, double target, double most) {
      value += std::clamp(target - value, -most, most);
    };
    const double speed = simulation_->linearVelocity(simulation_->assembly().chassis).norm();
    const double range = 1 / (1 + speed * speed / 150);
    approach(manual_->throttle, up ? 1 : 0, 3 * dt);
    approach(manual_->brake, down ? 1 : 0, 4 * dt);
    approach(manual_->steer, range * (left - right), 2.5 * range * dt);
  }

  void update(double dt) {
    if (!window_.interactive()) {
      simulate(screenshotAt_);
    } else {
      if (IsKeyPressed(KEY_SPACE)) playing_ = !playing_;
      if (IsKeyPressed(KEY_R)) restart();
      if (IsKeyPressed(KEY_V)) resetView();
      if (IsKeyPressed(KEY_F)) arrows_ = !arrows_;
      if (IsKeyPressed(KEY_B)) showBody_ = !showBody_;
      if (IsKeyPressed(KEY_C)) {
        viewpoint_ = (viewpoint_ + 1) % static_cast<int>(std::size(kViewpoints));
        resetView();
      }
      steerByHand(dt * kRates[rate_]);
      if (IsKeyPressed(KEY_COMMA)) rate_ = std::max(rate_ - 1, 0);
      if (IsKeyPressed(KEY_PERIOD)) rate_ = std::min(rate_ + 1, static_cast<int>(std::size(kRates)) - 1);
      if (IsKeyPressed(KEY_W)) {
        style_ = style_ == WheelStyle::Solid        ? WheelStyle::SeeThrough
                 : style_ == WheelStyle::SeeThrough ? WheelStyle::Hidden
                                                    : WheelStyle::Solid;
      }
      if (playing_ && !finished_) simulate(dt * kRates[rate_]);
      // The mouse moves the camera relative to the car.
      const Vec3 target = camera_.target;
      const double yaw = camera_.yaw;
      camera_.handleInput(!pointerTaken_);
      offset_ += camera_.target - target;
      turn_ += camera_.yaw - yaw;
    }
    // Follow closely along the road, but gently up and down, so the body's
    // own movement can be seen. Turn with the car, a little behind it.
    const Vec3 to = focus();
    const auto ease = [&](double rate) { return window_.interactive() ? 1 - std::exp(-rate * dt) : 1.0; };
    follow_.x() = to.x();
    follow_.y() = to.y();
    follow_.z() += (to.z() - follow_.z()) * ease(3);
    const double heading = std::atan2(chassis().R(1, 0), chassis().R(0, 0));
    heading_ += std::remainder(heading - heading_, 2 * kPi) * ease(4);
    camera_.target = follow_ + offset_;
    camera_.yaw = heading_ + turn_;
  }

  void scene(Renderer& r) {
    const auto& state = simulation_->state();
    std::vector<double> racks;
    for (size_t i = 0; i < simulation_->assembly().suspensions.size(); ++i) {
      racks.push_back(simulation_->rack(static_cast<int>(i)));
    }
    r.begin(camera_, 25, 90);
    std::vector<GroundShadow> shadows = art_->shadows(state.poses, {});
    if (body_) shadows.push_back(body_->shadow(chassis()));
    terrainArt_.draw(r, camera_.target.x(), 95, shadows);
    if (!body_) drawLoad(r);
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
    if (body_ && showBody_) body_->draw(r, chassis());
    r.end();
  }

  // The weight carried by the test rig, with its corner posts.
  void drawLoad(Renderer& r) {
    const Assembly& a = simulation_->assembly();
    const Pose& block = chassis();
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
    r.box(block.toWorld(center), block.R, Vec3(0.3, wide, 0.5 * height), {150, 158, 166, 255});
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
    if (run_->driver()) drawPedals(ui);
    const std::string help = std::string("Drag to turn  \u00B7  scroll to zoom  \u00B7  Space pauses  \u00B7  "
                                         ", and . change speed  \u00B7  C camera  \u00B7  W wheels  \u00B7  F forces") +
                             (body_ ? "  \u00B7  B body  \u00B7  arrow keys drive" : "");
    ui.text(help, kMargin + 2, window_.height() - 26, 13, theme::kInkSoft);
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
    const int body = simulation_->assembly().chassis;
    const double speed = simulation_->linearVelocity(body).head<2>().norm();
    const auto figure = [&](float x, const std::string& value, const std::string& label) {
      ui.text(value, r.x + x, r.y + 62, 19, theme::kInk, Ui::Align::Left, true);
      ui.text(label, r.x + x, r.y + 86, 13, theme::kInkSoft);
    };
    figure(14, formatNumber(simulation_->state().time, 1) + " s", "time");
    figure(94, formatNumber(3.6 * speed, 0) + " km/h", "speed");
    figure(188, formatNumber(focus().x() - (t ? t->spec().startX : 0), 0) + " m", "distance");
  }

  void drawPedals(Ui& ui) {
    const DriverInput& in = run_->driver()->input();
    const Rectangle r{kMargin, kMargin + 122, 270, 104};
    ui.panel(r);
    ui.text(manual_ ? "You are driving" : "Maneuver: " + scenario_.maneuver()->name, r.x + 14, r.y + 10, 14,
            theme::kInk, Ui::Align::Left, true);
    if (manual_) ui.text("D gives it back", r.x + r.width - 14, r.y + 10, 13, theme::kInkSoft, Ui::Align::Right);
    const auto row = [&](float y, const char* label, double value, double origin) {
      ui.text(label, r.x + 14, r.y + y, 13, theme::kInkSoft);
      ui.meter({r.x + 82, r.y + y + 4, r.width - 96, 6}, value, origin);
    };
    // Left on the bar is left on the road.
    row(34, "Steering", 0.5 - 0.5 * in.steer, 0.5);
    row(56, "Throttle", in.throttle, 0);
    row(78, "Brake", in.brake, 0);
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
      ui.text(Scenario::rolledOver(*simulation_) ? "rolled over" : "done", r.x + width - 16, r.y + 17, 15, theme::kInkSoft, Ui::Align::Right);
    }
  }

  const Scenario& scenario_;
  Window window_;  // before anything that lives on the graphics card
  TerrainArt terrainArt_;
  std::unique_ptr<Run> run_;
  const Simulation* simulation_ = nullptr;  // the one in run_
  std::unique_ptr<SuspensionArt> art_;
  std::unique_ptr<BodyArt> body_;  // vehicles only
  std::optional<DriverInput> manual_;
  OrbitCamera camera_;
  Vec3 follow_ = Vec3::Zero(), offset_ = Vec3::Zero();
  double heading_ = 0, turn_ = 0;  // rad, of the car and of the camera relative to it
  int viewpoint_ = 0;

  double screenshotAt_ = 0, behind_ = 0;
  int rate_ = 4;
  bool playing_ = true, finished_ = false, arrows_ = true, showBody_ = true, pointerTaken_ = false;
  WheelStyle style_ = WheelStyle::Solid;
  std::string message_;
};

}  // namespace

void viewRun(const Scenario& scenario, const WindowOptions& window, double at, RunViewState* state) {
  RunView(scenario, window, at).run(state);
}

}  // namespace susp
