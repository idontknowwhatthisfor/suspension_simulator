#include "viewer/run_view.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>

#include "core/telemetry.hpp"
#include "viewer/body_art.hpp"
#include "viewer/terrain_art.hpp"
#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr float kMargin = 14;
constexpr float kChartPanelWidth = 350;
constexpr double kChartSeconds = 8;      // length of the live charts
constexpr double kSampleTime = 0.01;     // s between chart points
constexpr double kRates[] = {0.05, 0.1, 0.25, 0.5, 1, 2, 4};

// Directions to look from, relative to the car: from ahead and to the left,
// from behind, from the side and from above.
struct Viewpoint {
  double yaw, pitch;  // degrees
};
constexpr Viewpoint kViewpoints[] = {{35, 14}, {168, 14}, {90, 5}, {180, 80}};

// Groups of measurements shown together, by the names Telemetry gives them.
// Those a scenario does not have are left out.
struct ChartSet {
  const char* label;
  std::vector<const char*> measures;
};
const std::vector<ChartSet> kChartSets{
    {"Wheels", {"Wheel load", "Wheel travel", "Spring and damper force", "Camber"}},
    {"Body", {"Vertical acceleration", "Sideways acceleration", "Forward acceleration", "Roll", "Pitch"}},
    {"Grip", {"Side grip", "Drive and brake grip", "Turning rate"}},
};

// Smallest sensible vertical range for each unit.
double leastSpan(const std::string& unit) {
  if (unit == "N") return 1000;
  if (unit == "mm") return 20;
  if (unit == "g") return 0.2;
  return 1;
}

class RunView {
 public:
  // `menu` adds a way back to the menu.
  RunView(const Scenario& scenario, Window& window, double at, bool menu)
      : scenario_(scenario), window_(window), terrainArt_(scenario.terrain()), menu_(menu), screenshotAt_(at) {
    if (scenario.vehicle()) body_ = std::make_unique<BodyArt>(*scenario.vehicle());
    restart();
    resetView();
  }

  bool run(RunViewState* state) {
    return window_.run([this](double dt) { update(dt); }, [this](Renderer& r) { scene(r); },
                       [this, state](Ui& ui) {
                         interface(ui);
                         if (state) {
                           *state = {simulation_->state().time, kRates[rate_], playing_, finished_, style_,
                                     manual_.has_value(), showCharts_ ? chartSet_ : -1,
                                     run_->driver() ? run_->driver()->input() : DriverInput{}};
                         }
                       });
  }

 private:
  void restart() {
    telemetry_.reset();  // these refer to the old simulation
    art_.reset();
    run_ = scenario_.start();
    simulation_ = &run_->simulation();
    telemetry_ = std::make_unique<Telemetry>(*simulation_, run_->driver());
    telemetry_->sample();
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
    camera_.pitch = tilt_ = v.pitch * kDeg;
    // Step back when the charts leave little room beside them.
    const double room = (window_.width() - kChartPanelWidth) / window_.height();
    camera_.distance = (5.2 * track + 1.25 * (front - rear)) * std::max(1.0, 1.15 / room);
    offset_ = Vec3(0, 0, scenario_.vehicle() ? 0.15 : -0.1);
  }

  void simulate(double seconds) {
    behind_ += seconds;
    const auto start = std::chrono::steady_clock::now();
    try {
      while (behind_ > 0 && !finished_) {
        run_->step(manual_);
        behind_ -= simulation_->timeStep();
        if (simulation_->state().time - telemetry_->time().back() > kSampleTime - 1e-9) telemetry_->sample();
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
      if (menu_ && IsKeyPressed(KEY_ESCAPE)) window_.stop();
      if (IsKeyPressed(KEY_SPACE)) playing_ = !playing_;
      if (IsKeyPressed(KEY_R)) restart();
      if (IsKeyPressed(KEY_V)) resetView();
      if (IsKeyPressed(KEY_F)) arrows_ = !arrows_;
      if (IsKeyPressed(KEY_B)) showBody_ = !showBody_;
      if (IsKeyPressed(KEY_G)) showCharts_ = !showCharts_;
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
      camera_.pitch = tilt_;
      camera_.handleInput(!pointerTaken_);
      offset_ += camera_.target - target;
      turn_ += camera_.yaw - yaw;
      tilt_ = camera_.pitch;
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
    camera_.shift = showCharts_ ? 0.5 * (kChartPanelWidth + kMargin) / window_.height() : 0;
    lift_ += (liftOverGround() - lift_) * ease(5);
    camera_.pitch = std::min(tilt_ + lift_, 1.5);
  }

  // How much steeper the camera must look down for no hill to be in the way, rad.
  double liftOverGround() const {
    const Terrain* t = scenario_.terrain();
    if (!t) return 0;
    OrbitCamera raised = camera_;
    const auto isClear = [&] {
      const Vec3 sight = raised.eye() + raised.slide() - raised.target;
      for (int i = 10; i <= 50; ++i) {  // close enough together to notice a single rock
        const double along = 0.02 * i;
        const Vec3 p = raised.target + along * sight;
        if (p.z() < t->height(p.x(), p.y()) + 0.4 * along) return false;
      }
      return true;
    };
    for (raised.pitch = tilt_; raised.pitch < 1.5 && !isClear();) raised.pitch += 0.02;
    return raised.pitch - tilt_;
  }

  void scene(Renderer& r) {
    const auto& state = simulation_->state();
    std::vector<double> racks;
    for (size_t i = 0; i < simulation_->assembly().suspensions.size(); ++i) {
      racks.push_back(simulation_->rack(static_cast<int>(i)));
    }
    const bool moving = window_.interactive() && playing_ && !finished_;
    r.begin(camera_, 25, 90, (moving ? kRates[rate_] / 60 : 0) * simulation_->linearVelocity(simulation_->assembly().chassis));
    std::vector<GroundShadow> shadows = art_->shadows(state.poses, {});
    if (body_) shadows.push_back(body_->shadow(chassis()));
    terrainArt_.draw(r, camera_.target, 95, shadows);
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
    if (showCharts_) drawCharts(ui);
    const std::string help = std::string("Drag to turn  \u00B7  scroll to zoom  \u00B7  Space pauses  \u00B7  "
                                         ", and . change speed  \u00B7  C camera  \u00B7  W wheels  \u00B7  F forces  \u00B7  G charts") +
                             (body_ ? "  \u00B7  B body  \u00B7  arrow keys drive" : "") +
                             (menu_ ? "  \u00B7  Esc menu" : "");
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
    if (menu_) {
      // Up here, a double click cannot also hit something in the menu.
      const Rectangle back{r.x + r.width + 10, r.y, 92, 50};
      ui.panel(back);
      if (ui.button({back.x + 10, back.y + 10, 72, 30}, "Menu", false)) window_.stop();
    }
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

  void drawCharts(Ui& ui) {
    const double now = telemetry_->time().back();
    LineChart base;
    base.live = true;
    base.xMin = std::max(0.0, now - kChartSeconds);
    base.xMax = base.xMin + kChartSeconds;
    const auto& time = telemetry_->time();
    const auto first = std::lower_bound(time.begin(), time.end(), base.xMin) - time.begin();
    base.x.assign(time.begin() + first, time.end());

    std::vector<LineChart> charts;
    for (const char* measure : kChartSets[static_cast<size_t>(chartSet_)].measures) {
      LineChart c = base;
      c.title = measure;
      size_t sensors = 0;
      for (const Channel& channel : telemetry_->channels()) {
        if (channel.measure != measure) continue;
        c.unit = channel.unit;
        // Wheels have their own colours. The body is grey, and its sensors borrow
        // colours, as they never share a chart with wheels.
        const bool body = channel.wheel < 0 && channel.label.empty();
        const Color color = body                 ? theme::kInkSoft
                            : channel.wheel >= 0 ? theme::kSeries[channel.wheel % 4]
                                                 : theme::kSeries[sensors++ % 4];
        c.series.push_back({body ? "body" : channel.label, color,
                            {channel.values.begin() + first, channel.values.end()}});
      }
      c.minSpan = leastSpan(c.unit);
      c.decimals = c.unit == "N" || c.unit == "mm" ? 0 : c.unit == "g" ? 2 : 1;
      if (!c.series.empty()) charts.push_back(std::move(c));
    }

    const size_t lines = charts.empty() ? 0 : charts[0].series.size();
    const float top = 48, axis = 36;
    const float legend = lines > 1 ? 6 + 18 * static_cast<float>((lines + 1) / 2) : 0;
    const float available = window_.height() - kMargin - 104 - top - legend - axis;
    const float each = std::min(150.0f, available / static_cast<float>(std::max<size_t>(1, charts.size())));
    const Rectangle r{window_.width() - kChartPanelWidth - kMargin, kMargin, kChartPanelWidth,
                      top + legend + axis + each * static_cast<float>(charts.size())};
    ui.panel(r);
    float x = r.x + 10;
    for (size_t i = 0; i < kChartSets.size(); ++i) {
      if (ui.button({x, r.y + 10, 74, 28}, kChartSets[i].label, chartSet_ == static_cast<int>(i))) {
        chartSet_ = static_cast<int>(i);
        return;  // the rest of this frame would show the old set
      }
      x += 79;
    }
    float y = r.y + top;
    if (lines > 1) {
      // Two names to a row.
      const auto& all = charts[0].series;
      for (size_t i = 0; i < all.size(); i += 2) {
        ui.legend(r.x + 14, y, {all[i]});
        if (i + 1 < all.size()) ui.legend(r.x + 150, y, {all[i + 1]});
        y += 18;
      }
      y = r.y + top + legend;
    }
    std::optional<double> hovered;
    const LineChart* over = nullptr;
    for (size_t i = 0; i < charts.size(); ++i) {
      const bool last = i + 1 == charts.size();
      const auto under = ui.chart({r.x + 8, y, r.width - 16, each - 6 + (last ? 14 : 0)}, charts[i],
                                  std::nullopt, last, "s", hovered_);
      if (under) hovered = under, over = &charts[i];
      y += each;
    }
    ui.text("seconds", r.x + r.width / 2 + 18, y + 11, 13, theme::kInkSoft, Ui::Align::Center);
    if (over && over->series.size() > 2 && *hovered <= now) {
      ui.readout(*over, *hovered, over->title + ", " + over->unit + " at " + formatNumber(*hovered, 2) + " s");
    }
    hovered_ = hovered;
  }

  void drawControls(Ui& ui) {
    const float width = 420;
    const float room = window_.width() - (showCharts_ ? kChartPanelWidth + kMargin : 0);
    const Rectangle r{0.5f * (room - width), window_.height() - 88, width, 50};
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
  Window& window_;
  TerrainArt terrainArt_;
  std::unique_ptr<Run> run_;
  const Simulation* simulation_ = nullptr;  // the one in run_
  std::unique_ptr<SuspensionArt> art_;
  std::unique_ptr<BodyArt> body_;  // vehicles only
  std::unique_ptr<Telemetry> telemetry_;
  std::optional<DriverInput> manual_;
  OrbitCamera camera_;
  Vec3 follow_ = Vec3::Zero(), offset_ = Vec3::Zero();
  double heading_ = 0, turn_ = 0;  // rad, of the car and of the camera relative to it
  double tilt_ = 0, lift_ = 0;     // rad the camera looks down, and more so to see over a hill
  int viewpoint_ = 0;

  bool menu_ = false;
  double screenshotAt_ = 0, behind_ = 0;
  int rate_ = 4;
  bool playing_ = true, finished_ = false, arrows_ = true, showBody_ = true, showCharts_ = true, pointerTaken_ = false;
  int chartSet_ = 0;
  std::optional<double> hovered_;  // time under the pointer, on any chart
  WheelStyle style_ = WheelStyle::Solid;
  std::string message_;
};

}  // namespace

void viewRun(const Scenario& scenario, const WindowOptions& window, double at, RunViewState* state) {
  Window opened("susp_sim - " + scenario.name(), window);
  RunView(scenario, opened, at, false).run(state);
}

bool viewRun(const Scenario& scenario, Window& window, RunViewState* state) {
  return RunView(scenario, window, 0, true).run(state);
}

}  // namespace susp
