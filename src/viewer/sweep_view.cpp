#include "viewer/sweep_view.hpp"

#include <algorithm>
#include <functional>
#include <map>

#include "viewer/suspension_art.hpp"
#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr float kMargin = 14;
constexpr float kChartPanelWidth = 330;

struct ModeInfo {
  SweepMode mode;
  const char* label;
  const char* description;
};
constexpr ModeInfo kModes[] = {
    {SweepMode::Heave, "Heave", "Both wheels move together"},
    {SweepMode::Roll, "Roll", "The right wheel moves opposite to the left"},
    {SweepMode::Single, "Single", "Only the left wheel moves"},
    {SweepMode::Steer, "Steer", "The steering rack moves"},
};

class SweepView {
 public:
  SweepView(Assembly& assembly, const std::string& title, const SweepOptions& options,
            const WindowOptions& window, std::optional<double> position)
      : assembly_(assembly),
        title_(title),
        options_(options),
        window_("susp_sim - " + title, window),
        art_(assembly),
        ground_(makeFlatGround(60)) {
    options_.points = 1 + static_cast<int>(std::lround((options.to - options.from) / 0.001));
    options_.points = std::clamp(options_.points, 21, 401);
    if (position) {
      value_ = *position;
      playing_ = false;
    }
    playing_ = playing_ && window_.interactive();
    resetView();
  }
  ~SweepView() { UnloadMesh(ground_); }
  SweepView(const SweepView&) = delete;
  SweepView& operator=(const SweepView&) = delete;

  void run(SweepViewState* state) {
    window_.run([this](double dt) { update(dt); }, [this](Renderer& r) { scene(r); },
                [this, state](Ui& ui) {
                  interface(ui);
                  if (state) *state = {options_.mode, value_, playing_, style_};
                });
  }

 private:
  void resetView() {
    camera_ = OrbitCamera();
    double track = 0, height = 0;
    for (const auto& w : assembly_.wheels) {
      track = std::max(track, std::abs(w.designCenter.y()) + w.spec.width);
      height = std::max(height, w.designCenter.z());
    }
    camera_.target = Vec3(0, assembly_.wheels.size() == 1 ? assembly_.wheels[0].designCenter.y() * 0.7 : 0,
                          height);
    camera_.yaw = 28 * kDeg;
    camera_.pitch = 16 * kDeg;
    camera_.distance = 3.6 * (assembly_.wheels.size() == 1 ? 0.7 : 1.0) * std::max(0.6, track);
  }

  // Sweeps are computed when a mode is first shown.
  const SweepResult& sweep() {
    auto it = sweeps_.find(options_.mode);
    if (it == sweeps_.end()) it = sweeps_.emplace(options_.mode, runSweep(assembly_, options_)).first;
    return it->second;
  }

  void setMode(SweepMode mode) {
    if (mode == options_.mode) return;
    const bool wasSteering = options_.mode == SweepMode::Steer, steers = mode == SweepMode::Steer;
    if (wasSteering != steers) {
      std::swap(options_.from, otherFrom_);
      std::swap(options_.to, otherTo_);
      value_ = 0;
    }
    options_.mode = mode;
  }

  void update(double dt) {
    if (window_.interactive()) {
      if (IsKeyPressed(KEY_SPACE)) playing_ = !playing_;
      if (IsKeyPressed(KEY_R)) resetView();
      if (IsKeyPressed(KEY_W)) {
        style_ = style_ == WheelStyle::Solid        ? WheelStyle::SeeThrough
                 : style_ == WheelStyle::SeeThrough ? WheelStyle::Hidden
                                                    : WheelStyle::Solid;
      }
      camera_.handleInput(!pointerTaken_);
    }
    const SweepResult& s = sweep();
    const double middle = 0.5 * (s.low + s.high), half = 0.5 * (s.high - s.low);
    if (playing_) {
      phase_ += 1.1 * dt;
      value_ = middle + half * std::sin(phase_);
    } else if (half > 0) {
      phase_ = std::asin(std::clamp((value_ - middle) / half, -1.0, 1.0));
    }
    value_ = std::clamp(value_, s.low, s.high);
    interpolate(s);
  }

  // Blends the two solved positions on either side of the current value.
  void interpolate(const SweepResult& s) {
    if (s.rows.empty()) {
      poses_ = assembly_.system.designPoses();
      rack_ = 0;
      return;
    }
    size_t i = 1;
    while (i + 1 < s.rows.size() && s.rows[i].input < value_) ++i;
    const SweepRow& b = s.rows[std::min(i, s.rows.size() - 1)];
    const SweepRow& a = s.rows[s.rows.size() > 1 ? i - 1 : 0];
    const double t = b.input > a.input ? std::clamp((value_ - a.input) / (b.input - a.input), 0.0, 1.0) : 0;
    poses_ = a.poses;
    for (size_t k = 0; k < poses_.size(); ++k) {
      poses_[k].p = (1 - t) * a.poses[k].p + t * b.poses[k].p;
      poses_[k].setRotation(a.poses[k].q.slerp(t, b.poses[k].q));
    }
    rack_ = (1 - t) * a.rack + t * b.rack;
  }

  // Stands the model on the ground: the chassis moves, as it does on a real car.
  Placement placement() const {
    Placement p;
    const Vec3 left = lowestPoint(assembly_.wheels[0], poses_);
    if (assembly_.wheels.size() == 2) {
      const Vec3 right = lowestPoint(assembly_.wheels[1], poses_);
      const double lean = std::atan2(left.z() - right.z(), left.y() - right.y());
      p.rotation = Eigen::AngleAxisd(-lean, Vec3::UnitX()).toRotationMatrix();
    }
    p.offset.z() = -(p.rotation * left).z();
    return p;
  }

  void scene(Renderer& r) {
    camera_.shift = 0.5 * (kChartPanelWidth + kMargin) / window_.height();
    const Placement place = placement();
    const std::vector<double> racks(assembly_.suspensions.size(), rack_);
    r.begin(camera_, 6, 22);
    r.ground(ground_, Vec3::Zero(), art_.shadows(poses_, place), 1.0);
    art_.draw(r, poses_, racks, {}, place, style_);
    r.end();
  }

  void interface(Ui& ui) {
    drawHeader(ui);
    drawSlider(ui);
    drawCharts(ui);
    ui.text("Drag to turn  \u00B7  right-drag to move  \u00B7  scroll to zoom  \u00B7  Space plays  \u00B7  "
            "W changes the wheels  \u00B7  R resets the view",
            kMargin + 2, window_.height() - 26, 13, theme::kInkSoft);
    pointerTaken_ = ui.ownsPointer();
  }

  void drawHeader(Ui& ui) {
    const Rectangle r{kMargin, kMargin, 316, 104};
    ui.panel(r);
    ui.text(title_, r.x + 14, r.y + 12, 19, theme::kInk, Ui::Align::Left, true);
    const char* description = "";
    float x = r.x + 10;
    for (const auto& m : kModes) {
      if (m.mode == options_.mode) description = m.description;
      const bool possible = m.mode == SweepMode::Steer ? !assembly_.suspensions[0].steerLinks.empty()
                            : m.mode == SweepMode::Heave || assembly_.wheels.size() > 1;
      if (!possible) continue;
      if (ui.button({x, r.y + 66, 70, 28}, m.label, m.mode == options_.mode)) {
        setMode(m.mode);
        return;  // the rest of this frame would mix two modes
      }
      x += 75;
    }
    ui.text(assembly_.wheels.size() > 1 ? description : "One wheel, measured from the chassis", r.x + 14,
            r.y + 38, 14, theme::kInkSoft);
  }

  void drawSlider(Ui& ui) {
    const float width = std::min(620.0f, window_.width() - kChartPanelWidth - 4 * kMargin);
    const float left = 0.5f * (window_.width() - kChartPanelWidth - kMargin - width);
    const Rectangle r{left, window_.height() - 96, width, 58};
    ui.panel(r);
    if (ui.button({r.x + 12, r.y + 14, 64, 30}, playing_ ? "Pause" : "Play", false)) playing_ = !playing_;
    const SweepResult& s = sweep();
    if (ui.slider(1, {r.x + 100, r.y + 22, r.width - 240, 14}, value_, s.low, s.high, 0)) playing_ = false;
    const bool steering = options_.mode == SweepMode::Steer;
    ui.text(steering ? "Rack" : "Travel", r.x + r.width - 120, r.y + 11, 13, theme::kInkSoft);
    const std::string sign = value_ > 0.0005 ? "+" : "";
    ui.text(sign + formatNumber(value_ / kMm, 0) + " mm", r.x + r.width - 120, r.y + 27, 17, theme::kInk,
            Ui::Align::Left, true);
  }

  void drawCharts(Ui& ui) {
    struct Measure {
      const char* title;
      const char* unit;
      int decimals;
      double minSpan;
      std::function<double(const WheelGeometry&, int side)> get;
    };
    using G = WheelGeometry;
    static const std::vector<Measure> kTravel{
        {"Camber", "deg", 2, 0.5, [](const G& g, int) { return g.camber / kDeg; }},
        {"Toe", "deg, + is toe-in", 2, 0.2, [](const G& g, int) { return g.toe / kDeg; }},
        {"Half-track change", "mm", 1, 4, [](const G& g, int) { return g.halfTrackChange / kMm; }},
        {"Motion ratio", "spring / wheel", 3, 0.05, [](const G& g, int) { return g.motionRatio; }}};
    static const std::vector<Measure> kSteering{
        {"Steering angle", "deg, + is left", 1, 1, [](const G& g, int side) { return -side * g.toe / kDeg; }},
        {"Camber", "deg", 2, 0.5, [](const G& g, int) { return g.camber / kDeg; }}};

    const bool steering = options_.mode == SweepMode::Steer;
    const auto& measures = steering ? kSteering : kTravel;
    const SweepResult& s = sweep();
    const size_t wheels = options_.mode == SweepMode::Heave ? 1 : assembly_.wheels.size();

    std::vector<LineChart> charts;
    LineChart base;
    for (const auto& row : s.rows) base.x.push_back(row.input / kMm);
    base.xMin = options_.from / kMm;
    base.xMax = options_.to / kMm;
    for (const auto& m : measures) {
      LineChart c = base;
      c.title = m.title;
      c.unit = m.unit;
      c.decimals = m.decimals;
      c.minSpan = m.minSpan;
      bool any = false;
      for (size_t i = 0; i < wheels; ++i) {
        Series line{assembly_.wheels[i].side > 0 ? "left wheel" : "right wheel", theme::kSeries[i], {}};
        for (const auto& row : s.rows) {
          line.y.push_back(m.get(row.wheels[i], assembly_.wheels[i].side));
          any |= !std::isnan(line.y.back());
        }
        c.series.push_back(std::move(line));
      }
      if (any) charts.push_back(std::move(c));
    }
    if (!std::isnan(s.rows.empty() ? kNone : s.rows[0].rollCenter) && !steering) {
      LineChart c = base;
      c.title = "Roll centre";
      c.unit = "mm above ground";
      c.decimals = 0;
      c.minSpan = 20;
      Series line{"", theme::kInkSoft, {}};
      for (const auto& row : s.rows) line.y.push_back(row.rollCenter / kMm);
      c.series.push_back(std::move(line));
      charts.push_back(std::move(c));
    }

    const float legend = wheels > 1 ? 26 : 0, axis = 34;
    const float available = window_.height() - 2 * kMargin - 24 - legend - axis;
    const float each = std::min(170.0f, available / static_cast<float>(std::max<size_t>(1, charts.size())));
    const Rectangle r{window_.width() - kChartPanelWidth - kMargin, kMargin, kChartPanelWidth,
                      24 + legend + axis + each * static_cast<float>(charts.size())};
    ui.panel(r);
    float y = r.y + 14;
    if (wheels > 1 && !charts.empty()) {
      ui.legend(r.x + 14, y - 2, charts[0].series);
      y += legend;
    }
    std::optional<double> hovered;
    const std::string unit = steering ? "mm of rack travel" : "mm of wheel travel";
    for (size_t i = 0; i < charts.size(); ++i) {
      const bool last = i + 1 == charts.size();
      // The last chart carries the axis they all share.
      const auto under = ui.chart({r.x + 8, y, r.width - 16, each - 6 + (last ? 14 : 0)}, charts[i],
                                  value_ / kMm, last, "mm", hovered_);
      if (under) hovered = under;
      y += each;
    }
    ui.text(unit, r.x + r.width / 2 + 18, y + 10, 13, theme::kInkSoft, Ui::Align::Center);
    // Hovering lines all charts up; dragging moves the suspension there.
    if (hovered && window_.interactive() && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
      value_ = *hovered * kMm;
      playing_ = false;
    }
    hovered_ = hovered;
  }

  Assembly& assembly_;
  std::string title_;
  SweepOptions options_;
  Window window_;  // before anything that lives on the graphics card
  SuspensionArt art_;
  Mesh ground_;
  OrbitCamera camera_;
  std::map<SweepMode, SweepResult> sweeps_;
  // Range of the kind of sweep not shown now: steering, or wheel travel.
  double otherFrom_ = -0.06, otherTo_ = 0.06;  // m

  double value_ = 0, phase_ = 0, rack_ = 0;
  bool playing_ = true, pointerTaken_ = false;
  WheelStyle style_ = WheelStyle::Solid;
  std::vector<Pose> poses_;
  std::optional<double> hovered_;
};

}  // namespace

void viewSweep(Assembly& assembly, const std::string& title, const SweepOptions& options,
               const WindowOptions& window, std::optional<double> position,
               SweepViewState* state) {
  SweepView(assembly, title, options, window, position).run(state);
}

}  // namespace susp
