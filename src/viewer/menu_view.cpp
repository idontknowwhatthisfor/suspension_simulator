#include "viewer/menu_view.hpp"

#include <algorithm>
#include <cctype>
#include <limits>
#include <stdexcept>
#include <vector>

#include "core/templates.hpp"
#include "core/terrain_loader.hpp"
#include "core/vehicle_loader.hpp"
#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr float kMargin = 14;
constexpr float kTitle = 64, kHeading = 40, kDriving = 100;  // heights

// The maneuver suggested for an environment, and the highest speed that suits
// it. Those not listed get `cruise`.
struct Advice {
  const char* terrain;
  const char* maneuver;
  double topSpeed = std::numeric_limits<double>::infinity();  // m/s
};
constexpr Advice kAdvice[] = {
    {"flat", "hard_brake"},  // goes straight, as the ground is only 20 m wide
    {"highway", "flat_out"},
    {"off_road", "cruise", 5},
    {"rock_trail", "crawl", 1},
    {"skid_pad", "step_steer"},
    {"speed_bumps", "cruise", 8},
};

Advice adviceFor(const std::string& terrain) {
  for (const Advice& a : kAdvice) {
    if (terrain == a.terrain) return a;
  }
  return {"", "cruise"};
}

// "rock_trail" as "Rock trail".
std::string readable(std::string name) {
  std::replace(name.begin(), name.end(), '_', ' ');
  if (!name.empty()) name[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(name[0])));
  return name;
}

// What a starter file says. They are part of the program, so nothing is wrong with them.
template <typename Spec>
Spec read(const Template& t, std::optional<Spec> (*load)(const YamlDocument&, Diagnostics&)) {
  Diagnostics diag;
  return load(YamlDocument::fromText(t.text, "template:" + t.name, diag).value(), diag).value();
}

// The starter files of one kind, and which of them is picked.
struct List {
  explicit List(const std::string& kind) {
    for (const auto& t : embeddedTemplates()) {
      if (t.kind == kind) items.push_back(&t);
    }
  }
  const Template& picked() const { return *items[at]; }
  void pick(const std::string& name) {
    for (size_t i = 0; i < items.size(); ++i) {
      if (items[i]->name == name) at = i;
    }
  }

  std::vector<const Template*> items;
  size_t at = 0;
};

class MenuView {
 public:
  explicit MenuView(Window& window) : window_(window) {
    for (const Template* t : vehicles_.items) cars_.push_back(read(*t, loadVehicle));
    for (const Template* t : maneuvers_.items) plans_.push_back(read(*t, loadManeuver));
    vehicles_.pick("off_roader");
    pickTerrain("off_road");
  }

  // False once the window is closed, true when something was picked.
  bool run(MenuViewState* state) {
    starting_ = false;
    return window_.run([this](double) { update(); }, [](Renderer&) {},
                       [this, state](Ui& ui) {
                         interface(ui);
                         if (state) {
                           state->vehicle = vehicles_.picked().name;
                           state->terrain = terrains_.picked().name;
                           state->maneuver = maneuvers_.picked().name;
                           state->speed = speed();
                           state->message = message_;
                         }
                       });
  }

  Scenario scenario() const {
    Diagnostics diag;
    const std::shared_ptr<const Terrain> terrain = Terrain::build(read(terrains_.picked(), loadTerrain), diag);
    if (!terrain) throw std::runtime_error(diag.toString());
    Scenario::Options options;
    options.speed = speed();
    return Scenario(cars_[vehicles_.at], plans_[maneuvers_.at], terrain, options);
  }

  // Shows the first line of `message`.
  void say(const std::string& message) { message_ = message.substr(0, message.find('\n')); }

 private:
  void pickTerrain(const std::string& name) {
    terrains_.pick(name);
    maneuvers_.pick(adviceFor(name).maneuver);
  }

  // Of the picked maneuver, or less if that is too fast for the ground or the car.
  double speed() const {
    return std::min({plans_[maneuvers_.at].speed, adviceFor(terrains_.picked().name).topSpeed,
                     cars_[vehicles_.at].topSpeed});
  }

  void update() {
    if (IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER)) starting_ = true;
    if (IsKeyPressed(KEY_LEFT)) onTerrains_ = false;
    if (IsKeyPressed(KEY_RIGHT)) onTerrains_ = true;
    const int step = IsKeyPressed(KEY_DOWN) - IsKeyPressed(KEY_UP);
    if (step == 0) return;
    const List& list = onTerrains_ ? terrains_ : vehicles_;
    const int last = static_cast<int>(list.items.size()) - 1;
    pick(onTerrains_, static_cast<size_t>(std::clamp(static_cast<int>(list.at) + step, 0, last)));
  }

  void pick(bool terrain, size_t i) {
    onTerrains_ = terrain;
    message_.clear();
    if (!terrain) vehicles_.at = i;
    else if (i != terrains_.at) pickTerrain(terrains_.items[i]->name);
  }

  void interface(Ui& ui) {
    const bool leaving = starting_;  // this frame is what stays on screen while loading
    const float width = std::min(window_.width() - 2 * kMargin, 1240.0f);
    const float x = 0.5f * (window_.width() - width);
    const float rows = static_cast<float>(std::max(vehicles_.items.size(), terrains_.items.size()));
    const float room = window_.height() - 3 * kMargin - kTitle - kHeading - kDriving - 8;
    const float row = std::min(56.0f, room / rows);
    const float lists = kHeading + rows * row + 8;
    float y = std::max(kMargin, 0.5f * (window_.height() - kTitle - lists - kMargin - kDriving));

    ui.text("Pick a car and an environment", x + 2, y, 26, theme::kInk, Ui::Align::Left, true);
    ui.text(message_.empty() ? "Click, or use the arrow keys and Enter" : ui.fitted(message_, 15, width), x + 2,
            y + 33, 15, message_.empty() ? theme::kInkSoft : theme::kCritical);
    y += kTitle;
    const float half = 0.5f * (width - kMargin);
    drawList(ui, {x, y, half, lists}, row, "Car", false);
    drawList(ui, {x + half + kMargin, y, half, lists}, row, "Environment", true);
    y += lists + kMargin;
    drawDriving(ui, {x, y, width, kDriving});
    if (leaving) window_.stop();
  }

  void drawList(Ui& ui, Rectangle r, float row, const std::string& heading, bool terrain) {
    ui.panel(r);
    ui.text(heading, r.x + 20, r.y + 13, 17, terrain == onTerrains_ ? theme::kAccent : theme::kInk, Ui::Align::Left,
            true);
    const List& list = terrain ? terrains_ : vehicles_;
    for (size_t i = 0; i < list.items.size(); ++i) {
      const Rectangle at{r.x + 8, r.y + kHeading + static_cast<float>(i) * row, r.width - 16, row - 3};
      if (ui.option(at, readable(list.items[i]->name), list.items[i]->summary(), i == list.at)) pick(terrain, i);
    }
  }

  void drawDriving(Ui& ui, Rectangle r) {
    constexpr float kStart = 150;
    ui.panel(r);
    ui.text("Driving", r.x + 20, r.y + 14, 17, theme::kInk, Ui::Align::Left, true);
    const double v = speed();
    const std::string start = v > 0 ? "Starts at " + formatNumber(3.6 * v, 0) + " km/h. " : "";
    ui.text(ui.fitted(start + maneuvers_.picked().summary(), 13, r.width - kStart - 140), r.x + 98, r.y + 17, 13,
            theme::kInkSoft);
    const float each = std::min(110.0f, (r.width - kStart - 40) / static_cast<float>(maneuvers_.items.size()));
    for (size_t i = 0; i < maneuvers_.items.size(); ++i) {
      const Rectangle at{r.x + 12 + static_cast<float>(i) * each, r.y + 50, each - 5, 34};
      if (ui.button(at, readable(maneuvers_.items[i]->name), i == maneuvers_.at)) {
        maneuvers_.at = i;
        message_.clear();
      }
    }
    if (ui.button({r.x + r.width - kStart - 14, r.y + 24, kStart, 52}, starting_ ? "Loading..." : "Start", true)) {
      starting_ = true;
    }
  }

  Window& window_;
  List vehicles_{"vehicle"}, terrains_{"terrain"}, maneuvers_{"maneuver"};
  std::vector<VehicleSpec> cars_;    // in the order of vehicles_
  std::vector<ManeuverSpec> plans_;  // in the order of maneuvers_
  bool onTerrains_ = false;          // which list the arrow keys move in
  bool starting_ = false;
  std::string message_;
};

}  // namespace

void viewMenu(const WindowOptions& options, MenuViewState* state) {
  Window window("susp_sim", options);
  MenuView menu(window);
  while (true) {
    SetExitKey(KEY_ESCAPE);
    SetWindowTitle("susp_sim");
    if (!menu.run(state)) return;
    if (state) ++state->starts;
    try {
      const Scenario scenario = menu.scenario();
      menu.say("");
      SetExitKey(KEY_NULL);  // Escape comes back here
      SetWindowTitle(("susp_sim - " + scenario.name()).c_str());
      if (!viewRun(scenario, window, state ? &state->run : nullptr)) return;
    } catch (const std::runtime_error& e) {
      menu.say(e.what());
    }
  }
}

}  // namespace susp
