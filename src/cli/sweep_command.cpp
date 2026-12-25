#include <cmath>
#include <cstdio>
#include <functional>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "cli/input.hpp"
#include "cli/table.hpp"
#include "core/mobility.hpp"
#include "core/suspension_loader.hpp"
#include "core/sweep.hpp"
#ifdef SUSP_HAS_VIEWER
#include "viewer/sweep_view.hpp"
#endif

namespace susp {

namespace {

SweepOptions readOptions(const Args& args) {
  SweepOptions o;
  const auto travel = args.range("travel"), steer = args.range("steer");
  if (travel && steer) throw UsageError("use --travel or --steer, not both");
  if (steer) {
    o.mode = SweepMode::Steer;
    o.from = steer->first * kMm;
    o.to = steer->second * kMm;
    if (args.flag("rack") || args.flag("mode")) {
      throw UsageError("--rack and --mode only apply to travel sweeps");
    }
    o.travel = args.number("height").value_or(0) * kMm;
  } else {
    const auto range = travel.value_or(std::pair(-80.0, 80.0));
    o.from = range.first * kMm;
    o.to = range.second * kMm;
    if (args.flag("height")) throw UsageError("--height only applies to steering sweeps");
    o.rack = args.number("rack").value_or(0) * kMm;
    const std::string mode = args.text("mode").value_or("heave");
    if (mode == "heave") o.mode = SweepMode::Heave;
    else if (mode == "roll") o.mode = SweepMode::Roll;
    else if (mode == "single") o.mode = SweepMode::Single;
    else throw UsageError("--mode must be heave, roll or single");
  }
  if (const auto points = args.number("points")) {
    if (*points < 2 || *points > 10001 || *points != std::floor(*points)) {
      throw UsageError("--points must be a whole number from 2 to 10001");
    }
    o.points = static_cast<int>(*points);
  }
  return o;
}

std::vector<Column> makeColumns(const SweepResult& result, const Assembly& assembly,
                                const SweepOptions& o) {
  const bool steering = o.mode == SweepMode::Steer;
  std::vector<Column> columns;
  Column input{steering ? "rack_mm" : "travel_mm", {steering ? "rack" : "travel", "mm"}, 1, {}};
  for (const auto& row : result.rows) input.values.push_back(row.input / kMm);
  columns.push_back(input);

  // Wheels that move together are mirror images, so one is enough.
  const size_t wheels = o.mode == SweepMode::Heave ? 1 : assembly.wheels.size();
  const auto add = [&](const std::string& csv, const std::string& head, const std::string& unit,
                       int decimals, const std::function<double(const WheelGeometry&, int)>& get) {
    for (size_t i = 0; i < wheels; ++i) {
      const WheelMount& w = assembly.wheels[i];
      Column c{wheels > 1 ? csv + "_" + w.name : csv, {head, unit}, decimals, {}};
      if (wheels > 1) c.head.insert(c.head.begin(), w.name);
      bool any = false;
      for (const auto& row : result.rows) {
        c.values.push_back(get(row.wheels[i], w.side));
        any |= !std::isnan(c.values.back());
      }
      if (any) columns.push_back(c);
    }
  };
  using G = WheelGeometry;
  if (steering) {
    // Angle to the left, which is toe-out for the left wheel and toe-in for the right.
    add("steer_deg", "steer", "deg", 2, [](const G& g, int side) { return -side * g.toe / kDeg; });
    add("camber_deg", "camber", "deg", 2, [](const G& g, int) { return g.camber / kDeg; });
    return columns;
  }
  add("camber_deg", "camber", "deg", 2, [](const G& g, int) { return g.camber / kDeg; });
  add("toe_deg", "toe", "deg", 3, [](const G& g, int) { return g.toe / kDeg; });
  add("caster_deg", "caster", "deg", 2, [](const G& g, int) { return g.caster / kDeg; });
  add("kingpin_deg", "kingpin", "deg", 2, [](const G& g, int) { return g.kingpin / kDeg; });
  add("half_track_change_mm", "half-track", "mm", 1,
      [](const G& g, int) { return g.halfTrackChange / kMm; });
  add("wheelbase_change_mm", "wheelbase", "mm", 1,
      [](const G& g, int) { return g.wheelbaseChange / kMm; });
  add("spring_length_mm", "spring", "mm", 1, [](const G& g, int) { return g.springLength / kMm; });
  add("motion_ratio", "motion", "ratio", 3, [](const G& g, int) { return g.motionRatio; });
  Column roll{"roll_center_mm", {"roll centre", "mm"}, 1, {}};
  if (wheels > 1) roll.head.insert(roll.head.begin(), "");
  for (const auto& row : result.rows) roll.values.push_back(row.rollCenter / kMm);
  columns.push_back(roll);
  return columns;
}

}  // namespace

int runSweepCommand(const std::vector<std::string>& words) {
  const Args args(words, {"travel", "steer", "mode", "rack", "height", "points", "csv", "screenshot", "at"},
                  {"view"});
  if (args.positional().size() != 1) throw UsageError("name one suspension file to sweep");
  const SweepOptions options = readOptions(args);

  Diagnostics diag;
  const auto doc = openInput(args.positional()[0], "suspension", diag);
  const auto spec = doc ? loadSuspension(*doc, diag) : std::nullopt;
  std::optional<Assembly> assembly;
  if (spec) {
    assembly = buildFixedChassis(*spec);
    judgeMobility(*assembly, analyseMobility(*assembly), doc->name, diag);
    if (options.mode == SweepMode::Steer && assembly->suspensions[0].steerLinks.empty()) {
      diag.error(doc->name, 0, "this suspension has no steering (no link has steer: true)");
    }
  }
  std::fputs(diag.toString().c_str(), stderr);
  if (diag.hasErrors()) return 1;

  if (args.flag("view") || args.flag("screenshot")) {
#ifdef SUSP_HAS_VIEWER
    WindowOptions window;
    window.screenshot = args.text("screenshot");
    std::optional<double> position;
    if (const auto at = args.number("at")) position = *at * kMm;
    viewSweep(*assembly, spec->name, options, window, position);
    if (window.screenshot) std::printf("Saved a picture to %s\n", window.screenshot->c_str());
    return 0;
#else
    throw UsageError("this copy of susp_sim was built without the 3D viewer");
#endif
  }

  const SweepResult result = runSweep(*assembly, options);
  if (result.rows.empty()) {
    std::fprintf(stderr, "%s: the linkage cannot reach any position in this range\n",
                 doc->name.c_str());
    return 1;
  }
  const std::vector<Column> columns = makeColumns(result, *assembly, options);

  const char* what = options.mode == SweepMode::Heave    ? "both wheels moving together"
                     : options.mode == SweepMode::Roll   ? "right wheel moving opposite to the left"
                     : options.mode == SweepMode::Single ? "left wheel moving alone"
                                                         : "steering rack moving";
  if (assembly->wheels.size() == 1 && options.mode != SweepMode::Steer) what = "wheel moving";
  std::printf("%s, %s\n\n%s\n", spec->name.c_str(), what, formatTable(columns).c_str());
  const char* input = options.mode == SweepMode::Steer ? "rack travel" : "wheel travel";
  if (result.stoppedLow) {
    std::printf("The linkage locks at %.1f mm of %s, so the sweep stops there.\n",
                result.low / kMm, input);
  }
  if (result.stoppedHigh) {
    std::printf("The linkage locks at %.1f mm of %s, so the sweep stops there.\n",
                result.high / kMm, input);
  }
  std::printf("Largest joint error: %.1e mm\n", result.maxError / kMm);
  if (const auto path = args.text("csv")) {
    writeCsv(*path, columns);
    std::printf("Saved %zu rows to %s\n", result.rows.size(), path->c_str());
  }
  return 0;
}

}  // namespace susp
