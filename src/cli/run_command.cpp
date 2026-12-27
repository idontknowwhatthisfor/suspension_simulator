#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "cli/input.hpp"
#include "cli/table.hpp"
#include "core/mobility.hpp"
#include "core/scenario.hpp"
#include "core/suspension_loader.hpp"
#include "core/telemetry.hpp"
#include "core/terrain_loader.hpp"
#include "core/vehicle_loader.hpp"
#ifdef SUSP_HAS_VIEWER
#include "viewer/run_view.hpp"
#endif

namespace susp {

namespace {

void printStatics(const Telemetry& atRest, const Assembly& assembly) {
  std::printf("At rest:\n");
  for (size_t i = 0; i < assembly.wheels.size(); ++i) {
    double load = 0, travel = 0;
    for (const auto& c : atRest.channels()) {
      if (c.wheel != static_cast<int>(i)) continue;
      if (c.measure == "Wheel load") load = c.values.back();
      if (c.measure == "Wheel travel") travel = c.values.back();
    }
    std::printf("  %-12s carries %5.0f N, suspension %.1f mm %s its design position\n",
                assembly.wheels[i].name.c_str(), load, std::abs(travel), travel >= 0 ? "above" : "below");
  }
}

// Opens the files named on the command line: a vehicle or a suspension, then
// perhaps a terrain, and --maneuver.
std::optional<Scenario> openScenario(const Args& args, Scenario::Options options, Diagnostics& diag) {
  const auto& files = args.positional();
  std::shared_ptr<const Terrain> terrain;
  if (files.size() == 2) {
    const auto doc = openInput(files[1], "terrain", diag);
    const auto spec = doc ? loadTerrain(*doc, diag) : std::nullopt;
    if (spec) terrain = Terrain::build(*spec, diag);
  }
  const std::string where = terrain ? "over " + terrain->spec().name : "on flat ground";

  const auto doc = openInput(files[0], "", diag);
  if (!doc) return std::nullopt;
  if (detectKind(*doc) == "vehicle") {
    const auto vehicle = loadVehicle(*doc, diag);
    const std::string name = args.text("maneuver").value_or("cruise");
    const auto maneuverDoc = openInput(name, "maneuver", diag);
    const auto maneuver = maneuverDoc ? loadManeuver(*maneuverDoc, diag) : std::nullopt;
    if (diag.hasErrors() || !vehicle || !maneuver) return std::nullopt;
    Scenario scenario(*vehicle, *maneuver, terrain, options);
    const double asked = options.speed > 0 ? options.speed : maneuver->speed;
    std::printf("%s, %s at %.3g m/s%s %s\n", vehicle->name.c_str(), maneuver->name.c_str(),
                scenario.options().speed, asked > vehicle->topSpeed ? ", its top speed," : "", where.c_str());
    return scenario;
  }
  if (args.flag("maneuver")) throw UsageError("--maneuver needs a vehicle, not a single suspension");
  const auto suspension = loadSuspension(*doc, diag);
  if (suspension) {
    const Assembly fixed = buildFixedChassis(*suspension);
    judgeMobility(fixed, analyseMobility(fixed), doc->name, diag);
  }
  if (diag.hasErrors() || !suspension) return std::nullopt;
  if (terrain && !args.flag("speed")) options.speed = 10;
  std::printf("%s on a test rig with %.0f kg on each wheel, at %.3g m/s %s\n", suspension->name.c_str(),
              suspension->rigSprungMass, options.speed, where.c_str());
  return Scenario(*suspension, terrain, options);
}

// The smallest and largest value of each measurement during the run.
void printExtremes(const Telemetry& t) {
  std::printf("During the run:%*s%10s  %10s\n", 21, "", "lowest", "highest");
  for (const auto& c : t.channels()) {
    if (c.values.empty()) continue;
    const auto [low, high] = std::minmax_element(c.values.begin(), c.values.end());
    const std::string name = (c.label.empty() ? "" : c.label + " ") + c.measure;
    const int decimals = c.unit == "N" || c.unit == "mm" ? 0 : 2;
    std::printf("  %-32s %10.*f  %10.*f  %s\n", name.c_str(), decimals, *low, decimals, *high, c.unit.c_str());
  }
}

}  // namespace

int runRunCommand(const std::vector<std::string>& words) {
  const Args args(words, {"speed", "time", "step", "drop", "csv", "rate", "maneuver", "screenshot", "at"}, {"view"});
  const auto& files = args.positional();
  if (files.empty() || files.size() > 2) {
    throw UsageError("name a suspension or vehicle file, and a terrain file if it should drive over one");
  }
  Scenario::Options options;
  options.speed = args.number("speed").value_or(0);
  options.drop = args.number("drop").value_or(0) * kMm;
  options.duration = args.number("time").value_or(0);
  options.timeStep = args.number("step").value_or(1) * 1e-3;
  const double rate = args.number("rate").value_or(100);
  if (options.speed < 0 || options.speed > 100) throw UsageError("--speed must be from 0 to 100 m/s");
  if (options.duration < 0 || options.duration > 3600) throw UsageError("--time must be from 0 to 3600 seconds");
  if (options.timeStep < 1e-5 || options.timeStep > 0.005) {
    throw UsageError("--step must be between 0.01 and 5 milliseconds");
  }
  if (rate < 1 || rate > 1 / options.timeStep + 1e-6) {
    throw UsageError("--rate must be from 1 per second up to one per time step");
  }

  Diagnostics diag;
  auto scenario = openScenario(args, options, diag);
  std::fputs(diag.toString().c_str(), stderr);
  if (!scenario || diag.hasErrors()) return 1;

  if (args.flag("view") || args.flag("screenshot")) {
#ifdef SUSP_HAS_VIEWER
    WindowOptions window;
    window.screenshot = args.text("screenshot");
    viewRun(*scenario, window, args.number("at").value_or(1));
    if (window.screenshot) std::printf("Saved a picture to %s\n", window.screenshot->c_str());
    return 0;
#else
    throw UsageError("this copy of susp_sim was built without the 3D viewer");
#endif
  }

  scenario->onSettled = [](const Simulation& atRest) {
    Telemetry t(atRest);
    t.sample();
    printStatics(t, atRest.assembly());
  };
  const auto run = scenario->start();
  const Simulation& simulation = run->simulation();
  Telemetry telemetry(simulation, run->driver());
  telemetry.sample();
  const long every = std::max(1L, std::lround(1 / (rate * options.timeStep)));
  std::string failure;
  double scraping = 0, sliding = 0;  // s that the body and the skids touch the ground
  const auto start = std::chrono::steady_clock::now();
  try {
    for (long i = 1; !scenario->finished(simulation); ++i) {
      run->step();
      if (i % every == 0) telemetry.sample();
      if (simulation.bodyContact() > 0) scraping += simulation.timeStep();
      if (simulation.skidContact() > 0) sliding += simulation.timeStep();
    }
  } catch (const std::runtime_error& e) {
    failure = e.what();
  }
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  printExtremes(telemetry);
  if (scraping > 0) std::printf("The body touched the ground for %.2f s in total.\n", scraping);
  if (sliding > 0) std::printf("The skids touched the ground for %.2f s in total.\n", sliding);
  if (Scenario::rolledOver(simulation)) {
    std::printf("The vehicle rolled over after %.1f s.\n", simulation.state().time);
  }
  std::printf("Simulated %.1f s in %.2f s (%.0f times real time).\n", simulation.state().time, took,
              simulation.state().time / took);

  if (const auto path = args.text("csv")) {
    std::vector<Column> columns{{"time_s", {}, 4, telemetry.time()}};
    for (const auto& c : telemetry.channels()) columns.push_back({c.csvName, {}, 4, c.values});
    writeCsv(*path, columns);
    std::printf("Saved %zu rows to %s\n", telemetry.time().size(), path->c_str());
  }
  if (!failure.empty()) {
    std::fprintf(stderr, "%s: %s\n", files[0].c_str(), failure.c_str());
    return 1;
  }
  return 0;
}

}  // namespace susp
