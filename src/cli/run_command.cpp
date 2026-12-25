#include <chrono>
#include <cmath>
#include <cstdio>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "cli/input.hpp"
#include "cli/table.hpp"
#include "core/mobility.hpp"
#include "core/simulation.hpp"
#include "core/suspension_loader.hpp"
#include "core/telemetry.hpp"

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

}  // namespace

int runRunCommand(const std::vector<std::string>& words) {
  const Args args(words, {"time", "step", "drop", "csv", "rate"}, {});
  if (args.positional().size() != 1) throw UsageError("name one suspension file to run");
  const double duration = args.number("time").value_or(5);
  const double step = args.number("step").value_or(1) * 1e-3;
  const double rate = args.number("rate").value_or(100);
  if (duration <= 0 || duration > 3600) throw UsageError("--time must be between 0 and 3600 seconds");
  if (step < 1e-5 || step > 0.005) throw UsageError("--step must be between 0.01 and 5 milliseconds");
  if (rate < 1 || rate > 1 / step + 1e-6) throw UsageError("--rate must be from 1 per second up to one per step");

  Diagnostics diag;
  const auto doc = openInput(args.positional()[0], "suspension", diag);
  const auto spec = doc ? loadSuspension(*doc, diag) : std::nullopt;
  if (spec) {
    const Assembly fixed = buildFixedChassis(*spec);
    judgeMobility(fixed, analyseMobility(fixed), doc->name, diag);
  }
  std::fputs(diag.toString().c_str(), stderr);
  if (diag.hasErrors()) return 1;

  Simulation simulation(buildTestRig(*spec), std::make_shared<FlatGround>(), step);
  if (!simulation.settle().converged) {
    std::fprintf(stderr, "%s: no resting position was found; the springs may be too soft for the weight\n",
                 doc->name.c_str());
    return 1;
  }
  std::printf("%s on a test rig, %.0f kg on each wheel\n", spec->name.c_str(), spec->rigSprungMass);
  Telemetry telemetry(simulation);
  telemetry.sample();
  printStatics(telemetry, simulation.assembly());
  if (const double drop = args.number("drop").value_or(0) * kMm; drop != 0) {
    for (auto& p : simulation.editState().poses) p.p.z() += drop;
    simulation.refresh();
  }

  telemetry.clear();
  telemetry.sample();
  const auto start = std::chrono::steady_clock::now();
  const long steps = std::lround(duration / step), every = std::max(1L, std::lround(1 / (rate * step)));
  for (long i = 1; i <= steps; ++i) {
    simulation.step();
    if (i % every == 0) telemetry.sample();
  }
  const double took = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
  std::printf("Simulated %.1f s in %.2f s (%.0f times real time).\n", duration, took, duration / took);

  if (const auto path = args.text("csv")) {
    std::vector<Column> columns{{"time_s", {}, 4, telemetry.time()}};
    for (const auto& c : telemetry.channels()) columns.push_back({c.csvName, {}, 4, c.values});
    writeCsv(*path, columns);
    std::printf("Saved %zu rows to %s\n", telemetry.time().size(), path->c_str());
  }
  return 0;
}

}  // namespace susp
