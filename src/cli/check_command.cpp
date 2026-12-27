#include <cmath>
#include <cstdio>
#include <map>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "cli/input.hpp"
#include "core/assembly.hpp"
#include "core/mobility.hpp"
#include "core/suspension_loader.hpp"
#include "core/sweep.hpp"
#include "core/terrain.hpp"
#include "core/terrain_loader.hpp"
#include "core/vehicle_loader.hpp"

namespace susp {

namespace {

std::string plural(int n, const std::string& word) {
  return std::to_string(n) + " " + word + (n == 1 ? "" : "s");
}

void describeSuspension(const SuspensionSpec& spec, const Mobility& m, const SweepRow& design) {
  std::string parts;
  for (const auto& b : spec.bodies) {
    char text[128];
    std::snprintf(text, sizeof text, "%s%s %.1f kg%s", parts.empty() ? "" : ", ", b.name.c_str(),
                  b.mass, b.shared ? " (joins both sides)" : "");
    parts += text;
  }
  std::string steering = "none (no link has steer: true)";
  for (const auto& j : spec.joints) {
    if (j.steer) steering = "through '" + j.name + "'";
  }
  const auto jointList = [&](bool mirrored) {
    std::map<std::string, int> counts;
    for (const auto& j : spec.joints) {
      if (j.mirror == mirrored) ++counts[toString(j.type)];
    }
    std::string out;
    for (const auto& [type, n] : counts) out += (out.empty() ? "" : ", ") + plural(n, type);
    return out;
  };
  std::string joints = jointList(true);
  if (spec.mirror) {
    if (!joints.empty()) joints += " on each side";
    if (const std::string single = jointList(false); !single.empty()) {
      joints += (joints.empty() ? "" : ", plus ") + single + (joints.empty() ? "" : " in the middle");
    }
  }

  std::printf("  parts      %s, wheel %.1f kg%s\n", parts.c_str(), spec.wheel.mass,
              spec.mirror ? " on each side" : "");
  std::printf("  joints     %s\n", joints.c_str());
  std::printf("  equations  %d from joints, for %d unknown movements\n", m.equations, m.unknowns);
  std::printf("  movement   %s free to move, %s\n", plural(m.wheelMotions, "way").c_str(),
              spec.mirror ? "one for each wheel" : "up and down");
  if (m.idle() > 0) {
    std::printf("  note       %s can move without moving a wheel (harmless)\n",
                joinNames(m.idleBodies).c_str());
  }
  std::printf("  steering   %s\n", steering.c_str());
  std::string skids;
  for (const auto& s : spec.skids) skids += (skids.empty() ? "" : ", ") + s.name;
  if (!skids.empty()) std::printf("  skids      %s\n", skids.c_str());
  const WheelGeometry& g = design.wheels[0];
  std::printf("  alignment  camber %.2f deg, toe %.2f deg", g.camber / kDeg, g.toe / kDeg);
  if (!std::isnan(g.caster)) {
    std::printf(", caster %.2f deg, kingpin %.2f deg", g.caster / kDeg, g.kingpin / kDeg);
  }
  std::printf("\n");
  if (!std::isnan(design.rollCenter)) {
    std::printf("  roll       centre %.0f mm above the ground\n", design.rollCenter / kMm);
  }
  if (!std::isnan(g.motionRatio)) {
    std::printf("  spring     moves %.3f mm per mm of wheel travel\n", g.motionRatio);
  }
}

void describeTerrain(const TerrainSpec& spec) {
  std::string layers;
  for (const auto& l : spec.layers) layers += (layers.empty() ? "" : ", ") + l.typeName;
  std::printf("  size       %g m long, %g m wide, starting at x = %g m\n", spec.length, spec.width,
              spec.startX);
  std::printf("  layers     %s\n", layers.empty() ? "none (flat)" : layers.c_str());
  std::printf("  grip       %g", spec.friction);
  for (const auto& p : spec.patches) {
    std::printf(", %g from x = %g to %g m", p.friction, p.xMin, p.xMax);
  }
  std::printf("\n");
}

void describeVehicle(const VehicleSpec& spec) {
  const Assembly a = buildVehicle(spec);
  double mass = 0;
  for (const auto& b : a.system.bodies()) mass += b.mass;
  std::printf("  mass       %.0f kg in total, %.0f kg of it carried by the suspension\n", mass, spec.mass);
  for (size_t i = 0; i < spec.axles.size(); ++i) {
    const AxleSpec& axle = spec.axles[i];
    std::printf("  axle       %s: %s at x = %.0f mm, %.0f%% of drive, %.0f%% of braking", axle.name.c_str(),
                axle.suspension.name.c_str(), axle.x / kMm, 100 * axle.driveShare, 100 * axle.brakeShare);
    if (axle.steerRatio != 0) {
      std::printf(", steers %.0f deg each way", std::abs(a.suspensions[i].fullLockAngle) / kDeg);
    }
    if (axle.locked) std::printf(", differential locked");
    std::printf("\n");
  }
  if (spec.centerLocked) std::printf("  drive      the axles are locked together\n");
  if (std::isfinite(spec.topSpeed)) {
    std::printf("  top speed  %.0f km/h (%.1f m/s)\n", 3.6 * spec.topSpeed, spec.topSpeed);
  }
  for (const auto& s : spec.sensors) {
    std::printf("  sensor     %s, %s\n", s.name.c_str(),
                s.filter > 0 ? ("filtered at " + std::to_string(static_cast<int>(std::lround(s.filter))) + " Hz").c_str()
                             : "unfiltered");
  }
}

// Checks one file, printing a summary when it is usable.
void checkFile(const std::string& argument, Diagnostics& diag) {
  const auto doc = openInput(argument, "", diag);
  if (!doc) return;
  const std::string kind = detectKind(*doc);
  if (kind == "suspension") {
    const auto spec = loadSuspension(*doc, diag);
    if (!spec) return;
    Assembly assembly = buildFixedChassis(*spec);
    const Mobility mobility = analyseMobility(assembly);
    judgeMobility(assembly, mobility, doc->name, diag);
    if (diag.hasErrors()) return;
    std::printf("%s: OK, suspension '%s'\n", argument.c_str(), spec->name.c_str());
    describeSuspension(*spec, mobility, measureDesign(assembly));
  } else if (kind == "terrain") {
    const auto spec = loadTerrain(*doc, diag);
    if (!spec || !Terrain::build(*spec, diag)) return;
    std::printf("%s: OK, terrain '%s'\n", argument.c_str(), spec->name.c_str());
    describeTerrain(*spec);
  } else if (kind == "vehicle") {
    const auto spec = loadVehicle(*doc, diag);
    if (!spec) return;
    std::printf("%s: OK, vehicle '%s'\n", argument.c_str(), spec->name.c_str());
    describeVehicle(*spec);
  } else if (kind == "maneuver") {
    const auto spec = loadManeuver(*doc, diag);
    if (!spec) return;
    std::printf("%s: OK, maneuver '%s'\n", argument.c_str(), spec->name.c_str());
    std::printf("  speed      %g m/s at the start%s\n", spec->speed, spec->speedPlan ? ", then as listed" : "");
    std::printf("  pedals     %s\n", spec->throttle || spec->brake ? "as listed"
                                     : spec->crawl                  ? "hold the speed of the wheels"
                                     : spec->speedPlan              ? "follow the listed speeds"
                                                                    : "hold the speed");
    std::printf("  steering   %s\n", spec->steer ? "as listed" : "follows the road");
  } else {
    const std::vector<std::string> kinds{"suspension", "terrain", "vehicle", "maneuver"};
    diag.error(doc->name, 0,
               kind.empty() ? "cannot tell what this file describes; add a line such as "
                              "'kind: suspension' or 'kind: terrain'"
                            : "unknown kind '" + kind + "'" + didYouMean(kind, kinds) +
                                  "; the kinds are " + joinNames(kinds));
  }
}

}  // namespace

int runCheckCommand(const std::vector<std::string>& words) {
  const Args args(words, {}, {});
  if (args.positional().empty()) throw UsageError("name at least one file to check");
  bool failed = false;
  for (const auto& argument : args.positional()) {
    Diagnostics diag;
    checkFile(argument, diag);
    std::fflush(stdout);
    std::fputs(diag.toString().c_str(), stderr);
    if (diag.hasErrors()) {
      failed = true;
      std::fprintf(stderr, "%s: %s to fix\n", argument.c_str(),
                   plural(diag.errorCount(), "problem").c_str());
    }
  }
  return failed ? 1 : 0;
}

}  // namespace susp
