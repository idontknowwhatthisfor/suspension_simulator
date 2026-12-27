#include <cstdio>
#include <exception>
#include <string>
#include <vector>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "core/diagnostics.hpp"

namespace {

constexpr const char* kUsage =
    R"(susp_sim - simulate any suspension geometry over any terrain

Usage:
  susp_sim                               pick a car and an environment from a menu, and drive in 3D
  susp_sim template                      list the starter files
  susp_sim template <kind> <name>        print one, to save and edit
  susp_sim check <file>...               look for mistakes in files
  susp_sim sweep <suspension> [options]  move the wheel and measure its alignment
      --travel A:B     wheel travel in mm, bump positive (default -80:80)
      --mode M         heave (both wheels, default), roll (opposite) or single
      --rack MM        hold the steering rack off centre
      --steer A:B      move the steering rack instead, in mm
      --height MM      hold the wheels off their design height while steering
      --points N       number of positions (default 17)
      --csv FILE       also save the results
      --view           show it moving in 3D, with charts
      --screenshot PNG save a picture of the 3D view instead; --at MM picks the position
  susp_sim run <vehicle or suspension> [<terrain>] [options]
                                         simulate it; a suspension on its own is put on a test rig
      --maneuver M     what a vehicle does: a maneuver file or template (default cruise)
      --speed V        driving speed in m/s, instead of the maneuver's
      --time S         length of the run (default: to the end of the terrain)
      --drop MM        let go from this height above its resting position
      --csv FILE       save the results; --rate N sets the rows per second (default 100)
      --step MS        time step (default 1)
      --view           watch it live in 3D
      --screenshot PNG save a picture of the 3D view instead; --at S picks the moment

Files can also be named by a built-in template, e.g. 'susp_sim check macpherson'.
)";

int dispatch(const std::vector<std::string>& words) {
  if (words.empty() && susp::runMenu()) return 0;
  if (words.empty() || words[0] == "help" || words[0] == "--help" || words[0] == "-h") {
    std::fputs(kUsage, stdout);
    return 0;
  }
  const std::string command = words[0];
  const std::vector<std::string> rest(words.begin() + 1, words.end());
  if (command == "template") return susp::runTemplateCommand(rest);
  if (command == "check") return susp::runCheckCommand(rest);
  if (command == "sweep") return susp::runSweepCommand(rest);
  if (command == "run") return susp::runRunCommand(rest);
  throw susp::UsageError("unknown command '" + command + "'" +
                         susp::didYouMean(command, {"template", "check", "sweep", "run", "help"}));
}

}  // namespace

int main(int argc, char** argv) {
  try {
    return dispatch(std::vector<std::string>(argv + 1, argv + argc));
  } catch (const susp::UsageError& e) {
    std::fprintf(stderr, "susp_sim: %s\nRun 'susp_sim help' for usage.\n", e.what());
    return 2;
  } catch (const std::exception& e) {
    std::fprintf(stderr, "susp_sim: %s\n", e.what());
    return 1;
  }
}
