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
  susp_sim template                      list the starter files
  susp_sim template <kind> <name>        print one, to save and edit
  susp_sim check <file>...               look for mistakes in files

Files can also be named by a built-in template, e.g. 'susp_sim check macpherson'.
)";

int dispatch(const std::vector<std::string>& words) {
  if (words.empty() || words[0] == "help" || words[0] == "--help" || words[0] == "-h") {
    std::fputs(kUsage, stdout);
    return 0;
  }
  const std::string command = words[0];
  const std::vector<std::string> rest(words.begin() + 1, words.end());
  if (command == "template") return susp::runTemplateCommand(rest);
  if (command == "check") return susp::runCheckCommand(rest);
  throw susp::UsageError("unknown command '" + command + "'" +
                         susp::didYouMean(command, {"template", "check", "help"}));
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
