// One function per susp_sim command. Each returns the process exit code:
// 0 success, 1 the input has problems or the run failed.
#pragma once

#include <string>
#include <vector>

namespace susp {

// Opens the menu. False if there is no window to show it in, because of how the
// program was built or because the machine has no display.
bool runMenu();

int runTemplateCommand(const std::vector<std::string>& words);
int runCheckCommand(const std::vector<std::string>& words);
int runSweepCommand(const std::vector<std::string>& words);
int runRunCommand(const std::vector<std::string>& words);

}  // namespace susp
