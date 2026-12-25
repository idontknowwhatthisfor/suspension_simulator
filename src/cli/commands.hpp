// One function per susp_sim command. Each returns the process exit code:
// 0 success, 1 the input has problems or the run failed.
#pragma once

#include <string>
#include <vector>

namespace susp {

int runTemplateCommand(const std::vector<std::string>& words);
int runCheckCommand(const std::vector<std::string>& words);
int runSweepCommand(const std::vector<std::string>& words);
int runRunCommand(const std::vector<std::string>& words);

}  // namespace susp
