// Opens the files named on the command line.
#pragma once

#include <optional>
#include <string>

#include "core/diagnostics.hpp"
#include "core/suspension_spec.hpp"
#include "core/terrain_spec.hpp"
#include "core/yaml_reader.hpp"

namespace susp {

// Opens a file, or a built-in template when no such file exists and a template
// has that name. `kind` narrows the templates searched ("" for any).
std::optional<YamlDocument> openInput(const std::string& argument, const std::string& kind,
                                      Diagnostics& diag);

}  // namespace susp
