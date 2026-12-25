#pragma once

#include <optional>

#include "core/diagnostics.hpp"
#include "core/suspension_spec.hpp"
#include "core/yaml_reader.hpp"

namespace susp {

// Reads and checks a suspension file. Problems go to `diag`; returns nullopt
// if any of them is an error.
std::optional<SuspensionSpec> loadSuspension(const YamlDocument& doc, Diagnostics& diag);

// Reads the value of a `tire:` key: a preset name, or a map that starts from a
// preset and overrides some of its numbers.
TireSpec readTire(const YAML::Node& node, const std::string& file, Diagnostics& diag);

std::vector<std::string> tirePresetNames();

}  // namespace susp
