#pragma once

#include <optional>

#include "core/diagnostics.hpp"
#include "core/terrain_spec.hpp"
#include "core/yaml_reader.hpp"

namespace susp {

// Reads and checks a terrain file. Paths inside it are resolved relative to
// the file's own folder. Returns nullopt if there were errors.
std::optional<TerrainSpec> loadTerrain(const YamlDocument& doc, Diagnostics& diag);

}  // namespace susp
