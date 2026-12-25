#pragma once

#include <optional>

#include "core/diagnostics.hpp"
#include "core/vehicle_spec.hpp"
#include "core/yaml_reader.hpp"

namespace susp {

// Reads a vehicle file and the suspension files it names. Those may be paths,
// relative to the vehicle file, or built-in templates.
std::optional<VehicleSpec> loadVehicle(const YamlDocument& doc, Diagnostics& diag);

std::optional<ManeuverSpec> loadManeuver(const YamlDocument& doc, Diagnostics& diag);

}  // namespace susp
