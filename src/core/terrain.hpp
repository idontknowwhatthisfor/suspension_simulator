// The ground described by a terrain file.
#pragma once

#include <limits>
#include <memory>
#include <vector>

#include "core/diagnostics.hpp"
#include "core/ground.hpp"
#include "core/mesh_file.hpp"
#include "core/terrain_spec.hpp"

namespace susp {

// One term of the height sum.
class HeightLayer {
 public:
  virtual ~HeightLayer() = default;
  virtual double height(double x, double y) const = 0;
  // Outside this stretch of road the layer is zero, so it can be skipped.
  double from = -std::numeric_limits<double>::infinity();
  double to = std::numeric_limits<double>::infinity();
};

class Terrain : public Ground {
 public:
  // Reads any files the terrain refers to. Returns null if there were errors.
  static std::shared_ptr<const Terrain> build(const TerrainSpec& spec, Diagnostics& diag);

  double height(double x, double y) const override;
  std::optional<double> raycast(const Vec3& from, const Vec3& direction, double reach) const override;
  double frictionAt(const Vec3& point) const override;

  const TerrainSpec& spec() const { return spec_; }
  const MeshSearch* models() const { return models_.get(); }  // null when there are none

 private:
  explicit Terrain(TerrainSpec spec) : spec_(std::move(spec)) {}

  TerrainSpec spec_;
  std::vector<std::unique_ptr<HeightLayer>> layers_;
  std::unique_ptr<MeshSearch> models_;
};

}  // namespace susp
