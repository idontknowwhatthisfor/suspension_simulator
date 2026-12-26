// The ground described by a terrain file.
#pragma once

#include <limits>
#include <memory>
#include <vector>

#include "core/diagnostics.hpp"
#include "core/ground.hpp"
#include "core/mesh_file.hpp"
#include "core/rocks.hpp"
#include "core/terrain_spec.hpp"

namespace susp {

// One term of the height sum.
class HeightLayer {
 public:
  virtual ~HeightLayer() = default;
  virtual double height(double x, double y) const = 0;
  // Friction of what this layer puts on the ground here, if it has its own.
  virtual std::optional<double> frictionAt(double, double) const { return std::nullopt; }
  virtual const std::vector<Boulder>* boulders() const { return nullptr; }
  // Outside this stretch of road the layer is zero, so it can be skipped.
  double from = -std::numeric_limits<double>::infinity();
  double to = std::numeric_limits<double>::infinity();
};

class Terrain : public Ground {
 public:
  // Reads any files the terrain refers to. Returns null if there were errors.
  static std::shared_ptr<const Terrain> build(const TerrainSpec& spec, Diagnostics& diag);

  double height(double x, double y) const override;
  // The ground that rocks lie on.
  double heightWithoutRocks(double x, double y) const;
  double frictionWithoutRocks(double x, double y) const;
  std::optional<double> raycast(const Vec3& from, const Vec3& direction, double reach) const override;
  double frictionAt(const Vec3& point) const override;

  const TerrainSpec& spec() const { return spec_; }
  const MeshSearch* models() const { return models_.get(); }  // null when there are none
  std::vector<const Boulder*> boulders() const;

 private:
  explicit Terrain(TerrainSpec spec) : spec_(std::move(spec)) {}
  double total(double x, double y, bool withRocks) const;   // height of all layers
  std::optional<double> patchAt(double x, double y) const;  // friction of the topmost patch

  TerrainSpec spec_;
  std::vector<std::unique_ptr<HeightLayer>> layers_;
  std::unique_ptr<MeshSearch> models_;
};

}  // namespace susp
