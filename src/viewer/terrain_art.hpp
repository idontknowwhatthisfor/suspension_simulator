// Draws a terrain from the same height function the wheels feel.
#pragma once

#include <vector>

#include "core/terrain.hpp"
#include "viewer/render.hpp"

namespace susp {

class TerrainArt {
 public:
  // Null draws plain flat ground.
  explicit TerrainArt(const Terrain* terrain);
  ~TerrainArt();
  TerrainArt(const TerrainArt&) = delete;
  TerrainArt& operator=(const TerrainArt&) = delete;

  // Draws the parts within `range` metres of x = `around`.
  void draw(Renderer& r, double around, double range, const std::vector<GroundShadow>& shadows) const;

 private:
  struct Piece {
    double xMin, xMax;
    Mesh mesh;
  };
  std::vector<Piece> ground_;
  std::vector<Mesh> models_;
};

}  // namespace susp
