// Boulders: what shape they have and where they lie.
#pragma once

#include <vector>

#include "core/terrain_spec.hpp"

namespace susp {

// A block with flat faces and worn edges, partly buried. Its surface is the
// lowest of several sloping planes, and it fits in a circle `size` across. The
// same seed always gives the same shape.
class Boulder {
 public:
  Boulder(double x, double y, double size, double height, unsigned seed);

  // Above the ground around it. Zero or less beyond its foot.
  double height(double x, double y) const;

  double x() const { return x_; }
  double y() const { return y_; }
  double reach() const { return reach_; }  // m from its middle to the farthest it can extend
  double shade() const { return shade_; }  // 0 to 1, to tell it from its neighbours in a picture

 private:
  struct Face {
    double height, dx, dy;  // in the middle, and its change per metre along x and y
  };
  double x_, y_, reach_, worn_, shade_;
  std::vector<Face> faces_;
};

// The rocks of a layer. Those of a field lie close together, with small ones in
// the gaps between large ones.
std::vector<Boulder> layRocks(const RocksLayer& layer, double terrainWidth);
std::vector<Boulder> layRocks(const BoulderLayer& layer);

}  // namespace susp
