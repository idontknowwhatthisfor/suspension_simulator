// What a terrain file says, after checking. Lengths are in metres.
// See docs/terrain-format.md for the file format itself.
#pragma once

#include <string>
#include <variant>
#include <vector>

#include "core/math.hpp"

namespace susp {

// Every layer: x is where the feature starts, y is its centre-line. A width
// of 0 means the full width of the terrain.

struct RoughnessLayer {  // random road surface with an ISO 8608 spectrum
  char roadClass = 'C';  // A (very good) to H (very poor)
  unsigned seed = 1;
  double x = 0, length = 0;  // length 0: to the end
};
struct BumpLayer {
  double x = 0, length = 0, height = 0, y = 0, width = 0;
};
struct HalfRoundLayer {  // half a cylinder across the road, a standard test obstacle
  double x = 0, radius = 0, y = 0, width = 0;
};
struct StepLayer {
  double x = 0, height = 0;
  double ramp = 0.02;  // distance over which it rises
};
struct SlopeLayer {
  double x = 0, length = 0;
  double angle = 0;  // rad, positive uphill
};
struct SideSlopeLayer {  // tilts the ground sideways about the centre-line
  double x = 0, length = 0;
  double angle = 0;  // rad, positive with the left side higher
};
struct SineLayer {
  double x = 0, length = 0, amplitude = 0, wavelength = 1;
  double sidePhase = 0;  // rad, how far the left side is ahead of the right
};
struct PotholeLayer {
  double x = 0, length = 0, depth = 0, y = 0, width = 0;
  double edge = 0.05;  // width of the sloping rim
};
struct DitchLayer {
  double x = 0, length = 0, depth = 0;
};
struct RocksLayer {  // boulders lying close together
  double x = 0, length = 0, y = 0, width = 0;
  double smallest = 0, largest = 0;  // m across
  double cover = 0.6;                // share of the ground they hide
  double friction = 0.9;             // of the rock itself
  unsigned seed = 1;
};
struct BoulderLayer {  // a single rock
  double x = 0, y = 0, size = 0, height = 0;  // m
  double friction = 0.9;
  unsigned seed = 1;
};
struct HeightmapLayer {  // grayscale image: black = 0, white = maxHeight
  std::string file;
  double x = 0, length = 0, y = 0, width = 0, maxHeight = 0;  // length 0: from the image shape
};
struct ProfileLayer {  // CSV: x, height  or  x, left height, right height
  std::string file;
  double x = 0;
};
struct MeshLayer {  // OBJ model, may have overhangs
  std::string file;
  Vec3 position = Vec3::Zero();
  double yaw = 0;  // rad
  double scale = 1;
  bool yUp = false;  // the model uses y as its up axis
};

using LayerShape =
    std::variant<RoughnessLayer, BumpLayer, HalfRoundLayer, StepLayer, SlopeLayer, SideSlopeLayer, SineLayer,
                 PotholeLayer, DitchLayer, RocksLayer, BoulderLayer, HeightmapLayer, ProfileLayer, MeshLayer>;

struct LayerSpec {
  LayerShape shape;
  std::string typeName;
  int line = 0;
};

struct FrictionPatch {
  double xMin = 0, xMax = 0, yMin = 0, yMax = 0;
  double friction = 1;
};

struct TerrainSpec {
  std::string file;
  std::string name;
  double length = 100;  // x runs from 0 to length
  double width = 10;    // y runs from -width/2 to width/2
  double startX = 5;    // where the front wheels begin
  double friction = 0.9;
  std::vector<LayerSpec> layers;
  std::vector<FrictionPatch> patches;
};

}  // namespace susp
