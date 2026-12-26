#include "core/terrain_loader.hpp"

#include <filesystem>

namespace susp {

namespace {

const std::vector<std::string> kLayerTypes{"iso8608", "bump",  "half_round", "step",    "slope",     "side_slope", "sine",
                                           "pothole", "ditch", "rocks",      "boulder", "heightmap", "profile",    "mesh"};

class Loader {
 public:
  Loader(const YamlDocument& doc, Diagnostics& diag) : doc_(doc), diag_(diag) {}

  std::optional<TerrainSpec> run() {
    const int errorsBefore = diag_.errorCount();
    spec_.file = doc_.name;
    MapReader root(doc_.root, "terrain file", doc_.name, diag_);
    readHeader(root, "terrain");
    spec_.name = root.text("name", "terrain");
    if (root.has("size")) {
      MapReader size(root.child("size"), "size", doc_.name, diag_);
      spec_.length = size.requireNumber("length", "m", Range::Positive);
      spec_.width = size.requireNumber("width", "m", Range::Positive);
      size.finish();
    } else {
      root.error("missing 'size', e.g. size: {length: 200, width: 10}");
    }
    spec_.startX = root.number("start_x", std::min(5.0, 0.25 * spec_.length), Range::NonNegative);
    if (spec_.startX > spec_.length) root.errorAt("start_x", "'start_x' is beyond the end");
    if (root.has("default_surface")) {
      MapReader surface(root.child("default_surface"), "default_surface", doc_.name, diag_);
      spec_.friction = surface.number("friction", spec_.friction, Range::NonNegative);
      surface.finish();
    }
    readLayers(root);
    readPatches(root);
    root.finish();
    if (diag_.errorCount() != errorsBefore) return std::nullopt;
    return spec_;
  }

 private:
  void readLayers(MapReader& root) {
    const YAML::Node list = root.child("layers");
    if (!list.IsDefined() || list.IsNull()) return;  // flat ground
    if (!list.IsSequence()) {
      root.errorAt("layers", "'layers' must be a list");
      return;
    }
    int index = 0;
    for (const auto& node : list) {
      MapReader map(node, "layer " + std::to_string(++index), doc_.name, diag_);
      if (!map.valid()) continue;
      const std::string type = map.requireText("type");
      if (!type.empty()) map.rename("layer " + std::to_string(index) + " (" + type + ")");
      LayerSpec layer;
      layer.typeName = type;
      layer.line = map.line();
      if (type == "iso8608") layer.shape = readRoughness(map);
      else if (type == "bump") layer.shape = readBump(map);
      else if (type == "half_round") layer.shape = readHalfRound(map);
      else if (type == "step") layer.shape = readStep(map);
      else if (type == "slope") layer.shape = readSlope(map);
      else if (type == "side_slope") layer.shape = readSideSlope(map);
      else if (type == "sine") layer.shape = readSine(map);
      else if (type == "pothole") layer.shape = readPothole(map);
      else if (type == "ditch") layer.shape = readDitch(map);
      else if (type == "rocks") layer.shape = readRocks(map);
      else if (type == "boulder") layer.shape = readBoulder(map);
      else if (type == "heightmap") layer.shape = readHeightmap(map);
      else if (type == "profile") layer.shape = readProfile(map);
      else if (type == "mesh") layer.shape = readMesh(map);
      else {
        if (!type.empty()) {
          map.errorAt("type", "unknown layer type '" + type + "'" + didYouMean(type, kLayerTypes) +
                                  "; the types are " + joinNames(kLayerTypes));
        }
        continue;
      }
      map.finish();
      spec_.layers.push_back(layer);
    }
  }

  double readX(MapReader& map) {
    const double x = map.requireNumber("x", "m");
    if (map.has("x") && (x < 0 || x > spec_.length)) {
      map.warningAt("x", "it starts at x = " + map.text("x", "") + " m, outside the terrain");
    }
    return x;
  }

  unsigned readSeed(MapReader& map) {
    const double seed = map.number("seed", 1, Range::NonNegative);
    if (seed == std::floor(seed) && seed <= 4294967295.0) return static_cast<unsigned>(seed);
    map.errorAt("seed", "'seed' must be a whole number");
    return 1;
  }

  RoughnessLayer readRoughness(MapReader& map) {
    RoughnessLayer s;
    const std::string c = map.requireText("class");
    if (c.size() == 1 && c[0] >= 'A' && c[0] <= 'H') {
      s.roadClass = c[0];
    } else if (!c.empty()) {
      map.errorAt("class", "'class' must be a letter from A (very good road) to H (very poor)");
    }
    s.seed = readSeed(map);
    s.x = map.number("x", 0, Range::NonNegative);
    s.length = map.number("length", 0, Range::Positive);
    return s;
  }
  BumpLayer readBump(MapReader& map) {
    BumpLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.height = map.requireNumber("height", "m");
    s.y = map.number("y", 0);
    s.width = map.number("width", 0, Range::Positive);
    return s;
  }
  HalfRoundLayer readHalfRound(MapReader& map) {
    HalfRoundLayer s;
    s.x = readX(map);
    s.radius = map.requireNumber("radius", "m, which is also its height", Range::Positive);
    s.y = map.number("y", 0);
    s.width = map.number("width", 0, Range::Positive);
    return s;
  }
  StepLayer readStep(MapReader& map) {
    StepLayer s;
    s.x = readX(map);
    s.height = map.requireNumber("height", "m, negative for a drop");
    s.ramp = map.number("ramp", s.ramp, Range::Positive);
    return s;
  }
  SlopeLayer readSlope(MapReader& map) {
    SlopeLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.angle = map.requireNumber("angle", "degrees, positive uphill") * kDeg;
    if (std::abs(s.angle) > 60 * kDeg) map.errorAt("angle", "'angle' must be between -60 and 60 degrees");
    return s;
  }
  SideSlopeLayer readSideSlope(MapReader& map) {
    SideSlopeLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.angle = map.requireNumber("angle", "degrees, positive with the left side higher") * kDeg;
    if (std::abs(s.angle) > 60 * kDeg) map.errorAt("angle", "'angle' must be between -60 and 60 degrees");
    return s;
  }
  RocksLayer readRocks(MapReader& map) {
    RocksLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.y = map.number("y", 0);
    s.width = map.number("width", 0, Range::Positive);
    if (const auto size = map.numbers("size", 2, true)) {
      s.smallest = (*size)[0];
      s.largest = (*size)[1];
      if (s.smallest < 0.05 || s.smallest > s.largest) {
        map.errorAt("size", "'size' must be [smallest, largest] in m across, from 0.05 up");
      } else if (s.largest > 0.9 * std::min(s.length, s.width > 0 ? s.width : spec_.width)) {
        map.errorAt("size", "the largest rocks do not fit in this layer");
      }
    }
    s.cover = map.number("cover", s.cover, Range::Positive);
    if (s.cover > 0.9) map.errorAt("cover", "'cover' is the share of the ground under rocks, up to 0.9");
    s.friction = map.number("friction", s.friction, Range::NonNegative);
    s.seed = readSeed(map);
    return s;
  }
  BoulderLayer readBoulder(MapReader& map) {
    BoulderLayer s;
    s.x = readX(map);
    s.y = map.number("y", 0);
    s.size = map.requireNumber("size", "m across", Range::Positive);
    s.height = map.number("height", 0.5 * s.size, Range::Positive);
    s.friction = map.number("friction", s.friction, Range::NonNegative);
    s.seed = readSeed(map);
    return s;
  }
  SineLayer readSine(MapReader& map) {
    SineLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.amplitude = map.requireNumber("amplitude", "m", Range::NonNegative);
    s.wavelength = map.requireNumber("wavelength", "m", Range::Positive);
    s.sidePhase = map.number("side_phase", 0) * kDeg;
    return s;
  }
  PotholeLayer readPothole(MapReader& map) {
    PotholeLayer s;
    s.x = readX(map);
    s.y = map.number("y", 0);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.width = map.requireNumber("width", "m", Range::Positive);
    s.depth = map.requireNumber("depth", "m", Range::Positive);
    s.edge = map.number("edge", s.edge, Range::Positive);
    if (s.edge > 0.5 * std::min(s.length, s.width)) {
      map.errorAt("edge", "'edge' cannot be more than half the hole's length or width");
    }
    return s;
  }
  DitchLayer readDitch(MapReader& map) {
    DitchLayer s;
    s.x = readX(map);
    s.length = map.requireNumber("length", "m", Range::Positive);
    s.depth = map.requireNumber("depth", "m", Range::Positive);
    return s;
  }
  HeightmapLayer readHeightmap(MapReader& map) {
    HeightmapLayer s;
    s.file = readPath(map);
    s.x = readX(map);
    s.length = map.number("length", 0, Range::Positive);
    s.y = map.number("y", 0);
    s.width = map.number("width", 0, Range::Positive);
    s.maxHeight = map.requireNumber("max_height", "m");
    return s;
  }
  ProfileLayer readProfile(MapReader& map) {
    ProfileLayer s;
    s.file = readPath(map);
    s.x = map.number("x", 0, Range::NonNegative);
    return s;
  }
  MeshLayer readMesh(MapReader& map) {
    MeshLayer s;
    s.file = readPath(map);
    if (const auto p = map.vec3("position", true)) s.position = *p;
    s.yaw = map.number("yaw", 0) * kDeg;
    s.scale = map.number("scale", 1, Range::Positive);
    const std::string up = map.text("up", "z");
    if (up != "z" && up != "y") map.errorAt("up", "'up' must be z or y");
    s.yUp = up == "y";
    return s;
  }

  std::string readPath(MapReader& map) {
    const std::string value = map.requireText("file");
    if (value.empty()) return "";
    std::filesystem::path path(value);
    if (path.is_relative()) path = std::filesystem::path(doc_.name).parent_path() / path;
    std::error_code ec;
    if (!std::filesystem::is_regular_file(path, ec)) {
      map.errorAt("file", "cannot find '" + path.string() + "'");
    }
    return path.string();
  }

  void readPatches(MapReader& root) {
    const YAML::Node list = root.child("patches");
    if (!list.IsDefined() || list.IsNull()) return;
    if (!list.IsSequence()) {
      root.errorAt("patches", "'patches' must be a list");
      return;
    }
    int index = 0;
    for (const auto& node : list) {
      MapReader map(node, "patch " + std::to_string(++index), doc_.name, diag_);
      if (!map.valid()) continue;
      FrictionPatch p;
      p.xMin = 0;
      p.xMax = spec_.length;
      p.yMin = -0.5 * spec_.width;
      p.yMax = 0.5 * spec_.width;
      if (const auto x = map.numbers("x", 2, true)) p.xMin = (*x)[0], p.xMax = (*x)[1];
      if (const auto y = map.numbers("y", 2, false)) p.yMin = (*y)[0], p.yMax = (*y)[1];
      if (p.xMin >= p.xMax) map.errorAt("x", "'x' must be [start, end] with start before end");
      if (p.yMin >= p.yMax) map.errorAt("y", "'y' must be [right, left] with the smaller number first");
      p.friction = map.requireNumber("friction", "0 to about 1", Range::NonNegative);
      map.finish();
      spec_.patches.push_back(p);
    }
  }

  const YamlDocument& doc_;
  Diagnostics& diag_;
  TerrainSpec spec_;
};

}  // namespace

std::optional<TerrainSpec> loadTerrain(const YamlDocument& doc, Diagnostics& diag) {
  return Loader(doc, diag).run();
}

}  // namespace susp
