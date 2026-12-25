// A thin layer over yaml-cpp that reports problems with file and line, and
// flags keys nobody asked for (usually typos) instead of ignoring them.
#pragma once

#include <yaml-cpp/yaml.h>

#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "core/diagnostics.hpp"
#include "core/math.hpp"

namespace susp {

struct YamlDocument {
  YAML::Node root;
  std::string name;  // shown in messages; the path, for a file on disk

  static std::optional<YamlDocument> fromFile(const std::string& path, Diagnostics& diag);
  static std::optional<YamlDocument> fromText(const std::string& text, const std::string& name,
                                              Diagnostics& diag);
};

int lineOf(const YAML::Node& node);  // 1-based, 0 if unknown

enum class Range { Any, Positive, NonNegative };

// Reads one YAML map. Ask for every key the map may contain, then call
// finish(), which reports any key that was never asked for.
class MapReader {
 public:
  // `what` names the map in messages, e.g. "joint 'link2'".
  MapReader(const YAML::Node& node, std::string what, std::string file, Diagnostics& diag);

  bool valid() const { return valid_; }  // false when the node is not a map
  bool has(const std::string& key);
  YAML::Node child(const std::string& key);  // undefined node when missing
  int line() const { return line_; }
  int lineOfKey(const std::string& key);
  const std::string& what() const { return what_; }
  void rename(std::string what) { what_ = std::move(what); }

  double number(const std::string& key, double fallback, Range range = Range::Any);
  double requireNumber(const std::string& key, const std::string& unit, Range range = Range::Any);
  bool boolean(const std::string& key, bool fallback);
  std::string text(const std::string& key, const std::string& fallback);
  std::string requireText(const std::string& key);
  // A list of exactly `count` numbers; nullopt when missing or malformed.
  std::optional<std::vector<double>> numbers(const std::string& key, size_t count, bool required);
  std::optional<Vec3> vec3(const std::string& key, bool required);
  // A list of exactly `count` names.
  std::optional<std::vector<std::string>> names(const std::string& key, size_t count,
                                                bool required);

  void error(const std::string& message);                          // at the map's line
  void errorAt(const std::string& key, const std::string& message);  // at a key's line
  void warningAt(const std::string& key, const std::string& message);
  void finish();

 private:
  YAML::Node find(const std::string& key);
  bool checkRange(const std::string& key, double value, Range range);

  YAML::Node node_;
  std::string what_;
  std::string file_;
  Diagnostics& diag_;
  bool valid_ = false;
  int line_ = 0;
  std::vector<std::string> known_;
};

// Parses a scalar as a finite number.
std::optional<double> parseNumber(const YAML::Node& node);

// Names in files may use letters, digits, _ and -.
bool isUsableName(const std::string& name);

// Checks `version: 1` and reads `kind:`, which must match when present.
void readHeader(MapReader& map, const std::string& expectedKind);

// Works out what a file describes: "suspension", "terrain", "vehicle",
// "maneuver", or "" when it is not recognisable.
std::string detectKind(const YamlDocument& doc);

}  // namespace susp
