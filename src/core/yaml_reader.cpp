#include "core/yaml_reader.hpp"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <iterator>

namespace susp {

int lineOf(const YAML::Node& node) {
  if (!node.IsDefined()) return 0;
  const YAML::Mark mark = node.Mark();
  return mark.is_null() ? 0 : mark.line + 1;
}

std::optional<YamlDocument> YamlDocument::fromText(const std::string& text,
                                                   const std::string& name, Diagnostics& diag) {
  try {
    YamlDocument doc{YAML::Load(text), name};
    if (!doc.root.IsMap()) {
      diag.error(name, 0, text.find_first_not_of(" \t\r\n") == std::string::npos
                              ? "the file is empty"
                              : "expected 'key: value' lines at the top level");
      return std::nullopt;
    }
    return doc;
  } catch (const YAML::Exception& e) {
    diag.error(name, e.mark.is_null() ? 0 : e.mark.line + 1, "not valid YAML: " + e.msg);
    return std::nullopt;
  }
}

std::optional<YamlDocument> YamlDocument::fromFile(const std::string& path, Diagnostics& diag) {
  std::error_code ec;
  if (!std::filesystem::exists(path, ec)) {
    diag.error(path, 0, "no such file");
    return std::nullopt;
  }
  std::ifstream in(path, std::ios::binary);
  if (std::filesystem::is_directory(path, ec) || !in) {
    diag.error(path, 0, "cannot read this as a file");
    return std::nullopt;
  }
  const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  return fromText(text, path, diag);
}

std::optional<double> parseNumber(const YAML::Node& node) {
  if (!node.IsDefined() || !node.IsScalar()) return std::nullopt;
  double value = 0;
  if (!YAML::convert<double>::decode(node, value) || !std::isfinite(value)) return std::nullopt;
  return value;
}

MapReader::MapReader(const YAML::Node& node, std::string what, std::string file, Diagnostics& diag)
    : node_(node), what_(std::move(what)), file_(std::move(file)), diag_(diag) {
  line_ = lineOf(node);
  valid_ = node.IsDefined() && node.IsMap();
  if (!valid_) {
    diag_.error(file_, line_, what_ + ": expected a set of 'key: value' pairs");
    return;
  }
  // yaml-cpp silently keeps the first of two equal keys; that hides mistakes.
  std::vector<std::string> seen;
  for (const auto& item : node_) {
    const std::string key = item.first.IsScalar() ? item.first.Scalar() : "";
    if (std::find(seen.begin(), seen.end(), key) != seen.end()) {
      diag_.error(file_, lineOf(item.first), what_ + ": '" + key + "' is given twice");
    }
    seen.push_back(key);
  }
}

YAML::Node MapReader::find(const std::string& key) {
  if (std::find(known_.begin(), known_.end(), key) == known_.end()) known_.push_back(key);
  if (!valid_) return YAML::Node(YAML::NodeType::Undefined);
  for (const auto& item : node_) {
    if (item.first.IsScalar() && item.first.Scalar() == key) return item.second;
  }
  return YAML::Node(YAML::NodeType::Undefined);
}

bool MapReader::has(const std::string& key) { return find(key).IsDefined(); }
YAML::Node MapReader::child(const std::string& key) { return find(key); }

int MapReader::lineOfKey(const std::string& key) {
  if (valid_) {
    for (const auto& item : node_) {
      if (item.first.IsScalar() && item.first.Scalar() == key) return lineOf(item.first);
    }
  }
  return line_;
}

void MapReader::error(const std::string& message) {
  diag_.error(file_, line_, what_ + ": " + message);
}
void MapReader::errorAt(const std::string& key, const std::string& message) {
  diag_.error(file_, lineOfKey(key), what_ + ": " + message);
}
void MapReader::warningAt(const std::string& key, const std::string& message) {
  diag_.warning(file_, lineOfKey(key), what_ + ": " + message);
}

bool MapReader::checkRange(const std::string& key, double value, Range range) {
  if (range == Range::Positive && value <= 0) {
    errorAt(key, "'" + key + "' must be greater than zero");
    return false;
  }
  if (range == Range::NonNegative && value < 0) {
    errorAt(key, "'" + key + "' cannot be negative");
    return false;
  }
  return true;
}

double MapReader::number(const std::string& key, double fallback, Range range) {
  const YAML::Node n = find(key);
  if (!n.IsDefined()) return fallback;
  const auto value = parseNumber(n);
  if (!value) {
    errorAt(key, "'" + key + "' must be a number" +
                     (n.IsScalar() && !n.Scalar().empty() ? ", not '" + n.Scalar() + "'" : ""));
    return fallback;
  }
  return checkRange(key, *value, range) ? *value : fallback;
}

double MapReader::requireNumber(const std::string& key, const std::string& unit, Range range) {
  if (!has(key)) {
    if (valid_) error("missing '" + key + "'" + (unit.empty() ? "" : " (" + unit + ")"));
    return 1.0;  // any harmless value; the error stops the run
  }
  return number(key, 1.0, range);
}

bool MapReader::boolean(const std::string& key, bool fallback) {
  const YAML::Node n = find(key);
  if (!n.IsDefined()) return fallback;
  bool value = fallback;
  if (!n.IsScalar() || !YAML::convert<bool>::decode(n, value)) {
    errorAt(key, "'" + key + "' must be true or false");
    return fallback;
  }
  return value;
}

std::string MapReader::text(const std::string& key, const std::string& fallback) {
  const YAML::Node n = find(key);
  if (!n.IsDefined()) return fallback;
  if (!n.IsScalar() || n.Scalar().empty()) {
    errorAt(key, "'" + key + "' must be a single name or word");
    return fallback;
  }
  return n.Scalar();
}

std::string MapReader::requireText(const std::string& key) {
  if (!has(key)) {
    if (valid_) error("missing '" + key + "'");
    return "";
  }
  return text(key, "");
}

std::optional<std::vector<double>> MapReader::numbers(const std::string& key, size_t count,
                                                      bool required) {
  const YAML::Node n = find(key);
  const std::string shape = "a list of " + std::to_string(count) + " numbers";
  if (!n.IsDefined()) {
    if (required && valid_) error("missing '" + key + "' (" + shape + ")");
    return std::nullopt;
  }
  std::vector<double> values;
  if (n.IsSequence()) {
    for (const auto& item : n) {
      const auto v = parseNumber(item);
      if (!v) break;
      values.push_back(*v);
    }
  }
  if (!n.IsSequence() || n.size() != count || values.size() != count) {
    errorAt(key, "'" + key + "' must be " + shape);
    return std::nullopt;
  }
  return values;
}

std::optional<Vec3> MapReader::vec3(const std::string& key, bool required) {
  const auto v = numbers(key, 3, required);
  if (!v) return std::nullopt;
  return Vec3((*v)[0], (*v)[1], (*v)[2]);
}

std::optional<std::vector<std::string>> MapReader::names(const std::string& key, size_t count,
                                                         bool required) {
  const YAML::Node n = find(key);
  const std::string shape = "a list of " + std::to_string(count) + " names";
  if (!n.IsDefined()) {
    if (required && valid_) error("missing '" + key + "' (" + shape + ")");
    return std::nullopt;
  }
  std::vector<std::string> out;
  if (n.IsSequence()) {
    for (const auto& item : n) {
      if (item.IsScalar() && !item.Scalar().empty()) out.push_back(item.Scalar());
    }
  }
  if (!n.IsSequence() || n.size() != count || out.size() != count) {
    errorAt(key, "'" + key + "' must be " + shape);
    return std::nullopt;
  }
  return out;
}

void MapReader::finish() {
  if (!valid_) return;
  for (const auto& item : node_) {
    const std::string key = item.first.IsScalar() ? item.first.Scalar() : "";
    if (std::find(known_.begin(), known_.end(), key) != known_.end()) continue;
    // Suggest only keys that are not already present.
    std::vector<std::string> unused;
    for (const auto& k : known_) {
      if (!has(k)) unused.push_back(k);
    }
    diag_.error(file_, lineOf(item.first),
                what_ + ": unknown key '" + key + "'" + didYouMean(key, unused));
  }
}

bool isUsableName(const std::string& name) {
  return !name.empty() && std::all_of(name.begin(), name.end(), [](unsigned char c) {
    return std::isalnum(c) || c == '_' || c == '-';
  });
}

void readHeader(MapReader& map, const std::string& expectedKind) {
  const double version = map.number("version", 1);
  if (version != 1) map.errorAt("version", "only version 1 files are supported");
  const std::string kind = map.text("kind", expectedKind);
  if (kind != expectedKind) {
    map.errorAt("kind", "this is a " + kind + " file, but a " + expectedKind + " file is needed");
  }
}

std::string detectKind(const YamlDocument& doc) {
  const auto has = [&](const char* key) {
    for (const auto& item : doc.root) {
      if (item.first.IsScalar() && item.first.Scalar() == key) return true;
    }
    return false;
  };
  if (has("kind") && doc.root["kind"].IsScalar()) return doc.root["kind"].Scalar();
  if (has("axles")) return "vehicle";
  if (has("joints") || has("points")) return "suspension";
  if (has("layers") || has("size")) return "terrain";
  return "";
}

}  // namespace susp
