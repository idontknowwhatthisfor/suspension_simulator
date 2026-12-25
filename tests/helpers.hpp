#pragma once

#include <catch2/catch_test_macros.hpp>
#include <string>

#include "core/suspension_loader.hpp"
#include "core/templates.hpp"
#include "core/terrain_loader.hpp"

namespace susp::test {

inline std::string templateText(const std::string& kind, const std::string& name) {
  const Template* t = findTemplate(kind, name);
  REQUIRE(t != nullptr);
  return t->text;
}

// `text` with the first `from` replaced by `to`; fails the test if it is absent.
inline std::string edited(std::string text, const std::string& from, const std::string& to) {
  const size_t at = text.find(from);
  INFO("looking for: " << from);
  REQUIRE(at != std::string::npos);
  return text.replace(at, from.size(), to);
}

// 1-based line on which `needle` first appears.
inline int lineContaining(const std::string& text, const std::string& needle) {
  const size_t at = text.find(needle);
  INFO("looking for: " << needle);
  REQUIRE(at != std::string::npos);
  return 1 + static_cast<int>(std::count(text.begin(), text.begin() + static_cast<long>(at), '\n'));
}

inline SuspensionSpec suspension(const std::string& text) {
  Diagnostics diag;
  const auto doc = YamlDocument::fromText(text, "test.yaml", diag);
  REQUIRE(doc);
  const auto spec = loadSuspension(*doc, diag);
  INFO(diag.toString());
  REQUIRE(spec);
  return *spec;
}

inline SuspensionSpec suspensionTemplate(const std::string& name) {
  return suspension(templateText("suspension", name));
}

inline TerrainSpec terrain(const std::string& text, const std::string& name = "test.yaml") {
  Diagnostics diag;
  const auto doc = YamlDocument::fromText(text, name, diag);
  REQUIRE(doc);
  const auto spec = loadTerrain(*doc, diag);
  INFO(diag.toString());
  REQUIRE(spec);
  return *spec;
}

}  // namespace susp::test
