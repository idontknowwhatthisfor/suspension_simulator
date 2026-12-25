#include "core/templates.hpp"

#include <algorithm>

namespace susp {

std::string Template::summary() const {
  if (text.rfind("# ", 0) != 0) return "";
  return text.substr(2, text.find('\n') - 2);
}

const Template* findTemplate(const std::string& kind, const std::string& name) {
  for (const auto& t : embeddedTemplates()) {
    if (t.kind == kind && t.name == name) return &t;
  }
  return nullptr;
}

std::vector<std::string> templateKinds() {
  std::vector<std::string> out;
  for (const auto& t : embeddedTemplates()) {
    if (std::find(out.begin(), out.end(), t.kind) == out.end()) out.push_back(t.kind);
  }
  return out;
}

std::vector<std::string> templateNames(const std::string& kind) {
  std::vector<std::string> out;
  for (const auto& t : embeddedTemplates()) {
    if (t.kind == kind) out.push_back(t.name);
  }
  return out;
}

}  // namespace susp
