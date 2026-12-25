#include "cli/input.hpp"

#include <filesystem>

#include "core/templates.hpp"

namespace susp {

std::optional<YamlDocument> openInput(const std::string& argument, const std::string& kind,
                                      Diagnostics& diag) {
  std::error_code ec;
  if (std::filesystem::exists(argument, ec)) return YamlDocument::fromFile(argument, diag);

  std::vector<std::string> names;
  for (const auto& t : embeddedTemplates()) {
    if (!kind.empty() && t.kind != kind) continue;
    if (t.name == argument) return YamlDocument::fromText(t.text, "template:" + t.name, diag);
    names.push_back(t.name);
  }
  diag.error(argument, 0,
             "no file with this name, and no built-in " + (kind.empty() ? "" : kind + " ") +
                 "template either" + didYouMean(argument, names));
  return std::nullopt;
}

}  // namespace susp
