// The starter files compiled into the program (see templates/ in the source).
#pragma once

#include <string>
#include <vector>

namespace susp {

struct Template {
  std::string kind;  // "suspension", "terrain", ...
  std::string name;
  std::string text;

  std::string summary() const;  // the text of the first comment line
};

const std::vector<Template>& embeddedTemplates();
const Template* findTemplate(const std::string& kind, const std::string& name);
std::vector<std::string> templateKinds();
std::vector<std::string> templateNames(const std::string& kind);

}  // namespace susp
