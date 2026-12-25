#include <cstdio>

#include "cli/args.hpp"
#include "cli/commands.hpp"
#include "core/diagnostics.hpp"
#include "core/templates.hpp"

namespace susp {

int runTemplateCommand(const std::vector<std::string>& words) {
  const Args args(words, {}, {});
  const auto& p = args.positional();

  if (p.empty()) {
    for (const auto& kind : templateKinds()) {
      std::printf("%s\n", kind.c_str());
      for (const auto& t : embeddedTemplates()) {
        if (t.kind == kind) std::printf("  %-18s %s\n", t.name.c_str(), t.summary().c_str());
      }
      std::printf("\n");
    }
    std::printf("Save one to a file to edit it:\n"
                "  susp_sim template suspension double_wishbone > my_car.yaml\n");
    return 0;
  }

  const std::vector<std::string> names = templateNames(p[0]);
  if (names.empty()) {
    throw UsageError("there are no '" + p[0] + "' templates" + didYouMean(p[0], templateKinds()) +
                     "; the kinds are " + joinNames(templateKinds()));
  }
  if (p.size() != 2) {
    throw UsageError("say which " + p[0] + " template: " + joinNames(names));
  }
  const Template* t = findTemplate(p[0], p[1]);
  if (!t) {
    throw UsageError("there is no " + p[0] + " template called '" + p[1] + "'" +
                     didYouMean(p[1], names) + "; the choices are " + joinNames(names));
  }
  std::fputs(t->text.c_str(), stdout);
  return 0;
}

}  // namespace susp
