#include "cli/commands.hpp"
#ifdef SUSP_HAS_VIEWER
#include "viewer/menu_view.hpp"
#endif

namespace susp {

bool runMenu() {
#ifdef SUSP_HAS_VIEWER
  try {
    viewMenu({});
    return true;
  } catch (const NoWindow&) {
  }
#endif
  return false;
}

}  // namespace susp
