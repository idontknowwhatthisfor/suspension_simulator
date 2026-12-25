// Replays mouse and keyboard input into a hidden viewer window.
#pragma once

#include <raylib.h>

#include <functional>
#include <map>
#include <stdexcept>
#include <vector>

#include "helpers.hpp"
#include "viewer/window.hpp"

namespace susp::test {

class Robot {
 public:
  // Actions run one after another, each on its own frame.
  Robot& then(std::function<void()> action) {
    actions_.push_back(std::move(action));
    return *this;
  }
  Robot& wait(int frames) {
    for (int i = 0; i < frames; ++i) then([] {});
    return *this;
  }
  Robot& key(int k) {
    return then([k] { play(kKeyDown, k); }).then([k] { play(kKeyUp, k); }).wait(1);
  }
  Robot& hold(int k, int frames) {
    return then([k] { play(kKeyDown, k); }).wait(frames).then([k] { play(kKeyUp, k); }).wait(1);
  }
  Robot& moveTo(float x, float y) {
    return then([x, y] { play(kMouseMove, static_cast<int>(x), static_cast<int>(y)); });
  }
  Robot& press() { return then([] { play(kMouseDown, MOUSE_BUTTON_LEFT); }); }
  Robot& release() { return then([] { play(kMouseUp, MOUSE_BUTTON_LEFT); }); }
  Robot& click(float x, float y) { return moveTo(x, y).press().release().wait(1); }
  Robot& scroll(int amount) {
    return then([amount] { play(kWheel, 0, amount); });
  }

  // Hidden window options that replay the actions and then close.
  WindowOptions options() const {
    WindowOptions w;
    w.visible = false;
    w.beforeFrame = [actions = actions_](int frame) {
      if (frame >= static_cast<int>(actions.size())) return false;
      actions[static_cast<size_t>(frame)]();
      return true;
    };
    return w;
  }

 private:
  // raylib's own event numbers (AutomationEventType in rcore.c).
  enum { kKeyUp = 1, kKeyDown = 2, kMouseUp = 5, kMouseDown = 6, kMouseMove = 7, kWheel = 8 };
  static void play(int type, int a = 0, int b = 0) {
    AutomationEvent e{};
    e.type = static_cast<unsigned>(type);
    e.params[0] = a;
    e.params[1] = b;
    PlayAutomationEvent(e);
  }
  std::vector<std::function<void()>> actions_;
};

// Runs a viewer function, skipping the test where no window can be opened.
inline void withDisplay(const std::function<void()>& body) {
  try {
    body();
  } catch (const std::runtime_error& e) {
    if (std::string(e.what()).find("cannot open a window") != std::string::npos) {
      SKIP("this machine has no display");
    }
    throw;
  }
}

// Number of clearly different colours in an image, up to `limit`.
inline int countColors(const Image& image, int limit = 1000) {
  std::map<int, int> seen;
  for (int y = 0; y < image.height; y += 3) {
    for (int x = 0; x < image.width; x += 3) {
      const Color c = GetImageColor(image, x, y);
      seen[(c.r / 8) << 12 | (c.g / 8) << 6 | (c.b / 8)]++;
      if (static_cast<int>(seen.size()) >= limit) return limit;
    }
  }
  return static_cast<int>(seen.size());
}

}  // namespace susp::test
