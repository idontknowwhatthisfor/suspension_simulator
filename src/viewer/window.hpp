// Opens the window and runs the frame loop, or renders one image to a file.
#pragma once

#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "viewer/render.hpp"
#include "viewer/ui.hpp"

namespace susp {

// Thrown when no window can be opened, such as on a machine without a display.
struct NoWindow : std::runtime_error {
  using std::runtime_error::runtime_error;
};

struct WindowOptions {
  int width = 1280, height = 800;
  // Render a single frame to this PNG without showing a window.
  std::optional<std::string> screenshot;

  // For automated tests: run without appearing on screen, and call this before
  // every frame until it returns false.
  bool visible = true;
  std::function<bool(int frame)> beforeFrame;
};

class Window {
 public:
  Window(const std::string& title, const WindowOptions& options);
  ~Window();
  Window(const Window&) = delete;
  Window& operator=(const Window&) = delete;

  // Calls the three functions every frame until the window is closed or one of
  // them calls stop(). `update` gets the seconds since the last frame, or 0 for
  // a screenshot. True if it was stopped, and the window is still open.
  bool run(const std::function<void(double)>& update, const std::function<void(Renderer&)>& scene,
           const std::function<void(Ui&)>& interface);
  void stop() { stopped_ = true; }

  bool interactive() const { return !options_.screenshot; }
  float width() const;
  float height() const;

 private:
  WindowOptions options_;
  bool stopped_ = false;
  int frame_ = 0;
  std::unique_ptr<Renderer> renderer_;
  std::unique_ptr<Ui> ui_;
};

}  // namespace susp
