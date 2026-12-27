#include "viewer/window.hpp"

#include <algorithm>
#include <stdexcept>

#include "viewer/theme.hpp"

namespace susp {

Window::Window(const std::string& title, const WindowOptions& options) : options_(options) {
  SetTraceLogLevel(LOG_ERROR);
  unsigned flags = FLAG_MSAA_4X_HINT;
  if (interactive()) flags |= FLAG_WINDOW_HIGHDPI | FLAG_WINDOW_RESIZABLE;
  flags |= interactive() && options.visible ? FLAG_VSYNC_HINT : FLAG_WINDOW_HIDDEN;
  SetConfigFlags(flags);
  InitWindow(options.width, options.height, title.c_str());
  if (!IsWindowReady()) throw NoWindow("cannot open a window for the 3D view");
  SetWindowMinSize(900, 600);
  renderer_ = std::make_unique<Renderer>();
  ui_ = std::make_unique<Ui>(interactive());
}

Window::~Window() {
  ui_.reset();
  renderer_.reset();
  CloseWindow();
}

float Window::width() const {
  return static_cast<float>(interactive() ? GetScreenWidth() : options_.width);
}
float Window::height() const {
  return static_cast<float>(interactive() ? GetScreenHeight() : options_.height);
}

bool Window::run(const std::function<void(double)>& update,
                 const std::function<void(Renderer&)>& scene,
                 const std::function<void(Ui&)>& interface) {
  if (interactive()) {
    stopped_ = false;
    while (!stopped_) {
      if (WindowShouldClose()) return false;
      if (options_.beforeFrame && !options_.beforeFrame(frame_++)) return false;
      update(std::min(0.1, static_cast<double>(GetFrameTime())));
      BeginDrawing();
      ClearBackground(theme::kSky);
      scene(*renderer_);
      ui_->beginFrame();
      interface(*ui_);
      EndDrawing();
    }
    return true;
  }

  // Draw at twice the size and shrink it, which smooths every edge.
  constexpr int kOversample = 2;
  const RenderTexture2D target =
      LoadRenderTexture(kOversample * options_.width, kOversample * options_.height);
  update(0);
  BeginTextureMode(target);
  ClearBackground(theme::kSky);
  scene(*renderer_);
  Camera2D zoom{};
  zoom.zoom = kOversample;
  BeginMode2D(zoom);
  ui_->beginFrame();
  interface(*ui_);
  EndMode2D();
  EndTextureMode();
  Image image = LoadImageFromTexture(target.texture);
  ImageFlipVertical(&image);
  // Blending leaves partial alpha behind; the picture itself is opaque.
  ImageFormat(&image, PIXELFORMAT_UNCOMPRESSED_R8G8B8);
  ImageResize(&image, options_.width, options_.height);
  const bool saved = ExportImage(image, options_.screenshot->c_str());
  UnloadImage(image);
  UnloadRenderTexture(target);
  if (!saved) throw std::runtime_error("cannot write to '" + *options_.screenshot + "'");
  return false;
}

}  // namespace susp
