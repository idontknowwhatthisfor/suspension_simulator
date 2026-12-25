// Flat interface elements drawn over the 3D scene: text, panels, a slider and
// line charts. Coordinates are logical pixels.
#pragma once

#include <raylib.h>

#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "core/math.hpp"

namespace susp {

struct Series {
  std::string name;
  Color color{};
  std::vector<double> y;  // same length as LineChart::x; NaN leaves a gap
};

// One measurement against one shared horizontal axis. One vertical scale only:
// different measurements get their own charts.
struct LineChart {
  std::string title;  // "Camber"
  std::string unit;   // "deg"
  int decimals = 2;
  std::vector<double> x;
  std::vector<Series> series;
  double xMin = 0, xMax = 1;
  double minSpan = 0;     // smallest vertical range, so noise is not blown up
  bool includeZero = false;
};

class Ui {
 public:
  // `interactive` is false for screenshots, where there is no pointer.
  explicit Ui(bool interactive);
  ~Ui();
  Ui(const Ui&) = delete;
  Ui& operator=(const Ui&) = delete;

  enum class Align { Left, Center, Right };
  void text(const std::string& s, float x, float y, float size, Color color,
            Align align = Align::Left, bool bold = false) const;
  float textWidth(const std::string& s, float size, bool bold = false) const;

  void panel(Rectangle r);  // white card; also blocks the camera beneath it
  // A horizontal slider with a filled part from `origin` to the value. Returns
  // true while the user is dragging it.
  bool slider(int id, Rectangle r, double& value, double min, double max, double origin);
  bool button(Rectangle r, const std::string& label, bool selected);
  // A thin bar filled from `origin` (0 to 1) to `value` (0 to 1).
  void meter(Rectangle r, double value, double origin = 0) const;

  // Draws a chart with a marker at `current`. While the pointer is over the
  // plot, returns the x value under it.
  std::optional<double> chart(Rectangle r, const LineChart& chart, std::optional<double> current,
                              bool showXLabels, const std::string& xUnit,
                              std::optional<double> hovered = std::nullopt);
  // Coloured keys for charts with more than one series.
  void legend(float x, float y, const std::vector<Series>& series) const;

  // Call once per frame before drawing anything.
  void beginFrame();
  // True when the pointer is over a panel or a control is being dragged.
  bool ownsPointer() const { return overPanel_ || activeSlider_ != 0; }

 private:
  Vector2 pointer() const;

  bool interactive_ = true;
  Font regular_{}, bold_{};
  bool ownsFonts_ = false;
  bool overPanel_ = false;
  int activeSlider_ = 0;
};

// Round tick values that cover [min, max], about `count` of them.
std::vector<double> niceTicks(double min, double max, int count);

std::string formatNumber(double value, int decimals);

}  // namespace susp
