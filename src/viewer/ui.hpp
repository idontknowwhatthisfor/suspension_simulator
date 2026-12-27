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
  bool live = false;      // moving data: the scale changes in whole tick steps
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
  // `s`, cut short with dots if it is wider than `width`.
  std::string fitted(std::string s, float size, float width) const;

  void panel(Rectangle r);  // white card; also blocks the camera beneath it
  // A horizontal slider with a filled part from `origin` to the value. Returns
  // true while the user is dragging it.
  bool slider(int id, Rectangle r, double& value, double min, double max, double origin);
  bool button(Rectangle r, const std::string& label, bool selected);
  // One line of a list to pick from: a name with a short description below it.
  bool option(Rectangle r, const std::string& name, const std::string& detail, bool selected);
  // A thin bar filled from `origin` (0 to 1) to `value` (0 to 1).
  void meter(Rectangle r, double value, double origin = 0) const;

  // Draws a chart with a marker at `current`. While the pointer is over the
  // plot, returns the x value under it.
  std::optional<double> chart(Rectangle r, const LineChart& chart, std::optional<double> current,
                              bool showXLabels, const std::string& xUnit,
                              std::optional<double> hovered = std::nullopt);
  // A small card beside the pointer listing the value of every series at x.
  void readout(const LineChart& chart, double x, const std::string& heading) const;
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

// The smallest of 1, 2, 5, 10, 20... that splits `span` into at most `count` gaps.
double tickStep(double span, int count);

// Round tick values that cover [min, max], about `count` of them.
std::vector<double> niceTicks(double min, double max, int count);

std::string formatNumber(double value, int decimals);

// The value of a series at x, between its two nearest points; NaN outside.
double valueAt(const std::vector<double>& xs, const std::vector<double>& ys, double x);

}  // namespace susp
