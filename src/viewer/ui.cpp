#include "viewer/ui.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "viewer/theme.hpp"

namespace susp {

namespace {

// Drawn at half this size or less, which keeps text sharp on dense screens.
constexpr int kFontPixels = 48;

const char* firstExisting(std::initializer_list<const char*> paths) {
  for (const char* p : paths) {
    if (FileExists(p)) return p;
  }
  return nullptr;
}

Font loadFont(const char* path) {
  // Latin letters plus the few symbols the viewer uses.
  std::vector<int> codepoints;
  for (int c = 32; c < 127; ++c) codepoints.push_back(c);
  for (int c : {0xB0, 0xB1, 0xB2, 0xB7, 0xD7, 0x2013, 0x2212}) codepoints.push_back(c);
  Font f = LoadFontEx(path, kFontPixels, codepoints.data(), static_cast<int>(codepoints.size()));
  GenTextureMipmaps(&f.texture);
  SetTextureFilter(f.texture, TEXTURE_FILTER_TRILINEAR);
  return f;
}

bool inside(Vector2 p, Rectangle r) { return CheckCollisionPointRec(p, r); }

// Linear interpolation of y at x; NaN outside the data.
double sample(const std::vector<double>& xs, const std::vector<double>& ys, double x) {
  if (xs.empty() || x < xs.front() || x > xs.back()) return std::nan("");
  const auto it = std::lower_bound(xs.begin(), xs.end(), x);
  const size_t i = static_cast<size_t>(it - xs.begin());
  if (i == 0 || xs[i] == xs[i - 1]) return ys[i];
  const double t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys[i - 1] + t * (ys[i] - ys[i - 1]);
}

}  // namespace

std::string formatNumber(double value, int decimals) {
  if (std::isnan(value)) return "-";
  const double rounded = std::abs(value) < 0.5 * std::pow(10.0, -decimals) ? 0.0 : value;
  char out[48];
  std::snprintf(out, sizeof out, "%.*f", decimals, rounded);
  return out;
}

std::vector<double> niceTicks(double min, double max, int count) {
  const double span = max - min;
  if (!(span > 0) || count < 1) return {min};
  // The smallest of 1, 2, 5, 10, 20... that gives no more than `count` gaps.
  const double power = std::pow(10.0, std::floor(std::log10(span / count)));
  double step = power;
  for (double m : {1.0, 2.0, 5.0, 10.0}) {
    step = m * power;
    if (span / step <= count * 1.001) break;
  }
  std::vector<double> ticks;
  for (double v = std::ceil(min / step - 1e-9) * step; v <= max + 1e-9 * step; v += step) {
    ticks.push_back(std::abs(v) < 1e-9 * step ? 0.0 : v);
  }
  return ticks;
}

Ui::Ui(bool interactive) : interactive_(interactive) {
  const char* regular = firstExisting({"/System/Library/Fonts/Supplemental/Arial.ttf",
                                       "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
                                       "/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf",
                                       "/usr/share/fonts/TTF/DejaVuSans.ttf",
                                       "C:/Windows/Fonts/segoeui.ttf"});
  const char* bold = firstExisting({"/System/Library/Fonts/Supplemental/Arial Bold.ttf",
                                    "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
                                    "/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf",
                                    "/usr/share/fonts/TTF/DejaVuSans-Bold.ttf",
                                    "C:/Windows/Fonts/seguisb.ttf"});
  ownsFonts_ = regular && bold;
  regular_ = ownsFonts_ ? loadFont(regular) : GetFontDefault();
  bold_ = ownsFonts_ ? loadFont(bold) : GetFontDefault();
}

Ui::~Ui() {
  if (ownsFonts_) {
    UnloadFont(regular_);
    UnloadFont(bold_);
  }
}

Vector2 Ui::pointer() const {
  return interactive_ ? GetMousePosition() : Vector2{-1e6f, -1e6f};
}

void Ui::beginFrame() {
  overPanel_ = false;
  if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) activeSlider_ = 0;
}

float Ui::textWidth(const std::string& s, float size, bool bold) const {
  return MeasureTextEx(bold ? bold_ : regular_, s.c_str(), size, 0).x;
}

void Ui::text(const std::string& s, float x, float y, float size, Color color, Align align,
              bool bold) const {
  if (align != Align::Left) x -= textWidth(s, size, bold) * (align == Align::Right ? 1.0f : 0.5f);
  DrawTextEx(bold ? bold_ : regular_, s.c_str(), {x, y}, size, 0, color);
}

void Ui::panel(Rectangle r) {
  DrawRectangleRounded({r.x - 1, r.y - 1, r.width + 2, r.height + 2},
                       18.0f / std::min(r.width, r.height), 8, theme::kBorder);
  DrawRectangleRounded(r, 16.0f / std::min(r.width, r.height), 8, theme::kSurface);
  overPanel_ |= inside(pointer(), r);
}

bool Ui::button(Rectangle r, const std::string& label, bool selected) {
  const bool over = inside(pointer(), r);
  overPanel_ |= over;
  const Color fill = selected ? theme::kAccent : over ? theme::kAccentPale : theme::kSurface;
  DrawRectangleRounded(r, 0.4f, 6, fill);
  text(label, r.x + r.width / 2, r.y + r.height / 2 - 7.5f, 15,
       selected ? theme::kSurface : theme::kInk, Align::Center);
  return over && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

void Ui::meter(Rectangle r, double value, double origin) const {
  const auto place = [&](double v) { return r.x + r.width * static_cast<float>(std::clamp(v, 0.0, 1.0)); };
  const float a = place(std::min(value, origin)), b = place(std::max(value, origin));
  DrawRectangleRounded(r, 1, 6, theme::kAccentPale);
  if (b - a > 0.5f) DrawRectangleRounded({a, r.y, std::max(b - a, r.height), r.height}, 1, 6, theme::kAccent);
  if (origin > 0) DrawLineEx({place(origin), r.y - 2}, {place(origin), r.y + r.height + 2}, 1, theme::kInkSoft);
}

bool Ui::slider(int id, Rectangle r, double& value, double min, double max, double origin) {
  const Vector2 mouse = pointer();
  const Rectangle target{r.x - 10, r.y - 8, r.width + 20, r.height + 16};
  if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && inside(mouse, target)) activeSlider_ = id;
  const bool active = activeSlider_ == id;
  if (active) value = min + (max - min) * std::clamp((mouse.x - r.x) / r.width, 0.0f, 1.0f);

  const auto place = [&](double v) {
    return r.x + r.width * static_cast<float>((std::clamp(v, min, max) - min) / (max - min));
  };
  const float y = r.y + r.height / 2;
  const float at = place(value), from = place(origin);
  DrawLineEx({r.x, y}, {r.x + r.width, y}, 4, theme::kGrid);
  DrawLineEx({std::min(from, at), y}, {std::max(from, at), y}, 4, theme::kAccent);
  DrawLineEx({from, y - 6}, {from, y + 6}, 1, theme::kAxis);
  DrawCircleV({at, y}, 9, theme::kSurface);
  DrawCircleV({at, y}, 7, theme::kAccent);
  return active;
}

void Ui::legend(float x, float y, const std::vector<Series>& series) const {
  for (const auto& s : series) {
    DrawLineEx({x, y + 8}, {x + 16, y + 8}, 3, s.color);
    text(s.name, x + 21, y, 14, theme::kInkSoft);
    x += 21 + textWidth(s.name, 14) + 16;
  }
}

std::optional<double> Ui::chart(Rectangle r, const LineChart& c, std::optional<double> current,
                                bool showXLabels, const std::string& xUnit,
                                std::optional<double> hovered) {
  constexpr float kHeader = 20, kLeft = 44, kRight = 8, kBottom = 20;
  const Rectangle plot{r.x + kLeft, r.y + kHeader, r.width - kLeft - kRight,
                       r.height - kHeader - (showXLabels ? kBottom : 6)};

  // Vertical range, from the data in view.
  double lo = std::numeric_limits<double>::infinity(), hi = -lo;
  for (const auto& s : c.series) {
    for (size_t i = 0; i < s.y.size() && i < c.x.size(); ++i) {
      if (std::isnan(s.y[i]) || c.x[i] < c.xMin || c.x[i] > c.xMax) continue;
      lo = std::min(lo, s.y[i]);
      hi = std::max(hi, s.y[i]);
    }
  }
  if (!(lo <= hi)) lo = 0, hi = 0;
  if (c.includeZero) lo = std::min(lo, 0.0), hi = std::max(hi, 0.0);
  const double least = std::max(c.minSpan, 1e-6);
  if (hi - lo < least) {
    const double mid = 0.5 * (lo + hi);
    lo = mid - 0.5 * least;
    hi = mid + 0.5 * least;
  }
  const double pad = 0.08 * (hi - lo);
  lo -= pad;
  hi += pad;

  const auto toX = [&](double x) {
    return plot.x + plot.width * static_cast<float>((x - c.xMin) / (c.xMax - c.xMin));
  };
  const auto toY = [&](double y) {
    return plot.y + plot.height * static_cast<float>(1 - (y - lo) / (hi - lo));
  };

  // Recessive grid, then the zero line a shade darker.
  const std::vector<double> ticks = niceTicks(lo, hi, std::max(2, static_cast<int>(std::lround(plot.height / 24))));
  int tickDecimals = 0;
  if (ticks.size() > 1) {
    tickDecimals = std::max(0, static_cast<int>(std::ceil(-std::log10(ticks[1] - ticks[0]) - 1e-9)));
  }
  for (double t : ticks) {
    const float y = std::round(toY(t)) + 0.5f;
    DrawLineEx({plot.x, y}, {plot.x + plot.width, y}, 1, t == 0 ? theme::kAxis : theme::kGrid);
    text(formatNumber(t, tickDecimals), plot.x - 6, y - 6.5f, 13, theme::kInkSoft, Align::Right);
  }
  if (showXLabels) {
    for (double t : niceTicks(c.xMin, c.xMax, 4)) {
      const std::string label = formatNumber(t, std::abs(t - std::round(t)) > 1e-6 ? 1 : 0);
      const float half = 0.5f * textWidth(label, 13);
      const float x = std::clamp(toX(t), plot.x + half - 4, plot.x + plot.width - half + 4);
      text(label, x, plot.y + plot.height + 5, 13, theme::kInkSoft, Align::Center);
    }
  }

  for (const auto& s : c.series) {
    std::vector<Vector2> run;
    const auto flush = [&] {
      if (run.size() > 1) DrawSplineLinear(run.data(), static_cast<int>(run.size()), 2, s.color);
      run.clear();
    };
    for (size_t i = 0; i < s.y.size() && i < c.x.size(); ++i) {
      if (std::isnan(s.y[i])) flush();
      else if (c.x[i] >= c.xMin - 1e-9 && c.x[i] <= c.xMax + 1e-9) run.push_back({toX(c.x[i]), toY(s.y[i])});
    }
    flush();
  }

  const Vector2 mouse = pointer();
  std::optional<double> under;
  if (inside(mouse, {plot.x, r.y, plot.width, r.height})) {
    under = c.xMin + (c.xMax - c.xMin) * static_cast<double>((mouse.x - plot.x) / plot.width);
  }
  const std::optional<double> shown = under ? under : hovered ? hovered : current;
  if (shown && (under || hovered)) {
    const float x = std::round(toX(*shown)) + 0.5f;
    DrawLineEx({x, plot.y}, {x, plot.y + plot.height}, 1, theme::kAxis);
  }
  if (shown) {
    for (const auto& s : c.series) {
      const double y = sample(c.x, s.y, *shown);
      if (std::isnan(y)) continue;
      DrawCircleV({toX(*shown), toY(y)}, 6, theme::kSurface);
      DrawCircleV({toX(*shown), toY(y)}, 4, s.color);
    }
  }

  // Title on the left; on the right the values at the marker, each beside a
  // short line in its series colour.
  text(c.title, r.x + 4, r.y, 15, theme::kInk, Align::Left, true);
  text(c.unit, r.x + 4 + textWidth(c.title, 15, true) + 6, r.y + 1, 13, theme::kInkSoft);
  if (shown) {
    float x = r.x + r.width - kRight;
    for (size_t i = c.series.size(); i-- > 0;) {
      const Series& s = c.series[i];
      const std::string value = formatNumber(sample(c.x, s.y, *shown), c.decimals);
      text(value, x, r.y, 15, theme::kInk, Align::Right, true);
      x -= textWidth(value, 15, true) + 5;
      if (c.series.size() > 1) {
        DrawLineEx({x - 10, r.y + 8}, {x, r.y + 8}, 3, s.color);
        x -= 10;
      }
      x -= 10;
    }
    if (under) {
      // Where the pointer is, just above the axis.
      const std::string at = formatNumber(*under, 1) + " " + xUnit;
      const float half = 0.5f * textWidth(at, 13) + 5;
      const float cx = std::clamp(toX(*under), plot.x + half, plot.x + plot.width - half);
      DrawRectangleRounded({cx - half, plot.y + plot.height - 17, 2 * half, 17}, 0.4f, 4, theme::kSurface);
      text(at, cx, plot.y + plot.height - 15, 13, theme::kInkSoft, Align::Center);
    }
  }
  return under;
}

}  // namespace susp
