// A table y(x) with straight lines between points, e.g. a measured spring or
// damper curve. Beyond its ends it continues at the slope of the last segment.
#pragma once

#include <algorithm>
#include <vector>

namespace susp {

struct Curve {
  std::vector<double> x;  // strictly increasing, at least two entries when used
  std::vector<double> y;

  bool empty() const { return x.size() < 2; }

  double slope(double at) const {
    const size_t i = segment(at);
    return (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
  }
  double value(double at) const {
    const size_t i = segment(at);
    return y[i] + (at - x[i]) * (y[i + 1] - y[i]) / (x[i + 1] - x[i]);
  }

 private:
  size_t segment(double at) const {
    const auto it = std::upper_bound(x.begin() + 1, x.end() - 1, at);
    return static_cast<size_t>(it - x.begin()) - 1;
  }
};

}  // namespace susp
