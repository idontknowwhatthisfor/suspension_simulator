// The low-pass filter of measuring equipment.
#pragma once

#include <array>
#include <cmath>

#include "core/math.hpp"

namespace susp {

// A four-pole Butterworth filter: it keeps slow changes and removes those much
// faster than its cutoff, where its output is down to 71%.
class LowPass {
 public:
  // `cutoff` in Hz. Zero, or too fast for the time step to show, changes nothing.
  LowPass(double cutoff, double timeStep) {
    if (cutoff <= 0 || cutoff * timeStep > 0.45) return;
    const double k = std::tan(kPi * cutoff * timeStep);
    constexpr std::array<double, 2> sharpness{0.541196100146197, 1.306562964876377};
    for (size_t i = 0; i < stages_.size(); ++i) {
      const double scale = 1 / (1 + k / sharpness[i] + k * k);
      Stage& s = stages_[i];
      s.b0 = s.b2 = k * k * scale;
      s.b1 = 2 * s.b0;
      s.a1 = 2 * (k * k - 1) * scale;
      s.a2 = (1 - k / sharpness[i] + k * k) * scale;
    }
  }

  // The output for the next input, one time step after the last.
  double next(double value) {
    for (Stage& s : stages_) {
      const double out = s.b0 * value + s.first;
      s.first = s.b1 * value - s.a1 * out + s.second;
      s.second = s.b2 * value - s.a2 * out;
      value = out;
    }
    return value;
  }

 private:
  struct Stage {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0;
    double first = 0, second = 0;  // memory of earlier values
  };
  std::array<Stage, 2> stages_;
};

}  // namespace susp
