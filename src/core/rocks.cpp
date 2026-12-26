#include "core/rocks.hpp"

#include <algorithm>
#include <map>
#include <random>

namespace susp {

namespace {

// Random numbers made by hand from whole ones, because the way the standard
// library does it differs between compilers.
class Dice {
 public:
  explicit Dice(unsigned seed) : random_(seed) {}
  double between(double low, double high) {
    return low + (high - low) * (static_cast<double>(random_()) / 4294967296.0);
  }
  unsigned seed() { return static_cast<unsigned>(random_()); }

 private:
  std::mt19937 random_;
};

}  // namespace

Boulder::Boulder(double x, double y, double size, double height, unsigned seed)
    : x_(x), y_(y), reach_(0.5 * size), worn_(0.10 * height) {
  Dice dice(seed);
  shade_ = dice.between(0, 1);
  const double turn = dice.between(0, 2 * kPi);
  // A plane that slopes down towards `direction` and is `at` high at a distance
  // `out` from the middle. It stays clear of the top, however tall the rock is.
  const auto face = [&](double direction, double steepness, double out, double at) {
    const double slope = std::max(std::tan(steepness), (1.1 * height - at) / out);
    faces_.push_back({at + slope * out, -slope * std::cos(direction), -slope * std::sin(direction)});
  };
  const int sides = 6 + static_cast<int>(dice.between(0, 3));
  for (int i = 0; i < sides; ++i) {
    const double direction = turn + 2 * kPi * (i + dice.between(-0.3, 0.3)) / sides;
    const double steepness = dice.between(58, 78) * kDeg;
    face(direction, steepness, reach_ * dice.between(0.80, 1.0), 0);
  }
  for (int i = 0; i < 4; ++i) {  // corners knocked off
    const double direction = turn + 2 * kPi * (i + dice.between(-0.4, 0.4)) / 4;
    const double steepness = dice.between(28, 50) * kDeg;
    face(direction, steepness, reach_ * dice.between(0.50, 0.75), 0.8 * height);
  }
  for (int i = 0; i < 3; ++i) {  // the top, raised by what the rounding takes off again
    const double direction = turn + 2 * kPi * (i + dice.between(-0.2, 0.2)) / 3;
    const double slope = std::tan(dice.between(3, 16) * kDeg);
    faces_.push_back({height + 0.39 * worn_, -slope * std::cos(direction), -slope * std::sin(direction)});
  }
}

double Boulder::height(double x, double y) const {
  const double dx = x - x_, dy = y - y_;
  // A steep cone keeps corners from sticking out.
  double h = std::max(4.0, 15 * worn_ / reach_) * (reach_ - std::hypot(dx, dy));
  for (const Face& f : faces_) {
    const double z = f.height + f.dx * dx + f.dy * dy;
    // The lower of the two, rounded off where they are close.
    const double near = std::max(0.0, 1 - std::abs(h - z) / worn_);
    h = std::min(h, z) - 0.25 * worn_ * near * near;
  }
  return h;
}

std::vector<Boulder> layRocks(const RocksLayer& s, double terrainWidth) {
  const double width = s.width > 0 ? s.width : terrainWidth;
  const double right = std::max(s.y - 0.5 * width, -0.5 * terrainWidth);
  const double left = std::min(s.y + 0.5 * width, 0.5 * terrainWidth);
  std::vector<Boulder> out;
  Dice dice(s.seed);
  // Only rocks in neighbouring cells can be in the way of a new one.
  std::map<std::pair<int, int>, std::vector<size_t>> cells;
  const auto cellOf = [&](double x, double y) {
    return std::pair(static_cast<int>(std::floor(x / s.largest)), static_cast<int>(std::floor(y / s.largest)));
  };
  const auto isFree = [&](double x, double y, double r) {
    const auto [ci, cj] = cellOf(x, y);
    for (int i = ci - 1; i <= ci + 1; ++i) {
      for (int j = cj - 1; j <= cj + 1; ++j) {
        const auto cell = cells.find({i, j});
        if (cell == cells.end()) continue;
        for (size_t k : cell->second) {
          if (std::hypot(x - out[k].x(), y - out[k].y()) < 0.9 * (r + out[k].reach())) return false;
        }
      }
    }
    return true;
  };
  // As with broken stone, every range of sizes hides about the same share of the
  // ground. The largest go first, and the others fill the gaps.
  constexpr int ranges = 6;
  constexpr int tries = 400;  // before a range is considered full
  const double ratio = std::pow(s.smallest / s.largest, 1.0 / ranges);
  double wanted = 0, covered = 0;
  for (int range = 0; range < ranges; ++range) {
    wanted += s.cover * s.length * (left - right) / ranges;
    for (int misses = 0; covered < wanted && misses < tries;) {
      const double size = s.largest * std::pow(ratio, range + dice.between(0, 1)), r = 0.5 * size;
      const double x = dice.between(s.x + r, s.x + s.length - r), y = dice.between(right + r, left - r);
      if (!isFree(x, y, r)) {
        ++misses;
        continue;
      }
      misses = 0;
      cells[cellOf(x, y)].push_back(out.size());
      covered += 0.86 * kPi * r * r;  // the share of its circle that a boulder fills
      const double height = size * dice.between(0.35, 0.65);
      out.emplace_back(x, y, size, height, dice.seed());
    }
  }
  return out;
}

std::vector<Boulder> layRocks(const BoulderLayer& s) {
  return {Boulder(s.x + 0.5 * s.size, s.y, s.size, s.height, s.seed)};
}

}  // namespace susp
