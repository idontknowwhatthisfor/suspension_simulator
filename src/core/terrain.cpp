#include "core/terrain.hpp"

#include <algorithm>
#include <atomic>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>
#include <thread>

// The PNG reader that comes with raylib. Kept private to this file so it does
// not clash with raylib's own copy.
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wall"
#pragma GCC diagnostic ignored "-Wextra"
#pragma GCC diagnostic ignored "-Wshadow"
#pragma GCC diagnostic ignored "-Wpedantic"
#pragma GCC diagnostic ignored "-Wunused-function"
#endif
#define STB_IMAGE_STATIC
#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_ONLY_JPEG
#define STBI_ONLY_BMP
#include <stb_image.h>
#if defined(__clang__) || defined(__GNUC__)
#pragma GCC diagnostic pop
#endif

namespace susp {

namespace {

// Distance from the centre-line at which "left" and "right" are fully reached,
// for layers whose two sides differ.
constexpr double kHalfTrack = 0.75;  // m

// 0 at right wheel, 1 at left wheel, blending in between.
double leftness(double y) { return std::clamp(0.5 + 0.5 * y / kHalfTrack, 0.0, 1.0); }

// 1 inside |y - center| < width/2, falling to 0 over `edge` inside the border.
double acrossWindow(double y, double center, double width, double edge) {
  if (width <= 0) return 1;
  return smoothstep((0.5 * width - std::abs(y - center)) / edge);
}

// Calls work(0) ... work(count - 1), spread over the processor's cores.
void parallelFor(int count, const std::function<void(int)>& work) {
  const int threads = std::clamp(static_cast<int>(std::thread::hardware_concurrency()), 1, 8);
  std::atomic<int> next{0};
  const auto run = [&] {
    for (int i; (i = next++) < count;) work(i);
  };
  std::vector<std::thread> helpers;
  for (int t = 1; t < threads; ++t) helpers.emplace_back(run);
  run();
  for (auto& h : helpers) h.join();
}

// Values on a regular grid, with straight-line blending between them.
class Grid {
 public:
  Grid() = default;
  Grid(int nx, int ny, double x0, double y0, double dx, double dy)
      : nx_(nx), ny_(ny), x0_(x0), y0_(y0), dx_(dx), dy_(dy),
        values_(static_cast<size_t>(nx) * static_cast<size_t>(ny)) {}
  float& at(int i, int j) { return values_[static_cast<size_t>(j) * static_cast<size_t>(nx_) + static_cast<size_t>(i)]; }
  float at(int i, int j) const { return values_[static_cast<size_t>(j) * static_cast<size_t>(nx_) + static_cast<size_t>(i)]; }
  // Positions beyond the grid use its nearest edge.
  double sample(double x, double y) const {
    const double u = std::clamp((x - x0_) / dx_, 0.0, static_cast<double>(nx_ - 1));
    const double v = std::clamp((y - y0_) / dy_, 0.0, static_cast<double>(ny_ - 1));
    const int i = std::min(static_cast<int>(u), nx_ - 2), j = std::min(static_cast<int>(v), ny_ - 2);
    const double s = u - i, t = v - j;
    return (1 - t) * ((1 - s) * at(i, j) + s * at(i + 1, j)) + t * ((1 - s) * at(i, j + 1) + s * at(i + 1, j + 1));
  }
  // Calls visit(i, j, x, y) for every point of the grid within `reach` of a place.
  template <class Visit>
  void around(double x, double y, double reach, const Visit& visit) const {
    const int i0 = std::max(0, static_cast<int>(std::ceil((x - reach - x0_) / dx_)));
    const int i1 = std::min(nx_ - 1, static_cast<int>(std::floor((x + reach - x0_) / dx_)));
    const int j0 = std::max(0, static_cast<int>(std::ceil((y - reach - y0_) / dy_)));
    const int j1 = std::min(ny_ - 1, static_cast<int>(std::floor((y + reach - y0_) / dy_)));
    for (int j = j0; j <= j1; ++j) {
      for (int i = i0; i <= i1; ++i) visit(i, j, x0_ + i * dx_, y0_ + j * dy_);
    }
  }

 private:
  int nx_ = 0, ny_ = 0;
  double x0_ = 0, y0_ = 0, dx_ = 1, dy_ = 1;
  std::vector<float> values_;
};

// A random surface whose height along any straight line has the spectrum of an
// ISO 8608 road: G(n) = G0 (n / 0.1)^-2, for waves from 0.35 m to 90 m long.
// It is a sum of waves running in all directions, so the left and right wheel
// tracks differ in the way they do on a real road.
class Roughness : public HeightLayer {
 public:
  Roughness(const RoughnessLayer& s, double length, double width) : begin_(s.x) {
    end_ = s.length > 0 ? std::min(s.x + s.length, length) : length;
    whole_ = s.x <= 0 && end_ >= length;
    const double area = std::max(1.0, end_ - begin_) * width;
    const double spacing = std::max(0.05, std::sqrt(area / 4e6));
    const int nx = 2 + static_cast<int>(std::ceil((end_ - begin_) / spacing));
    const int ny = 2 + static_cast<int>(std::ceil(width / spacing));
    grid_ = Grid(nx, ny, begin_, -0.5 * width, spacing, spacing);

    constexpr int waves = 320;
    constexpr double low = 0.011, high = 2.83;  // cycles per metre
    // Class A has G0 = 16e-6 m^3, and each class is four times the last.
    const double g0 = 16e-6 * std::pow(4.0, s.roadClass - 'A');
    std::mt19937 random(s.seed);
    const auto uniform = [&] { return static_cast<double>(random()) / 4294967296.0; };
    std::vector<double> kx(waves), ky(waves), amplitude(waves), phase(waves);
    const double turn = uniform();
    for (int i = 0; i < waves; ++i) {
      const size_t w = static_cast<size_t>(i);
      const double n0 = low * std::pow(high / low, static_cast<double>(i) / waves);
      const double n1 = low * std::pow(high / low, static_cast<double>(i + 1) / waves);
      const double n = std::sqrt(n0 * n1);
      // A line across a field of waves in random directions sees 2/pi of their
      // strength at each wavelength, so the field needs pi/2 times the target.
      const double density = 0.5 * kPi * g0 * (0.1 / n) * (0.1 / n);
      amplitude[w] = std::sqrt(2 * density * (n1 - n0));
      // Directions spread evenly (golden ratio) instead of purely at random,
      // so that no seed gives a lopsided road.
      const double direction = 2 * kPi * std::fmod(turn + 0.6180339887498949 * i, 1.0);
      kx[w] = 2 * kPi * n * std::cos(direction);
      ky[w] = 2 * kPi * n * std::sin(direction);
      phase[w] = 2 * kPi * uniform();
    }
    std::vector<double> stepC(waves), stepS(waves);
    for (size_t w = 0; w < waves; ++w) {
      stepC[w] = std::cos(kx[w] * spacing);
      stepS[w] = std::sin(kx[w] * spacing);
    }
    parallelFor(ny, [&](int j) {
      std::vector<double> c(waves), d(waves);
      const double y = -0.5 * width + j * spacing;
      for (size_t w = 0; w < waves; ++w) {
        const double a = kx[w] * begin_ + ky[w] * y + phase[w];
        c[w] = amplitude[w] * std::cos(a);
        d[w] = amplitude[w] * std::sin(a);
      }
      for (int i = 0; i < nx; ++i) {
        double sum = 0;
        for (size_t w = 0; w < waves; ++w) {
          sum += c[w];
          const double next = c[w] * stepC[w] - d[w] * stepS[w];
          d[w] = c[w] * stepS[w] + d[w] * stepC[w];
          c[w] = next;
        }
        grid_.at(i, j) = static_cast<float>(sum);
      }
    });
  }
  double height(double x, double y) const override {
    if (whole_) return grid_.sample(x, y);
    if (x <= begin_ || x >= end_) return 0;
    const double fade = std::min(2.0, 0.25 * (end_ - begin_));
    return grid_.sample(x, y) * smoothstep((x - begin_) / fade) * smoothstep((end_ - x) / fade);
  }

 private:
  double begin_, end_;
  bool whole_;
  Grid grid_;
};

class Bump : public HeightLayer {
 public:
  explicit Bump(const BumpLayer& s) : s_(s) { from = s.x, to = s.x + s.length; }
  double height(double x, double y) const override {
    const double t = (x - s_.x) / s_.length;
    if (t <= 0 || t >= 1) return 0;
    return s_.height * 0.5 * (1 - std::cos(2 * kPi * t)) * acrossWindow(y, s_.y, s_.width, 0.1);
  }

 private:
  BumpLayer s_;
};

class HalfRound : public HeightLayer {
 public:
  explicit HalfRound(const HalfRoundLayer& s) : s_(s) { from = s.x, to = s.x + 2 * s.radius; }
  double height(double x, double y) const override {
    const double t = x - s_.x - s_.radius;
    return std::sqrt(std::max(0.0, s_.radius * s_.radius - t * t)) * acrossWindow(y, s_.y, s_.width, 0.02);
  }

 private:
  HalfRoundLayer s_;
};

class Step : public HeightLayer {
 public:
  explicit Step(const StepLayer& s) : s_(s) { from = s.x; }
  double height(double x, double) const override {
    return s_.height * std::clamp((x - s_.x) / s_.ramp, 0.0, 1.0);
  }

 private:
  StepLayer s_;
};

class Slope : public HeightLayer {
 public:
  explicit Slope(const SlopeLayer& s) : s_(s), grade_(std::tan(s.angle)) { from = s.x; }
  double height(double x, double) const override {
    // Ease in and out over a short distance instead of a sharp crease.
    const double ease = std::min(1.0, 0.25 * s_.length);
    const double t = x - s_.x;
    if (t <= 0) return 0;
    if (t < ease) return grade_ * 0.5 * t * t / ease;
    const double straight = s_.length - ease;
    if (t < straight) return grade_ * (t - 0.5 * ease);
    const double total = grade_ * (s_.length - ease);
    if (t < s_.length) return total - grade_ * 0.5 * (s_.length - t) * (s_.length - t) / ease;
    return total;
  }

 private:
  SlopeLayer s_;
  double grade_;
};

class SideSlope : public HeightLayer {
 public:
  explicit SideSlope(const SideSlopeLayer& s) : s_(s), grade_(std::tan(s.angle)) { from = s.x, to = s.x + s.length; }
  double height(double x, double y) const override {
    const double ease = std::min(2.0, 0.25 * s_.length), t = x - s_.x;
    return grade_ * y * smoothstep(t / ease) * smoothstep((s_.length - t) / ease);
  }

 private:
  SideSlopeLayer s_;
  double grade_;
};

class Sine : public HeightLayer {
 public:
  explicit Sine(const SineLayer& s) : s_(s) { from = s.x, to = s.x + s.length; }
  double height(double x, double y) const override {
    const double t = x - s_.x;
    if (t <= 0 || t >= s_.length) return 0;
    const double fade = std::min(0.5 * s_.wavelength, 0.25 * s_.length);
    const double phase = s_.sidePhase * (leftness(y) - 0.5);
    return s_.amplitude * std::sin(2 * kPi * t / s_.wavelength + phase) * smoothstep(t / fade) *
           smoothstep((s_.length - t) / fade);
  }

 private:
  SineLayer s_;
};

class Pothole : public HeightLayer {
 public:
  explicit Pothole(const PotholeLayer& s) : s_(s) { from = s.x, to = s.x + s.length; }
  double height(double x, double y) const override {
    const double t = x - s_.x;
    if (t <= 0 || t >= s_.length) return 0;
    return -s_.depth * smoothstep(t / s_.edge) * smoothstep((s_.length - t) / s_.edge) *
           acrossWindow(y, s_.y, s_.width, s_.edge);
  }

 private:
  PotholeLayer s_;
};

class Ditch : public HeightLayer {
 public:
  explicit Ditch(const DitchLayer& s) : s_(s) { from = s.x, to = s.x + s.length; }
  double height(double x, double) const override {
    const double t = (x - s_.x) / s_.length;
    return t <= 0 || t >= 1 ? 0 : -s_.depth * 0.5 * (1 - std::cos(2 * kPi * t));
  }

 private:
  DitchLayer s_;
};

class Rocks : public HeightLayer {
 public:
  Rocks(std::vector<Boulder> boulders, double friction) : boulders_(std::move(boulders)), friction_(friction) {
    if (boulders_.empty()) {
      to = from;
      return;
    }
    from = std::numeric_limits<double>::infinity(), to = -from;
    double right = from, left = to;
    for (const Boulder& b : boulders_) {
      from = std::min(from, b.x() - b.reach()), to = std::max(to, b.x() + b.reach());
      right = std::min(right, b.y() - b.reach()), left = std::max(left, b.y() + b.reach());
    }
    const double spacing = std::max(0.02, std::sqrt((to - from) * (left - right) / 4e6));
    // One more point on every side, where the height is zero.
    grid_ = Grid(3 + static_cast<int>(std::ceil((to - from) / spacing)),
                 3 + static_cast<int>(std::ceil((left - right) / spacing)), from - spacing, right - spacing, spacing, spacing);
    for (const Boulder& b : boulders_) {
      grid_.around(b.x(), b.y(), b.reach(), [&](int i, int j, double x, double y) {
        grid_.at(i, j) = std::max(grid_.at(i, j), static_cast<float>(b.height(x, y)));
      });
    }
  }
  double height(double x, double y) const override { return boulders_.empty() ? 0 : grid_.sample(x, y); }
  std::optional<double> frictionAt(double x, double y) const override {
    return height(x, y) > 0.005 ? std::optional(friction_) : std::nullopt;
  }
  const std::vector<Boulder>* boulders() const override { return &boulders_; }

 private:
  std::vector<Boulder> boulders_;
  double friction_;
  Grid grid_;
};

class Heightmap : public HeightLayer {
 public:
  // The picture's left edge is at x, and its top is on the left of the road.
  static std::unique_ptr<HeightLayer> load(const HeightmapLayer& s, double roadWidth, Diagnostics& diag) {
    int width = 0, height = 0, channels = 0;
    const std::unique_ptr<stbi_us, void (*)(void*)> pixels(
        stbi_load_16(s.file.c_str(), &width, &height, &channels, 1), &stbi_image_free);
    if (!pixels || width < 2 || height < 2) {
      diag.error(s.file, 0, "cannot read this as a picture (use PNG, JPEG or BMP, at least 2 x 2 pixels)");
      return nullptr;
    }
    auto map = std::unique_ptr<Heightmap>(new Heightmap);
    map->width_ = s.width > 0 ? s.width : roadWidth;
    map->length_ = s.length > 0 ? s.length : map->width_ * width / height;
    map->x_ = map->from = s.x;
    map->to = s.x + map->length_;
    map->y_ = s.y;
    map->grid_ = Grid(width, height, s.x, s.y - 0.5 * map->width_, map->length_ / (width - 1),
                      map->width_ / (height - 1));
    for (int j = 0; j < height; ++j) {
      for (int i = 0; i < width; ++i) {
        const stbi_us value = pixels.get()[static_cast<size_t>(height - 1 - j) * static_cast<size_t>(width) +
                                           static_cast<size_t>(i)];
        map->grid_.at(i, j) = static_cast<float>(s.maxHeight * value / 65535.0);
      }
    }
    return map;
  }
  double height(double x, double y) const override {
    if (x < x_ || x > x_ + length_ || std::abs(y - y_) > 0.5 * width_) return 0;
    return grid_.sample(x, y);
  }

 private:
  Heightmap() = default;
  double x_ = 0, y_ = 0, length_ = 1, width_ = 1;
  Grid grid_;
};

class Profile : public HeightLayer {
 public:
  static std::unique_ptr<HeightLayer> load(const ProfileLayer& s, Diagnostics& diag) {
    std::ifstream in(s.file);
    if (!in) {
      diag.error(s.file, 0, "cannot read this file");
      return nullptr;
    }
    auto profile = std::unique_ptr<Profile>(new Profile);
    std::string line;
    size_t columns = 0;
    for (int number = 1; std::getline(in, line); ++number) {
      std::replace_if(line.begin(), line.end(), [](char c) { return c == ',' || c == ';' || c == '\t' || c == '\r'; }, ' ');
      if (line.find_first_not_of(' ') == std::string::npos || line[line.find_first_not_of(' ')] == '#') continue;
      std::istringstream words(line);
      std::vector<double> row;
      for (double v; words >> v;) row.push_back(v);
      if (!words.eof()) {
        if (profile->x_.empty() && row.empty()) continue;  // a heading
        diag.error(s.file, number, "expected only numbers on this line");
        return nullptr;
      }
      if (columns == 0) columns = row.size();
      if (row.size() != columns || columns < 2 || columns > 3) {
        diag.error(s.file, number, "each line needs 'x, height' or 'x, left height, right height'");
        return nullptr;
      }
      if (!profile->x_.empty() && s.x + row[0] <= profile->x_.back()) {
        diag.error(s.file, number, "x must increase from line to line");
        return nullptr;
      }
      profile->x_.push_back(s.x + row[0]);
      profile->left_.push_back(row[1]);
      profile->right_.push_back(row.back());
    }
    if (profile->x_.size() < 2) {
      diag.error(s.file, 0, "a road profile needs at least two lines of numbers");
      return nullptr;
    }
    return profile;
  }
  double height(double x, double y) const override {
    const double at = std::clamp(x, x_.front(), x_.back());
    const auto it = std::upper_bound(x_.begin() + 1, x_.end() - 1, at);
    const size_t i = static_cast<size_t>(it - x_.begin());
    const double t = (at - x_[i - 1]) / (x_[i] - x_[i - 1]);
    const double left = (1 - t) * left_[i - 1] + t * left_[i], right = (1 - t) * right_[i - 1] + t * right_[i];
    const double w = leftness(y);
    return w * left + (1 - w) * right;
  }

 private:
  Profile() = default;
  std::vector<double> x_, left_, right_;
};

void addModel(const MeshLayer& s, TriangleMesh& all, Diagnostics& diag) {
  const auto mesh = loadObj(s.file, diag);
  if (!mesh) return;
  Mat3 turn = Eigen::AngleAxisd(s.yaw, Vec3::UnitZ()).toRotationMatrix();
  if (s.yUp) turn = turn * Eigen::AngleAxisd(kPi / 2, Vec3::UnitX()).toRotationMatrix();
  const int offset = static_cast<int>(all.vertices.size());
  for (const auto& v : mesh->vertices) all.vertices.push_back(s.position + s.scale * (turn * v));
  for (const auto& t : mesh->triangles) all.triangles.push_back({t[0] + offset, t[1] + offset, t[2] + offset});
}

}  // namespace

std::shared_ptr<const Terrain> Terrain::build(const TerrainSpec& spec, Diagnostics& diag) {
  const int errorsBefore = diag.errorCount();
  std::shared_ptr<Terrain> terrain(new Terrain(spec));
  TriangleMesh models;
  for (const auto& layer : spec.layers) {
    std::unique_ptr<HeightLayer> made;
    if (const auto* s = std::get_if<RoughnessLayer>(&layer.shape)) {
      made = std::make_unique<Roughness>(*s, spec.length, spec.width);
    } else if (const auto* s1 = std::get_if<BumpLayer>(&layer.shape)) {
      made = std::make_unique<Bump>(*s1);
    } else if (const auto* s0 = std::get_if<HalfRoundLayer>(&layer.shape)) {
      made = std::make_unique<HalfRound>(*s0);
    } else if (const auto* s2 = std::get_if<StepLayer>(&layer.shape)) {
      made = std::make_unique<Step>(*s2);
    } else if (const auto* s3 = std::get_if<SlopeLayer>(&layer.shape)) {
      made = std::make_unique<Slope>(*s3);
    } else if (const auto* s10 = std::get_if<SideSlopeLayer>(&layer.shape)) {
      made = std::make_unique<SideSlope>(*s10);
    } else if (const auto* s11 = std::get_if<RocksLayer>(&layer.shape)) {
      made = std::make_unique<Rocks>(layRocks(*s11, spec.width), s11->friction);
    } else if (const auto* s12 = std::get_if<BoulderLayer>(&layer.shape)) {
      made = std::make_unique<Rocks>(layRocks(*s12), s12->friction);
    } else if (const auto* s4 = std::get_if<SineLayer>(&layer.shape)) {
      made = std::make_unique<Sine>(*s4);
    } else if (const auto* s5 = std::get_if<PotholeLayer>(&layer.shape)) {
      made = std::make_unique<Pothole>(*s5);
    } else if (const auto* s6 = std::get_if<DitchLayer>(&layer.shape)) {
      made = std::make_unique<Ditch>(*s6);
    } else if (const auto* s7 = std::get_if<HeightmapLayer>(&layer.shape)) {
      made = Heightmap::load(*s7, spec.width, diag);
    } else if (const auto* s8 = std::get_if<ProfileLayer>(&layer.shape)) {
      made = Profile::load(*s8, diag);
    } else if (const auto* s9 = std::get_if<MeshLayer>(&layer.shape)) {
      addModel(*s9, models, diag);
    }
    if (made) terrain->layers_.push_back(std::move(made));
  }
  if (!models.triangles.empty()) terrain->models_ = std::make_unique<MeshSearch>(std::move(models));
  if (diag.errorCount() != errorsBefore) return nullptr;
  return terrain;
}

double Terrain::total(double x, double y, bool withRocks) const {
  // Beyond its borders the terrain carries on at the height of its edge.
  x = std::clamp(x, 0.0, spec_.length);
  y = std::clamp(y, -0.5 * spec_.width, 0.5 * spec_.width);
  double h = 0;
  for (const auto& layer : layers_) {
    if (x < layer->from || x > layer->to || (!withRocks && layer->boulders())) continue;
    h += layer->height(x, y);
  }
  return h;
}

double Terrain::height(double x, double y) const { return total(x, y, true); }
double Terrain::heightWithoutRocks(double x, double y) const { return total(x, y, false); }

std::vector<const Boulder*> Terrain::boulders() const {
  std::vector<const Boulder*> out;
  for (const auto& layer : layers_) {
    if (!layer->boulders()) continue;
    for (const Boulder& b : *layer->boulders()) out.push_back(&b);
  }
  return out;
}

std::optional<double> Terrain::raycast(const Vec3& from, const Vec3& direction, double reach) const {
  const auto clearance = [&](double t) {
    const Vec3 p = from + t * direction;
    return p.z() - height(p.x(), p.y());
  };
  std::optional<double> found;
  double far = clearance(reach);
  if (far <= 0) {
    double near = clearance(0);
    if (near <= 0) return 0;
    // Close in on the crossing: straight-line guesses, with the end that gets
    // stuck pulled in harder each time (the Illinois method).
    double a = 0, b = reach, t = reach;
    int stuck = 0;
    for (int i = 0; i < 12; ++i) {
      t = (a * far - b * near) / (far - near);
      const double c = clearance(t);
      if (std::abs(c) < 1e-6 || b - a < 1e-6) break;
      if (c > 0) {
        a = t;
        near = c;
        if (stuck == 1) far *= 0.5;
        stuck = 1;
      } else {
        b = t;
        far = c;
        if (stuck == -1) near *= 0.5;
        stuck = -1;
      }
    }
    found = t;
  }
  if (models_) {
    if (const auto model = models_->raycast(from, direction, found.value_or(reach))) found = model;
  }
  return found;
}

double Terrain::frictionWithoutRocks(double x, double y) const {
  return patchAt(x, y).value_or(spec_.friction);
}

double Terrain::frictionAt(const Vec3& p) const {
  if (const auto patch = patchAt(p.x(), p.y())) return *patch;  // lies on the rocks too
  double friction = spec_.friction;
  for (const auto& layer : layers_) {
    if (p.x() < layer->from || p.x() > layer->to) continue;
    friction = layer->frictionAt(p.x(), p.y()).value_or(friction);
  }
  return friction;
}

std::optional<double> Terrain::patchAt(double x, double y) const {
  std::optional<double> friction;
  for (const auto& patch : spec_.patches) {
    if (x >= patch.xMin && x <= patch.xMax && y >= patch.yMin && y <= patch.yMax) {
      friction = patch.friction;  // later patches lie on top of earlier ones
    }
  }
  return friction;
}

}  // namespace susp
