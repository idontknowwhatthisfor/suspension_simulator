#include "viewer/terrain_art.hpp"

#include <algorithm>
#include <cmath>
#include <map>

#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr double kApron = 60;  // m of plain ground drawn around the terrain

// Positions of grid lines: evenly spaced, plus extra ones where a feature has
// edges, so that even a sharp kerb is drawn exactly where it is.
std::vector<double> gridLines(double from, double to, double spacing, std::vector<double> extra) {
  const int n = std::max(1, static_cast<int>(std::ceil((to - from) / spacing)));
  for (int i = 0; i <= n; ++i) extra.push_back(from + (to - from) * i / n);
  std::sort(extra.begin(), extra.end());
  std::vector<double> out;
  for (double v : extra) {
    if (v >= from - 1e-9 && v <= to + 1e-9 && (out.empty() || v - out.back() > 1e-4)) out.push_back(v);
  }
  return out;
}

void addSpan(std::vector<double>& lines, double from, double length, int parts) {
  for (int i = 0; i <= parts; ++i) lines.push_back(from + length * i / parts);
}

Color mixed(Color a, Color b, double t) {
  const auto channel = [&](unsigned char x, unsigned char y) {
    return static_cast<unsigned char>(std::lround(x + (y - x) * std::clamp(t, 0.0, 1.0)));
  };
  return {channel(a.r, b.r), channel(a.g, b.g), channel(a.b, b.b), 255};
}

// One boulder, as rings from its top down to the line where it meets the ground.
void addBoulder(MeshBuilder& b, const Boulder& rock, const Terrain& terrain, Color color) {
  const int around = std::clamp(static_cast<int>(2 * kPi * rock.reach() / 0.05), 14, 64);
  const int rings = std::clamp(static_cast<int>(rock.reach() / 0.03), 5, 18);
  const double top = rock.height(rock.x(), rock.y());
  struct Corner {
    Vec3 p, n;
    Color c;
  };
  const auto corner = [&](double x, double y, double sunk) -> Corner {
    const auto surface = [&](double px, double py) { return terrain.heightWithoutRocks(px, py) + rock.height(px, py); };
    constexpr double e = 0.008;
    const Vec3 n(surface(x - e, y) - surface(x + e, y), surface(x, y - e) - surface(x, y + e), 2 * e);
    // Less daylight reaches the gaps between rocks.
    const double light = 0.66 + 0.34 * std::clamp(rock.height(x, y) / (0.6 * top), 0.0, 1.0);
    return {Vec3(x, y, surface(x, y) - sunk), n.normalized(), mixed(BLACK, color, light)};
  };
  // Corners along one spoke, from the middle to the foot and a little below it.
  const auto spoke = [&](int i) {
    const double angle = 2 * kPi * i / around, c = std::cos(angle), s = std::sin(angle);
    double inside = 0, outside = rock.reach();
    for (int k = 0; k < 20; ++k) {
      const double middle = 0.5 * (inside + outside);
      (rock.height(rock.x() + middle * c, rock.y() + middle * s) > 0 ? inside : outside) = middle;
    }
    std::vector<Corner> out;
    for (int k = 0; k <= rings; ++k) {
      const double r = inside * std::pow(static_cast<double>(k) / rings, 0.7);  // closer together near the foot
      out.push_back(corner(rock.x() + r * c, rock.y() + r * s, 0));
    }
    out.push_back(corner(rock.x() + inside * c, rock.y() + inside * s, 0.1));
    return out;
  };
  const std::vector<Corner> first = spoke(0);
  std::vector<Corner> last = first;
  for (int i = 1; i <= around; ++i) {
    std::vector<Corner> next = i == around ? first : spoke(i);
    for (size_t k = 0; k + 1 < next.size(); ++k) {
      const Corner &p = last[k], &q = last[k + 1], &r = next[k + 1], &s = next[k];
      b.triangle({p.p, q.p, r.p}, {p.n, q.n, r.n}, {p.c, q.c, r.c});
      if (k > 0) b.triangle({p.p, r.p, s.p}, {p.n, r.n, s.n}, {p.c, r.c, s.c});
    }
    last.swap(next);
  }
}

}  // namespace

TerrainArt::TerrainArt(const Terrain* terrain) : endless_(!terrain) {
  if (endless_) {
    ground_.push_back({0, 0, makeFlatGround(400)});
    return;
  }
  const TerrainSpec& spec = terrain->spec();
  std::vector<double> xExtra, yExtra;
  for (const auto& layer : spec.layers) {
    if (const auto* b = std::get_if<BumpLayer>(&layer.shape)) {
      addSpan(xExtra, b->x, b->length, 16);
      if (b->width > 0) {
        for (double side : {-0.5, 0.5}) addSpan(yExtra, b->y + side * (b->width - 0.2), side * 0.2, 4);
      }
    } else if (const auto* h = std::get_if<HalfRoundLayer>(&layer.shape)) {
      // Closer together at the foot, where it is steepest.
      for (int i = 0; i <= 16; ++i) xExtra.push_back(h->x + h->radius * (1 - std::cos(kPi * i / 16)));
      if (h->width > 0) {
        for (double side : {-0.5, 0.5}) addSpan(yExtra, h->y + side * (h->width - 0.04), side * 0.04, 1);
      }
    } else if (const auto* s = std::get_if<StepLayer>(&layer.shape)) {
      addSpan(xExtra, s->x, s->ramp, 1);
    } else if (const auto* p = std::get_if<PotholeLayer>(&layer.shape)) {
      addSpan(xExtra, p->x, p->edge, 6);
      addSpan(xExtra, p->x + p->length, -p->edge, 6);
      for (double side : {-0.5, 0.5}) {
        addSpan(yExtra, p->y + side * p->width, -2 * side * p->edge, 6);
      }
    } else if (const auto* d = std::get_if<DitchLayer>(&layer.shape)) {
      addSpan(xExtra, d->x, d->length, 24);
    }
  }
  for (const auto& p : spec.patches) {
    xExtra.insert(xExtra.end(), {p.xMin - 0.001, p.xMin, p.xMax, p.xMax + 0.001});
    yExtra.insert(yExtra.end(), {p.yMin - 0.001, p.yMin, p.yMax, p.yMax + 0.001});
  }

  const double half = 0.5 * spec.width;
  // Finer lines on small terrains; the total stays within a few hundred thousand.
  const double spacing = std::clamp(std::sqrt(spec.length * spec.width / 250000), 0.08, 0.5);
  const std::vector<double> xs = gridLines(0, spec.length, spacing, xExtra);
  std::vector<double> ys = gridLines(-half, half, std::max(spacing, 0.1), yExtra);
  ys.insert(ys.begin(), {-half - kApron, -half - 0.3 * kApron, -half - 0.02});
  ys.insert(ys.end(), {half + 0.02, half + 0.3 * kApron, half + kApron});

  // Rocks are drawn on their own, on top.
  const auto height = [&](double x, double y) { return terrain->heightWithoutRocks(x, y); };
  const auto point = [&](double x, double y) { return Vec3(x, y, height(x, y)); };
  const auto normal = [&](double x, double y) {
    constexpr double e = 0.02;
    return Vec3(height(x - e, y) - height(x + e, y), height(x, y - e) - height(x, y + e), 2 * e).normalized();
  };
  const std::vector<const Boulder*> boulders = terrain->boulders();
  // Colours multiply the ground colour. Grip decides them: grey asphalt, or bare
  // rock where there are boulders, tan dirt, pale blue snow, then ice.
  const auto colorOfGrip = [&](double grip) -> Color {
    const Color ice{150, 200, 250, 255}, snow{214, 234, 255, 255}, dirt{238, 222, 196, 255},
        asphalt{250, 250, 250, 255}, rock{206, 188, 172, 255};
    if (grip < 0.35) return mixed(ice, snow, (grip - 0.1) / 0.2);
    return grip < 0.6 ? mixed(snow, dirt, (grip - 0.35) / 0.1)
                      : mixed(dirt, boulders.empty() ? asphalt : rock, (grip - 0.65) / 0.15);
  };
  const auto color = [&](double x, double y) -> Color {
    // The surroundings are a little darker.
    if (std::abs(y) > half + 0.01 || x < 0 || x > spec.length) return {218, 221, 214, 255};
    return colorOfGrip(terrain->frictionWithoutRocks(x, y));
  };

  const auto addPiece = [&](const std::vector<double>& lines) {
    MeshBuilder b;
    const size_t ny = ys.size();
    std::vector<Vec3> p0(ny), p1(ny), n0(ny), n1(ny);
    std::vector<Color> c0(ny), c1(ny);
    const auto fill = [&](double x, std::vector<Vec3>& p, std::vector<Vec3>& n, std::vector<Color>& c) {
      for (size_t j = 0; j < ny; ++j) p[j] = point(x, ys[j]), n[j] = normal(x, ys[j]), c[j] = color(x, ys[j]);
    };
    fill(lines[0], p0, n0, c0);
    for (size_t i = 1; i < lines.size(); ++i) {
      fill(lines[i], p1, n1, c1);
      for (size_t j = 0; j + 1 < ny; ++j) {
        b.triangle({p0[j], p1[j], p1[j + 1]}, {n0[j], n1[j], n1[j + 1]}, {c0[j], c1[j], c1[j + 1]});
        b.triangle({p0[j], p1[j + 1], p0[j + 1]}, {n0[j], n1[j + 1], n0[j + 1]}, {c0[j], c1[j + 1], c0[j + 1]});
      }
      p0.swap(p1), n0.swap(n1), c0.swap(c1);
    }
    ground_.push_back({lines.front(), lines.back(), b.upload()});
  };
  addPiece({-kApron, -0.3 * kApron, -0.02, 0});
  constexpr double pieceLength = 10;
  for (size_t begin = 0; begin + 1 < xs.size();) {
    size_t end = begin + 1;
    while (end + 1 < xs.size() && xs[end] - xs[begin] < pieceLength) ++end;
    addPiece({xs.begin() + static_cast<long>(begin), xs.begin() + static_cast<long>(end) + 1});
    begin = end;
  }
  addPiece({spec.length, spec.length + 0.02, spec.length + 0.3 * kApron, spec.length + kApron});

  std::map<int, MeshBuilder> rocks;  // by stretch of road
  for (const Boulder* rock : boulders) {
    // They differ a little from each other, unless they are covered in snow or ice.
    const Color stone = mixed({176, 160, 146, 255}, {226, 208, 190, 255}, rock->shade());
    const double grip = terrain->frictionAt({rock->x(), rock->y(), 0});
    addBoulder(rocks[static_cast<int>(std::floor(rock->x() / pieceLength))], *rock, *terrain,
               grip < 0.35 ? colorOfGrip(grip) : stone);
  }
  for (const auto& [stretch, mesh] : rocks) {
    ground_.push_back({(stretch - 1) * pieceLength, (stretch + 2) * pieceLength, mesh.upload()});
  }

  if (const MeshSearch* models = terrain->models()) {
    MeshBuilder b;
    for (const auto& t : models->mesh().triangles) {
      const Vec3& p = models->mesh().vertices[static_cast<size_t>(t[0])];
      const Vec3& q = models->mesh().vertices[static_cast<size_t>(t[1])];
      const Vec3& r = models->mesh().vertices[static_cast<size_t>(t[2])];
      Vec3 n = (q - p).cross(r - p);
      if (n.norm() < 1e-12) continue;
      n.normalize();
      b.triangle({p, q, r}, {n, n, n});
    }
    models_.push_back(b.upload());
  }
}

TerrainArt::~TerrainArt() {
  for (auto& p : ground_) UnloadMesh(p.mesh);
  for (auto& m : models_) UnloadMesh(m);
}

void TerrainArt::draw(Renderer& r, const Vec3& around, double range, const std::vector<GroundShadow>& shadows) const {
  if (endless_) {
    // It comes along with the car, and is wide enough for its edges to be out of sight.
    r.ground(ground_[0].mesh, Vec3(around.x(), around.y(), 0), shadows, 1.0);
    return;
  }
  for (const auto& p : ground_) {
    if (p.xMax >= around.x() - range && p.xMin <= around.x() + range) r.ground(p.mesh, Vec3::Zero(), shadows, 1.0);
  }
  for (const auto& m : models_) {
    r.mesh(m, Vec3::Zero(), Mat3::Identity(), Vec3::Ones(), {168, 134, 104, 255});
  }
}

}  // namespace susp
