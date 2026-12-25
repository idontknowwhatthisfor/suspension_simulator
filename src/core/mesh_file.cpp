#include "core/mesh_file.hpp"

#include <algorithm>
#include <fstream>
#include <numeric>
#include <sstream>

namespace susp {

std::optional<TriangleMesh> loadObj(const std::string& path, Diagnostics& diag) {
  std::ifstream in(path);
  if (!in) {
    diag.error(path, 0, "cannot read this file");
    return std::nullopt;
  }
  TriangleMesh mesh;
  std::string line;
  for (int number = 1; std::getline(in, line); ++number) {
    std::istringstream words(line);
    std::string kind;
    words >> kind;
    if (kind == "v") {
      Vec3 v;
      if (!(words >> v.x() >> v.y() >> v.z()) || !v.allFinite()) {
        diag.error(path, number, "expected three numbers after 'v'");
        return std::nullopt;
      }
      mesh.vertices.push_back(v);
    } else if (kind == "f") {
      std::vector<int> corners;
      for (std::string word; words >> word;) {
        // Each corner is "vertex/texture/normal"; only the vertex matters.
        int index = 0;
        try {
          index = std::stoi(word);
        } catch (const std::exception&) {
          index = 0;
        }
        const int count = static_cast<int>(mesh.vertices.size());
        if (index < 0) index += count + 1;  // counted back from the latest vertex
        if (index < 1 || index > count) {
          diag.error(path, number, "face refers to a vertex that does not exist: '" + word + "'");
          return std::nullopt;
        }
        corners.push_back(index - 1);
      }
      if (corners.size() < 3) {
        diag.error(path, number, "a face needs at least three corners");
        return std::nullopt;
      }
      for (size_t i = 2; i < corners.size(); ++i) {
        mesh.triangles.push_back({corners[0], corners[i - 1], corners[i]});
      }
    }
  }
  if (mesh.triangles.empty()) {
    diag.error(path, 0, "this model has no faces");
    return std::nullopt;
  }
  return mesh;
}

MeshSearch::MeshSearch(TriangleMesh mesh) : mesh_(std::move(mesh)), order_(mesh_.triangles.size()) {
  std::iota(order_.begin(), order_.end(), 0);
  nodes_.reserve(2 * order_.size());
  if (!order_.empty()) build(0, static_cast<int>(order_.size()));
}

int MeshSearch::build(int first, int count) {
  const int index = static_cast<int>(nodes_.size());
  nodes_.emplace_back();
  Vec3 low = Vec3::Constant(1e300), high = -low, middleLow = low, middleHigh = high;
  const auto middle = [&](int t) -> Vec3 {
    const auto& c = mesh_.triangles[static_cast<size_t>(t)];
    return (mesh_.vertices[static_cast<size_t>(c[0])] + mesh_.vertices[static_cast<size_t>(c[1])] +
            mesh_.vertices[static_cast<size_t>(c[2])]) / 3;
  };
  for (int i = first; i < first + count; ++i) {
    const int t = order_[static_cast<size_t>(i)];
    for (int corner : mesh_.triangles[static_cast<size_t>(t)]) {
      low = low.cwiseMin(mesh_.vertices[static_cast<size_t>(corner)]);
      high = high.cwiseMax(mesh_.vertices[static_cast<size_t>(corner)]);
    }
    middleLow = middleLow.cwiseMin(middle(t));
    middleHigh = middleHigh.cwiseMax(middle(t));
  }
  int right = 0;
  if (count > 4) {
    int axis = 0;
    (middleHigh - middleLow).maxCoeff(&axis);
    const int half = count / 2;
    std::nth_element(order_.begin() + first, order_.begin() + first + half, order_.begin() + first + count,
                     [&](int a, int b) { return middle(a)[axis] < middle(b)[axis]; });
    build(first, half);
    right = build(first + half, count - half);
  }
  Node& node = nodes_[static_cast<size_t>(index)];
  node.low = low;
  node.high = high;
  node.first = first;
  node.count = count > 4 ? 0 : count;
  node.right = right;
  return index;
}

std::optional<double> MeshSearch::raycast(const Vec3& from, const Vec3& direction, double reach) const {
  if (nodes_.empty()) return std::nullopt;
  const Vec3 inverse = direction.unaryExpr([](double d) { return 1.0 / (std::abs(d) > 1e-12 ? d : 1e-12); });
  double best = reach;
  bool found = false;
  int stack[64];
  int size = 0;
  stack[size++] = 0;
  while (size > 0) {
    const int index = stack[--size];
    const Node& node = nodes_[static_cast<size_t>(index)];
    const Vec3 a = (node.low - from).cwiseProduct(inverse), b = (node.high - from).cwiseProduct(inverse);
    const double enter = a.cwiseMin(b).maxCoeff(), leave = a.cwiseMax(b).minCoeff();
    if (leave < 0 || enter > leave || enter > best) continue;
    if (node.count == 0) {
      stack[size++] = node.right;
      stack[size++] = index + 1;
      continue;
    }
    for (int i = node.first; i < node.first + node.count; ++i) {
      const int t = order_[static_cast<size_t>(i)];
      const auto& corners = mesh_.triangles[static_cast<size_t>(t)];
      const Vec3& p = mesh_.vertices[static_cast<size_t>(corners[0])];
      const Vec3 e1 = mesh_.vertices[static_cast<size_t>(corners[1])] - p;
      const Vec3 e2 = mesh_.vertices[static_cast<size_t>(corners[2])] - p;
      const Vec3 cross = direction.cross(e2);
      const double det = e1.dot(cross);
      if (std::abs(det) < 1e-14) continue;
      const Vec3 offset = from - p;
      const double u = offset.dot(cross) / det;
      if (u < -1e-9 || u > 1 + 1e-9) continue;
      const Vec3 other = offset.cross(e1);
      const double v = direction.dot(other) / det;
      if (v < -1e-9 || u + v > 1 + 1e-9) continue;
      const double distance = e2.dot(other) / det;
      if (distance >= 0 && distance < best) {
        best = distance;
        found = true;
      }
    }
  }
  return found ? std::optional(best) : std::nullopt;
}

}  // namespace susp
