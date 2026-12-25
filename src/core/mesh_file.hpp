// 3D models used as obstacles.
#pragma once

#include <array>
#include <optional>
#include <string>
#include <vector>

#include "core/diagnostics.hpp"
#include "core/math.hpp"

namespace susp {

struct TriangleMesh {
  std::vector<Vec3> vertices;
  std::vector<std::array<int, 3>> triangles;
};

// Reads the shapes in a Wavefront OBJ file. Materials are ignored.
std::optional<TriangleMesh> loadObj(const std::string& path, Diagnostics& diag);

// Finds the first triangle hit by a ray quickly, using nested boxes.
class MeshSearch {
 public:
  explicit MeshSearch(TriangleMesh mesh);
  // Distance to the nearest triangle, if that is within `reach`.
  std::optional<double> raycast(const Vec3& from, const Vec3& direction, double reach) const;
  const TriangleMesh& mesh() const { return mesh_; }

 private:
  struct Node {
    Vec3 low, high;
    int first = 0, count = 0;  // triangles, for a leaf
    int right = 0;             // second child; the first is the next node
  };
  int build(int first, int count);

  TriangleMesh mesh_;
  std::vector<int> order_;
  std::vector<Node> nodes_;
};

}  // namespace susp
