// Draws lit 3D shapes. Positions are world coordinates in metres, z up.
#pragma once

#include <raylib.h>

#include <array>
#include <vector>

#include "core/math.hpp"

namespace susp {

inline Vector3 toRay(const Vec3& v) {
  return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

// A camera that circles a point: drag to turn, right-drag to slide, scroll to zoom.
class OrbitCamera {
 public:
  Vec3 target = Vec3::Zero();
  double yaw = 0;      // rad, 0 looks from ahead (+x) back at the car
  double pitch = 0.4;  // rad above the horizon
  double distance = 3;
  double shift = 0;    // slides the picture left by this share of its height

  // `active` is false while the pointer is over a control.
  void handleInput(bool active);
  Vec3 eye() const;
  Vec3 slide() const;  // how far `shift` moves the camera sideways, m
  Camera3D camera() const;

 private:
  bool dragging_ = false;
};

// Collects triangles and uploads them as one mesh.
class MeshBuilder {
 public:
  void triangle(const std::array<Vec3, 3>& p, const std::array<Vec3, 3>& n,
                const std::array<Color, 3>& c);
  void triangle(const std::array<Vec3, 3>& p, const std::array<Vec3, 3>& n) {
    triangle(p, n, {WHITE, WHITE, WHITE});
  }
  // Spins a 2D outline (radius, height) about the y axis.
  void revolve(const std::vector<Eigen::Vector2d>& outline, int segments);
  size_t triangleCount() const { return positions_.size() / 9; }
  Mesh upload() const;

 private:
  std::vector<float> positions_, normals_;
  std::vector<unsigned char> colors_;
};

// A dark, soft patch drawn on the ground beneath a part.
struct GroundShadow {
  Vec3 center;
  double yaw = 0;                          // rad
  double halfLength = 0.1, halfWidth = 0.1;  // m
  double softness = 0.1;                   // m over which it fades
  double strength = 0.4;                   // 0 to 1
};

class Renderer {
 public:
  Renderer();
  ~Renderer();
  Renderer(const Renderer&) = delete;
  Renderer& operator=(const Renderer&) = delete;

  // Everything between begin() and end() is seen through `camera`. `travel` is how
  // far the ground moves past in a 60th of a second, m. Lines on it that pass too
  // quickly for the eye to follow blur away.
  void begin(const OrbitCamera& camera, double fogStart, double fogEnd, const Vec3& travel = Vec3::Zero());
  void end();

  void rod(const Vec3& a, const Vec3& b, double radius, Color color);
  void ball(const Vec3& center, double radius, Color color);
  void cone(const Vec3& base, const Vec3& tip, double radius, Color color);
  void box(const Vec3& center, const Mat3& rotation, const Vec3& halfSize, Color color);
  // A helical spring filling the space between two points.
  void coil(const Vec3& a, const Vec3& b, double radius, Color color);
  void mesh(const Mesh& mesh, const Vec3& position, const Mat3& rotation, const Vec3& scale,
            Color color);
  // Drawn with soft shadows, and grid lines that stay in place wherever the mesh is.
  void ground(const Mesh& mesh, const Vec3& position, const std::vector<GroundShadow>& shadows, double gridSize);

 private:
  Matrix alongY(const Vec3& a, const Vec3& b, double radius) const;
  void draw(const Mesh& mesh, const Matrix& transform, Color color);

  Material solid_{}, ground_{};
  Mesh cylinder_{}, sphere_{}, helix_{}, cone_{}, box_{};
  int solidEye_, solidFog_, groundEye_, groundFog_;
  int shadowCount_, shadowPlace_, shadowShape_, gridSize_, travel_;
};

// A flat square of ground, `size` metres across, centred on the origin.
Mesh makeFlatGround(double size);

}  // namespace susp
