#include "viewer/render.hpp"

#include <rlgl.h>

#include <algorithm>
#include <cstring>

#include "viewer/theme.hpp"

namespace susp {

namespace {

constexpr int kMaxShadows = 8;
constexpr double kFieldOfView = 38;  // degrees, vertical

const char* kVertexShader = R"(#version 330
in vec3 vertexPosition;
in vec3 vertexNormal;
in vec4 vertexColor;
uniform mat4 mvp;
uniform mat4 matModel;
uniform mat4 matNormal;
out vec3 worldPosition;
out vec3 worldNormal;
out vec4 tint;
void main() {
  worldPosition = vec3(matModel * vec4(vertexPosition, 1.0));
  worldNormal = mat3(matNormal) * vertexNormal;
  tint = vertexColor;
  gl_Position = mvp * vec4(vertexPosition, 1.0);
}
)";

// Shared by both materials: soft daylight from above and to one side, fading
// into the sky colour with distance.
const char* kLighting = R"(#version 330
in vec3 worldPosition;
in vec3 worldNormal;
in vec4 tint;
uniform vec4 colDiffuse;
uniform vec3 eye;
uniform vec2 fog;
out vec4 finalColor;
const vec3 kSky = vec3(0.925, 0.937, 0.949);
const vec3 kSun = vec3(0.408, 0.306, 0.860);
vec3 shade(vec3 base, float gloss) {
  vec3 n = normalize(worldNormal);
  if (!gl_FrontFacing) n = -n;
  vec3 toEye = normalize(eye - worldPosition);
  float sun = max(dot(n, kSun), 0.0);
  float sky = 0.5 + 0.5 * n.z;
  float shine = pow(max(dot(n, normalize(kSun + toEye)), 0.0), 48.0) * gloss;
  return base * (0.34 + 0.30 * sky + 0.48 * sun) + vec3(shine);
}
vec4 faded(vec3 color, float alpha) {
  float f = smoothstep(fog.x, fog.y, distance(eye, worldPosition));
  return vec4(mix(color, kSky, f), alpha);
}
)";

const char* kSolidMain = R"(
void main() {
  vec4 base = colDiffuse * tint;
  finalColor = faded(shade(base.rgb, 0.22), base.a);
}
)";

const char* kGroundMain = R"(
uniform int shadowCount;
uniform vec4 shadowPlace[8];   // x, y, cos yaw, sin yaw
uniform vec4 shadowShape[8];   // half length, half width, softness, strength
uniform float gridSize;
uniform vec2 travel;
// How much of the lines across each direction is lost to the speed, 0 to 1.
vec2 blurred(float size) { return smoothstep(vec2(0.15), vec2(0.45), travel / size); }
float gridLine(vec2 p, float size, vec2 strength) {
  vec2 cell = p / size;
  vec2 width = fwidth(cell);
  vec2 d = abs(fract(cell - 0.5) - 0.5) / max(width, vec2(1e-6));
  // Fade out where lines would be closer than a few pixels.
  float fade = 1.0 - smoothstep(0.12, 0.35, max(width.x, width.y));
  vec2 line = (1.0 - min(d, 1.0)) * strength;
  return max(line.x, line.y) * fade;
}
void main() {
  vec3 color = colDiffuse.rgb * tint.rgb;
  if (gridSize > 0.0) {
    color *= 1.0 - 0.10 * gridLine(worldPosition.xy, gridSize, 1.0 - blurred(gridSize));
    color *= 1.0 - 0.05 * gridLine(worldPosition.xy, gridSize * 0.25, 1.0 - blurred(gridSize * 0.25));
    // At speed, every tenth line shows how fast the ground goes by.
    color *= 1.0 - 0.20 * gridLine(worldPosition.xy, gridSize * 10.0, blurred(gridSize));
  }
  float light = 1.0;
  for (int i = 0; i < shadowCount; ++i) {
    vec2 d = worldPosition.xy - shadowPlace[i].xy;
    vec2 local = vec2(dot(d, shadowPlace[i].zw), dot(d, vec2(-shadowPlace[i].w, shadowPlace[i].z)));
    vec2 q = max(abs(local) - shadowShape[i].xy, 0.0);
    float s = 1.0 - smoothstep(0.0, shadowShape[i].z, length(q));
    light *= 1.0 - s * shadowShape[i].w;
  }
  finalColor = faded(shade(color, 0.0) * light, 1.0);
}
)";

Material makeMaterial(const std::string& fragmentMain) {
  Material m = LoadMaterialDefault();
  m.shader = LoadShaderFromMemory(kVertexShader, (std::string(kLighting) + fragmentMain).c_str());
  m.shader.locs[SHADER_LOC_MATRIX_MODEL] = GetShaderLocation(m.shader, "matModel");
  m.shader.locs[SHADER_LOC_MATRIX_NORMAL] = GetShaderLocation(m.shader, "matNormal");
  return m;
}

Mesh makeCylinder() {
  MeshBuilder b;
  constexpr int n = 20;
  for (int i = 0; i < n; ++i) {
    const double a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
    const Vec3 r0(std::cos(a0), 0, std::sin(a0)), r1(std::cos(a1), 0, std::sin(a1));
    const Vec3 up = Vec3::UnitY();
    b.triangle({r0, r1 + up, r1}, {r0, r1, r1});
    b.triangle({r0, r0 + up, r1 + up}, {r0, r0, r1});
    b.triangle({Vec3::Zero(), r0, r1}, {-up, -up, -up});
    b.triangle({up, r1 + up, r0 + up}, {up, up, up});
  }
  return b.upload();
}

Mesh makeCone() {
  MeshBuilder b;
  constexpr int n = 20;
  const Vec3 tip = Vec3::UnitY();
  for (int i = 0; i < n; ++i) {
    const double a0 = 2 * kPi * i / n, a1 = 2 * kPi * (i + 1) / n;
    const Vec3 r0(std::cos(a0), 0, std::sin(a0)), r1(std::cos(a1), 0, std::sin(a1));
    const Vec3 n0 = (r0 + tip).normalized(), n1 = (r1 + tip).normalized();
    b.triangle({r0, tip, r1}, {n0, (n0 + n1).normalized(), n1});
    b.triangle({Vec3::Zero(), r0, r1}, {-tip, -tip, -tip});
  }
  return b.upload();
}

Mesh makeBox() {
  MeshBuilder b;
  for (int axis = 0; axis < 3; ++axis) {
    for (double side : {-1.0, 1.0}) {
      const Vec3 n = side * Vec3::Unit(axis);
      const Vec3 u = Vec3::Unit((axis + 1) % 3), v = n.cross(u);
      const Vec3 p = n - u - v, q = n + u - v, r = n + u + v, s = n - u + v;
      b.triangle({p, q, r}, {n, n, n});
      b.triangle({p, r, s}, {n, n, n});
    }
  }
  return b.upload();
}

Mesh makeSphere() {
  MeshBuilder b;
  constexpr int rings = 12, segments = 18;
  const auto at = [](int ring, int segment) {
    const double v = kPi * ring / rings, u = 2 * kPi * segment / segments;
    return Vec3(std::sin(v) * std::cos(u), std::cos(v), std::sin(v) * std::sin(u));
  };
  for (int r = 0; r < rings; ++r) {
    for (int s = 0; s < segments; ++s) {
      const Vec3 a = at(r, s), c = at(r + 1, s), d = at(r + 1, s + 1), e = at(r, s + 1);
      if (r > 0) b.triangle({a, e, d}, {a, e, d});
      if (r < rings - 1) b.triangle({a, d, c}, {a, d, c});
    }
  }
  return b.upload();
}

// Seven turns between y = 0 and y = 1, one unit in radius, with closed ends.
Mesh makeHelix() {
  MeshBuilder b;
  constexpr double turns = 7, wireRadius = 0.14, wireHeight = 0.026;
  constexpr int steps = 210, sides = 8;
  const auto center = [&](double t) {
    // Flatten the first and last turn, as real springs do.
    const double end = 0.5 / turns;
    double y = t;
    if (t < end) y = 0.5 * t * t / end + 0.25 * end;
    if (t > 1 - end) y = 1 - (0.5 * (1 - t) * (1 - t) / end + 0.25 * end);
    y = wireHeight + y * (1 - 2 * wireHeight);
    const double a = 2 * kPi * turns * t;
    return Vec3(std::cos(a), y, std::sin(a));
  };
  const auto ring = [&](double t, int side, Vec3& normal) {
    const Vec3 c = center(t);
    const Vec3 outward = Vec3(c.x(), 0, c.z());
    const double a = 2 * kPi * side / sides;
    normal = std::cos(a) * outward + std::sin(a) * Vec3::UnitY();
    return Vec3(c + std::cos(a) * wireRadius * outward + std::sin(a) * wireHeight * Vec3::UnitY());
  };
  for (int i = 0; i < steps; ++i) {
    const double t0 = static_cast<double>(i) / steps, t1 = static_cast<double>(i + 1) / steps;
    for (int s = 0; s < sides; ++s) {
      Vec3 n00, n01, n10, n11;
      const Vec3 p00 = ring(t0, s, n00), p01 = ring(t0, s + 1, n01);
      const Vec3 p10 = ring(t1, s, n10), p11 = ring(t1, s + 1, n11);
      b.triangle({p00, p11, p10}, {n00, n11, n10});
      b.triangle({p00, p01, p11}, {n00, n01, n11});
    }
  }
  return b.upload();
}

}  // namespace

// ---- camera -------------------------------------------------------------------

void OrbitCamera::handleInput(bool active) {
  const bool left = IsMouseButtonDown(MOUSE_BUTTON_LEFT);
  const bool right = IsMouseButtonDown(MOUSE_BUTTON_RIGHT) || IsMouseButtonDown(MOUSE_BUTTON_MIDDLE);
  const bool pressed = IsMouseButtonPressed(MOUSE_BUTTON_LEFT) ||
                       IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) ||
                       IsMouseButtonPressed(MOUSE_BUTTON_MIDDLE);
  if (pressed) dragging_ = active;
  if (!left && !right) dragging_ = false;
  if (dragging_) {
    const Vector2 move = GetMouseDelta();
    if (right || IsKeyDown(KEY_LEFT_SHIFT)) {
      const Vec3 forward = (target - eye()).normalized();
      const Vec3 side = forward.cross(Vec3::UnitZ()).normalized();
      const double scale = 0.0012 * distance;
      target += scale * (-move.x * side + move.y * side.cross(forward));
    } else {
      yaw -= 0.006 * move.x;
      pitch = std::clamp(pitch + 0.006 * move.y, -0.2, 1.5);
    }
  }
  if (active) {
    distance = std::clamp(distance * std::exp(-0.1 * GetMouseWheelMove()), 0.4, 200.0);
  }
}

Vec3 OrbitCamera::eye() const {
  return target + distance * Vec3(std::cos(pitch) * std::cos(yaw), std::cos(pitch) * std::sin(yaw),
                                  std::sin(pitch));
}

Vec3 OrbitCamera::slide() const {
  const Vec3 side(-std::sin(yaw), std::cos(yaw), 0);  // to the right on screen
  return shift * 2 * distance * std::tan(0.5 * kFieldOfView * kDeg) * side;
}

Camera3D OrbitCamera::camera() const {
  Camera3D c{};
  c.position = toRay(eye() + slide());
  c.target = toRay(target + slide());
  c.up = {0, 0, 1};
  c.fovy = static_cast<float>(kFieldOfView);
  c.projection = CAMERA_PERSPECTIVE;
  return c;
}

// ---- meshes -------------------------------------------------------------------

void MeshBuilder::triangle(const std::array<Vec3, 3>& p, const std::array<Vec3, 3>& n,
                           const std::array<Color, 3>& c) {
  for (size_t i = 0; i < 3; ++i) {
    for (int k = 0; k < 3; ++k) {
      positions_.push_back(static_cast<float>(p[i][k]));
      normals_.push_back(static_cast<float>(n[i][k]));
    }
    colors_.insert(colors_.end(), {c[i].r, c[i].g, c[i].b, c[i].a});
  }
}

void MeshBuilder::revolve(const std::vector<Eigen::Vector2d>& outline, int segments) {
  const size_t n = outline.size();
  // Smooth normals along the outline, averaged from neighbouring edges.
  std::vector<Eigen::Vector2d> normals(n, Eigen::Vector2d::Zero());
  for (size_t i = 0; i + 1 < n; ++i) {
    const Eigen::Vector2d edge = (outline[i + 1] - outline[i]).normalized();
    const Eigen::Vector2d normal(edge.y(), -edge.x());
    normals[i] += normal;
    normals[i + 1] += normal;
  }
  for (auto& v : normals) v.normalize();
  const auto spin = [](const Eigen::Vector2d& v, double angle) {
    return Vec3(v.x() * std::cos(angle), v.y(), v.x() * std::sin(angle));
  };
  for (int s = 0; s < segments; ++s) {
    const double a0 = 2 * kPi * s / segments, a1 = 2 * kPi * (s + 1) / segments;
    for (size_t i = 0; i + 1 < n; ++i) {
      const Vec3 p00 = spin(outline[i], a0), p01 = spin(outline[i], a1);
      const Vec3 p10 = spin(outline[i + 1], a0), p11 = spin(outline[i + 1], a1);
      const Vec3 n00 = spin(normals[i], a0), n01 = spin(normals[i], a1);
      const Vec3 n10 = spin(normals[i + 1], a0), n11 = spin(normals[i + 1], a1);
      triangle({p00, p11, p01}, {n00, n11, n01});
      triangle({p00, p10, p11}, {n00, n10, n11});
    }
  }
}

Mesh MeshBuilder::upload() const {
  Mesh mesh{};
  mesh.triangleCount = static_cast<int>(triangleCount());
  mesh.vertexCount = 3 * mesh.triangleCount;
  // raylib frees these with its own allocator.
  const auto copy = [](const auto& from) {
    using T = typename std::decay_t<decltype(from)>::value_type;
    T* to = static_cast<T*>(MemAlloc(static_cast<unsigned>(from.size() * sizeof(T))));
    std::copy(from.begin(), from.end(), to);
    return to;
  };
  mesh.vertices = copy(positions_);
  mesh.normals = copy(normals_);
  mesh.colors = copy(colors_);
  UploadMesh(&mesh, false);
  return mesh;
}

Mesh makeFlatGround(double size) {
  MeshBuilder b;
  const double h = 0.5 * size;
  const Vec3 up = Vec3::UnitZ();
  b.triangle({Vec3(-h, -h, 0), Vec3(h, -h, 0), Vec3(h, h, 0)}, {up, up, up});
  b.triangle({Vec3(-h, -h, 0), Vec3(h, h, 0), Vec3(-h, h, 0)}, {up, up, up});
  return b.upload();
}

// ---- renderer -----------------------------------------------------------------

Renderer::Renderer()
    : solid_(makeMaterial(kSolidMain)),
      ground_(makeMaterial(kGroundMain)),
      cylinder_(makeCylinder()),
      sphere_(makeSphere()),
      helix_(makeHelix()),
      cone_(makeCone()),
      box_(makeBox()) {
  solidEye_ = GetShaderLocation(solid_.shader, "eye");
  solidFog_ = GetShaderLocation(solid_.shader, "fog");
  groundEye_ = GetShaderLocation(ground_.shader, "eye");
  groundFog_ = GetShaderLocation(ground_.shader, "fog");
  shadowCount_ = GetShaderLocation(ground_.shader, "shadowCount");
  shadowPlace_ = GetShaderLocation(ground_.shader, "shadowPlace");
  shadowShape_ = GetShaderLocation(ground_.shader, "shadowShape");
  gridSize_ = GetShaderLocation(ground_.shader, "gridSize");
  travel_ = GetShaderLocation(ground_.shader, "travel");
}

Renderer::~Renderer() {
  UnloadMesh(cylinder_);
  UnloadMesh(sphere_);
  UnloadMesh(helix_);
  UnloadMesh(cone_);
  UnloadMesh(box_);
  UnloadMaterial(solid_);
  UnloadMaterial(ground_);
}

void Renderer::begin(const OrbitCamera& camera, double fogStart, double fogEnd, const Vec3& travel) {
  const Vector3 eye = toRay(camera.eye());
  const float fog[2] = {static_cast<float>(fogStart), static_cast<float>(fogEnd)};
  SetShaderValue(solid_.shader, solidEye_, &eye, SHADER_UNIFORM_VEC3);
  SetShaderValue(solid_.shader, solidFog_, fog, SHADER_UNIFORM_VEC2);
  SetShaderValue(ground_.shader, groundEye_, &eye, SHADER_UNIFORM_VEC3);
  SetShaderValue(ground_.shader, groundFog_, fog, SHADER_UNIFORM_VEC2);
  const float past[2] = {static_cast<float>(std::abs(travel.x())), static_cast<float>(std::abs(travel.y()))};
  SetShaderValue(ground_.shader, travel_, past, SHADER_UNIFORM_VEC2);
  rlSetClipPlanes(0.05, 1000.0);
  BeginMode3D(camera.camera());
  rlDisableBackfaceCulling();
}

void Renderer::end() {
  rlEnableBackfaceCulling();
  EndMode3D();
}

Matrix Renderer::alongY(const Vec3& a, const Vec3& b, double radius) const {
  const Vec3 along = b - a;
  const Vec3 u = along.norm() > 1e-9 ? anyPerpendicular(along) : Vec3::UnitX();
  const Vec3 w = u.cross(along.normalized());
  Matrix m{};
  const Vec3 x = radius * u, z = radius * w;
  m.m0 = static_cast<float>(x.x()), m.m1 = static_cast<float>(x.y()), m.m2 = static_cast<float>(x.z());
  m.m4 = static_cast<float>(along.x()), m.m5 = static_cast<float>(along.y()),
  m.m6 = static_cast<float>(along.z());
  m.m8 = static_cast<float>(z.x()), m.m9 = static_cast<float>(z.y()), m.m10 = static_cast<float>(z.z());
  m.m12 = static_cast<float>(a.x()), m.m13 = static_cast<float>(a.y()), m.m14 = static_cast<float>(a.z());
  m.m15 = 1;
  return m;
}

void Renderer::draw(const Mesh& mesh, const Matrix& transform, Color color) {
  solid_.maps[MATERIAL_MAP_DIFFUSE].color = color;
  DrawMesh(mesh, solid_, transform);
}

void Renderer::rod(const Vec3& a, const Vec3& b, double radius, Color color) {
  if ((b - a).norm() > 1e-6) draw(cylinder_, alongY(a, b, radius), color);
}

void Renderer::ball(const Vec3& center, double radius, Color color) {
  draw(sphere_, alongY(center, center + Vec3(0, 0, radius), radius), color);
}

void Renderer::cone(const Vec3& base, const Vec3& tip, double radius, Color color) {
  if ((tip - base).norm() > 1e-6) draw(cone_, alongY(base, tip, radius), color);
}

void Renderer::box(const Vec3& center, const Mat3& rotation, const Vec3& halfSize, Color color) {
  mesh(box_, center, rotation, halfSize, color);
}

void Renderer::coil(const Vec3& a, const Vec3& b, double radius, Color color) {
  if ((b - a).norm() > 1e-3) draw(helix_, alongY(a, b, radius), color);
}

void Renderer::mesh(const Mesh& mesh, const Vec3& position, const Mat3& rotation,
                    const Vec3& scale, Color color) {
  const Mat3 r = rotation * scale.asDiagonal();
  Matrix m{};
  m.m0 = static_cast<float>(r(0, 0)), m.m1 = static_cast<float>(r(1, 0)), m.m2 = static_cast<float>(r(2, 0));
  m.m4 = static_cast<float>(r(0, 1)), m.m5 = static_cast<float>(r(1, 1)), m.m6 = static_cast<float>(r(2, 1));
  m.m8 = static_cast<float>(r(0, 2)), m.m9 = static_cast<float>(r(1, 2)), m.m10 = static_cast<float>(r(2, 2));
  m.m12 = static_cast<float>(position.x()), m.m13 = static_cast<float>(position.y()),
  m.m14 = static_cast<float>(position.z());
  m.m15 = 1;
  draw(mesh, m, color);
}

void Renderer::ground(const Mesh& mesh, const Vec3& position, const std::vector<GroundShadow>& shadows,
                      double gridSize) {
  float place[4 * kMaxShadows] = {}, shape[4 * kMaxShadows] = {};
  const int count = std::min<int>(kMaxShadows, static_cast<int>(shadows.size()));
  for (int i = 0; i < count; ++i) {
    const GroundShadow& s = shadows[static_cast<size_t>(i)];
    float* p = place + 4 * i;
    float* q = shape + 4 * i;
    p[0] = static_cast<float>(s.center.x()), p[1] = static_cast<float>(s.center.y());
    p[2] = static_cast<float>(std::cos(s.yaw)), p[3] = static_cast<float>(std::sin(s.yaw));
    q[0] = static_cast<float>(s.halfLength), q[1] = static_cast<float>(s.halfWidth);
    q[2] = static_cast<float>(s.softness), q[3] = static_cast<float>(s.strength);
  }
  const float grid = static_cast<float>(gridSize);
  SetShaderValue(ground_.shader, shadowCount_, &count, SHADER_UNIFORM_INT);
  SetShaderValueV(ground_.shader, shadowPlace_, place, SHADER_UNIFORM_VEC4, kMaxShadows);
  SetShaderValueV(ground_.shader, shadowShape_, shape, SHADER_UNIFORM_VEC4, kMaxShadows);
  SetShaderValue(ground_.shader, gridSize_, &grid, SHADER_UNIFORM_FLOAT);
  ground_.maps[MATERIAL_MAP_DIFFUSE].color = theme::kGround;
  Matrix m{};
  m.m0 = m.m5 = m.m10 = m.m15 = 1;
  m.m12 = static_cast<float>(position.x()), m.m13 = static_cast<float>(position.y()),
  m.m14 = static_cast<float>(position.z());
  DrawMesh(mesh, ground_, m);
}

}  // namespace susp
