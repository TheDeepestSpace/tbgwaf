#include "gfx/MoveMarkerGeometry.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "game/Geometry.h"

namespace gfx {

namespace {

constexpr float kMarkerDrape = 0.45f;
constexpr float kHalfWidth = kStrikeMarkArm * 0.16f;
// How far around a vertex the surface is probed, so the quad reaching a curb
// is already on top of it instead of cutting through its corner.
constexpr float kProbe = 0.04f;
constexpr float kDigitCell = 0.07f;
// The number's distance from the mark's centre, towards the top of the screen.
constexpr float kDigitOffset = kStrikeMarkArm * 0.95f;

// 3x5 digit glyphs, one row per entry, MSB = leftmost column.
constexpr unsigned char kDigitGlyphs[10][5] = {
    {7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1},
    {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1}, {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7}};

// Snaps a ground-plane direction to the nearest world axis.
glm::vec3 SnapToAxis(const glm::vec3& v) {
  if (std::abs(v.x) >= std::abs(v.z)) return glm::vec3(v.x < 0.0f ? -1.0f : 1.0f, 0.0f, 0.0f);
  return glm::vec3(0.0f, 0.0f, v.z < 0.0f ? -1.0f : 1.0f);
}

// The unit cube's twelve triangles, in CubeMesh's face and winding order.
void AppendBox(std::vector<glm::vec3>* out, const glm::vec3& lo, const glm::vec3& size) {
  static const glm::vec3 kCorners[6][4] = {
      {{0, 0, 0}, {1, 0, 0}, {1, 1, 0}, {0, 1, 0}}, {{0, 0, 1}, {1, 0, 1}, {1, 1, 1}, {0, 1, 1}},
      {{0, 0, 0}, {0, 1, 0}, {0, 1, 1}, {0, 0, 1}}, {{1, 0, 0}, {1, 0, 1}, {1, 1, 1}, {1, 1, 0}},
      {{0, 1, 0}, {1, 1, 0}, {1, 1, 1}, {0, 1, 1}}, {{0, 0, 0}, {0, 0, 1}, {1, 0, 1}, {1, 0, 0}}};
  for (int face = 0; face < 6; ++face) {
    // The +Z face winds the other way round.
    static const int kOrder[6] = {0, 1, 2, 2, 3, 0};
    static const int kFront[6] = {0, 2, 1, 2, 0, 3};
    for (const int i : face == 1 ? kFront : kOrder) out->push_back(lo + size * kCorners[face][i]);
  }
}

}  // namespace

bool PatchContainsXZ(const tactics::RoadSurface& patch, float x, float z) {
  if (patch.vertices.size() < 3) return false;
  float area = 0.0f;
  for (size_t i = 0; i < patch.vertices.size(); ++i) {
    const glm::vec3& a = patch.vertices[i];
    const glm::vec3& b = patch.vertices[(i + 1) % patch.vertices.size()];
    area += a.x * b.z - a.z * b.x;
  }
  const float sign = area >= 0.0f ? 1.0f : -1.0f;
  for (size_t i = 0; i < patch.vertices.size(); ++i) {
    const glm::vec3& a = patch.vertices[i];
    const glm::vec3& b = patch.vertices[(i + 1) % patch.vertices.size()];
    if (sign * ((b.x - a.x) * (z - a.z) - (b.z - a.z) * (x - a.x)) < -1e-4f) {
      return false;
    }
  }
  return true;
}

MarkerSurface::MarkerSurface(const tactics::Scene& scene, const glm::vec3& centre, float radius)
    : scene_(scene), refY_(centre.y) {
  // Slack for the containment tests' edge tolerance.
  const float reach = radius + 0.1f;
  const auto near = [&](const std::vector<glm::vec3>& vertices) {
    if (vertices.empty()) return false;
    glm::vec2 lo(std::numeric_limits<float>::infinity()), hi(-lo);
    for (const glm::vec3& v : vertices) {
      lo = glm::min(lo, glm::vec2(v.x, v.z));
      hi = glm::max(hi, glm::vec2(v.x, v.z));
    }
    return lo.x <= centre.x + reach && hi.x >= centre.x - reach && lo.y <= centre.z + reach &&
           hi.y >= centre.z - reach;
  };
  for (const tactics::AABB& slab : scene.sidewalks) {
    if (slab.min.x <= centre.x + reach && slab.max.x >= centre.x - reach &&
        slab.min.z <= centre.z + reach && slab.max.z >= centre.z - reach) {
      slabs_.push_back(&slab);
    }
  }
  for (const tactics::RoadSurface& patch : scene.sidewalkSurfaces) {
    if (near(patch.vertices)) patches_.push_back(&patch);
  }
  for (const tactics::WalkSurface& surface : scene.walkSurfaces) {
    if (surface.dead || surface.climbProxy || surface.vertices.size() < 3 ||
        !near(surface.vertices)) {
      continue;
    }
    Walk walk{&surface, {}, surface.vertices.front().y, surface.vertices.front().y};
    for (const glm::vec3& v : surface.vertices) {
      walk.footprint.emplace_back(v.x, v.z);
      walk.lo = std::min(walk.lo, v.y);
      walk.hi = std::max(walk.hi, v.y);
    }
    walks_.push_back(std::move(walk));
  }
}

float MarkerSurface::HeightAt(float x, float z) const {
  float best = -std::numeric_limits<float>::infinity();
  const auto consider = [&](float y) {
    if (std::fabs(y - refY_) <= kMarkerDrape) best = std::max(best, y);
  };
  consider(scene_.ground.MeshHeightAt(x, z));
  for (const tactics::AABB* slab : slabs_) {
    if (x >= slab->min.x && x <= slab->max.x && z >= slab->min.z && z <= slab->max.z) {
      consider(slab->max.y);
    }
  }
  for (const tactics::RoadSurface* patch : patches_) {
    if (PatchContainsXZ(*patch, x, z)) {
      consider(scene_.ground.Empty() ? patch->vertices.front().y
                                     : scene_.ground.MeshHeightAt(x, z) + 0.12f);
    }
  }
  for (const Walk& walk : walks_) {
    if (!tactics::PointInConvexPolygon({x, z}, walk.footprint)) continue;
    float y = tactics::SurfaceHeightAt(*walk.surface, x, z);
    // Sit on the drawn treads (AppendStairSteps), not the slope under them.
    if (walk.surface->stair && walk.hi - walk.lo >= 0.1f) {
      const float rise = walk.hi - walk.lo;
      const float riser = rise / std::max(1.0f, std::round(rise / 0.19f));
      y = std::min(walk.hi, walk.lo + std::ceil((y - walk.lo) / riser - 1e-3f) * riser);
    }
    consider(y);
  }
  return std::isfinite(best) ? best : refY_;
}

std::vector<glm::vec3> BuildStrikeMarkGeometry(const tactics::Scene& scene,
                                               const glm::vec3& position, const glm::vec3& right) {
  constexpr int kAlong = 24, kAcross = 4;
  constexpr float kLift = 0.025f;
  const MarkerSurface surface(scene, position, kStrikeMarkArm + kHalfWidth + kProbe);
  const glm::vec3 forward = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), right);
  const auto drape = [&](const glm::vec3& p) {
    float y = surface.HeightAt(p.x, p.z);
    for (const glm::vec2& o : {glm::vec2(kProbe, 0.0f), glm::vec2(-kProbe, 0.0f),
                               glm::vec2(0.0f, kProbe), glm::vec2(0.0f, -kProbe)}) {
      y = std::max(y, surface.HeightAt(p.x + o.x, p.z + o.y));
    }
    return glm::vec3(p.x, y + kLift, p.z);
  };
  std::vector<glm::vec3> triangles;
  triangles.reserve(2 * kAlong * kAcross * 6);
  for (const glm::vec3& dir :
       {glm::normalize(right + forward), glm::normalize(right - forward)}) {
    const glm::vec3 side = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), dir) * kHalfWidth;
    std::vector<glm::vec3> grid;
    grid.reserve((kAlong + 1) * (kAcross + 1));
    for (int i = 0; i <= kAlong; ++i) {
      const float s = kStrikeMarkArm * (2.0f * i / kAlong - 1.0f);
      for (int j = 0; j <= kAcross; ++j) {
        grid.push_back(drape(position + dir * s + side * (2.0f * j / kAcross - 1.0f)));
      }
    }
    for (int i = 0; i < kAlong; ++i) {
      for (int j = 0; j < kAcross; ++j) {
        const int k = i * (kAcross + 1) + j;
        for (const int v : {k, k + kAcross + 1, k + kAcross + 2, k, k + kAcross + 2, k + 1}) {
          triangles.push_back(grid[v]);
        }
      }
    }
  }
  return triangles;
}

std::vector<glm::vec3> BuildLegNumberGeometry(const tactics::Scene& scene,
                                              const glm::vec3& position, const glm::mat4& view,
                                              int n) {
  n = std::clamp(n, 0, 99);
  const int digitCount = n >= 10 ? 2 : 1;
  const float cell = kDigitCell;
  const float textWidth = (digitCount * 3 + (digitCount - 1)) * cell;
  const glm::vec3 screenUp = glm::normalize(glm::vec3(-view[0][2], 0.0f, -view[2][2]));
  const glm::vec3 right = SnapToAxis(glm::vec3(view[0][0], 0.0f, view[2][0]));
  const glm::vec3 up = SnapToAxis(screenUp);
  const glm::vec3 center = position + screenUp * kDigitOffset;
  // Two digits: half the text is at most 3.5 cells wide and 2.5 tall.
  const MarkerSurface surface(scene, center, 6.0f * cell);
  std::vector<glm::vec3> triangles;
  for (int d = 0; d < digitCount; ++d) {
    const int digit = digitCount == 2 ? (d == 0 ? n / 10 : n % 10) : n;
    for (int row = 0; row < 5; ++row) {
      for (int col = 0; col < 3; ++col) {
        if (!(kDigitGlyphs[digit][row] & (4 >> col))) continue;
        const float u0 = -textWidth / 2 + (d * 4 + col) * cell;
        const float v0 = 2.5f * cell - (row + 1) * cell;
        const glm::vec3 a = center + right * u0 + up * v0;
        const glm::vec3 b = center + right * (u0 + cell) + up * (v0 + cell);
        const glm::vec3 lo = glm::min(a, b);
        const glm::vec3 hi = glm::max(a, b);
        const float y = surface.HeightAt(0.5f * (lo.x + hi.x), 0.5f * (lo.z + hi.z));
        AppendBox(&triangles, glm::vec3(lo.x, y + 0.01f, lo.z),
                  glm::vec3(hi.x - lo.x, 0.04f, hi.z - lo.z));
      }
    }
  }
  return triangles;
}

}  // namespace gfx
