#include "gfx/NeighborMaps.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace gfx {
namespace {

uint32_t Mix(uint32_t h) {
  h ^= h >> 16;
  h *= 0x7feb352dU;
  h ^= h >> 15;
  h *= 0x846ca68bU;
  h ^= h >> 16;
  return h;
}

void AddQuad(NeighborMesh* m, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
             const glm::vec3& d, const glm::vec3& n) {
  const uint32_t base = static_cast<uint32_t>(m->vertices.size());
  for (const glm::vec3& p : {a, b, c, d}) m->vertices.push_back({p, n});
  for (uint32_t i : {0u, 1u, 2u, 0u, 2u, 3u}) m->indices.push_back(base + i);
}

// Quad wound so its geometric normal is `n`.
void AddFacing(NeighborMesh* m, const glm::vec3& a, const glm::vec3& b, const glm::vec3& c,
               const glm::vec3& d, const glm::vec3& n) {
  if (glm::dot(glm::cross(b - a, c - a), n) >= 0.0f) {
    AddQuad(m, a, b, c, d, n);
  } else {
    AddQuad(m, d, c, b, a, n);
  }
}

}  // namespace

std::vector<NeighborPlacement> BuildNeighborLayout(float mapHalfExtent, uint32_t seed,
                                                   int variants, int rings) {
  std::vector<NeighborPlacement> out;
  const float spacing = 2.0f * mapHalfExtent * (1.0f + kNeighborGapWidths);
  for (int gz = -rings; gz <= rings; ++gz) {
    for (int gx = -rings; gx <= rings; ++gx) {
      if (gx == 0 && gz == 0) continue;
      const uint32_t h = Mix(seed ^ Mix(static_cast<uint32_t>((gx + 16) * 64 + (gz + 16))));
      NeighborPlacement p;
      p.center = glm::vec2(gx * spacing, gz * spacing);
      p.ring = std::max(std::abs(gx), std::abs(gz));
      p.variant = static_cast<int>(h % static_cast<uint32_t>(std::max(1, variants)));
      p.quarterTurns = static_cast<int>((h >> 8) & 3u);
      out.push_back(p);
    }
  }
  return out;
}

float NeighborFog(int ring) {
  const float t = std::clamp(static_cast<float>(ring) / kNeighborRings, 0.0f, 1.0f);
  return 0.08f + 0.30f * t * t;  // 0.11, 0.21, 0.38 for rings 1..3.
}

float NeighborDim(int ring) {
  const float t = std::clamp(static_cast<float>(ring) / kNeighborRings, 0.0f, 1.0f);
  return 1.25f - 0.25f * t;  // Brighter than the map base so they read against the void.
}

uint32_t NeighborSeed(const tactics::Scene& scene) {
  uint32_t h = 0x9e3779b9U;
  uint32_t bits = 0;
  std::memcpy(&bits, &scene.mapHalfExtent, sizeof(bits));
  h = Mix(h ^ bits);
  // Hash only geometry that never changes in play. Obstacles and buildings
  // do (explosions add rubble and remove walls); seeding from them used to
  // re-generate every neighbor terrain (~0.2 s each) on each blast.
  h = Mix(h ^ static_cast<uint32_t>(scene.roads.size()));
  size_t hashed = 0;
  for (const tactics::RoadSurface& road : scene.roads) {
    for (const glm::vec3& p : road.vertices) {
      std::memcpy(&bits, &p.x, sizeof(bits));
      h = Mix(h ^ bits);
      std::memcpy(&bits, &p.z, sizeof(bits));
      h = Mix(h ^ bits);
      if (++hashed >= 16) return h;
    }
  }
  return h;
}

NeighborMesh BuildUndersideMesh(float mapHalfExtent, const tactics::HeightField& terrain,
                                float depth) {
  NeighborMesh m;
  const float h = mapHalfExtent;
  const float bottom = -depth;
  AddFacing(&m, {-h, bottom, -h}, {h, bottom, -h}, {h, bottom, h}, {-h, bottom, h},
            {0.0f, -1.0f, 0.0f});
  // Each wall follows the ground's edge height; flat ground is one quad.
  const int segments = terrain.Empty() ? 1 : std::max(1, static_cast<int>(std::ceil(2.0f * h /
                                                                    std::max(0.5f, terrain.step))));
  const float flatTop = -0.05f;  // The flat ground box's underside.
  struct Edge { glm::vec2 from, to; glm::vec3 normal; };
  const Edge edges[4] = {{{-h, -h}, {h, -h}, {0, 0, -1}},
                         {{h, -h}, {h, h}, {1, 0, 0}},
                         {{h, h}, {-h, h}, {0, 0, 1}},
                         {{-h, h}, {-h, -h}, {-1, 0, 0}}};
  for (const Edge& e : edges) {
    for (int s = 0; s < segments; ++s) {
      const glm::vec2 p0 = glm::mix(e.from, e.to, static_cast<float>(s) / segments);
      const glm::vec2 p1 = glm::mix(e.from, e.to, static_cast<float>(s + 1) / segments);
      // Raised ground needs its wall up to the edge height; lowered ground
      // starts at y=0 so no gap shows.
      const float t0 = terrain.Empty() ? flatTop : std::max(0.0f, terrain.HeightAt(p0.x, p0.y));
      const float t1 = terrain.Empty() ? flatTop : std::max(0.0f, terrain.HeightAt(p1.x, p1.y));
      AddFacing(&m, {p0.x, bottom, p0.y}, {p1.x, bottom, p1.y}, {p1.x, t1, p1.y},
                {p0.x, t0, p0.y}, e.normal);
    }
  }
  return m;
}

NeighborMesh BuildNeighborSlabMesh(float mapHalfExtent, float depth) {
  NeighborMesh m = BuildUndersideMesh(mapHalfExtent, tactics::HeightField{}, depth);
  const float h = mapHalfExtent;
  AddFacing(&m, {-h, -0.05f, -h}, {h, -0.05f, -h}, {h, -0.05f, h}, {-h, -0.05f, h},
            {0.0f, 1.0f, 0.0f});
  return m;
}

tactics::MapGeneratorConfig NeighborMapConfig() {
  tactics::MapGeneratorConfig c;
  c.enterableChance = 0.0f;
  c.maxZiplinesPerBlock = 0;
  c.terrainLevelCount = 0;
  c.elevatedHighway = tactics::OverpassMode::Off;
  return c;
}

NeighborMesh BuildSimplifiedSceneMesh(const tactics::Scene& scene) {
  NeighborMesh m;
  for (const tactics::Obstacle& o : scene.obstacles) {
    if (o.dead || o.navOnly || o.kind != tactics::ObstacleKind::Generic) continue;
    const float y0 = o.bounds.min.y, y1 = o.bounds.max.y;
    if (y1 - y0 < 1.5f) continue;  // Kerbs, crates, low cover.
    std::vector<glm::vec2> ring = o.footprint;
    if (ring.size() < 3) {
      ring = {{o.bounds.min.x, o.bounds.min.z},
              {o.bounds.max.x, o.bounds.min.z},
              {o.bounds.max.x, o.bounds.max.z},
              {o.bounds.min.x, o.bounds.max.z}};
    }
    const size_t n = ring.size();
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : ring) centroid += p;
    centroid /= static_cast<float>(n);
    for (size_t i = 0; i < n; ++i) {
      const glm::vec2 a = ring[i], b = ring[(i + 1) % n];
      glm::vec2 d = b - a;
      const float len = glm::length(d);
      if (len < 1e-4f) continue;
      glm::vec3 normal(d.y / len, 0.0f, -d.x / len);
      // Face outward whichever way the footprint winds.
      if (glm::dot(glm::vec2(normal.x, normal.z), a - centroid) < 0.0f) normal = -normal;
      AddFacing(&m, {a.x, y0, a.y}, {b.x, y0, b.y}, {b.x, y1, b.y}, {a.x, y1, a.y}, normal);
    }
    // Roof: triangle fan (footprints are convex).
    const uint32_t base = static_cast<uint32_t>(m.vertices.size());
    for (const glm::vec2& p : ring) m.vertices.push_back({{p.x, y1, p.y}, {0.0f, 1.0f, 0.0f}});
    for (size_t i = 1; i + 1 < n; ++i) {
      const glm::vec3 e1 = m.vertices[base + i].pos - m.vertices[base].pos;
      const glm::vec3 e2 = m.vertices[base + i + 1].pos - m.vertices[base].pos;
      const bool up = glm::cross(e1, e2).y >= 0.0f;
      m.indices.push_back(base);
      m.indices.push_back(base + static_cast<uint32_t>(up ? i : i + 1));
      m.indices.push_back(base + static_cast<uint32_t>(up ? i + 1 : i));
    }
  }
  return m;
}

}  // namespace gfx
