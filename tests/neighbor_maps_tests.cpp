// Headless tests for the urban surroundings: neighbor layout/haze and the
// underside / simplified meshes. No GL.

#include <chrono>
#include <cmath>
#include <cstdio>
#include <set>

#include "game/MapGenerator.h"
#include "gfx/NeighborMaps.h"

namespace {
int g_failures = 0;
#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures; \
    } \
  } while (0)

void TestLayout() {
  const float h = 50.0f;
  const auto a = gfx::BuildNeighborLayout(h, 123);
  CHECK(a.size() == 48);  // 7x7 grid minus ours.
  int ringCount[4] = {0, 0, 0, 0};
  float minDist = 1e9f;
  for (const auto& p : a) {
    CHECK(p.ring >= 1 && p.ring <= 3);
    ++ringCount[p.ring];
    CHECK(p.variant >= 0 && p.variant < gfx::kNeighborVariants);
    CHECK(p.quarterTurns >= 0 && p.quarterTurns < 4);
    minDist = std::min(minDist, std::max(std::fabs(p.center.x), std::fabs(p.center.y)));
  }
  CHECK(ringCount[1] == 8 && ringCount[2] == 16 && ringCount[3] == 24);
  // Nearest neighbor's edge is kNeighborGapWidths map widths from our edge.
  const float gap = minDist - 2.0f * h;
  CHECK(std::fabs(gap - gfx::kNeighborGapWidths * 2.0f * h) < 1e-3f);
  // Deterministic per seed, varies across seeds.
  const auto b = gfx::BuildNeighborLayout(h, 123);
  const auto c = gfx::BuildNeighborLayout(h, 124);
  bool same = true, differs = false;
  for (size_t i = 0; i < a.size(); ++i) {
    same = same && a[i].variant == b[i].variant && a[i].quarterTurns == b[i].quarterTurns;
    differs = differs || a[i].variant != c[i].variant || a[i].quarterTurns != c[i].quarterTurns;
  }
  CHECK(same && differs);
}

void TestHaze() {
  for (int r = 1; r < gfx::kNeighborRings; ++r) {
    CHECK(gfx::NeighborFog(r + 1) > gfx::NeighborFog(r));
    CHECK(gfx::NeighborDim(r + 1) < gfx::NeighborDim(r));
  }
  CHECK(gfx::NeighborFog(3) < 1.0f && gfx::NeighborFog(1) > 0.0f);
}

void TestUnderside() {
  const auto m = gfx::BuildUndersideMesh(40.0f, tactics::HeightField{});
  float minY = 1e9f, maxY = -1e9f;
  for (const auto& v : m.vertices) {
    minY = std::min(minY, v.pos.y);
    maxY = std::max(maxY, v.pos.y);
  }
  CHECK(std::fabs(minY + gfx::kUndersideDepth) < 1e-5f);  // Flat bottom.
  CHECK(maxY <= 0.0f);                                      // Nothing above ground.
  // Every triangle's winding agrees with its stored normal.
  for (size_t i = 0; i + 2 < m.indices.size(); i += 3) {
    const auto& a = m.vertices[m.indices[i]];
    const auto& b = m.vertices[m.indices[i + 1]];
    const auto& c = m.vertices[m.indices[i + 2]];
    CHECK(glm::dot(glm::cross(b.pos - a.pos, c.pos - a.pos), a.normal) > 0.0f);
  }
  // Raised edge terrain gets a wall up to its height.
  tactics::HeightField hf;
  hf.minX = hf.minZ = -40.0f;
  hf.step = 10.0f;
  hf.nx = hf.nz = 9;
  hf.heights.assign(81, 4.0f);
  const auto raised = gfx::BuildUndersideMesh(40.0f, hf);
  float top = -1e9f;
  for (const auto& v : raised.vertices) top = std::max(top, v.pos.y);
  CHECK(std::fabs(top - 4.0f) < 1e-4f);
}

void TestSimplifiedScene() {
  const tactics::Scene scene = tactics::GenerateUrbanMap(7);
  const auto t0 = std::chrono::steady_clock::now();
  const tactics::Scene other = tactics::GenerateUrbanMap(8, gfx::NeighborMapConfig());
  const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::printf("GenerateUrbanMap: %.1f ms\n", ms);
  const auto m = gfx::BuildSimplifiedSceneMesh(other);
  CHECK(!m.vertices.empty());
  CHECK(m.indices.size() % 3 == 0);
  for (uint32_t i : m.indices) CHECK(i < m.vertices.size());
  CHECK(gfx::NeighborSeed(scene) == gfx::NeighborSeed(scene));
  CHECK(gfx::NeighborSeed(scene) != gfx::NeighborSeed(other));
  // Explosions add rubble and remove buildings/obstacles; the neighbors (which
  // cost ~0.2 s each to regenerate) must not re-seed when that happens.
  tactics::Scene blasted = scene;
  if (!blasted.obstacles.empty()) {
    blasted.obstacles.push_back(blasted.obstacles.front());
    blasted.obstacles.front().bounds.min.x += 3.0f;
    blasted.obstacles.front().dead = true;
  }
  if (!blasted.buildings.empty()) blasted.buildings.pop_back();
  CHECK(gfx::NeighborSeed(scene) == gfx::NeighborSeed(blasted));
  std::printf("simplified: %zu verts, %zu tris (%zu obstacles)\n", m.vertices.size(),
              m.indices.size() / 3, scene.obstacles.size());
}
}  // namespace

int main() {
  TestLayout();
  TestHaze();
  TestUnderside();
  TestSimplifiedScene();
  if (g_failures == 0) {
    std::printf("All neighbor map tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
