// The move marker's draped geometry (strike mark and leg number): narrowing
// the scene to the surfaces around the marker must not change a single vertex,
// and must actually narrow -- probing every surface of a dense city per vertex
// cost tens of milliseconds a frame (issue #392).

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "gfx/MoveMarkerGeometry.h"

namespace {

int gFailures = 0;

#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++gFailures; \
    } \
  } while (0)

void TestNarrowedSurfaceMatchesWholeScene() {
  const tactics::Scene scene = tactics::GenerateUrbanMap(2024);
  // Marker spots on the things it drapes over: stairs, decks, floors, roofs,
  // and the sidewalk curbs.
  std::vector<glm::vec3> spots;
  for (size_t i = 0; i < scene.walkSurfaces.size(); i += 61) {
    const tactics::WalkSurface& surface = scene.walkSurfaces[i];
    if (!surface.dead && surface.vertices.size() >= 3) {
      spots.push_back(tactics::SurfaceCenter(surface));
      spots.push_back(surface.vertices.front());
    }
  }
  for (size_t i = 0; i < scene.sidewalkSurfaces.size(); i += 17) {
    spots.push_back(scene.sidewalkSurfaces[i].vertices.front());
  }
  CHECK(spots.size() > 100);

  constexpr float kRadius = 0.7f;
  size_t mostCandidates = 0;
  for (const glm::vec3& spot : spots) {
    const gfx::MarkerSurface near(scene, spot, kRadius);
    const gfx::MarkerSurface whole(scene, spot, 1e6f);
    mostCandidates = std::max(mostCandidates, near.CandidateCount());
    int mismatches = 0;
    for (int i = -7; i <= 7; ++i) {
      for (int j = -7; j <= 7; ++j) {
        const float x = spot.x + 0.1f * i, z = spot.z + 0.1f * j;
        if (near.HeightAt(x, z) != whole.HeightAt(x, z)) ++mismatches;
      }
    }
    CHECK(mismatches == 0);
  }
  CHECK(mostCandidates < scene.walkSurfaces.size() / 20);
}

void TestGeometryShape() {
  const tactics::Scene scene;  // Flat, empty ground.
  const glm::vec3 at(1.0f, 0.0f, 2.0f);
  const std::vector<glm::vec3> mark =
      gfx::BuildStrikeMarkGeometry(scene, at, glm::vec3(1.0f, 0.0f, 0.0f));
  CHECK(mark.size() == 2 * 24 * 4 * 6);
  for (const glm::vec3& v : mark) {
    CHECK(std::fabs(v.y - 0.025f) < 1e-6f);
    CHECK(glm::length(glm::vec2(v.x - at.x, v.z - at.z)) < 0.6f);
  }
  const glm::mat4 view = glm::lookAt(glm::vec3(0.0f, 10.0f, 10.0f), glm::vec3(0.0f),
                                     glm::vec3(0.0f, 1.0f, 0.0f));
  // "1" lights 8 cells, each a box of 12 triangles.
  CHECK(gfx::BuildLegNumberGeometry(scene, at, view, 1).size() == 8 * 36);
}

}  // namespace

int main() {
  TestNarrowedSurfaceMatchesWholeScene();
  TestGeometryShape();
  if (gFailures == 0) {
    std::printf("All move marker tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", gFailures);
  return 1;
}
