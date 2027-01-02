// Headless logic tests for Stage A: navmesh/pathfinding, raycast LOS/FOV,
// WEGO round phases, and the click-driven game state machine. No SDL/GL/ImGui
// dependency, so this runs in plain CI without a display.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <sstream>
#include <vector>

#include "game/ActionChain.h"
#include "game/BuilderScene.h"
#include "game/Collapse.h"
#include "game/Destruction.h"
#include "game/FacadeTrim.h"
#include "game/Support.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "game/NavMesh.h"
#include "game/Raycast.h"
#include "game/Scene.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "game/Visibility.h"

namespace {

int g_failures = 0;


void ReportFailure(const char* file, int line, const char* expr) {
  std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", file, line, expr);
  ++g_failures;
}

#define CHECK(expr) \
  do { \
    if (!(expr)) ReportFailure(__FILE__, __LINE__, #expr); \
  } while (0)

using namespace tactics;

// The original open-lane 20x20 layout (walls at z=+-4, four crates). Many
// tests rely on its clear middle lane; the richer default scene has no
// initial sightlines between squads (see TestDefaultSceneSquadsStartHidden).
tactics::Scene LegacyScene() {
  auto box = [](float cx, float cz, float hx, float hz, float h) {
    return tactics::AABB{glm::vec3(cx - hx, 0.0f, cz - hz), glm::vec3(cx + hx, h, cz + hz)};
  };
  tactics::Scene scene;
  scene.obstacles.push_back(tactics::Obstacle{box(0.0f, -4.0f, 1.0f, 2.0f, 2.0f)});
  scene.obstacles.push_back(tactics::Obstacle{box(0.0f, 4.0f, 1.0f, 2.0f, 2.0f)});
  // Crates with a ramp up onto their top (issue #40), ramps away from the walls.
  tactics::AddClimbableBox(&scene, box(-4.0f, 6.5f, 0.6f, 0.6f, 1.2f), {1.0f, 0.0f});
  tactics::AddClimbableBox(&scene, box(4.0f, -6.5f, 0.6f, 0.6f, 1.2f), {-1.0f, 0.0f});
  tactics::AddClimbableBox(&scene, box(-3.5f, -7.5f, 0.6f, 0.6f, 1.2f), {1.0f, 0.0f});
  tactics::AddClimbableBox(&scene, box(3.5f, 7.5f, 0.6f, 0.6f, 1.2f), {0.0f, 1.0f});
  const float rows[3] = {-4.0f, 0.0f, 4.0f};
  for (int i = 0; i < 3; ++i) {
    tactics::Unit blue;
    blue.id = i;
    blue.team = tactics::Team::Blue;
    blue.position = glm::vec3(-8.0f, 0.0f, rows[i]);
    blue.facingYaw = 0.0f;
    scene.units.push_back(blue);
  }
  for (int i = 0; i < 3; ++i) {
    tactics::Unit red;
    red.id = 3 + i;
    red.team = tactics::Team::Red;
    red.position = glm::vec3(8.0f, 0.0f, rows[i]);
    red.facingYaw = 3.14159265358979f;
    scene.units.push_back(red);
  }
  return scene;
}

constexpr float kPi = 3.14159265358979323846f;

// Coarse sampling check: true if the closed segment [a,b] ever enters the
// strict interior of `box` (XZ only). Used to confirm a path doesn't cut
// through an obstacle footprint.
bool SegmentEntersFootprint(const glm::vec3& a, const glm::vec3& b, const AABB& box) {
  constexpr int kSamples = 400;
  for (int i = 0; i <= kSamples; ++i) {
    const float t = static_cast<float>(i) / kSamples;
    const float x = a.x + (b.x - a.x) * t;
    const float z = a.z + (b.z - a.z) * t;
    constexpr float kInset = 1e-3f;
    if (x > box.min.x + kInset && x < box.max.x - kInset && z > box.min.z + kInset &&
        z < box.max.z - kInset) {
      return true;
    }
  }
  return false;
}

bool PathEntersFootprint(const std::vector<glm::vec3>& path, const AABB& box) {
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    if (SegmentEntersFootprint(path[i], path[i + 1], box)) return true;
  }
  return false;
}

void TestNavMeshRoutesAroundObstacle() {
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-2.0f, 0.0f, -2.0f), glm::vec3(2.0f, 2.0f, 2.0f)},
  };
  NavMesh nav;
  nav.Build(obstacles, /*mapHalfExtent=*/10.0f, /*agentRadius=*/0.4f);

  const glm::vec3 start(-8.0f, 0.0f, 0.0f);
  const glm::vec3 goal(8.0f, 0.0f, 0.0f);

  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));
  CHECK(path.size() >= 2);
  CHECK(glm::distance(path.front(), start) < 1e-3f);
  CHECK(glm::distance(path.back(), goal) < 1e-3f);
  CHECK(!PathEntersFootprint(path, obstacles[0]));

  // A direct straight line WOULD cross the obstacle, proving the detour is
  // actually necessary (i.e. this test would fail to catch a no-op navmesh).
  CHECK(SegmentEntersFootprint(start, goal, obstacles[0]));

  // The path should have picked up at least one bend to go around the box.
  CHECK(path.size() > 2);
}

// Two diamond (45-degree) footprints with a gap between their tips. The
// padded AABBs cover the corridor flanking the gap, but ground pathing treats
// it as free, so the mesh cells (and the debug overlay) must cover it too.
void TestNavMeshCellsCoverThinLedgeBetweenRotatedFootprints() {
  auto diamond = [](float cz) {
    Obstacle o;
    o.bounds = AABB{glm::vec3(-3.0f, 0.0f, cz - 3.0f), glm::vec3(3.0f, 3.0f, cz + 3.0f)};
    o.footprint = {{0.0f, cz - 3.0f}, {3.0f, cz}, {0.0f, cz + 3.0f}, {-3.0f, cz}};
    return o;
  };
  // Tips at z = -1 and z = +1.
  const std::vector<Obstacle> obstacles = {diamond(-4.0f), diamond(4.0f)};
  NavMesh nav;
  nav.Build(obstacles, /*mapHalfExtent=*/12.0f, /*agentRadius=*/0.4f);

  const glm::vec3 start(-9.0f, 0.0f, 0.0f);
  const glm::vec3 goal(9.0f, 0.0f, 0.0f);
  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));
  // Every sample of the walked path must sit inside a mesh cell.
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    for (int k = 0; k <= 20; ++k) {
      const glm::vec3 p = glm::mix(path[i], path[i + 1], k / 20.0f);
      bool covered = false;
      for (const NavCell& cell : nav.Cells()) covered |= cell.Contains(p.x, p.z);
      CHECK(covered);
    }
  }
  // Free flank beside the gap, outside the diamonds but inside their AABBs.
  CHECK(nav.IsWalkable(2.0f, -2.0f));
  bool flankCovered = false;
  for (const NavCell& cell : nav.Cells()) flankCovered |= cell.Contains(2.0f, -2.0f);
  CHECK(flankCovered);
  // Inside a diamond stays uncovered.
  for (const NavCell& cell : nav.Cells()) CHECK(!cell.Contains(0.0f, -4.0f));
}

void TestNavMeshDirectPathWhenUnobstructed() {
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-2.0f, 0.0f, 5.0f), glm::vec3(2.0f, 2.0f, 9.0f)},
  };
  NavMesh nav;
  nav.Build(obstacles, 10.0f, 0.4f);

  const glm::vec3 start(-8.0f, 0.0f, -8.0f);
  const glm::vec3 goal(8.0f, 0.0f, -8.0f);
  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));
  // Far from the obstacle, the funnel should collapse to a straight line.
  CHECK(path.size() == 2);
}

void TestNavMeshRejectsPointsInsideObstacle() {
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-2.0f, 0.0f, -2.0f), glm::vec3(2.0f, 2.0f, 2.0f)},
  };
  NavMesh nav;
  nav.Build(obstacles, 10.0f, 0.4f);
  CHECK(!nav.IsWalkable(0.0f, 0.0f));
  CHECK(nav.IsWalkable(5.0f, 5.0f));

  std::vector<glm::vec3> path;
  CHECK(!nav.FindPath(glm::vec3(-8, 0, 0), glm::vec3(0, 0, 0), &path));
}

void TestNavMeshPathIsTight() {
  // One box padded to [-2.4, 2.4]^2. The shortest path from start to goal
  // wraps the padded corners, so its length is computable analytically.
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-2.0f, 0.0f, -2.0f), glm::vec3(2.0f, 2.0f, 2.0f)},
  };
  NavMesh nav;
  nav.Build(obstacles, 10.0f, 0.4f);

  const glm::vec3 start(-8.0f, 0.0f, -1.0f);
  const glm::vec3 goal(8.0f, 0.0f, 1.0f);
  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));

  float length = 0.0f;
  for (size_t i = 0; i + 1 < path.size(); ++i) length += glm::distance(path[i], path[i + 1]);

  const float c = 2.4f;
  auto viaCorners = [&](float z) {
    return glm::distance(start, glm::vec3(-c, 0, z)) + 2.0f * c +
           glm::distance(glm::vec3(c, 0, z), goal);
  };
  const float optimal = std::fmin(viaCorners(-c), viaCorners(c));
  CHECK(length <= optimal + 1e-3f);

  // Every interior vertex must be a padded obstacle corner (no mid-cell or
  // portal-midpoint wobble), and the path must stay outside the padded box.
  CHECK(path.size() == 4);
  for (size_t i = 1; i + 1 < path.size(); ++i) {
    CHECK(std::fabs(std::fabs(path[i].x) - c) < 1e-3f);
    CHECK(std::fabs(std::fabs(path[i].z) - c) < 1e-3f);
  }
}

// Issue #40: a crate is climbed over its ramp surface, not by flag. The top
// surface sits at the crate's nominal height, the box stops just under it.
void TestNavMeshClimbsOntoCrateOverRamp() {
  Scene scene;
  const int crate = AddClimbableBox(
      &scene, AABB{glm::vec3(-1.0f, 0.0f, -1.0f), glm::vec3(1.0f, 1.2f, 1.0f)}, {-1.0f, 0.0f});
  CHECK(scene.obstacles.size() == 1 && scene.walkSurfaces.size() == 2);
  CHECK(std::fabs(scene.obstacles[crate].bounds.max.y - (1.2f - kClimbTopLift)) < 1e-5f);
  const WalkSurface& top = scene.walkSurfaces[0];
  const WalkSurface& ramp = scene.walkSurfaces[1];
  CHECK(!top.connectsToGround && ramp.connectsToGround);
  for (const glm::vec3& v : top.vertices) CHECK(std::fabs(v.y - 1.2f) < 1e-5f);
  // The ramp leans on the -X face and reaches the ground 1.2 further out.
  float lowest = 10.0f, highest = -10.0f, minX = 10.0f;
  for (const glm::vec3& v : ramp.vertices) {
    lowest = std::min(lowest, v.y);
    highest = std::max(highest, v.y);
    minX = std::min(minX, v.x);
  }
  CHECK(std::fabs(lowest) < 1e-5f && std::fabs(highest - 1.2f) < 1e-5f);
  CHECK(std::fabs(minX + 2.2f) < 1e-4f);

  NavMesh nav;
  nav.Build(scene.obstacles, /*mapHalfExtent=*/10.0f, /*agentRadius=*/0.4f, nullptr,
            &scene.walkSurfaces);
  const glm::vec3 start(-8.0f, 0.0f, 0.0f);
  const glm::vec3 goal(0.0f, 1.2f, 0.0f);  // Center of the crate's top surface.
  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));
  CHECK(path.size() >= 3);
  CHECK(std::fabs(path.front().x - start.x) < 1e-3f);
  CHECK(std::fabs(path.front().z - start.z) < 1e-3f);
  // The path really climbs: ground level first, the top at the end, and the
  // ramp in between (a waypoint strictly between the two levels).
  CHECK(std::fabs(path.back().y - 1.2f) < 1e-3f);
  bool sawGroundLevel = false, sawRamp = false;
  for (const auto& p : path) {
    if (std::fabs(p.y) < 1e-3f) sawGroundLevel = true;
    if (p.y > 0.05f && p.y < 1.15f) sawRamp = true;
  }
  CHECK(sawGroundLevel);
  CHECK(sawRamp);
  // Approaching from the far side still works (around to the ramp foot), and
  // the ground under the steep part of the ramp is not walkable.
  CHECK(nav.FindPath(glm::vec3(8.0f, 0.0f, 0.0f), goal, &path));
  CHECK(!nav.IsWalkable(-1.3f, 0.0f));
  // A box with no ramp is just a wall: its top is unreachable.
  Scene plain;
  plain.obstacles.push_back(Obstacle{AABB{glm::vec3(-1.0f, 0.0f, -1.0f), glm::vec3(1.0f, 1.2f, 1.0f)}});
  NavMesh wall;
  wall.Build(plain.obstacles, 10.0f, 0.4f, nullptr, &plain.walkSurfaces);
  CHECK(!wall.FindPath(start, goal, &path));
}

void TestNavMeshObstacleOverloadStillRoutesAroundBox() {
  std::vector<Obstacle> obstacles = {
      Obstacle{AABB{glm::vec3(-2.0f, 0.0f, -2.0f), glm::vec3(2.0f, 2.0f, 2.0f)}},
  };
  NavMesh nav;
  nav.Build(obstacles, 10.0f, 0.4f);

  const glm::vec3 start(-8.0f, 0.0f, 0.0f);
  const glm::vec3 goal(8.0f, 0.0f, 0.0f);
  std::vector<glm::vec3> path;
  CHECK(nav.FindPath(start, goal, &path));
  CHECK(path.size() > 2);  // Must detour; a box has no top connection.
  for (const auto& p : path) CHECK(std::fabs(p.y) < 1e-3f);  // Never leaves ground level.
}

// Roadmap 5.4: non-convex floor plans are split into convex pieces joined by
// seam links, each piece made only of the input's own vertices.
void TestDecomposeToConvex() {
  const auto convexCcw = [](const std::vector<glm::vec2>& p) {
    if (p.size() < 3 || PolygonSignedArea(p) <= 0.0f) return false;
    for (size_t i = 0; i < p.size(); ++i) {
      const glm::vec2 a = p[(i + p.size() - 1) % p.size()], b = p[i], c = p[(i + 1) % p.size()];
      const glm::vec2 e0 = b - a, e1 = c - b;
      if (e0.x * e1.y - e0.y * e1.x < -1e-5f) return false;
    }
    return true;
  };
  const auto totalArea = [](const ConvexDecomposition& d) {
    float area = 0.0f;
    for (const auto& piece : d.pieces) area += PolygonArea(piece);
    return area;
  };
  const auto usesInputVertices = [](const ConvexDecomposition& d, const std::vector<glm::vec2>& in) {
    for (const auto& piece : d.pieces) {
      for (const glm::vec2& v : piece) {
        bool found = false;
        for (const glm::vec2& q : in) found |= glm::distance(v, q) < 1e-6f;
        if (!found) return false;
      }
    }
    return true;
  };
  const auto connected = [](const ConvexDecomposition& d) {
    std::vector<char> seen(d.pieces.size(), 0);
    std::vector<int> stack = {0};
    if (!d.pieces.empty()) seen[0] = 1;
    while (!stack.empty()) {
      const int cur = stack.back();
      stack.pop_back();
      for (const auto& [a, b] : d.links) {
        const int other = a == cur ? b : b == cur ? a : -1;
        if (other >= 0 && !seen[other]) {
          seen[other] = 1;
          stack.push_back(other);
        }
      }
    }
    for (char s : seen) if (!s) return false;
    return true;
  };

  // Convex input: one piece, no links, vertices kept.
  const std::vector<glm::vec2> rect = {{0, 0}, {4, 0}, {4, 3}, {0, 3}};
  const ConvexDecomposition one = DecomposeToConvex(rect);
  CHECK(one.pieces.size() == 1 && one.links.empty());
  CHECK(one.pieces[0].size() == 4 && convexCcw(one.pieces[0]));
  // Clockwise input comes back counter-clockwise.
  const std::vector<glm::vec2> cw(rect.rbegin(), rect.rend());
  CHECK(DecomposeToConvex(cw).pieces.size() == 1 && convexCcw(DecomposeToConvex(cw).pieces[0]));
  // Degenerate input yields nothing.
  CHECK(DecomposeToConvex({{0, 0}, {1, 0}}).pieces.empty());
  CHECK(DecomposeToConvex({{0, 0}, {1, 0}, {2, 0}}).pieces.empty());

  // An L: two convex pieces sharing one seam.
  const std::vector<glm::vec2> ell = {{0, 0}, {6, 0}, {6, 2}, {2, 2}, {2, 5}, {0, 5}};
  const ConvexDecomposition l = DecomposeToConvex(ell);
  CHECK(l.pieces.size() == 2 && l.links.size() == 1);
  for (const auto& piece : l.pieces) CHECK(convexCcw(piece));
  CHECK(std::fabs(totalArea(l) - PolygonArea(ell)) < 1e-4f);
  CHECK(usesInputVertices(l, ell));

  // A floor with a stairwell notch in its bottom edge: convex pieces that
  // tile the floor exactly (no overlap, no gap), all linked into one graph,
  // and the notch's three edges each owned by exactly one piece.
  const std::vector<glm::vec2> notched = {{0, 0}, {3, 0}, {3, 1.5f}, {6, 1.5f}, {6, 0},
                                          {10, 0}, {10, 6}, {0, 6}};
  const ConvexDecomposition d = DecomposeToConvex(notched);
  CHECK(d.pieces.size() >= 2 && d.pieces.size() <= 4);
  for (const auto& piece : d.pieces) CHECK(convexCcw(piece));
  CHECK(std::fabs(totalArea(d) - PolygonArea(notched)) < 1e-4f);
  CHECK(usesInputVertices(d, notched));
  CHECK(connected(d));
  for (float x = 0.25f; x < 10.0f; x += 0.5f) {
    for (float y = 0.25f; y < 6.0f; y += 0.5f) {
      const bool inFloor = !(x > 3.0f && x < 6.0f && y < 1.5f);
      int covering = 0;
      for (const auto& piece : d.pieces) covering += PointStrictlyInConvexPolygon({x, y}, piece);
      CHECK(covering == (inFloor ? 1 : 0));
    }
  }
  const std::pair<glm::vec2, glm::vec2> notchEdges[] = {
      {{3, 0}, {3, 1.5f}}, {{3, 1.5f}, {6, 1.5f}}, {{6, 1.5f}, {6, 0}}};
  for (const auto& [a, b] : notchEdges) {
    int owners = 0;
    for (const auto& piece : d.pieces) {
      for (size_t i = 0; i < piece.size(); ++i) {
        const glm::vec2 p = piece[i], q = piece[(i + 1) % piece.size()];
        owners += glm::distance(p, a) < 1e-6f && glm::distance(q, b) < 1e-6f;
      }
    }
    CHECK(owners == 1);
  }
  // Every link really is a shared edge (two common vertices, reversed).
  for (const auto& [a, b] : d.links) {
    int common = 0;
    for (const glm::vec2& p : d.pieces[a]) {
      for (const glm::vec2& q : d.pieces[b]) common += glm::distance(p, q) < 1e-6f;
    }
    CHECK(common == 2);
  }

  // A U (two reflex corners) still tiles exactly.
  const std::vector<glm::vec2> u = {{0, 0}, {9, 0}, {9, 5}, {6, 5}, {6, 2}, {3, 2}, {3, 5}, {0, 5}};
  const ConvexDecomposition cup = DecomposeToConvex(u);
  CHECK(cup.pieces.size() >= 3);
  for (const auto& piece : cup.pieces) CHECK(convexCcw(piece));
  CHECK(std::fabs(totalArea(cup) - PolygonArea(u)) < 1e-4f);
  CHECK(connected(cup));
}

void TestRaycastLineOfSight() {
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-1.0f, 0.0f, -1.0f), glm::vec3(1.0f, 2.0f, 1.0f)},
  };
  // Blocked: straight through the obstacle.
  CHECK(!LineOfSightClear(glm::vec3(-8, 1.5f, 0), glm::vec3(8, 1.5f, 0), obstacles));
  // Clear: passes well above the obstacle's height.
  CHECK(LineOfSightClear(glm::vec3(-8, 5.0f, 0), glm::vec3(8, 5.0f, 0), obstacles));
  // Clear: offset row that never enters the obstacle's footprint.
  CHECK(LineOfSightClear(glm::vec3(-8, 1.5f, 5), glm::vec3(8, 1.5f, 5), obstacles));
}

void TestElevatedEyePositionSeesOverObstacle() {
  // Stage-C sanity check: a figure standing atop a climbed obstacle has a
  // raised eye position, and existing 3D LOS/FOV logic (Stage A/B) should
  // handle that correctly with no special-casing -- a shot blocked at ground
  // level becomes clear once the shooter's eye is above the obstacle.
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-1.0f, 0.0f, -1.0f), glm::vec3(1.0f, 2.0f, 1.0f)},
  };
  CHECK(!LineOfSightClear(glm::vec3(-5.0f, 1.5f, 0.0f), glm::vec3(5.0f, 1.5f, 0.0f), obstacles));
  CHECK(LineOfSightClear(glm::vec3(-5.0f, 3.5f, 0.0f), glm::vec3(5.0f, 1.5f, 0.0f), obstacles));
}

void TestFovCone() {
  const glm::vec3 origin(0, 1.5f, 0);
  const glm::vec3 forward(1, 0, 0);  // Facing +X.

  CHECK(InFovCone(origin, forward, glm::vec3(5, 1.5f, 0), 75.0f, 30.0f));   // Dead ahead.
  CHECK(InFovCone(origin, forward, glm::vec3(5, 1.5f, 4), 75.0f, 30.0f));   // Within cone.
  CHECK(!InFovCone(origin, forward, glm::vec3(-5, 1.5f, 0), 75.0f, 30.0f));  // Behind.
  CHECK(!InFovCone(origin, forward, glm::vec3(0.1f, 1.5f, 5), 75.0f, 30.0f));  // ~87 deg, outside 75.
  CHECK(!InFovCone(origin, forward, glm::vec3(100, 1.5f, 0), 75.0f, 30.0f));  // Out of range.
}

void TestTeamVisibilityAggregatesAcrossFigures() {
  // A wall blocks the straight z=0 line; blueA (on that line) can't see the
  // Red figure directly, but blueB's diagonal line of sight is clear. Team
  // visibility should be the union across all of a team's living figures,
  // not just any single one of them.
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-1.0f, 0.0f, -3.0f), glm::vec3(1.0f, 2.0f, 3.0f)},
      // A small crate placed directly behind blueB (opposite its facing),
      // clearly outside every living Blue figure's FOV cone.
      AABB{glm::vec3(-11.18f, 0.0f, -9.84f), glm::vec3(-10.18f, 1.0f, -8.84f)},
  };

  std::vector<Unit> units(3);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].position = glm::vec3(-8.0f, 0.0f, 0.0f);
  units[0].facingYaw = 0.0f;  // Faces +X, straight down the blocked z=0 line.

  units[1].id = 1;
  units[1].team = Team::Blue;
  units[1].position = glm::vec3(-8.0f, 0.0f, -8.0f);
  units[1].facingYaw = std::atan2(8.0f, 16.0f);  // Faces the Red figure diagonally.

  units[2].id = 2;
  units[2].team = Team::Red;
  units[2].position = glm::vec3(8.0f, 0.0f, 0.0f);
  units[2].facingYaw = kPi;

  const TeamVisibility visibility = ComputeTeamVisibility(Team::Blue, units, obstacles);
  CHECK(visibility.UnitVisible(2));       // Visible via blueB even though blueA is blocked.
  CHECK(visibility.ObstacleVisible(0));   // The wall itself is in view.
  CHECK(!visibility.ObstacleVisible(1));  // Crate behind blueB: outside every cone.
}

void TestVisibilitySightsFeetSurfaceOrEye() {
  std::vector<Unit> units(2);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].position = glm::vec3(-4.0f, 0.0f, 0.0f);
  units[0].facingYaw = 0.0f;
  units[1].id = 1;
  units[1].team = Team::Red;
  units[1].position = glm::vec3(4.0f, 0.0f, 0.0f);

  const std::vector<WalkSurface> noSurfaces;
  const HeightField flat;

  // A low block hides the ground under the target's feet (the shadow-map
  // overlay leaves that strip untinted) but not the target's eye: the
  // figure's body shows above the block, so it is sighted through its eye.
  const std::vector<Obstacle> lowBlock = {
      Obstacle{AABB{glm::vec3(-0.5f, 0.0f, -1.0f), glm::vec3(0.5f, 1.0f, 1.0f)}},
  };
  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].position, lowBlock, noSurfaces));
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].EyePosition(), lowBlock,
                         noSurfaces));
  CHECK(CanUnitSee(units[0], units[1], lowBlock, noSurfaces, flat));
  CHECK(ComputeTeamVisibility(Team::Blue, units, lowBlock, noSurfaces, flat).UnitVisible(1));

  // An eye-high block hides both probes: nothing of the figure shows.
  const std::vector<Obstacle> tallBlock = {
      Obstacle{AABB{glm::vec3(-0.5f, 0.0f, -1.0f), glm::vec3(0.5f, 2.0f, 1.0f)}},
  };
  CHECK(!CanUnitSee(units[0], units[1], tallBlock, noSurfaces, flat));
  CHECK(!ComputeTeamVisibility(Team::Blue, units, tallBlock, noSurfaces, flat).UnitVisible(1));

  // Farther behind the low block, the sightline reaches the ground after
  // passing over it, matching the end of the rendered ground shadow.
  units[1].position.x = 12.0f;
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].position, lowBlock, noSurfaces));
  CHECK(CanUnitSee(units[0], units[1], lowBlock, noSurfaces, flat));
  units[1].position.x = 4.0f;

  // The reverse case: a head-height overhang hides the eye but not the
  // ground under the feet. A figure standing on tinted ground is always
  // seen.
  const std::vector<Obstacle> overhang = {
      Obstacle{AABB{glm::vec3(0.0f, 1.2f, -1.0f), glm::vec3(8.0f, 2.0f, 1.0f)}},
  };
  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].EyePosition(), overhang,
                          noSurfaces));
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].position, overhang, noSurfaces));
  CHECK(CanUnitSee(units[0], units[1], overhang, noSurfaces, flat));
  CHECK(ComputeTeamVisibility(Team::Blue, units, overhang, noSurfaces, flat).UnitVisible(1));
}

// A flat 0.45-thick deck with its top at y=5 (the generated overpass
// height) seen from the street. A figure near the deck edge shows its whole
// body above the edge, but the deck top under its feet faces away from a
// street-level eye and the sightline to it enters the deck's own slab, so
// the feet probe alone never sighted it (one-way visibility: the deck
// figure saw, and could shoot, the street figure).
void TestDeckEdgeFigureSightedFromBelow() {
  WalkSurface deck;
  deck.vertices = {glm::vec3(-10.0f, 5.0f, -4.0f), glm::vec3(-10.0f, 5.0f, 4.0f),
                   glm::vec3(10.0f, 5.0f, 4.0f), glm::vec3(10.0f, 5.0f, -4.0f)};
  const std::vector<WalkSurface> surfaces = {deck};
  const std::vector<Obstacle> noObstacles;
  const HeightField flat;

  std::vector<Unit> units(2);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].position = glm::vec3(0.0f, 0.0f, -14.0f);
  units[0].facingYaw = kPi / 2.0f;  // Faces +Z, toward the deck.
  units[1].id = 1;
  units[1].team = Team::Red;
  units[1].position = glm::vec3(0.0f, 5.0f, -3.6f);  // kAgentRadius inside the near edge.
  units[1].facingYaw = -kPi / 2.0f;  // Faces -Z, down at the street figure.

  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].position, noObstacles, surfaces));
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].EyePosition(), noObstacles,
                         surfaces));
  CHECK(CanUnitSee(units[0], units[1], noObstacles, surfaces, flat));
  CHECK(CanUnitSee(units[1], units[0], noObstacles, surfaces, flat));
  CHECK(ComputeTeamVisibility(Team::Blue, units, noObstacles, surfaces, flat).UnitVisible(1));
  CHECK(ComputeTeamVisibility(Team::Red, units, noObstacles, surfaces, flat).UnitVisible(0));

  // Deep on the deck, the slab hides the whole figure from this close.
  units[1].position.z = 3.0f;
  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].EyePosition(), noObstacles,
                          surfaces));
  CHECK(!CanUnitSee(units[0], units[1], noObstacles, surfaces, flat));
  CHECK(!ComputeTeamVisibility(Team::Blue, units, noObstacles, surfaces, flat).UnitVisible(1));
  units[1].position.z = -3.6f;

  // End to end: the street figure can plan a shot at the deck figure (the
  // target click is gated on team visibility) and the shot can land.
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  scene.walkSurfaces = surfaces;
  scene.units = units;
  GameLogic game(scene);
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(1));
  CHECK(game.ComputeVisibility(Team::Red).UnitVisible(0));
  CHECK(game.ShotHitChance(*game.FindUnit(0), *game.FindUnit(1)) > 0.0f);
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  game.ClickUnit(1, Team::Blue);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Shoot);
  CHECK(game.FindUnit(0)->plan.shootTargetId == 1);
}

void TestTerrainOccludesVisibilityLikeShadowMap() {
  HeightField ridge;
  ridge.minX = -4.0f;
  ridge.minZ = -1.0f;
  ridge.step = 2.0f;
  ridge.nx = 5;
  ridge.nz = 2;
  ridge.heights = {
      0.0f, 0.0f, 3.0f, 0.0f, 0.0f,
      0.0f, 0.0f, 3.0f, 0.0f, 0.0f,
  };

  std::vector<Unit> units(2);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].position = glm::vec3(-4.0f, 0.0f, 0.0f);
  units[0].facingYaw = 0.0f;
  units[1].id = 1;
  units[1].team = Team::Red;
  units[1].position = glm::vec3(4.0f, 0.0f, 0.0f);

  const std::vector<Obstacle> noObstacles;
  const std::vector<WalkSurface> noSurfaces;
  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].position, ridge));
  CHECK(!CanUnitSee(units[0], units[1], noObstacles, noSurfaces, ridge));
  CHECK(!ComputeTeamVisibility(Team::Blue, units, noObstacles, noSurfaces, ridge)
             .UnitVisible(1));

  Scene scene;
  scene.mapHalfExtent = 4.0f;
  scene.ground = ridge;
  scene.units = units;
  GameLogic game(scene);
  CHECK(!game.ResolveShot(*game.FindUnit(0), *game.FindUnit(1)));
  CHECK(game.FindUnit(1)->alive);

  // A lower crest still hides the ground under the far figure's feet, but
  // its eye clears the crest: the figure shows over it and is sighted.
  ridge.heights[2] = ridge.heights[7] = 1.2f;
  CHECK(!LineOfSightClear(units[0].EyePosition(), units[1].position, ridge));
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].EyePosition(), ridge));
  CHECK(CanUnitSee(units[0], units[1], noObstacles, noSurfaces, ridge));
  CHECK(ComputeTeamVisibility(Team::Blue, units, noObstacles, noSurfaces, ridge)
            .UnitVisible(1));

  std::fill(ridge.heights.begin(), ridge.heights.end(), 0.0f);
  CHECK(LineOfSightClear(units[0].EyePosition(), units[1].position, ridge));
  CHECK(CanUnitSee(units[0], units[1], noObstacles, noSurfaces, ridge));
  CHECK(LineOfSightClear(glm::vec3(0.0f, 2.0f, 0.0f), glm::vec3(0.0f, 0.0f, 0.0f),
                         ridge));
  CHECK(!LineOfSightClear(glm::vec3(0.0f, 2.0f, 0.0f), glm::vec3(0.0f, -2.0f, 0.0f),
                          ridge));
}

void TestCheckWinner() {
  std::vector<Unit> units(2);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].alive = true;
  units[1].id = 1;
  units[1].team = Team::Red;
  units[1].alive = true;
  CHECK(!CheckWinner(units).has_value());

  units[1].alive = false;
  CHECK(CheckWinner(units) == Team::Blue);

  units[0].alive = false;
  CHECK(!CheckWinner(units).has_value());  // Both dead: no winner (a draw).
}

void TestRoundPlanningTeamGating() {
  GameLogic game(LegacyScene());
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.RoundNumber() == 1);

  // Input is team-tagged (the pane a click lands in): a click from Blue's
  // side must never select a Red figure, even though both teams plan the
  // same round.
  game.ClickUnit(3, Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(!game.SelectedUnitId().has_value());

  // Any living figure can be (re)selected by its own side to set or revise
  // its plan -- there's no single "current actor", the whole squad plans.
  game.ClickUnit(1, Team::Blue);
  CHECK(game.Mode() == InputMode::ActionMenu);
  CHECK(game.SelectedUnitId() == 1);
  game.CancelAction();

  // Both teams plan concurrently: Red can select its own figure without
  // waiting for Blue to finish (or commit) anything.
  game.ClickUnit(3, Team::Red);
  CHECK(game.Mode() == InputMode::ActionMenu);
  CHECK(game.SelectedUnitId() == 3);
  game.CancelAction();

  // While Blue is aiming a shot, a click from Red's side must not pick the
  // target for it (it could otherwise steer Blue's shot at Red's choosing).
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);
  game.ClickUnit(4, Team::Red);
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);
  game.ClickUnit(4, Team::Blue);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Shoot);
  CHECK(game.FindUnit(0)->plan.shootTargetId == 4);
}

void TestRoundCommitRequiresBothTeamsPlanned() {
  GameLogic game(LegacyScene());
  // Locked shots scatter like free-aim ones now; the sniper's tight cone is
  // the one geometrically certain to intersect a figure across the lane.
  game.FindUnit(1)->weapon = WeaponType::SniperRifle;

  const glm::vec3 blue0Start = game.FindUnit(0)->position;

  // Blue plans a move, a shot down the open middle lane, and a pass.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 destination(-3.0f, 0.0f, -4.0f);
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Move);
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.ClickUnit(4, Team::Blue);
  game.ClickUnit(2, Team::Blue);
  game.ChoosePass();

  // Every living Blue figure has a plan, but the round can't commit until
  // Red's squad is fully planned too -- both teams execute together.
  CHECK(!game.CanCommitRound());

  for (int redId : {3, 4, 5}) {
    game.ClickUnit(redId, Team::Red);
    game.ChoosePass();
  }
  CHECK(game.CanCommitRound());

  // World state is completely unchanged by planning alone.
  CHECK(glm::distance(game.FindUnit(0)->position, blue0Start) < 1e-6f);
  CHECK(game.FindUnit(4)->alive);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.RoundNumber() == 1);

  game.CommitRound();

  // blue1's shot already connects at the pre-move positions, so it fires
  // the instant the round starts -- it doesn't wait on blue0's move.
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(!game.FindUnit(4)->alive);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);  // Plans cleared.
  CHECK(game.FindUnit(1)->plan.type == tactics::PlannedActionType::None);
  CHECK(game.IsUnitMoving(0));  // blue0's planned move is animating.

  game.Update(100.0f);  // Finish blue0's move (the only thing left in flight).
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(glm::distance(game.FindUnit(0)->position, destination) < 1e-3f);
  CHECK(game.RoundNumber() == 2);  // One commit resolved the whole round.
}

// Every figure's reactions off, so movement/visibility tests aren't
// affected by the default return fire.
void MakePassive(GameLogic& game) {
  for (const Unit& u : game.GetScene().units) game.SetReactions(u.id, Reactions::Passive());
}

// Issue #267: planned walks must not make figures overlap. Where a route
// around the other figures' planned movements exists, planning re-routes
// onto it; a destination with no valid route is rejected outright -- the
// move frontier carves such spots out, so nothing inside the shown
// boundary is ever refused and no "blocked" stretch is ever drawn.
void TestMovePlansRejectFigureOverlap() {
  // A destination another figure stops on stays rejected: wherever the
  // mover routes, both would stand there once the round ends. The frontier
  // does not cover it either (endpointBlocked).
  {
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(1, Team::Blue);
    game.ChooseMove();
    game.ClickGround(glm::vec3(0.0f, 0.0f, 0.0f), Team::Blue);
    game.FinishMovePlan();
    CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);

    game.ClickUnit(4, Team::Red);
    game.ChooseMove();
    const tactics::ReachField* frontier = game.MoveFrontier();
    CHECK(frontier && !frontier->CoversPoint(glm::vec3(0.0f), 0.5f));
    game.HoverGround(glm::vec3(0.0f, 0.0f, 0.0f), Team::Red);
    CHECK(!game.MovePreviewValid());
    CHECK(game.MovePreviewBlockedByFigure());
    game.ClickGround(glm::vec3(0.0f, 0.0f, 0.0f), Team::Red);
    CHECK(game.FindUnit(4)->plan.type == PlannedActionType::None);
    game.HoverGround(glm::vec3(4.0f, 0.0f, 0.0f), Team::Red);
    CHECK(game.MovePreviewValid());
    CHECK(!game.MovePreviewBlockedByFigure());
    game.ClickGround(glm::vec3(4.0f, 0.0f, 0.0f), Team::Red);
    CHECK(game.FindUnit(4)->plan.type == PlannedActionType::Move);
    CHECK(!game.HasPlanOverlap());
  }
  // A figure standing still: a spot too close beside it is rejected (and
  // carved from the frontier), while a destination past it plans a detour
  // around it instead.
  {
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(2, Team::Blue);  // Unit 2 stands (passes) at (-8, 4).
    game.ChoosePass();
    game.ClickUnit(1, Team::Blue);  // At (-8, 0).
    game.ChooseMove();
    const tactics::ReachField* frontier = game.MoveFrontier();
    CHECK(frontier && !frontier->CoversPoint(glm::vec3(-8.0f, 0.0f, 3.5f), 0.5f));
    game.HoverGround(glm::vec3(-8.0f, 0.0f, 3.5f), Team::Blue);  // 0.5 from the stander.
    CHECK(!game.MovePreviewValid());
    CHECK(game.MovePreviewBlockedByFigure());
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 3.5f), Team::Blue);
    CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
    game.HoverGround(glm::vec3(-8.0f, 0.0f, 6.0f), Team::Blue);
    CHECK(game.MovePreviewValid());  // Preview already shows the detour.
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 6.0f), Team::Blue);
    const Unit* mover = game.FindUnit(1);
    CHECK(mover->plan.type == PlannedActionType::Move);
    CHECK(!game.HasPlanOverlap());
    // The leg detours around unit 2 rather than running straight through it.
    float length = 0.0f;
    for (size_t i = 0; i + 1 < mover->plan.movePath.size(); ++i) {
      length += glm::distance(mover->plan.movePath[i], mover->plan.movePath[i + 1]);
    }
    CHECK(length > 6.05f);
    CHECK(glm::distance(mover->plan.movePath.back(), glm::vec3(-8.0f, 0.0f, 6.0f)) < 0.7f);
  }
  // Two figures walking head-on along the same line: the second plan
  // sidesteps the oncoming walker in time instead of being rejected.
  {
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(2, Team::Blue);  // From (-8, 4) down the lane unit 1 walks up.
    game.ChooseMove();
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 0.5f), Team::Blue);
    game.FinishMovePlan();
    CHECK(game.FindUnit(2)->plan.type == PlannedActionType::Move);
    game.ClickUnit(1, Team::Blue);  // At (-8, 0), heading to (-8, 8).
    game.ChooseMove();
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 8.0f), Team::Blue);
    CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);
    CHECK(!game.HasPlanOverlap());
  }
}

// Issue #267 rework: the move frontier itself accounts for the other
// figures' planned movements, carving out what stays occupied and keeping
// what is vacated in time.
void TestMoveFrontierAccountsForPlannedFigures() {
  const auto nodeAt = [](const ReachField& f, float x, float z) {
    return std::make_pair(static_cast<int>(std::lround((x - f.minX) / f.step)),
                          static_cast<int>(std::lround((z - f.minZ) / f.step)));
  };
  // A standing figure carves a hole: its spot is no destination, but ground
  // past it stays reachable by routing around.
  {
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(2, Team::Blue);  // Stands (passes) at (-8, 4).
    game.ChoosePass();
    game.ClickUnit(1, Team::Blue);  // At (-8, 0).
    game.ChooseMove();
    const ReachField* f = game.MoveFrontier();
    CHECK(f != nullptr);
    const auto onStander = nodeAt(*f, -8.0f, 4.0f);
    CHECK(!f->Reached(onStander.first, onStander.second));
    const auto past = nodeAt(*f, -8.0f, 6.0f);
    CHECK(f->Reached(past.first, past.second));
    CHECK(f->Dist(past.first, past.second) > 6.0f);  // Routed around, not through.
  }
  // A figure walking away vacates its spot in time: the same cell is a valid
  // destination because the mover only gets there after the figure has left.
  {
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(2, Team::Blue);
    game.ChooseMove();
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 12.0f), Team::Blue);  // Walks off +z.
    game.FinishMovePlan();
    game.ClickUnit(1, Team::Blue);
    game.ChooseMove();
    const ReachField* f = game.MoveFrontier();
    CHECK(f != nullptr);
    const auto vacated = nodeAt(*f, -8.0f, 4.0f);
    CHECK(f->Reached(vacated.first, vacated.second));
    game.ClickGround(glm::vec3(-8.0f, 0.0f, 4.0f), Team::Blue);
    CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);
    CHECK(!game.HasPlanOverlap());
  }
}

void TestRoundExecutesBothTeamsMovesConcurrently() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 blueDestination(-3.0f, 0.0f, -4.0f);
  game.ClickGround(blueDestination, Team::Blue);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Blue);
  game.ChoosePass();
  game.ClickUnit(2, Team::Blue);
  game.ChoosePass();

  game.ClickUnit(5, Team::Red);
  game.ChooseMove();
  const glm::vec3 redDestination(3.0f, 0.0f, 4.0f);
  game.ClickGround(redDestination, Team::Red);
  game.FinishMovePlan();
  game.ClickUnit(3, Team::Red);
  game.ChoosePass();
  game.ClickUnit(4, Team::Red);
  game.ChoosePass();

  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(game.IsUnitMoving(0));
  CHECK(game.IsUnitMoving(5));

  const glm::vec3 blueStart(-8.0f, 0.0f, -4.0f);
  const glm::vec3 redStart(8.0f, 0.0f, 4.0f);
  const float totalDistance = glm::distance(blueStart, blueDestination);
  const float halfwayDt = (totalDistance * 0.5f) / tactics::constants::kMoveSpeed;

  // A single Update() call advances figures of *both* teams at once -- Red's
  // mover doesn't sit frozen waiting for a separate Red turn.
  game.Update(halfwayDt);
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(glm::distance(game.FindUnit(0)->position, blueStart) > totalDistance * 0.25f);
  CHECK(glm::distance(game.FindUnit(5)->position, redStart) > totalDistance * 0.25f);
  CHECK(glm::distance(game.FindUnit(0)->position, blueDestination) > 1e-3f);
  CHECK(glm::distance(game.FindUnit(5)->position, redDestination) > 1e-3f);

  game.Update(100.0f);  // Fast-forward the rest.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(glm::distance(game.FindUnit(0)->position, blueDestination) < 1e-3f);
  CHECK(glm::distance(game.FindUnit(5)->position, redDestination) < 1e-3f);
  CHECK(game.RoundNumber() == 2);
}

void RunRound(GameLogic& game) {
  int steps = 0;
  while (game.Mode() == InputMode::Executing && steps < 10000) {
    game.Update(0.02f);
    ++steps;
  }
  CHECK(steps < 10000);
}

void TestShootRowsResolveSimultaneouslyAcrossTeams() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.
  // The open-lane duelists get snipers: a pinned roll decides the hit only
  // once the scattered bullet actually crosses the figure, and only the
  // sniper's cone guarantees that geometrically at this distance.
  game.FindUnit(1)->weapon = WeaponType::SniperRifle;
  game.FindUnit(4)->weapon = WeaponType::SniperRifle;
  // Every figure shoots its opposite number in the same round. Rows z=-4 and
  // z=4 are behind the walls (all four of those shots must miss); row z=0 is
  // the open lane, so blue1 and red4 fire at each other simultaneously --
  // judged against the same snapshot, both shots land.
  const int pairs[3][2] = {{0, 3}, {1, 4}, {2, 5}};
  for (const auto& pair : pairs) {
    game.ClickUnit(pair[0], Team::Blue);
    game.ChooseShoot();
    game.ClickUnit(pair[1], Team::Blue);
    game.ClickUnit(pair[1], Team::Red);
    game.ChooseShoot();
    game.ClickUnit(pair[0], Team::Red);
  }
  CHECK(game.CanCommitRound());
  game.CommitRound();

  // No moves were planned, so still-blocked shots can never connect; the
  // round still plays out its full window before finishing.
  RunRound(game);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.FindUnit(0)->alive);
  CHECK(!game.FindUnit(1)->alive);  // Mutual open-lane exchange downs both...
  CHECK(!game.FindUnit(4)->alive);  // ...shooters at the same instant.
  CHECK(game.FindUnit(2)->alive);
  CHECK(game.FindUnit(3)->alive);
  CHECK(game.FindUnit(5)->alive);
  CHECK(!game.Winner().has_value());
  CHECK(game.RoundNumber() == 2);
}

// Every round takes the full kRoundDuration, even when nobody has anything left to do.
void TestIdleRoundRunsFullDuration() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  for (const Unit& u : game.GetScene().units) {
    game.ClickUnit(u.id, u.team);
    game.ChoosePass();
  }
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  float elapsed = 0.0f;
  while (game.Mode() == InputMode::Executing && elapsed < 10.0f) {
    game.Update(0.02f);
    elapsed += 0.02f;
  }
  CHECK(std::fabs(elapsed - constants::kRoundDuration) < 0.05f);
}

void TestMutualEliminationIsDraw() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.
  // Snipers: tight enough scatter that both opening bullets are
  // geometrically certain to cross their figure (see the rows test above).
  game.FindUnit(1)->weapon = WeaponType::SniperRifle;
  game.FindUnit(4)->weapon = WeaponType::SniperRifle;
  // Leave only the open middle lane's pair alive, shooting each other.
  for (int id : {0, 2, 3, 5}) game.FindUnit(id)->alive = false;

  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.ClickUnit(4, Team::Blue);
  game.ClickUnit(4, Team::Red);
  game.ChooseShoot();
  game.ClickUnit(1, Team::Red);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  RunRound(game);

  // Both last figures down each other in the same tick: game over, no winner.
  CHECK(!game.FindUnit(1)->alive);
  CHECK(!game.FindUnit(4)->alive);
  CHECK(game.Mode() == InputMode::GameOver);
  CHECK(!game.Winner().has_value());
}

void TestMoveFrontierRoutesAroundObstacle() {
  std::vector<AABB> obstacles = {
      AABB{glm::vec3(-1.0f, 0.0f, -4.0f), glm::vec3(1.0f, 2.0f, 4.0f)},
  };
  NavMesh nav;
  nav.Build(obstacles, /*mapHalfExtent=*/10.0f, /*agentRadius=*/0.4f);
  const glm::vec3 start(-3.0f, 0.0f, 0.0f);
  const ReachField f = nav.ComputeReachField(start, 8.0f);
  CHECK(f.nx > 0);

  auto nodeAt = [&](float x, float z) {
    return std::make_pair(static_cast<int>(std::lround((x - f.minX) / f.step)),
                          static_cast<int>(std::lround((z - f.minZ) / f.step)));
  };
  const auto s = nodeAt(start.x, start.z);
  CHECK(f.Reached(s.first, s.second));
  CHECK(f.Dist(s.first, s.second) == 0.0f);
  // Straight-line 6 away but behind the wall: routed distance exceeds budget.
  const auto behind = nodeAt(3.0f, 0.0f);
  CHECK(!f.Reached(behind.first, behind.second));
  // Inside the padded obstacle is never reached.
  const auto inside = nodeAt(0.0f, 0.0f);
  CHECK(!f.Reached(inside.first, inside.second));
  // Open ground to the left: distance ~ Euclidean.
  const auto left = nodeAt(-6.0f, 0.0f);
  CHECK(std::fabs(f.Dist(left.first, left.second) - 3.0f) < 0.1f);
  // Frontier is cached when entering move mode and cleared on cancel.
  GameLogic game(LegacyScene());
  CHECK(game.MoveFrontier() == nullptr);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  CHECK(game.MoveFrontier() != nullptr);
  game.CancelAction();
  CHECK(game.MoveFrontier() == nullptr);
}

void TestClickChainsLegsAcrossRounds() {
  GameLogic game(LegacyScene());
  MakePassive(game);  // Blue0 crosses red lines of sight over several rounds.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();

  const Unit* mover = game.FindUnit(0);
  const float budget = mover->MoveBudget();
  const glm::vec3 start = mover->position;

  // A click beyond one round's reach is rejected (no plan, still choosing).
  const glm::vec3 far(11.0f, 0.0f, 8.0f);
  CHECK(glm::distance(start, far) > budget);
  game.HoverGround(far, Team::Blue);
  CHECK(!game.MovePreviewValid());
  game.ClickGround(far, Team::Blue);
  CHECK(mover->plan.type == tactics::PlannedActionType::None);
  CHECK(game.Mode() == InputMode::AwaitingMoveDestination);

  // Each in-reach click adds a leg from the previous leg's end; the figure
  // stays selected until the chain is finished.
  // Aimed clear of the Red figure standing on this row (issue #267).
  const glm::vec3 first = start + glm::vec3(10.0f, 0.0f, -6.0f);
  game.ClickGround(first, Team::Blue);
  CHECK(mover->plan.type == tactics::PlannedActionType::Move);
  CHECK(mover->plan.queuedLegs.empty());
  CHECK(game.Mode() == InputMode::AwaitingMoveDestination);
  CHECK(glm::distance(game.MoveChainEnd(), first) < 1e-3f);
  const glm::vec3 second = first + glm::vec3(0.0f, 0.0f, budget * 0.9f);
  game.ClickGround(second, Team::Blue);
  CHECK(mover->plan.queuedLegs.size() == 1);
  CHECK(glm::distance(mover->plan.queuedLegs[0].front(), first) < 1e-3f);
  CHECK(glm::distance(game.MoveChainEnd(), second) < 1e-3f);
  game.FinishMovePlan();
  CHECK(game.Mode() == InputMode::AwaitingSelection);

  // Legs auto-arm across rounds with no re-clicking, ending at the last click.
  for (int round = 0; round < 5 && game.FindUnit(0)->plan.type == tactics::PlannedActionType::Move;
       ++round) {
    for (const Unit& u : game.GetScene().units) {
      if (u.id == 0 || u.plan.type != tactics::PlannedActionType::None) continue;
      game.ClickUnit(u.id, u.team);
      game.ChoosePass();
    }
    game.CommitRound();
    while (game.Mode() == InputMode::Executing) game.Update(0.05f);
  }
  CHECK(glm::distance(game.FindUnit(0)->position, second) < 0.1f);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);
  CHECK(game.FindUnit(0)->plan.queuedLegs.empty());
}

void TestFutureLegOverlapRejected() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  // Blue1 walks to P this round and then stands there for the following ones.
  const glm::vec3 P(0.0f, 0.0f, 0.0f);
  game.ClickUnit(1, Team::Blue);
  game.ChooseMove();
  game.ClickGround(P, Team::Blue);
  game.FinishMovePlan();
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);

  // Red4 chains a first leg clear of everything, then a second leg onto P:
  // fine on round 1 (Blue1 is not there yet when Red4 starts), but on round 2
  // Red4 would end on top of the standing Blue1, so that leg is rejected --
  // and the chained leg's frontier, computed against round 2's plans,
  // doesn't cover P in the first place.
  game.ClickUnit(4, Team::Red);
  game.ChooseMove();
  const glm::vec3 first(4.0f, 0.0f, 0.0f);
  game.ClickGround(first, Team::Red);
  CHECK(game.FindUnit(4)->plan.type == PlannedActionType::Move);
  const tactics::ReachField* frontier = game.MoveFrontier();
  CHECK(frontier && !frontier->CoversPoint(P, 0.5f));
  game.HoverGround(P, Team::Red);
  CHECK(!game.MovePreviewValid());
  CHECK(game.MovePreviewBlockedByFigure());
  game.ClickGround(P, Team::Red);
  CHECK(game.FindUnit(4)->plan.queuedLegs.empty());
  game.ClickGround(glm::vec3(4.0f, 0.0f, 3.0f), Team::Red);
  CHECK(game.FindUnit(4)->plan.queuedLegs.size() == 1);
  game.FinishMovePlan();
  CHECK(!game.HasPlanOverlap());
}

// Issue #431: a chained leg that would meet another figure's later leg in
// time is routed around it, exactly as this round's legs are, and the move
// frontier for that leg is carved by where the others will be then.
void TestFutureLegDodgesPlannedFigure() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  // Blue1 (-8, 0): round 1 to (-4, 0), round 2 across the middle lane to (4, 0).
  game.ClickUnit(1, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-4.0f, 0.0f, 0.0f), Team::Blue);
  game.ClickGround(glm::vec3(4.0f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  CHECK(game.FindUnit(1)->plan.queuedLegs.size() == 1);

  // Red4 (8, 0): round 1 to (6, 0), round 2 head-on down the same lane.
  game.ClickUnit(4, Team::Red);
  game.ChooseMove();
  game.ClickGround(glm::vec3(6.0f, 0.0f, 0.0f), Team::Red);
  const glm::vec3 goal(-2.0f, 0.0f, 0.0f);
  const Unit* red = game.FindUnit(4);
  std::vector<glm::vec3> straight{glm::vec3(6.0f, 0.0f, 0.0f), goal};
  CHECK(game.FutureLegOverlapsFigure(*red, straight, {}, 1));  // Head-on collision.
  game.HoverGround(goal, Team::Red);
  CHECK(game.MovePreviewValid());
  CHECK(!game.MovePreviewBlockedByFigure());
  game.ClickGround(goal, Team::Red);
  CHECK(red->plan.queuedLegs.size() == 1);
  if (red->plan.queuedLegs.size() == 1) {
    const auto& leg = red->plan.queuedLegs[0];
    CHECK(glm::distance(leg.back(), goal) < 0.4f);
    CHECK(leg.size() > 2);  // Bends around Blue1 rather than running straight at it.
    CHECK(!game.FutureLegOverlapsFigure(*red, leg, {}, 1));
  }
  game.FinishMovePlan();
  CHECK(!game.HasPlanOverlap());
}

// Issue #431: a dodge route around another figure's planned walk is smooth:
// no lattice staircase, no hook at the goal, few corners -- across a sweep
// of nearby destinations (a hovering cursor), not just one lucky click.
void TestDodgeRouteIsSmooth() {
  tactics::Scene scene;
  const auto add = [&](int id, Team team, glm::vec3 p) {
    tactics::Unit u;
    u.id = id;
    u.team = team;
    u.position = p;
    scene.units.push_back(u);
  };
  add(0, Team::Blue, glm::vec3(-5.0f, 0.0f, -0.4f));
  add(1, Team::Red, glm::vec3(5.0f, 0.0f, 0.4f));
  add(2, Team::Blue, glm::vec3(-9.0f, 0.0f, 8.0f));
  add(3, Team::Red, glm::vec3(9.0f, 0.0f, 8.0f));
  int dodged = 0;
  for (const float gz : {0.0f, 0.4f, 0.8f}) {
    for (const float gx : {2.0f, 3.0f, 4.0f, 5.0f}) {
      GameLogic game(scene);
      MakePassive(game);
      game.ClickUnit(1, Team::Red);  // Walks head-on down blue0's lane.
      game.ChooseMove();
      game.ClickGround(glm::vec3(-3.0f, 0.0f, 0.4f), Team::Red);
      game.FinishMovePlan();
      game.ClickUnit(0, Team::Blue);
      game.ChooseMove();
      const glm::vec3 goal(gx, 0.0f, gz);
      game.ClickGround(goal, Team::Blue);
      const Unit* blue = game.FindUnit(0);
      CHECK(blue->plan.type == PlannedActionType::Move);
      const auto& path = blue->plan.movePath;
      if (path.size() < 2) continue;
      CHECK(!game.HasPlanOverlap());
      CHECK(glm::distance(path.back(), goal) < 0.4f);
      if (path.size() > 2) ++dodged;
      // Few, real corners: every waypoint turns the path, and short hooks
      // (lattice steps, the snapped-node-to-goal jog) are gone.
      CHECK(path.size() <= 4);
      for (size_t i = 1; i + 1 < path.size(); ++i) {
        const glm::vec3 a = path[i] - path[i - 1];
        const glm::vec3 b = path[i + 1] - path[i];
        CHECK(glm::length(a) > 0.3f && glm::length(b) > 0.3f);
        CHECK(glm::dot(glm::normalize(a), glm::normalize(b)) < 0.9999f);
      }
    }
  }
  CHECK(dodged >= 8);  // The sweep really exercised the dodge.
}

// A deck at y = 3 over x in [0, 6], reached over a ramp whose ground foot is
// at (-6, 0); the approach to the ramp runs along z ~ 0 in the open.
Scene DeckScene() {
  Scene scene;
  WalkSurface deck;
  deck.vertices = {{0.0f, 3.0f, -3.0f}, {6.0f, 3.0f, -3.0f}, {6.0f, 3.0f, 3.0f},
                   {0.0f, 3.0f, 3.0f}};
  deck.neighbors = {1};
  WalkSurface ramp;
  ramp.vertices = {{-6.0f, 0.0f, -1.0f}, {-6.0f, 0.0f, 1.0f}, {0.0f, 3.0f, 1.0f},
                   {0.0f, 3.0f, -1.0f}};
  ramp.neighbors = {0};
  ramp.connectsToGround = true;
  scene.walkSurfaces = {deck, ramp};
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(-12.0f, 0.0f, -0.4f);
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(-6.8f, 0.0f, -0.4f);  // Clear of the ramp's shadow.
  scene.units.push_back(red);
  return scene;
}

// The review rule behind the issue #431 rework: a destination the move
// frontier shows is never then refused for a figure being in the way -- in
// particular a destination up a stair/ramp whose ground approach another
// figure's walk crosses in time. The leg dodges on the ground and keeps the
// climb; nothing is cut short and nothing is drawn "blocked".
void TestElevatedLegDodgesBlockedApproach() {
  GameLogic game(DeckScene());
  MakePassive(game);
  // Red walks head-on down Blue's approach lane to the ramp.
  game.ClickUnit(1, Team::Red);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-14.0f, 0.0f, -0.4f), Team::Red);
  game.FinishMovePlan();
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);

  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const Unit* blue = game.FindUnit(0);
  // The straight approach really is contested...
  const std::vector<glm::vec3> straight{blue->position, glm::vec3(-6.0f, 0.0f, -0.4f)};
  CHECK(game.PathOverlapsFigure(*blue, straight, {}));
  // ...yet the deck stays in the frontier, and a destination on it plans.
  const glm::vec3 goal(3.0f, 3.0f, 0.0f);
  const tactics::ReachField* frontier = game.MoveFrontier();
  CHECK(frontier && frontier->CoversPoint(goal, 0.5f));
  game.HoverGround(goal, Team::Blue);
  CHECK(game.MovePreviewValid());
  CHECK(!game.MovePreviewBlockedByFigure());
  game.ClickGround(goal, Team::Blue);
  CHECK(blue->plan.type == PlannedActionType::Move);
  CHECK(!blue->plan.movePath.empty() &&
        glm::distance(blue->plan.movePath.back(), goal) < 0.5f);
  CHECK(!game.HasPlanOverlap());
}

// The flip side: when every route onto the ramp is blocked for the whole
// round (a figure standing on its foot), the deck is not shown reachable in
// the first place, and a click there is rejected -- display and planner
// agree, so the player never sees an offered spot refused.
void TestFrontierCarvesSealedRampFoot() {
  Scene scene = DeckScene();
  scene.units[1].position = glm::vec3(-6.5f, 0.0f, 0.0f);  // Standing on the foot.
  GameLogic game(scene);
  MakePassive(game);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 goal(3.0f, 3.0f, 0.0f);
  const tactics::ReachField* frontier = game.MoveFrontier();
  CHECK(frontier && !frontier->CoversPoint(goal, 0.5f));
  game.HoverGround(goal, Team::Blue);
  CHECK(!game.MovePreviewValid());
  CHECK(game.MovePreviewBlockedByFigure());
  game.ClickGround(goal, Team::Blue);
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::None);
}

// Property behind both: every sample the move frontier covers -- ground,
// ramp and deck cells, stacked layers included -- is accepted by the
// planner (Clear or Dodged). The boundary the player sees is exactly the
// set of destinations a click will take.
void TestFrontierOnlyOffersPlannableDestinations() {
  const auto sweep = [](GameLogic& game, Team team) {
    const tactics::ReachField* f = game.MoveFrontier();
    CHECK(f != nullptr);
    if (!f) return;
    int covered = 0, refused = 0;
    const auto probe = [&](const glm::vec3& p) {
      ++covered;
      game.HoverGround(p, team);
      if (!game.MovePreviewValid()) {
        ++refused;
        std::printf("frontier offers (%.2f, %.2f, %.2f) but the planner refuses it\n", p.x, p.y,
                    p.z);
      }
    };
    for (int iz = 0; iz < f->nz; iz += 2) {
      for (int ix = 0; ix < f->nx; ix += 2) {
        if (f->Reached(ix, iz)) probe(f->Node(ix, iz));
      }
    }
    for (const tactics::ReachField::StackedSample& s : f->stacked) {
      if (s.endpointBlocked || (s.node % f->nx) % 2 || (s.node / f->nx) % 2) continue;
      probe(glm::vec3(f->minX + (s.node % f->nx) * f->step, s.surfaceY,
                      f->minZ + (s.node / f->nx) * f->step));
    }
    CHECK(covered > 100);  // The sweep saw a real frontier.
    CHECK(refused == 0);
  };
  {
    // Open ground, a head-on walker and a stander by the lane.
    GameLogic game(LegacyScene());
    MakePassive(game);
    game.ClickUnit(4, Team::Red);
    game.ChooseMove();
    game.ClickGround(glm::vec3(-6.0f, 0.0f, 0.4f), Team::Red);
    game.FinishMovePlan();
    game.ClickUnit(1, Team::Blue);
    game.ChooseMove();
    sweep(game, Team::Blue);
  }
  {
    // The deck scene: a walker crossing the ramp approach.
    GameLogic game(DeckScene());
    MakePassive(game);
    game.ClickUnit(1, Team::Red);
    game.ChooseMove();
    game.ClickGround(glm::vec3(-14.0f, 0.0f, -0.4f), Team::Red);
    game.FinishMovePlan();
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    sweep(game, Team::Blue);
  }
}

void TestManualReplanClearsQueuedLegs() {
  GameLogic game(LegacyScene());
  auto planChain = [&] {
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    const glm::vec3 start = game.FindUnit(0)->position;
    const float budget = game.FindUnit(0)->MoveBudget();
    game.ClickGround(start + glm::vec3(10.0f, 0.0f, -6.0f), Team::Blue);  // Clear of the Red figure on this row.
    game.ClickGround(game.MoveChainEnd() + glm::vec3(0.0f, 0.0f, budget * 0.9f), Team::Blue);
    CHECK(!game.FindUnit(0)->plan.queuedLegs.empty());
    game.FinishMovePlan();
  };

  planChain();
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  CHECK(game.FindUnit(0)->plan.queuedLegs.empty());

  // Choosing Move again starts a fresh chain; Esc abandons the one in progress.
  planChain();
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);
  game.ClickGround(game.FindUnit(0)->position + glm::vec3(1.0f, 0.0f, 0.0f), Team::Blue);
  game.CancelAction();
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);
  CHECK(game.FindUnit(0)->plan.queuedLegs.empty());
}

void TestQueuedLegsSnapshotRoundTrip() {
  GameLogic game(LegacyScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 start = game.FindUnit(0)->position;
  const float budget = game.FindUnit(0)->MoveBudget();
  game.ClickGround(start + glm::vec3(10.0f, 0.0f, -6.0f), Team::Blue);  // Clear of the Red figure on this row.
  game.ClickGround(game.MoveChainEnd() + glm::vec3(0.0f, 0.0f, budget * 0.9f), Team::Blue);
  game.ClickGround(game.MoveChainEnd() + glm::vec3(-budget * 0.5f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  const auto& queued = game.FindUnit(0)->plan.queuedLegs;
  CHECK(queued.size() == 2);
  tactics::GameSnapshot out;
  CHECK(tactics::DeserializeSnapshot(tactics::SerializeSnapshot(game.ExportState()), &out));
  GameLogic mirror(LegacyScene());
  CHECK(mirror.ImportState(out));
  CHECK(mirror.FindUnit(0)->plan.queuedLegs.size() == queued.size());
  CHECK(mirror.FindUnit(0)->plan.queuedLegs[1].size() == queued[1].size());
}

void TestPendingShotFiresWhenTargetWalksIntoView() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.
  MakePassive(game);

  // Park red4 behind the z=-4 wall from blue1's perspective: blue1's own
  // line of sight is blocked at plan time, but blue2's diagonal view is
  // clear, so red4 is inside Blue's *team* FOV and a legal shot target.
  Unit* red4 = game.FindUnit(4);
  red4->position = glm::vec3(5.0f, 0.0f, -4.0f);
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(4));
  CHECK(!game.ResolveShot(*game.FindUnit(1), *red4));  // Blocked right now: no kill.
  CHECK(red4->alive);

  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  // Full magazine: individual bullets scatter and the first few may clip
  // the wall corner red4 is just clearing, but a 30-round burst across the
  // walk is certain to connect while red4 is still far from its goal.
  game.SetPlannedShotCount(30, Team::Blue);
  game.ClickUnit(4, Team::Blue);
  game.ClickUnit(2, Team::Blue);
  game.ChoosePass();

  // Red sends red4 out of cover, north along x=5 across the open lane.
  game.ClickUnit(3, Team::Red);
  game.ChoosePass();
  game.ClickUnit(4, Team::Red);
  game.ChooseMove();
  const glm::vec3 destination(5.0f, 0.0f, 4.0f);
  game.ClickGround(destination, Team::Red);
  game.FinishMovePlan();
  game.ClickUnit(5, Team::Red);
  game.ChoosePass();

  CHECK(game.CanCommitRound());
  game.CommitRound();

  // Tick 0: still behind the wall, so the shot holds instead of resolving
  // as a one-time miss -- the continuous re-check is the point of WEGO.
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(game.FindUnit(4)->alive);

  // Step frame-by-frame so the per-tick FOV/LOS re-check samples red4's
  // position incrementally: blue1 must fire the moment red4 clears the
  // wall's cover, dropping it mid-path well short of the destination.
  int steps = 0;
  while (game.Mode() == InputMode::Executing && steps < 10000) {
    game.Update(0.02f);
    ++steps;
  }
  CHECK(steps < 10000);  // Sanity: the loop above actually terminated.

  CHECK(!game.FindUnit(4)->alive);
  const glm::vec3 moverStop = game.FindUnit(4)->position;
  CHECK(moverStop.z > -3.5f);                            // Had actually started moving...
  CHECK(glm::distance(moverStop, destination) > 1.5f);   // ...but died short of the goal.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.RoundNumber() == 2);
  CHECK(!game.Winner().has_value());
}

void TestDefaultSceneSquadsStartHidden() {
  GameLogic game;
  for (Team team : {Team::Blue, Team::Red}) {
    const auto visibility = game.ComputeVisibility(team);
    for (const Unit& unit : game.GetScene().units) {
      if (unit.team != team) CHECK(!visibility.UnitVisible(unit.id));
    }
  }
}

void TestGameLogicShootGatingRequiresTeamVisibility() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.

  // Turn every living Blue figure to face away from Red (-X instead of +X):
  // Red is now entirely outside Blue's combined FOV, regardless of LOS.
  for (int id = 0; id <= 2; ++id) {
    game.FindUnit(id)->facingYaw = kPi;
  }
  for (int redId = 3; redId <= 5; ++redId) {
    CHECK(!game.ComputeVisibility(Team::Blue).UnitVisible(redId));
  }

  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);

  // Red5 is alive and would otherwise be a legal target, but it's outside
  // Blue's team FOV: the click must be a no-op (not a guaranteed miss) --
  // no plan is recorded and blue0 stays selected for targeting.
  game.ClickUnit(5, Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::None);
  CHECK(game.FindUnit(5)->alive);

  // Turn blue0 back to face Red: Red5 re-enters Blue's FOV with clear LOS
  // and becomes a valid planning target again.
  game.FindUnit(0)->facingYaw = 0.0f;
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(5));
  game.ClickUnit(5, Team::Blue);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Shoot);
  CHECK(game.FindUnit(0)->plan.shootTargetId == 5);
  CHECK(game.FindUnit(5)->alive);  // Still just a plan; nothing resolved yet.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
}

void TestGameLogicDownedEnemyStaysVisibleInFov() {
  GameLogic game(LegacyScene());
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(5));
  game.FindUnit(5)->alive = false;
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(5));
  for (int id = 0; id <= 2; ++id) game.FindUnit(id)->facingYaw = kPi;
  CHECK(!game.ComputeVisibility(Team::Blue).UnitVisible(5));
}

// Plans a pass for every living figure except the ids in `except`, on both
// teams -- the boilerplate for tests that only care about one or two units'
// plans now that a round commit needs everyone planned.
void PassEveryoneElse(GameLogic& game, std::initializer_list<int> except) {
  for (const Unit& unit : game.GetScene().units) {
    if (!unit.alive) continue;
    bool skip = false;
    for (int id : except) skip |= (unit.id == id);
    if (skip || unit.plan.type != tactics::PlannedActionType::None) continue;
    game.ClickUnit(unit.id, unit.team);
    game.ChoosePass();
  }
}

void TestGameLogicMoveUpdatesPositionAndFacing() {
  GameLogic game(LegacyScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  CHECK(game.Mode() == InputMode::AwaitingMoveDestination);

  // Hovering a point inside an obstacle footprint should not produce a
  // valid preview.
  game.HoverGround(glm::vec3(0.0f, 0.0f, -4.0f), Team::Blue);
  CHECK(!game.MovePreviewValid());

  // Hovering the open middle lane should produce a valid preview.
  game.HoverGround(glm::vec3(0.0f, 0.0f, 0.0f), Team::Blue);
  CHECK(game.MovePreviewValid());

  const glm::vec3 destination(0.0f, 0.0f, 0.0f);
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  // Planning only: the click records blue0's plan and returns to unit
  // selection -- nothing moves and the round does not advance yet.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const Unit* planned = game.FindUnit(0);
  CHECK(planned->plan.type == tactics::PlannedActionType::Move);
  CHECK(std::fabs(planned->position.x - (-8.0f)) < 1e-3f);
  CHECK(std::fabs(planned->position.z - (-4.0f)) < 1e-3f);
  CHECK(game.RoundNumber() == 1);

  // Fill out the rest of both squads' plans and commit the round.
  PassEveryoneElse(game, {0});
  CHECK(game.CanCommitRound());
  game.CommitRound();

  // blue0's move animates rather than teleporting.
  CHECK(game.Mode() == InputMode::Executing);
  const Unit* moving = game.FindUnit(0);
  CHECK(std::fabs(moving->position.x - (-8.0f)) < 1e-3f);
  CHECK(std::fabs(moving->position.z - (-4.0f)) < 1e-3f);

  // A large fast-forward dt should consume the whole path and complete the
  // move action (and the rest of the round) in one Update() call.
  game.Update(100.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const Unit* moved = game.FindUnit(0);
  CHECK(std::fabs(moved->position.x - destination.x) < 1e-3f);
  CHECK(std::fabs(moved->position.z - destination.z) < 1e-3f);
  // Started at (-8,0,-4), moved to (0,0,0): facing should point roughly
  // toward +X, +Z (atan2(4, 8)).
  const float expectedYaw = std::atan2(4.0f, 8.0f);
  CHECK(std::fabs(moved->facingYaw - expectedYaw) < 1e-3f);

  CHECK(game.RoundNumber() == 2);  // Round advanced.
}

void TestGameLogicMoveAnimatesProgressively() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  // Straight line, same row, short of the wall at x in [-1,1] so the path
  // collapses to a direct two-point segment (no detour to complicate the
  // expected travel distance).
  const glm::vec3 destination(-3.0f, 0.0f, -4.0f);
  game.HoverGround(destination, Team::Blue);
  CHECK(game.MovePreviewValid());
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  CHECK(game.Mode() == InputMode::AwaitingSelection);  // Planned only.

  PassEveryoneElse(game, {0});
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);

  const glm::vec3 start(-8.0f, 0.0f, -4.0f);
  const float totalDistance = glm::distance(start, destination);
  const float halfwayDt = (totalDistance * 0.5f) / tactics::constants::kMoveSpeed;

  game.Update(halfwayDt);
  CHECK(game.Mode() == InputMode::Executing);  // Not there yet.
  const Unit* midway = game.FindUnit(0);
  // Should have advanced roughly half the distance, but strictly less than
  // the full distance -- proving this is a real interpolation, not a
  // disguised teleport.
  CHECK(glm::distance(midway->position, start) > totalDistance * 0.25f);
  CHECK(glm::distance(midway->position, destination) > 1e-3f);
  // Facing already snapped to the direction of travel (+X), matching the
  // original instant-turn behavior.
  CHECK(std::fabs(midway->facingYaw - 0.0f) < 1e-3f);

  game.Update(100.0f);  // Fast-forward the rest.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(glm::distance(game.FindUnit(0)->position, destination) < 1e-3f);
  CHECK(game.RoundNumber() == 2);
}

void TestGameLogicMoveFacingAdjustableBeforeCommit() {
  GameLogic game(LegacyScene());
  const int id = 0;
  game.ClickUnit(id, Team::Blue);
  game.ChooseMove();
  const glm::vec3 destination = game.FindUnit(id)->position + glm::vec3(3.0f, 0.0f, 0.0f);
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  // Planned right away, defaulting to the natural direction (+X).
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.FindUnit(id)->plan.type == PlannedActionType::Move);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw) < 1e-3f);

  // Still rotatable later, without reselecting the unit.
  game.SetPlannedMoveFacing(id, 1.5f, Team::Blue);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw - 1.5f) < 1e-4f);

  PassEveryoneElse(game, {id});
  game.CommitRound();
  game.SetPlannedMoveFacing(id, -1.0f, Team::Blue);  // Ignored once committed.
  game.Update(100.0f);
  CHECK(std::fabs(game.FindUnit(id)->facingYaw - 1.5f) < 1e-4f);
}

// Attack position (issue #369): a move ending beside a leanable railing faces
// it by default and may be rotated only within +-kAttackArc of its normal.
void TestGameLogicAttackPositionFacing() {
  tactics::Scene scene = LegacyScene();
  tactics::Obstacle rail;
  rail.bounds = tactics::AABB{glm::vec3(-9.0f, 0.0f, 1.5f), glm::vec3(-7.0f, 1.0f, 1.9f)};
  rail.leanable = true;
  scene.obstacles.push_back(rail);
  GameLogic game(std::move(scene));
  const int id = 1;  // Starts at (-8, 0, 0).
  game.ClickUnit(id, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-8.0f, 0.0f, 0.9f), Team::Blue);
  game.FinishMovePlan();
  const float toward = 1.57079633f;  // The railing lies toward +Z.
  CHECK(game.FindUnit(id)->plan.type == PlannedActionType::Move);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw - toward) < 1e-3f);
  game.SetPlannedMoveFacing(id, toward - 0.2f, Team::Blue);  // Inside the arc.
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw - (toward - 0.2f)) < 1e-4f);
  game.SetPlannedMoveFacing(id, 0.0f, Team::Blue);  // Far outside: clamped.
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw - (toward - tactics::kAttackArc)) < 1e-4f);
  game.SetPlannedMoveFacing(id, 3.0f, Team::Blue);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingYaw - (toward + tactics::kAttackArc)) < 1e-4f);
}

// Up/down look at an attack position (issue #370): adjustable within
// +-kAttackPitchArc at an attack destination (and held on arrival), forced
// level everywhere else.
void TestGameLogicAttackPositionPitch() {
  tactics::Scene scene = LegacyScene();
  tactics::Obstacle rail;
  rail.bounds = tactics::AABB{glm::vec3(-9.0f, 0.0f, 1.5f), glm::vec3(-7.0f, 1.0f, 1.9f)};
  rail.leanable = true;
  scene.obstacles.push_back(rail);
  GameLogic game(std::move(scene));
  const float arc = tactics::constants::kAttackPitchArc;
  const int id = 1;  // Starts at (-8, 0, 0).
  game.ClickUnit(id, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-8.0f, 0.0f, 0.9f), Team::Blue);
  game.FinishMovePlan();
  CHECK(game.FindUnit(id)->plan.type == PlannedActionType::Move);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingPitch) < 1e-6f);  // Level by default.
  game.SetPlannedMovePitch(id, -0.3f, Team::Blue);  // Inside the arc: peer down.
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingPitch + 0.3f) < 1e-5f);
  game.SetPlannedMovePitch(id, -2.0f, Team::Blue);  // Far outside: clamped.
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingPitch + arc) < 1e-5f);
  game.SetPlannedMovePitch(id, 2.0f, Team::Blue);
  CHECK(std::fabs(game.FindUnit(id)->plan.endFacingPitch - arc) < 1e-5f);

  // A plain destination takes no pitch: the look stays level.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(game.FindUnit(0)->position + glm::vec3(3.0f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  game.SetPlannedMovePitch(0, -0.3f, Team::Blue);
  CHECK(std::fabs(game.FindUnit(0)->plan.endFacingPitch) < 1e-6f);

  // Committed and executed: the figure arrives holding the pitched look.
  PassEveryoneElse(game, {0, id});
  game.CommitRound();
  game.SetPlannedMovePitch(id, -0.3f, Team::Blue);  // Ignored once committed.
  game.Update(100.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(std::fabs(game.FindUnit(id)->facingPitch - arc) < 1e-4f);
  CHECK(std::fabs(game.FindUnit(0)->facingPitch) < 1e-6f);
}

void TestGameLogicIgnoresInputWhileExecuting() {
  GameLogic game(LegacyScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 destination(-3.0f, 0.0f, -4.0f);
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  PassEveryoneElse(game, {0});
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);

  const glm::vec3 midStart = game.FindUnit(0)->position;

  // Input during the round's execution must be a no-op, not a desync:
  // clicking another unit (from either side), re-clicking ground, cancel,
  // pass, or even re-triggering commit should all leave the in-flight move
  // untouched.
  game.ClickUnit(3, Team::Red);
  CHECK(game.Mode() == InputMode::Executing);
  game.ClickGround(glm::vec3(5.0f, 0.0f, 5.0f), Team::Blue);
  game.FinishMovePlan();
  CHECK(game.Mode() == InputMode::Executing);
  game.CancelAction();
  CHECK(game.Mode() == InputMode::Executing);
  game.ChoosePass();
  CHECK(game.Mode() == InputMode::Executing);
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(glm::distance(game.FindUnit(0)->position, midStart) < 1e-6f);

  game.Update(100.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(glm::distance(game.FindUnit(0)->position, destination) < 1e-3f);
  CHECK(game.RoundNumber() == 2);  // Round advanced exactly once.
}

void TestGameLogicMoveCanClimbOntoObstacle() {
  // LegacyScene's standalone crates each have a ramp (issue #40); the one at
  // (-4, 6.5) is a 1.2x1.2 footprint, 1.2 tall, ramp on its +X side.
  GameLogic game(LegacyScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();

  const glm::vec3 crateTop(-4.0f, 1.2f, 6.5f);
  game.HoverGround(crateTop, Team::Blue);
  CHECK(game.MovePreviewValid());

  game.ClickGround(crateTop, Team::Blue);
  game.FinishMovePlan();
  CHECK(game.Mode() == InputMode::AwaitingSelection);  // Planned only.

  PassEveryoneElse(game, {0});
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);

  game.Update(100.0f);  // Fast-forward through the climb animation.
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const Unit* moved = game.FindUnit(0);
  CHECK(std::fabs(moved->position.x - crateTop.x) < 1e-3f);
  CHECK(std::fabs(moved->position.z - crateTop.z) < 1e-3f);
  CHECK(std::fabs(moved->position.y - crateTop.y) < 1e-3f);
  CHECK(game.RoundNumber() == 2);  // Round advanced.
}

// Shared setup: blue passes while red4 -- repositioned due west of blue1,
// behind its fixed +X facing -- plans a walk east through blue1's open
// lane. Commits the round, leaving the move animating.
void StartRed4WalkThroughBlue1Lane(GameLogic& game, const glm::vec3& destination) {
  game.FindUnit(4)->position = glm::vec3(-9.5f, 0.0f, 0.0f);
  game.SetFigureOverlapCheckEnabled(false);  // The walk deliberately passes through blue1.
  for (int id : {0, 1, 2}) {
    game.ClickUnit(id, Team::Blue);
    game.ChoosePass();
  }
  game.ClickUnit(3, Team::Red);
  game.ChoosePass();
  game.ClickUnit(4, Team::Red);
  game.ChooseMove();
  game.ClickGround(destination, Team::Red);
  game.FinishMovePlan();
  game.ClickUnit(5, Team::Red);
  game.ChoosePass();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
}

void TestGameLogicWinCondition() {
  GameLogic game(LegacyScene());
  // Directly eliminate the Red team to drive the game-over transition
  // without depending on precise shot geometry (already covered above).
  game.FindUnit(3)->alive = false;
  game.FindUnit(4)->alive = false;
  game.FindUnit(5)->alive = false;

  // Only living figures need plans, so Blue alone can commit the round.
  for (int id : {0, 1, 2}) {
    game.ClickUnit(id, Team::Blue);
    game.ChoosePass();
  }
  CHECK(game.CanCommitRound());
  game.CommitRound();
  RunRound(game);

  CHECK(game.Mode() == InputMode::GameOver);
  CHECK(game.Winner() == Team::Blue);

  // Further input after game over must be inert.
  game.ClickUnit(1, Team::Blue);
  CHECK(game.Mode() == InputMode::GameOver);
}

}  // namespace

// Walk cycle: phase advances with distance walked (2*pi per stride length)
// and the blend eases in only for figures with an in-flight move, then
// snaps back to rest when the round is fast-forwarded to completion.
void TestWalkCycleTracksInFlightMove() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  Unit* mover = game.FindUnit(0);
  const glm::vec3 start = mover->position;
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(start + glm::vec3(4.0f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  CHECK(mover->plan.type == PlannedActionType::Move);
  for (int id : {1, 2, 3, 4, 5}) {
    game.ClickUnit(id, id < 3 ? Team::Blue : Team::Red);
    game.ChoosePass();
  }
  CHECK(mover->walkPhase == 0.0f && mover->walkBlend == 0.0f);

  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  game.Update(0.1f);
  const float walked = glm::distance(start, mover->position);
  CHECK(walked > 0.0f);
  const float kTwoPi = 6.28318530717958647692f;
  CHECK(std::fabs(mover->walkPhase - walked * kTwoPi / constants::kWalkStrideLength) < 1e-4f);
  CHECK(mover->walkBlend > 0.0f && mover->walkBlend <= 1.0f);
  // Figures standing still never pick up any walk pose.
  for (int id : {1, 2, 3, 4, 5}) {
    CHECK(game.FindUnit(id)->walkPhase == 0.0f);
    CHECK(game.FindUnit(id)->walkBlend == 0.0f);
  }

  game.Update(1.0e6f);  // Fast-forward: the move finishes inside this tick.
  CHECK(game.Mode() != InputMode::Executing);
  CHECK(mover->walkBlend == 0.0f);  // Judged after the move step, so already at rest.
  CHECK(mover->walkPhase >= 0.0f && mover->walkPhase < kTwoPi);
}

// Turn animation (issue #237): the sim facing changes at once, the drawn
// heading trails it by turnLag (shortest arc) and eases to 0 without ever
// touching the discrete facing; the lag survives a snapshot round trip.
void TestTurnLagEasesDrawnHeading() {
  const float kPi = 3.14159265358979323846f;
  Unit u;
  u.facingYaw = 3.0f;
  u.SetFacingYaw(-3.0f);  // 0.28 rad the short way round, not 6.
  CHECK(std::fabs(u.turnLag - (-6.0f + 2.0f * kPi)) < 1e-4f);
  CHECK(std::fabs(std::remainder(u.VisualYaw() - 3.0f, 2.0f * kPi)) < 1e-4f);  // Still drawn at the old heading.

  GameLogic game(LegacyScene());
  MakePassive(game);
  Unit* mover = game.FindUnit(0);
  mover->facingYaw = 0.0f;
  const glm::vec3 start = mover->position;
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(start - glm::vec3(4.0f, 0.0f, 0.0f), Team::Blue);  // 180 about-face.
  game.FinishMovePlan();
  for (int id : {1, 2, 3, 4, 5}) {
    game.ClickUnit(id, id < 3 ? Team::Blue : Team::Red);
    game.ChoosePass();
  }
  CHECK(mover->turnLag == 0.0f);
  game.CommitRound();
  game.Update(0.02f);
  CHECK(std::fabs(std::fabs(mover->facingYaw) - kPi) < 1e-3f);  // Sim heading is already final.
  CHECK(std::fabs(mover->turnLag) > 1.0f);                      // Drawn heading still turning.
  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  CHECK(snap.units[0].turnLag == mover->turnLag);
  game.Update(0.3f);
  CHECK(mover->turnLag == 0.0f);  // Settled well inside the movement.
  CHECK(game.Mode() == InputMode::Executing);
}

// A shot's turn is smooth too: the drawn heading eases onto the shot
// bearing while the beat plays, then eases back to the sim facing.
void TestShotTurnEasesAndReturns() {
  const float kPi = 3.14159265358979323846f;
  GameLogic game(LegacyScene());
  Unit* u = game.FindUnit(0);
  u->facingYaw = 0.0f;
  u->turnLag = 0.0f;
  u->SetFacingYaw(kPi / 2);  // Sim turn to the shot bearing...
  u->shootAimYaw = kPi / 2;
  u->shootElapsed = 0.0f;
  CHECK(std::fabs(u->VisualYaw()) < 1e-4f);  // ...drawn heading hasn't snapped.
  game.Update(0.03f);
  CHECK(u->VisualYaw() > 0.1f && u->VisualYaw() < kPi / 2 - 0.05f);  // Mid-turn.
  game.Update(0.2f);
  CHECK(std::fabs(u->VisualYaw() - kPi / 2) < 1e-3f);  // Holds the aim.
  u->SetFacingYaw(0.0f);  // Mover resumes its heading: no snap back.
  CHECK(std::fabs(u->VisualYaw() - kPi / 2) < 1e-3f);
  game.Update(0.6f);  // Past the hold.
  CHECK(std::fabs(u->VisualYaw()) < 1e-3f && u->turnLag == 0.0f);
}

// A resolved (hitting) shot starts the shooter's quick-draw beat aimed at
// the target's bearing; it times out back to idle. Hit resolution itself
// is unchanged, and a blocked shot doesn't play anything.
void TestResolvedShotStartsShootAnimation() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.
  Unit* shooter = game.FindUnit(1);  // Open middle lane: blue1 <-> red4.
  Unit* target = game.FindUnit(4);
  // Aim the shooter a bit off the target so the aim yaw is distinguishable
  // from its facing yaw (still well inside the 150 degree cone).
  const glm::vec3 toTarget = target->position - shooter->position;
  const float bearing = std::atan2(toTarget.z, toTarget.x);
  shooter->facingYaw = bearing + 0.4f;
  CHECK(shooter->shootElapsed < 0.0f);

  CHECK(game.ResolveShot(*shooter, *target));
  CHECK(!target->alive);
  CHECK(target->knockdownElapsed == 0.0f);
  CHECK(shooter->shootElapsed == 0.0f);
  CHECK(std::fabs(shooter->shootAimYaw - bearing) < 1e-4f);
  CHECK(target->shootElapsed < 0.0f);  // Only the shooter animates.

  game.Update(0.1f);  // Advances in any mode, like the knockdown timer.
  CHECK(std::fabs(shooter->shootElapsed - 0.1f) < 1e-5f);
  game.Update(constants::kShootAnimDuration);
  CHECK(shooter->shootElapsed < 0.0f);  // Beat over: back to idle.
  // Planning mode: the fall is frozen where it started (see below).
  CHECK(target->knockdownElapsed == 0.0f);

  // A shot that can't connect (target behind the shooter) fires nothing.
  Unit* other = game.FindUnit(5);
  shooter->facingYaw = bearing + 3.0f;
  CHECK(!game.ResolveShot(*shooter, *other));
  CHECK(other->alive);
  CHECK(shooter->shootElapsed < 0.0f);
}

// Probability-cone shots: pure falloff function plus the ResolveShot roll.
void TestShotHitChanceProfile() {
  const ShotProfile& p = kDefaultShotProfile;
  CHECK(constants::kShootRange == 60.0f);
  // Point-blank, dead centerline: maximum.
  CHECK(std::fabs(ShotProfileHitChance(p, 0.0f, 0.0f) - p.maxChance) < 1e-5f);
  // Close and on-axis is a strong shot.
  CHECK(ShotProfileHitChance(p, 0.0f, 3.0f) > 0.85f);
  // No hard range cap: half the falloff at `range`, still nonzero far beyond it.
  CHECK(std::fabs(ShotProfileHitChance(p, 0.0f, 60.0f) - p.maxChance * 0.5f) < 1e-5f);
  CHECK(ShotProfileHitChance(p, 0.0f, 600.0f) > 0.0f);
  CHECK(ShotProfileHitChance(p, 0.0f, 600.0f) < ShotProfileHitChance(p, 0.0f, 60.0f));
  // Cone edge (either side) and just outside: hard zero.
  CHECK(ShotProfileHitChance(p, 75.0f, 5.0f) == 0.0f);
  CHECK(ShotProfileHitChance(p, -75.0f, 5.0f) == 0.0f);
  CHECK(ShotProfileHitChance(p, 75.5f, 5.0f) == 0.0f);
  CHECK(ShotProfileHitChance(p, 74.0f, 5.0f) > 0.0f);
  // Tapers with angle and distance.
  CHECK(ShotProfileHitChance(p, 40.0f, 20.0f) < ShotProfileHitChance(p, 10.0f, 20.0f));
  CHECK(ShotProfileHitChance(p, 10.0f, 40.0f) < ShotProfileHitChance(p, 10.0f, 20.0f));
  // A different profile (future role) changes the shape without new logic.
  const ShotProfile sniper{10.0f, 120.0f, 1.0f};
  CHECK(ShotProfileHitChance(sniper, 5.0f, 100.0f) > 0.0f);
  CHECK(ShotProfileHitChance(sniper, 20.0f, 10.0f) == 0.0f);
}

void TestShotHitChanceGatesAndRoll() {
  GameLogic game(LegacyScene());
  Unit* shooter = game.FindUnit(1);  // Open middle lane: blue1 <-> red4.
  Unit* target = game.FindUnit(4);
  const glm::vec3 toTarget = target->position - shooter->position;
  const float bearing = std::atan2(toTarget.z, toTarget.x);

  // On-axis at moderate range: probabilistic, strictly between 0 and 1.
  shooter->facingYaw = bearing;
  const float chance = game.ShotHitChance(*shooter, *target);
  CHECK(chance > 0.0f && chance < 1.0f);

  // Forced miss: target survives, nothing knocked down, but the shot played.
  game.SetShotRollSource([] { return 0.999999f; });
  CHECK(!game.ResolveShot(*shooter, *target));
  CHECK(target->alive);
  CHECK(target->knockdownElapsed < 0.0f);
  CHECK(shooter->shootElapsed == 0.0f);

  // Forced hit: existing knockdown/animation state.
  shooter->shootElapsed = -1.0f;
  game.SetShotRollSource([] { return 0.0f; });
  bool fired = false;
  CHECK(game.ResolveShot(*shooter, *target, &fired));
  CHECK(fired);
  CHECK(!target->alive);
  CHECK(target->knockdownElapsed == 0.0f);
  CHECK(shooter->shootElapsed == 0.0f);

  // Hard gates: behind the shooter is a zero chance and never fires, even on a 0 roll.
  GameLogic g2(LegacyScene());
  Unit* s2 = g2.FindUnit(1);
  Unit* t2 = g2.FindUnit(4);
  g2.SetShotRollSource([] { return 0.0f; });
  s2->facingYaw = bearing + 3.0f;
  CHECK(g2.ShotHitChance(*s2, *t2) == 0.0f);
  fired = true;
  CHECK(!g2.ResolveShot(*s2, *t2, &fired));
  CHECK(!fired);
  CHECK(t2->alive);

  // Far beyond kShootRange: no cap, so dead ahead and unobstructed is still a (small) chance.
  s2->facingYaw = bearing;
  t2->position = s2->position + glm::vec3(std::cos(bearing), 0.0f, std::sin(bearing)) * 60.5f;
  CHECK(g2.ShotHitChance(*s2, *t2) > 0.0f);

  // LOS-blocked within cone/range: zero (wall at z=+-4 between blue0 and a target behind it).
  GameLogic g3(LegacyScene());
  Unit* s3 = g3.FindUnit(0);
  Unit* t3 = g3.FindUnit(3);
  t3->position = glm::vec3(0.0f, 0.0f, -4.0f);  // Inside the obstacle's footprint line of fire.
  s3->facingYaw = std::atan2(t3->position.z - s3->position.z, t3->position.x - s3->position.x);
  CHECK(g3.ShotHitChance(*s3, *t3) == 0.0f);
}

// Shot cone overlay: opaque-ish (50%) at the gun tip, fading to nothing at range.
void TestShotConeAlphaFadesFromGunTip() {
  const ShotProfile& p = kDefaultShotProfile;
  CHECK(constants::kConeStartAlpha == 0.5f);
  CHECK(std::fabs(ShotConeAlpha(p, 0.0f) - 0.5f) < 1e-6f);
  CHECK(std::fabs(ShotConeAlpha(p, p.range * 0.5f) - 0.25f) < 1e-6f);
  CHECK(ShotConeAlpha(p, p.range) == 0.0f);
  CHECK(ShotConeAlpha(p, p.range * 2.0f) == 0.0f);
  CHECK(ShotConeAlpha(p, -1.0f) == 0.5f);  // Behind the tip clamps, never exceeds the start.
  CHECK(ShotConeAlpha(p, 10.0f) > ShotConeAlpha(p, 20.0f));
}

// The gun tip (where shots and the cone start) is out in front of the figure
// at shoulder height, on its right-hand side -- not at the head.
void TestMuzzleIsAtGunTipNotHead() {
  Unit u;
  u.position = glm::vec3(2.0f, 0.0f, -3.0f);
  u.facingYaw = 0.0f;  // Facing +X; right-hand side is +Z.
  glm::vec3 m = u.MuzzlePosition();
  CHECK(std::fabs(m.x - (2.0f + constants::kMuzzleForward)) < 1e-5f);
  CHECK(std::fabs(m.y - constants::kMuzzleHeight) < 1e-5f);
  CHECK(std::fabs(m.z - (-3.0f + constants::kMuzzleSide)) < 1e-5f);
  CHECK(m.y < u.EyePosition().y);
  CHECK(glm::length(m - u.EyePosition()) > 0.5f);

  // Turning to face +Z swings the tip around: forward is +Z, right is -X.
  u.facingYaw = 1.57079632679f;
  m = u.MuzzlePosition();
  CHECK(std::fabs(m.x - (2.0f - constants::kMuzzleSide)) < 1e-4f);
  CHECK(std::fabs(m.z - (-3.0f + constants::kMuzzleForward)) < 1e-4f);
}

void TestSnapshotMirrorsMatchAndTeamPlans() {
  GameLogic blue, red;
  // Each canvas's instance plans only its own team.
  for (int id : {0, 1, 2}) {
    blue.ClickUnit(id, Team::Blue);
    blue.ChoosePass();
  }
  red.ClickUnit(3, Team::Red);
  red.ChooseMove();
  red.ClickGround(red.FindUnit(3)->position + glm::vec3(1.0f, 0.0f, 0.0f), Team::Red);
  red.FinishMovePlan();
  CHECK(red.FindUnit(3)->plan.type == PlannedActionType::Move);
  red.SetPlannedMoveFacing(3, 1.25f, Team::Red);
  for (int id : {4, 5}) {
    red.ClickUnit(id, Team::Red);
    red.ChoosePass();
  }
  CHECK(!blue.CanCommitRound());

  GameSnapshot redSnap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(red.ExportState()), &redSnap));
  // Blue learns Red's plans (incl. the move path) without touching its own.
  CHECK(blue.ImportTeamPlans(redSnap, Team::Red));
  CHECK(blue.FindUnit(3)->plan.type == PlannedActionType::Move);
  CHECK(blue.FindUnit(3)->plan.movePath == red.FindUnit(3)->plan.movePath);
  CHECK(std::fabs(blue.FindUnit(3)->plan.endFacingYaw - 1.25f) < 1e-4f);
  CHECK(blue.FindUnit(0)->plan.type == PlannedActionType::Pass);
  CHECK(blue.CanCommitRound());

  blue.CommitRound();
  blue.Update(0.5f);  // Mid-move.
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(blue.ExportState()), &decoded));
  CHECK(red.ImportState(decoded));
  CHECK(red.Mode() == blue.Mode());
  CHECK(red.RoundNumber() == blue.RoundNumber());
  CHECK(red.IsUnitMoving(3) == blue.IsUnitMoving(3));
  // The mover has walked a stride by now, so the animation state being
  // mirrored is non-trivial.
  CHECK(blue.FindUnit(3)->walkPhase > 0.0f);
  for (const auto& unit : blue.GetScene().units) {
    const Unit* mirrored = red.FindUnit(unit.id);
    CHECK(mirrored && mirrored->position == unit.position);
    CHECK(mirrored && mirrored->facingYaw == unit.facingYaw);
    CHECK(mirrored && mirrored->plan.type == unit.plan.type);
    CHECK(mirrored && mirrored->walkPhase == unit.walkPhase);
    CHECK(mirrored && mirrored->walkBlend == unit.walkBlend);
    CHECK(mirrored && mirrored->idleElapsed == unit.idleElapsed);
    CHECK(mirrored && mirrored->shootElapsed == unit.shootElapsed);
    CHECK(mirrored && mirrored->shootAimYaw == unit.shootAimYaw);
  }

  GameSnapshot bad;
  CHECK(!DeserializeSnapshot("garbage", &bad));
  CHECK(!DeserializeSnapshot("", &bad));
}

// --- Enemy sighting memory ---------------------------------------------

void StepSightings(GameLogic& game, float seconds, float dt = 0.05f) {
  const int steps = static_cast<int>(std::lround(seconds / dt));
  for (int i = 0; i < steps; ++i) game.UpdateSightingMemory(dt);
}

void BlueLookAway(GameLogic& game, float yaw) {
  for (int id = 0; id <= 2; ++id) game.FindUnit(id)->facingYaw = yaw;
}

void TestSightingRecordedImmediatelyOnEntry() {
  GameLogic game(LegacyScene());
  BlueLookAway(game, kPi);
  StepSightings(game, 1.0f);
  CHECK(game.Sightings(Team::Blue, 4).empty());
  BlueLookAway(game, 0.0f);
  game.UpdateSightingMemory(0.05f);
  CHECK(game.Sightings(Team::Blue, 4).size() == 1);
  CHECK(game.Sightings(Team::Red, 4).empty());  // Own figures aren't "sighted".
}

void TestDeadFigureInFovGetsGhost() {
  GameLogic game(LegacyScene());
  BlueLookAway(game, kPi);
  StepSightings(game, 1.0f);
  game.FindUnit(4)->alive = false;
  BlueLookAway(game, 0.0f);
  StepSightings(game, 1.0f);
  CHECK(!game.Sightings(Team::Blue, 4).empty());
}

void TestFirstSightGhostSurvivesImmediateKill() {
  GameLogic game(LegacyScene());
  // Enemy 4 is in Blue's view but no frame has sampled it yet; it dies first.
  Unit* enemy = game.FindUnit(4);
  game.RecordFirstSight(Team::Blue, *enemy);
  enemy->alive = false;
  enemy->knockdownElapsed = 0.0f;
  game.UpdateSightingMemory(0.05f);
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(!samples.empty());
  CHECK(samples.front().alive);  // The ghost shows the figure as first seen.
  // A second call does not stack a duplicate.
  game.RecordFirstSight(Team::Blue, *enemy);
  CHECK(game.Sightings(Team::Blue, 4).size() == samples.size());
}

void TestSightingSnapshotIsFrozen() {
  GameLogic game(LegacyScene());
  StepSightings(game, 1.0f);
  Unit* enemy = game.FindUnit(4);
  const GameLogic::EnemySighting before = game.Sightings(Team::Blue, 4).front();
  // Live animation state keeps changing; a stored sighting must not.
  enemy->walkPhase += 3.0f;
  enemy->idleElapsed += 2.0f;
  enemy->turnLag = 1.0f;
  const GameLogic::EnemySighting& after = game.Sightings(Team::Blue, 4).front();
  CHECK(after.walkPhase == before.walkPhase);
  CHECK(after.idleElapsed == before.idleElapsed);
  CHECK(after.position == before.position);
  CHECK(after.facingYaw == before.facingYaw);
}

void TestFallingBodyKeepsSamplingItsPose() {
  GameLogic game(LegacyScene());
  StepSightings(game, 1.0f);
  Unit* enemy = game.FindUnit(4);
  enemy->alive = false;
  enemy->knockdownElapsed = 0.0f;
  // The body stays put while the fall plays out; each interval still stamps
  // the pose of that instant.
  for (int i = 0; i < 40; ++i) {
    enemy->knockdownElapsed += 0.05f;
    game.UpdateSightingMemory(0.05f);
  }
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(samples.size() >= 4);
  CHECK(samples.front().alive);
  CHECK(!samples.back().alive);
  CHECK(samples.back().knockdownElapsed > samples[samples.size() - 2].knockdownElapsed);
  CHECK(samples.back().knockdownElapsed > 1.0f);
}

void TestSightingSamplesAccumulateWhileInFov() {
  GameLogic game(LegacyScene());
  StepSightings(game, 1.0f);
  // Stationary figure: only the entry sample, no stacked duplicates.
  CHECK(game.Sightings(Team::Blue, 4).size() == 1);
  // Once it moves, a sample is taken per 0.5s interval.
  Unit* enemy = game.FindUnit(4);
  for (int i = 0; i < 60; ++i) {
    enemy->position.x += 0.01f;
    game.UpdateSightingMemory(0.05f);
  }
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(samples.size() >= 6 && samples.size() <= 7);
  for (size_t i = 0; i + 1 < samples.size(); ++i) {
    CHECK(samples[i].at <= samples[i + 1].at);  // Oldest-first.
  }
}

void TestSightingMoveDirectionOnlyWhenMoving() {
  GameLogic game(LegacyScene());
  StepSightings(game, 1.0f);
  for (const auto& s : game.Sightings(Team::Blue, 4)) {
    CHECK(glm::length(s.moveDirection) == 0.0f);
  }
  const size_t stationaryCount = game.Sightings(Team::Blue, 4).size();
  Unit* red = game.FindUnit(4);
  for (int i = 0; i < 20; ++i) {
    red->position.x -= 0.1f;
    game.UpdateSightingMemory(0.05f);
  }
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(samples.size() > stationaryCount);
  const auto& last = samples.back();
  CHECK(std::fabs(last.moveDirection.x + 1.0f) < 1e-3f);
  CHECK(std::fabs(last.moveDirection.z) < 1e-3f);
}

void TestSightingCapturesAnimationPose() {
  GameLogic game(LegacyScene());
  Unit* red = game.FindUnit(4);
  red->walkPhase = 1.25f;
  red->walkBlend = 0.75f;
  red->idleElapsed = 2.5f;
  StepSightings(game, 1.0f);
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(!samples.empty());
  const GameLogic::EnemySighting first = samples.front();
  CHECK(first.walkPhase == 1.25f);
  CHECK(first.walkBlend == 0.75f);
  CHECK(first.idleElapsed == 2.5f);
  red->walkPhase = 3.0f;
  red->walkBlend = 0.1f;
  red->idleElapsed = 9.0f;
  CHECK(game.Sightings(Team::Blue, 4).front().walkPhase == 1.25f);
  CHECK(game.Sightings(Team::Blue, 4).front().walkBlend == 0.75f);
  CHECK(game.Sightings(Team::Blue, 4).front().idleElapsed == 2.5f);
}

// Mirrors a follower page: the mode and clock come from imported snapshots,
// then memory ticks once.
void ImportTurnState(GameLogic& game, InputMode mode, float elapsed) {
  GameSnapshot snap = game.ExportState();
  snap.mode = mode;
  snap.executionElapsed = elapsed;
  CHECK(game.ImportState(snap));
}

void TestGhostsShowDuringTurnThenFadeInOrder() {
  GameLogic game(LegacyScene());
  ImportTurnState(game, InputMode::Executing, 0.0f);
  game.UpdateSightingMemory(0.0f);
  Unit* enemy = game.FindUnit(4);
  for (int i = 1; i <= 60; ++i) {
    enemy->position.x += 0.01f;
    ImportTurnState(game, InputMode::Executing, 0.05f * static_cast<float>(i));
    game.UpdateSightingMemory(0.05f);
  }
  const auto samples = game.Sightings(Team::Blue, 4);
  CHECK(samples.size() >= 6);
  for (const auto& s : samples) CHECK(game.GhostAlpha(s.at) == 1.0f);  // Fully shown mid-turn.

  // Turn ends: still fully visible, then each fades from its own start time.
  ImportTurnState(game, InputMode::AwaitingSelection, 3.0f);
  game.UpdateSightingMemory(0.0f);
  for (const auto& s : samples) CHECK(game.GhostAlpha(s.at) == 1.0f);
  const float step = 0.05f;
  std::vector<float> previous(samples.size(), 1.0f);
  bool sawMidFade = false;
  for (float t = step; t < 6.0f; t += step) {
    game.UpdateSightingMemory(step);
    for (size_t i = 0; i < samples.size(); ++i) {
      const float alpha = game.GhostAlpha(samples[i].at);
      CHECK(alpha <= previous[i] + 1e-6f);
      if (i > 0) CHECK(alpha >= game.GhostAlpha(samples[i - 1].at) - 1e-6f);  // Same order.
      if (alpha > 0.01f && alpha < 0.99f) sawMidFade = true;
      previous[i] = alpha;
    }
  }
  CHECK(sawMidFade);
  for (const auto& s : samples) CHECK(game.GhostAlpha(s.at) == 0.0f);

  // Per-item delay matches the appearance spacing.
  game.RestartGhostPlayback();
  ImportTurnState(game, InputMode::AwaitingSelection, 3.0f);
  const float a0 = samples.front().at, a1 = samples.back().at;
  CHECK(a1 > a0);
}

void TestReplaySeekForwardKeepsFadingGhosts() {
  GameLogic game(LegacyScene());
  game.SetReplayGhostMode(true);
  ImportTurnState(game, InputMode::Executing, 0.0f);
  game.UpdateSightingMemory(0.05f);
  CHECK(!game.Sightings(Team::Blue, 4).empty());
  game.RestartGhostPlayback(/*keepFading=*/true);  // Next step begins.
  CHECK(!game.Sightings(Team::Blue, 4).empty());
  game.UpdateSightingMemory(0.0f);
  CHECK(game.HasReplayGhosts());
  game.UpdateSightingMemory(0.5f);  // Still inside the hold.
  CHECK(game.HasReplayGhosts());
  game.RestartGhostPlayback();  // Backward seek / fresh start drops them.
  CHECK(game.Sightings(Team::Blue, 4).empty());
}

void TestNextTurnStartsWithoutLastTurnsGhosts() {
  GameLogic game(LegacyScene());
  ImportTurnState(game, InputMode::Executing, 0.0f);
  game.UpdateSightingMemory(0.05f);
  CHECK(!game.Sightings(Team::Blue, 4).empty());
  ImportTurnState(game, InputMode::AwaitingSelection, 1.0f);
  game.UpdateSightingMemory(0.0f);
  BlueLookAway(game, kPi);  // Enemy leaves view before the next turn.
  game.UpdateSightingMemory(0.05f);
  CHECK(!game.Sightings(Team::Blue, 4).empty());  // Still around to fade.
  ImportTurnState(game, InputMode::Executing, 0.0f);
  game.UpdateSightingMemory(0.05f);
  CHECK(game.Sightings(Team::Blue, 4).empty());  // Nothing persists across turns.
}

void TestSightingReentryAddsNewSample() {
  GameLogic game(LegacyScene());
  ImportTurnState(game, InputMode::Executing, 0.0f);
  StepSightings(game, 1.0f);
  const size_t before = game.Sightings(Team::Blue, 4).size();
  BlueLookAway(game, kPi);
  game.UpdateSightingMemory(0.05f);
  BlueLookAway(game, 0.0f);
  ImportTurnState(game, InputMode::Executing, 2.0f);
  game.UpdateSightingMemory(0.05f);
  const auto& samples = game.Sightings(Team::Blue, 4);
  CHECK(samples.size() == before + 1);
  CHECK(samples.back().at == 2.0f);
}

void TestResetClearsSightings() {
  GameLogic game(LegacyScene());
  StepSightings(game, 1.0f);
  CHECK(!game.Sightings(Team::Blue, 4).empty());
  game.Reset(LegacyScene());
  CHECK(game.Sightings(Team::Blue, 4).empty());
}

void TestImportStateOfNewGameClearsFollowerSightings() {
  GameLogic sim(LegacyScene()), follower(LegacyScene());
  GameSnapshot lateRound = sim.ExportState();
  lateRound.roundNumber = 3;
  CHECK(follower.ImportState(lateRound));
  StepSightings(follower, 1.0f);
  CHECK(!follower.Sightings(Team::Blue, 4).empty());
  sim.Reset(LegacyScene());  // New game: same unit ids, round back to 1.
  CHECK(follower.ImportState(sim.ExportState()));
  CHECK(follower.Sightings(Team::Blue, 4).empty());
}

void TestFollowerBuildsSightingsWithoutPhysicsUpdate() {
  GameLogic sim(LegacyScene()), follower(LegacyScene());
  MakePassive(sim);
  MakePassive(follower);
  sim.ClickUnit(4, Team::Red);
  sim.ChooseMove();
  sim.ClickGround(glm::vec3(-2.0f, 0.0f, 0.0f), Team::Red);
  sim.FinishMovePlan();
  CHECK(sim.FindUnit(4)->plan.type == PlannedActionType::Move);
  PassEveryoneElse(sim, {4});
  CHECK(sim.CanCommitRound());
  sim.CommitRound();
  CHECK(sim.Mode() == InputMode::Executing);

  // Mirror main.cpp: only the simulator runs Update() while Executing; both
  // pages tick sighting memory every frame.
  int frames = 0;
  while (sim.Mode() == InputMode::Executing && frames < 10000) {
    sim.Update(0.05f);
    CHECK(follower.ImportState(sim.ExportState()));
    if (follower.Mode() != InputMode::Executing) follower.Update(0.05f);
    sim.UpdateSightingMemory(0.05f);
    follower.UpdateSightingMemory(0.05f);
    ++frames;
  }
  CHECK(frames < 10000);
  const auto& simSamples = sim.Sightings(Team::Blue, 4);
  const auto& followerSamples = follower.Sightings(Team::Blue, 4);
  CHECK(simSamples.size() >= 4);
  CHECK(followerSamples.size() == simSamples.size());
  bool anyMoving = false;
  for (const auto& sample : followerSamples) anyMoving |= glm::length(sample.moveDirection) > 0.5f;
  CHECK(anyMoving);
}

// --- Ziplines (issue #166). ---

// Open 80x80 field, a 26-unit line from (-16,0,0) to (10,0,0) and a figure at
// (-18,0,0) with a 20-unit round budget: the far side (x = 20) is out of
// walking reach (38 away) but in zipline reach (2 + 6.5 ride + 10 = 18.5).
tactics::Scene ZiplineScene(float lineLength = 26.0f) {
  tactics::Scene scene;
  scene.mapHalfExtent = 40.0f;
  scene.ziplines.push_back(
      tactics::Zipline{glm::vec3(-16.0f, 0.0f, 0.0f), glm::vec3(-16.0f + lineLength, 0.0f, 0.0f)});
  auto add = [&](int id, tactics::Team team, glm::vec3 position) {
    tactics::Unit unit;
    unit.id = id;
    unit.team = team;
    unit.position = position;
    scene.units.push_back(unit);
  };
  add(0, tactics::Team::Blue, glm::vec3(-18.0f, 0.0f, 0.0f));
  add(1, tactics::Team::Blue, glm::vec3(-18.0f, 0.0f, 1.0f));
  add(3, tactics::Team::Red, glm::vec3(-2.0f, 0.0f, 12.0f));
  scene.units.back().facingYaw = 1.5707963f;  // Looks away from the line, so no overwatch halts a rider.
  return scene;
}

void PlanMove(GameLogic& game, int unitId, glm::vec3 destination) {
  game.ClickUnit(unitId, game.FindUnit(unitId)->team);
  game.ChooseMove();
  game.ClickGround(destination, game.FindUnit(unitId)->team);
  game.FinishMovePlan();
}

void PassRest(GameLogic& game) {
  for (const Unit& u : game.GetScene().units) {
    if (u.alive && u.plan.type == tactics::PlannedActionType::None) {
      game.ClickUnit(u.id, u.team);
      game.ChoosePass();
    }
  }
}

void TestZiplineExtendsReachBeyondWalking() {
  const glm::vec3 far(20.0f, 0.0f, 0.0f);

  // Without the line the click is out of the round's walking budget.
  tactics::Scene noLine = ZiplineScene();
  noLine.ziplines.clear();
  GameLogic walkOnly(noLine);
  walkOnly.ClickUnit(0, Team::Blue);
  walkOnly.ChooseMove();
  CHECK(walkOnly.ZiplineFrontiers().empty());
  walkOnly.HoverGround(far, Team::Blue);
  CHECK(!walkOnly.MovePreviewValid());
  walkOnly.ClickGround(far, Team::Blue);
  CHECK(walkOnly.FindUnit(0)->plan.type == tactics::PlannedActionType::None);

  // With it, the same click plans walk -> ride -> walk.
  GameLogic game(ZiplineScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  // Only the near end is affordable (the far one is 28 units of walking away).
  CHECK(game.ZiplineFrontiers().size() == 1);
  const auto& region = game.ZiplineFrontiers()[0];
  CHECK(region.zipline == 0);
  CHECK(glm::distance(region.entry, game.GetScene().ziplines[0].a) < 1e-4f);
  CHECK(glm::distance(region.exit, game.GetScene().ziplines[0].b) < 1e-4f);
  CHECK(std::fabs(region.walkCost - 2.0f) < 0.05f);
  // The walk region doesn't reach `far`; the zipline region does.
  const ReachField* walk = game.MoveFrontier();
  CHECK(walk != nullptr);
  auto reaches = [](const ReachField& f, glm::vec3 p) {
    const int ix = static_cast<int>(std::lround((p.x - f.minX) / f.step));
    const int iz = static_cast<int>(std::lround((p.z - f.minZ) / f.step));
    return f.Reached(ix, iz);
  };
  CHECK(!reaches(*walk, far));
  CHECK(reaches(region.field, far));
  CHECK(!reaches(region.field, glm::vec3(31.0f, 0.0f, 0.0f)));  // 21 beyond the exit: too far.

  game.HoverGround(far, Team::Blue);
  CHECK(game.MovePreviewValid());
  CHECK(game.MovePreviewRides().size() == 1);

  game.ClickGround(far, Team::Blue);
  const Unit* mover = game.FindUnit(0);
  CHECK(mover->plan.type == tactics::PlannedActionType::Move);
  CHECK(mover->plan.moveRides.size() == 1);
  const auto& path = mover->plan.movePath;
  const tactics::PathRide ride = mover->plan.moveRides[0];
  CHECK(ride.zipline == 0);
  CHECK(static_cast<size_t>(ride.segment) + 1 < path.size());
  CHECK(glm::distance(path[ride.segment], game.GetScene().ziplines[0].a) < 1e-4f);
  CHECK(glm::distance(path[ride.segment + 1], game.GetScene().ziplines[0].b) < 1e-4f);
  CHECK(glm::distance(path.back(), far) < 1e-3f);
  game.FinishMovePlan();

  PassRest(game);
  game.CommitRound();
  while (game.Mode() == InputMode::Executing) game.Update(0.05f);
  CHECK(glm::distance(game.FindUnit(0)->position, far) < 0.05f);
  CHECK(game.RoundNumber() == 2);
}

void TestZiplineCostScalesWithLength() {
  auto frontierOf = [](float lineLength) {
    GameLogic game(ZiplineScene(lineLength));
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    // The short line's far end is also within walking range; take the near-end entry.
    for (const auto& region : game.ZiplineFrontiers()) {
      if (glm::distance(region.entry, game.GetScene().ziplines[0].a) < 1e-4f) return region;
    }
    CHECK(false);
    return GameLogic::ZiplineFrontier{};
  };
  const auto longLine = frontierOf(26.0f);
  const auto shortLine = frontierOf(13.0f);
  CHECK(std::fabs(longLine.rideCost - 26.0f * tactics::constants::kZiplineCostFactor) < 1e-4f);
  CHECK(std::fabs(shortLine.rideCost - 13.0f * tactics::constants::kZiplineCostFactor) < 1e-4f);
  CHECK(std::fabs(longLine.rideCost - 2.0f * shortLine.rideCost) < 1e-4f);
  // The longer line leaves less budget for the onward walk: budget 20 - walk 2 - ride.
  CHECK(std::fabs(longLine.field.budget - (20.0f - longLine.walkCost - longLine.rideCost)) < 1e-3f);
  CHECK(std::fabs(shortLine.field.budget - (20.0f - shortLine.walkCost - shortLine.rideCost)) < 1e-3f);
  CHECK(shortLine.field.budget > longLine.field.budget);

  // A destination right at the edge of the short line's reach is out of the long line's.
  GameLogic game(ZiplineScene(26.0f));
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const glm::vec3 exit = game.GetScene().ziplines[0].b;
  game.HoverGround(exit + glm::vec3(longLine.field.budget - 0.5f, 0.0f, 0.0f), Team::Blue);
  CHECK(game.MovePreviewValid());
  game.HoverGround(exit + glm::vec3(longLine.field.budget + 1.0f, 0.0f, 0.0f), Team::Blue);
  CHECK(!game.MovePreviewValid());
}

void TestZiplineIsTwoWay() {
  tactics::Scene scene = ZiplineScene();
  scene.units[0].position = glm::vec3(12.0f, 0.0f, 0.0f);  // Near the b end.
  GameLogic game(scene);
  const glm::vec3 far(-26.0f, 0.0f, 0.0f);  // 38 away on foot; 2 + 6.5 + 10 by line.
  PlanMove(game, 0, far);
  const Unit* mover = game.FindUnit(0);
  CHECK(mover->plan.type == tactics::PlannedActionType::Move);
  CHECK(mover->plan.moveRides.size() == 1);
  const auto& path = mover->plan.movePath;
  const tactics::PathRide ride = mover->plan.moveRides[0];
  CHECK(glm::distance(path[ride.segment], game.GetScene().ziplines[0].b) < 1e-4f);
  CHECK(glm::distance(path[ride.segment + 1], game.GetScene().ziplines[0].a) < 1e-4f);
  PassRest(game);
  game.CommitRound();
  while (game.Mode() == InputMode::Executing) game.Update(0.05f);
  CHECK(glm::distance(game.FindUnit(0)->position, far) < 0.05f);
}

void TestZiplineRideIsFasterThanWalking() {
  GameLogic game(ZiplineScene());
  PlanMove(game, 0, glm::vec3(20.0f, 0.0f, 0.0f));
  PassRest(game);
  game.CommitRound();
  // 0.5 s walks the 2 units to the anchor; riding then advances 1/kZiplineCostFactor
  // world units per unit of budget (4 units/s of budget = 16 units/s of cable).
  for (int i = 0; i < 10; ++i) game.Update(0.05f);  // t = 0.5 s
  CHECK(game.FindUnit(0)->position.x < -15.5f);
  for (int i = 0; i < 10; ++i) game.Update(0.05f);  // t = 1.0 s: 0.5 s riding.
  const float expected = -16.0f + 0.5f * 4.0f / tactics::constants::kZiplineCostFactor;
  CHECK(game.IsUnitRiding(0));
  CHECK(std::fabs(game.FindUnit(0)->position.x - expected) < 0.5f);
}

void TestZiplineOccupiedLineBlocksSecondRider() {
  GameLogic game(ZiplineScene());
  MakePassive(game);
  game.SetFigureOverlapCheckEnabled(false);  // Both riders share the anchor on purpose.
  PlanMove(game, 0, glm::vec3(20.0f, 0.0f, 0.0f));
  PlanMove(game, 1, glm::vec3(20.0f, 0.0f, 1.0f));
  PassRest(game);
  game.CommitRound();

  const glm::vec3 anchor = game.GetScene().ziplines[0].a;
  bool sawBlocked = false;
  int ticks = 0;
  while (game.Mode() == InputMode::Executing && ++ticks < 2000) {
    game.Update(0.02f);
    const bool r0 = game.IsUnitRiding(0), r1 = game.IsUnitRiding(1);
    CHECK(!(r0 && r1));  // One rider at a time.
    // Unit 1 reaches the anchor while unit 0 is still on the line: it waits there.
    if (r0 && glm::distance(game.FindUnit(1)->position, anchor) < 1e-3f) sawBlocked = true;
  }
  CHECK(sawBlocked);
  CHECK(game.Mode() != InputMode::Executing);
  // The round window is fixed, so the second rider (held at the anchor) is
  // cut off rather than extending the round.
  CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(20.0f, 0.0f, 0.0f)) < 0.05f);
  CHECK(glm::distance(game.FindUnit(1)->position, glm::vec3(20.0f, 0.0f, 1.0f)) > 0.05f);
}

void TestZiplineRiderCannotShoot() {
  GameLogic game(ZiplineScene());
  MakePassive(game);
  Unit* rider = game.FindUnit(0);
  Unit* enemy = game.FindUnit(3);
  enemy->position = glm::vec3(-2.0f, 0.0f, 3.0f);
  PlanMove(game, 0, glm::vec3(20.0f, 0.0f, 0.0f));
  PassRest(game);
  // Open ground, enemy in the cone: the shot connects while walking...
  CHECK(game.ShotHitChance(*rider, *enemy) > 0.0f);
  game.CommitRound();
  bool sawRide = false;
  for (int i = 0; i < 400 && game.Mode() == InputMode::Executing; ++i) {
    game.Update(0.02f);
    if (game.IsUnitRiding(0)) {
      sawRide = true;
      CHECK(game.ShotHitChance(*rider, *enemy) == 0.0f);  // ...but not while riding.
    }
  }
  CHECK(sawRide);
}

void TestZiplinePlanSnapshotRoundTrip() {
  GameLogic game(ZiplineScene());
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(20.0f, 0.0f, 0.0f), Team::Blue);
  game.ClickGround(glm::vec3(20.0f, 0.0f, 12.0f), Team::Blue);  // A later leg, walk only.
  game.FinishMovePlan();
  const auto& plan = game.FindUnit(0)->plan;
  CHECK(plan.moveRides.size() == 1);
  CHECK(plan.queuedLegs.size() == 1);

  tactics::GameSnapshot out;
  CHECK(tactics::DeserializeSnapshot(tactics::SerializeSnapshot(game.ExportState()), &out));
  GameLogic mirror(ZiplineScene());
  CHECK(mirror.ImportState(out));
  CHECK(mirror.FindUnit(0)->plan.moveRides == plan.moveRides);
  CHECK(mirror.FindUnit(0)->plan.queuedLegs.size() == 1);
  CHECK(mirror.FindUnit(0)->plan.queuedLegRides.empty() ||
        mirror.FindUnit(0)->plan.queuedLegRides[0].empty());

  // A later leg that itself rides survives the round trip.
  GameLogic chained(ZiplineScene());
  chained.ClickUnit(0, Team::Blue);
  chained.ChooseMove();
  chained.ClickGround(glm::vec3(20.0f, 0.0f, 0.0f), Team::Blue);
  chained.ClickGround(glm::vec3(-14.0f, 0.0f, 0.0f), Team::Blue);  // Back across the line.
  chained.FinishMovePlan();
  const auto& chainedPlan = chained.FindUnit(0)->plan;
  CHECK(chainedPlan.queuedLegRides.size() == 1 && chainedPlan.queuedLegRides[0].size() == 1);
  CHECK(tactics::DeserializeSnapshot(tactics::SerializeSnapshot(chained.ExportState()), &out));
  CHECK(mirror.ImportState(out));
  CHECK(mirror.FindUnit(0)->plan.moveRides == chainedPlan.moveRides);
  CHECK(mirror.FindUnit(0)->plan.queuedLegRides == chainedPlan.queuedLegRides);
}

// Street-to-roof line: a 6-high building at x in [2,10] with a flat roof slab
// and a line from the street (-7,0,0) up to the roof (3,6.05,0).
tactics::Scene RoofZiplineScene() {
  tactics::Scene scene;
  scene.mapHalfExtent = 40.0f;
  scene.obstacles.push_back(tactics::Obstacle{
      tactics::AABB{glm::vec3(2.0f, 0.0f, -4.0f), glm::vec3(10.0f, 6.0f, 4.0f)}});
  tactics::WalkSurface roof;
  roof.vertices = {{2.25f, 6.05f, -3.75f}, {2.25f, 6.05f, 3.75f}, {9.75f, 6.05f, 3.75f},
                   {9.75f, 6.05f, -3.75f}};
  scene.walkSurfaces.push_back(roof);
  scene.ziplines.push_back(
      tactics::Zipline{glm::vec3(-7.0f, 0.0f, 0.0f), glm::vec3(3.0f, 6.05f, 0.0f)});
  tactics::Unit blue;
  blue.id = 0;
  blue.team = tactics::Team::Blue;
  blue.position = glm::vec3(-9.0f, 0.0f, 0.0f);
  scene.units.push_back(blue);
  tactics::Unit red;
  red.id = 3;
  red.team = tactics::Team::Red;
  red.position = glm::vec3(-9.0f, 0.0f, 20.0f);
  scene.units.push_back(red);
  return scene;
}

// Rides the line street -> roof -> street, checking the ride pose state
// (travel along the cable, slope sign) on the way and that the rider lands
// on the roof / back on the street.
void TestZiplineRoofAccessBothDirections() {
  GameLogic game(RoofZiplineScene());
  MakePassive(game);
  const glm::vec3 roofSpot(7.0f, 6.05f, 0.0f);
  PlanMove(game, 0, roofSpot);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Move);
  CHECK(game.FindUnit(0)->plan.moveRides.size() == 1);
  PassRest(game);
  game.CommitRound();
  bool sawUphill = false;
  float lastTravel = -1.0f;
  for (int i = 0; i < 400 && game.Mode() == InputMode::Executing; ++i) {
    game.Update(0.02f);
    const Unit* u = game.FindUnit(0);
    if (u->rideTravel >= 0.0f) {
      sawUphill |= u->rideSlope > 0.5f && std::fabs(u->rideLength - 11.7f) < 0.2f;
      CHECK(u->rideTravel >= lastTravel - 1e-4f && u->rideTravel <= u->rideLength + 1e-4f);
      lastTravel = u->rideTravel;
    }
  }
  CHECK(sawUphill);
  CHECK(game.FindUnit(0)->rideTravel < 0.0f);
  CHECK(glm::distance(game.FindUnit(0)->position, roofSpot) < 0.05f);

  // And back down to the street.
  const glm::vec3 street(-12.0f, 0.0f, 0.0f);
  PlanMove(game, 0, street);
  CHECK(game.FindUnit(0)->plan.type == tactics::PlannedActionType::Move);
  CHECK(game.FindUnit(0)->plan.moveRides.size() == 1);
  PassRest(game);
  game.CommitRound();
  bool sawDownhill = false;
  for (int i = 0; i < 400 && game.Mode() == InputMode::Executing; ++i) {
    game.Update(0.02f);
    const Unit* u = game.FindUnit(0);
    sawDownhill |= u->rideTravel >= 0.0f && u->rideSlope < -0.5f;
  }
  CHECK(sawDownhill);
  CHECK(glm::distance(game.FindUnit(0)->position, street) < 0.05f);

  // The roof is only reachable by the line: no walking route from the street.
  tactics::Scene noLine = RoofZiplineScene();
  noLine.ziplines.clear();
  GameLogic noZip(noLine);
  PlanMove(noZip, 0, roofSpot);
  CHECK(noZip.FindUnit(0)->plan.type != tactics::PlannedActionType::Move);
}

// The ride pose state survives a snapshot, so a follower plays the same animation.
void TestRideStateInSnapshot() {
  GameLogic game(RoofZiplineScene());
  Unit* u = game.FindUnit(0);
  u->rideTravel = 3.5f;
  u->rideLength = 11.7f;
  u->rideSlope = -0.6f;
  tactics::GameSnapshot snap;
  CHECK(tactics::DeserializeSnapshot(tactics::SerializeSnapshot(game.ExportState()), &snap));
  GameLogic mirror(RoofZiplineScene());
  CHECK(mirror.ImportState(snap));
  CHECK(mirror.FindUnit(0)->rideTravel == 3.5f);
  CHECK(mirror.FindUnit(0)->rideLength == 11.7f);
  CHECK(mirror.FindUnit(0)->rideSlope == -0.6f);
}

void TestZiplineLegsChainAcrossRounds() {
  // Leg 1 rides across; leg 2 rides back. Each leg is priced separately.
  GameLogic game(ZiplineScene());
  MakePassive(game);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(20.0f, 0.0f, 0.0f), Team::Blue);
  game.ClickGround(glm::vec3(-14.0f, 0.0f, 0.0f), Team::Blue);  // 34 on foot from leg 1's end: ride back.
  game.FinishMovePlan();
  const auto& plan = game.FindUnit(0)->plan;
  CHECK(plan.queuedLegs.size() == 1);
  CHECK(plan.moveRides.size() == 1);
  CHECK(plan.queuedLegRides.size() == 1 && plan.queuedLegRides[0].size() == 1);
  for (int round = 0; round < 2; ++round) {
    PassRest(game);
    game.CommitRound();
    while (game.Mode() == InputMode::Executing) game.Update(0.05f);
  }
  CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(-14.0f, 0.0f, 0.0f)) < 0.05f);
}

// ---- Turn timeline: scrub/replay history (issue #143). ----

tactics::Scene TwoUnitTimelineScene() {
  tactics::Scene scene;
  tactics::Unit blue;
  blue.id = 0;
  blue.team = tactics::Team::Blue;
  blue.position = glm::vec3(-8.0f, 0.0f, 0.0f);
  blue.facingYaw = 0.0f;
  scene.units.push_back(blue);
  tactics::Unit red;
  red.id = 1;
  red.team = tactics::Team::Red;
  red.position = glm::vec3(8.0f, 0.0f, 0.0f);
  red.facingYaw = 3.14159265f;
  scene.units.push_back(red);
  return scene;
}

// Plans blue 0's move to `destination` (red 1 passes), commits, and runs the
// round to completion while the timeline observes each step -- the same
// Observe-after-Update cadence as main.cpp's frame loop.
void PlayTimelineRound(GameLogic& game, TurnTimeline& timeline, const glm::vec3& destination) {
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(destination, Team::Blue);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  int steps = 0;
  while (game.Mode() == InputMode::Executing && ++steps < 10000) {
    game.Update(0.05f);
    game.UpdateSightingMemory(0.05f);
    timeline.Observe(game, 0.05f);
  }
  CHECK(steps < 10000);
  timeline.Observe(game, 0.0f);
}

void TestTurnTimelineRecordsTicksAndReplays() {
  GameLogic game(TwoUnitTimelineScene());
  MakePassive(game);
  TurnTimeline timeline;
  timeline.Reset(game);
  TimelinePlayback playback;

  CHECK(timeline.Ticks().size() == 1);
  CHECK(timeline.Ticks()[0].label == "Start");
  CHECK(timeline.FrameCount() == 1);

  PlayTimelineRound(game, timeline, glm::vec3(0.0f, 0.0f, 0.0f));  // 8 units, ~2 s.
  CHECK(game.RoundNumber() == 2);
  CHECK(timeline.Ticks().size() == 2);
  CHECK(timeline.Ticks()[1].label == "T1");
  CHECK(timeline.FrameCount() > 10);  // The executing round was captured frame by frame.

  // Seek back to the start: the replay shows the original state...
  CHECK(playback.SeekTick(timeline, game, 0));
  CHECK(playback.Active());
  CHECK(!playback.Playing());
  CHECK(playback.Game().RoundNumber() == 1);
  CHECK(glm::distance(playback.Game().FindUnit(0)->position, glm::vec3(-8.0f, 0.0f, 0.0f)) <
        1e-3f);
  // ...while the live game is untouched.
  CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(0.0f)) < 1e-3f);
  CHECK(game.RoundNumber() == 2);

  // Play one second: the replayed mover is mid-walk near x = -4 (4 u/s).
  playback.Play(timeline, game);
  CHECK(playback.Playing());
  playback.Update(timeline, 1.0f);
  CHECK(std::fabs(playback.Game().FindUnit(0)->position.x - (-4.0f)) < 0.5f);
  CHECK(playback.Game().FindUnit(0)->position.x > -8.0f + 1e-3f);

  // Fast-forward far past the end: playback pauses at the live end, on the
  // round's final state.
  playback.Update(timeline, 100.0f);
  CHECK(playback.Active());
  CHECK(!playback.Playing());
  CHECK(playback.AtLiveEnd(timeline));
  CHECK(glm::distance(playback.Game().FindUnit(0)->position, glm::vec3(0.0f)) < 1e-3f);

  // Seeking to the newest tick while paused returns to the live view.
  CHECK(playback.SeekTick(timeline, game, 1));
  CHECK(!playback.Active());
}

void TestTurnTimelineHalfSpeed() {
  GameLogic game(TwoUnitTimelineScene());
  MakePassive(game);
  TurnTimeline timeline;
  timeline.Reset(game);
  PlayTimelineRound(game, timeline, glm::vec3(0.0f, 0.0f, 0.0f));

  TimelinePlayback full;
  TimelinePlayback half;
  CHECK(!half.HalfSpeed());  // Default off.
  CHECK(half.Speed() == 1.0f);
  half.SetHalfSpeed(true);
  CHECK(half.Speed() == 0.5f);

  CHECK(full.SeekTick(timeline, game, 0));
  CHECK(half.SeekTick(timeline, game, 0));
  full.Play(timeline, game);
  half.Play(timeline, game);
  // Half speed at 2 s shows what 1x shows at 1 s.
  full.Update(timeline, 1.0f);
  half.Update(timeline, 2.0f);
  CHECK(full.FrameIndex() == half.FrameIndex());
  CHECK(glm::distance(full.Game().FindUnit(0)->position, half.Game().FindUnit(0)->position) <
        1e-4f);
  // Same pace in small steps (the app's frame loop).
  TimelinePlayback stepped;
  stepped.SetHalfSpeed(true);
  CHECK(stepped.SeekTick(timeline, game, 0));
  stepped.Play(timeline, game);
  for (int i = 0; i < 120; ++i) stepped.Update(timeline, 1.0f / 60.0f);
  CHECK(stepped.FrameIndex() == half.FrameIndex());

  // Toggling persists across seeks and Reset(), and reaches the same final state.
  half.Reset();
  CHECK(half.HalfSpeed());
  CHECK(half.SeekTick(timeline, game, 0));
  half.Play(timeline, game);
  half.Update(timeline, 100.0f);
  CHECK(half.AtLiveEnd(timeline));
  CHECK(glm::distance(half.Game().FindUnit(0)->position, glm::vec3(0.0f)) < 1e-3f);
  half.ToggleHalfSpeed();
  CHECK(!half.HalfSpeed());
}

void TestTurnTimelineReplayGhostLifetimes() {
  GameLogic game(TwoUnitTimelineScene());
  MakePassive(game);
  TurnTimeline timeline;
  timeline.Reset(game);
  TimelinePlayback playback;
  PlayTimelineRound(game, timeline, glm::vec3(0.0f, 0.0f, 0.0f));
  PlayTimelineRound(game, timeline, glm::vec3(0.0f, 0.0f, 4.0f));

  // Replay: no hold between turns; items stamped at the replay clock's 0
  // live kReplayTracerLife (bullets) / kReplayGhostHold + fade (ghosts).
  CHECK(playback.SeekFrame(timeline, game, 0));
  playback.Play(timeline, game);
  const GameLogic& replay = playback.Game();
  Tracer stamp0{};
  stamp0.at = 0.0f;
  playback.Update(timeline, 0.25f);
  CHECK(replay.TracerAlpha(stamp0) > 0.0f && replay.TracerAlpha(stamp0) < 1.0f);
  CHECK(replay.GhostAlpha(0.0f) == 1.0f);
  playback.Update(timeline, 0.75f);
  CHECK(replay.TracerAlpha(stamp0) == 0.0f);
  CHECK(replay.GhostAlpha(0.0f) == 1.0f);
  playback.Update(timeline, 0.25f);  // 1.25 s: ghost has started to fade.
  CHECK(replay.GhostAlpha(0.0f) < 1.0f && replay.GhostAlpha(0.0f) > 0.0f);
  playback.Update(timeline, 0.5f);
  CHECK(replay.GhostAlpha(0.0f) == 0.0f);

  // The live game keeps the per-turn behaviour: opaque while executing.
  CHECK(GameLogic::TracerAlphaForAge(0.0f) == 1.0f);

  // Reaching the live end pauses, but leftovers keep fading until gone.
  playback.SeekFrame(timeline, game, 0);
  playback.Play(timeline, game);
  playback.Update(timeline, 100.0f);
  CHECK(!playback.Playing());
  for (int i = 0; i < 40; ++i) playback.Update(timeline, 0.1f);
  CHECK(!playback.Game().HasReplayGhosts());
  CHECK(playback.Game().Tracers().empty());
}

void TestTurnTimelineResetsOnNewMatch() {
  GameLogic game(TwoUnitTimelineScene());
  MakePassive(game);
  TurnTimeline timeline;
  timeline.Reset(game);
  TimelinePlayback playback;

  PlayTimelineRound(game, timeline, glm::vec3(0.0f, 0.0f, 0.0f));
  CHECK(timeline.Ticks().size() == 2);
  CHECK(playback.SeekTick(timeline, game, 0));
  CHECK(playback.Active());

  // A new match is detected from observation alone (the round counter went
  // backwards) -- how a follower, which gets no explicit Reset call, learns
  // of it. Observe reports it so the caller can drop the replay.
  game.Reset(TwoUnitTimelineScene());
  CHECK(timeline.Observe(game, 0.016f));
  playback.Reset();
  CHECK(!playback.Active());
  CHECK(timeline.Ticks().size() == 1);
  CHECK(timeline.FrameCount() == 1);

  // The new match records a fresh history replayable from its own start.
  PlayTimelineRound(game, timeline, glm::vec3(-2.0f, 0.0f, 4.0f));
  CHECK(timeline.Ticks().size() == 2);
  CHECK(playback.SeekTick(timeline, game, 0));
  CHECK(glm::distance(playback.Game().FindUnit(0)->position, glm::vec3(-8.0f, 0.0f, 0.0f)) <
        1e-3f);
  playback.Play(timeline, game);
  playback.Update(timeline, 100.0f);
  CHECK(glm::distance(playback.Game().FindUnit(0)->position, glm::vec3(-2.0f, 0.0f, 4.0f)) <
        1e-3f);
}

// Minimal flat scene for the free-aim tests: unit ids are sequential from 0
// so sighting memory indexes line up.
tactics::Scene AimScene(const std::vector<std::pair<Team, glm::vec3>>& layout,
                        std::initializer_list<tactics::Obstacle> obstacles = {}) {
  tactics::Scene scene;
  scene.mapHalfExtent = 30.0f;
  for (const tactics::Obstacle& obstacle : obstacles) scene.obstacles.push_back(obstacle);
  int id = 0;
  for (const auto& [team, position] : layout) {
    tactics::Unit unit;
    unit.id = id++;
    unit.team = team;
    unit.position = position;
    scene.units.push_back(unit);
  }
  return scene;
}

void TestAimRayResolvesUnitAndSurface() {
  GameLogic game(LegacyScene());
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);

  // Camera ray onto open ground in the shooter's LOS: a surface aim.
  auto down = [](float x, float z) {
    return std::make_pair(glm::vec3(x, 20.0f, z), glm::vec3(0.0f, -1.0f, 0.0f));
  };
  auto [o1, d1] = down(0.0f, 0.0f);
  GameLogic::AimRayResult aim = game.ResolveAimRay(o1, d1);
  CHECK(aim.kind == GameLogic::AimRayResult::Kind::Surface);
  CHECK(glm::distance(aim.point, glm::vec3(0.0f)) < 0.05f);

  // Ground hidden behind the z=-4 wall: not aimable directly, so nothing.
  auto [o2, d2] = down(4.0f, -4.0f);
  aim = game.ResolveAimRay(o2, d2);
  CHECK(aim.kind == GameLogic::AimRayResult::Kind::None);

  // A visible enemy under the cursor beats the surface behind it.
  auto [o3, d3] = down(8.0f, 0.0f);
  aim = game.ResolveAimRay(o3, d3);
  CHECK(aim.kind == GameLogic::AimRayResult::Kind::Unit);
  CHECK(aim.unitId == 4);

  // A sky ray has no aimable surface: nothing is placed.
  const Unit* shooter = game.FindUnit(1);
  aim = game.ResolveAimRay(shooter->EyePosition() + glm::vec3(0.0f, 0.5f, 0.0f),
                           glm::vec3(0.3f, 1.0f, 0.0f));
  CHECK(aim.kind == GameLogic::AimRayResult::Kind::None);
  game.ClickAimRay(shooter->EyePosition() + glm::vec3(0.0f, 0.5f, 0.0f),
                   glm::vec3(0.3f, 1.0f, 0.0f), Team::Blue);
  CHECK(!game.GetAimPreview().has_value());
}

void TestFreeAimPreviewPlaceConfirmAndCancel() {
  GameLogic game(LegacyScene());
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();

  // Confirm with nothing placed: no-op.
  game.ConfirmAim(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);

  // Tap-to-place via the ray path, then cancel drops the marker.
  game.ClickAimRay(glm::vec3(0.0f, 20.0f, 0.0f), glm::vec3(0.0f, -1.0f, 0.0f), Team::Blue);
  CHECK(game.GetAimPreview().has_value());
  game.CancelAction();
  CHECK(!game.GetAimPreview().has_value());
  CHECK(game.Mode() == InputMode::ActionMenu);

  // Place again, confirm: the plan is a free-aim shot, no locked target.
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(2.0f, 0.0f, 1.0f), Team::Blue);
  // Only the shooter's own side can place/confirm.
  game.ConfirmAim(Team::Red);
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);
  game.ConfirmAim(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const Unit* shooter = game.FindUnit(1);
  CHECK(shooter->plan.type == PlannedActionType::Shoot);
  CHECK(shooter->plan.hasAimPoint);
  CHECK(shooter->plan.shootTargetId == -1);
  CHECK(glm::distance(shooter->plan.aimPoint, glm::vec3(2.0f, 0.0f, 1.0f)) < 1e-5f);

  // Locking onto a figure instead clears any placed marker and the aim flag.
  GameLogic g2(LegacyScene());
  g2.ClickUnit(1, Team::Blue);
  g2.ChooseShoot();
  g2.PlaceAimPoint(glm::vec3(2.0f, 0.0f, 1.0f), Team::Blue);
  CHECK(g2.GetAimPreview().has_value());
  g2.ClickUnit(4, Team::Blue);
  CHECK(!g2.GetAimPreview().has_value());
  const Unit* locked = g2.FindUnit(1);
  CHECK(locked->plan.shootTargetId == 4);
  CHECK(!locked->plan.hasAimPoint);
}

void TestFreeAimShotFiresBehindShooterAndFacesAimPoint() {
  // The shooter starts facing *away* from its aim point: a locked shot
  // could never fire (hard cone gate), but a free-aim shot turns the figure.
  GameLogic game(AimScene({{Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(10.0f, 0.0f, 0.0f)}}));
  Unit* shooter = game.FindUnit(0);
  shooter->facingYaw = kPi;  // Facing -X; red1 is at +X and unseen.
  CHECK(!game.ComputeVisibility(Team::Blue).UnitVisible(1));

  game.SetShotRollSource([] { return 0.0f; });
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(10.0f, 0.9f, 0.0f), Team::Blue);
  game.ConfirmAim(Team::Blue);
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  game.Update(10.0f);

  CHECK(!game.FindUnit(1)->alive);
  // After the shot the figure faces its aim point, feeding the next rounds'
  // FOV/overwatch.
  CHECK(std::fabs(game.FindUnit(0)->facingYaw) < 1e-3f);
  CHECK(game.Winner() == Team::Blue);
}

void TestFreeAimBlindHitRevealsMissDoesNot() {
  const auto layout = std::vector<std::pair<Team, glm::vec3>>{
      {Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(12.0f, 0.0f, 0.0f)}};
  // Hit: the one bit of info a connecting blind shot earns is a sighting
  // sample of the figure it downed.
  {
    GameLogic game(AimScene(layout));
    game.FindUnit(0)->facingYaw = kPi;  // Red1 is unseen throughout.
    game.SetShotRollSource([] { return 0.0f; });
    game.ClickUnit(0, Team::Blue);
    game.ChooseShoot();
    game.PlaceAimPoint(glm::vec3(12.0f, 0.9f, 0.0f), Team::Blue);
    game.ConfirmAim(Team::Blue);
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    game.Update(10.0f);
    CHECK(!game.FindUnit(1)->alive);
    CHECK(!game.Sightings(Team::Blue, 1).empty());
  }
  // Miss: nothing is revealed -- the shooter learns nothing from a shot
  // into the dark that doesn't connect.
  {
    GameLogic game(AimScene(layout));
    game.FindUnit(0)->facingYaw = kPi;
    game.SetShotRollSource([] { return 0.999999f; });
    game.ClickUnit(0, Team::Blue);
    game.ChooseShoot();
    game.PlaceAimPoint(glm::vec3(12.0f, 0.9f, 0.0f), Team::Blue);
    game.ConfirmAim(Team::Blue);
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    game.Update(10.0f);
    CHECK(game.FindUnit(1)->alive);
    CHECK(game.Sightings(Team::Blue, 1).empty());
    // The shot was still taken: animation beat played and the figure turned.
    CHECK(std::fabs(game.FindUnit(0)->facingYaw) < 1e-3f);
  }
}

void TestFreeAimTraceStopsAtWalls() {
  const tactics::Obstacle wall{
      tactics::AABB{glm::vec3(5.0f, 0.0f, -2.0f), glm::vec3(6.0f, 2.5f, 2.0f)}};
  GameLogic game(AimScene(
      {{Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(10.0f, 0.0f, 0.0f)}}, {wall}));
  game.SetShotRollSource([] { return 0.0f; });
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(10.0f, 0.9f, 0.0f), Team::Blue);
  game.ConfirmAim(Team::Blue);
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  game.Update(10.0f);
  // Even a guaranteed roll can't reach through the wall; nothing is revealed.
  CHECK(game.FindUnit(1)->alive);
  CHECK(game.Sightings(Team::Blue, 1).empty());
}

void TestFreeAimFriendlyFireFlag() {
  const auto layout = std::vector<std::pair<Team, glm::vec3>>{
      {Team::Blue, glm::vec3(0.0f)},
      {Team::Blue, glm::vec3(5.0f, 0.0f, 0.0f)},   // Teammate in the bullet's path.
      {Team::Red, glm::vec3(10.0f, 0.0f, 0.0f)}};
  // Friendly fire on (the default): the teammate absorbs the trace first.
  {
    GameLogic game(AimScene(layout));
    CHECK(game.FriendlyFireEnabled());
    game.SetShotRollSource([] { return 0.0f; });
    game.ClickUnit(0, Team::Blue);
    game.ChooseShoot();
    game.PlaceAimPoint(glm::vec3(10.0f, 0.9f, 0.0f), Team::Blue);
    game.ConfirmAim(Team::Blue);
    game.ClickUnit(1, Team::Blue);
    game.ChoosePass();
    game.ClickUnit(2, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    game.Update(10.0f);
    CHECK(!game.FindUnit(1)->alive);
    CHECK(game.FindUnit(2)->alive);
  }
  // Flag off: teammates are transparent to the trace; the bullet flies on
  // and takes the enemy behind them.
  {
    GameLogic game(AimScene(layout));
    game.SetFriendlyFireEnabled(false);
    game.SetShotRollSource([] { return 0.0f; });
    game.ClickUnit(0, Team::Blue);
    game.ChooseShoot();
    game.PlaceAimPoint(glm::vec3(10.0f, 0.9f, 0.0f), Team::Blue);
    game.ConfirmAim(Team::Blue);
    game.ClickUnit(1, Team::Blue);
    game.ChoosePass();
    game.ClickUnit(2, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    game.Update(10.0f);
    CHECK(game.FindUnit(1)->alive);
    CHECK(!game.FindUnit(2)->alive);
  }
}

void TestFreeAimAreaDenialShotLeaksNothing() {
  GameLogic game(AimScene(
      {{Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(12.0f, 0.0f, 12.0f)}}));
  game.FindUnit(0)->facingYaw = kPi;
  game.SetShotRollSource([] { return 0.0f; });  // Even a guaranteed roll hits nobody.
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(8.0f, 0.0f, 0.0f), Team::Blue);  // Empty lane.
  game.ConfirmAim(Team::Blue);
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  game.Update(10.0f);
  CHECK(game.FindUnit(1)->alive);
  CHECK(game.Sightings(Team::Blue, 1).empty());
  CHECK(game.RoundNumber() == 2);
  // The bluff still swings the figure toward the point it covered.
  CHECK(std::fabs(game.FindUnit(0)->facingYaw) < 1e-3f);
}

void TestFollowerMirrorsBlindHitReveal() {
  // The reveal a blind hit earns is recorded by the simulating instance in
  // ResolvePendingShots; a mirroring follower (snapshots carry no sighting
  // memory) must reconstruct it from the death arriving out of its FOV.
  const auto layout = std::vector<std::pair<Team, glm::vec3>>{
      {Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(12.0f, 0.0f, 0.0f)}};
  GameLogic simulator(AimScene(layout));
  GameLogic follower(AimScene(layout));
  simulator.FindUnit(0)->facingYaw = kPi;  // Red1 stays unseen by Blue.
  CHECK(follower.ImportState(simulator.ExportState()));

  simulator.SetShotRollSource([] { return 0.0f; });
  simulator.ClickUnit(0, Team::Blue);
  simulator.ChooseShoot();
  simulator.PlaceAimPoint(glm::vec3(12.0f, 0.9f, 0.0f), Team::Blue);
  simulator.ConfirmAim(Team::Blue);
  simulator.ClickUnit(1, Team::Red);
  simulator.ChoosePass();
  simulator.CommitRound();
  // The shooter turned toward +X, so the downed red is now inside its live
  // FOV; reposition the body out of the cone before mirroring so the
  // follower really is learning about an unseen death. (In the live game
  // this is the around-cover case, where the body stays hidden.)
  simulator.FindUnit(0)->facingYaw = kPi;
  CHECK(!simulator.FindUnit(1)->alive);
  CHECK(follower.ImportState(simulator.ExportState()));
  CHECK(!follower.Sightings(Team::Blue, 1).empty());
}

void TestFreeAimPlanSnapshotAndProtocolRoundTrip() {
  GameLogic game(LegacyScene());
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(3.25f, 0.5f, -2.75f), Team::Blue);
  game.ConfirmAim(Team::Blue);

  // Export -> text protocol -> import lands the identical free-aim plan on
  // a mirroring peer (the two-canvas page ships plans this way).
  const GameSnapshot snapshot = game.ExportState();
  const std::string wire = SerializeSnapshot(snapshot);
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(wire, &decoded));
  bool checked = false;
  for (const auto& u : decoded.units) {
    if (u.id != 1) continue;
    checked = true;
    CHECK(u.planType == PlannedActionType::Shoot);
    CHECK(u.planHasAimPoint);
    CHECK(u.planShootTargetId == -1);
    CHECK(glm::distance(u.planAimPoint, glm::vec3(3.25f, 0.5f, -2.75f)) < 1e-4f);
  }
  CHECK(checked);

  GameLogic follower(LegacyScene());
  CHECK(follower.ImportState(decoded));
  const Unit* mirrored = follower.FindUnit(1);
  CHECK(mirrored->plan.type == PlannedActionType::Shoot);
  CHECK(mirrored->plan.hasAimPoint);
  CHECK(glm::distance(mirrored->plan.aimPoint, glm::vec3(3.25f, 0.5f, -2.75f)) < 1e-4f);

  // ImportTeamPlans (the mid-planning sync path) carries it too.
  GameLogic peer(LegacyScene());
  CHECK(peer.ImportTeamPlans(decoded, Team::Blue));
  CHECK(peer.FindUnit(1)->plan.hasAimPoint);
}

// Flag state (carrier, position, drop beat) and the grab reach beat survive
// the snapshot text protocol; a flag-less scene round-trips as disabled.
void TestFlagSnapshotRoundTrip() {
  GameLogic off(LegacyScene());
  GameSnapshot decodedOff;
  CHECK(DeserializeSnapshot(SerializeSnapshot(off.ExportState()), &decodedOff));
  CHECK(!decodedOff.flag.enabled);

  Scene scene;
  scene.flag.enabled = true;
  scene.flag.winOnGrab = false;
  scene.flag.position = glm::vec3(0.0f, 0.0f, 0.0f);
  for (int id = 0; id < 2; ++id) {
    Unit u;
    u.id = id;
    u.team = id == 0 ? Team::Blue : Team::Red;
    u.position = glm::vec3(id == 0 ? -3.0f : 6.0f, 0.0f, 0.0f);
    scene.units.push_back(u);
  }
  GameLogic game(scene);
  CHECK(game.Flag().enabled);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(0.0f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  game.Update(1.0f);
  game.Update(1.0f);
  CHECK(game.Flag().carrierId == 0);
  CHECK(game.FindUnit(0)->carryingFlag);

  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &decoded));
  CHECK(decoded.flag.enabled && decoded.flag.carrierId == 0);
  GameLogic follower(scene);
  CHECK(follower.ImportState(decoded));
  CHECK(follower.Flag().carrierId == 0);
  CHECK(follower.FindUnit(0)->carryingFlag);
  CHECK(!follower.FindUnit(1)->carryingFlag);
  CHECK(glm::distance(follower.FlagPosition(), game.FlagPosition()) < 1e-3f);
}

// A resolved shot leaves a tracer from the muzzle toward the target; it
// survives the snapshot round trip (followers) and expires after
// next turn's start.
void TestLiveTracerFadesWithinOneSecond() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });
  CHECK(game.ResolveShot(*game.FindUnit(1), *game.FindUnit(4)));
  const Tracer tracer = game.Tracers().front();
  CHECK(game.TracerAlpha(tracer) == 1.0f);
  game.Update(0.25f);
  const float mid = game.TracerAlpha(game.Tracers().front());
  CHECK(mid > 0.0f && mid < 1.0f);
  game.Update(0.75f);
  CHECK(game.TracerAlpha(game.Tracers().front()) == 0.0f);
}

void TestShotLeavesFadingTracer() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });
  Unit* shooter = game.FindUnit(1);
  Unit* target = game.FindUnit(4);
  CHECK(game.Tracers().empty());
  CHECK(game.ResolveShot(*shooter, *target));
  CHECK(game.Tracers().size() == 1);
  const Tracer tracer = game.Tracers().front();
  CHECK(tracer.team == Team::Blue);
  CHECK(tracer.at == 0.0f);
  CHECK(glm::length(tracer.to - target->EyePosition()) < 1e-4f);

  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  GameLogic follower(LegacyScene());
  CHECK(follower.ImportState(snap));
  CHECK(follower.Tracers().size() == 1);
  CHECK(glm::length(follower.Tracers().front().from - tracer.from) < 1e-4f);

  // Not executing and never played a turn: nothing is shown. Tracers fade on
  // the ghost clock after a turn ends.
  CHECK(game.GhostAlpha(tracer.at) == 0.0f);
}

// Multi-shot bursts (issue #138): the per-weapon magazine and fire interval
// cap how many shots one shooting action may fire within the round window.
void TestWeaponBurstCaps() {
  CHECK(StatsOf(WeaponType::DesertEagle).magazineSize == 8);
  CHECK(StatsOf(WeaponType::AssaultRifle).magazineSize == 30);
  CHECK(StatsOf(WeaponType::SniperRifle).magazineSize == 5);
  // At the 5 s round: the Deagle's 8-round magazine binds (10 shots at its
  // 0.5 s interval would fit), the AR's 30-round magazine binds before its
  // interval (~31 shots fit), and the sniper bolt-cycles 5 times.
  CHECK(MaxShotsPerAction(WeaponType::DesertEagle, constants::kRoundDuration) == 8);
  CHECK(MaxShotsPerAction(WeaponType::AssaultRifle, constants::kRoundDuration) == 30);
  CHECK(MaxShotsPerAction(WeaponType::SniperRifle, constants::kRoundDuration) == 5);
  // A shorter window makes the fire interval the binding cap instead.
  CHECK(MaxShotsPerAction(WeaponType::AssaultRifle, 1.0f) == 6);
  CHECK(MaxShotsPerAction(WeaponType::DesertEagle, 1.0f) == 2);
  // Never below 1: an action always gets its one shot.
  CHECK(MaxShotsPerAction(WeaponType::SniperRifle, 0.25f) == 1);
}

void TestPlannedShotCountClampsToWeaponCap() {
  GameLogic game(LegacyScene());
  game.FindUnit(1)->weapon = WeaponType::DesertEagle;  // Cap 8.
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  CHECK(game.MaxShotsForSelected() == 8);
  CHECK(game.PlannedShotCount() == 1);  // Default burst of 1 keeps old behavior.
  game.SetPlannedShotCount(99, Team::Blue);  // Over-cap clamps to the magazine.
  CHECK(game.PlannedShotCount() == 8);
  game.SetPlannedShotCount(0, Team::Blue);  // Never 0: the minimum is one shot.
  CHECK(game.PlannedShotCount() == 1);
  game.SetPlannedShotCount(5, Team::Red);  // Only the shooter's own side sets it.
  CHECK(game.PlannedShotCount() == 1);
  game.SetPlannedShotCount(5, Team::Blue);
  game.ClickUnit(4, Team::Blue);  // Lock on: the plan carries the level.
  CHECK(game.FindUnit(1)->plan.shots == 5);
  // The next aim starts back at the 1-shot default.
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  CHECK(game.PlannedShotCount() == 1);
}

// A locked-target burst fires every requested shot, paced at the weapon's
// interval across the round window (issue #140): the round keeps executing
// until the last scheduled shot, rolls run per shot while the target
// stands, and a kill stops the rolling but not the trigger -- the rest of
// the magazine still fires into the body.
// True when no two tracers share both endpoints.
bool AllTracersDistinct(const std::vector<Tracer>& tracers) {
  for (size_t i = 0; i < tracers.size(); ++i) {
    for (size_t j = i + 1; j < tracers.size(); ++j) {
      if (glm::length(tracers[i].to - tracers[j].to) < 1e-3f) return false;
    }
  }
  return true;
}

void TestLockedBurstFiresAllShotsOverTime() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  int rolls = 0;
  const float sequence[] = {0.9f, 0.9f, 0.0f, 0.0f};
  game.SetShotRollSource([&rolls, &sequence] { return sequence[rolls++ % 4]; });
  game.FindUnit(1)->weapon = WeaponType::SniperRifle;  // 1 s bolt interval.
  game.ClickUnit(1, Team::Blue);  // Open middle lane: blue1 bursts 4 at red4.
  game.ChooseShoot();
  game.SetPlannedShotCount(4, Team::Blue);
  game.ClickUnit(4, Team::Blue);
  for (int id : {0, 2}) {
    game.ClickUnit(id, Team::Blue);
    game.ChoosePass();
  }
  for (int id : {3, 4, 5}) {
    game.ClickUnit(id, Team::Red);
    game.ChoosePass();
  }
  game.CommitRound();
  // Only shot 0 has fired at commit; the sniper's 1 s bolt interval paces
  // the rest, so the round is still executing with one roll consumed.
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(rolls == 1);
  game.Update(0.5f);  // Shot 1 is scheduled at t=1.0: not due yet.
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(rolls == 1);
  game.Update(10.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.RoundNumber() == 2);
  CHECK(!game.FindUnit(4)->alive);
  // Two misses, then the 3rd shot kills; the 4th still fires (the mag
  // level is honored) but has nothing left to roll against.
  CHECK(rolls == 3);
  // One tracer per bullet, every one a different line; the first three
  // (two scattered misses + the kill) came out one per second, the 4th
  // fired into the body.
  CHECK(game.Tracers().size() == 4);
  CHECK(AllTracersDistinct(game.Tracers()));
}

// Free-aim bursts (point-target shots): every bullet flies its own scattered
// line from the muzzle (issue #140) and only bullets whose line crosses the
// figure roll; the downed figure is skipped by later bullets.
void TestFreeAimBurstHitsPointTarget() {
  GameLogic game(
      AimScene({{Team::Blue, glm::vec3(0.0f)}, {Team::Red, glm::vec3(10.0f, 0.0f, 0.0f)}}));
  int rolls = 0;
  game.SetShotRollSource([&rolls] {
    ++rolls;
    return 0.0f;  // Every roll hits.
  });
  game.FindUnit(0)->weapon = WeaponType::DesertEagle;
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  game.SetPlannedShotCount(8, Team::Blue);
  game.PlaceAimPoint(glm::vec3(10.0f, 0.9f, 0.0f), Team::Blue);
  game.ConfirmAim(Team::Blue);
  CHECK(game.FindUnit(0)->plan.shots == 8);
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  game.Update(10.0f);
  CHECK(!game.FindUnit(1)->alive);
  // The figure only rolls until it drops: at most the bullets up to and
  // including the kill, never all 8.
  CHECK(rolls >= 1 && rolls < 8);
  // Every one of the 8 bullets left its own tracer, no two the same line,
  // all from the muzzle.
  CHECK(game.Tracers().size() == 8);
  CHECK(AllTracersDistinct(game.Tracers()));
  for (const Tracer& t : game.Tracers()) {
    CHECK(glm::length(t.from - game.Tracers().front().from) < 1e-4f);
  }
}

// A full assault-rifle magazine dumped at a locked target (issue #140):
// 30 bullets, 30 distinct tracer lines, each fired 0.16 s after the last --
// the tracer ages in the snapshot show them spread over the round, not
// piled into one tick.
void TestFullMagDumpLeavesThirtyTracers() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.SetShotRollSource([] { return 0.99f; });  // Everything misses.
  game.FindUnit(1)->weapon = WeaponType::AssaultRifle;
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.SetPlannedShotCount(30, Team::Blue);
  game.ClickUnit(4, Team::Blue);
  for (int id : {0, 2}) {
    game.ClickUnit(id, Team::Blue);
    game.ChoosePass();
  }
  for (int id : {3, 4, 5}) {
    game.ClickUnit(id, Team::Red);
    game.ChoosePass();
  }
  game.CommitRound();
  // Stepped at the live frame rate: shots appear one at a time.
  size_t previous = game.Tracers().size();
  int steps = 0;
  while (game.Mode() == InputMode::Executing && steps++ < 1000) {
    game.Update(1.0f / 60.0f);
    CHECK(game.Tracers().size() >= previous);
    CHECK(game.Tracers().size() <= previous + 1);  // Never two bullets in one frame.
    previous = game.Tracers().size();
  }
  CHECK(game.Tracers().size() == 30);
  CHECK(AllTracersDistinct(game.Tracers()));
  // Spread across the 4.64 s the magazine takes (30 shots at 0.16 s).
  CHECK(steps > 4.5f * 60.0f && steps < 5.2f * 60.0f);
}

void TestLockOnStagesUntilFireAndKeepsShotCount() {
  GameLogic game(LegacyScene());
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  // Clicking an enemy figure stages the lock; the mode (and bar) stay up.
  game.ClickAimRay(glm::vec3(8.0f, 20.0f, 0.0f), glm::vec3(0.0f, -1.0f, 0.0f), Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingShootTarget);
  CHECK(game.GetLockPreview() == std::optional<int>(4));
  CHECK(game.FindUnit(1)->plan.type != PlannedActionType::Shoot);
  game.SetPlannedShotCount(7, Team::Blue);
  game.ConfirmAim(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(!game.GetLockPreview().has_value());
  CHECK(game.FindUnit(1)->plan.shootTargetId == 4);
  CHECK(game.FindUnit(1)->plan.shots == 7);

  // Placing a surface aim point replaces a staged lock.
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.ClickAimRay(glm::vec3(8.0f, 20.0f, 0.0f), glm::vec3(0.0f, -1.0f, 0.0f), Team::Blue);
  game.ClickAimRay(glm::vec3(0.0f, 20.0f, 0.0f), glm::vec3(0.0f, -1.0f, 0.0f), Team::Blue);
  CHECK(!game.GetLockPreview().has_value());
  CHECK(game.GetAimPreview().has_value());
}

void TestBulletsFlyToMapEdgeNotWeaponRange() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.99f; });
  game.FindUnit(1)->weapon = WeaponType::SniperRifle;
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(8.0f, 0.0f, 0.0f), Team::Blue);
  game.ConfirmAim(Team::Blue);
  for (int id : {0, 2}) {
    game.ClickUnit(id, Team::Blue);
    game.ChoosePass();
  }
  for (int id : {3, 4, 5}) {
    game.ClickUnit(id, Team::Red);
    game.ChoosePass();
  }
  game.CommitRound();
  for (int i = 0; i < 1000 && game.Mode() == InputMode::Executing; ++i) game.Update(1.0f / 60.0f);
  CHECK(!game.Tracers().empty());
  const float half = game.GetScene().mapHalfExtent;
  for (const Tracer& t : game.Tracers()) {
    CHECK(std::fabs(t.to.x) <= half + 1e-3f && std::fabs(t.to.z) <= half + 1e-3f);
  }
}

// Shots that land on a figure still falling hit it like a live one: they are
// recorded as shoves on the fall (a settled/frozen body is not re-hit).
void TestSecondHitOnFallingBodyIsRecorded() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });
  Unit* shooter = game.FindUnit(1);
  Unit* target = game.FindUnit(4);
  const glm::vec3 toTarget = target->position - shooter->position;
  shooter->facingYaw = std::atan2(toTarget.z, toTarget.x);
  CHECK(game.ResolveShot(*shooter, *target));
  CHECK(target->knockdownImpacts.empty());
  const glm::vec3 firstAxis = target->knockdownAxis;
  target->knockdownElapsed = 0.2f;
  CHECK(game.ResolveShot(*shooter, *target));
  CHECK(target->knockdownImpacts.size() == 1);
  CHECK(target->knockdownImpacts[0].at == 0.2f);
  CHECK(target->knockdownAxis == firstAxis);  // The original fall is kept.
  // Snapshots carry the shoves.
  GameSnapshot snap = game.ExportState();
  GameSnapshot round;
  CHECK(DeserializeSnapshot(SerializeSnapshot(snap), &round));
  bool found = false;
  for (const auto& u : round.units) {
    if (u.id == target->id) found = u.knockdownImpacts.size() == 1;
  }
  CHECK(found);
}

void TestKnockdownFreezesCoverPose() {
  GameLogic game(LegacyScene());
  Unit* target = game.FindUnit(4);
  target->coverKind = 2;
  target->coverBlend = 0.85f;
  target->alive = false;
  target->knockdownElapsed = 0.0f;
  game.Update(0.2f);
  CHECK(target->coverBlend == 0.85f);
}

// Killed on a zipline: leaves the ride and remembers the drop to the ground.
void TestKnockdownOnZiplineRecordsDrop() {
  GameLogic game(LegacyScene());
  game.SetShotRollSource([] { return 0.0f; });
  Unit* shooter = game.FindUnit(1);
  Unit* target = game.FindUnit(4);
  const glm::vec3 toTarget = target->position - shooter->position;
  shooter->facingYaw = std::atan2(toTarget.z, toTarget.x);
  target->position.y = 3.0f;
  target->rideTravel = 2.0f;
  target->rideLength = 10.0f;
  CHECK(game.ResolveShot(*shooter, *target));
  CHECK(target->rideTravel < 0.0f);
  CHECK(target->knockdownDrop > 2.9f);
  CHECK(target->knockdownRideTravel == 2.0f);
  GameSnapshot round;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &round));
  bool found = false;
  for (const auto& u : round.units) {
    if (u.id == target->id) found = u.knockdownDrop > 2.9f;
  }
  CHECK(found);
  GameLogic replay(LegacyScene());
  CHECK(replay.ImportState(round));
  CHECK(replay.FindUnit(4)->rideTravel < 0.0f);
  CHECK(replay.FindUnit(4)->knockdownRideTravel == 2.0f);
}

// A collapsed figure no longer fills its standing box: shots pass above it.
void TestFallenBoundsCollapse() {
  Unit u;
  u.position = glm::vec3(0.0f, 3.0f, 0.0f);
  const float standing = u.Bounds().max.y - u.Bounds().min.y;
  u.alive = false;
  u.knockdownElapsed = 0.0f;
  u.knockdownDrop = 3.0f;
  CHECK(std::abs((u.Bounds().max.y - u.Bounds().min.y) - standing) < 1e-4f);
  u.knockdownElapsed = 1.0f;
  CHECK(u.Bounds().max.y < 0.5f);  // Lying on the ground, not on the cable.
  CHECK(u.Bounds().min.y < 0.01f);
}

// A fall cut short by the end of a round freezes through planning and
// resumes (from the same elapsed time) when the next round executes.
void TestKnockdownFreezesBetweenRounds() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  Unit* downed = game.FindUnit(5);
  downed->alive = false;
  downed->knockdownElapsed = 0.3f;
  CHECK(!game.HasActiveKnockdown());  // Planning: frozen.
  game.Update(1.0f);
  CHECK(downed->knockdownElapsed == 0.3f);

  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(game.FindUnit(0)->position + glm::vec3(4.0f, 0.0f, 0.0f), Team::Blue);
  game.FinishMovePlan();
  for (int id : {1, 2, 3, 4}) {
    game.ClickUnit(id, id < 3 ? Team::Blue : Team::Red);
    game.ChoosePass();
  }
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(game.HasActiveKnockdown());
  game.Update(0.25f);
  CHECK(std::fabs(downed->knockdownElapsed - 0.55f) < 1e-5f);  // Resumed.
  game.Update(1.0e6f);
  CHECK(game.Mode() != InputMode::Executing);
  const float frozenAt = downed->knockdownElapsed;
  game.Update(2.0f);
  CHECK(downed->knockdownElapsed == frozenAt);
}

void TestBurstPlanSurvivesSnapshotAndClampsOnImport() {
  GameLogic game(LegacyScene());
  game.ClickUnit(1, Team::Blue);
  game.ChooseShoot();
  game.SetPlannedShotCount(12, Team::Blue);  // LegacyScene units carry ARs (cap 30).
  game.ClickUnit(4, Team::Blue);
  CHECK(game.FindUnit(1)->plan.shots == 12);

  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &decoded));
  bool checked = false;
  for (const auto& u : decoded.units) {
    if (u.id != 1) continue;
    checked = true;
    CHECK(u.planShots == 12);
  }
  CHECK(checked);

  GameLogic follower(LegacyScene());
  CHECK(follower.ImportState(decoded));
  CHECK(follower.FindUnit(1)->plan.shots == 12);

  GameLogic peer(LegacyScene());
  CHECK(peer.ImportTeamPlans(decoded, Team::Blue));
  CHECK(peer.FindUnit(1)->plan.shots == 12);

  // A peer can't ship a plan past the weapon's cap: import re-clamps.
  for (auto& u : decoded.units) {
    if (u.id == 1) u.planShots = 200;
  }
  GameLogic clamped(LegacyScene());
  CHECK(clamped.ImportState(decoded));
  CHECK(clamped.FindUnit(1)->plan.shots == 30);
}

// Issue #288: a start on a ramp must also reach ground beyond the ramp foot.
void TestReachFieldFromRampIncludesGroundBeyondFoot() {
  tactics::WalkSurface ramp;
  ramp.vertices = {{0.0f, 0.0f, -1.0f}, {0.0f, 0.0f, 1.0f}, {4.0f, 0.5f, 1.0f}, {4.0f, 0.5f, -1.0f}};
  ramp.connectsToGround = true;
  std::vector<tactics::WalkSurface> surfaces{ramp};
  tactics::NavMesh nav;
  nav.Build(std::vector<tactics::Obstacle>{}, 30.0f, 0.4f, nullptr, &surfaces);
  const glm::vec3 start(3.0f, 0.375f, 0.0f);
  const tactics::ReachField f = nav.ComputeReachField(start, 10.0f);
  const auto reached = [&](float x, float z) {
    const int ix = static_cast<int>(std::lround((x - f.minX) / f.step));
    const int iz = static_cast<int>(std::lround((z - f.minZ) / f.step));
    return f.Reached(ix, iz);
  };
  CHECK(reached(1.0f, 0.0f));    // On the ramp.
  CHECK(reached(-3.0f, 0.0f));   // Ground beyond the foot, within budget.
  CHECK(reached(-3.0f, 3.0f));
  CHECK(!reached(-9.0f, 0.0f));  // Past the budget.
}

// Issue #292 follow-up: where the reach covers stacked walk layers (a deck
// over usable ground), the field keeps every layer -- the grid holds one
// sample per node and the rest land in `stacked` -- so clicking either layer
// works (CoversPoint) and SplitReachSheets can hand the renderer one
// single-valued sheet per layer.
void TestReachFieldStackedLayersAndSheets() {
  // Deck at y = 3 over open ground, reached over a ramp at its -x edge.
  tactics::WalkSurface deck;
  deck.vertices = {{0.0f, 3.0f, -3.0f}, {6.0f, 3.0f, -3.0f}, {6.0f, 3.0f, 3.0f},
                   {0.0f, 3.0f, 3.0f}};
  deck.neighbors = {1};
  tactics::WalkSurface ramp;
  ramp.vertices = {{-6.0f, 0.0f, -1.0f}, {-6.0f, 0.0f, 1.0f}, {0.0f, 3.0f, 1.0f},
                   {0.0f, 3.0f, -1.0f}};
  ramp.neighbors = {0};
  ramp.connectsToGround = true;
  std::vector<tactics::WalkSurface> surfaces{deck, ramp};
  tactics::NavMesh nav;
  nav.Build(std::vector<tactics::Obstacle>{}, 30.0f, 0.4f, nullptr, &surfaces);
  const tactics::ReachField f = nav.ComputeReachField(glm::vec3(-8.0f, 0.0f, 0.0f), 22.0f);

  // Under the deck, both the ground and the deck itself are reachable.
  CHECK(!f.stacked.empty());
  CHECK(f.CoversPoint(glm::vec3(3.0f, 0.0f, 0.0f), 0.5f));
  CHECK(f.CoversPoint(glm::vec3(3.0f, 3.0f, 0.0f), 0.5f));
  CHECK(!f.CoversPoint(glm::vec3(3.0f, 1.5f, 0.0f), 0.5f));

  // The sheets are single-valued, keep every sample exactly once, and both
  // layers of the stacked spot appear on different sheets.
  const std::vector<tactics::ReachField> sheets = tactics::SplitReachSheets(f);
  CHECK(sheets.size() >= 2);
  size_t mainSamples = 0;
  for (int iz = 0; iz < f.nz; ++iz) {
    for (int ix = 0; ix < f.nx; ++ix) mainSamples += f.Reached(ix, iz);
  }
  size_t sheetSamples = 0;
  bool groundSheet = false, deckSheet = false;
  for (const tactics::ReachField& sheet : sheets) {
    CHECK(sheet.layerStart.size() == sheet.dist.size() + 1);
    for (int iz = 0; iz < sheet.nz; ++iz) {
      for (int ix = 0; ix < sheet.nx; ++ix) sheetSamples += sheet.Reached(ix, iz);
    }
    if (sheet.CoversPoint(glm::vec3(3.0f, 0.0f, 0.0f), 0.5f)) {
      groundSheet = true;
      // The seam-suppression data sees the deck stacked over this spot.
      const int ix = static_cast<int>(std::lround((3.0f - sheet.minX) / sheet.step));
      const int iz = static_cast<int>(std::lround((0.0f - sheet.minZ) / sheet.step));
      CHECK(sheet.LayerContinues(iz * sheet.nx + ix, 3.0f));
    }
    if (sheet.CoversPoint(glm::vec3(3.0f, 3.0f, 0.0f), 0.5f)) deckSheet = true;
  }
  CHECK(groundSheet);
  CHECK(deckSheet);
  CHECK(sheetSamples == mainSamples + f.stacked.size());

  // A flat field without stacked reach does not split at all.
  const tactics::ReachField flatField =
      nav.ComputeReachField(glm::vec3(-20.0f, 0.0f, -20.0f), 4.0f);
  CHECK(flatField.stacked.empty());
  CHECK(tactics::SplitReachSheets(flatField).empty());
}

// Benchmark: ~300 small deck/ramp surfaces (interiors-scale). Guards the
// per-Build route table and surface spatial index; the ceiling is generous
// so only an algorithmic regression trips it (the pre-cache code took ~3.3 s here).
void TestReachFieldManySurfacesPerformance() {
  using Clock = std::chrono::steady_clock;
  std::vector<tactics::WalkSurface> surfaces;
  const int kCols = 20, kRows = 15;
  for (int r = 0; r < kRows; ++r) {
    for (int c = 0; c < kCols; ++c) {
      tactics::WalkSurface s;
      const float x = -20.0f + c * 2.0f, z = -15.0f + r * 2.0f, y = 1.0f;
      s.vertices = {{x, y, z}, {x + 1.8f, y, z}, {x + 1.8f, y, z + 1.8f}, {x, y, z + 1.8f}};
      const int id = r * kCols + c;
      if (c > 0) s.neighbors.push_back(id - 1);
      if (c + 1 < kCols) s.neighbors.push_back(id + 1);
      if (r > 0) s.neighbors.push_back(id - kCols);
      if (r + 1 < kRows) s.neighbors.push_back(id + kCols);
      s.connectsToGround = (id == 0);
      surfaces.push_back(std::move(s));
    }
  }
  tactics::NavMesh nav;
  const auto buildStart = Clock::now();
  nav.Build(std::vector<tactics::Obstacle>{}, /*mapHalfExtent=*/30.0f, /*agentRadius=*/0.4f,
            nullptr, &surfaces);
  const double buildMs =
      std::chrono::duration<double, std::milli>(Clock::now() - buildStart).count();

  const auto start = Clock::now();
  const tactics::ReachField onSurface = nav.ComputeReachField(glm::vec3(-19.0f, 1.0f, -14.0f), 30.0f);
  const tactics::ReachField fromGround = nav.ComputeReachField(glm::vec3(-22.0f, 0.0f, -16.0f), 30.0f);
  const double reachMs = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
  std::printf("  navmesh bench: build %.1f ms, 2x reach field %.1f ms\n", buildMs, reachMs);

  const auto nodeAt = [](const tactics::ReachField& f, float x, float z) {
    return std::make_pair(static_cast<int>(std::lround((x - f.minX) / f.step)),
                          static_cast<int>(std::lround((z - f.minZ) / f.step)));
  };
  const auto far = nodeAt(onSurface, -19.0f + 10.0f, -14.0f + 10.0f);
  CHECK(onSurface.Reached(far.first, far.second));
  CHECK(onSurface.Dist(far.first, far.second) >= 14.0f);
  const auto deck = nodeAt(fromGround, -19.0f, -14.0f);
  CHECK(fromGround.Reached(deck.first, deck.second));
#ifdef NDEBUG
  CHECK(buildMs + reachMs < 1000.0);  // Release (CI): ~190 ms measured.
#else
  CHECK(buildMs + reachMs < 10000.0);  // Unoptimised builds are ~10x slower.
#endif
}

void TestDeadFiguresSeeThroughProbes() {
  std::vector<Unit> units(3);
  units[0].id = 0;
  units[0].team = Team::Blue;
  units[0].position = glm::vec3(-4.0f, 0.0f, 0.0f);
  units[0].facingYaw = 0.0f;
  units[1].id = 1;  // Own dead figure, in front of the viewer.
  units[1].team = Team::Blue;
  units[1].position = glm::vec3(4.0f, 0.0f, 6.0f);
  units[1].alive = false;
  units[2].id = 2;  // Enemy dead figure, in FOV.
  units[2].team = Team::Red;
  units[2].position = glm::vec3(4.0f, 0.0f, 0.0f);
  units[2].alive = false;
  const std::vector<WalkSurface> noSurfaces;
  const HeightField flat;
  const std::vector<Obstacle> wall = {
      Obstacle{AABB{glm::vec3(-0.5f, 0.0f, -1.0f), glm::vec3(0.5f, 3.0f, 1.0f)}},
  };
  const auto has = [](const std::vector<glm::vec3>& probes, const glm::vec3& eye) {
    return std::find_if(probes.begin(), probes.end(), [&](const glm::vec3& p) {
             return glm::distance(p, eye) < 1e-4f;
           }) != probes.end();
  };
  // Own dead figure is probed even though no one sees it.
  auto probes = FigureSeeThroughProbes(Team::Blue, false, true, units, wall, noSurfaces, flat);
  CHECK(has(probes, units[1].EyePosition()));
  // Enemy dead figure walled off from the squad is not in FOV: not probed under fog.
  CHECK(!has(probes, units[2].EyePosition()));
  // In FOV (a wall off the squad's sightline, e.g. on the camera side): probed.
  const std::vector<Obstacle> offLine = {
      Obstacle{AABB{glm::vec3(0.0f, 0.0f, 3.0f), glm::vec3(1.0f, 3.0f, 4.0f)}},
  };
  probes = FigureSeeThroughProbes(Team::Blue, false, true, units, offLine, noSurfaces, flat);
  CHECK(has(probes, units[2].EyePosition()));
  // Enemy dead figure outside the FOV cone: not probed.
  units[0].facingYaw = 3.14159265f;
  probes = FigureSeeThroughProbes(Team::Blue, false, true, units, {}, noSurfaces, flat);
  CHECK(!has(probes, units[2].EyePosition()));
  CHECK(has(probes, units[1].EyePosition()));
  probes = FigureSeeThroughProbes(Team::Blue, false, false, units, {}, noSurfaces, flat);
  CHECK(has(probes, units[2].EyePosition()));
  // The whole body is probed: every corner of the prism around the figure.
  const glm::vec3 at = units[0].position;
  const float hw = constants::kUnitHalfWidth;
  for (const float dx : {-hw, hw}) {
    for (const float dz : {-hw, hw}) {
      CHECK(has(probes, at + glm::vec3(dx, constants::kUnitHeight, dz)));
      CHECK(has(probes, at + glm::vec3(dx, 0.3f, dz)));
    }
  }
}

// Camera see-through: a faded enterable building keeps its interior view only
// while something (figure, path, frontier node) is inside it.
void TestBuildingsContainingPoints() {
  Scene scene;
  Building enterable;
  enterable.enterable = true;
  enterable.baseY = 0.0f;
  enterable.obstacle = 0;
  Building solid;  // Solid prism: never "entered".
  solid.obstacle = 1;
  scene.buildings = {enterable, solid};
  Obstacle roof;  // Roof slab above head height, full footprint.
  roof.building = 0;
  roof.bounds.min = glm::vec3(0.0f, 3.0f, 0.0f);
  roof.bounds.max = glm::vec3(6.0f, 3.3f, 4.0f);
  roof.footprint = {{0, 0}, {6, 0}, {6, 4}, {0, 4}};
  Obstacle block;
  block.building = 1;
  block.bounds.min = glm::vec3(10.0f, 0.0f, 0.0f);
  block.bounds.max = glm::vec3(14.0f, 6.0f, 4.0f);
  block.footprint = {{10, 0}, {14, 0}, {14, 4}, {10, 4}};
  scene.obstacles = {roof, block};

  const auto inside = [&](const glm::vec3& p) {
    return BuildingsContainingPoints(scene, {p});
  };
  CHECK(inside({3.0f, 0.3f, 2.0f})[0] == 1);   // Figure indoors.
  CHECK(inside({3.0f, 1.7f, 2.0f})[0] == 1);   // Eye height indoors.
  CHECK(inside({-1.0f, 0.3f, 2.0f})[0] == 0);  // Outside the footprint.
  CHECK(inside({3.0f, 3.4f, 2.0f})[0] == 0);   // On the roof.
  CHECK(inside({12.0f, 0.3f, 2.0f})[1] == 0);  // Solid building: not enterable.
  CHECK(BuildingsContainingPoints(scene, {}) == std::vector<char>({0, 0}));
  // Any one point is enough (a path that merely clips the building).
  CHECK(BuildingsContainingPoints(scene, {{-5.0f, 0.3f, 2.0f}, {5.5f, 0.3f, 3.5f}})[0] == 1);
}

// Flat 80x80 field for grenade-execution tests (issue #349): a Blue thrower,
// an exposed Red victim at the aim spot, a Red figure behind a chest-high+
// wall beside the blast, and a Blue teammate near it (for the friendly-fire
// flag). Everyone faces away from everyone; reactions are set passive by the
// tests so only the grenade acts.
tactics::Scene GrenadeScene() {
  tactics::Scene scene;
  scene.mapHalfExtent = 40.0f;
  // Cover wall between the blast spot (~x 19.5, z 0) and the covered figure
  // at (19.5, 3.5): spans z in [1.5, 2.1], tall enough to block the torso line.
  tactics::Obstacle wall;
  wall.bounds = tactics::AABB{glm::vec3(17.5f, 0.0f, 1.5f), glm::vec3(21.5f, 2.5f, 2.1f)};
  scene.obstacles.push_back(wall);
  auto add = [&scene](int id, tactics::Team team, glm::vec3 pos) {
    tactics::Unit u;
    u.id = id;
    u.team = team;
    u.position = pos;
    u.facingYaw = team == tactics::Team::Blue ? 3.14159265f : 0.0f;  // Both face away.
    scene.units.push_back(u);
  };
  add(0, tactics::Team::Blue, {0.0f, 0.0f, 0.0f});    // Thrower.
  add(1, tactics::Team::Red, {18.0f, 0.0f, 0.0f});    // Exposed: in the blast.
  add(2, tactics::Team::Red, {19.5f, 0.0f, 3.5f});    // Covered by the wall.
  add(3, tactics::Team::Blue, {17.0f, 0.0f, -1.0f});  // Teammate beside the blast.
  return scene;
}

void PlanPass(tactics::GameLogic& game, int unitId, tactics::Team team) {
  game.ClickUnit(unitId, team);
  game.ChoosePass();
}

void PlanThrow(tactics::GameLogic& game, int unitId, tactics::Team team, const glm::vec3& at) {
  game.ClickUnit(unitId, team);
  game.ChooseThrow();
  game.PlaceThrowPoint(at, team);
  game.ConfirmThrow(team);
}

void RunRoundToEnd(tactics::GameLogic& game) {
  for (int i = 0; game.Mode() == InputMode::Executing && i < 2000; ++i) {
    game.Update(constants::kSimStepSeconds);
  }
  CHECK(game.Mode() != InputMode::Executing);
}

// Grenade execution (issue #349): committing a Throw spends a grenade and
// launches the simulated flight; the blast kills the exposed figure in
// radius, spares the one behind cover, and spares teammates when friendly
// fire is off. The snapshot carries in-flight grenades and explosions.
void TestGrenadeBlastKillsCoverAndSupply() {
  GameLogic game(GrenadeScene());
  MakePassive(game);
  game.SetFriendlyFireEnabled(false);

  const glm::vec3 aim(18.0f, 0.0f, 0.0f);
  PlanThrow(game, 0, Team::Blue, aim);
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Throw);
  PlanPass(game, 3, Team::Blue);
  PlanPass(game, 1, Team::Red);
  PlanPass(game, 2, Team::Red);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(game.FindUnit(0)->grenades == constants::kStartingGrenades - 1);
  CHECK(game.Grenades().size() == 1);
  CHECK(game.Grenades()[0].thrower == 0);

  // Mid-flight: the snapshot carries the grenade and round-trips it.
  game.Update(0.5f);
  CHECK(game.Grenades().size() == 1);
  CHECK(game.Grenades()[0].position.y > 0.5f);  // Airborne.
  {
    GameSnapshot snap = game.ExportState();
    CHECK(snap.grenades.size() == 1);
    GameSnapshot decoded;
    CHECK(DeserializeSnapshot(SerializeSnapshot(snap), &decoded));
    CHECK(decoded.grenades.size() == 1);
    CHECK(decoded.grenades[0].thrower == 0);
    CHECK(glm::distance(decoded.grenades[0].position, snap.grenades[0].position) < 1e-5f);
    // A follower mirrors it.
    GameLogic follower(GrenadeScene());
    CHECK(follower.ImportState(decoded));
    CHECK(follower.Grenades().size() == 1);
  }

  RunRoundToEnd(game);
  CHECK(game.Grenades().empty());  // Detonated within the round.
  CHECK(game.Explosions().size() == 1);
  const Explosion& blast = game.Explosions()[0];
  CHECK(blast.at == constants::kGrenadeFuseSeconds);
  CHECK(blast.radius == constants::kGrenadeBlastRadius);
  CHECK(glm::length(glm::vec2(blast.position.x - aim.x, blast.position.z - aim.z)) < 2.5f);
  CHECK(!game.FindUnit(1)->alive);  // Exposed, in radius: dead.
  CHECK(game.FindUnit(2)->alive);   // Behind the wall: the blast line is blocked.
  CHECK(game.FindUnit(3)->alive);   // Friendly fire off: teammate spared.
  CHECK(game.FindUnit(0)->alive);

  // The snapshot keeps the explosion for followers/replays and round-trips it.
  GameSnapshot snap = game.ExportState();
  CHECK(snap.explosions.size() == 1);
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(snap), &decoded));
  CHECK(decoded.explosions.size() == 1);
  CHECK(decoded.explosions[0].seed == blast.seed);
  CHECK(std::fabs(decoded.explosions[0].at - blast.at) < 1e-5f);
}

// Debug grenade (debug menu): queued while planning, it does nothing until the
// commit (the freeze), then flies the grenade physics and detonates on first
// contact with the ground / a building, far past the normal throw range.
void TestDebugGrenadeAimLandsOnTarget() {
  // Aimed from high up at a far ground point: the flight comes down within a
  // couple of units of it.
  const glm::vec3 origin(0.0f, 20.0f, 0.0f);
  const glm::vec3 target(40.0f, 0.0f, 25.0f);
  glm::vec3 dir;
  CHECK(DebugGrenadeAimDirection(origin, target, &dir));
  CHECK(std::fabs(glm::length(dir) - 1.0f) < 1e-3f);
  // Analytic check: integrate the same stepping and compare the y=0 crossing.
  glm::vec3 v = dir * constants::kDebugGrenadeSpeed;
  glm::vec3 p = origin;
  const float dt = constants::kSimStepSeconds;
  for (int i = 0; i < 2000 && p.y > 0.0f; ++i) {
    v.y -= constants::kThrowGravity * dt;
    p += v * dt;
  }
  CHECK(glm::length(glm::vec2(p.x - target.x, p.z - target.z)) < 1.5f);
  CHECK(!DebugGrenadeAimDirection(origin, origin, &dir));
  // Out of reach: still a finite upward lob toward the target.
  CHECK(DebugGrenadeAimDirection(origin, glm::vec3(5000.0f, 0.0f, 0.0f), &dir));
  CHECK(dir.y > 0.0f && dir.x > 0.0f);
}

void TestDebugGrenadeLaunchesOnCommitAndExplodesOnContact() {
  GameLogic game(GrenadeScene());
  MakePassive(game);
  CHECK(!game.DebugQueueGrenade(glm::vec3(0.0f, 5.0f, 0.0f), glm::vec3(0.0f)));
  // One into the ground far beyond kThrowRange; one flat along z=1.8 into the wall face (x = 17.5).
  CHECK(game.DebugQueueGrenade(glm::vec3(-35.0f, 4.0f, -30.0f), glm::vec3(0.0f, -1.0f, 0.0f)));
  CHECK(game.DebugQueueGrenade(glm::vec3(0.0f, 2.0f, 1.8f), glm::vec3(1.0f, 0.0f, 0.0f)));
  CHECK(game.DebugQueuedGrenades() == 2);

  // Planning: frozen -- nothing in flight, nothing exploded, however long we wait.
  game.Update(1.0f);
  CHECK(game.Grenades().empty());
  CHECK(game.Explosions().empty());

  PlanPass(game, 0, Team::Blue);
  PlanPass(game, 3, Team::Blue);
  PlanPass(game, 1, Team::Red);
  PlanPass(game, 2, Team::Red);
  game.CommitRound();
  CHECK(game.DebugQueuedGrenades() == 0);
  CHECK(game.Grenades().size() == 2);
  for (const auto& g : game.Grenades()) CHECK(g.thrower < 0);
  RunRoundToEnd(game);
  CHECK(game.Grenades().empty());
  CHECK(game.Explosions().size() == 2);
  for (const Explosion& e : game.Explosions()) {
    CHECK(e.at > 0.0f && e.at < constants::kRoundDuration);
  }
  bool ground = false, wall = false;
  for (const Explosion& e : game.Explosions()) {
    if (std::fabs(e.position.x + 35.0f) < 0.5f && e.position.y < 0.5f) ground = true;
    if (std::fabs(e.position.x - 17.5f) < 0.5f) wall = true;
  }
  CHECK(ground);
  CHECK(wall);
}

// With friendly fire on (the default), the same blast kills the teammate too.
void TestGrenadeBlastFriendlyFire() {
  GameLogic game(GrenadeScene());
  MakePassive(game);
  PlanThrow(game, 0, Team::Blue, {18.0f, 0.0f, 0.0f});
  PlanPass(game, 3, Team::Blue);
  PlanPass(game, 1, Team::Red);
  PlanPass(game, 2, Team::Red);
  game.CommitRound();
  RunRoundToEnd(game);
  CHECK(!game.FindUnit(1)->alive);
  CHECK(!game.FindUnit(3)->alive);  // Friendly fire on: the nearby teammate dies.
  CHECK(game.FindUnit(2)->alive);
}

// SimulateThrow is deterministic and bounces off walls: aimed into the far
// side of a tall wall, the grenade rebounds and detonates on the thrower's
// side of it.
void TestGrenadeFlightBouncesOffWalls() {
  tactics::Scene scene;
  scene.mapHalfExtent = 40.0f;
  tactics::Obstacle wall;  // Far taller than any arc apex: the flight must hit its face.
  wall.bounds = tactics::AABB{glm::vec3(8.0f, 0.0f, -3.0f), glm::vec3(9.0f, 10.0f, 3.0f)};
  scene.obstacles.push_back(wall);
  tactics::Unit thrower;
  thrower.id = 0;
  thrower.position = glm::vec3(0.0f);
  scene.units.push_back(thrower);

  const glm::vec3 blocked(12.0f, 0.0f, 0.0f);  // Behind the wall.
  const ThrowPreview a = SimulateThrow(scene.units[0], blocked, scene.obstacles,
                                       scene.walkSurfaces, scene.ground);
  const ThrowPreview b = SimulateThrow(scene.units[0], blocked, scene.obstacles,
                                       scene.walkSurfaces, scene.ground);
  CHECK(a.arc == b.arc && a.landing == b.landing);  // Pure function of its inputs.
  CHECK(!a.bounces.empty());
  bool hitWallFace = false;
  for (const glm::vec3& p : a.bounces) {
    hitWallFace |= std::fabs(p.x - 8.0f) < 0.1f && p.y > 0.5f;
  }
  CHECK(hitWallFace);
  // The wall turned it back: it settles on the thrower's side.
  CHECK(a.landing.x < 8.0f);
  for (const glm::vec3& p : a.arc) {
    CHECK(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z));
    CHECK(std::fabs(p.x) < 40.0f && std::fabs(p.z) < 40.0f);
  }
}

// Issue #513 repro: a throw chained after a long move. Before the fix the
// throw slot refused every point once the move left < fuse seconds of the
// round (CanPlanThrowAt's start + fuse <= 5 s gate): no preview, nothing
// placeable. Now the preview is there (releaseAt = when the move ends), the
// plan is accepted, the grenade flies from the move's end, is still in the
// air at the 5 s mark, hangs there through planning (snapshots/followers
// see it), and goes off early in the next round, killing the exposed figure.
void TestChainedThrowAfterMoveBlastsNextTurn() {
  GameLogic game(GrenadeScene());
  MakePassive(game);
  game.SetFriendlyFireEnabled(false);
  const glm::vec3 moveTo(0.0f, 0.0f, -14.0f);  // 14 units at run speed 4: 3.5 s.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(moveTo, Team::Blue);
  game.FinishMovePlan();
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Move);
  const float moveSeconds = ChainSeconds(*game.FindUnit(0));
  CHECK(moveSeconds > constants::kRoundDuration - constants::kGrenadeFuseSeconds + 0.2f);

  game.ClickUnit(0, Team::Blue);
  game.ChooseThen();
  game.ChooseThrow();
  CHECK(game.Mode() == InputMode::AwaitingThrowTarget);
  const glm::vec3 aim(18.0f, 0.0f, 0.0f);
  const auto preview = game.PreviewThrow(aim);
  CHECK(preview.has_value());
  if (!preview) return;
  CHECK(std::fabs(preview->releaseAt - moveSeconds) < 1e-3f);
  CHECK(preview->releaseAt + preview->fuse > constants::kRoundDuration);  // Blasts next turn.
  CHECK(glm::distance(glm::vec2(preview->arc.front().x, preview->arc.front().z),
                      glm::vec2(moveTo.x, moveTo.z)) < 0.05f);  // From the move's end.
  game.PlaceThrowPoint(aim, Team::Blue);
  CHECK(game.GetAimPreview().has_value());
  game.ConfirmThrow(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const Unit& thrower = *game.FindUnit(0);
  CHECK(thrower.plan.type == PlannedActionType::Throw);
  CHECK(thrower.planPrefix.size() == 1);
  const std::vector<ThrowPreview> planned = game.PlannedThrowsFor(thrower);
  CHECK(planned.size() == 1);
  CHECK(!planned.empty() && std::fabs(planned[0].releaseAt - moveSeconds) < 1e-3f);
  CHECK(!planned.empty() && planned[0].landing == preview->landing);

  PlanPass(game, 3, Team::Blue);
  PlanPass(game, 1, Team::Red);
  PlanPass(game, 2, Team::Red);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  RunRoundToEnd(game);
  CHECK(game.FindUnit(0)->grenades == constants::kStartingGrenades - 1);  // Thrown.
  CHECK(game.Explosions().empty());
  CHECK(game.Grenades().size() == 1);  // Frozen in flight at the mark.
  CHECK(game.FindUnit(1)->alive);
  const glm::vec3 frozen = game.Grenades().empty() ? glm::vec3(0.0f) : game.Grenades()[0].position;
  CHECK(glm::distance(frozen, ThrowPositionAt(*preview, constants::kRoundDuration - moveSeconds)) <
        0.05f);
  {
    // The planning-phase snapshot carries it: a follower shows it hanging there.
    GameSnapshot decoded;
    CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &decoded));
    GameLogic follower(GrenadeScene());
    CHECK(follower.ImportState(decoded));
    CHECK(follower.Grenades().size() == 1);
  }
  game.Update(0.5f);  // Planning: the round clock is stopped, so is the grenade.
  CHECK(game.Grenades().size() == 1 && game.Grenades()[0].position == frozen);

  for (int id : {0, 3}) PlanPass(game, id, Team::Blue);
  for (int id : {1, 2}) PlanPass(game, id, Team::Red);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.Grenades().size() == 1 && glm::distance(game.Grenades()[0].position, frozen) < 1e-3f);
  RunRoundToEnd(game);
  CHECK(game.Grenades().empty());
  CHECK(game.Explosions().size() == 1);
  if (!game.Explosions().empty()) {
    const Explosion& blast = game.Explosions()[0];
    CHECK(std::fabs(blast.at - (moveSeconds + constants::kGrenadeFuseSeconds -
                                constants::kRoundDuration)) < 0.02f);
    CHECK(glm::distance(blast.position, preview->landing) < 1e-3f);
  }
  CHECK(!game.FindUnit(1)->alive);  // Exposed in the radius.
  CHECK(game.FindUnit(2)->alive);   // Behind the wall.
  CHECK(game.FindUnit(0)->grenades == constants::kStartingGrenades - 1);  // Spent once.
}

// Airburst (issue #513): the aim's fuse slides the blast point back along
// the arc. It is normalized (whole 30 Hz steps, min kMinThrowFuseSeconds,
// the full fuse = 0), team-gated, folded into the plan on confirm, survives
// the snapshot (and its legacy form), and the grenade goes off mid-air at it.
void TestThrowAirburstFuse() {
  CHECK(NormalizeThrowFuse(0.0f) == 0.0f);
  CHECK(NormalizeThrowFuse(-1.0f) == 0.0f);
  CHECK(NormalizeThrowFuse(std::nanf("")) == 0.0f);
  CHECK(NormalizeThrowFuse(constants::kGrenadeFuseSeconds) == 0.0f);
  CHECK(NormalizeThrowFuse(9.0f) == 0.0f);
  CHECK(std::fabs(NormalizeThrowFuse(0.01f) - 9.0f * constants::kSimStepSeconds) < 1e-5f);
  CHECK(std::fabs(NormalizeThrowFuse(1.01f) - 30.0f * constants::kSimStepSeconds) < 1e-5f);

  GameLogic game(GrenadeScene());
  MakePassive(game);
  game.SetFriendlyFireEnabled(false);
  const glm::vec3 aim(18.0f, 0.0f, 0.0f);
  game.SetThrowFuse(1.0f, Team::Blue);  // Not aiming: ignored.
  game.ClickUnit(0, Team::Blue);
  game.ChooseThrow();
  CHECK(game.ThrowAimFuse() == constants::kGrenadeFuseSeconds);
  const ThrowPreview full = *game.PreviewThrow(aim);
  game.SetThrowFuse(1.0f, Team::Red);  // Wrong team: ignored.
  CHECK(game.ThrowAimFuse() == constants::kGrenadeFuseSeconds);
  game.SetThrowFuse(1.0f, Team::Blue);
  CHECK(std::fabs(game.ThrowAimFuse() - 1.0f) < 1e-5f);
  const auto burst = game.PreviewThrow(aim);
  CHECK(burst.has_value());
  if (!burst) return;
  CHECK(std::fabs(burst->fuse - 1.0f) < 1e-5f);
  CHECK(burst->arc.size() == 31);
  // The same flight, cut short: the blast point sits on the full arc, in the air.
  CHECK(glm::distance(burst->landing, full.arc[30]) < 1e-5f);
  CHECK(burst->landing.y > 0.5f);
  game.SetThrowFuse(100.0f, Team::Blue);
  CHECK(game.ThrowAimFuse() == constants::kGrenadeFuseSeconds);
  game.SetThrowFuse(1.0f, Team::Blue);
  game.PlaceThrowPoint(aim, Team::Blue);
  game.ConfirmThrow(Team::Blue);
  CHECK(std::fabs(game.FindUnit(0)->plan.throwFuse - 1.0f) < 1e-5f);
  // The next aim starts from the full fuse again.
  game.ClickUnit(3, Team::Blue);
  game.ChooseThrow();
  CHECK(game.ThrowAimFuse() == constants::kGrenadeFuseSeconds);
  game.CancelAction();
  game.CancelAction();

  // Snapshot: an optional tagged trailer; peers get the fuse (normalized).
  const std::string text = SerializeSnapshot(game.ExportState());
  CHECK(text.find(" fuse ") != std::string::npos);
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(text, &decoded));
  GameLogic peer(GrenadeScene());
  CHECK(peer.ImportTeamPlans(decoded, Team::Blue));
  CHECK(std::fabs(peer.FindUnit(0)->plan.throwFuse - 1.0f) < 1e-5f);
  // Chained/carried throws carry it in their action lists ("F" lists).
  {
    std::vector<PlannedAction> list(2);
    list[0].type = PlannedActionType::Move;
    list[1].type = PlannedActionType::Throw;
    list[1].hasAimPoint = true;
    list[1].throwFuse = 0.5f;
    std::ostringstream out;
    WriteActionList(out, list);
    CHECK(out.str().find(" F2 ") == 0);
    std::istringstream in(out.str());
    std::vector<PlannedAction> back;
    CHECK(ReadActionList(in, &back) && back.size() == 2 && back[1].throwFuse == 0.5f &&
          back[0].throwFuse == 0.0f);
    list[1].throwFuse = 0.0f;
    std::ostringstream legacy;
    WriteActionList(legacy, list);
    CHECK(legacy.str().find(" 2 ") == 0);  // Historical text without a fuse.
    std::istringstream legacyIn(legacy.str());
    CHECK(ReadActionList(legacyIn, &back) && back.size() == 2 && back[1].throwFuse == 0.0f);
  }

  PlanPass(game, 3, Team::Blue);
  PlanPass(game, 1, Team::Red);
  PlanPass(game, 2, Team::Red);
  game.CommitRound();
  RunRoundToEnd(game);
  CHECK(game.Explosions().size() == 1);
  if (!game.Explosions().empty()) {
    CHECK(std::fabs(game.Explosions()[0].at - 1.0f) < 1e-4f);
    CHECK(glm::distance(game.Explosions()[0].position, burst->landing) < 1e-4f);
    CHECK(game.Explosions()[0].position.y > 0.5f);  // Mid-air.
  }
  CHECK(!game.FindUnit(1)->alive);
}

// Out-of-range clamp (issue #513): the aim locks to kThrowRange in the
// cursor's direction, on the topmost surface there (a rooftop), and the real
// arc ends wherever it goes from there (short, off a wall in the way). A ray
// into the sky still resolves to a direction, so the preview never vanishes.
void TestThrowClampAgainstBuildings() {
  tactics::Scene scene;
  scene.mapHalfExtent = 60.0f;
  tactics::Obstacle building;  // Across the 25 m mark east of the thrower: 6 m roof.
  building.bounds = tactics::AABB{glm::vec3(22.0f, 0.0f, -4.0f), glm::vec3(30.0f, 6.0f, 4.0f)};
  scene.obstacles.push_back(building);
  tactics::Obstacle wall;  // North: a tall wall well short of the range.
  wall.bounds = tactics::AABB{glm::vec3(-6.0f, 0.0f, 10.0f), glm::vec3(6.0f, 12.0f, 10.6f)};
  scene.obstacles.push_back(wall);
  tactics::Unit u;
  u.id = 0;
  u.team = Team::Blue;
  scene.units.push_back(u);
  u.id = 1;
  u.team = Team::Red;
  u.position = glm::vec3(-40.0f, 0.0f, -40.0f);
  scene.units.push_back(u);
  GameLogic game(scene);
  const Unit& thrower = *game.FindUnit(0);

  // Within range: unchanged.
  const glm::vec3 near(10.0f, 0.0f, 0.0f);
  CHECK(game.ClampThrowPoint(thrower, near) == near);
  // Past it toward the building: the rooftop at 25 m.
  const glm::vec3 roof = game.ClampThrowPoint(thrower, glm::vec3(60.0f, 0.0f, 0.0f));
  CHECK(std::fabs(ThrowDistance(thrower, roof) - constants::kThrowRange) < 0.01f);
  CHECK(std::fabs(roof.y - 6.0f) < 0.01f);
  CHECK(std::fabs(roof.z) < 1e-4f);
  CHECK(CanThrowAt(thrower, roof));

  game.ClickUnit(0, Team::Blue);
  game.ChooseThrow();
  const auto onRoof = game.PreviewThrow(glm::vec3(60.0f, 0.0f, 0.0f));
  CHECK(onRoof.has_value());
  if (onRoof) {
    CHECK(onRoof->landing.y > 5.5f);  // Comes to rest up there.
    CHECK(onRoof->landing.x > 22.0f);
  }
  // Past it to the north, through the wall: the aim sits on the ground at
  // 25 m, but the real arc ends against the wall's near side.
  const glm::vec3 north = game.ClampThrowPoint(thrower, glm::vec3(0.0f, 0.0f, 80.0f));
  CHECK(std::fabs(north.z - constants::kThrowRange) < 0.01f && std::fabs(north.y) < 0.01f);
  const auto blocked = game.PreviewThrow(glm::vec3(0.0f, 0.0f, 80.0f));
  CHECK(blocked.has_value());
  if (blocked) {
    CHECK(blocked->landing.z < 10.0f);
    CHECK(!blocked->bounces.empty());
  }
  // Placing past the range stores the clamped point.
  game.PlaceThrowPoint(glm::vec3(60.0f, 0.0f, 0.0f), Team::Blue);
  CHECK(game.GetAimPreview().has_value() && game.GetAimPreview()->point == roof);
  // A ray into the sky (no surface) still follows the cursor's direction.
  const auto sky = game.ResolveThrowRay(glm::vec3(0.0f, 20.0f, -10.0f),
                                        glm::vec3(1.0f, 0.3f, 0.0f));
  CHECK(sky.has_value());
  if (sky) {
    const glm::vec3 clamped = game.ClampThrowPoint(thrower, *sky);
    CHECK(clamped.x > 24.0f && std::fabs(clamped.z) < 1.0f);
    CHECK(game.PreviewThrow(*sky).has_value());
  }
  game.ClickThrowRay(glm::vec3(0.0f, 20.0f, -10.0f), glm::vec3(1.0f, 0.3f, 0.0f), Team::Blue);
  CHECK(game.GetAimPreview().has_value() && game.GetAimPreview()->point.x > 24.0f);
}

// Throw planning (grenades): range + supply gates, arc shape, cancel, and the
// snapshot round trip (including a peer-shipped out-of-range throw).
void TestThrowPlanningRangeSupplyAndPreview() {
  GameLogic game(LegacyScene());
  const Unit* thrower = game.FindUnit(1);
  const glm::vec3 near = thrower->position + glm::vec3(10.0f, 0.0f, 0.0f);
  const glm::vec3 far = thrower->position + glm::vec3(constants::kThrowRange + 1.0f, 0.0f, 0.0f);

  game.ClickUnit(1, Team::Blue);
  game.ChooseThrow();
  CHECK(game.Mode() == InputMode::AwaitingThrowTarget);

  // Wrong team: ignored. Confirm with nothing: no-op.
  game.ConfirmThrow(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingThrowTarget);
  game.PlaceThrowPoint(near, Team::Red);
  CHECK(!game.GetAimPreview().has_value());
  // Out of range (issue #513): clamped to the farthest reachable point that
  // way instead of being ignored -- the preview never disappears.
  game.PlaceThrowPoint(far, Team::Blue);
  CHECK(game.GetAimPreview().has_value());
  {
    const glm::vec3 p = game.GetAimPreview()->point;
    CHECK(std::fabs(ThrowDistance(*thrower, p) - constants::kThrowRange) < 0.01f);
    CHECK(std::fabs(p.z - thrower->position.z) < 1e-3f);  // Same direction.
  }
  CHECK(game.PreviewThrow(far).has_value());
  game.CancelAction();
  game.ChooseThrow();

  // Preview: the full simulated flight -- one 30 Hz sample per step from the
  // hand to the fixed fuse, rising above both ends, bouncing/settling near
  // the aim point (the detonation spot is `landing`).
  const auto preview = game.PreviewThrow(near);
  CHECK(preview.has_value());
  const int fuseSteps = static_cast<int>(
      std::lround(constants::kGrenadeFuseSeconds / constants::kSimStepSeconds));
  CHECK(static_cast<int>(preview->arc.size()) == fuseSteps + 1);
  CHECK(preview->fuse == constants::kGrenadeFuseSeconds);
  CHECK(preview->landing == preview->arc.back());
  CHECK(glm::length(glm::vec2(preview->landing.x - near.x, preview->landing.z - near.z)) < 2.5f);
  CHECK(!preview->bounces.empty());  // It hits the ground and settles.
  CHECK(preview->arc.front().y == thrower->position.y + constants::kThrowReleaseHeight);
  float apex = 0.0f;
  for (const glm::vec3& p : preview->arc) apex = std::max(apex, p.y);
  CHECK(apex > preview->arc.front().y + 0.1f);
  CHECK(preview->blastRadius == constants::kGrenadeBlastRadius);

  game.PlaceThrowPoint(near, Team::Blue);
  CHECK(game.GetAimPreview().has_value());
  game.CancelAction();  // Drops back to the menu without planning.
  CHECK(game.Mode() == InputMode::ActionMenu);
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);

  game.ChooseThrow();
  game.PlaceThrowPoint(near, Team::Blue);
  game.ConfirmThrow(Team::Blue);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  const PlannedAction& plan = game.FindUnit(1)->plan;
  CHECK(plan.type == PlannedActionType::Throw && plan.hasAimPoint && plan.aimPoint == near);

  // Snapshot round trip keeps it; a peer-shipped out-of-range throw is dropped.
  GameSnapshot snap = game.ExportState();
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(snap), &decoded));
  GameLogic peer(LegacyScene());
  CHECK(peer.ImportTeamPlans(decoded, Team::Blue));
  CHECK(peer.FindUnit(1)->plan.type == PlannedActionType::Throw);
  for (auto& u : decoded.units) {
    if (u.id == 1) u.planAimPoint = far;
  }
  CHECK(peer.ImportTeamPlans(decoded, Team::Blue));
  CHECK(peer.FindUnit(1)->plan.type == PlannedActionType::None);

  // No supply: cannot even enter throw targeting.
  GameLogic dry(LegacyScene());
  dry.FindUnit(1)->grenades = 0;
  dry.ClickUnit(1, Team::Blue);
  dry.ChooseThrow();
  CHECK(dry.Mode() == InputMode::ActionMenu);
}

// A throw click must not land on a nav-only wall: the round map's boundary
// ring is 200 high and never drawn, so a ray past the edge used to put the
// mark in mid-air on its face (PR #347 review).
void TestThrowClickIgnoresNavOnlyWalls() {
  tactics::Scene scene = GrenadeScene();
  scene.obstacles.clear();
  tactics::Obstacle invisible;
  invisible.bounds = tactics::AABB{glm::vec3(10.0f, -50.0f, -5.0f), glm::vec3(11.0f, 200.0f, 5.0f)};
  invisible.navOnly = true;
  scene.obstacles.push_back(invisible);
  GameLogic game(scene);
  game.ClickUnit(0, Team::Blue);
  game.ChooseThrow();
  CHECK(game.Mode() == InputMode::AwaitingThrowTarget);
  // Camera up and behind the thrower, looking down past the wall to (15, 0, 0).
  const glm::vec3 eye(-5.0f, 20.0f, 0.0f);
  const glm::vec3 dir = glm::vec3(15.0f, 0.0f, 0.0f) - eye;
  const auto resolved = game.ResolveThrowRay(eye, dir);
  CHECK(resolved.has_value());
  if (resolved) CHECK(std::fabs(resolved->y) < 1e-3f && std::fabs(resolved->x - 15.0f) < 1e-2f);
  game.ClickThrowRay(eye, dir, Team::Blue);
  CHECK(game.GetAimPreview().has_value());
  if (game.GetAimPreview()) CHECK(std::fabs(game.GetAimPreview()->point.y) < 1e-3f);
}

// Chest-low barrier (1.2 high, crouch cover on its -Z side) between Blue 0
// (south, z=0) and Red 1 (north, z=10, facing south). Used by the issue #292
// crouch-geometry tests below.
tactics::Scene LowBarrierDuelScene() {
  tactics::Scene scene;
  scene.mapHalfExtent = 20.0f;
  scene.obstacles.push_back(tactics::Obstacle{
      tactics::AABB{glm::vec3(-6.0f, 0.0f, 4.0f), glm::vec3(6.0f, 1.2f, 4.8f)}});
  tactics::Unit blue;
  blue.id = 0;
  blue.team = tactics::Team::Blue;
  blue.position = glm::vec3(0.0f, 0.0f, 0.0f);
  blue.facingYaw = 1.5707963f;  // Facing the barrier (+Z).
  scene.units.push_back(blue);
  tactics::Unit red;
  red.id = 1;
  red.team = tactics::Team::Red;
  red.position = glm::vec3(0.0f, 0.0f, 10.0f);
  red.facingYaw = -1.5707963f;  // Facing -Z, straight at Blue's lane.
  scene.units.push_back(red);
  return scene;
}

// Issue #292: the cover pose engages the moment the figure reaches its spot,
// mid-round -- visually (coverKind/coverBlend) and bounding-box-wise -- not
// only once the turn ends.
void TestCoverPoseEngagesOnArrivalMidRound() {
  GameLogic game(LowBarrierDuelScene());
  MakePassive(game);
  // Standing in the open lane, Blue is in Red's sight.
  CHECK(game.ComputeVisibility(Team::Red).UnitVisible(0));
  PlanMove(game, 0, glm::vec3(0.0f, 0.0f, 3.5f));
  PassRest(game);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  // The walk takes ~0.9 s and the blend ~0.3 s more; at the 2 s mark the
  // 5 s round is still executing with the pose already fully held.
  for (float t = 0.0f; t < 2.0f; t += 0.02f) game.Update(0.02f);
  CHECK(game.Mode() == InputMode::Executing);
  const Unit* blue = game.FindUnit(0);
  CHECK(glm::distance(blue->position, glm::vec3(0.0f, 0.0f, 3.5f)) < 0.05f);
  CHECK(blue->coverKind == 2);
  CHECK(blue->coverBlend > 0.99f);
  // The hit box sank with the pose...
  CHECK(blue->Bounds().max.y < constants::kCrouchedHeight + 0.01f);
  // ...so the crouched figure is tucked out of Red's sight, mid-round.
  CHECK(!game.ComputeVisibility(Team::Red).UnitVisible(0));
  RunRound(game);
  CHECK(game.FindUnit(0)->coverKind == 2);  // Pose persists into planning.
}

// Issue #292: holding the crouch protects bounding-box-wise. The same
// pinned-roll locked shot that drops a standing figure over the chest-high
// barrier cannot even be taken at the crouched one.
void TestCrouchedFigureBlocksLockedShot() {
  {
    // Control: standing at the cover spot (pose never blended in), Red's
    // line to the standing head clears the 1.2 barrier and the shot lands.
    GameLogic game(LowBarrierDuelScene());
    MakePassive(game);
    game.SetShotRollSource([] { return 0.0f; });
    Unit* blue = game.FindUnit(0);
    blue->position = glm::vec3(0.0f, 0.0f, 3.5f);
    CHECK(game.ResolveShot(*game.FindUnit(1), *blue));
    CHECK(!blue->alive);
  }
  {
    // Crouched there (pose settled over planning ticks; Red is behind
    // Blue's back so the firefight rule does not suppress it), the sight
    // probe and torso line both duck behind the barrier: no shot at all.
    GameLogic game(LowBarrierDuelScene());
    MakePassive(game);
    game.SetShotRollSource([] { return 0.0f; });
    Unit* blue = game.FindUnit(0);
    blue->position = glm::vec3(0.0f, 0.0f, 3.5f);
    blue->facingYaw = -1.5707963f;  // Back to the barrier.
    for (int i = 0; i < 100; ++i) game.Update(0.02f);
    CHECK(blue->coverKind == 2);
    CHECK(blue->coverBlend > 0.99f);
    bool fired = true;
    CHECK(!game.ResolveShot(*game.FindUnit(1), *blue, &fired));
    CHECK(!fired);
    CHECK(blue->alive);
  }
}

// Issue #292: the cover pose rides in snapshots, so a follower mirroring a
// round shows the crouch when the simulator's figure takes it (it cannot
// derive the pose itself: it never runs the round's Update ticks).
void TestSnapshotCarriesCoverPose() {
  GameLogic game(LowBarrierDuelScene());
  MakePassive(game);
  Unit* blue = game.FindUnit(0);
  blue->position = glm::vec3(0.0f, 0.0f, 3.5f);
  blue->facingYaw = -1.5707963f;
  for (int i = 0; i < 100; ++i) game.Update(0.02f);
  CHECK(blue->coverKind == 2);
  CHECK(blue->coverBlend > 0.99f);

  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  GameLogic mirror(LowBarrierDuelScene());
  CHECK(mirror.ImportState(snap));
  const Unit* mirrored = mirror.FindUnit(0);
  CHECK(mirrored->coverKind == 2);
  CHECK(mirrored->coverTileKind == 2);
  CHECK(std::fabs(mirrored->coverBlend - blue->coverBlend) < 1e-4f);
  CHECK(std::fabs(mirrored->coverYaw - blue->coverYaw) < 1e-4f);
  // The mirrored pose shrinks the mirrored silhouette the same way.
  CHECK(mirrored->Bounds().max.y < constants::kCrouchedHeight + 0.01f);
}

// Issue #291: a wall ending at x = 0 (tall, so it hides a standing figure),
// Blue tucked behind it near the corner, Red out in the lane beyond.
tactics::Scene PeekCornerScene() {
  tactics::Scene scene;
  scene.mapHalfExtent = 20.0f;
  scene.obstacles.push_back(tactics::Obstacle{
      tactics::AABB{glm::vec3(-6.0f, 0.0f, 3.6f), glm::vec3(0.0f, 2.0f, 4.4f)}});
  tactics::Unit blue;
  blue.id = 0;
  blue.team = tactics::Team::Blue;
  blue.position = glm::vec3(-0.5f, 0.0f, 3.1f);  // Tactical tile: corner at x = 0.
  blue.facingYaw = 1.5707963f;  // Facing the wall (+Z).
  scene.units.push_back(blue);
  tactics::Unit red;
  red.id = 1;
  red.team = tactics::Team::Red;
  red.position = glm::vec3(0.55f, 0.0f, 10.0f);
  red.facingYaw = -1.5707963f;
  scene.units.push_back(red);
  return scene;
}

// --- Destruction I (issue #350): debug bomb, fracture, wall/floor holes. ---

// One thin wall across the whole map between two facing figures: nothing
// gets past it except through a blast hole.
Scene BombWallScene() {
  Scene scene;
  scene.mapHalfExtent = 8.0f;
  Obstacle wall;
  wall.bounds = AABB{glm::vec3(-0.15f, 0.0f, -8.0f), glm::vec3(0.15f, 3.0f, 8.0f)};
  wall.kind = ObstacleKind::Wall;
  scene.obstacles.push_back(wall);
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(-4.0f, 0.0f, 0.0f);
  blue.facingYaw = 0.0f;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(4.0f, 0.0f, 0.0f);
  red.facingYaw = kPi;
  scene.units.push_back(red);
  return scene;
}

// Issue #291 (animation reworked in PR #371): the peek leans the eye out
// past the corner on the fixed clock schedule -- the feet never leave the
// tile -- is exposed (both ways) at the hold, and pulls back with the
// original facing by the end of the round.
void TestPeekLeansOutActsAndReturns() {
  GameLogic game(PeekCornerScene());
  MakePassive(game);
  const glm::vec3 home = game.FindUnit(0)->position;
  const float homeYaw = game.FindUnit(0)->facingYaw;
  CHECK(!game.ComputeVisibility(Team::Red).UnitVisible(0));
  CHECK(!game.ComputeVisibility(Team::Blue).UnitVisible(1));

  // Peek is only offered on the open-corner side (right of the wall is
  // closed: the wall continues to -x far past reach).
  game.ClickUnit(0, Team::Blue);
  CHECK(game.PeekOptionsForSelected().size() == 1);
  CHECK(game.PeekOptionsForSelected()[0].side == 0);  // +X is Blue's left.
  game.ChoosePeek(1);  // The closed side is refused...
  CHECK(game.Mode() == InputMode::ActionMenu);
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::None);
  game.ChoosePeek(0);  // ...the open one records the plan.
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Peek);
  CHECK(game.Mode() == InputMode::AwaitingSelection);

  // On open ground there is nothing to peek around: a no-op.
  game.ClickUnit(1, Team::Red);
  game.ChoosePeek(0);
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
  game.ChoosePass();

  game.CommitRound();
  // Past the lean-out the figure holds with its head past the corner --
  // feet still on the tile -- exposed both ways; its own sight sweeps the
  // lane (recon).
  float elapsed = 0.0f;
  while (elapsed < constants::kPeekOutSeconds + 0.3f) {
    game.Update(0.02f);
    game.UpdateSightingMemory(0.02f);
    elapsed += 0.02f;
  }
  const Unit* blue = game.FindUnit(0);
  CHECK(glm::distance(blue->position, home) < 1e-4f);  // Planted on the tile.
  CHECK(blue->peekElapsed >= 0.0f);
  // The lean carries the eye, sight and aim points past the corner (x = 0),
  // and the exposed upper body is hittable there: a ray down the lane
  // through the leaned head strikes it.
  CHECK(blue->EyePosition().x > 0.3f);
  CHECK(blue->SightPosition().x > 0.3f);
  CHECK(blue->TorsoAimPosition().x > 0.3f);
  {
    const glm::vec3 head = blue->SightPosition();
    const glm::vec3 from(head.x, head.y, 9.0f);
    float t = 0.0f;
    CHECK(RayIntersectsAABB(from, glm::vec3(0.0f, 0.0f, -1.0f), blue->PeekLeanBounds(), &t));
  }
  CHECK(game.ComputeVisibility(Team::Red).UnitVisible(0));
  CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(1));
  CHECK(!game.Sightings(Team::Blue, 1).empty());
  // The exposure window closes on schedule: lean retracted and facing
  // restored, back under the wall's cover, still inside the same round.
  while (elapsed < constants::kPeekTotalSeconds + 0.1f) {
    game.Update(0.02f);
    game.UpdateSightingMemory(0.02f);
    elapsed += 0.02f;
  }
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(glm::distance(game.FindUnit(0)->position, home) < 1e-3f);
  CHECK(std::fabs(game.FindUnit(0)->facingYaw - homeYaw) < 1e-4f);
  CHECK(game.FindUnit(0)->peekElapsed < 0.0f);
  CHECK(glm::length(game.FindUnit(0)->PeekLeanOffset()) < 1e-4f);
  CHECK(!game.ComputeVisibility(Team::Red).UnitVisible(0));
  RunRound(game);
  CHECK(game.RoundNumber() == 2);
  // Settled back into the tile's cover pose without a gap.
  CHECK(game.FindUnit(0)->coverTileKind != 0);
}

// Follow-up to #291 (PR #371): a figure hugging the corner itself -- closer
// to the open end along the wall than it stands from the face -- still gets
// the peek. The 45-degree tactical taper shapes cover *protection*, not the
// action: every position on the stretch the overlay draws tactical offers
// its corner(s).
void TestPeekOfferedRightAtTheCorner() {
  // Tucked right at the wall's open end: along-wall distance to the corner
  // (0.1) is smaller than the offset from the face (0.4), which the old
  // wedge gate refused.
  tactics::Scene scene = PeekCornerScene();
  scene.units[0].position = glm::vec3(-0.1f, 0.0f, 3.2f);
  {
    GameLogic game(scene);
    MakePassive(game);
    game.ClickUnit(0, Team::Blue);
    CHECK(game.PeekOptionsForSelected().size() == 1);
    CHECK(game.PeekOptionsForSelected()[0].side == 0);
    game.ChoosePeek(0);
    CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Peek);
  }
  // Around the corner, hugging the wall's short east face: both of that
  // face's ends are open corners within reach, so both sides peek.
  scene.units[0].position = glm::vec3(0.4f, 0.0f, 3.7f);
  {
    GameLogic game(scene);
    MakePassive(game);
    game.ClickUnit(0, Team::Blue);
    CHECK(game.PeekOptionsForSelected().size() == 2);
    CHECK(game.PeekOptionsForSelected()[0].side == 0);
    CHECK(game.PeekOptionsForSelected()[1].side == 1);
    game.ChoosePeek(1);
    CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Peek);
    CHECK(game.FindUnit(0)->plan.peekSide == 1);
  }
}

void SetTeamReactions(GameLogic& game, Team team, const Reactions& reactions) {
  for (const Unit& u : game.GetScene().units) {
    if (u.team == team) game.SetReactions(u.id, reactions);
  }
}

Reactions ShootOnSightOnly() { return Reactions{true, false, false}; }

bool TeamFired(const GameLogic& game, Team team) {
  for (const Tracer& t : game.Tracers()) {
    if (t.team == team) return true;
  }
  return false;
}

void TestGameLogicShootOnSightFiresOnFovEntryAndPersistsAcrossRounds() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.SetShotRollSource([] { return 0.0f; });  // Pin rolls to a hit.
  // A toggle is a config edit: it doesn't touch turn state, so blue1's plan
  // below is still just Pass.
  game.SetReactions(1, ShootOnSightOnly());

  const glm::vec3 destination(0.0f, 0.0f, 0.0f);
  StartRed4WalkThroughBlue1Lane(game, destination);

  int steps = 0;
  while (game.Mode() == InputMode::Executing && steps < 10000) {
    game.Update(0.02f);
    ++steps;
  }
  CHECK(steps < 10000);
  CHECK(!game.FindUnit(4)->alive);
  CHECK(glm::distance(game.FindUnit(4)->position, destination) > 1.0f);
  CHECK(game.FindUnit(4)->position.x > -9.5f + 1e-3f);
  // Standing rule: stays in force after firing.
  CHECK(game.ReactionsOf(1).shootOnSight);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.RoundNumber() == 2);
}

// Shoot on sight is a magazine-long burst at the normal odds, not one
// guaranteed shot: with every roll a miss the watcher keeps firing (several
// rolls), the walker survives and keeps walking to its destination.
void TestGameLogicShootOnSightFiresWholeMagAtNormalOdds() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  int rolls = 0;
  game.SetShotRollSource([&rolls] {
    ++rolls;
    return 0.999f;  // Always a miss.
  });
  game.SetReactions(1, ShootOnSightOnly());
  const glm::vec3 destination(0.0f, 0.0f, 0.0f);
  StartRed4WalkThroughBlue1Lane(game, destination);
  RunRound(game);
  CHECK(game.FindUnit(4)->alive);
  CHECK(glm::distance(game.FindUnit(4)->position, destination) < 1e-3f);
  CHECK(rolls > 1);
}

// Defaults (issue #492): shoot on sight off, return fire on, take cover off.
// With shoot on sight off nobody fires on an enemy merely walking into view.
void TestReactionsDefaults() {
  GameLogic game(LegacyScene());
  for (const Unit& u : game.GetScene().units) {
    const Reactions& r = game.ReactionsOf(u.id);
    CHECK(!r.shootOnSight);
    CHECK(r.returnFire);
    CHECK(!r.takeCover);
  }
  CHECK(Reactions{} == (Reactions{false, true, false}));
  game.SetReactions(1, Reactions::Passive());
  CHECK(!game.ReactionsOf(1).returnFire);
  CHECK(game.ReactionsOf(0).returnFire);  // Per figure: the teammate is untouched.
  game.Reset(LegacyScene());
  CHECK(!game.ReactionsOf(1).returnFire);  // Survives Reset.
  game.ResetReactions();
  CHECK(game.ReactionsOf(1) == Reactions{});

  // Defaults everywhere: red4 walks through blue1's view; nobody fires.
  const glm::vec3 destination(0.0f, 0.0f, 0.0f);
  StartRed4WalkThroughBlue1Lane(game, destination);
  game.Update(100.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(game.FindUnit(4)->alive);
  CHECK(glm::distance(game.FindUnit(4)->position, destination) < 1e-3f);
  CHECK(!TeamFired(game, Team::Blue));
  CHECK(!TeamFired(game, Team::Red));
}

// Regression: shoot on sight only fires on enemies. Arms red3 and walks red4
// through its FOV; the teammate must be left alone.
void TestGameLogicShootOnSightIgnoresSameTeamMover() {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.SetReactions(3, ShootOnSightOnly());
  // Blue faces red3 too and may draw its fire; keep stray rounds from
  // downing red4 so only the targeting rule is under test.
  game.SetFriendlyFireEnabled(false);

  const glm::vec3 destination(0.0f, 0.0f, 0.0f);
  StartRed4WalkThroughBlue1Lane(game, destination);
  game.Update(100.0f);
  CHECK(game.Mode() != InputMode::Executing);
  CHECK(game.FindUnit(4)->alive);
  CHECK(glm::distance(game.FindUnit(4)->position, destination) < 1e-3f);
}

// Red4 walks a straight lane toward/away from a stationary blue0. Every
// other figure is parked far away. `blueSeesLane`: blue0 faces the lane;
// `walkToward`: red4 walks toward blue0 (it sees blue0) or away (it does not).
struct LaneOutcome {
  float moverDistToDest;
  bool moverAlive;
  bool watcherAlive;
  bool blueFired;
  bool redFired;
};

LaneOutcome RunLaneWalk(const Reactions& watcher, const Reactions& mover, bool blueSeesLane,
                        bool walkToward) {
  GameLogic game(LegacyScene());
  MakePassive(game);
  game.SetShotRollSource([] { return 0.0f; });
  for (Unit& u : const_cast<std::vector<Unit>&>(game.GetScene().units)) {
    u.position = glm::vec3(u.team == Team::Blue ? -40.0f : 40.0f, 0.0f, 40.0f + u.id);
    u.facingYaw = 3.14159265f;
  }
  const float kHalfPi = 1.57079632679f;
  Unit* blue = game.FindUnit(0);
  blue->position = glm::vec3(8.0f, 0.0f, 6.0f);
  blue->facingYaw = blueSeesLane ? -kHalfPi : kHalfPi;
  Unit* red = game.FindUnit(4);
  red->position = glm::vec3(8.0f, 0.0f, walkToward ? 0.0f : 3.0f);
  red->facingYaw = walkToward ? kHalfPi : -kHalfPi;
  const glm::vec3 destination(8.0f, 0.0f, walkToward ? 3.0f : 0.0f);
  game.SetReactions(0, watcher);
  game.SetReactions(4, mover);
  PlanMove(game, 4, destination);
  PassRest(game);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  RunRound(game);
  return LaneOutcome{glm::distance(game.FindUnit(4)->position, destination),
                     game.FindUnit(4)->alive, game.FindUnit(0)->alive,
                     TeamFired(game, Team::Blue), TeamFired(game, Team::Red)};
}

// Shoot on sight fires whether or not the enemy can see me; off, nothing
// fires (return fire alone never opens a firefight).
void TestShootOnSightIgnoresWhetherEnemySeesMe() {
  for (bool toward : {false, true}) {
    LaneOutcome out = RunLaneWalk(ShootOnSightOnly(), Reactions::Passive(), true, toward);
    CHECK(out.blueFired && !out.moverAlive && out.watcherAlive);
    out = RunLaneWalk(Reactions{false, true, false}, Reactions{false, true, false}, true, toward);
    CHECK(!out.blueFired && !out.redFired && out.moverAlive && out.moverDistToDest < 1e-3f);
  }
}

// Moving figures never stop on contact: a mover with shoot on sight fires
// while it walks and still finishes its path.
void TestMovingFigureShootsAndKeepsWalking() {
  const LaneOutcome out =
      RunLaneWalk(Reactions::Passive(), ShootOnSightOnly(), /*blueSeesLane=*/false, true);
  CHECK(out.redFired);
  CHECK(!out.watcherAlive);
  CHECK(out.moverAlive);
  CHECK(out.moverDistToDest < 1e-3f);
}

// Return fire: a mover with shoot on sight opens on a watcher facing it; the
// watcher (return fire on, shoot on sight off) answers. With return fire off
// it never fires.
void TestReturnFireAnswersTheShooter() {
  // Every shot misses, so both bursts keep running and both sides live.
  for (bool returnFire : {true, false}) {
    // Open ground: red's missed rounds fly past blue (near misses) instead
    // of stopping in a barrier 4 m short of it.
    Scene scene = LowBarrierDuelScene();
    scene.obstacles.clear();
    GameLogic game(scene);
    MakePassive(game);
    game.SetShotRollSource([] { return 0.999f; });
    game.SetReactions(0, Reactions{false, returnFire, false});
    game.SetReactions(1, ShootOnSightOnly());
    // Blue faces red across open ground (both see each other).
    PassRest(game);
    game.CommitRound();
    RunRound(game);
    CHECK(TeamFired(game, Team::Red));
    CHECK(TeamFired(game, Team::Blue) == returnFire);
  }
}

// A flat field: blue0 at the origin facing +X, red1 somewhere. Red fires a
// single free-aim shot at `aim`; blue's reactions are `blueReactions`. Red
// faces whichever way `redYaw` says (blue only returns fire on a red it can
// see: blue faces +X, so red at +X is in view).
struct FiredAtOutcome {
  bool blueFired = false;
  bool redAlive = true;
  glm::vec3 blueEnd{0.0f};
  bool blueOnCover = false;
  bool blueNearMissed = false;  // Red's round passed within the 2 m radius.
  int blueSpooked = 0;          // GameLogic::SpookedThisRound(blue).
};

FiredAtOutcome RunFiredAt(const glm::vec3& redPos, const glm::vec3& aim,
                          const Reactions& blueReactions, WeaponType redWeapon,
                          float blueYaw = 0.0f, bool coverWall = false) {
  Scene scene;
  scene.mapHalfExtent = 45.0f;
  if (coverWall) {
    // A chest-high barrier 2 m to blue's -Z side (cover band on its +Z face).
    scene.obstacles.push_back(
        Obstacle{AABB{glm::vec3(-3.0f, 0.0f, -2.8f), glm::vec3(3.0f, 1.2f, -2.0f)}});
  }
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(0.0f);
  blue.facingYaw = blueYaw;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = redPos;
  red.weapon = redWeapon;
  red.facingYaw = std::atan2(aim.z - redPos.z, aim.x - redPos.x);
  scene.units.push_back(red);
  GameLogic game(scene);
  game.SetReactions(1, Reactions::Passive());
  game.SetReactions(0, blueReactions);
  game.SetShotRollSource([] { return 0.999f; });  // Every taken shot misses.
  game.ClickUnit(1, Team::Red);
  game.ChooseShoot();
  game.PlaceAimPoint(aim, Team::Red);
  game.ConfirmAim(Team::Red);
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Shoot);
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.CommitRound();
  RunRound(game);
  CHECK(TeamFired(game, Team::Red));  // The trigger shot really went off.
  FiredAtOutcome out;
  out.blueFired = TeamFired(game, Team::Blue);
  out.redAlive = game.FindUnit(1)->alive;
  out.blueEnd = game.FindUnit(0)->position;
  out.blueOnCover = ClassifyCover(game.SightObstacles(), out.blueEnd).kind != CoverKind::None;
  for (const Tracer& t : game.Tracers()) {
    if (t.shooterId == 1 && std::find(t.nearMissIds.begin(), t.nearMissIds.end(), 0) !=
                                t.nearMissIds.end()) {
      out.blueNearMissed = true;
    }
  }
  out.blueSpooked = game.SpookedThisRound(0);
  return out;
}

// The "being fired at" trigger (issue #492): a near miss -- a round passing
// or landing within kReactionNearMissRadius of the figure, from any
// distance -- makes the figure return fire; a shot that passes wider does
// not, however close the shooter stands (hearing a shot is no trigger).
void TestReturnFireTriggers() {
  const Reactions returnOnly{false, true, false};
  const float r = constants::kReactionNearMissRadius;
  // A sniper (0.8 deg scatter: +-0.14 m at 10 m) 10 m east puts a round
  // just inside / just outside the radius beside blue's chest.
  FiredAtOutcome out = RunFiredAt(glm::vec3(10.0f, 0.0f, 0.0f),
                                  glm::vec3(0.0f, 0.9f, r - 0.4f), returnOnly,
                                  WeaponType::SniperRifle);
  CHECK(out.blueNearMissed);
  CHECK(out.blueFired);
  CHECK(out.blueSpooked == Unit::kSpookedReturnFire);
  out = RunFiredAt(glm::vec3(10.0f, 0.0f, 0.0f), glm::vec3(0.0f, 0.9f, r + 0.5f), returnOnly,
                   WeaponType::SniperRifle);
  CHECK(!out.blueNearMissed);
  CHECK(!out.blueFired);
  CHECK(out.blueSpooked == 0);
  // Fired right next to blue but away from it: no longer a trigger.
  out = RunFiredAt(glm::vec3(5.0f, 0.0f, 0.0f), glm::vec3(30.0f, 0.9f, 0.0f), returnOnly,
                   WeaponType::AssaultRifle);
  CHECK(!out.blueNearMissed);
  CHECK(!out.blueFired);
  // Near miss from long range: a sniper 40 m out puts a round 1.2 m beside
  // blue's chest (its 0.8 deg scatter keeps it within the 2 m radius and
  // clear of the body).
  out = RunFiredAt(glm::vec3(40.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.2f, 1.2f), returnOnly,
                   WeaponType::SniperRifle);
  CHECK(out.blueNearMissed);
  CHECK(out.blueFired);
  // Same long-range shot, aimed well wide (10 m beside blue): nothing.
  out = RunFiredAt(glm::vec3(40.0f, 0.0f, 0.0f), glm::vec3(0.0f, 1.2f, 10.0f), returnOnly,
                   WeaponType::SniperRifle);
  CHECK(!out.blueNearMissed);
  CHECK(!out.blueFired);
  // Return fire off: near-missed, but never fires (nor is spooked).
  const glm::vec3 nearMiss(0.0f, 0.9f, 1.2f);
  out = RunFiredAt(glm::vec3(10.0f, 0.0f, 0.0f), nearMiss, Reactions::Passive(),
                   WeaponType::SniperRifle);
  CHECK(out.blueNearMissed);
  CHECK(!out.blueFired);
  CHECK(out.blueSpooked == 0);
  // Near-missed, but the shooter is behind blue (out of its FOV): no return
  // fire, so no spooked indicator either.
  out = RunFiredAt(glm::vec3(10.0f, 0.0f, 0.0f), nearMiss, returnOnly, WeaponType::SniperRifle,
                   /*blueYaw=*/3.14159265f);
  CHECK(out.blueNearMissed);
  CHECK(!out.blueFired);
  CHECK(out.blueSpooked == 0);
}

// Take cover alone: dives to the nearest cover without firing back. With
// return fire too, a visible shooter is fired on while the figure runs for
// cover; a hidden one is not fired on and the dive starts at once. Off:
// stays put.
void TestTakeCoverAloneAndWithReturnFire() {
  const glm::vec3 redPos(10.0f, 0.0f, 0.0f);
  const glm::vec3 nearMiss(0.0f, 0.9f, 1.2f);  // 1.2 m beside blue's chest.
  auto onCover = [](const FiredAtOutcome& out) { return out.blueOnCover && out.blueEnd.z < -1.0f; };
  // Take cover only, shooter visible: dives, doesn't fire.
  FiredAtOutcome out = RunFiredAt(redPos, nearMiss, Reactions{false, false, true},
                                  WeaponType::SniperRifle, 0.0f, true);
  CHECK(!out.blueFired);
  CHECK(onCover(out));
  CHECK(out.blueSpooked == Unit::kSpookedTakeCover);
  // Nothing on: stays put.
  out = RunFiredAt(redPos, nearMiss, Reactions::Passive(), WeaponType::SniperRifle, 0.0f, true);
  CHECK(!out.blueFired);
  CHECK(glm::length(out.blueEnd) < 1e-3f);
  // Both on, shooter hidden (blue faces away): no return fire, dives.
  out = RunFiredAt(redPos, nearMiss, Reactions{false, true, true}, WeaponType::SniperRifle,
                   3.14159265f, true);
  CHECK(!out.blueFired);
  CHECK(onCover(out));
  CHECK(out.blueSpooked == Unit::kSpookedTakeCover);
}

// Both on, shooter visible: blue starts its dive at once and fires back
// while running for cover (here downing red), facing the shooter as it runs.
void TestReturnFireWhileTakingCover() {
  Scene scene;
  scene.mapHalfExtent = 45.0f;
  scene.obstacles.push_back(
      Obstacle{AABB{glm::vec3(-3.0f, 0.0f, -2.8f), glm::vec3(3.0f, 1.2f, -2.0f)}});
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(10.0f, 0.0f, 0.0f);
  red.weapon = WeaponType::SniperRifle;  // Tight scatter: the miss stays a miss.
  scene.units.push_back(red);
  GameLogic game(scene);
  game.SetReactions(0, Reactions{false, true, true});
  game.SetReactions(1, Reactions::Passive());
  // Red's near miss (1.5 m beside blue) has no figure on its line (no
  // roll); blue's first bullet rolls a hit.
  game.SetShotRollSource([] { return 0.0f; });
  game.ClickUnit(1, Team::Red);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(0.0f, 0.9f, 1.5f), Team::Red);
  game.ConfirmAim(Team::Red);
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.CommitRound();
  float firstBlueShot = -1.0f, firstMove = -1.0f;
  bool snapshotChecked = false;
  for (int i = 0; game.Mode() == InputMode::Executing && i < 2000; ++i) {
    game.Update(constants::kSimStepSeconds);
    // Mid-reaction, the spooked indicator and the near-miss record survive
    // the snapshot text round trip (what followers and replays draw from).
    if (!snapshotChecked && game.FindUnit(0)->spookedKinds != 0) {
      snapshotChecked = true;
      const std::string text = SerializeSnapshot(game.ExportState());
      CHECK(text.find(" nm ") != std::string::npos);
      CHECK(text.find(" spooked ") != std::string::npos);
      GameSnapshot snap;
      CHECK(DeserializeSnapshot(text, &snap));
      GameLogic follower(scene);
      CHECK(follower.ImportState(snap));
      CHECK(follower.FindUnit(0)->spookedKinds == game.FindUnit(0)->spookedKinds);
      CHECK(follower.FindUnit(0)->spookedAlpha == 1.0f);
      bool nearMissed = false;
      for (const Tracer& t : follower.Tracers()) {
        nearMissed |= std::find(t.nearMissIds.begin(), t.nearMissIds.end(), 0) !=
                      t.nearMissIds.end();
      }
      CHECK(nearMissed);
      CHECK(SerializeSnapshot(follower.ExportState()) == text);
    }
    if (firstBlueShot < 0.0f && TeamFired(game, Team::Blue)) firstBlueShot = game.ExecutionElapsed();
    if (firstMove < 0.0f && glm::length(game.FindUnit(0)->position) > 1e-3f) {
      firstMove = game.ExecutionElapsed();
    }
  }
  CHECK(!game.FindUnit(1)->alive);
  CHECK(firstBlueShot >= 0.0f);
  CHECK(firstMove >= 0.0f);
  CHECK(firstMove <= firstBlueShot);  // Already running when it fires back.
  CHECK(game.FiredWhileDivingThisRound(0));
  CHECK(game.FindUnit(0)->position.z < -1.0f);
  CHECK(ClassifyCover(game.SightObstacles(), game.FindUnit(0)->position).kind != CoverKind::None);
  CHECK(snapshotChecked);
  CHECK(game.SpookedThisRound(0) == (Unit::kSpookedReturnFire | Unit::kSpookedTakeCover));
  // The dive is over: the indicator has faded out by the end of planning's
  // first second at the latest.
  for (int i = 0; i < 60; ++i) game.Update(constants::kSimStepSeconds);
  CHECK(game.FindUnit(0)->spookedKinds == 0);
  CHECK(game.FindUnit(0)->spookedAlpha == 0.0f);
}

// Both on, the dive runs behind a tall wall: blue fires back while the
// shooter is in LOS, the burst stops once the wall cuts LOS, and the dive
// carries on to the cover tile.
void TestReturnFireStopsWhenDiveBreaksLos() {
  Scene scene;
  scene.mapHalfExtent = 45.0f;
  // Tall wall between blue's nearest cover tile and red.
  scene.obstacles.push_back(
      Obstacle{AABB{glm::vec3(2.0f, 0.0f, -6.0f), glm::vec3(3.0f, 3.0f, -1.5f)}});
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.facingYaw = std::atan2(-4.0f, 10.0f);  // Looking at red.
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(10.0f, 0.0f, -4.0f);
  red.weapon = WeaponType::SniperRifle;
  scene.units.push_back(red);
  GameLogic game(scene);
  game.SetReactions(0, Reactions{false, true, true});
  game.SetReactions(1, Reactions::Passive());
  game.SetShotRollSource([] { return 0.999f; });  // Every taken shot misses.
  CHECK(CanUnitSee(*game.FindUnit(0), *game.FindUnit(1), game.SightObstacles(),
                   game.GetScene().walkSurfaces, game.GetScene().ground));
  game.ClickUnit(1, Team::Red);
  game.ChooseShoot();
  game.PlaceAimPoint(glm::vec3(0.0f, 0.9f, 1.2f), Team::Red);
  game.ConfirmAim(Team::Red);
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.CommitRound();
  int blueShotsWhileSeen = 0, blueShotsAfterLos = 0;
  bool losLost = false;
  size_t seen = 0;
  for (int i = 0; game.Mode() == InputMode::Executing && i < 2000; ++i) {
    game.Update(constants::kSimStepSeconds);
    const std::vector<Tracer>& tracers = game.Tracers();
    for (; seen < tracers.size(); ++seen) {
      if (tracers[seen].shooterId != 0) continue;
      (losLost ? blueShotsAfterLos : blueShotsWhileSeen) += 1;
    }
    if (!losLost && glm::length(game.FindUnit(0)->position) > 1e-3f &&
        !CanUnitSee(*game.FindUnit(0), *game.FindUnit(1), game.SightObstacles(),
                    game.GetScene().walkSurfaces, game.GetScene().ground)) {
      losLost = true;
    }
  }
  CHECK(game.FindUnit(1)->alive);
  CHECK(blueShotsWhileSeen >= 1);
  CHECK(game.FiredWhileDivingThisRound(0));
  CHECK(losLost);
  CHECK(blueShotsAfterLos == 0);
  // The dive went on to cover behind the wall.
  CHECK(ClassifyCover(game.SightObstacles(), game.FindUnit(0)->position).kind != CoverKind::None);
  CHECK(!CanUnitSee(*game.FindUnit(0), *game.FindUnit(1), game.SightObstacles(),
                    game.GetScene().walkSurfaces, game.GetScene().ground));
  CHECK(game.SpookedThisRound(0) == (Unit::kSpookedReturnFire | Unit::kSpookedTakeCover));
}

// Toggles survive the snapshot text round trip (follower mirroring, plan
// import); an old snapshot's squad playbook is mapped onto every figure.
void TestSnapshotCarriesReactions() {
  GameLogic a(LegacyScene());
  a.SetReactions(4, Reactions{true, false, true});
  a.SetReactions(1, Reactions{false, false, false});
  GameSnapshot snap;
  const std::string text = SerializeSnapshot(a.ExportState());
  CHECK(DeserializeSnapshot(text, &snap));
  GameLogic b(LegacyScene());
  CHECK(b.ImportState(snap));
  CHECK(b.ReactionsOf(4) == (Reactions{true, false, true}));
  CHECK(b.ReactionsOf(1) == Reactions::Passive());
  CHECK(b.ReactionsOf(0) == Reactions{});
  CHECK(SerializeSnapshot(b.ExportState()) == text);

  // Plan import carries only the sender team's toggles.
  GameLogic c(LegacyScene());
  c.SetReactions(0, Reactions{true, true, true});
  CHECK(c.ImportTeamPlans(snap, Team::Red));
  CHECK(c.ReactionsOf(4) == (Reactions{true, false, true}));
  CHECK(c.ReactionsOf(0) == (Reactions{true, true, true}));  // Blue untouched.
  CHECK(c.ReactionsOf(1) == Reactions{});

  // Pre-#492 snapshot: " R <n> ..." was two playbooks of six ints. Blue:
  // the old default table (stationary unseen none, seen shoot); red: shoot
  // on both stationary columns, take cover on.
  // Two entries (figures 1 and 4) follow the count: " R 2 1 0 0 0 4 1 0 1".
  const std::string block = " R 2 1 0 0 0 4 1 0 1";
  const size_t at = text.find(block);
  CHECK(at != std::string::npos);
  std::string legacy = text;
  if (at != std::string::npos) legacy.replace(at, block.size(), " 0 1 3 5 0 0 1 1 5 5 0 1");
  GameSnapshot old;
  CHECK(DeserializeSnapshot(legacy, &old));
  CHECK(old.reactions.empty());
  CHECK(old.legacyTeamReactions[0] && *old.legacyTeamReactions[0] == Reactions{});
  CHECK(old.legacyTeamReactions[1] && *old.legacyTeamReactions[1] == (Reactions{true, true, true}));
  GameLogic d(LegacyScene());
  CHECK(d.ImportState(old));
  for (int id : {0, 1, 2}) CHECK(d.ReactionsOf(id) == Reactions{});
  for (int id : {3, 4, 5}) CHECK(d.ReactionsOf(id) == (Reactions{true, true, true}));
}

// The fired-at reactions are a pure function of the simulated round: two
// identical games stay hash-identical tick by tick, and a follower importing
// the simulator's snapshots ends on the same state.
void TestFiredAtReactionsDeterministic() {
  auto play = [](GameLogic& game, std::vector<uint64_t>* hashes) {
    // Red (stationary, shoot on sight) opens on blue walking west across
    // its view; blue, facing away from red, can't return fire and dives.
    game.SetReactions(0, Reactions{false, true, true});
    game.SetReactions(1, Reactions{true, true, true});
    game.SetShotRollSource([] { return 0.999f; });
    PlanMove(game, 0, glm::vec3(-4.0f, 0.0f, 0.0f));
    PassRest(game);
    game.CommitRound();
    for (int i = 0; game.Mode() == InputMode::Executing && i < 2000; ++i) {
      game.Update(constants::kSimStepSeconds);
      hashes->push_back(game.StateHash());
    }
  };
  // The barrier moves to blue's far (-Z) side: cover to dive behind, not
  // a wall stopping red's rounds short of blue (they must fly past it to
  // be near misses).
  Scene scene = LowBarrierDuelScene();
  scene.obstacles = {
      Obstacle{AABB{glm::vec3(-6.0f, 0.0f, -2.8f), glm::vec3(6.0f, 1.2f, -2.0f)}}};
  GameLogic a(scene);
  GameLogic b(scene);
  std::vector<uint64_t> ha, hb;
  play(a, &ha);
  play(b, &hb);
  CHECK(!ha.empty());
  CHECK(ha == hb);
  CHECK(TeamFired(a, Team::Red));
  CHECK(a.FindUnit(0)->alive);
  CHECK(ClassifyCover(a.SightObstacles(), a.FindUnit(0)->position).kind != CoverKind::None);
}

// Issue #291/#492: whether a peek *attacks* is the peeker's Reactions. With
// shoot on sight on, the peeking figure opens fire on the enemy it sights
// around the corner; with the defaults (return fire only) it just looks.
void TestPeekAttacksThroughReactions() {
  for (const bool shootOnSight : {true, false}) {
    GameLogic game(PeekCornerScene());
    game.SetReactions(0, Reactions{shootOnSight, true, false});
    game.SetReactions(1, Reactions::Passive());
    game.SetShotRollSource([] { return 0.0f; });  // Every taken shot lands.
    game.ClickUnit(0, Team::Blue);
    game.ChoosePeek(0);
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    RunRound(game);
    CHECK(game.FindUnit(1)->alive == !shootOnSight);
    CHECK(game.FindUnit(0)->alive);
    CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(-0.5f, 0.0f, 3.1f)) < 1e-3f);
  }
}

// Issue #291/#492: take cover. A figure fired at (here: a locked shot from
// 10 m that misses) dives to the nearest reachable cover tile mid-round --
// only with its take-cover toggle on, and only from the tick after the
// triggering shots (which still resolve against the tick-start snapshot).
void TestTakeCoverOnReturnFire() {
  for (const bool flag : {true, false}) {
    GameLogic game(LowBarrierDuelScene());
    game.SetReactions(0, Reactions{false, false, flag});
    game.SetReactions(1, Reactions::Passive());
    game.SetShotRollSource([] { return 0.999f; });  // Red's shot misses.
    // Red fires from the open side (south), so the barrier north of Blue
    // is the nearest cover but never blocks the triggering burst.
    Unit* red = game.FindUnit(1);
    red->position = glm::vec3(0.0f, 0.0f, -10.0f);
    red->SetFacingYaw(1.5707963f);
    // Red locks a shot on Blue standing in the open lane.
    game.ClickUnit(1, Team::Red);
    game.ChooseShoot();
    game.ClickUnit(0, Team::Red);
    CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Shoot);
    game.ClickUnit(0, Team::Blue);
    game.ChoosePass();
    game.CommitRound();
    RunRound(game);
    CHECK(game.FindUnit(0)->alive);
    const glm::vec3 end = game.FindUnit(0)->position;
    if (flag) {
      // Dove to the barrier's cover band. (The crouch pose itself stays
      // suppressed here: Red fires from the uncovered side, so the pose
      // would be useless against it -- the issue #292 exposure rule.)
      CHECK(end.z > 3.0f);
      CHECK(ClassifyCover(game.SightObstacles(), end).kind != CoverKind::None);
      CHECK(game.FindUnit(0)->coverTileKind == 2);
    } else {
      CHECK(glm::distance(end, glm::vec3(0.0f)) < 1e-3f);
    }
  }
}

// A one-room building floor at y = 3 (surface 0), the ceiling slab under it,
// one far wall keeping the building alive, and a side patch linked as the
// floor's neighbour.
Scene BombFloorScene() {
  Scene scene;
  scene.mapHalfExtent = 10.0f;
  Building building;
  building.enterable = true;
  building.floorSurfaces = {0};
  scene.buildings.push_back(building);
  WalkSurface floor;
  floor.building = 0;
  floor.vertices = {{-3, 3, -3}, {3, 3, -3}, {3, 3, 3}, {-3, 3, 3}};
  floor.neighbors = {1};
  scene.walkSurfaces.push_back(floor);
  WalkSurface side;
  side.building = 0;
  side.vertices = {{3, 3, -1}, {5, 3, -1}, {5, 3, 1}, {3, 3, 1}};
  side.neighbors = {0};
  scene.walkSurfaces.push_back(side);
  Obstacle slab;
  slab.building = 0;
  slab.bounds = AABB{glm::vec3(-3.0f, 2.6f, -3.0f), glm::vec3(3.0f, 2.9f, 3.0f)};
  slab.footprint = {{-3, -3}, {3, -3}, {3, 3}, {-3, 3}};
  scene.obstacles.push_back(slab);
  Obstacle wall;  // Out of blast range: keeps the building index alive.
  wall.building = 0;
  wall.kind = ObstacleKind::Wall;
  wall.bounds = AABB{glm::vec3(-8.15f, 0.0f, -3.0f), glm::vec3(-7.85f, 6.0f, 3.0f)};
  scene.obstacles.push_back(wall);
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(0.0f, 3.0f, 0.0f);  // Standing over the hole-to-be.
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(7.0f, 0.0f, 7.0f);
  scene.units.push_back(red);
  return scene;
}

void TestExplosionPlanDeterministicCells() {
  CHECK(ExplosionSeed(7u, 1, 0) == ExplosionSeed(7u, 1, 0));
  CHECK(ExplosionSeed(7u, 1, 0) != ExplosionSeed(7u, 1, 1));
  CHECK(ExplosionSeed(7u, 1, 0) != ExplosionSeed(7u, 2, 0));
  const Scene scene = BombWallScene();
  BombSpec spec;
  spec.position = glm::vec3(0.0f, 1.0f, 0.0f);
  spec.radius = 3.0f;
  spec.seed = ExplosionSeed(7u, 1, 0);
  const std::vector<WorldChange> planA = PlanExplosion(scene, spec);
  const std::vector<WorldChange> planB = PlanExplosion(scene, spec);
  CHECK(!planA.empty());
  CHECK(planA.size() == planB.size());
  for (size_t i = 0; i < std::min(planA.size(), planB.size()); ++i) {
    CHECK(planA[i] == planB[i]);
  }
  // The wall (obstacle 0) is replaced by the cells left standing.
  bool sawWallCut = false;
  for (const WorldChange& c : planA) {
    sawWallCut |= c.kind == WorldChangeKind::ObstacleReplaced && c.target == 0 &&
                  !c.pieces.empty();
  }
  CHECK(sawWallCut);
  // A plan out of blast range is empty.
  BombSpec far = spec;
  far.position = glm::vec3(6.0f, 1.0f, 6.0f);
  far.radius = 2.0f;
  CHECK(PlanExplosion(scene, far).empty());
}

void TestBombBlowsSeeAndWalkThroughHole() {
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  const glm::vec3 blueEye(-4.0f, 1.5f, 0.0f), redEye(4.0f, 1.5f, 0.0f);
  CHECK(!LineOfSightClear(blueEye, redEye, game.SightObstacles()));
  {
    NavMesh nav;
    nav.Build(game.GetScene().obstacles, 8.0f, 0.4f);
    std::vector<glm::vec3> path;
    CHECK(!nav.FindPath(glm::vec3(-4.0f, 0.0f, 0.0f), glm::vec3(4.0f, 0.0f, 0.0f), &path));
  }
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(game.GetDebugBomb().has_value());
  CHECK(game.DebugDetonateBomb());
  CHECK(!game.GetDebugBomb().has_value());  // Spent.
  CHECK(!game.WorldLog().empty());
  // Figures can see and shoot through the hole...
  CHECK(LineOfSightClear(blueEye, redEye, game.SightObstacles()));
  // ... and it reaches the floor with headroom, so they can walk through it.
  {
    NavMesh nav;
    nav.Build(game.GetScene().obstacles, 8.0f, 0.4f);
    std::vector<glm::vec3> path;
    CHECK(nav.FindPath(glm::vec3(-4.0f, 0.0f, 0.0f), glm::vec3(4.0f, 0.0f, 0.0f), &path));
  }
  // A follower importing the state rebuilds the same holes (reconnect).
  GameLogic follower(BombWallScene());
  CHECK(follower.ImportState(game.ExportState()));
  CHECK(follower.GetScene().obstacles.size() == game.GetScene().obstacles.size());
  CHECK(follower.StateHash() == game.StateHash());
  // Rewinding the log (timeline scrubbing to the start) restores the wall.
  GameSnapshot start = game.ExportState();
  start.world.clear();
  CHECK(follower.ImportState(start));
  CHECK(!LineOfSightClear(blueEye, redEye, follower.SightObstacles()));
}

// Blast impulse (debug bomb parameter) scales debris launch velocity: the
// highest point any chunk reaches grows with it.
float BombPeakHeight(float impulse) {
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f, impulse);
  CHECK(game.DebugDetonateBomb());
  float peak = -1e9f;
  for (const WorldChange& c : game.WorldLog()) {
    for (const DebrisFlight& f : c.flights) {
      for (const DebrisKey& k : f.keys) peak = std::max(peak, k.position.y);
    }
  }
  return peak;
}

void TestBombImpulseLaunchesDebrisHigher() {
  const float stock = BombPeakHeight(1.0f);
  const float strong = BombPeakHeight(4.0f);
  CHECK(strong > stock + 1.0f);
  CHECK(BombPeakHeight(0.0f) < stock);
}

void TestWallHoleChangeCutsGeometry() {
  Scene scene = BombWallScene();
  const size_t before = scene.obstacles.size();
  WorldChange hole;
  hole.kind = WorldChangeKind::WallHole;
  hole.target = 0;
  hole.wallEdge = 1;  // The implicit footprint's long (+z) edge.
  hole.u0 = 6.0f;     // z in [-2, 0] along that edge.
  hole.u1 = 8.0f;
  hole.y0 = 0.0f;
  hole.y1 = 2.0f;
  CHECK(ApplyWorldChange(&scene, hole));
  CHECK(scene.obstacles[0].dead);
  // Floor-reaching hole: two jambs and a head, no sill.
  CHECK(scene.obstacles.size() == before + 3);
  CHECK(!scene.facadeOpenings.empty() &&
        scene.facadeOpenings.back().kind == FacadeOpening::Kind::Breach);
  // Rays pass through the hole, the jambs still block.
  CHECK(LineOfSightClear({-4.0f, 1.0f, -1.0f}, {4.0f, 1.0f, -1.0f}, scene.obstacles));
  CHECK(!LineOfSightClear({-4.0f, 1.0f, 4.0f}, {4.0f, 1.0f, 4.0f}, scene.obstacles));
  CHECK(!LineOfSightClear({-4.0f, 2.5f, -1.0f}, {4.0f, 2.5f, -1.0f}, scene.obstacles));  // Head.
  CHECK(!ApplyWorldChange(&scene, hole));  // Target already dead.
  // A hole that misses its wall does not apply.
  WorldChange miss = hole;
  miss.target = static_cast<int>(before);  // Left jamb: z in [-8, -2].
  miss.u0 = 7.0f;
  miss.u1 = 9.0f;
  miss.y0 = 10.0f;
  miss.y1 = 12.0f;
  CHECK(!ApplyWorldChange(&scene, miss));
}

void TestFloorHolePiecesAndLinks() {
  Scene scene = BombFloorScene();
  WorldChange hole;
  hole.kind = WorldChangeKind::FloorHole;
  hole.target = 0;
  hole.rect = glm::vec4(-1.0f, -1.0f, 1.0f, 1.0f);
  CHECK(ApplyWorldChange(&scene, hole));
  CHECK(scene.walkSurfaces[0].dead);
  CHECK(scene.walkSurfaces.size() == 6);  // 4 pieces appended.
  for (size_t i = 2; i < 6; ++i) {
    const WalkSurface& piece = scene.walkSurfaces[i];
    CHECK(!piece.dead && piece.vertices.size() >= 3);
    CHECK(!SurfaceContainsXZ(piece, 0.0f, 0.0f));  // The hole is open.
    CHECK(!piece.neighbors.empty());  // Linked across the cut lines.
    CHECK(piece.building == 0);
  }
  // The old side patch is relinked to the piece still touching it.
  const WalkSurface& side = scene.walkSurfaces[1];
  CHECK(!side.neighbors.empty());
  for (const int n : side.neighbors) {
    CHECK(n >= 2);
    CHECK(SurfaceContainsXZ(scene.walkSurfaces[n], 2.9f, 0.0f));
  }
  CHECK(!ApplyWorldChange(&scene, hole));  // Dead target.
  // A hole missing the patch entirely is rejected.
  WorldChange miss = hole;
  miss.target = 1;
  miss.rect = glm::vec4(-8.0f, -8.0f, -6.0f, -6.0f);
  CHECK(!ApplyWorldChange(&scene, miss));
}

void TestBombFloorHoleDropsFigure() {
  GameLogic game(BombFloorScene());
  game.DebugPlaceBomb(glm::vec3(0.0f, 3.0f, 0.0f), 2.5f);
  CHECK(game.DebugDetonateBomb());
  bool sawFloorHole = false, sawSlabCut = false;
  bool sawSlantedCut = false;
  for (const WorldChange& c : game.WorldLog()) {
    sawFloorHole |= c.kind == WorldChangeKind::FloorHole;
    sawSlabCut |= c.kind == WorldChangeKind::ObstacleReplaced;
    if (c.kind != WorldChangeKind::ObstacleReplaced) continue;
    for (const Obstacle& piece : c.pieces) {
      for (size_t i = 0; i < piece.footprint.size(); ++i) {
        const glm::vec2 e = piece.footprint[(i + 1) % piece.footprint.size()] - piece.footprint[i];
        sawSlantedCut |= std::fabs(e.x) > 0.05f && std::fabs(e.y) > 0.05f;
      }
    }
  }
  CHECK(sawSlantedCut);  // The slab tears along fracture cells, not a rect.
  CHECK(sawFloorHole);
  CHECK(sawSlabCut);  // The ceiling slab under the floor got a matching hole.
  const Unit* fallen = game.FindUnit(0);
  CHECK(fallen && !fallen->alive);
  CHECK(fallen && fallen->knockdownElapsed >= 0.0f);
  CHECK(fallen && std::fabs(fallen->knockdownDrop - 3.0f) < 0.2f);  // Fell to the ground.
  const Unit* bystander = game.FindUnit(1);
  CHECK(bystander && bystander->alive);
}

// A bomb one storey below figures (#446): the slab shields them from the kill,
// but when it breaks their floor from below they are thrown like blast victims
// (the knockdown axis carries 1 + push, so the ragdoll launches away + up),
// and the slab's own chunks fly up instead of being punched down.
void TestBombBelowFloorThrowsFigureAndLiftsChunks() {
  GameLogic game(BombFloorScene());
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 4.0f);
  CHECK(game.DebugDetonateBomb());
  const Unit* fallen = game.FindUnit(0);
  CHECK(fallen && !fallen->alive);
  CHECK(fallen && fallen->knockdownElapsed >= 0.0f);
  CHECK(fallen && glm::length(fallen->knockdownAxis) > 1.1f);  // Blast throw, not a topple.
  CHECK(fallen && std::fabs(fallen->knockdownDrop - 3.0f) < 0.2f);
  // Some slab chunk gains height off its launch (the blast is under it).
  bool rose = false;
  for (const WorldChange& c : game.WorldLog()) {
    if (c.kind != WorldChangeKind::Debris) continue;
    for (const DebrisFlight& f : c.flights) {
      if (f.keys.size() < 3) continue;
      const float y0 = f.keys[0].position.y;
      if (y0 < 2.0f) continue;  // Only the slab's own cells.
      for (size_t k = 1; k < std::min<size_t>(f.keys.size(), 8); ++k) {
        rose |= f.keys[k].position.y > y0 + 0.15f;
      }
    }
  }
  CHECK(rose);
  const Unit* bystander = game.FindUnit(1);
  CHECK(bystander && bystander->alive);
}

// A WallHole carrying a fracture outline cuts angled pieces: the leftover
// obstacles carry wall-plane profiles, and LOS honours the slanted torn
// edges exactly (clear inside the outline, blocked outside it, including
// spots a plain bounding-box hole would have opened).
void TestWallHoleOutlineCutsAngledPieces() {
  Scene scene = BombWallScene();
  WorldChange hole;
  hole.kind = WorldChangeKind::WallHole;
  hole.target = 0;
  hole.wallEdge = 1;  // The implicit footprint's long (+z) edge: u = z + 8.
  // A six-sided outline: lower chain dips to y=0.8 mid-hole, upper chain
  // rises to y=2.6. All four slanted edges are neither horizontal nor
  // vertical.
  hole.polygon = {{6.0f, 1.5f, 0.0f}, {7.0f, 0.8f, 0.0f}, {8.0f, 1.5f, 0.0f},
                  {8.0f, 2.2f, 0.0f}, {7.0f, 2.6f, 0.0f}, {6.0f, 2.2f, 0.0f}};
  hole.u0 = 6.0f;
  hole.u1 = 8.0f;
  hole.y0 = 0.8f;
  hole.y1 = 2.6f;
  const size_t before = scene.obstacles.size();
  CHECK(ApplyWorldChange(&scene, hole));
  CHECK(scene.obstacles[0].dead);
  CHECK(scene.obstacles.size() > before);
  bool sawProfile = false;
  for (size_t i = before; i < scene.obstacles.size(); ++i) {
    sawProfile |= scene.obstacles[i].profile.size() >= 3;
  }
  CHECK(sawProfile);
  // Through the middle of the outline (u=7 -> z=-1): clear.
  CHECK(LineOfSightClear({-4.0f, 1.7f, -1.0f}, {4.0f, 1.7f, -1.0f}, scene.obstacles));
  // Near the left corner (u=6.1 -> z=-1.9) the outline has pinched: y=1.8 is
  // inside it, y=1.0 is under the slanted lower edge -- a rect hole over the
  // outline's bounding box would have cleared both.
  CHECK(LineOfSightClear({-4.0f, 1.8f, -1.9f}, {4.0f, 1.8f, -1.9f}, scene.obstacles));
  CHECK(!LineOfSightClear({-4.0f, 1.0f, -1.9f}, {4.0f, 1.0f, -1.9f}, scene.obstacles));
  // Above the upper chain mid-hole: blocked by the slanted head piece.
  CHECK(!LineOfSightClear({-4.0f, 2.75f, -1.0f}, {4.0f, 2.75f, -1.0f}, scene.obstacles));
  // Outside the hole entirely: still a wall.
  CHECK(!LineOfSightClear({-4.0f, 1.5f, 3.0f}, {4.0f, 1.5f, 3.0f}, scene.obstacles));
}

// PlanExplosion pre-cracks the wall into Voronoi cells: the standing pieces
// are convex wall-plane profiles with slanted edges, they never overlap what
// was knocked out, and nothing is created from thin air (standing + debris
// area never exceeds the wall).
void TestExplosionFractureHasAngledEdges() {
  const Scene scene = BombWallScene();
  BombSpec spec;
  spec.position = glm::vec3(0.0f, 1.0f, 0.0f);
  spec.radius = 3.0f;
  spec.seed = ExplosionSeed(7u, 1, 0);
  bool sawSlantedEdge = false;
  float standing = 0.0f, knocked = 0.0f;
  for (const WorldChange& c : PlanExplosion(scene, spec)) {
    if (c.kind == WorldChangeKind::ObstacleReplaced && c.target == 0) {
      for (const Obstacle& piece : c.pieces) {
        CHECK(piece.footprint.size() == 4);
        if (piece.profile.size() < 3) {
          standing += glm::distance(piece.footprint[0], piece.footprint[1]) *
                      (piece.bounds.max.y - piece.bounds.min.y);
          continue;
        }
        CHECK(PolygonSignedArea(piece.profile) > 0.0f);  // CCW, as the renderer expects.
        standing += PolygonArea(piece.profile);
        for (size_t i = 0; i < piece.profile.size(); ++i) {
          const glm::vec2 a = piece.profile[i];
          const glm::vec2 b = piece.profile[(i + 1) % piece.profile.size()];
          sawSlantedEdge |= std::fabs(b.x - a.x) > 0.05f && std::fabs(b.y - a.y) > 0.05f;
          // Convex: every turn is a left turn.
          const glm::vec2 c2 = piece.profile[(i + 2) % piece.profile.size()];
          CHECK((b.x - a.x) * (c2.y - b.y) - (b.y - a.y) * (c2.x - b.x) > -1e-3f);
        }
      }
    } else if (c.kind == WorldChangeKind::Debris) {
      for (const Obstacle& piece : c.pieces) knocked += PolygonArea(piece.footprint);
    }
  }
  CHECK(sawSlantedEdge);
  CHECK(standing > 20.0f);              // Most of the 16 x 3 wall still stands...
  CHECK(knocked > 3.0f);                // ... a real hole came out of it ...
  CHECK(standing + knocked < 48.01f);   // ... and the two never overlap.
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  game.DebugPlaceBomb(spec.position, spec.radius);
  CHECK(game.DebugDetonateBomb());
  bool sawProfiledPiece = false;
  for (const Obstacle& o : game.GetScene().obstacles) {
    sawProfiledPiece |= !o.dead && o.profile.size() >= 3;
  }
  CHECK(sawProfiledPiece);
}

// The debris is the destroyed part of the wall: every chunk is one
// knocked-out fracture cell, shipped as the prism it was cut from -- upright,
// inside the wall slab, exactly where the applied scene now has a hole --
// plus the sampled rigid-body track it followed. The track starts at the
// launch pose (identity transform) and ends on a rest pose above the ground;
// chunks land as rubble obstacles (small ones as litter) wherever that is,
// and the whole thing round-trips the codec.
void TestExplosionDebrisMatchesKnockedOutCells() {
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(game.DebugDetonateBomb());
  const WorldChange* debris = nullptr;
  for (const WorldChange& c : game.WorldLog()) {
    if (c.kind == WorldChangeKind::Debris) debris = &c;
  }
  CHECK(debris != nullptr);
  if (!debris) return;
  CHECK(debris->pieces.size() >= 6);
  CHECK(debris->flights.size() == debris->pieces.size());
  std::vector<Obstacle> standing;  // What is left of the wall (no rubble).
  for (const Obstacle& o : game.GetScene().obstacles) {
    if (!o.dead && o.kind != ObstacleKind::Rubble) standing.push_back(o);
  }
  int solid = 0;
  for (size_t i = 0; i < debris->pieces.size(); ++i) {
    const Obstacle& piece = debris->pieces[i];
    const DebrisFlight& flight = debris->flights[i];
    solid += flight.solid;
    CHECK(piece.kind == ObstacleKind::Rubble);
    CHECK(flight.keys.size() >= 2);
    CHECK(flight.Duration() > 0.0f);
    DebrisShape shape;
    CHECK(DebrisPieceShape(piece, &shape));
    // At launch the chunk is a cell of the wall: upright, inside the slab,
    // and the pose track starts exactly there.
    const glm::mat4 launch = DebrisPose(flight, 0.0f);
    CHECK(launch == glm::mat4(1.0f));
    for (const glm::vec2& p : shape.outline) {
      for (const float z : {-0.5f * shape.thickness, 0.5f * shape.thickness}) {
        const glm::vec3 v(shape.pose * glm::vec4(p.x, p.y, z, 1.0f));
        CHECK(std::fabs(v.x) < 0.15f + 2e-3f);
        CHECK(v.y > -2e-3f && v.y < 3.0f + 2e-3f);
        CHECK(std::fabs(v.z) < 8.0f + 2e-3f);
      }
    }
    // ... and that cell is now open: sight passes through its middle.
    const glm::vec3 c = flight.keys[0].position;
    CHECK(std::fabs(c.x) < 0.15f);
    CHECK(LineOfSightClear({-0.5f, c.y, c.z}, {0.5f, c.y, c.z}, standing));
    // At rest the chunk is on the map and not sunk into the ground, however
    // it lies.
    const Obstacle rest = DebrisRestObstacle(piece, flight);
    CHECK(rest.bounds.min.y > -0.06f);
    CHECK(std::fabs(0.5f * (rest.bounds.min.x + rest.bounds.max.x)) < 8.0f);
    CHECK(std::fabs(0.5f * (rest.bounds.min.z + rest.bounds.max.z)) < 8.0f);
    CHECK(DebrisPose(flight, flight.Duration() + 5.0f) == DebrisPose(flight, flight.Duration()));
  }
  // The solid chunks really are obstacles in the applied scene.
  CHECK(solid >= 1);
  int rubble = 0;
  for (const Obstacle& o : game.GetScene().obstacles) {
    rubble += !o.dead && o.kind == ObstacleKind::Rubble;
  }
  CHECK(rubble == solid);
  // Codec round-trip, flights included. Float text is 6 significant digits,
  // so the stable invariant is write(read(write(x))) == write(x), as for the
  // snapshot text everywhere else.
  std::ostringstream out;
  WriteWorldChange(out, *debris);
  std::istringstream in(out.str());
  WorldChange back;
  CHECK(ReadWorldChange(in, &back));
  CHECK(back.kind == WorldChangeKind::Debris);
  CHECK(back.pieces.size() == debris->pieces.size());
  CHECK(back.flights.size() == debris->flights.size());
  std::ostringstream again;
  WriteWorldChange(again, back);
  CHECK(again.str() == out.str());
}

// Everything concrete breaks: a corner post too short to count as a wall and
// the short head strip over a window fracture like the wall between them.
void TestExplosionBreaksPostsAndStrips() {
  Scene scene = BombWallScene();
  scene.obstacles[0].bounds = AABB{glm::vec3(-0.15f, 0.0f, 0.5f), glm::vec3(0.15f, 3.0f, 8.0f)};
  Obstacle post;  // 0.2 x 0.3 corner post.
  post.kind = ObstacleKind::Wall;
  post.bounds = AABB{glm::vec3(-0.15f, 0.0f, -0.1f), glm::vec3(0.15f, 3.0f, 0.1f)};
  scene.obstacles.push_back(post);
  Obstacle head;  // Head strip over an opening.
  head.kind = ObstacleKind::Wall;
  head.bounds = AABB{glm::vec3(-0.15f, 2.5f, -2.5f), glm::vec3(0.15f, 3.0f, -0.1f)};
  scene.obstacles.push_back(head);
  BombSpec spec;
  spec.position = glm::vec3(1.0f, 1.2f, 0.0f);
  spec.radius = 3.0f;
  spec.seed = ExplosionSeed(7u, 1, 0);
  bool wall = false, postHit = false, headHit = false;
  for (const WorldChange& c : PlanExplosion(scene, spec)) {
    if (c.kind != WorldChangeKind::ObstacleReplaced && c.kind != WorldChangeKind::ObstacleRemoved) {
      continue;
    }
    wall |= c.target == 0;
    postHit |= c.target == 1;
    headHit |= c.target == 2;
  }
  CHECK(wall);
  CHECK(postHit);
  CHECK(headHit);
}

// A floor hole given as fracture cells: the patches left standing are the
// cells' footprints clipped to the floor, linked across their shared edges.
void TestFloorHoleFromCells() {
  Scene scene = BombFloorScene();
  WorldChange hole;
  hole.kind = WorldChangeKind::FloorHole;
  hole.target = 0;
  hole.rect = glm::vec4(-1.0f, -3.0f, 3.0f, 3.0f);
  Obstacle left, wedge;
  left.footprint = {{-4.0f, -4.0f}, {-1.0f, -4.0f}, {0.0f, 4.0f}, {-4.0f, 4.0f}};  // Slanted cut.
  wedge.footprint = {{0.0f, 4.0f}, {-1.0f, -4.0f}, {1.0f, -4.0f}};
  hole.pieces = {left, wedge};
  CHECK(ApplyWorldChange(&scene, hole));
  CHECK(scene.walkSurfaces[0].dead);
  CHECK(scene.walkSurfaces.size() == 4);
  const WalkSurface& a = scene.walkSurfaces[2];
  const WalkSurface& b = scene.walkSurfaces[3];
  CHECK(SurfaceContainsXZ(a, -2.0f, 0.0f) && !SurfaceContainsXZ(a, 0.5f, -2.0f));
  CHECK(SurfaceContainsXZ(b, 0.0f, -2.0f));
  CHECK(!SurfaceContainsXZ(a, 2.0f, 0.0f) && !SurfaceContainsXZ(b, 2.0f, 0.0f));  // The hole.
  for (const glm::vec3& v : a.vertices) CHECK(v.y == 3.0f && std::fabs(v.x) <= 3.001f);
  CHECK(std::find(a.neighbors.begin(), a.neighbors.end(), 3) != a.neighbors.end());
  // Cells covering the whole patch remove nothing: rejected.
  Scene intact = BombFloorScene();
  WorldChange none = hole;
  Obstacle all;
  all.footprint = {{-4.0f, -4.0f}, {4.0f, -4.0f}, {4.0f, 4.0f}, {-4.0f, 4.0f}};
  none.pieces = {all};
  CHECK(!ApplyWorldChange(&intact, none));
}

// The roof-edge wrap-around (parapet massing) breaks with the wall: the
// blast emits a MassingCut whose apply kills the band and appends the convex
// leftovers outside the blast box.
void TestMassingCutBreaksParapet() {
  Scene scene = BombWallScene();
  MassingDetail parapet;
  parapet.kind = MassingDetail::Kind::Parapet;
  parapet.footprint = {{-0.15f, -8.0f}, {0.15f, -8.0f}, {0.15f, 8.0f}, {-0.15f, 8.0f}};
  parapet.y0 = 3.0f;
  parapet.y1 = 3.6f;
  scene.massing.push_back(parapet);
  BombSpec spec;
  spec.position = glm::vec3(0.0f, 1.0f, 0.0f);
  spec.radius = 3.0f;
  spec.seed = ExplosionSeed(7u, 1, 0);
  bool sawMassingCut = false;
  for (const WorldChange& c : PlanExplosion(scene, spec)) {
    sawMassingCut |= c.kind == WorldChangeKind::MassingCut && c.target == 0;
  }
  CHECK(sawMassingCut);
  // Direct apply: a cut through the middle of the band leaves the two ends.
  WorldChange cut;
  cut.kind = WorldChangeKind::MassingCut;
  cut.target = 0;
  cut.rect = glm::vec4(-2.0f, -1.5f, 2.0f, 1.5f);
  CHECK(ApplyWorldChange(&scene, cut));
  CHECK(scene.massing[0].dead && scene.massing[0].footprint.empty());
  CHECK(scene.massing.size() == 3);  // Two surviving end pieces appended.
  for (size_t i = 1; i < scene.massing.size(); ++i) {
    const MassingDetail& piece = scene.massing[i];
    CHECK(!piece.dead && piece.footprint.size() >= 3);
    CHECK(piece.kind == MassingDetail::Kind::Parapet);
    CHECK(piece.y0 == 3.0f && piece.y1 == 3.6f);
    for (const glm::vec2& p : piece.footprint) CHECK(std::fabs(p.y) >= 1.5f - 1e-3f);
  }
  CHECK(!ApplyWorldChange(&scene, cut));  // Dead target.
  // A cut that misses a detail entirely is rejected.
  WorldChange miss = cut;
  miss.target = 1;
  miss.rect = glm::vec4(5.0f, 5.0f, 6.0f, 6.0f);
  CHECK(!ApplyWorldChange(&scene, miss));
  // A detail entirely inside the box is removed whole.
  WorldChange whole = cut;
  whole.target = 1;
  whole.rect = glm::vec4(-10.0f, -10.0f, 10.0f, 10.0f);
  CHECK(ApplyWorldChange(&scene, whole));
  CHECK(scene.massing[1].dead);
  CHECK(scene.massing.size() == 3);  // Nothing appended.
}

// Concrete volume of what stands (rubble and unseen nav walls excluded).
float StandingVolume(const Scene& scene) {
  float volume = 0.0f;
  for (const Obstacle& o : scene.obstacles) {
    if (o.dead || o.navOnly || o.kind == ObstacleKind::Rubble) continue;
    const std::vector<glm::vec2> f = ObstacleFootprint(o);
    if (f.size() < 3) continue;
    if (o.profile.size() >= 3 && f.size() == 4) {
      volume += PolygonArea(o.profile) * glm::distance(f[0], f[3]);
    } else {
      volume += PolygonArea(f) * (o.bounds.max.y - o.bounds.min.y);
    }
  }
  return volume;
}

// `carried`: also count settled debris a plan picks up and carries on (a
// piece that is a body at rest -- rubble.outline set -- not new material).
float DebrisVolume(const std::vector<WorldChange>& plan, int* pieces = nullptr,
                   bool carried = true) {
  float volume = 0.0f;
  for (const WorldChange& c : plan) {
    if (c.kind != WorldChangeKind::Debris) continue;
    for (const Obstacle& piece : c.pieces) {
      if (!carried && !piece.rubble.outline.empty()) continue;
      DebrisShape shape;
      if (DebrisPieceShape(piece, &shape)) volume += PolygonArea(shape.outline) * shape.thickness;
      if (pieces) ++*pieces;
    }
  }
  return volume;
}

// Nothing a blast knocks out just disappears: whatever volume stops standing
// leaves as debris chunks (up to dust-sized slivers), however big the blast
// -- no cap on chunks, pieces or changes drops any of it.
void TestExplosionAccountsForEveryChunk() {
  for (const float radius : {3.0f, 8.0f}) {
    Scene scene = BombWallScene();
    BombSpec spec;
    spec.position = glm::vec3(0.6f, 1.0f, 0.0f);
    spec.radius = radius;
    spec.seed = 99u;
    const float before = StandingVolume(scene);
    const std::vector<WorldChange> plan = PlanExplosion(scene, spec);
    CHECK(!plan.empty());
    for (const WorldChange& c : plan) CHECK(ApplyWorldChange(&scene, c));
    const float lost = before - StandingVolume(scene);
    int pieces = 0;
    const float debris = DebrisVolume(plan, &pieces);
    CHECK(lost > 0.5f);
    CHECK(std::fabs(lost - debris) < 0.02f * lost + 0.01f);
    CHECK(pieces >= 6);
    // Applying the plan made every solid chunk an obstacle.
    int solid = 0, rubble = 0;
    for (const WorldChange& c : plan) {
      if (c.kind != WorldChangeKind::Debris) continue;
      CHECK(c.pieces.size() <= 64);
      for (const DebrisFlight& f : c.flights) solid += f.solid;
    }
    for (const Obstacle& o : scene.obstacles) rubble += !o.dead && o.kind == ObstacleKind::Rubble;
    CHECK(rubble == solid);
  }
}

// A generated building under a big blast (the repro from PR #354): the
// volume is accounted for, the window frames within the blast are blown off
// (OpeningRemoved) while the frames further out stay on the building even
// though the roof slab they were laid out on is fractured, and a follower
// replaying the log rebuilds the same thing.
void TestExplosionOnBuildingKeepsFarWindowFrames() {
  BuilderScene bs;
  bs.mapHalfExtent = 20.0f;
  BuilderBuilding building;
  building.seed = 732495299;
  building.cx = 6.06210518f;
  building.cz = -2.39949226f;
  building.hx = 5.80922747f;
  building.hz = 7.1162014f;
  bs.buildings.push_back(building);
  bs.figures.push_back(BuilderFigure{Team::Blue, WeaponType::AssaultRifle, -16.0f, -8.0f});
  bs.figures.push_back(BuilderFigure{Team::Red, WeaponType::AssaultRifle, 19.0f, 13.0f});
  const Scene base = BuildScene(bs);
  CHECK(!base.facadeOpenings.empty());
  if (base.facadeOpenings.empty()) return;
  BombSpec spec;
  spec.position = glm::vec3(6.9546f, 1.0f, 7.4734f);
  spec.radius = 10.0f;
  spec.seed = 615415118u;
  Scene scene = base;
  const float before = StandingVolume(scene);
  const std::vector<WorldChange> plan = PlanExplosion(scene, spec);
  for (const WorldChange& c : plan) CHECK(ApplyWorldChange(&scene, c));
  const float lost = before - StandingVolume(scene);
  // Debris also holds the frame bars and parapet cells, which are not
  // obstacles: it can only exceed what the obstacles lost.
  const float debris = DebrisVolume(plan);
  CHECK(lost > 5.0f);
  CHECK(debris > lost - 0.02f * lost);
  // ... and so does the facade trim the blast strips (sills, slabs, roof dressing).
  CHECK(debris < lost + 14.0f);
  int removed = 0, live = 0;
  for (const WorldChange& c : plan) removed += c.kind == WorldChangeKind::OpeningRemoved;
  for (const FacadeOpening& o : scene.facadeOpenings) {
    if (o.dead) continue;
    ++live;
    glm::vec2 a, b;
    CHECK(FacadeOpeningEdge(scene, o, &a, &b));  // Still drawable.
  }
  CHECK(removed > 0);
  CHECK(live > 0);
  CHECK(removed + live == static_cast<int>(base.facadeOpenings.size()));
  // Every surviving frame is where it was: same edge as before the blast.
  for (size_t i = 0; i < base.facadeOpenings.size(); ++i) {
    if (scene.facadeOpenings[i].dead) continue;
    glm::vec2 a0, b0, a1, b1;
    CHECK(FacadeOpeningEdge(base, base.facadeOpenings[i], &a0, &b0));
    CHECK(FacadeOpeningEdge(scene, scene.facadeOpenings[i], &a1, &b1));
    CHECK(glm::distance(a0, a1) < 1e-4f && glm::distance(b0, b1) < 1e-4f);
  }
  // Deterministic, and it replays: codec round-trip of every change applies
  // to the same result.
  CHECK(PlanExplosion(base, spec) == plan);
  Scene replay = base;
  for (const WorldChange& c : plan) {
    std::ostringstream out;
    WriteWorldChange(out, c);
    std::istringstream in(out.str());
    WorldChange back;
    CHECK(ReadWorldChange(in, &back));
    CHECK(ApplyWorldChange(&replay, back));
  }
  CHECK(replay.obstacles.size() == scene.obstacles.size());
  CHECK(replay.walkSurfaces.size() == scene.walkSurfaces.size());
  int replayLive = 0;
  for (const FacadeOpening& o : replay.facadeOpenings) replayLive += !o.dead;
  CHECK(replayLive == live);
}

// Thick solids fracture too (in layers): an overpass pier severed by a
// blast beside it, and a solid block cratered on the face the blast hit.
void TestExplosionFracturesThickSolids() {
  Scene scene;
  scene.mapHalfExtent = 12.0f;
  Obstacle pier;
  pier.kind = ObstacleKind::Pier;
  pier.bounds = AABB{glm::vec3(-0.75f, 0.0f, -0.75f), glm::vec3(0.75f, 6.0f, 0.75f)};
  scene.obstacles.push_back(pier);
  Obstacle block;  // A solid 6 x 5 x 6 block, its near face 2.5 m from the bomb.
  block.bounds = AABB{glm::vec3(3.5f, 0.0f, -3.0f), glm::vec3(9.5f, 5.0f, 3.0f)};
  scene.obstacles.push_back(block);
  WalkSurface top;  // The block's roof.
  top.vertices = {{3.5f, 5.0f, -3.0f}, {9.5f, 5.0f, -3.0f}, {9.5f, 5.0f, 3.0f}, {3.5f, 5.0f, 3.0f}};
  scene.walkSurfaces.push_back(top);
  const glm::vec3 west(-3.0f, 1.2f, 0.0f), east(3.0f, 1.2f, 0.0f);
  CHECK(!LineOfSightClear(west, east, scene.obstacles));
  BombSpec spec;
  // Close enough that the pier's whole cross-section lies nearer the bomb
  // than any standing cell's site can be.
  spec.position = glm::vec3(1.0f, 1.2f, 0.0f);
  spec.radius = 5.0f;
  spec.seed = 5u;
  const float before = StandingVolume(scene);
  const std::vector<WorldChange> plan = PlanExplosion(scene, spec);
  int replaced = 0;
  for (const WorldChange& c : plan) {
    if (c.kind == WorldChangeKind::ObstacleReplaced) {
      ++replaced;
      CHECK(c.target == 0 || c.target == 1);
      for (const Obstacle& piece : c.pieces) {
        CHECK(piece.profile.empty());  // Plain prisms: cell footprint x layer.
        CHECK(piece.kind == scene.obstacles[c.target].kind);
      }
    }
    CHECK(ApplyWorldChange(&scene, c));
  }
  CHECK(replaced == 2);
  CHECK(scene.obstacles[0].dead && scene.obstacles[1].dead);
  // The pier is cut through at the bomb's height, standing above and below
  // (what stands, that is: the rubble may land wherever physics puts it).
  std::vector<Obstacle> standing;
  for (const Obstacle& o : scene.obstacles) {
    if (o.kind != ObstacleKind::Rubble) standing.push_back(o);
  }
  CHECK(LineOfSightClear(west, east, standing));
  bool above = false;
  for (const Obstacle& o : scene.obstacles) {
    above |= !o.dead && o.kind == ObstacleKind::Pier && o.bounds.max.y > 5.9f;
  }
  CHECK(above);
  // The block: a crater in the face, the far side untouched, and the roof
  // out of the blast's reach still whole.
  float blockLeft = 0.0f;
  for (const WorldChange& c : plan) {
    if (c.kind != WorldChangeKind::ObstacleReplaced || c.target != 1) continue;
    for (const Obstacle& piece : c.pieces) {
      blockLeft += PolygonArea(ObstacleFootprint(piece)) * (piece.bounds.max.y - piece.bounds.min.y);
    }
  }
  CHECK(blockLeft > 0.5f * 180.0f && blockLeft < 180.0f - 0.5f);
  CHECK(!LineOfSightClear(glm::vec3(3.0f, 1.2f, 0.0f), glm::vec3(10.5f, 1.2f, 0.0f),
                          scene.obstacles));
  CHECK(!scene.walkSurfaces[0].dead);
  const float lost = before - StandingVolume(scene);
  const float debris = DebrisVolume(plan);
  CHECK(lost > 1.0f);
  CHECK(std::fabs(lost - debris) < 0.02f * lost + 0.01f);
}

// A stair flight the blast reaches comes down whole, as chunks; a figure on
// it falls.
void TestExplosionBringsDownStairFlight() {
  Scene scene;
  scene.mapHalfExtent = 10.0f;
  WalkSurface stair;
  stair.stair = true;
  stair.connectsToGround = true;
  stair.vertices = {{0.0f, 0.0f, -0.6f}, {4.0f, 3.0f, -0.6f}, {4.0f, 3.0f, 0.6f}, {0.0f, 0.0f, 0.6f}};
  scene.walkSurfaces.push_back(stair);
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(3.0f, 2.25f, 0.0f);  // Three quarters up the flight.
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(-8.0f, 0.0f, -8.0f);
  scene.units.push_back(red);
  GameLogic game(scene);
  game.DebugPlaceBomb(glm::vec3(1.0f, 0.5f, 1.2f), 2.5f);
  CHECK(game.DebugDetonateBomb());
  CHECK(game.GetScene().walkSurfaces[0].dead);
  bool removed = false;
  float chunkArea = 0.0f;
  for (const WorldChange& c : game.WorldLog()) {
    removed |= c.kind == WorldChangeKind::SurfaceRemoved && c.target == 0;
    if (c.kind != WorldChangeKind::Debris) continue;
    for (const Obstacle& piece : c.pieces) chunkArea += PolygonArea(piece.footprint);
  }
  CHECK(removed);
  CHECK(std::fabs(chunkArea - 4.0f * 1.2f) < 0.1f);  // The whole flight, in pieces.
  const Unit* fallen = game.FindUnit(0);
  CHECK(fallen != nullptr);
  if (fallen) CHECK(fallen->knockdownDrop > 2.0f);
}

// A second blast throws the rubble of the first again instead of deleting it.
void TestExplosionRethrowsRubble() {
  Scene scene = BombWallScene();
  BombSpec spec;
  spec.position = glm::vec3(0.6f, 1.0f, 0.0f);
  spec.radius = 3.0f;
  spec.seed = 3u;
  for (const WorldChange& c : PlanExplosion(scene, spec)) CHECK(ApplyWorldChange(&scene, c));
  float rubbleBefore = 0.0f;
  for (const Obstacle& o : scene.obstacles) {
    if (!o.dead && o.kind == ObstacleKind::Rubble) {
      rubbleBefore += PolygonArea(o.rubble.outline) * o.rubble.thickness;
    }
  }
  CHECK(rubbleBefore > 0.1f);
  const float standingBefore = StandingVolume(scene);
  spec.seed = 4u;
  spec.position = glm::vec3(-1.5f, 0.5f, 0.5f);
  const std::vector<WorldChange> second = PlanExplosion(scene, spec);
  for (const WorldChange& c : second) CHECK(ApplyWorldChange(&scene, c));
  float rubbleLeft = 0.0f;
  for (const Obstacle& o : scene.obstacles) {
    if (!o.dead && o.kind == ObstacleKind::Rubble) {
      rubbleLeft += PolygonArea(o.rubble.outline) * o.rubble.thickness;
    }
  }
  // Second-blast debris = newly knocked-out wall + every re-thrown chunk;
  // solid rubble only ever grows (re-thrown chunks are all >= the solid size).
  const float knocked = standingBefore - StandingVolume(scene);
  CHECK(rubbleLeft > rubbleBefore - 1e-3f);
  CHECK(DebrisVolume(second) > knocked - 0.02f * knocked - 0.01f);
}

// --- Debris rigid-body simulation (issue #354) ----------------------------

DebrisBodyDesc SlabBody(glm::vec3 centre, float tiltAboutX, glm::vec3 velocity = glm::vec3(0.0f)) {
  DebrisBodyDesc b;
  b.shape.outline = {{-0.5f, -0.5f}, {0.5f, -0.5f}, {0.5f, 0.5f}, {-0.5f, 0.5f}};
  b.shape.thickness = 0.3f;
  // Local z (the thickness) points up; tilt leans it about X.
  b.shape.pose = glm::translate(glm::mat4(1.0f), centre) *
                 glm::rotate(glm::mat4(1.0f), tiltAboutX, glm::vec3(1.0f, 0.0f, 0.0f)) *
                 glm::rotate(glm::mat4(1.0f), -1.5707963f, glm::vec3(1.0f, 0.0f, 0.0f));
  b.velocity = velocity;
  return b;
}

glm::vec3 SlabUp(const DebrisKey& k) { return glm::mat3_cast(k.rotation) * glm::vec3(0.0f, 0.0f, 1.0f); }

// A slab dropped slightly crooked comes to rest lying flat on the ground,
// and a second one dropped across it lies flat on top of the first.
void TestDebrisSlabsLandFlatAndStack() {
  DebrisWorldDesc world;
  world.extent = 50.0f;
  const auto tracks = SimulateDebris(
      world, {SlabBody({0.0f, 1.0f, 0.0f}, 0.25f), SlabBody({0.15f, 2.5f, 0.05f}, 0.0f)});
  CHECK(tracks.size() == 2);
  for (const DebrisTrack& t : tracks) {
    CHECK(t.settled);
    CHECK(t.keys.size() >= 2 && t.keys.size() < 8 * 20);
    CHECK(std::fabs(std::fabs(SlabUp(t.keys.back()).y) - 1.0f) < 0.01f);  // Flat.
  }
  CHECK(std::fabs(tracks[0].keys.back().position.y - 0.15f) < 0.02f);
  CHECK(std::fabs(tracks[1].keys.back().position.y - 0.45f) < 0.03f);  // Resting on it.
  CHECK(DebrisPose(DebrisFlight{{tracks[0].keys}, true}, 0.0f) == glm::mat4(1.0f));
}

// Full collision, not a flat-landing shortcut: a slab landing on a 30 degree
// slope stays on it, tilted to match, instead of lying horizontally.
void TestDebrisRestsTiltedOnASlope() {
  DebrisWorldDesc world;
  world.extent = 50.0f;
  DebrisShape slope;
  slope.outline = {{-3.0f, -3.0f}, {3.0f, -3.0f}, {3.0f, 3.0f}, {-3.0f, 3.0f}};
  slope.thickness = 1.0f;
  const float lean = 0.5235988f;  // 30 degrees about X, local z tipped toward +Z.
  slope.pose = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.0f, 0.0f)) *
               glm::rotate(glm::mat4(1.0f), -1.5707963f + lean, glm::vec3(1.0f, 0.0f, 0.0f));
  world.statics.push_back(slope);
  const glm::vec3 normal = glm::mat3(slope.pose) * glm::vec3(0.0f, 0.0f, 1.0f);
  const auto tracks = SimulateDebris(world, {SlabBody({0.0f, 2.2f, 0.0f}, lean)});
  CHECK(tracks[0].settled);
  const DebrisKey& rest = tracks[0].keys.back();
  CHECK(glm::dot(SlabUp(rest), normal) > 0.99f);  // Lies along the slope...
  CHECK(SlabUp(rest).y < 0.95f);                  // ... not horizontal,
  CHECK(glm::dot(rest.position - glm::vec3(slope.pose[3]), normal) > 0.6f);  // ... on top of it.
}

// A chunk thrown at a figure (an immovable post) stops against it.
void TestDebrisDeflectsOffAFigure() {
  DebrisWorldDesc world;
  world.extent = 50.0f;
  DebrisShape post;
  for (int k = 0; k < 8; ++k) {
    post.outline.emplace_back(0.45f * std::cos(k * 0.7853982f), 0.45f * std::sin(k * 0.7853982f));
  }
  post.thickness = 60.0f;
  post.pose = glm::translate(glm::mat4(1.0f), glm::vec3(2.0f, 29.95f, 0.0f)) *
              glm::mat4(glm::mat3(glm::vec3(1, 0, 0), glm::vec3(0, 0, 1), glm::vec3(0, -1, 0)));
  world.statics.push_back(post);
  const auto tracks =
      SimulateDebris(world, {SlabBody({0.0f, 0.2f, 0.0f}, 0.0f, {5.0f, 0.5f, 0.0f})});
  CHECK(tracks[0].settled);
  // Its far edge cannot have passed the post's near face (x = 1.55).
  CHECK(tracks[0].keys.back().position.x + 0.5f < 1.6f);
}

// A fast chunk (0.25 m per step) cannot tunnel through a thin wall.
void TestDebrisFastChunkDoesNotTunnelThroughThinWall() {
  DebrisWorldDesc world;
  world.extent = 80.0f;
  DebrisShape wall;
  wall.outline = {{-6.0f, -3.0f}, {6.0f, -3.0f}, {6.0f, 3.0f}, {-6.0f, 3.0f}};
  wall.thickness = 0.08f;
  // Local z (thickness) along world X: a wall in the plane x = 10.
  wall.pose = glm::translate(glm::mat4(1.0f), glm::vec3(10.0f, 3.0f, 0.0f)) *
              glm::mat4(glm::mat3(glm::vec3(0, 0, -1), glm::vec3(0, 1, 0), glm::vec3(1, 0, 0)));
  world.statics.push_back(wall);
  DebrisBodyDesc shard = SlabBody({0.0f, 2.0f, 0.0f}, 0.0f, {30.0f, 1.0f, 0.0f});
  shard.shape.outline = {{-0.03f, -0.03f}, {0.03f, -0.03f}, {0.03f, 0.03f}, {-0.03f, 0.03f}};
  shard.shape.thickness = 0.05f;
  const auto tracks = SimulateDebris(world, {shard});
  float maxX = -1e9f;
  for (const DebrisKey& k : tracks[0].keys) maxX = std::max(maxX, k.position.x);
  CHECK(maxX < 10.0f && maxX > 8.5f);  // Reached the wall, never crossed it.
}

// The same input yields the same track, bit for bit (the server is the
// only place this runs, but replays and tests rely on it), and a settled pile
// ends: no body is still moving when its track stops.
void TestDebrisSimulationIsDeterministicAndSettles() {
  DebrisWorldDesc world;
  world.extent = 50.0f;
  std::vector<DebrisBodyDesc> bodies;
  for (int i = 0; i < 8; ++i) {
    bodies.push_back(SlabBody({0.15f * (i % 3), 0.5f + 0.7f * i, 0.1f * (i % 2)}, 0.3f * i,
                              {0.3f * (i % 3 - 1), 0.0f, 0.2f}));
  }
  const auto a = SimulateDebris(world, bodies);
  const auto b = SimulateDebris(world, bodies);
  CHECK(a.size() == b.size());
  for (size_t i = 0; i < a.size(); ++i) {
    CHECK(a[i].settled);
    CHECK(a[i].keys == b[i].keys);
    // No seizure: the last second of a track holds still (trimmed), and the
    // body is on or above the ground, never sunk in it.
    CHECK(a[i].keys.size() < 8 * 20);
    for (const DebrisKey& k : a[i].keys) CHECK(k.position.y > 0.1f);
  }
}

// A chunk that is still on its way down late in a blast keeps falling: the
// anti-jitter damping goes by how far a body has got, not by the clock, so
// nothing is slowed to a crawl in mid-air and left hanging there.
void TestDebrisStillFallingLateIsNotSlowed() {
  DebrisWorldDesc world;
  world.extent = 50.0f;
  // Thrown straight up hard enough to be airborne for ~5.7 s.
  const auto tracks =
      SimulateDebris(world, {SlabBody({0.0f, 1.0f, 0.0f}, 0.0f, {0.0f, 28.0f, 0.0f})}, 12.0f);
  CHECK(tracks[0].settled);
  CHECK(tracks[0].keys.back().position.y < 0.5f);
  // Free fall all the way: it is back down when gravity says so.
  const float landed = static_cast<float>(tracks[0].keys.size() - 1) * kDebrisKeyDt;
  CHECK(landed > 5.5f);
  CHECK(landed < 8.0f);
}

// Rubble blocks walking only where its body crosses the band a standing
// figure occupies: a chunk lying flat is stepped over, a slab propped above
// head height is walked under, and a leaning slab blocks a strip no wider
// than its full tilted envelope.
void TestRubbleBandFootprintClipsBody() {
  const auto slab = [](const glm::mat4& pose) {
    Obstacle o;
    o.kind = ObstacleKind::Rubble;
    o.rubble.outline = {{-1.0f, -1.0f}, {1.0f, -1.0f}, {1.0f, 1.0f}, {-1.0f, 1.0f}};
    o.rubble.thickness = 0.2f;
    o.rubble.pose = pose;
    return o;
  };
  const float lo = constants::kStepOverHeight, hi = constants::kUnitHeight;
  // Lying flat on the ground (top at 0.2): clear of the band.
  const glm::mat4 flat =
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 0.1f, 0.0f)) *
      glm::rotate(glm::mat4(1.0f), -1.5707963f, glm::vec3(1.0f, 0.0f, 0.0f));
  CHECK(RubbleBandFootprint(slab(flat), lo, hi).empty());
  // The same slab propped level above head height: walked under.
  const glm::mat4 propped =
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 2.2f, 0.0f)) *
      glm::rotate(glm::mat4(1.0f), -1.5707963f, glm::vec3(1.0f, 0.0f, 0.0f));
  CHECK(RubbleBandFootprint(slab(propped), lo, hi).empty());
  // A 4x4 slab leaning at 45 degrees, lower edge on the ground, upper edge
  // past head height: it crosses the band, but blocks only the strip between
  // the step-over toe and head clearance -- well under the full envelope's
  // floor shadow.
  const glm::mat4 leaning =
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.4142136f, 0.0f)) *
      glm::rotate(glm::mat4(1.0f), -0.7853982f, glm::vec3(1.0f, 0.0f, 0.0f));
  Obstacle lean = slab(leaning);
  lean.rubble.outline = {{-2.0f, -2.0f}, {2.0f, -2.0f}, {2.0f, 2.0f}, {-2.0f, 2.0f}};
  const std::vector<glm::vec2> band = RubbleBandFootprint(lean, lo, hi);
  CHECK(band.size() >= 3);
  DebrisFlight still;  // Two identical keys: the body never moved.
  still.keys = {DebrisKey{}, DebrisKey{}};
  const std::vector<glm::vec2> envelope = DebrisRestObstacle(lean, still).footprint;
  CHECK(PolygonArea(band) > 0.1f);
  CHECK(PolygonArea(band) < 0.75f * PolygonArea(envelope));
  // Standing upright (band crosses the body): blocks with roughly its own
  // footprint, present and sane.
  const glm::mat4 upright = glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, 1.0f, 0.0f));
  CHECK(PolygonArea(RubbleBandFootprint(slab(upright), lo, hi)) > 0.3f);
}

// A figure standing right beside the blast keeps its moves: no chunk may
// rest so close that the navmesh's padded silhouette swallows its feet, and
// the rubble that does land nearby blocks only where its body stands in the
// walk band -- so the reach field stays alive from every spot the figure
// could have been (the review screenshot had it boxed in with zero moves).
void TestFigureBesideBlastKeepsMoves() {
  const auto scanReach = [](float x, float z) {
    Scene scene;
    scene.mapHalfExtent = 20.0f;
    Obstacle wall;
    wall.bounds = AABB{glm::vec3(-0.15f, 0.0f, -12.0f), glm::vec3(0.15f, 3.0f, 12.0f)};
    wall.kind = ObstacleKind::Wall;
    scene.obstacles.push_back(wall);
    Unit blue;
    blue.id = 0;
    blue.team = Team::Blue;
    blue.position = glm::vec3(x, 0.0f, z);
    scene.units.push_back(blue);
    GameLogic game(scene);
    game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
    CHECK(game.DebugDetonateBomb());
    const Unit& mover = game.GetScene().units[0];
    NavMesh nav;
    NavRegion region;
    const float reach = mover.MoveBudget() + 2.0f * constants::kAgentRadius;
    region.xMin = std::max(-scene.mapHalfExtent, mover.position.x - reach);
    region.xMax = std::min(scene.mapHalfExtent, mover.position.x + reach);
    region.zMin = std::max(-scene.mapHalfExtent, mover.position.z - reach);
    region.zMax = std::min(scene.mapHalfExtent, mover.position.z + reach);
    const Scene& after = game.GetScene();
    nav.Build(after.obstacles, region, constants::kAgentRadius, &after.ground,
              &after.walkSurfaces, &after.terrainTunnels);
    CHECK(nav.IsWalkable(mover.position.x, mover.position.z));
    const ReachField f = nav.ComputeReachField(mover.position, mover.MoveBudget());
    int reachable = 0;
    for (const float d : f.dist) {
      if (d < 1e29f) ++reachable;
    }
    return reachable;
  };
  // Positions flanking the blast at 0.6..1.5 m off the wall; before the fix
  // two of these had their start swallowed (no moves at all) and two more
  // were ringed in with 2-3 reachable nodes.
  CHECK(scanReach(0.8f, 0.75f) > 1000);
  CHECK(scanReach(1.5f, -1.5f) > 1000);
  CHECK(scanReach(0.8f, -0.75f) > 1000);
  CHECK(scanReach(1.0f, 0.0f) > 1000);
}

// A sloped-top massing detail (an overpass deck rail) cut by cells keeps its
// slope on the pieces left standing.
void TestMassingCutKeepsSlopedTop() {
  Scene scene;
  MassingDetail rail;
  rail.kind = MassingDetail::Kind::DeckRail;
  rail.footprint = {{0.0f, 0.0f}, {8.0f, 0.0f}, {8.0f, 0.3f}, {0.0f, 0.3f}};
  rail.y0 = 2.0f;
  rail.y1 = 5.0f;
  rail.top = {{0.0f, 3.0f, 0.0f}, {8.0f, 5.0f, 0.0f}, {8.0f, 5.0f, 0.3f}, {0.0f, 3.0f, 0.3f}};
  rail.depth = 1.0f;
  scene.massing.push_back(rail);
  WorldChange cut;
  cut.kind = WorldChangeKind::MassingCut;
  cut.target = 0;
  Obstacle left, right;
  left.footprint = {{0.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 0.3f}, {0.0f, 0.3f}};
  right.footprint = {{6.0f, 0.0f}, {8.0f, 0.0f}, {8.0f, 0.3f}, {6.0f, 0.3f}};
  cut.pieces = {left, right};
  CHECK(ApplyWorldChange(&scene, cut));
  CHECK(scene.massing[0].dead);
  CHECK(scene.massing.size() == 3);
  if (scene.massing.size() != 3) return;
  for (size_t i = 1; i < 3; ++i) {
    const MassingDetail& piece = scene.massing[i];
    CHECK(piece.kind == MassingDetail::Kind::DeckRail);
    CHECK(piece.top.size() >= 3);
    CHECK(piece.depth == 1.0f);
    for (const glm::vec3& v : piece.top) {
      CHECK(std::fabs(v.y - (3.0f + 0.25f * v.x)) < 1e-3f);  // On the rail's slope.
    }
  }
}

// Issue #291: a figure already on a cover tile when fired on holds it (its
// remaining move is cut) instead of running out.
void TestTakeCoverStopsMoverAlreadyOnCover() {
  GameLogic game(LowBarrierDuelScene());
  game.SetReactions(0, Reactions{false, false, true});
  game.SetReactions(1, Reactions::Passive());
  game.SetShotRollSource([] { return 0.999f; });
  // Blue starts on the cover band and plans to walk out along it into the
  // open (past the barrier's end). Red again fires from the open south.
  Unit* red = game.FindUnit(1);
  red->position = glm::vec3(0.0f, 0.0f, -10.0f);
  red->SetFacingYaw(1.5707963f);
  Unit* blue = game.FindUnit(0);
  blue->position = glm::vec3(0.0f, 0.0f, 3.5f);
  PlanMove(game, 0, glm::vec3(10.0f, 0.0f, 3.5f));
  game.ClickUnit(1, Team::Red);
  game.ChooseShoot();
  game.ClickUnit(0, Team::Red);
  game.CommitRound();
  RunRound(game);
  CHECK(game.FindUnit(0)->alive);
  // Stopped where the trigger caught it, still on the cover band, well
  // short of the planned destination.
  const glm::vec3 end = game.FindUnit(0)->position;
  CHECK(end.x < 5.0f);
  CHECK(ClassifyCover(game.SightObstacles(), end).kind != CoverKind::None);
}

// Issue #291: the peek plan, beat state and the figure's reactions survive
// the snapshot text round trip (follower mirroring / plan import).
void TestPeekPlanAndReactionsSnapshotRoundTrip() {
  GameLogic game(PeekCornerScene());
  game.SetReactions(0, Reactions{true, false, true});
  game.ClickUnit(0, Team::Blue);
  game.ChoosePeek(0);
  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  GameLogic mirror(PeekCornerScene());
  CHECK(mirror.ImportState(snap));
  CHECK(mirror.FindUnit(0)->plan.type == PlannedActionType::Peek);
  CHECK(mirror.FindUnit(0)->plan.peekSide == 0);
  CHECK(mirror.ReactionsOf(0) == game.ReactionsOf(0));
  CHECK(mirror.ReactionsOf(0).takeCover);

  // Mid-peek, the beat state mirrors too: the follower computes the same
  // lean offsets (sim-visible exposure) and draws the same twist/lean.
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.CommitRound();
  for (int i = 0; i < 50; ++i) game.Update(0.02f);
  CHECK(game.FindUnit(0)->peekElapsed > 0.0f);
  CHECK(game.FindUnit(0)->peekLean > 0.0f);
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  CHECK(mirror.ImportState(snap));
  CHECK(std::fabs(mirror.FindUnit(0)->peekElapsed - game.FindUnit(0)->peekElapsed) < 1e-4f);
  CHECK(std::fabs(mirror.FindUnit(0)->peekYaw - game.FindUnit(0)->peekYaw) < 1e-4f);
  CHECK(std::fabs(mirror.FindUnit(0)->peekLean - game.FindUnit(0)->peekLean) < 1e-4f);
  CHECK(std::fabs(mirror.FindUnit(0)->peekLegYaw - game.FindUnit(0)->peekLegYaw) < 1e-4f);
  CHECK(std::fabs(mirror.FindUnit(0)->peekWallYaw - game.FindUnit(0)->peekWallYaw) < 1e-4f);
  CHECK(glm::distance(mirror.FindUnit(0)->PeekLeanOffset(), game.FindUnit(0)->PeekLeanOffset()) <
        1e-4f);
  CHECK(glm::distance(mirror.FindUnit(0)->position, game.FindUnit(0)->position) < 1e-4f);
}

void TestArmedBombDetonatesMidRound() {
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  // Blue walks 10 units (2.5 s), red passes; the bomb is armed for t = 1 s.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-4.0f, 0.0f, 6.0f), Team::Blue);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(game.DebugArmBomb(1.0f));
  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.WorldLog().empty());  // Not yet: armed, not detonated.
  int guard = 0;
  while (game.Mode() == InputMode::Executing && ++guard < 1000) game.Update(0.05f);
  CHECK(!game.WorldLog().empty());
  const WorldChange& first = game.WorldLog().front();
  CHECK(first.round == 1);
  CHECK(first.at >= 1.0f && first.at <= 1.1f);  // Stamped at the armed moment.
  CHECK(!game.GetDebugBomb().has_value());
}

// A blast inside a round is timed by the round clock alone: the frame it goes
// off shows the launch pose, and a replay sitting on any recorded frame --
// that first one included -- holds the chunks still.
void TestDebrisFollowsRoundClock() {
  GameLogic game(BombWallScene());
  game.SetMatchSeed(7u);
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(game.DebugArmBomb(0.9f));
  TurnTimeline timeline;
  timeline.Observe(game, 0.0f);
  game.CommitRound();
  const auto debris = [](const GameLogic& g) -> const WorldChange* {
    for (const WorldChange& c : g.WorldLog()) {
      if (c.kind == WorldChangeKind::Debris) return &c;
    }
    return nullptr;
  };
  const auto age = [&](const GameLogic& g) {
    return DebrisRoundAge(*debris(g), g.RoundNumber(), g.Mode() == InputMode::Executing,
                          g.ExecutionElapsed());
  };
  bool sawLaunch = false;
  int guard = 0;
  while (game.Mode() == InputMode::Executing && ++guard < 1000) {
    game.Update(1.0f / 60.0f);
    timeline.Observe(game, 1.0f / 60.0f);
    if (debris(game) && !sawLaunch) {
      sawLaunch = true;
      CHECK(age(game) == 0.0f);  // The tick it goes off: nothing has moved yet.
    }
  }
  CHECK(sawLaunch);
  if (!sawLaunch) return;
  // After the round the flight is frozen where the turn ended...
  const float at = debris(game)->at;
  CHECK(std::fabs(age(game) - (constants::kRoundDuration - at)) < 0.05f);
  CHECK(age(game) == age(game));
  // ...and every recorded frame of the replay has one fixed age.
  TimelinePlayback playback;
  bool sawReplayLaunch = false;
  float last = -1.0f;
  for (size_t f = 0; f < timeline.FrameCount(); ++f) {
    CHECK(playback.SeekFrame(timeline, game, f));
    if (!debris(playback.Game())) continue;
    const float a = age(playback.Game());
    CHECK(a >= 0.0f && a == age(playback.Game()));
    if (!sawReplayLaunch) CHECK(a < 2.0f * TurnTimeline::kCaptureInterval);
    sawReplayLaunch = true;
    CHECK(a >= last);
    last = a;
  }
  CHECK(sawReplayLaunch);
  // A detonation outside a round has no round clock.
  WorldChange loose = *debris(game);
  loose.at = 0.0f;
  CHECK(DebrisRoundAge(loose, 2, false, 0.0f) < 0.0f);
}

// A hand-authored falling slab: a 1.2 x 1.2 x 0.6 box dropped straight down
// to come to rest centred on `rest` (0.3 above the ground), its flight
// lasting `duration` seconds from a blast `at` seconds into round 1.
WorldChange FallingSlabChange(const glm::vec3& rest, float at, float duration) {
  WorldChange c;
  c.id = 0;
  c.round = 1;
  c.at = at;
  c.kind = WorldChangeKind::Debris;
  Obstacle piece;
  piece.footprint = {{rest.x - 0.6f, rest.z - 0.6f},
                     {rest.x + 0.6f, rest.z - 0.6f},
                     {rest.x + 0.6f, rest.z + 0.6f},
                     {rest.x - 0.6f, rest.z + 0.6f}};
  constexpr float kLaunchBottom = 4.0f;
  piece.bounds = AABB{glm::vec3(rest.x - 0.6f, kLaunchBottom, rest.z - 0.6f),
                      glm::vec3(rest.x + 0.6f, kLaunchBottom + 0.6f, rest.z + 0.6f)};
  DebrisFlight flight;
  flight.solid = true;
  const int segments = std::max(1, static_cast<int>(std::lround(duration / kDebrisKeyDt)));
  const glm::vec3 from(rest.x, kLaunchBottom + 0.3f, rest.z);
  const glm::vec3 to(rest.x, 0.3f, rest.z);
  for (int k = 0; k <= segments; ++k) {
    DebrisKey key;
    key.position = glm::mix(from, to, static_cast<float>(k) / static_cast<float>(segments));
    flight.keys.push_back(key);
  }
  c.pieces = {piece};
  c.flights = {flight};
  return c;
}

// While a chunk is still in flight, its future landing spot neither blocks
// planning (the waypoint is reachable) nor previews itself through the
// sight obstacles; once it has actually landed, it does both.
void TestAirborneDebrisNeitherBlocksNorPreviews() {
  GameLogic game(BombWallScene());
  const glm::vec3 spot(-4.0f, 0.0f, 3.0f);
  // Lands 6 s after a blast at 0.5 s into round 1: 1.5 s into round 2.
  CHECK(game.AcceptWorldChange(FallingSlabChange(spot, 0.5f, 6.0f)));
  const auto rubbleInSight = [&game]() {
    for (const Obstacle& o : game.SightObstacles()) {
      if (!o.dead && o.kind == ObstacleKind::Rubble) return true;
    }
    return false;
  };
  const auto clickDistance = [&game, &spot]() {
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    game.ClickGround(spot, Team::Blue);
    const float d = glm::distance(glm::vec2(game.MoveChainEnd().x, game.MoveChainEnd().z),
                                  glm::vec2(spot.x, spot.z));
    game.CancelAction();  // Back to the action menu...
    game.CancelAction();  // ...and to no selection.
    return d;
  };
  const auto passRound = [&game]() {
    game.ClickUnit(0, Team::Blue);
    game.ChoosePass();
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    CHECK(game.CanCommitRound());
    game.CommitRound();
    int guard = 0;
    while (game.Mode() == InputMode::Executing && ++guard < 1000) game.Update(0.05f);
  };
  // The rubble rest obstacle is in the scene from the apply on (dormant)...
  bool sceneHasRubble = false;
  for (const Obstacle& o : game.GetScene().obstacles) {
    sceneHasRubble |= !o.dead && o.kind == ObstacleKind::Rubble;
  }
  CHECK(sceneHasRubble);
  // ...but round 1 planning sees and routes through the landing spot.
  CHECK(!rubbleInSight());
  CHECK(clickDistance() < 0.2f);
  passRound();
  // Round 2 planning: the chunk hangs frozen mid-flight; still open.
  CHECK(game.RoundNumber() == 2);
  CHECK(!rubbleInSight());
  CHECK(clickDistance() < 0.2f);
  passRound();
  // It landed 1.5 s into round 2: round 3 planning routes around it and the
  // sight obstacles carry it.
  CHECK(game.RoundNumber() == 3);
  CHECK(rubbleInSight());
  CHECK(clickDistance() > 0.4f);
}

// A figure sent through a chunk's landing spot is the player's own gamble:
// the chunk comes down on it and kills it.
void TestFallingChunkCrushesFigureInItsPath() {
  GameLogic game(BombWallScene());
  const glm::vec3 spot(-4.0f, 0.0f, 3.0f);
  // Lands 2 s after a blast at 0.5 s into round 1, i.e. mid-round.
  CHECK(game.AcceptWorldChange(FallingSlabChange(spot, 0.5f, 2.0f)));
  // Blue walks onto the landing spot (reachable: the chunk is airborne)
  // and stands there; red passes.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(spot, Team::Blue);
  CHECK(glm::distance(game.MoveChainEnd(), spot) < 0.2f);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  int guard = 0;
  bool blueAliveAtStart = false;
  while (game.Mode() == InputMode::Executing && ++guard < 1000) {
    if (game.ExecutionElapsed() < 0.4f) blueAliveAtStart |= game.GetScene().units[0].alive;
    game.Update(0.05f);
  }
  CHECK(blueAliveAtStart);                     // Walked in unharmed...
  CHECK(!game.GetScene().units[0].alive);      // ...and the slab came down on it.
  CHECK(game.GetScene().units[1].alive);
}

// A hand-authored chunk like FallingSlabChange's, but thrown along a straight
// line from `from` to `to` (its centre) over `duration` seconds.
WorldChange ThrownSlabChange(const glm::vec3& from, const glm::vec3& to, float at,
                             float duration) {
  WorldChange c = FallingSlabChange(glm::vec3(from.x, 0.0f, from.z), at, duration);
  Obstacle& piece = c.pieces[0];
  piece.footprint = {{from.x - 0.6f, from.z - 0.6f},
                     {from.x + 0.6f, from.z - 0.6f},
                     {from.x + 0.6f, from.z + 0.6f},
                     {from.x - 0.6f, from.z + 0.6f}};
  piece.bounds = AABB{glm::vec3(from.x - 0.6f, from.y - 0.3f, from.z - 0.6f),
                      glm::vec3(from.x + 0.6f, from.y + 0.3f, from.z + 0.6f)};
  DebrisFlight& flight = c.flights[0];
  const int segments = std::max(1, static_cast<int>(std::lround(duration / kDebrisKeyDt)));
  flight.keys.clear();
  for (int k = 0; k <= segments; ++k) {
    DebrisKey key;
    key.position = glm::mix(from, to, static_cast<float>(k) / static_cast<float>(segments));
    flight.keys.push_back(key);
  }
  return c;
}

// Issue #527: Blue walks north along x = -4 from z = -4 to z = 6 (4 m/s).
// Red passes behind the wall. Returns the game after the round, with
// `zAtBlast` the figure's z when the round clock reached `blastAt`.
GameLogic RunDebrisWalk(const WorldChange& change, float blastAt, float* zAtBlast) {
  Scene scene = BombWallScene();
  scene.units[0].position = glm::vec3(-4.0f, 0.0f, -4.0f);
  scene.units[0].facingYaw = 0.5f * kPi;  // Already facing up the path.
  GameLogic game(scene);
  CHECK(game.AcceptWorldChange(change));
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(glm::vec3(-4.0f, 0.0f, 6.0f), Team::Blue);
  CHECK(glm::distance(game.MoveChainEnd(), glm::vec3(-4.0f, 0.0f, 6.0f)) < 0.2f);
  game.FinishMovePlan();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  int guard = 0;
  *zAtBlast = 1e9f;
  while (game.Mode() == InputMode::Executing && ++guard < 1000) {
    game.Update(0.05f);
    if (*zAtBlast > 1e8f && game.ExecutionElapsed() >= blastAt) {
      *zAtBlast = game.GetScene().units[0].position.z;
    }
  }
  return game;
}

// A chunk that falls in plain view onto the stretch of path the figure is
// about to cross: unchecked, the figure would be under it as it comes down
// (centre at z = 3, below head height from 1.44 s on, when the walk puts the
// figure at z = 1.8..3.9 over 1.45..1.98 s). It stops short instead,
// survives, and the rest of the move is dropped.
void TestMoverStopsBeforeVisibleFallingChunk() {
  float zAtBlast = 0.0f;
  GameLogic game = RunDebrisWalk(FallingSlabChange(glm::vec3(-4.0f, 0.0f, 3.0f), 1.0f, 0.8f),
                                 1.0f, &zAtBlast);
  const Unit& blue = game.GetScene().units[0];
  CHECK(zAtBlast > -0.5f && zAtBlast < 0.5f);  // Still walking when it was thrown.
  CHECK(blue.alive);
  CHECK(blue.position.z < 1.6f);  // Short of the chunk's near face (z = 2.4).
  CHECK(blue.position.z > -1.0f);
  CHECK(std::abs(blue.position.x + 4.0f) < 0.05f);
  CHECK(game.GetScene().units[1].alive);
}

// The same walk with a chunk the figure cannot see: thrown along the path
// from behind it, faster than it walks. Nothing changes -- it keeps walking
// and the chunk runs it down.
void TestMoverIgnoresDebrisOutOfSight() {
  float zAtBlast = 0.0f;
  GameLogic game = RunDebrisWalk(ThrownSlabChange(glm::vec3(-4.0f, 0.9f, -7.0f),
                                                  glm::vec3(-4.0f, 0.9f, 7.0f), 1.0f, 1.4f),
                                 1.0f, &zAtBlast);
  CHECK(zAtBlast > -0.5f && zAtBlast < 0.5f);
  const Unit& blue = game.GetScene().units[0];
  CHECK(!blue.alive);
  CHECK(blue.position.z > 3.0f);  // Kept walking until the chunk caught it.
}

// Cosmetic litter is no obstacle: the same visible fall, demoted to litter
// too small to hurt, does not stop the walk.
void TestMoverIgnoresVisibleLitter() {
  WorldChange change = FallingSlabChange(glm::vec3(-4.0f, 0.0f, 3.0f), 1.0f, 0.8f);
  change.flights[0].solid = false;
  change.pieces[0].footprint = {{-4.14f, 2.86f}, {-3.86f, 2.86f}, {-3.86f, 3.14f}, {-4.14f, 3.14f}};
  change.pieces[0].bounds.min.x = -4.14f;
  change.pieces[0].bounds.max.x = -3.86f;
  change.pieces[0].bounds.min.z = 2.86f;
  change.pieces[0].bounds.max.z = 3.14f;
  float zAtBlast = 0.0f;
  GameLogic game = RunDebrisWalk(change, 1.0f, &zAtBlast);
  const Unit& blue = game.GetScene().units[0];
  CHECK(blue.alive);
  CHECK(blue.position.z > 5.8f);  // Walked the whole way.
}

// A figure leaning on a thin wall (rail, deck edge) has its gun tip 0.3 aside
// poked through it; the shot must still leave from the body side.
void TestShotLeavesFromBodyWhenMuzzlePokesThroughLeanedWall() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  // Thin wall along X just right of the figure (+Z), 0.1 thick, 2 tall.
  scene.obstacles.push_back(
      Obstacle{AABB{glm::vec3(-5.0f, 0.0f, 0.15f), glm::vec3(15.0f, 2.0f, 0.25f)}});
  Unit shooter;
  shooter.id = 0;
  shooter.team = Team::Blue;
  shooter.position = glm::vec3(0.0f, 0.0f, 0.05f);
  shooter.facingYaw = 0.0f;
  Unit target;
  target.id = 1;
  target.team = Team::Red;
  target.position = glm::vec3(10.0f, 0.0f, 0.05f);
  scene.units = {shooter, target};
  GameLogic game(scene);
  const Unit* s = game.FindUnit(0);
  const glm::vec3 aim = game.FindUnit(1)->TorsoAimPosition();
  const Unit aimed = *s;  // Already facing the target (+X).
  const glm::vec3 origin = game.ShotOrigin(aimed);
  CHECK(!LineOfSightClear(aimed.MuzzlePosition(), aim, scene.obstacles));  // The old origin.
  CHECK(LineOfSightClear(origin, aim, scene.obstacles));
}

// ---------------------------------------------------------------------------
// Destruction II (issue #351): support solve, structural collapse, rubble.

// Hand-built enterable building for the support solve: one wall piece per
// footprint edge per 3 m storey (thickness 0.3), a ceiling slab under every
// upper floor plus the floor surface itself, and a roof slab.
struct TestBuilding {
  int building = -1;
  std::vector<std::vector<int>> walls;  // walls[storey][edge] obstacle index.
  std::vector<int> ceilings;            // Ceiling slab per upper floor.
  std::vector<int> floorSurfaces;       // Walk surface per upper floor.
  int roof = -1;
};

TestBuilding AppendTestBuilding(Scene* scene, glm::vec2 c, float half, int storeys) {
  TestBuilding out;
  out.building = static_cast<int>(scene->buildings.size());
  Building b;
  b.enterable = true;
  b.floorCount = storeys;
  b.groundFloorHeight = 3.0f;
  b.floorHeight = 3.0f;
  b.baseY = 0.0f;
  for (int f = 0; f < storeys; ++f) b.floors.push_back({3.0f * f, 3.0f * (f + 1)});
  const glm::vec2 fp[4] = {{c.x - half, c.y - half},
                           {c.x + half, c.y - half},
                           {c.x + half, c.y + half},
                           {c.x - half, c.y + half}};
  const auto fitBounds = [](Obstacle* o, float y0, float y1) {
    o->bounds.min = glm::vec3(1e30f, y0, 1e30f);
    o->bounds.max = glm::vec3(-1e30f, y1, -1e30f);
    for (const glm::vec2& v : o->footprint) {
      o->bounds.min.x = std::min(o->bounds.min.x, v.x);
      o->bounds.max.x = std::max(o->bounds.max.x, v.x);
      o->bounds.min.z = std::min(o->bounds.min.z, v.y);
      o->bounds.max.z = std::max(o->bounds.max.z, v.y);
    }
  };
  constexpr float kT = 0.3f;  // Wall thickness.
  out.walls.resize(storeys);
  for (int f = 0; f < storeys; ++f) {
    for (int e = 0; e < 4; ++e) {
      const glm::vec2 a = fp[e], q = fp[(e + 1) % 4];
      const glm::vec2 d = glm::normalize(q - a);
      const glm::vec2 in(-d.y, d.x);
      Obstacle wall;
      wall.kind = ObstacleKind::Wall;
      wall.building = out.building;
      wall.footprint = {a, q, q + in * kT, a + in * kT};
      fitBounds(&wall, 3.0f * f, 3.0f * (f + 1));
      scene->obstacles.push_back(std::move(wall));
      out.walls[f].push_back(static_cast<int>(scene->obstacles.size()) - 1);
    }
  }
  for (int f = 1; f < storeys; ++f) {
    const float y = 3.0f * f;
    Obstacle slab;
    slab.building = out.building;
    slab.footprint = {fp[0], fp[1], fp[2], fp[3]};
    fitBounds(&slab, y - 0.5f, y - 0.01f);
    scene->obstacles.push_back(std::move(slab));
    out.ceilings.push_back(static_cast<int>(scene->obstacles.size()) - 1);
    const float inset = 0.55f;
    WalkSurface floor;
    floor.building = out.building;
    floor.vertices = {{c.x - half + inset, y, c.y - half + inset},
                      {c.x + half - inset, y, c.y - half + inset},
                      {c.x + half - inset, y, c.y + half - inset},
                      {c.x - half + inset, y, c.y + half - inset}};
    scene->walkSurfaces.push_back(std::move(floor));
    const int surface = static_cast<int>(scene->walkSurfaces.size()) - 1;
    out.floorSurfaces.push_back(surface);
    b.floorSurfaces.push_back(surface);
  }
  Obstacle roof;
  roof.building = out.building;
  roof.footprint = {fp[0], fp[1], fp[2], fp[3]};
  fitBounds(&roof, 3.0f * storeys - 0.3f, 3.0f * storeys);
  scene->obstacles.push_back(std::move(roof));
  out.roof = static_cast<int>(scene->obstacles.size()) - 1;
  b.obstacle = out.roof;
  scene->buildings.push_back(std::move(b));
  return out;
}

// All-zero heightfield over the playable square, so collapse can mound
// rubble into the ground.
void AddFlatGround(Scene* scene) {
  HeightField& g = scene->ground;
  g.minX = g.minZ = -scene->mapHalfExtent;
  g.step = 1.0f;
  g.nx = g.nz = static_cast<int>(2.0f * scene->mapHalfExtent) + 1;
  g.heights.assign(static_cast<size_t>(g.nx) * g.nz, 0.0f);
}

void AddFarUnits(Scene* scene) {
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(-14.0f, 0.0f, -14.0f);
  scene->units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(14.0f, 0.0f, 14.0f);
  scene->units.push_back(red);
}

template <typename T>
bool Contains(const std::vector<T>& v, const T& value) {
  return std::find(v.begin(), v.end(), value) != v.end();
}

// The building is one material with no load-bearing members: it stands as
// long as columns remain around what they hold, and what is left hanging off
// one wall breaks off. One missing ground wall changes nothing, nor do two
// opposite ones (the floors still span between the two standing); with three
// gone the upper storey overhangs the only wall left and comes off -- all of
// it but the upper wall that still stands on that one.
void TestSupportSolveDetachesExpectedCluster() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 2);
  AddFarUnits(&scene);
  CHECK(SolveSupport(scene).empty());

  WorldChange gone;
  gone.kind = WorldChangeKind::ObstacleRemoved;
  gone.target = tb.walls[0][0];
  CHECK(ApplyWorldChange(&scene, gone));
  // One of four ground walls gone: the wall above the gap hangs between its
  // side neighbours.
  CHECK(SolveSupport(scene).empty());

  gone.target = tb.walls[0][2];
  CHECK(ApplyWorldChange(&scene, gone));
  // The opposite one too: everything above still spans the two left.
  CHECK(SolveSupport(scene).empty());

  gone.target = tb.walls[0][1];
  CHECK(ApplyWorldChange(&scene, gone));
  // Three gone: the upper storey hangs off the one wall left (edge 3, the
  // x = -3 face) and breaks off.
  const std::vector<SupportCluster> clusters = SolveSupport(scene);
  CHECK(clusters.size() == 1);
  if (clusters.size() != 1) return;
  const SupportCluster& cluster = clusters[0];
  CHECK(cluster.building == tb.building);
  CHECK(cluster.obstacles.size() == 5);  // 3 upper walls + ceiling + roof.
  for (const int e : {0, 1, 2}) CHECK(Contains(cluster.obstacles, tb.walls[1][e]));
  CHECK(Contains(cluster.obstacles, tb.ceilings[0]));
  CHECK(Contains(cluster.obstacles, tb.roof));
  CHECK(cluster.surfaces == std::vector<int>{tb.floorSurfaces[0]});
  CHECK(cluster.mass > 5.0f);
  CHECK(std::fabs(cluster.center.x) < 0.8f && std::fabs(cluster.center.z) < 0.8f);
  CHECK(cluster.center.y > 2.0f && cluster.center.y < 6.5f);
  // The hinge runs along the surviving wall.
  CHECK(glm::distance(cluster.hingeA, cluster.hingeB) > 3.0f);
  CHECK(std::fabs(cluster.hingeA.x + 2.85f) < 0.2f);
  CHECK(std::fabs(cluster.hingeB.x + 2.85f) < 0.2f);
  // That wall and the upper wall standing on it stay put.
  CHECK(!Contains(cluster.obstacles, tb.walls[0][3]));
  CHECK(!Contains(cluster.obstacles, tb.walls[1][3]));
}

// Two slender corner stubs are no footing (issue #445): with the ground
// floor blown out except a small stub at each end of one edge, the upper
// storey must not span between them -- the stubs' group falls short of
// kMinBearingArea, so they feed no hull and everything above comes down.
// (With full walls in their place -- the opposite-walls case above -- the
// same span legitimately holds.)
void TestSupportSlenderStubsCarryNothing() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 2);
  AddFarUnits(&scene);

  // Blow out every ground wall, then stand a 0.5 m-wide full-height stub at
  // each end of edge 0 (y = 0..3, like fracture remnants at the corners).
  WorldChange gone;
  gone.kind = WorldChangeKind::ObstacleRemoved;
  for (const int e : {0, 1, 2, 3}) {
    gone.target = tb.walls[0][e];
    CHECK(ApplyWorldChange(&scene, gone));
  }
  const auto addStub = [&](float x0, float x1) {
    Obstacle stub;
    stub.kind = ObstacleKind::Wall;
    stub.building = tb.building;
    stub.footprint = {{x0, -3.0f}, {x1, -3.0f}, {x1, -2.7f}, {x0, -2.7f}};
    stub.bounds.min = glm::vec3(x0, 0.0f, -3.0f);
    stub.bounds.max = glm::vec3(x1, 3.0f, -2.7f);
    scene.obstacles.push_back(std::move(stub));
  };
  addStub(-3.0f, -2.5f);
  addStub(2.5f, 3.0f);

  const std::vector<SupportCluster> clusters = SolveSupport(scene);
  CHECK(clusters.size() == 1);
  if (clusters.size() != 1) return;
  // The whole upper storey detaches: 4 upper walls, ceiling, roof, floor.
  const SupportCluster& cluster = clusters[0];
  CHECK(cluster.obstacles.size() == 6);
  for (const int e : {0, 1, 2, 3}) CHECK(Contains(cluster.obstacles, tb.walls[1][e]));
  CHECK(Contains(cluster.obstacles, tb.ceilings[0]));
  CHECK(Contains(cluster.obstacles, tb.roof));
  CHECK(cluster.surfaces == std::vector<int>{tb.floorSurfaces[0]});
  // The anchored stubs themselves keep standing.
  const int stubA = static_cast<int>(scene.obstacles.size()) - 2;
  const int stubB = static_cast<int>(scene.obstacles.size()) - 1;
  CHECK(!Contains(cluster.obstacles, stubA));
  CHECK(!Contains(cluster.obstacles, stubB));
}

// An undamaged building never sheds anything: every generated building of a
// whole city map -- on flat lots and at the lip of terrain slopes alike --
// solves to no unsupported cluster.
void TestSupportSolveHoldsIntactCity() {
  const Scene scene = GenerateUrbanMap(1);
  CHECK(scene.buildings.size() > 50);
  CHECK(SolveSupport(scene).empty());
}

// What breaks off comes down as torn chunks, never as the clean panels it
// was built from: the cluster above (three intact walls and two intact
// slabs) sheds many convex cells, none of them a whole wall or slab.
void TestCollapseShattersIntactPanels() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  AddFlatGround(&scene);
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 2);
  AddFarUnits(&scene);
  BombSpec bomb;
  bomb.position = glm::vec3(0.0f, 1.2f, 0.0f);
  bomb.radius = 5.5f;
  bomb.seed = ExplosionSeed(11u, 1, 0);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  Scene after = scene;
  for (const WorldChange& c : plan) CHECK(ApplyWorldChange(&after, c));
  CHECK(after.obstacles[tb.roof].dead);
  size_t pieces = 0;
  float biggest = 0.0f;
  for (const WorldChange& c : plan) {
    if (c.kind != WorldChangeKind::Debris) continue;
    for (const Obstacle& piece : c.pieces) {
      DebrisShape shape;
      if (!DebrisPieceShape(piece, &shape)) continue;
      ++pieces;
      biggest = std::max(biggest, PolygonArea(shape.outline));
    }
  }
  CHECK(pieces > 60);
  // A whole wall is 18 m^2 and a slab 36 m^2; no chunk is even half a wall.
  if (biggest >= 9.0f) std::printf("biggest chunk %.2f of %zu\n", biggest, pieces);
  CHECK(biggest < 9.0f);
}

// Blasting out the ground floor brings the upper storeys down: floors leave
// navigation, a figure standing on one falls with it, and a follower
// importing the state agrees bit for bit.
void TestCollapseKillsFigureOnUpperFloor() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  AddFlatGround(&scene);
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 2);
  AddFarUnits(&scene);
  scene.units[0].position = glm::vec3(1.2f, 3.0f, 1.2f);  // On the upper floor.
  GameLogic game(scene);
  game.SetMatchSeed(11u);
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.2f, 0.0f), 5.5f);
  CHECK(game.DebugDetonateBomb());
  const Scene& after = game.GetScene();
  CHECK(!after.units[0].alive);  // Its floor fell: the figure fell with it.
  CHECK(after.units[1].alive);
  for (const int s : tb.floorSurfaces) CHECK(after.walkSurfaces[s].dead);
  CHECK(after.obstacles[tb.roof].dead);
  bool sawDebris = false;
  for (const WorldChange& c : game.WorldLog()) {
    sawDebris |= c.kind == WorldChangeKind::Debris && !c.pieces.empty();
  }
  CHECK(sawDebris);
  GameLogic follower(scene);
  CHECK(follower.ImportState(game.ExportState()));
  CHECK(follower.StateHash() == game.StateHash());
}

// With no one in the way, the pile becomes a low walkable mound plus a few
// cover prisms, and the zipline that ended on the lost roof is removed.
void TestCollapseLeavesMoundCoverAndTakesZipline() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  AddFlatGround(&scene);
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  AddFarUnits(&scene);
  scene.ziplines.push_back(Zipline{glm::vec3(8.0f, 0.0f, 8.0f), glm::vec3(0.0f, 9.05f, 0.0f)});
  GameLogic game(scene);
  game.SetMatchSeed(11u);
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.2f, 0.0f), 5.5f);
  CHECK(game.DebugDetonateBomb());
  const Scene& after = game.GetScene();
  CHECK(after.obstacles[tb.roof].dead);
  bool sawDebris = false, sawMound = false, sawZipline = false;
  for (const WorldChange& c : game.WorldLog()) {
    sawDebris |= c.kind == WorldChangeKind::Debris && !c.pieces.empty();
    sawMound |= c.kind == WorldChangeKind::HeightPatch && c.delta > 0.0f;
    sawZipline |= c.kind == WorldChangeKind::ZiplineRemoved && c.target == 0;
  }
  CHECK(sawDebris);
  CHECK(sawMound);
  CHECK(sawZipline);
  CHECK(after.ziplines[0].dead);
  CHECK(after.ground.HeightAt(0.0f, 0.0f) > 0.1f);  // The mound where it stood.
  size_t cover = 0;
  for (const Obstacle& o : after.obstacles) {
    cover += !o.dead && o.kind == ObstacleKind::Rubble;
  }
  CHECK(cover > 0);  // A few chunks stay standing cover.
  CHECK(StandingVolume(after) < 0.55f * StandingVolume(scene));
  // Replays rebuild the same world: the plan is a pure function of the scene.
  GameLogic again(scene);
  again.SetMatchSeed(11u);
  again.DebugPlaceBomb(glm::vec3(0.0f, 1.2f, 0.0f), 5.5f);
  CHECK(again.DebugDetonateBomb());
  CHECK(again.WorldLog().size() == game.WorldLog().size());
  for (size_t i = 0; i < std::min(again.WorldLog().size(), game.WorldLog().size()); ++i) {
    CHECK(again.WorldLog()[i] == game.WorldLog()[i]);
  }
  CHECK(again.StateHash() == game.StateHash());
}

// Collapse conserves material: fracture pieces come down as exactly the torn
// shapes they stood as and merged panel runs never bridge a blown-out gap
// (whose cells already left as blast debris), so the whole destruction
// plan's debris never exceeds the concrete that actually left the scene.
void TestCollapseConservesMaterial() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  AddFlatGround(&scene);
  AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  AddFarUnits(&scene);
  BombSpec bomb;
  // Mid second storey: the failed storey's half-broken panels and the
  // fractured ceiling all ride the collapse, the worst case for minting.
  bomb.position = glm::vec3(0.0f, 3.0f, 0.0f);
  bomb.radius = 5.5f;
  bomb.seed = ExplosionSeed(11u, 1, 0);
  const float before = StandingVolume(scene);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  CHECK(!plan.empty());
  Scene after = scene;
  for (const WorldChange& c : plan) CHECK(ApplyWorldChange(&after, c));
  const float lost = before - StandingVolume(after);
  // Blast chunks that landed on a storey that then fails ride it down too;
  // that is the same concrete carried on, not new material.
  const float debris = DebrisVolume(plan, nullptr, /*carried=*/false);
  CHECK(lost > 1.0f);
  // Never more debris than material lost...
  CHECK(debris <= 1.03f * lost);
  // ...and nearly all of what fell is accounted for in the chunks (only
  // slivers under kMinChunkArea may go to dust).
  CHECK(debris >= 0.9f * lost);
}

// A collapsing tower damages the shed beside it: some chunk slams into the
// neighbour hard enough to cut its wall, stamped at the moment of impact.
void TestCollapseChainDamagesNeighbour() {
  Scene scene;
  scene.mapHalfExtent = 24.0f;
  AddFlatGround(&scene);
  const TestBuilding tower = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  // Just out of the blast's own reach (nearest wall 5.2 m from the bomb), so
  // only a chunk of the falling tower can cut it.
  const TestBuilding shed = AppendTestBuilding(&scene, {7.2f, 0.0f}, 2.0f, 1);
  AddFarUnits(&scene);
  BombSpec bomb;
  bomb.position = glm::vec3(0.0f, 1.2f, 0.0f);
  bomb.radius = 5.0f;
  // Whether a chunk reaches the shed is seed-dependent; this seed does (most
  // do -- 5, the old pick, stopped once slabs above the bomb launch upward).
  bomb.seed = ExplosionSeed(9u, 1, 0);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  CHECK(!plan.empty());
  const std::vector<WorldChange> replay = PlanDestruction(scene, bomb);
  CHECK(plan.size() == replay.size());
  for (size_t i = 0; i < std::min(plan.size(), replay.size()); ++i) {
    CHECK(plan[i] == replay[i]);
  }
  std::vector<int> shedPieces = shed.walls[0];
  shedPieces.push_back(shed.roof);
  bool hitShed = false;
  float hitAt = 0.0f;
  for (const WorldChange& c : plan) {
    if (c.kind != WorldChangeKind::ObstacleRemoved &&
        c.kind != WorldChangeKind::ObstacleReplaced && c.kind != WorldChangeKind::WallHole) {
      continue;
    }
    if (!Contains(shedPieces, c.target)) continue;
    hitShed = true;
    hitAt = std::max(hitAt, c.at);
  }
  CHECK(hitShed);
  CHECK(hitAt > 0.0f);  // Chain damage lands when the chunk does, not at the blast.
}

// Clients apply the world log strictly in order and hold at the first entry
// still ahead of the round clock, so a destruction plan's stamps must never
// run backwards: the neighbour's wall breaks when the chunk hits it, not when
// the turn ends because the toppled tower's later-settling mound was logged
// first. The mound rises last, after every impact cut.
void TestDestructionPlanRunsForwardInTime() {
  Scene scene;
  scene.mapHalfExtent = 24.0f;
  AddFlatGround(&scene);
  AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  const TestBuilding shed = AppendTestBuilding(&scene, {7.2f, 0.0f}, 2.0f, 1);
  AddFarUnits(&scene);
  BombSpec bomb;
  bomb.position = glm::vec3(0.0f, 1.2f, 0.0f);
  bomb.radius = 5.0f;
  bomb.seed = ExplosionSeed(9u, 1, 0);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  CHECK(!plan.empty());
  float last = 0.0f, firstHit = -1.0f, firstMound = -1.0f;
  std::vector<int> shedPieces = shed.walls[0];
  shedPieces.push_back(shed.roof);
  for (const WorldChange& c : plan) {
    CHECK(c.at >= last);
    last = std::max(last, c.at);
    if (c.kind == WorldChangeKind::HeightPatch && firstMound < 0.0f) firstMound = c.at;
    if ((c.kind == WorldChangeKind::ObstacleReplaced || c.kind == WorldChangeKind::ObstacleRemoved ||
         c.kind == WorldChangeKind::WallHole) &&
        Contains(shedPieces, c.target) && firstHit < 0.0f) {
      firstHit = c.at;
    }
  }
  CHECK(firstHit > 0.0f);
  CHECK(firstMound >= firstHit);
  // Inside a round the stamps stay ordered after GameLogic makes them
  // absolute (and clamps them to the turn's end).
  GameLogic game(scene);
  game.SetMatchSeed(9u);
  game.DebugPlaceBomb(bomb.position, bomb.radius);
  CHECK(game.DebugDetonateBomb());
  for (size_t i = 1; i < game.WorldLog().size(); ++i) {
    CHECK(game.WorldLog()[i].at >= game.WorldLog()[i - 1].at);
  }
}

// A chunk is only ever picked up from where it lies once it actually lies
// there. The scene holds every chunk at its rest pose from the moment its
// Debris change applies, while its flight is still playing out on the round
// clock: a later wave (or a chain-reaction spark) picking it up "from rest"
// before it landed would snap it out of the air to its landing spot and start
// it again from there -- the chunk jumping ahead of its own flight.
void TestDestructionNeverPicksUpDebrisInFlight() {
  Scene scene;
  scene.mapHalfExtent = 24.0f;
  AddFlatGround(&scene);
  AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  AppendTestBuilding(&scene, {7.2f, 0.0f}, 2.0f, 1);
  AddFarUnits(&scene);
  BombSpec bomb;
  bomb.position = glm::vec3(0.0f, 1.2f, 0.0f);
  bomb.radius = 5.0f;
  bomb.seed = ExplosionSeed(9u, 1, 0);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  CHECK(!plan.empty());
  Scene s = scene;
  // When each rubble obstacle / litter chunk of this plan comes to rest,
  // seconds after the detonation (0: it lay there before the blast).
  std::vector<float> rubbleRest(s.obstacles.size(), 0.0f), litterRest(s.litter.size(), 0.0f);
  int early = 0, afterLanding = 0;
  for (const WorldChange& c : plan) {
    float rest = -1.0f;
    if (c.kind == WorldChangeKind::ObstacleRemoved && c.target >= 0 &&
        c.target < static_cast<int>(s.obstacles.size()) &&
        s.obstacles[c.target].kind == ObstacleKind::Rubble) {
      rest = rubbleRest[c.target];
    } else if (c.kind == WorldChangeKind::LitterRemoved && c.target >= 0 &&
               c.target < static_cast<int>(litterRest.size())) {
      rest = litterRest[c.target];
    }
    if (rest > 0.0f) {
      if (rest > c.at + 0.06f) ++early;  // One pose sample of slack.
      else ++afterLanding;
    }
    CHECK(ApplyWorldChange(&s, c));
    if (c.kind == WorldChangeKind::Debris) {
      for (const DebrisFlight& f : c.flights) {
        (f.solid ? rubbleRest : litterRest).push_back(c.at + f.Duration());
      }
    }
    rubbleRest.resize(s.obstacles.size(), 0.0f);
    litterRest.resize(s.litter.size(), 0.0f);
  }
  CHECK(early == 0);
  // The scenario does exercise it: chunks of this very plan are picked up
  // (the collapse and the spark at the shed), each after it landed.
  CHECK(afterLanding > 0);
}

// Inside a round a collapse's follow-on changes happen when the round clock
// reaches them, on the authority too: until the toppling chunk arrives the
// neighbour stands untouched in the authority's own scene (what the builder,
// a hot-seat game and the timeline replay draw), exactly as on a mirror
// applying the log by its stamps. Nothing is in the log before its moment.
void TestCollapseFollowOnsWaitForRoundClock() {
  Scene scene;
  scene.mapHalfExtent = 24.0f;
  AddFlatGround(&scene);
  AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  const TestBuilding shed = AppendTestBuilding(&scene, {7.2f, 0.0f}, 2.0f, 1);
  AddFarUnits(&scene);
  std::vector<int> shedPieces = shed.walls[0];
  shedPieces.push_back(shed.roof);
  const auto shedIntact = [&](const GameLogic& g) {
    for (const int i : shedPieces) {
      if (g.GetScene().obstacles[i].dead) return false;
    }
    return true;
  };
  GameLogic game(scene);
  game.SetMatchSeed(9u);
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  game.DebugPlaceBomb(glm::vec3(0.0f, 1.2f, 0.0f), 5.0f);
  CHECK(game.DebugArmBomb(0.5f));
  CHECK(game.CanCommitRound());
  game.CommitRound();
  GameLogic mirror(scene);  // Follows frame by frame, like a web follower.
  bool sawBlast = false, sawPendingWithShedIntact = false, mirrorInStep = true;
  float hitAt = -1.0f;
  int hitRound = 0;
  int guard = 0;
  // Two rounds: the tower's fall can outlast the first.
  for (int round = 0; round < 2; ++round) {
    if (round > 0) {
      if (game.Mode() == InputMode::GameOver) break;
      game.ClickUnit(0, Team::Blue);
      game.ChoosePass();
      game.ClickUnit(1, Team::Red);
      game.ChoosePass();
      if (!game.CanCommitRound()) break;
      game.CommitRound();
    }
    while (game.Mode() == InputMode::Executing && ++guard < 4000) {
      game.Update(1.0f / 60.0f);
      mirrorInStep &= mirror.ImportState(game.ExportState());
      mirrorInStep &= mirror.StateHash() == game.StateHash();
      if (game.WorldLog().empty()) continue;
      if (!sawBlast) {
        sawBlast = true;
        // The tick it goes off: the blast and the tower's own collapse are
        // in, everything later is waiting, the shed has not been touched.
        CHECK(game.PendingWorldChanges() > 0);
        CHECK(shedIntact(game));
      }
      sawPendingWithShedIntact |= game.PendingWorldChanges() > 0 && shedIntact(game);
      if (hitAt < 0.0f && !shedIntact(game)) {
        hitAt = game.ExecutionElapsed();
        hitRound = game.RoundNumber();
      }
      // Every entry is in the log no earlier than its own stamp.
      const WorldChange& last = game.WorldLog().back();
      CHECK(last.round < game.RoundNumber() || last.at <= game.ExecutionElapsed() + 1e-4f);
    }
  }
  CHECK(sawBlast);
  CHECK(sawPendingWithShedIntact);
  CHECK(mirrorInStep);
  CHECK(hitAt > 0.0f);  // The chunk did arrive and break the shed...
  // ...well after the blast, at the moment the plan gave the impact.
  CHECK(hitRound > 1 || hitAt > 0.5f + 0.5f);
  CHECK(game.PendingWorldChanges() == 0);  // Everything has happened by now.
  // Stamps run forward in the log, round by round.
  for (size_t i = 1; i < game.WorldLog().size(); ++i) {
    const WorldChange& a = game.WorldLog()[i - 1];
    const WorldChange& b = game.WorldLog()[i];
    CHECK(b.round > a.round || (b.round == a.round && b.at >= a.at));
  }
  // A second blast never plans against a scene with changes still pending:
  // they are applied first, so its indices hold.
  GameLogic early(scene);
  early.SetMatchSeed(9u);
  early.ClickUnit(0, Team::Blue);
  early.ChoosePass();
  early.ClickUnit(1, Team::Red);
  early.ChoosePass();
  early.DebugPlaceBomb(glm::vec3(0.0f, 1.2f, 0.0f), 5.0f);
  CHECK(early.DebugArmBomb(0.5f));
  early.CommitRound();
  guard = 0;
  while (early.WorldLog().empty() && ++guard < 200) early.Update(1.0f / 60.0f);
  CHECK(early.PendingWorldChanges() > 0);
  early.DebugPlaceBomb(glm::vec3(7.2f, 1.2f, 0.0f), 3.0f);
  early.DebugDetonateBomb();
  // The first plan's follow-ons went in ahead of the second blast's changes.
  CHECK(!shedIntact(early));
  GameLogic replay(scene);
  CHECK(replay.ImportState(early.ExportState()));
  CHECK(replay.StateHash() == early.StateHash());
}

// Window frames never blink out of a facade. A collapse that takes the prism
// the frames are indexed on (every window of a generated enterable building
// hangs off its roof slab) leaves the frames on the walls that still stand,
// and each frame that does go -- no wall left around it -- goes by its own
// OpeningRemoved, shedding its bars as falling chunks at that moment.
void TestCollapseDropsOrphanedFramesAsBars() {
  int collapses = 0;
  for (uint32_t seed = 0; seed < 3; ++seed) {
    Scene scene;
    scene.mapHalfExtent = 30.0f;
    AddFlatGround(&scene);
    GeneratedBuildingSpec spec;
    spec.seed = seed;
    spec.hx = spec.hz = 3.0f;
    CHECK(AppendGeneratedBuilding(&scene, spec));
    AddFarUnits(&scene);
    BombSpec bomb;
    bomb.position = glm::vec3(0.0f, 4.0f, 1.5f);  // Second storey, off-centre.
    bomb.radius = 5.0f;
    bomb.seed = ExplosionSeed(5u, 1, 0);
    const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
    CHECK(!plan.empty());
    Scene s = scene;
    const auto liveFrames = [](const Scene& sc) {
      int n = 0;
      for (const FacadeOpening& f : sc.facadeOpenings) {
        n += !f.dead && f.kind != FacadeOpening::Kind::Breach;
      }
      return n;
    };
    bool collapsed = false;
    for (size_t i = 0; i < plan.size(); ++i) {
      const WorldChange& c = plan[i];
      const int before = liveFrames(s);
      CHECK(ApplyWorldChange(&s, c));
      const int after = liveFrames(s);
      if (c.kind == WorldChangeKind::OpeningRemoved) {
        CHECK(after == before - 1);
      } else {
        CHECK(after == before);  // Nothing else may take a frame with it.
      }
      collapsed |= c.kind == WorldChangeKind::SurfaceRemoved;
    }
    collapses += collapsed;
    // Frames removed after the blast's own (at the same stamp, behind the
    // collapse's removals) shed bars: thin wall-plane chunks, kFrameBar deep.
    bool collapseStarted = false;
    int orphaned = 0, bars = 0;
    for (const WorldChange& c : plan) {
      collapseStarted |= c.kind == WorldChangeKind::SurfaceRemoved ||
                         c.kind == WorldChangeKind::ZiplineRemoved;
      if (!collapseStarted) continue;
      orphaned += c.kind == WorldChangeKind::OpeningRemoved;
      if (c.kind != WorldChangeKind::Debris) continue;
      for (const Obstacle& p : c.pieces) {
        DebrisShape shape;
        bars += DebrisPieceShape(p, &shape) && std::fabs(shape.thickness - 0.08f) < 1e-3f &&
                p.profile.size() == 4;
      }
    }
    if (orphaned > 0) CHECK(bars >= orphaned);
  }
  CHECK(collapses > 0);  // The probe does bring something down.
}

// Regression (#437): after a destruction plan, no live window/door frame may
// hang on nothing -- every surviving frame has standing wall material within
// reach of its rectangle (a pillar's bounding box or a floor slab beside it
// does not count).
void TestNoFloatingFramesAfterDestruction() {
  int frames = 0;
  for (uint32_t seed = 0; seed < 16; ++seed) {
    Scene scene;
    scene.mapHalfExtent = 30.0f;
    AddFlatGround(&scene);
    GeneratedBuildingSpec spec;
    spec.seed = seed;
    spec.hx = spec.hz = 5.0f;
    CHECK(AppendGeneratedBuilding(&scene, spec));
    AddFarUnits(&scene);
    BombSpec bomb;
    bomb.position = glm::vec3(static_cast<float>(seed % 3) - 1.0f, 1.5f + 1.5f * static_cast<float>(seed % 4), 3.0f * static_cast<float>((seed / 4) % 3) - 3.0f);
    bomb.radius = 3.5f + static_cast<float>(seed % 3);
    bomb.seed = ExplosionSeed(9u + seed, 1, 0);
    Scene s = scene;
    for (const WorldChange& c : PlanDestruction(scene, bomb)) CHECK(ApplyWorldChange(&s, c));
    for (const FacadeOpening& f : s.facadeOpenings) {
      if (f.dead || f.kind == FacadeOpening::Kind::Breach) continue;
      glm::vec2 a, b;
      if (!FacadeOpeningEdge(s, f, &a, &b)) continue;
      ++frames;
      const glm::vec2 d = glm::normalize(b - a);
      const float um = 0.5f * (f.u0 + f.u1), ym = 0.5f * (f.y0 + f.y1);
      const glm::vec2 probes[4] = {{um, f.y0 - 0.12f}, {um, f.y1 + 0.12f},
                                   {f.u0 - 0.12f, ym}, {f.u1 + 0.12f, ym}};
      bool held = false;
      for (const Obstacle& w : s.obstacles) {
        if (w.dead || w.navOnly || w.kind == ObstacleKind::Rubble) continue;
        if (w.bounds.max.y - w.bounds.min.y < 0.6f) continue;
        const std::vector<glm::vec2> fp = ObstacleFootprint(w);
        for (const glm::vec2& pr : probes) {
          const glm::vec2 xz = a + d * pr.x;
          held |= pr.y >= w.bounds.min.y - 0.01f && pr.y <= w.bounds.max.y + 0.01f &&
                  xz.x >= w.bounds.min.x - 0.1f && xz.x <= w.bounds.max.x + 0.1f &&
                  xz.y >= w.bounds.min.z - 0.1f && xz.y <= w.bounds.max.z + 0.1f;
        }
      }
      CHECK(held);
    }
  }
  CHECK(frames > 0);
}

// Debris left lying on a storey that later comes down falls with it: a
// litter chunk and a solid rubble chunk resting on the roof, out of the
// blast's own reach, are picked up by the collapse (LitterRemoved /
// ObstacleRemoved) and land low, instead of hanging where the roof was.
void TestCollapsePicksUpRestingDebris() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  AddFlatGround(&scene);
  const TestBuilding tb = AppendTestBuilding(&scene, {0.0f, 0.0f}, 3.0f, 3);
  AddFarUnits(&scene);
  const float roofTop = scene.obstacles[tb.roof].bounds.max.y;
  const auto restingBox = [&](glm::vec2 c, float half, float h) {
    Obstacle piece;
    piece.kind = ObstacleKind::Rubble;
    piece.building = -1;
    piece.footprint = {{c.x - half, c.y - half}, {c.x + half, c.y - half},
                       {c.x + half, c.y + half}, {c.x - half, c.y + half}};
    piece.bounds = AABB{glm::vec3(c.x - half, roofTop, c.y - half),
                        glm::vec3(c.x + half, roofTop + h, c.y + half)};
    return piece;
  };
  WorldChange lying;
  lying.kind = WorldChangeKind::Debris;
  lying.target = -1;
  lying.pieces = {restingBox({1.8f, 1.8f}, 0.12f, 0.08f), restingBox({-1.6f, 1.6f}, 0.35f, 0.25f)};
  for (const Obstacle& piece : lying.pieces) {
    DebrisShape shape;
    CHECK(DebrisPieceShape(piece, &shape));
    DebrisKey key;
    key.position = glm::vec3(shape.pose[3]);
    DebrisFlight flight;
    flight.keys = {key, key};  // Already at rest.
    lying.flights.push_back(flight);
  }
  lying.flights[0].solid = false;
  lying.flights[1].solid = true;
  CHECK(ApplyWorldChange(&scene, lying));
  CHECK(scene.litter.size() == 1);
  const int rubbleIndex = static_cast<int>(scene.obstacles.size()) - 1;
  CHECK(scene.obstacles[rubbleIndex].kind == ObstacleKind::Rubble);

  BombSpec bomb;
  bomb.position = glm::vec3(0.0f, 1.2f, 0.0f);
  bomb.radius = 5.0f;
  bomb.seed = ExplosionSeed(11u, 1, 0);
  // Both pieces lie beyond the blast's own wake margin: only the collapse
  // can pick them up.
  CHECK(glm::distance(bomb.position, scene.obstacles[rubbleIndex].bounds.Center()) > 8.0f);
  const std::vector<WorldChange> plan = PlanDestruction(scene, bomb);
  Scene after = scene;
  for (const WorldChange& c : plan) CHECK(ApplyWorldChange(&after, c));
  CHECK(after.obstacles[tb.roof].dead);  // The roof came down...
  CHECK(after.litter[0].dead);           // ...and took what lay on it along.
  CHECK(after.obstacles[rubbleIndex].dead);
  bool pickedLitter = false;
  for (const WorldChange& c : plan) {
    pickedLitter |= c.kind == WorldChangeKind::LitterRemoved && c.target == 0;
  }
  CHECK(pickedLitter);
  // Nothing (litter or rubble) is left anywhere near the old roof height.
  for (const Obstacle& o : after.litter) {
    if (!o.dead) CHECK(o.bounds.min.y < roofTop - 1.0f);
  }
  for (const Obstacle& o : after.obstacles) {
    if (!o.dead && o.kind == ObstacleKind::Rubble) CHECK(o.bounds.min.y < roofTop - 1.0f);
  }
  // A blast next to settled litter wakes it too (and it stays litter).
  Scene near = after;
  BombSpec poke;
  poke.radius = 2.0f;
  poke.seed = 7u;
  int target = -1;
  for (size_t i = 0; i < near.litter.size() && target < 0; ++i) {
    if (!near.litter[i].dead) target = static_cast<int>(i);
  }
  CHECK(target >= 0);
  if (target < 0) return;
  poke.position = near.litter[target].bounds.Center() + glm::vec3(0.0f, 0.3f, 0.0f);
  const size_t litterBefore = near.litter.size();
  bool woke = false;
  for (const WorldChange& c : PlanExplosion(near, poke)) {
    woke |= c.kind == WorldChangeKind::LitterRemoved && c.target == target;
    CHECK(ApplyWorldChange(&near, c));
  }
  CHECK(woke);
  CHECK(near.litter[target].dead);
  CHECK(near.litter.size() > litterBefore);  // Carried on as litter.
}

// The ZiplineRemoved change kind: applies once, rejects dead/bad targets,
// and round-trips the text codec.
void TestZiplineRemovedChangeAndCodec() {
  Scene scene;
  scene.ziplines.push_back(Zipline{glm::vec3(0.0f), glm::vec3(5.0f, 3.0f, 5.0f)});
  WorldChange gone;
  gone.kind = WorldChangeKind::ZiplineRemoved;
  gone.target = 0;
  CHECK(ApplyWorldChange(&scene, gone));
  CHECK(scene.ziplines[0].dead);
  CHECK(!ApplyWorldChange(&scene, gone));  // Already dead: rejected.
  WorldChange bad = gone;
  bad.target = 1;
  CHECK(!ApplyWorldChange(&scene, bad));  // No such line.
  gone.id = 7;
  gone.round = 3;
  gone.at = 1.25f;
  std::stringstream stream;
  WriteWorldChange(stream, gone);
  WorldChange back;
  CHECK(ReadWorldChange(stream, &back));
  CHECK(back == gone);
}

// LitterRemoved: applies once to a live litter chunk, rejects dead/bad
// targets, and round-trips the text codec.
void TestLitterRemovedChangeAndCodec() {
  Scene scene;
  Obstacle chunk;
  chunk.kind = ObstacleKind::Rubble;
  chunk.rubble.outline = {{-0.1f, -0.1f}, {0.1f, -0.1f}, {0.1f, 0.1f}};
  chunk.rubble.thickness = 0.05f;
  scene.litter.push_back(chunk);
  WorldChange gone;
  gone.kind = WorldChangeKind::LitterRemoved;
  gone.target = 0;
  CHECK(ApplyWorldChange(&scene, gone));
  CHECK(scene.litter[0].dead);
  CHECK(!ApplyWorldChange(&scene, gone));
  WorldChange bad = gone;
  bad.target = 1;
  CHECK(!ApplyWorldChange(&scene, bad));
  gone.id = 4;
  gone.round = 2;
  gone.at = 0.5f;
  std::stringstream stream;
  WriteWorldChange(stream, gone);
  WorldChange back;
  CHECK(ReadWorldChange(stream, &back));
  CHECK(back == gone);
}

// Loose trim breaks into pieces that suit it -- a window's mullion and
// transom are single pieces, the roof dish's bowl comes off its post -- and
// a blast that strips it sheds them as litter chunks instead of just erasing
// them. Wall trim (courses, balconies) is not loose: it rides the wall's
// chunks, so no piece of it is listed here.
void TestFacadeTrimShedsAsChunks() {
  int roofs = 0, shed = 0;
  for (uint32_t seed = 1; seed <= 40 && roofs == 0; ++seed) {
    BuilderScene bs;
    bs.mapHalfExtent = 20.0f;
    BuilderBuilding building;
    building.seed = seed;
    building.cx = 0.0f;
    building.cz = 0.0f;
    building.hx = 7.0f;
    building.hz = 6.0f;
    bs.buildings.push_back(building);
    const Scene scene = BuildScene(bs);
    for (size_t bi = 0; bi < scene.buildings.size(); ++bi) {
      const Building& b = scene.buildings[bi];
      if (b.frontageEdge < 0) continue;
      std::vector<TrimPiece> pieces;
      RoofTrimPieces(scene, static_cast<int>(bi), &pieces);
      roofs += !pieces.empty();
      for (const TrimPiece& p : pieces) CHECK(p.shape.size() >= 3 && p.hi > p.lo);
    }
    for (size_t i = 0; i < scene.facadeOpenings.size(); ++i) {
      std::vector<TrimPiece> pieces;
      OpeningTrimPieces(scene, static_cast<int>(i), &pieces);
      const FacadeOpening& o = scene.facadeOpenings[i];
      for (const TrimPiece& p : pieces) {
        // Only what stands in the opening itself comes off with its frame.
        for (const glm::vec2& v : p.shape) {
          CHECK(v.x >= o.u0 - 1e-3f && v.x <= o.u1 + 1e-3f);
          CHECK(v.y >= o.y0 - 1e-3f && v.y <= o.y1 + 1e-3f);
        }
      }
    }
    // A blast over the roof sheds its dressing as chunks.
    BombSpec spec;
    spec.position = glm::vec3(0.0f, scene.obstacles[scene.buildings[0].obstacle].bounds.max.y + 1.0f, 0.0f);
    spec.radius = 8.0f;
    spec.seed = seed;
    for (const WorldChange& c : PlanExplosion(scene, spec)) {
      if (c.kind != WorldChangeKind::Debris) continue;
      for (size_t k = 0; k < c.pieces.size(); ++k) shed += !c.flights[k].solid;
    }
  }
  CHECK(roofs > 0);
  CHECK(shed > 0);
}

int main() {
  TestThrowPlanningRangeSupplyAndPreview();
  TestChainedThrowAfterMoveBlastsNextTurn();
  TestThrowAirburstFuse();
  TestThrowClampAgainstBuildings();
  TestThrowClickIgnoresNavOnlyWalls();
  TestGrenadeBlastKillsCoverAndSupply();
  TestGrenadeBlastFriendlyFire();
  TestDebugGrenadeAimLandsOnTarget();
  TestDebugGrenadeLaunchesOnCommitAndExplodesOnContact();
  TestGrenadeFlightBouncesOffWalls();
  TestShotLeavesFromBodyWhenMuzzlePokesThroughLeanedWall();
  TestDebrisFollowsRoundClock();
  TestAirborneDebrisNeitherBlocksNorPreviews();
  TestFallingChunkCrushesFigureInItsPath();
  TestMoverStopsBeforeVisibleFallingChunk();
  TestMoverIgnoresDebrisOutOfSight();
  TestMoverIgnoresVisibleLitter();
  TestDeadFiguresSeeThroughProbes();
  TestBuildingsContainingPoints();
  TestNavMeshRoutesAroundObstacle();
  TestReachFieldFromRampIncludesGroundBeyondFoot();
  TestReachFieldStackedLayersAndSheets();
  TestNavMeshDirectPathWhenUnobstructed();
  TestNavMeshCellsCoverThinLedgeBetweenRotatedFootprints();
  TestNavMeshRejectsPointsInsideObstacle();
  TestNavMeshPathIsTight();
  TestNavMeshClimbsOntoCrateOverRamp();
  TestNavMeshObstacleOverloadStillRoutesAroundBox();
  TestDecomposeToConvex();
  TestRaycastLineOfSight();
  TestElevatedEyePositionSeesOverObstacle();
  TestFovCone();
  TestTeamVisibilityAggregatesAcrossFigures();
  TestVisibilitySightsFeetSurfaceOrEye();
  TestDeckEdgeFigureSightedFromBelow();
  TestTerrainOccludesVisibilityLikeShadowMap();
  TestCheckWinner();
  TestRoundPlanningTeamGating();
  TestRoundCommitRequiresBothTeamsPlanned();
  TestMovePlansRejectFigureOverlap();
  TestMoveFrontierAccountsForPlannedFigures();
  TestRoundExecutesBothTeamsMovesConcurrently();
  TestShootRowsResolveSimultaneouslyAcrossTeams();
  TestMutualEliminationIsDraw();
  TestIdleRoundRunsFullDuration();
  TestMoveFrontierRoutesAroundObstacle();
  TestClickChainsLegsAcrossRounds();
  TestManualReplanClearsQueuedLegs();
  TestFutureLegOverlapRejected();
  TestFutureLegDodgesPlannedFigure();
  TestDodgeRouteIsSmooth();
  TestElevatedLegDodgesBlockedApproach();
  TestFrontierCarvesSealedRampFoot();
  TestFrontierOnlyOffersPlannableDestinations();
  TestQueuedLegsSnapshotRoundTrip();
  TestPendingShotFiresWhenTargetWalksIntoView();
  TestDefaultSceneSquadsStartHidden();
  TestGameLogicShootGatingRequiresTeamVisibility();
  TestGameLogicDownedEnemyStaysVisibleInFov();
  TestGameLogicMoveUpdatesPositionAndFacing();
  TestGameLogicMoveAnimatesProgressively();
  TestGameLogicMoveFacingAdjustableBeforeCommit();
  TestGameLogicAttackPositionFacing();
  TestGameLogicAttackPositionPitch();
  TestGameLogicIgnoresInputWhileExecuting();
  TestGameLogicMoveCanClimbOntoObstacle();
  TestGameLogicShootOnSightFiresOnFovEntryAndPersistsAcrossRounds();
  TestGameLogicShootOnSightFiresWholeMagAtNormalOdds();
  TestReactionsDefaults();
  TestGameLogicShootOnSightIgnoresSameTeamMover();
  TestShootOnSightIgnoresWhetherEnemySeesMe();
  TestMovingFigureShootsAndKeepsWalking();
  TestReturnFireAnswersTheShooter();
  TestReturnFireTriggers();
  TestTakeCoverAloneAndWithReturnFire();
  TestReturnFireWhileTakingCover();
  TestReturnFireStopsWhenDiveBreaksLos();
  TestSnapshotCarriesReactions();
  TestFiredAtReactionsDeterministic();
  TestGameLogicWinCondition();
  TestWalkCycleTracksInFlightMove();
  TestTurnLagEasesDrawnHeading();
  TestShotTurnEasesAndReturns();
  TestResolvedShotStartsShootAnimation();
  TestShotHitChanceProfile();
  TestShotHitChanceGatesAndRoll();
  TestShotConeAlphaFadesFromGunTip();
  TestMuzzleIsAtGunTipNotHead();
  TestSnapshotMirrorsMatchAndTeamPlans();
  TestSightingRecordedImmediatelyOnEntry();
  TestDeadFigureInFovGetsGhost();
  TestFirstSightGhostSurvivesImmediateKill();
  TestSightingSnapshotIsFrozen();
  TestFallingBodyKeepsSamplingItsPose();
  TestReplaySeekForwardKeepsFadingGhosts();
  TestSightingSamplesAccumulateWhileInFov();
  TestSightingMoveDirectionOnlyWhenMoving();
  TestSightingCapturesAnimationPose();
  TestGhostsShowDuringTurnThenFadeInOrder();
  TestNextTurnStartsWithoutLastTurnsGhosts();
  TestSightingReentryAddsNewSample();
  TestResetClearsSightings();
  TestImportStateOfNewGameClearsFollowerSightings();
  TestFollowerBuildsSightingsWithoutPhysicsUpdate();
  TestTurnTimelineRecordsTicksAndReplays();
  TestTurnTimelineHalfSpeed();
  TestTurnTimelineReplayGhostLifetimes();
  TestTurnTimelineResetsOnNewMatch();
  TestZiplineExtendsReachBeyondWalking();
  TestZiplineCostScalesWithLength();
  TestZiplineIsTwoWay();
  TestZiplineRideIsFasterThanWalking();
  TestZiplineOccupiedLineBlocksSecondRider();
  TestZiplineRiderCannotShoot();
  TestZiplinePlanSnapshotRoundTrip();
  TestZiplineLegsChainAcrossRounds();
  TestZiplineRoofAccessBothDirections();
  TestRideStateInSnapshot();
  TestAimRayResolvesUnitAndSurface();
  TestFreeAimPreviewPlaceConfirmAndCancel();
  TestFreeAimShotFiresBehindShooterAndFacesAimPoint();
  TestFreeAimBlindHitRevealsMissDoesNot();
  TestFreeAimTraceStopsAtWalls();
  TestFreeAimFriendlyFireFlag();
  TestFreeAimAreaDenialShotLeaksNothing();
  TestFollowerMirrorsBlindHitReveal();
  TestFreeAimPlanSnapshotAndProtocolRoundTrip();
  TestFlagSnapshotRoundTrip();
  TestShotLeavesFadingTracer();
  TestWeaponBurstCaps();
  TestPlannedShotCountClampsToWeaponCap();
  TestLockedBurstFiresAllShotsOverTime();
  TestFreeAimBurstHitsPointTarget();
  TestFullMagDumpLeavesThirtyTracers();
  TestLiveTracerFadesWithinOneSecond();
  TestLockOnStagesUntilFireAndKeepsShotCount();
  TestBulletsFlyToMapEdgeNotWeaponRange();
  TestKnockdownFreezesBetweenRounds();
  TestSecondHitOnFallingBodyIsRecorded();
  TestKnockdownFreezesCoverPose();
  TestKnockdownOnZiplineRecordsDrop();
  TestFallenBoundsCollapse();
  TestBurstPlanSurvivesSnapshotAndClampsOnImport();
  TestCoverPoseEngagesOnArrivalMidRound();
  TestCrouchedFigureBlocksLockedShot();
  TestSnapshotCarriesCoverPose();
  TestPeekLeansOutActsAndReturns();
  TestPeekOfferedRightAtTheCorner();
  TestPeekAttacksThroughReactions();
  TestTakeCoverOnReturnFire();
  TestTakeCoverStopsMoverAlreadyOnCover();
  TestPeekPlanAndReactionsSnapshotRoundTrip();
  TestReachFieldManySurfacesPerformance();
  TestExplosionPlanDeterministicCells();
  TestBombBlowsSeeAndWalkThroughHole();
  TestWallHoleChangeCutsGeometry();
  TestBombImpulseLaunchesDebrisHigher();
  TestWallHoleOutlineCutsAngledPieces();
  TestExplosionFractureHasAngledEdges();
  TestExplosionDebrisMatchesKnockedOutCells();
  TestExplosionBreaksPostsAndStrips();
  TestFloorHoleFromCells();
  TestMassingCutBreaksParapet();
  TestFloorHolePiecesAndLinks();
  TestBombFloorHoleDropsFigure();
  TestBombBelowFloorThrowsFigureAndLiftsChunks();
  TestArmedBombDetonatesMidRound();
  TestExplosionAccountsForEveryChunk();
  TestExplosionOnBuildingKeepsFarWindowFrames();
  TestFacadeTrimShedsAsChunks();
  TestExplosionFracturesThickSolids();
  TestExplosionBringsDownStairFlight();
  TestExplosionRethrowsRubble();
  TestDebrisSlabsLandFlatAndStack();
  TestDebrisRestsTiltedOnASlope();
  TestDebrisDeflectsOffAFigure();
  TestDebrisFastChunkDoesNotTunnelThroughThinWall();
  TestDebrisSimulationIsDeterministicAndSettles();
  TestDebrisStillFallingLateIsNotSlowed();
  TestRubbleBandFootprintClipsBody();
  TestFigureBesideBlastKeepsMoves();
  TestMassingCutKeepsSlopedTop();
  TestSupportSolveDetachesExpectedCluster();
  TestSupportSlenderStubsCarryNothing();
  TestSupportSolveHoldsIntactCity();
  TestCollapseShattersIntactPanels();
  TestCollapseKillsFigureOnUpperFloor();
  TestCollapseLeavesMoundCoverAndTakesZipline();
  TestCollapseConservesMaterial();
  TestCollapseChainDamagesNeighbour();
  TestDestructionPlanRunsForwardInTime();
  TestDestructionNeverPicksUpDebrisInFlight();
  TestCollapseFollowOnsWaitForRoundClock();
  TestCollapseDropsOrphanedFramesAsBars();
  TestNoFloatingFramesAfterDestruction();
  TestCollapsePicksUpRestingDebris();
  TestZiplineRemovedChangeAndCodec();
  TestLitterRemovedChangeAndCodec();

  if (g_failures == 0) {
    std::printf("All logic tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
