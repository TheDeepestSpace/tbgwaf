// Headless tests for the voxel-AO occupancy bake (issue #447): conservative
// rasterisation (thin walls occlude at any grid resolution), top shaving
// (no phantom solid above walkable surfaces), terrain fill, destruction
// re-bakes limited to the chunks a change touched, and the voxel budget.
// No GL: the grid's CPU side is a plain tactics:: class.

#include <cstdio>

#include "game/Scene.h"
#include "game/Types.h"
#include "game/VoxelOccupancy.h"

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

tactics::Obstacle Box(const glm::vec3& min, const glm::vec3& max) {
  tactics::Obstacle o;
  o.bounds.min = min;
  o.bounds.max = max;
  return o;
}

tactics::Scene FlatScene(float halfExtent) {
  tactics::Scene scene;
  scene.mapHalfExtent = halfExtent;
  return scene;
}

void BoxOccupancy() {
  tactics::Scene scene = FlatScene(16.0f);
  scene.obstacles.push_back(Box({-2.0f, 0.0f, -2.0f}, {2.0f, 4.0f, 2.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  CHECK(grid.Baked());
  CHECK(grid.VoxelSize() == 1.0f);
  // Inside the box.
  CHECK(grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  CHECK(grid.OccupiedAtWorld({-1.5f, 0.5f, 1.5f}));
  // Clear air beside and above it.
  CHECK(!grid.OccupiedAtWorld({5.0f, 2.0f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({0.0f, 6.0f, 0.0f}));
  // Terrain: the layer below flat ground is filled, the air above is not.
  CHECK(grid.OccupiedAtWorld({8.0f, -0.5f, 8.0f}));
  CHECK(!grid.OccupiedAtWorld({8.0f, 0.5f, 8.0f}));
  // A second Update at the same revision is a no-op.
  CHECK(!grid.Update(scene, 1, 1.0f));
}

void ThinWallIsConservative() {
  tactics::Scene scene = FlatScene(16.0f);
  // A 0.3-thick, 4-high wall: at 2-unit voxels its centre line misses every
  // voxel centre, but the conservative bake must still mark its column.
  tactics::Obstacle wall = Box({3.0f, 0.0f, -6.0f}, {3.3f, 4.0f, 6.0f});
  wall.footprint = {{3.0f, -6.0f}, {3.3f, -6.0f}, {3.3f, 6.0f}, {3.0f, 6.0f}};
  scene.obstacles.push_back(wall);
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 2.0f));
  CHECK(grid.OccupiedAtWorld({3.15f, 1.0f, 0.0f}));
  // The wall does not bleed one full voxel sideways past its faces.
  CHECK(!grid.OccupiedAtWorld({6.5f, 1.0f, 0.0f}));
}

void RoofTopIsShaved() {
  tactics::Scene scene = FlatScene(16.0f);
  // Roof at y = 5.3 with 1-unit voxels: the [5, 6) layer is less than half
  // covered and the solid continues below, so it is shaved -- a receiver on
  // the roof must not sit under phantom solid.
  scene.obstacles.push_back(Box({-3.0f, 0.0f, -3.0f}, {3.0f, 5.3f, 3.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  CHECK(!grid.OccupiedAtWorld({0.0f, 5.6f, 0.0f}));
  CHECK(grid.OccupiedAtWorld({0.0f, 4.5f, 0.0f}));
  // A thin parapet fully inside one voxel layer still occludes: nothing of
  // it continues below, so the shave rule must keep it.
  tactics::MassingDetail parapet;
  parapet.footprint = {{4.0f, 4.0f}, {4.3f, 4.0f}, {4.3f, 8.0f}, {4.0f, 8.0f}};
  parapet.y0 = 6.1f;
  parapet.y1 = 6.4f;
  scene.massing.push_back(parapet);
  tactics::VoxelOccupancy withParapet;
  CHECK(withParapet.Update(scene, 1, 1.0f));
  CHECK(withParapet.OccupiedAtWorld({4.15f, 6.25f, 6.0f}));
}

void WalkSurfaceSlab() {
  tactics::Scene scene = FlatScene(16.0f);
  tactics::WalkSurface deck;
  deck.vertices = {{-4.0f, 6.0f, -4.0f}, {4.0f, 6.0f, -4.0f}, {4.0f, 6.0f, 4.0f},
                   {-4.0f, 6.0f, 4.0f}};
  scene.walkSurfaces.push_back(deck);
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  // The slab band (0.45 below the surface) is solid; the headroom under the
  // deck and the air above it stay clear.
  CHECK(grid.OccupiedAtWorld({0.0f, 5.7f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({0.0f, 3.5f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({0.0f, 7.5f, 0.0f}));
}

void TerrainFill() {
  tactics::Scene scene = FlatScene(16.0f);
  // A 6-high plateau on the +X half of the map.
  tactics::HeightField& ground = scene.ground;
  ground.minX = -16.0f;
  ground.minZ = -16.0f;
  ground.step = 1.0f;
  ground.nx = 33;
  ground.nz = 33;
  ground.heights.assign(static_cast<size_t>(ground.nx) * ground.nz, 0.0f);
  for (int iz = 0; iz < ground.nz; ++iz)
    for (int ix = 17; ix < ground.nx; ++ix)
      ground.heights[static_cast<size_t>(iz) * ground.nx + ix] = 6.0f;
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  // Below the plateau top is solid (its cliff face occludes the low ground);
  // above it, and above the low ground, is clear.
  CHECK(grid.OccupiedAtWorld({8.0f, 3.0f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({8.0f, 7.0f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({-8.0f, 3.0f, 0.0f}));
}

void DestructionRebakesOnlyChangedChunks() {
  tactics::Scene scene = FlatScene(64.0f);
  scene.obstacles.push_back(Box({-2.0f, 0.0f, -2.0f}, {2.0f, 4.0f, 2.0f}));
  scene.obstacles.push_back(Box({40.0f, 0.0f, 40.0f}, {44.0f, 4.0f, 44.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  const int fullBake = grid.LastRasterizedChunks();
  CHECK(grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  grid.ClearDirty();

  // Kill the first box the way WorldChange.cpp does: dead, parked far below.
  scene.obstacles[0].dead = true;
  scene.obstacles[0].footprint.clear();
  scene.obstacles[0].bounds.min.y = -1000.0f;
  scene.obstacles[0].bounds.max.y = -999.0f;
  CHECK(grid.Update(scene, 2, 1.0f));
  CHECK(!grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  CHECK(grid.OccupiedAtWorld({42.0f, 2.0f, 42.0f}));  // The far box is untouched.
  CHECK(grid.LastRasterizedChunks() > 0);
  CHECK(grid.LastRasterizedChunks() < fullBake / 4);
  CHECK(!grid.DirtyChunks().empty());
  CHECK(static_cast<int>(grid.DirtyChunks().size()) == grid.LastRasterizedChunks());
}

void AppendedObstacleDiffsOnlyItself() {
  // Destruction appends rubble obstacles; the massing/surface snapshots
  // must not shift positionally into a whole-city re-bake.
  tactics::Scene scene = FlatScene(64.0f);
  scene.obstacles.push_back(Box({-2.0f, 0.0f, -2.0f}, {2.0f, 4.0f, 2.0f}));
  tactics::MassingDetail parapet;
  parapet.footprint = {{40.0f, 40.0f}, {44.0f, 40.0f}, {44.0f, 44.0f}, {40.0f, 44.0f}};
  parapet.y0 = 4.0f;
  parapet.y1 = 5.0f;
  scene.massing.push_back(parapet);
  tactics::WalkSurface deck;
  deck.vertices = {{-44.0f, 6.0f, -44.0f}, {-40.0f, 6.0f, -44.0f}, {-40.0f, 6.0f, -40.0f},
                   {-44.0f, 6.0f, -40.0f}};
  scene.walkSurfaces.push_back(deck);
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  grid.ClearDirty();
  scene.obstacles.push_back(Box({3.0f, 0.0f, 3.0f}, {4.0f, 1.0f, 4.0f}));  // Rubble lands.
  CHECK(grid.Update(scene, 2, 1.0f));
  // Only the chunks around the new rubble: one primitive spanning a couple
  // of chunks, nothing near the far-away massing/deck.
  CHECK(grid.LastRasterizedChunks() >= 1);
  CHECK(grid.LastRasterizedChunks() <= 8);
  CHECK(grid.OccupiedAtWorld({3.5f, 0.5f, 3.5f}));
  CHECK(grid.OccupiedAtWorld({42.0f, 4.5f, 42.0f}));   // Massing untouched.
  CHECK(grid.OccupiedAtWorld({-42.0f, 5.8f, -42.0f})); // Deck untouched.
}

void MaxDimClampsAxes() {
  tactics::Scene scene = FlatScene(64.0f);
  scene.obstacles.push_back(Box({-2.0f, 0.0f, -2.0f}, {2.0f, 4.0f, 2.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f, 32));  // 132-wide map at 1.0 would need 132.
  CHECK(grid.Dims().x <= 32 && grid.Dims().y <= 32 && grid.Dims().z <= 32);
  CHECK(grid.VoxelSize() > 1.0f);
  CHECK(grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
}

// PR #448 review: a camera-faded (see-through) building is dropped from the
// bake so the cutaway's AO reads as if the shell were gone; a mask change
// re-rasterises only the chunks around the flipped primitives, an unchanged
// mask stays a no-op, and clearing it restores the solid bake.
void FadeMaskExcludesAndRebakes() {
  tactics::Scene scene = FlatScene(32.0f);
  scene.obstacles.push_back(Box({-2.0f, 0.0f, -2.0f}, {2.0f, 4.0f, 2.0f}));
  scene.obstacles.push_back(Box({20.0f, 0.0f, 20.0f}, {24.0f, 4.0f, 24.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  CHECK(grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  grid.ClearDirty();

  // Fading the first box empties its voxels without touching the other's.
  std::vector<char> fadeObstacles = {1, 0};
  tactics::VoxelOccupancy::FadeMask mask;
  mask.obstacles = &fadeObstacles;
  CHECK(grid.Update(scene, 1, 1.0f, 0, &mask));
  CHECK(!grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  CHECK(grid.OccupiedAtWorld({22.0f, 2.0f, 22.0f}));
  CHECK(!grid.DirtyChunks().empty());
  // Only the chunks around the faded box were re-rasterised, not the city.
  const glm::ivec3 chunks = grid.ChunkDims();
  CHECK(grid.LastRasterizedChunks() <
        chunks.x * chunks.y * chunks.z);
  grid.ClearDirty();

  // Same mask, same revision: a no-op.
  CHECK(!grid.Update(scene, 1, 1.0f, 0, &mask));
  CHECK(grid.DirtyChunks().empty());

  // An all-zero mask equals no mask; unfading restores the solid bake.
  CHECK(grid.Update(scene, 1, 1.0f, 0, nullptr));
  CHECK(grid.OccupiedAtWorld({0.0f, 2.0f, 0.0f}));
  std::vector<char> noneFaded = {0, 0};
  mask.obstacles = &noneFaded;
  CHECK(!grid.Update(scene, 1, 1.0f, 0, &mask));
}

void ProfiledPrismFollowsSilhouette() {
  tactics::Scene scene = FlatScene(16.0f);
  // A house's gabled attic (PR #546): an 8x8 box from y 4 to 8 whose
  // profile is the triangular roof section, ridge at u = 4. Filling the
  // whole box would bury both roof slopes under phantom solid and the AO
  // rays off the drawn slope would self-occlude (dark blotches in the
  // Light preset).
  tactics::Obstacle attic = Box({-4.0f, 4.0f, -4.0f}, {4.0f, 8.0f, 4.0f});
  attic.footprint = {{-4.0f, -4.0f}, {4.0f, -4.0f}, {4.0f, 4.0f}, {-4.0f, 4.0f}};
  attic.profile = {{0.0f, 4.0f}, {8.0f, 4.0f}, {4.0f, 8.0f}};
  scene.obstacles.push_back(attic);
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 1.0f));
  // Under the ridge the attic is solid to the top.
  CHECK(grid.OccupiedAtWorld({0.0f, 4.5f, 0.0f}));
  CHECK(grid.OccupiedAtWorld({0.0f, 6.5f, 0.0f}));
  // Near the eaves only the bottom of the box is solid: the air above the
  // slope (well inside the old box fill) must stay clear.
  CHECK(grid.OccupiedAtWorld({-3.5f, 4.2f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({-3.5f, 6.5f, 0.0f}));
  CHECK(!grid.OccupiedAtWorld({3.5f, 6.5f, 0.0f}));
}

void VoxelBudgetGrowsVoxels() {
  tactics::Scene scene = FlatScene(500.0f);
  scene.obstacles.push_back(Box({0.0f, 0.0f, 0.0f}, {4.0f, 30.0f, 4.0f}));
  tactics::VoxelOccupancy grid;
  CHECK(grid.Update(scene, 1, 0.25f));
  // 1000x32x1000 at 0.25 would be ~2 billion voxels; the budget clamp must
  // have grown the voxel size, and the grid still works.
  CHECK(grid.VoxelSize() > 0.25f);
  CHECK(grid.VoxelBytes() <= 12u * 1024u * 1024u);
  CHECK(grid.OccupiedAtWorld({2.0f, 15.0f, 2.0f}));
}

}  // namespace

int main() {
  BoxOccupancy();
  ThinWallIsConservative();
  RoofTopIsShaved();
  WalkSurfaceSlab();
  TerrainFill();
  DestructionRebakesOnlyChangedChunks();
  AppendedObstacleDiffsOnlyItself();
  MaxDimClampsAxes();
  FadeMaskExcludesAndRebakes();
  ProfiledPrismFollowsSilhouette();
  VoxelBudgetGrowsVoxels();
  if (g_failures == 0) std::printf("voxel_occupancy_tests: all passed\n");
  return g_failures == 0 ? 0 : 1;
}
