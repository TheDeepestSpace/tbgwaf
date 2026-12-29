#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

namespace tactics {

struct Scene;

// Coarse world-occupancy grid for voxel ambient occlusion (issue #447).
//
// The static scene (obstacle prisms, massing details, walk-surface slabs and
// the ground heightfield) is rasterised conservatively into a regular grid of
// binary voxels: a voxel is solid when any primitive's envelope touches its
// box, so a 0.3-thick wall occludes even at a 2-unit grid. The renderer
// uploads the buffer as a 3D texture and marches AO rays through it; this
// class itself is GL-free so the bake is unit-testable and available to the
// headless build.
//
// Re-bakes are incremental: the grid is split into kChunk^3-voxel chunks, and
// when only the world-change revision moved (destruction), just the chunks
// around primitives whose envelope changed are re-rasterised. A map change,
// a grid-resolution change or a shrunk primitive list triggers a full bake.
class VoxelOccupancy {
 public:
  static constexpr int kChunk = 16;  // Chunk edge, in voxels.

  // Camera-faded (see-through) primitives, excluded from the bake so the
  // cutaway's AO reads as if the faded shell were gone -- the screen-space
  // term already sees the world that way because the opaque pass skips
  // faded geometry, and a sealed voxel interior would darken everything
  // behind the ghost to the occlusion cap (PR #448 review). Each vector is
  // indexed like its scene container; nonzero = faded. Null vectors (or
  // indices past a vector's end) mean not faded.
  struct FadeMask {
    const std::vector<char>* obstacles = nullptr;
    const std::vector<char>* massing = nullptr;
    const std::vector<char>* surfaces = nullptr;
  };

  // Refreshes the grid for `scene`. `revision` is the caller's world-change
  // counter (GameLogic::SightRevision()); while it and the fade mask are
  // unchanged the call is a no-op. `voxelSize` is the requested resolution
  // in world units; it is grown automatically when the map would exceed the
  // voxel budget (mobile memory) or `maxDim` voxels along any axis (the GL
  // 3D-texture limit; 0 = unconstrained). A changed fade mask re-rasterises
  // just the chunks around the primitives whose fade state flipped, like a
  // world change. Returns true when any voxels changed; the changed chunks
  // stay listed in DirtyChunks() until ClearDirty().
  bool Update(const Scene& scene, unsigned long long revision, float voxelSize,
              int maxDim = 0, const FadeMask* fade = nullptr);

  bool Baked() const { return baked_; }
  glm::vec3 Origin() const { return origin_; }
  float VoxelSize() const { return voxelSize_; }  // Effective (after the budget clamp).
  glm::ivec3 Dims() const { return dims_; }
  glm::ivec3 ChunkDims() const { return chunkDims_; }
  // dims.x * dims.y * dims.z occupancy bytes (0 or 255), x fastest, then y,
  // then z -- the layout glTexImage3D expects for a (x, y, z) texture.
  const std::vector<uint8_t>& Voxels() const { return voxels_; }
  size_t VoxelBytes() const { return voxels_.size(); }

  // Chunks touched by Update calls since the last ClearDirty, as linear
  // chunk indices ((cz * chunkDims.y + cy) * chunkDims.x + cx).
  const std::vector<int>& DirtyChunks() const { return dirtyChunks_; }
  void ClearDirty() { dirtyChunks_.clear(); }
  // Voxel index range [min, max) of a chunk, clamped to the grid.
  void ChunkRange(int chunkIndex, glm::ivec3* lo, glm::ivec3* hi) const;

  bool Occupied(int x, int y, int z) const;
  bool OccupiedAtWorld(const glm::vec3& p) const;

  // Chunks re-rasterised by the most recent Update (bake-cost metric).
  int LastRasterizedChunks() const { return lastRasterizedChunks_; }

 private:
  // Alive-envelope snapshot of one scene primitive, used to detect what a
  // world change moved and which chunks that dirties.
  struct PrimBox {
    glm::vec3 min{0.0f}, max{0.0f};
    bool alive = false;
    bool operator==(const PrimBox& o) const {
      return alive == o.alive && min == o.min && max == o.max;
    }
  };

  // One snapshot vector per scene container, so appending to one (rubble
  // obstacles) never shifts the others' indices in the diff.
  struct PrimSnapshot {
    std::vector<PrimBox> obstacles, massing, surfaces;
  };

  void Configure(const Scene& scene, float requestedVoxelSize, int maxDim);
  void SnapshotPrims(const Scene& scene, PrimSnapshot* out) const;
  void TerrainTileHashes(const Scene& scene, std::vector<uint64_t>* out) const;
  void RasterizeChunk(const Scene& scene, int cx, int cy, int cz);
  void MarkChunksOf(const PrimBox& box, std::vector<char>* mark) const;

  bool baked_ = false;
  unsigned long long revision_ = 0;
  // The fade mask the current bake used (empty = nothing faded), kept so an
  // unchanged mask stays a no-op and SnapshotPrims/RasterizeChunk agree on
  // which primitives the bake drops.
  std::vector<char> fadeObstacles_, fadeMassing_, fadeSurfaces_;
  float requestedVoxelSize_ = 0.0f;
  float voxelSize_ = 1.0f;
  glm::vec3 origin_{0.0f};
  glm::ivec3 dims_{0};
  glm::ivec3 chunkDims_{0};
  std::vector<uint8_t> voxels_;
  PrimSnapshot prims_;
  std::vector<uint64_t> terrainTiles_;   // Ground-sample hash per chunk XZ tile.
  std::vector<int> dirtyChunks_;
  int lastRasterizedChunks_ = 0;
};

}  // namespace tactics
