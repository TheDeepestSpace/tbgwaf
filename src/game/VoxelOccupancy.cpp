#include "game/VoxelOccupancy.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

#include "game/Scene.h"
#include "game/Types.h"

namespace tactics {
namespace {

// Keeps the grid inside a mobile-friendly memory budget (12 MiB of R8
// texels): when the requested resolution would exceed it, the voxel size is
// grown until the map fits. Ultra's 0.5-unit voxels are honoured on small
// maps and degrade gracefully on the big generated cities.
constexpr size_t kMaxVoxels = 12u * 1024u * 1024u;
constexpr float kMargin = 2.0f;         // World padding around the playable square.
constexpr float kDeckThickness = 0.45f; // Walk surfaces are drawn as slabs this thick.

// Separating-axis test between a convex polygon and an axis-aligned rect in
// XZ. Winding does not matter; touching counts as intersecting (the bake is
// conservative on purpose: thin walls must occlude at any grid resolution).
bool ConvexPolyIntersectsRect(const std::vector<glm::vec2>& poly, glm::vec2 lo, glm::vec2 hi) {
  float minX = std::numeric_limits<float>::max(), maxX = -minX;
  float minY = std::numeric_limits<float>::max(), maxY = -minY;
  for (const glm::vec2& v : poly) {
    minX = std::min(minX, v.x);
    maxX = std::max(maxX, v.x);
    minY = std::min(minY, v.y);
    maxY = std::max(maxY, v.y);
  }
  if (maxX < lo.x || minX > hi.x || maxY < lo.y || minY > hi.y) return false;
  const glm::vec2 corners[4] = {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
  const size_t n = poly.size();
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 edge = poly[(i + 1) % n] - poly[i];
    const glm::vec2 axis(-edge.y, edge.x);
    float pMin = std::numeric_limits<float>::max(), pMax = -pMin;
    for (const glm::vec2& v : poly) {
      const float d = glm::dot(axis, v);
      pMin = std::min(pMin, d);
      pMax = std::max(pMax, d);
    }
    float rMin = std::numeric_limits<float>::max(), rMax = -rMin;
    for (const glm::vec2& c : corners) {
      const float d = glm::dot(axis, c);
      rMin = std::min(rMin, d);
      rMax = std::max(rMax, d);
    }
    if (pMax < rMin || rMax < pMin) return false;
  }
  return true;
}

uint64_t HashFloats(const float* data, size_t count, uint64_t hash) {
  for (size_t i = 0; i < count; ++i) {
    uint32_t bits;
    static_assert(sizeof(bits) == sizeof(float), "");
    std::memcpy(&bits, &data[i], sizeof(bits));
    hash ^= bits;
    hash *= 1099511628211ull;  // FNV-1a.
  }
  return hash;
}

bool ObstacleAlive(const Obstacle& o) {
  // navOnly prisms (cliff-edge walls, tree stand-ins, the boundary ring) are
  // never drawn; the terrain/tree meshes own their look, so they must not
  // occlude either. Rubble is included with its rest envelope: a chunk still
  // in flight shades its landing spot a moment early, which is invisible at
  // AO strength next to re-baking per animation frame.
  if (o.dead || o.navOnly) return false;
  return o.bounds.max.y > o.bounds.min.y;
}

bool MassingAlive(const MassingDetail& d) { return !d.dead && d.footprint.size() >= 3; }

bool SurfaceAlive(const WalkSurface& s) {
  return !s.dead && !s.climbProxy && s.vertices.size() >= 3;
}

// A fade mask shorter than its container (or absent) leaves the tail unfaded.
bool FadedAt(const std::vector<char>& mask, size_t i) { return i < mask.size() && mask[i] != 0; }

bool FadedAt(const std::vector<char>* mask, size_t i) {
  return mask && i < mask->size() && (*mask)[i] != 0;
}

bool SameFade(const std::vector<char>& stored, const std::vector<char>* incoming, size_t count) {
  for (size_t i = 0; i < count; ++i) {
    if (FadedAt(stored, i) != FadedAt(incoming, i)) return false;
  }
  return true;
}

void CopyFade(const std::vector<char>* incoming, std::vector<char>* out) {
  if (incoming) {
    *out = *incoming;
  } else {
    out->clear();
  }
}

}  // namespace

void VoxelOccupancy::ChunkRange(int chunkIndex, glm::ivec3* lo, glm::ivec3* hi) const {
  const int cx = chunkIndex % chunkDims_.x;
  const int cy = (chunkIndex / chunkDims_.x) % chunkDims_.y;
  const int cz = chunkIndex / (chunkDims_.x * chunkDims_.y);
  *lo = glm::ivec3(cx, cy, cz) * kChunk;
  *hi = glm::min(*lo + kChunk, dims_);
}

bool VoxelOccupancy::Occupied(int x, int y, int z) const {
  if (x < 0 || y < 0 || z < 0 || x >= dims_.x || y >= dims_.y || z >= dims_.z) return false;
  return voxels_[(static_cast<size_t>(z) * dims_.y + y) * dims_.x + x] != 0;
}

bool VoxelOccupancy::OccupiedAtWorld(const glm::vec3& p) const {
  if (!baked_ || voxelSize_ <= 0.0f) return false;
  const glm::vec3 local = (p - origin_) / voxelSize_;
  return Occupied(static_cast<int>(std::floor(local.x)), static_cast<int>(std::floor(local.y)),
                  static_cast<int>(std::floor(local.z)));
}

void VoxelOccupancy::Configure(const Scene& scene, float requestedVoxelSize, int maxDim) {
  const float half = scene.mapHalfExtent + kMargin;
  float yMin = 0.0f, yMax = 2.0f;
  for (const float h : scene.ground.heights) {
    yMin = std::min(yMin, h);
    yMax = std::max(yMax, h);
  }
  for (const Obstacle& o : scene.obstacles) {
    if (ObstacleAlive(o)) yMax = std::max(yMax, o.bounds.max.y);
  }
  for (const MassingDetail& d : scene.massing) {
    if (MassingAlive(d)) yMax = std::max(yMax, d.y1);
  }
  for (const WalkSurface& s : scene.walkSurfaces) {
    if (!SurfaceAlive(s)) continue;
    for (const glm::vec3& v : s.vertices) yMax = std::max(yMax, v.y);
  }
  yMin -= 1.0f;
  yMax += 1.0f;
  float size = std::max(requestedVoxelSize, 0.25f);
  glm::ivec3 dims;
  for (;;) {
    dims = glm::max(glm::ivec3(glm::ceil(glm::vec3(2.0f * half, yMax - yMin, 2.0f * half) / size)),
                    glm::ivec3(1));
    const size_t volume =
        static_cast<size_t>(dims.x) * static_cast<size_t>(dims.y) * static_cast<size_t>(dims.z);
    const int longest = std::max(dims.x, std::max(dims.y, dims.z));
    if (volume <= kMaxVoxels && (maxDim <= 0 || longest <= maxDim)) break;
    size *= 1.26f;  // ~cube root of 2: halves the voxel count per iteration.
  }
  voxelSize_ = size;
  origin_ = glm::vec3(-half, yMin, -half);
  dims_ = dims;
  chunkDims_ = (dims + glm::ivec3(kChunk - 1)) / kChunk;
  voxels_.assign(
      static_cast<size_t>(dims.x) * static_cast<size_t>(dims.y) * static_cast<size_t>(dims.z), 0);
}

void VoxelOccupancy::SnapshotPrims(const Scene& scene, PrimSnapshot* out) const {
  out->obstacles.clear();
  out->massing.clear();
  out->surfaces.clear();
  out->obstacles.reserve(scene.obstacles.size());
  out->massing.reserve(scene.massing.size());
  out->surfaces.reserve(scene.walkSurfaces.size());
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const Obstacle& o = scene.obstacles[i];
    PrimBox box;
    box.alive = ObstacleAlive(o) && !FadedAt(fadeObstacles_, i);
    if (box.alive) {
      box.min = o.bounds.min;
      box.max = o.bounds.max;
      if (o.footprint.size() >= 3) {
        glm::vec2 lo(std::numeric_limits<float>::max()), hi(-std::numeric_limits<float>::max());
        for (const glm::vec2& v : o.footprint) {
          lo = glm::min(lo, v);
          hi = glm::max(hi, v);
        }
        box.min.x = lo.x;
        box.min.z = lo.y;
        box.max.x = hi.x;
        box.max.z = hi.y;
      }
    }
    out->obstacles.push_back(box);
  }
  for (size_t i = 0; i < scene.massing.size(); ++i) {
    const MassingDetail& d = scene.massing[i];
    PrimBox box;
    box.alive = MassingAlive(d) && !FadedAt(fadeMassing_, i);
    if (box.alive) {
      glm::vec2 lo(std::numeric_limits<float>::max()), hi(-std::numeric_limits<float>::max());
      for (const glm::vec2& v : d.footprint) {
        lo = glm::min(lo, v);
        hi = glm::max(hi, v);
      }
      box.min = glm::vec3(lo.x, d.y0, lo.y);
      box.max = glm::vec3(hi.x, d.y1, hi.y);
    }
    out->massing.push_back(box);
  }
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const WalkSurface& s = scene.walkSurfaces[i];
    PrimBox box;
    box.alive = SurfaceAlive(s) && !FadedAt(fadeSurfaces_, i);
    if (box.alive) {
      glm::vec3 lo(std::numeric_limits<float>::max()), hi(-std::numeric_limits<float>::max());
      for (const glm::vec3& v : s.vertices) {
        lo = glm::min(lo, v);
        hi = glm::max(hi, v);
      }
      lo.y -= kDeckThickness;
      box.min = lo;
      box.max = hi;
    }
    out->surfaces.push_back(box);
  }
}

void VoxelOccupancy::TerrainTileHashes(const Scene& scene, std::vector<uint64_t>* out) const {
  out->assign(static_cast<size_t>(chunkDims_.x) * chunkDims_.z, 1469598103934665603ull);
  const HeightField& ground = scene.ground;
  if (ground.Empty() || ground.step <= 0.0f) return;
  const float tile = voxelSize_ * kChunk;
  for (int cz = 0; cz < chunkDims_.z; ++cz) {
    for (int cx = 0; cx < chunkDims_.x; ++cx) {
      const float x0 = origin_.x + cx * tile, x1 = x0 + tile;
      const float z0 = origin_.z + cz * tile, z1 = z0 + tile;
      // Sample index range overlapping the tile, padded one sample so a
      // bilinear/mesh query at the tile edge is covered.
      const int ix0 = std::max(0, static_cast<int>(std::floor((x0 - ground.minX) / ground.step)) - 1);
      const int ix1 = std::min(ground.nx - 1,
                               static_cast<int>(std::ceil((x1 - ground.minX) / ground.step)) + 1);
      const int iz0 = std::max(0, static_cast<int>(std::floor((z0 - ground.minZ) / ground.step)) - 1);
      const int iz1 = std::min(ground.nz - 1,
                               static_cast<int>(std::ceil((z1 - ground.minZ) / ground.step)) + 1);
      uint64_t hash = 1469598103934665603ull;
      for (int iz = iz0; iz <= iz1; ++iz) {
        if (ix1 < ix0) break;
        hash = HashFloats(&ground.heights[static_cast<size_t>(iz) * ground.nx + ix0],
                          static_cast<size_t>(ix1 - ix0 + 1), hash);
      }
      (*out)[static_cast<size_t>(cz) * chunkDims_.x + cx] = hash;
    }
  }
}

void VoxelOccupancy::MarkChunksOf(const PrimBox& box, std::vector<char>* mark) const {
  if (!box.alive || voxelSize_ <= 0.0f) return;
  const glm::vec3 lo = (box.min - origin_) / voxelSize_;
  const glm::vec3 hi = (box.max - origin_) / voxelSize_;
  const int cx0 = std::clamp(static_cast<int>(std::floor(lo.x)) / kChunk, 0, chunkDims_.x - 1);
  const int cy0 = std::clamp(static_cast<int>(std::floor(lo.y)) / kChunk, 0, chunkDims_.y - 1);
  const int cz0 = std::clamp(static_cast<int>(std::floor(lo.z)) / kChunk, 0, chunkDims_.z - 1);
  const int cx1 = std::clamp(static_cast<int>(std::ceil(hi.x)) / kChunk, 0, chunkDims_.x - 1);
  const int cy1 = std::clamp(static_cast<int>(std::ceil(hi.y)) / kChunk, 0, chunkDims_.y - 1);
  const int cz1 = std::clamp(static_cast<int>(std::ceil(hi.z)) / kChunk, 0, chunkDims_.z - 1);
  for (int cz = cz0; cz <= cz1; ++cz)
    for (int cy = cy0; cy <= cy1; ++cy)
      for (int cx = cx0; cx <= cx1; ++cx)
        (*mark)[(static_cast<size_t>(cz) * chunkDims_.y + cy) * chunkDims_.x + cx] = 1;
}

void VoxelOccupancy::RasterizeChunk(const Scene& scene, int cx, int cy, int cz) {
  const glm::ivec3 lo = glm::ivec3(cx, cy, cz) * kChunk;
  const glm::ivec3 hi = glm::min(lo + kChunk, dims_);
  const float s = voxelSize_;
  const auto index = [this](int x, int y, int z) {
    return (static_cast<size_t>(z) * dims_.y + y) * dims_.x + x;
  };
  for (int z = lo.z; z < hi.z; ++z)
    for (int y = lo.y; y < hi.y; ++y)
      std::fill(&voxels_[index(lo.x, y, z)], &voxels_[index(hi.x - 1, y, z)] + 1, uint8_t{0});

  // Terrain: fill every voxel fully below the rendered ground surface at its
  // column center. With empty ground (flat y = 0) this still fills the layer
  // below y = 0, so downward-grazing rays terminate instead of leaking.
  for (int z = lo.z; z < hi.z; ++z) {
    for (int x = lo.x; x < hi.x; ++x) {
      const float wx = origin_.x + (x + 0.5f) * s;
      const float wz = origin_.z + (z + 0.5f) * s;
      const float h = scene.ground.MeshHeightAt(wx, wz);
      const int below =
          std::min(hi.y, static_cast<int>(std::floor((h - origin_.y) / s + 1e-4f)));
      for (int y = lo.y; y < below; ++y) voxels_[index(x, y, z)] = 255;
    }
  }

  const glm::vec3 chunkMin = origin_ + glm::vec3(lo) * s;
  const glm::vec3 chunkMax = origin_ + glm::vec3(hi) * s;
  constexpr float kEps = 1e-3f;  // Touching-only contact does not fill a voxel.
  // Voxel index range [b, e) covering world interval [a, bHi] along one axis,
  // clamped to the chunk; conservative (partial overlap counts).
  const auto range = [s](float a, float b, float o, int lo_, int hi_, int* outLo, int* outHi) {
    *outLo = std::max(lo_, static_cast<int>(std::floor((a - o) / s)));
    *outHi = std::min(hi_, static_cast<int>(std::ceil((b - o) / s)));
  };
  // Fill the voxels of column (x, z) overlapping world heights (yLo, yHi).
  // The bottom is conservative (a thin slab always lands in some voxel), but
  // a top-straddling voxel less than half covered whose solid continues in
  // the voxel below is shaved off: figures stand on tops (roofs, decks,
  // terrain terraces), and phantom solid above the surface would make the
  // AO rays that graze it self-occlude the whole surface.
  const auto fillColumn = [&](int x, int z, float yLo, float yHi) {
    int y0, y1;
    range(yLo, yHi, origin_.y, lo.y, hi.y, &y0, &y1);
    for (int y = y0; y < y1; ++y) {
      const float vb = origin_.y + y * s;
      const float vt = vb + s;
      if (vt <= yLo + kEps || vb >= yHi - kEps) continue;
      if (yHi < vb + 0.5f * s && yLo < vb) continue;  // Shaved top voxel.
      voxels_[index(x, y, z)] = 255;
    }
  };

  // One convex XZ prism (obstacle footprint, massing detail), y0..y1.
  const auto rasterPrism = [&](const std::vector<glm::vec2>& poly, const glm::vec3& bMin,
                               const glm::vec3& bMax) {
    if (bMax.x < chunkMin.x || bMin.x > chunkMax.x || bMax.z < chunkMin.z ||
        bMin.z > chunkMax.z || bMax.y < chunkMin.y || bMin.y > chunkMax.y) {
      return;
    }
    int x0, x1, z0, z1;
    range(bMin.x, bMax.x, origin_.x, lo.x, hi.x, &x0, &x1);
    range(bMin.z, bMax.z, origin_.z, lo.z, hi.z, &z0, &z1);
    for (int z = z0; z < z1; ++z) {
      for (int x = x0; x < x1; ++x) {
        const glm::vec2 sqLo(origin_.x + x * s + kEps, origin_.z + z * s + kEps);
        const glm::vec2 sqHi(origin_.x + (x + 1) * s - kEps, origin_.z + (z + 1) * s - kEps);
        if (poly.size() >= 3) {
          if (!ConvexPolyIntersectsRect(poly, sqLo, sqHi)) continue;
        } else if (bMax.x <= sqLo.x || bMin.x >= sqHi.x || bMax.z <= sqLo.y ||
                   bMin.z >= sqHi.y) {
          continue;
        }
        fillColumn(x, z, bMin.y, bMax.y);
      }
    }
  };

  // A profiled prism (Obstacle::profile): the box prism intersected with a
  // convex (u, y) silhouette extruded through the thickness. Houses carve
  // pitched roofs out of it (attic, cross gable, garage lid), so filling the
  // whole bounding prism would bury every roof slope under phantom solid and
  // the AO rays leaving the drawn surface would self-occlude (dark blotches
  // on the slopes, PR #546 review). Fill each column only across the
  // silhouette's y-range over the column's u-span instead.
  const auto rasterProfiledPrism = [&](const Obstacle& o) {
    const glm::vec3 bMin = o.bounds.min, bMax = o.bounds.max;
    if (bMax.x < chunkMin.x || bMin.x > chunkMax.x || bMax.z < chunkMin.z ||
        bMin.z > chunkMax.z || bMax.y < chunkMin.y || bMin.y > chunkMax.y) {
      return;
    }
    const glm::vec2 a = o.footprint[0];
    const glm::vec2 ab = o.footprint[1] - a;
    const float len = glm::length(ab);
    if (len < 1e-5f) return;
    const glm::vec2 d = ab / len;  // u axis: along footprint edge 0 -> 1.
    int x0, x1, z0, z1;
    range(bMin.x, bMax.x, origin_.x, lo.x, hi.x, &x0, &x1);
    range(bMin.z, bMax.z, origin_.z, lo.z, hi.z, &z0, &z1);
    for (int z = z0; z < z1; ++z) {
      for (int x = x0; x < x1; ++x) {
        const glm::vec2 sqLo(origin_.x + x * s + kEps, origin_.z + z * s + kEps);
        const glm::vec2 sqHi(origin_.x + (x + 1) * s - kEps, origin_.z + (z + 1) * s - kEps);
        if (!ConvexPolyIntersectsRect(o.footprint, sqLo, sqHi)) continue;
        float u0 = std::numeric_limits<float>::max(), u1 = -u0;
        const glm::vec2 corners[4] = {sqLo, {sqHi.x, sqLo.y}, sqHi, {sqLo.x, sqHi.y}};
        for (const glm::vec2& c : corners) {
          const float u = glm::dot(c - a, d);
          u0 = std::min(u0, u);
          u1 = std::max(u1, u);
        }
        // The silhouette clipped to the column's u-slab: its y-range is the
        // column's solid span (convex, so the range is one interval).
        float yLo = std::numeric_limits<float>::max(), yHi = -yLo;
        const size_t n = o.profile.size();
        for (size_t i = 0; i < n; ++i) {
          const glm::vec2 p = o.profile[i], q = o.profile[(i + 1) % n];
          if (p.x >= u0 && p.x <= u1) {
            yLo = std::min(yLo, p.y);
            yHi = std::max(yHi, p.y);
          }
          for (const float u : {u0, u1}) {
            if ((p.x < u) != (q.x < u)) {
              const float y = p.y + (u - p.x) / (q.x - p.x) * (q.y - p.y);
              yLo = std::min(yLo, y);
              yHi = std::max(yHi, y);
            }
          }
        }
        if (yLo > yHi) continue;  // The column lies past the silhouette's ends.
        fillColumn(x, z, yLo, yHi);
      }
    }
  };

  static const std::vector<glm::vec2> kNoPoly;
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const Obstacle& o = scene.obstacles[i];
    if (!ObstacleAlive(o) || FadedAt(fadeObstacles_, i)) continue;
    if (o.profile.size() >= 3 && o.footprint.size() == 4) {
      rasterProfiledPrism(o);
      continue;
    }
    rasterPrism(o.footprint.size() >= 3 ? o.footprint : kNoPoly, o.bounds.min, o.bounds.max);
  }
  for (size_t i = 0; i < scene.massing.size(); ++i) {
    const MassingDetail& d = scene.massing[i];
    if (!MassingAlive(d) || FadedAt(fadeMassing_, i)) continue;
    glm::vec2 fLo(std::numeric_limits<float>::max()), fHi(-std::numeric_limits<float>::max());
    for (const glm::vec2& v : d.footprint) {
      fLo = glm::min(fLo, v);
      fHi = glm::max(fHi, v);
    }
    rasterPrism(d.footprint, glm::vec3(fLo.x, d.y0, fLo.y), glm::vec3(fHi.x, d.y1, fHi.y));
  }

  // Walk surfaces: a possibly sloped slab kDeckThickness below the surface
  // plane, so long ramps fill a thin following band, not their whole AABB.
  std::vector<glm::vec2> poly;
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const WalkSurface& surface = scene.walkSurfaces[i];
    if (!SurfaceAlive(surface) || FadedAt(fadeSurfaces_, i)) continue;
    glm::vec3 vLo(std::numeric_limits<float>::max()), vHi(-std::numeric_limits<float>::max());
    for (const glm::vec3& v : surface.vertices) {
      vLo = glm::min(vLo, v);
      vHi = glm::max(vHi, v);
    }
    if (vHi.x < chunkMin.x || vLo.x > chunkMax.x || vHi.z < chunkMin.z || vLo.z > chunkMax.z ||
        vHi.y < chunkMin.y || vLo.y - kDeckThickness > chunkMax.y) {
      continue;
    }
    poly.clear();
    glm::vec3 normal(0.0f);
    for (size_t i = 0; i < surface.vertices.size(); ++i) {
      const glm::vec3& a = surface.vertices[i];
      const glm::vec3& b = surface.vertices[(i + 1) % surface.vertices.size()];
      normal += glm::cross(a, b);  // Newell plane normal.
      poly.emplace_back(a.x, a.z);
    }
    const bool planar = std::fabs(normal.y) > 1e-5f;
    const float planeD = planar ? glm::dot(normal, surface.vertices[0]) : 0.0f;
    int x0, x1, z0, z1;
    range(vLo.x, vHi.x, origin_.x, lo.x, hi.x, &x0, &x1);
    range(vLo.z, vHi.z, origin_.z, lo.z, hi.z, &z0, &z1);
    for (int z = z0; z < z1; ++z) {
      for (int x = x0; x < x1; ++x) {
        const glm::vec2 sqLo(origin_.x + x * s + kEps, origin_.z + z * s + kEps);
        const glm::vec2 sqHi(origin_.x + (x + 1) * s - kEps, origin_.z + (z + 1) * s - kEps);
        if (!ConvexPolyIntersectsRect(poly, sqLo, sqHi)) continue;
        float top = vHi.y, bottom = vLo.y - kDeckThickness;
        if (planar) {
          float hMin = std::numeric_limits<float>::max(), hMax = -hMin;
          const glm::vec2 corners[4] = {sqLo, {sqHi.x, sqLo.y}, sqHi, {sqLo.x, sqHi.y}};
          for (const glm::vec2& c : corners) {
            const float h = (planeD - normal.x * c.x - normal.z * c.y) / normal.y;
            hMin = std::min(hMin, h);
            hMax = std::max(hMax, h);
          }
          top = std::min(top, hMax);
          bottom = std::max(bottom, hMin - kDeckThickness);
          if (top < bottom) continue;
        }
        fillColumn(x, z, bottom, top);
      }
    }
  }
}

bool VoxelOccupancy::Update(const Scene& scene, unsigned long long revision, float voxelSize,
                            int maxDim, const FadeMask* fade) {
  voxelSize = std::max(voxelSize, 0.25f);
  const bool sameGrid = baked_ && requestedVoxelSize_ == voxelSize &&
                        origin_.x == -(scene.mapHalfExtent + kMargin);
  const bool sameFade =
      SameFade(fadeObstacles_, fade ? fade->obstacles : nullptr, scene.obstacles.size()) &&
      SameFade(fadeMassing_, fade ? fade->massing : nullptr, scene.massing.size()) &&
      SameFade(fadeSurfaces_, fade ? fade->surfaces : nullptr, scene.walkSurfaces.size());
  if (sameGrid && revision == revision_ && sameFade) return false;
  if (!sameFade) {
    CopyFade(fade ? fade->obstacles : nullptr, &fadeObstacles_);
    CopyFade(fade ? fade->massing : nullptr, &fadeMassing_);
    CopyFade(fade ? fade->surfaces : nullptr, &fadeSurfaces_);
  }

  PrimSnapshot prims;
  SnapshotPrims(scene, &prims);
  // A shrunk primitive list means a different scene (Reset / rewind), not a
  // world change (those only append); so does anything poking above the
  // baked Y range (a new, taller map reusing the old extent).
  bool fresh = prims.obstacles.size() < prims_.obstacles.size() ||
               prims.massing.size() < prims_.massing.size() ||
               prims.surfaces.size() < prims_.surfaces.size();
  if (baked_ && !fresh) {
    const float gridTop = origin_.y + static_cast<float>(dims_.y) * voxelSize_;
    for (const std::vector<PrimBox>* list : {&prims.obstacles, &prims.massing, &prims.surfaces}) {
      for (const PrimBox& box : *list) {
        if (box.alive && box.max.y > gridTop) {
          fresh = true;
          break;
        }
      }
    }
  }

  std::vector<char> mark;
  if (!sameGrid || fresh) {
    Configure(scene, voxelSize, maxDim);
    requestedVoxelSize_ = voxelSize;
    mark.assign(static_cast<size_t>(chunkDims_.x) * chunkDims_.y * chunkDims_.z, 1);
    TerrainTileHashes(scene, &terrainTiles_);
  } else {
    mark.assign(static_cast<size_t>(chunkDims_.x) * chunkDims_.y * chunkDims_.z, 0);
    // Per-container diff: appending to one container (rubble obstacles)
    // must not shift the others' indices into a whole-city re-bake.
    const auto diff = [&](const std::vector<PrimBox>& now, const std::vector<PrimBox>& then) {
      for (size_t i = 0; i < now.size(); ++i) {
        if (i < then.size() && now[i] == then[i]) continue;
        if (i < then.size()) MarkChunksOf(then[i], &mark);
        MarkChunksOf(now[i], &mark);
      }
    };
    diff(prims.obstacles, prims_.obstacles);
    diff(prims.massing, prims_.massing);
    diff(prims.surfaces, prims_.surfaces);
    std::vector<uint64_t> tiles;
    TerrainTileHashes(scene, &tiles);
    for (int cz = 0; cz < chunkDims_.z; ++cz) {
      for (int cx = 0; cx < chunkDims_.x; ++cx) {
        const size_t tile = static_cast<size_t>(cz) * chunkDims_.x + cx;
        if (tiles[tile] == terrainTiles_[tile]) continue;
        for (int cy = 0; cy < chunkDims_.y; ++cy) {
          mark[(static_cast<size_t>(cz) * chunkDims_.y + cy) * chunkDims_.x + cx] = 1;
        }
      }
    }
    terrainTiles_ = std::move(tiles);
  }

  int rasterized = 0;
  const bool hadDirty = !dirtyChunks_.empty();  // mark[] already dedupes within one call.
  for (int cz = 0; cz < chunkDims_.z; ++cz) {
    for (int cy = 0; cy < chunkDims_.y; ++cy) {
      for (int cx = 0; cx < chunkDims_.x; ++cx) {
        const int chunk = (cz * chunkDims_.y + cy) * chunkDims_.x + cx;
        if (!mark[chunk]) continue;
        RasterizeChunk(scene, cx, cy, cz);
        if (!hadDirty ||
            std::find(dirtyChunks_.begin(), dirtyChunks_.end(), chunk) == dirtyChunks_.end()) {
          dirtyChunks_.push_back(chunk);
        }
        ++rasterized;
      }
    }
  }
  lastRasterizedChunks_ = rasterized;
  prims_ = std::move(prims);
  revision_ = revision;
  baked_ = true;
  return rasterized > 0;
}

}  // namespace tactics
