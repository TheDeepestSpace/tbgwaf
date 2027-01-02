#include "game/NavMesh.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <queue>
#include <utility>

#include "game/Raycast.h"
#include "game/Geometry.h"
#include "game/Scene.h"

namespace tactics {
namespace {

constexpr float kEps = 1e-4f;
glm::vec3 SurfaceTransition(const WalkSurface& a, const WalkSurface& b);

// Climb-top cells are inset from the obstacle's own footprint so an agent
// standing on top doesn't have its center placed right at (or past) the
// edge. Smaller than `kAgentRadius` so even a 1.2x1.2 crate keeps a usable
// top surface.

struct ZInterval {
  float lo, hi;
};

std::vector<ZInterval> MergeIntervals(std::vector<ZInterval> intervals) {
  std::sort(intervals.begin(), intervals.end(),
            [](const ZInterval& a, const ZInterval& b) { return a.lo < b.lo; });
  std::vector<ZInterval> merged;
  for (const auto& iv : intervals) {
    if (!merged.empty() && iv.lo <= merged.back().hi + kEps) {
      merged.back().hi = std::max(merged.back().hi, iv.hi);
    } else {
      merged.push_back(iv);
    }
  }
  return merged;
}

struct Portal {
  glm::vec2 left, right;
};

// Twice the signed area of triangle (a, b, c) in the XZ plane.
float TriArea2(glm::vec2 a, glm::vec2 b, glm::vec2 c) {
  const glm::vec2 ab = b - a;
  const glm::vec2 ac = c - a;
  return ac.x * ab.y - ab.x * ac.y;
}

// Simple stupid funnel algorithm: pulls a path from `start` to `goal` taut
// through a sequence of portals, bending only at portal endpoints (i.e.
// obstacle corners). Appends the corners and `goal` (not `start`) to `out`.
// `outPortal` (optional) receives, per appended point, the portal it lies
// on: 1-based index into `inner` for a corner, inner.size() + 1 for `goal`.
// Indices never decrease along the path.
void Funnel(glm::vec2 start, glm::vec2 goal, const std::vector<Portal>& inner,
            std::vector<glm::vec2>* out, std::vector<size_t>* outPortal = nullptr) {
  std::vector<Portal> portals;
  portals.push_back({start, start});
  portals.insert(portals.end(), inner.begin(), inner.end());
  portals.push_back({goal, goal});

  glm::vec2 apex = start, left = start, right = start;
  size_t leftIdx = 0, rightIdx = 0;
  for (size_t i = 1; i < portals.size(); ++i) {
    const glm::vec2 newLeft = portals[i].left;
    const glm::vec2 newRight = portals[i].right;

    if (TriArea2(apex, right, newRight) <= 0.0f) {
      if (apex == right || TriArea2(apex, left, newRight) > 0.0f) {
        right = newRight;
        rightIdx = i;
      } else {
        out->push_back(left);
        if (outPortal) outPortal->push_back(leftIdx);
        apex = left;
        right = left;
        rightIdx = leftIdx;
        i = leftIdx;
        continue;
      }
    }
    if (TriArea2(apex, left, newLeft) >= 0.0f) {
      if (apex == left || TriArea2(apex, right, newLeft) < 0.0f) {
        left = newLeft;
        leftIdx = i;
      } else {
        out->push_back(right);
        if (outPortal) outPortal->push_back(rightIdx);
        apex = right;
        left = right;
        leftIdx = rightIdx;
        i = rightIdx;
        continue;
      }
    }
  }
  out->push_back(goal);
  if (outPortal) outPortal->push_back(portals.size() - 1);
}

// Parameter t in [0, 1] along a -> b where it crosses the line through the
// portal p -> q. A segment running along the portal (parallel) reports
// `fallback`: every point of it is on the seam, so any choice is on it.
float PortalCrossingParam(glm::vec2 a, glm::vec2 b, glm::vec2 p, glm::vec2 q, float fallback) {
  const glm::vec2 d = b - a, e = q - p;
  const float denom = d.x * e.y - d.y * e.x;
  if (std::fabs(denom) < 1e-9f) return fallback;
  const glm::vec2 w = p - a;
  return std::clamp((w.x * e.y - w.y * e.x) / denom, 0.0f, 1.0f);
}

// The stretch of boundary two level-adjacent patches share without sharing
// both its corners: an edge of one lying along an edge of the other (a
// balcony slab whose inner edge is the middle of a room floor's facade
// edge). Writes the overlap's XZ ends and returns true when it is longer
// than a few centimetres and both patches sit at one height along it.
bool PartialSharedSeam(const WalkSurface& a, const WalkSurface& b, glm::vec2* u, glm::vec2* v) {
  constexpr float kOnLine = 1e-3f, kLevel = 0.01f, kMinSeam = 0.05f;
  const size_t na = a.vertices.size(), nb = b.vertices.size();
  if (na < 3 || nb < 3) return false;
  for (size_t i = 0; i < na; ++i) {
    const glm::vec3 a0 = a.vertices[i], a1 = a.vertices[(i + 1) % na];
    const glm::vec2 p(a0.x, a0.z), d = glm::vec2(a1.x, a1.z) - p;
    const float len = glm::length(d);
    if (len < kMinSeam) continue;
    const glm::vec2 dir = d / len;
    for (size_t j = 0; j < nb; ++j) {
      const glm::vec3 b0 = b.vertices[j], b1 = b.vertices[(j + 1) % nb];
      const glm::vec2 q0 = glm::vec2(b0.x, b0.z) - p, q1 = glm::vec2(b1.x, b1.z) - p;
      if (std::fabs(dir.x * q0.y - dir.y * q0.x) > kOnLine ||
          std::fabs(dir.x * q1.y - dir.y * q1.x) > kOnLine) {
        continue;
      }
      const float t0 = std::max(0.0f, std::min(glm::dot(q0, dir), glm::dot(q1, dir)));
      const float t1 = std::min(len, std::max(glm::dot(q0, dir), glm::dot(q1, dir)));
      if (t1 - t0 < kMinSeam) continue;
      const glm::vec2 s0 = p + dir * t0, s1 = p + dir * t1;
      bool level = true;
      for (const glm::vec2& s : {s0, s1}) {
        level &= std::fabs(SurfaceHeightAt(a, s.x, s.y) - SurfaceHeightAt(b, s.x, s.y)) < kLevel;
      }
      if (!level) continue;
      *u = s0;
      *v = s1;
      return true;
    }
  }
  return false;
}

// True if axis-aligned rectangle `cell` and `rect` share a border segment of
// positive length (touching along one axis while overlapping on the other).
bool RectsAdjacent(const NavCell& cell, const AABB& rect) {
  const bool xTouch =
      std::fabs(cell.xMax - rect.min.x) < kEps || std::fabs(cell.xMin - rect.max.x) < kEps;
  const bool zOverlap = cell.zMin < rect.max.z - kEps && cell.zMax > rect.min.z + kEps;
  if (xTouch && zOverlap) return true;

  const bool zTouch =
      std::fabs(cell.zMax - rect.min.z) < kEps || std::fabs(cell.zMin - rect.max.z) < kEps;
  const bool xOverlap = cell.xMin < rect.max.x - kEps && cell.xMax > rect.min.x + kEps;
  return zTouch && xOverlap;
}

}  // namespace

namespace {
NavRegion SquareRegion(float halfExtent) {
  return NavRegion{-halfExtent, halfExtent, -halfExtent, halfExtent};
}

// Nav-only walls (cliff-edge guards) take the reduced kNavWallPad so figures
// can stand at the brink of a level. Curb furniture is knee-to-head-high
// scenery a figure may brush (like roof furniture), so it takes half the pad:
// a full pad on both it and the building behind it sealed the strip between
// them, leaving a blank stretch of navmesh instead of a hole around the item.
// Everything else gets body clearance.
float ObstaclePad(const Obstacle& obstacle, float agentRadius) {
  if (obstacle.navOnly) return std::min(agentRadius, constants::kNavWallPad);
  if (obstacle.kind == ObstacleKind::StreetFurniture) return 0.5f * agentRadius;
  return agentRadius;
}

// Sutherland-Hodgman against one half-plane: keeps {p : dot(n, p) >= d}.
std::vector<glm::vec2> ClipToHalfPlane(const std::vector<glm::vec2>& polygon, glm::vec2 n,
                                       float d) {
  std::vector<glm::vec2> out;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i];
    const glm::vec2 b = polygon[(i + 1) % polygon.size()];
    const float da = glm::dot(n, a) - d;
    const float db = glm::dot(n, b) - d;
    if (da >= 0.0f) out.push_back(a);
    if ((da >= 0.0f) != (db >= 0.0f) && std::fabs(da - db) > 1e-7f) {
      out.push_back(a + (b - a) * (da / (da - db)));
    }
  }
  return out;
}

// Issue #156 tunnels: an obstacle standing on a tunnel roof (a building or
// cover item of the restored level above) may straddle the bore's edge in
// XZ. The stretch over the bore has a full road's headroom beneath it, so
// only the parts outside the bore may block the ground mesh; keeping the
// whole footprint would seal the tunnel below. True (with `outPieces` set
// to the blocking pieces: convex, possibly overlapping - harmless for
// blockers) only when some bore actually clipped the footprint; an
// uninvolved obstacle keeps its original form.
bool GroundBlockingPieces(const Obstacle& obstacle, const std::vector<TerrainTunnel>* tunnels,
                          std::vector<std::vector<glm::vec2>>* outPieces) {
  if (!tunnels || tunnels->empty()) return false;
  std::vector<std::vector<glm::vec2>> pieces = {ObstacleFootprint(obstacle)};
  bool clipped = false;
  for (const TerrainTunnel& tunnel : *tunnels) {
    if (tunnel.bore.size() < 3 || tunnel.roof.empty()) continue;
    // Only something resting on (or above) this roof: anything lower - the
    // road's own clutter near a portal, the unseen tunnel-wall blockers -
    // stands in the bore itself and blocks normally.
    if (obstacle.bounds.min.y < tunnel.roof.front().y - 0.25f) continue;
    std::vector<glm::vec2> bore = tunnel.bore;
    if (PolygonSignedArea(bore) < 0.0f) std::reverse(bore.begin(), bore.end());
    std::vector<std::vector<glm::vec2>> next;
    for (const std::vector<glm::vec2>& piece : pieces) {
      // Overlap test: the piece clipped into the bore. No overlap keeps it.
      std::vector<glm::vec2> inside = piece;
      for (size_t e = 0; e < bore.size() && inside.size() >= 3; ++e) {
        const glm::vec2 a = bore[e], b = bore[(e + 1) % bore.size()];
        const glm::vec2 inward = glm::normalize(glm::vec2(-(b - a).y, (b - a).x));
        inside = ClipToHalfPlane(inside, inward, glm::dot(inward, a));
      }
      if (inside.size() < 3 || PolygonArea(inside) < 1e-3f) {
        next.push_back(piece);
        continue;
      }
      clipped = true;
      // piece \ bore as one convex clip per bore edge (their union is exact).
      for (size_t e = 0; e < bore.size(); ++e) {
        const glm::vec2 a = bore[e], b = bore[(e + 1) % bore.size()];
        const glm::vec2 outward = glm::normalize(glm::vec2((b - a).y, -(b - a).x));
        std::vector<glm::vec2> outside = ClipToHalfPlane(piece, outward, glm::dot(outward, a));
        if (outside.size() >= 3 && PolygonArea(outside) > 1e-3f) {
          next.push_back(std::move(outside));
        }
      }
    }
    pieces = std::move(next);
  }
  if (clipped) *outPieces = std::move(pieces);
  return clipped;
}
// The obstacle's footprint grown by `pad`. A sharp building corner's wall
// piece (issue #301) would miter into a spike reaching metres past the corner
// (sealing e.g. a tunnel beside it), so non-rectangular walls are also held
// to their bounds plus the pad.
std::vector<glm::vec2> PaddedFootprint(const Obstacle& obstacle, float pad) {
  const std::vector<glm::vec2> f = ObstacleFootprint(obstacle);
  std::vector<glm::vec2> out = ExpandConvexPolygon(f, pad);
  const bool rectangle =
      f.size() == 4 && glm::distance(f[2] - f[1], f[3] - f[0]) < 0.01f;
  if (obstacle.kind != ObstacleKind::Wall || rectangle) return out;
  const AABB& b = obstacle.bounds;
  out = ClipToHalfPlane(out, {1.0f, 0.0f}, b.min.x - pad);
  out = ClipToHalfPlane(out, {-1.0f, 0.0f}, -(b.max.x + pad));
  out = ClipToHalfPlane(out, {0.0f, 1.0f}, b.min.z - pad);
  return ClipToHalfPlane(out, {0.0f, -1.0f}, -(b.max.z + pad));
}
}  // namespace

void NavMesh::Build(const std::vector<AABB>& obstacles, float mapHalfExtent, float agentRadius) {
  std::vector<Obstacle> typed;
  typed.reserve(obstacles.size());
  for (const AABB& bounds : obstacles) typed.push_back(Obstacle{bounds});
  Build(typed, SquareRegion(mapHalfExtent), agentRadius, nullptr, nullptr);
}

namespace {

// What a figure steps over without breaking stride: a stub left at the foot
// of a breach, a debris chunk lying flat on the ground.
constexpr float kStepOver = constants::kStepOverHeight;

// A fractured wall piece (Obstacle::profile, see game/Destruction.h) only
// blocks walking where its silhouette crosses the band a figure's body
// occupies: from a stub's height it can step over, up to its head. Narrows
// such a piece to that part of its footprint -- so a breach is a doorway
// exactly where the torn edges leave room -- or to nothing (`out->footprint`
// empty) when the silhouette stays clear of the band. False for plain prisms.
bool NarrowToWalkBand(const Obstacle& obstacle, const HeightField& heights, Obstacle* out,
                      float ground = 0.0f) {
  if (obstacle.profile.size() < 3 || obstacle.footprint.size() != 4) return false;
  const std::vector<glm::vec2>& f = obstacle.footprint;
  const glm::vec2 along = f[1] - f[0];
  const float len = glm::length(along);
  if (len < 1e-5f) return false;
  if (!heights.Empty()) {
    ground = heights.HeightAt(f[0].x, f[0].y);
    for (const glm::vec2& v : f) ground = std::max(ground, heights.HeightAt(v.x, v.y));
  }
  // Pieces up on a storey keep their footprint: the band is a ground rule.
  if (obstacle.bounds.min.y - ground >= constants::kUnitHeight) return false;
  const float lo = ground + kStepOver, hi = ground + constants::kUnitHeight;
  float u0 = 1e30f, u1 = -1e30f;
  const size_t n = obstacle.profile.size();
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 p = obstacle.profile[i], q = obstacle.profile[(i + 1) % n];
    if (p.y >= lo && p.y <= hi) {
      u0 = std::min(u0, p.x);
      u1 = std::max(u1, p.x);
    }
    for (const float y : {lo, hi}) {
      if ((p.y < y) != (q.y < y) && std::fabs(q.y - p.y) > 1e-9f) {
        const float u = p.x + (q.x - p.x) * ((y - p.y) / (q.y - p.y));
        u0 = std::min(u0, u);
        u1 = std::max(u1, u);
      }
    }
  }
  *out = obstacle;
  out->profile.clear();
  if (u1 - u0 < 1e-3f) {
    out->footprint.clear();
    return true;
  }
  const glm::vec2 d = along / len, tv = f[3] - f[0];
  const glm::vec2 s0 = f[0] + d * u0, s1 = f[0] + d * u1;
  out->footprint = {s0, s1, s1 + tv, s0 + tv};
  out->bounds.min.x = out->bounds.max.x = s0.x;
  out->bounds.min.z = out->bounds.max.z = s0.y;
  for (const glm::vec2& v : out->footprint) {
    out->bounds.min.x = std::min(out->bounds.min.x, v.x);
    out->bounds.max.x = std::max(out->bounds.max.x, v.x);
    out->bounds.min.z = std::min(out->bounds.min.z, v.y);
    out->bounds.max.z = std::max(out->bounds.max.z, v.y);
  }
  return true;
}

void AddDeckBlockers(WalkSurface& surface, NavRegion bounds, const std::vector<Obstacle>& obstacles,
                     const std::vector<WalkSurface>& surfaces) {
  static const HeightField kFlat;
  // Project only solids crossing the body band on this deck. Include
  // newly fractured jambs and settled debris, never the deck below.
  const float y = surface.vertices.front().y;
  for (const Obstacle& o : obstacles) {
    const AABB& b = o.bounds;
    if (o.dead || b.max.y <= y + kStepOver || b.min.y >= y + constants::kUnitHeight ||
        b.max.x < bounds.xMin || b.min.x > bounds.xMax || b.max.z < bounds.zMin ||
        b.min.z > bounds.zMax) continue;
    Obstacle narrowed;
    auto poly = NarrowToWalkBand(o, kFlat, &narrowed, y) ? narrowed.footprint
                                                        : ObstacleFootprint(o);
    if (!o.rubble.outline.empty()) {
      poly = RubbleBandFootprint(o, y + kStepOver, y + constants::kUnitHeight);
    }
    if (poly.size() >= 3) surface.blockers.push_back(std::move(poly));
  }
  // A stair consumes headroom until the treads clear a standing
  // figure. Derive this from the live flight so removing it frees the deck.
  for (int n : surface.neighbors) {
    if (n < 0 || static_cast<size_t>(n) >= surfaces.size()) continue;
    const auto& flight = surfaces[n];
    if (!flight.stair || flight.vertices.size() != 4) continue;
    std::vector<glm::vec2> band;
    for (size_t k = 0; k < 4; ++k) {
      auto a = flight.vertices[k], b = flight.vertices[(k + 1) % 4];
      if (b.y < a.y) std::swap(a, b);
      if (std::fabs(a.y - y) > 0.01f || b.y < y + constants::kMinDeckHeadroom) continue;
      for (float h : {0.45f, constants::kMinDeckHeadroom}) {
        const auto p = glm::mix(a, b, h / (b.y - a.y));
        band.emplace_back(p.x, p.z);
      }
    }
    if (band.size() == 4 && SurfaceContainsXZ(surface, band[0].x, band[0].y)) {
      surface.blockers.push_back(ConvexHull2D(band));
    }
  }
}

}  // namespace

void NavMesh::Build(const std::vector<Obstacle>& obstacles, float mapHalfExtent,
                     float agentRadius, const HeightField* ground,
                     const std::vector<WalkSurface>* walkSurfaces,
                     const std::vector<TerrainTunnel>* tunnels) {
  Build(obstacles, SquareRegion(mapHalfExtent), agentRadius, ground, walkSurfaces, tunnels);
}

void NavMesh::Build(const std::vector<Obstacle>& allObstacles, const NavRegion& region,
                     float agentRadius, const HeightField* ground,
                     const std::vector<WalkSurface>* walkSurfaces,
                     const std::vector<TerrainTunnel>* tunnels) {
  // Anything starting at or above head height over the ground beneath it
  // (door lintels, roof slabs, upper storeys) can be walked under, so it
  // never blocks the ground mesh. Measured above the highest ground under
  // the bounds, so a prism standing on a raised terrain level still blocks.
  static const HeightField kFlat;
  const HeightField& heights = ground ? *ground : kFlat;
  std::vector<Obstacle> obstacles;
  obstacles.reserve(allObstacles.size());
  for (const Obstacle& original : allObstacles) {
    if (original.dead) continue;  // Removed by a world change.
    Obstacle narrowed;
    const Obstacle& obstacle =
        NarrowToWalkBand(original, heights, &narrowed) ? narrowed : original;
    if (obstacle.footprint.empty() && !original.footprint.empty()) continue;  // Clear of the band.
    const AABB& b = obstacle.bounds;
    float groundTop = 0.0f;
    if (!heights.Empty()) {
      groundTop = heights.HeightAt(0.5f * (b.min.x + b.max.x), 0.5f * (b.min.z + b.max.z));
      if (obstacle.footprint.size() >= 3) {
        // Polygon prisms: the footprint's own corners. The bounding box's
        // corners of a skewed footprint can lie outside it, on terrain higher
        // than the ground under the building, which made overhead ceiling
        // slabs of enterable buildings block the whole interior (#321).
        for (const glm::vec2& v : obstacle.footprint) groundTop = std::max(groundTop, heights.HeightAt(v.x, v.y));
      } else {
        for (const float x : {b.min.x, b.max.x}) {
          for (const float z : {b.min.z, b.max.z}) groundTop = std::max(groundTop, heights.HeightAt(x, z));
        }
      }
    }
    if (b.min.y - groundTop >= constants::kUnitHeight) continue;
    // Rubble blocks walking only where its true body crosses the band a
    // standing figure occupies: the low tail of a chunk is stepped over and
    // the high reach of a slab leaning on a wall is walked beside, so its
    // blocking footprint is the body's silhouette clipped to that band --
    // not the whole vertical envelope of the tilted prism, whose hull (plus
    // agent padding) blankets open ground and can box a figure in next to a
    // blast with no move left at all.
    Obstacle banded;
    const Obstacle* blocking = &obstacle;
    if (obstacle.kind == ObstacleKind::Rubble) {
      const std::vector<glm::vec2> bandFootprint =
          RubbleBandFootprint(obstacle, groundTop + kStepOver, groundTop + constants::kUnitHeight);
      if (!bandFootprint.empty()) {
        banded = obstacle;
        banded.footprint = bandFootprint;
        banded.bounds.min.x = banded.bounds.max.x = bandFootprint.front().x;
        banded.bounds.min.z = banded.bounds.max.z = bandFootprint.front().y;
        for (const glm::vec2& p : bandFootprint) {
          banded.bounds.min.x = std::min(banded.bounds.min.x, p.x);
          banded.bounds.max.x = std::max(banded.bounds.max.x, p.x);
          banded.bounds.min.z = std::min(banded.bounds.min.z, p.y);
          banded.bounds.max.z = std::max(banded.bounds.max.z, p.y);
        }
        blocking = &banded;
      } else if (obstacle.rubble.outline.size() >= 3 || b.max.y - groundTop <= kStepOver) {
        // Clear of the band (or, without a body record, lying no higher
        // than a step): walked over like the stub at the foot of a breach.
        continue;
      }
    }
    std::vector<std::vector<glm::vec2>> pieces;
    if (!GroundBlockingPieces(*blocking, tunnels, &pieces)) {
      obstacles.push_back(*blocking);
      continue;
    }
    // Straddles a tunnel bore: block with the clipped pieces only, each a
    // polygon obstacle of its own with bounds shrunk to fit.
    for (std::vector<glm::vec2>& piece : pieces) {
      Obstacle part = *blocking;
      part.bounds.min.x = part.bounds.max.x = piece.front().x;
      part.bounds.min.z = part.bounds.max.z = piece.front().y;
      for (const glm::vec2& p : piece) {
        part.bounds.min.x = std::min(part.bounds.min.x, p.x);
        part.bounds.max.x = std::max(part.bounds.max.x, p.x);
        part.bounds.min.z = std::min(part.bounds.min.z, p.y);
        part.bounds.max.z = std::max(part.bounds.max.z, p.y);
      }
      part.footprint = std::move(piece);
      obstacles.push_back(std::move(part));
    }
  }
  links_.clear();
  spans_.clear();
  linkRoutes_.clear();
  ground_ = ground ? *ground : HeightField{};
  // Only the walk surfaces touching the window: a windowed build covers what
  // one move can reach, and a surface wholly outside it (an upper floor
  // across town) can neither be stood on nor shortcut a route that fits the
  // budget. Links to dropped surfaces go with them. This keeps the all-pairs
  // surface routing (see BuildSurfaceCaches) proportional to the window, not
  // to every building interior on the map.
  walkSurfaces_.clear();
  gates_.clear();
  surfaceGates_.clear();
  gateEdges_.clear();
  if (walkSurfaces) {
    std::vector<int> remap(walkSurfaces->size(), -1);
    for (size_t i = 0; i < walkSurfaces->size(); ++i) {
      const WalkSurface& surface = (*walkSurfaces)[i];
      if (surface.vertices.empty()) continue;
      float xMin = surface.vertices[0].x, xMax = xMin, zMin = surface.vertices[0].z, zMax = zMin;
      for (const glm::vec3& v : surface.vertices) {
        xMin = std::min(xMin, v.x);
        xMax = std::max(xMax, v.x);
        zMin = std::min(zMin, v.z);
        zMax = std::max(zMax, v.z);
      }
      if (xMax < region.xMin - agentRadius || xMin > region.xMax + agentRadius ||
          zMax < region.zMin - agentRadius || zMin > region.zMax + agentRadius) {
        continue;
      }
      remap[i] = static_cast<int>(walkSurfaces_.size());
      walkSurfaces_.push_back(surface);
      if (surface.furnished) {
        AddDeckBlockers(walkSurfaces_.back(), {xMin, xMax, zMin, zMax}, allObstacles, *walkSurfaces);
      }
    }
    for (WalkSurface& surface : walkSurfaces_) {
      std::vector<int> kept;
      for (int n : surface.neighbors) {
        if (n >= 0 && static_cast<size_t>(n) < remap.size() && remap[n] >= 0) {
          kept.push_back(remap[n]);
        }
      }
      surface.neighbors = std::move(kept);
    }
  }
  LinkTunnelRoofs(allObstacles);
  BuildSurfaceCaches(agentRadius);
  polygonMode_ = false;
  paddedPolygons_.clear();
  paddedPolygons_.reserve(obstacles.size());
  paddedPolygonPad_.clear();
  for (const Obstacle& obstacle : obstacles) {
    polygonMode_ |= !obstacle.footprint.empty();
    paddedPolygons_.push_back(PaddedFootprint(obstacle, ObstaclePad(obstacle, agentRadius)));
    paddedPolygonPad_.push_back(ObstaclePad(obstacle, agentRadius));
  }
  AddLowDeckBlockers(agentRadius);
  BuildPolygonGrid();
  BuildGroundMesh(obstacles, region, agentRadius);
}

void NavMesh::BuildPolygonGrid() {
  polyGrid_.clear();
  polyGridAlways_.clear();
  polyGridNx_ = polyGridNz_ = 0;
  // PointInConvexPolygon's default tolerance, on the edge cross product.
  constexpr float kTolerance = 1e-4f;
  constexpr float kMaxInflate = 4.0f;
  std::vector<glm::vec4> boxes(paddedPolygons_.size());  // Inflated (xMin, zMin, xMax, zMax).
  std::vector<bool> boxed(paddedPolygons_.size(), false);
  glm::vec2 lo(std::numeric_limits<float>::infinity()), hi(-std::numeric_limits<float>::infinity());
  for (size_t p = 0; p < paddedPolygons_.size(); ++p) {
    const std::vector<glm::vec2>& polygon = paddedPolygons_[p];
    const size_t n = polygon.size();
    if (n < 3) continue;  // Never contains anything.
    // Each edge admits points up to tolerance / length outside it; at a
    // corner of interior angle theta that grows to offset / sin(theta / 2).
    float minEdge = std::numeric_limits<float>::infinity(), minHalfSin = 1.0f;
    const float area = PolygonSignedArea(polygon);
    glm::vec2 plo = polygon[0], phi = polygon[0];
    for (size_t i = 0; i < n; ++i) {
      const glm::vec2 v = polygon[i];
      const glm::vec2 toPrev = polygon[(i + n - 1) % n] - v, toNext = polygon[(i + 1) % n] - v;
      minEdge = std::min(minEdge, glm::length(toNext));
      const float lp = glm::length(toPrev), ln = glm::length(toNext);
      if (lp > 0.0f && ln > 0.0f) {
        const float c = std::clamp(glm::dot(toPrev, toNext) / (lp * ln), -1.0f, 1.0f);
        minHalfSin = std::min(minHalfSin, std::sqrt(std::max(0.0f, 0.5f * (1.0f - c))));
      } else {
        minHalfSin = 0.0f;
      }
      plo = glm::min(plo, v);
      phi = glm::max(phi, v);
      // The bound holds for convex outlines only; a reflex corner (the
      // turn against the winding) goes on the always-checked list.
      const float turn = toPrev.x * toNext.y - toPrev.y * toNext.x;
      if (turn != 0.0f && (turn > 0.0f) == (area > 0.0f)) minHalfSin = 0.0f;
    }
    const float inflate = minEdge > 0.0f && minHalfSin > 0.0f
                              ? kTolerance / minEdge / minHalfSin + 1e-3f
                              : std::numeric_limits<float>::infinity();
    if (!(inflate <= kMaxInflate)) {
      polyGridAlways_.push_back(static_cast<int>(p));
      continue;
    }
    boxes[p] = glm::vec4(plo - glm::vec2(inflate), phi + glm::vec2(inflate));
    boxed[p] = true;
    lo = glm::min(lo, glm::vec2(boxes[p].x, boxes[p].y));
    hi = glm::max(hi, glm::vec2(boxes[p].z, boxes[p].w));
  }
  if (!(lo.x <= hi.x && lo.y <= hi.y)) return;  // Nothing boxed.
  polyGridCell_ = std::max(2.0f, std::max(hi.x - lo.x, hi.y - lo.y) / 256.0f);
  polyGridMinX_ = lo.x;
  polyGridMinZ_ = lo.y;
  polyGridNx_ = static_cast<int>(std::floor((hi.x - lo.x) / polyGridCell_)) + 1;
  polyGridNz_ = static_cast<int>(std::floor((hi.y - lo.y) / polyGridCell_)) + 1;
  polyGrid_.assign(static_cast<size_t>(polyGridNx_) * polyGridNz_, {});
  const auto cellX = [&](float x) {
    return std::clamp(static_cast<int>(std::floor((x - polyGridMinX_) / polyGridCell_)), 0,
                      polyGridNx_ - 1);
  };
  const auto cellZ = [&](float z) {
    return std::clamp(static_cast<int>(std::floor((z - polyGridMinZ_) / polyGridCell_)), 0,
                      polyGridNz_ - 1);
  };
  for (size_t p = 0; p < paddedPolygons_.size(); ++p) {
    if (!boxed[p]) continue;
    for (int gz = cellZ(boxes[p].y); gz <= cellZ(boxes[p].w); ++gz) {
      for (int gx = cellX(boxes[p].x); gx <= cellX(boxes[p].z); ++gx) {
        polyGrid_[static_cast<size_t>(gz) * polyGridNx_ + gx].push_back(static_cast<int>(p));
      }
    }
  }
}

void NavMesh::BuildGroundMesh(const std::vector<Obstacle>& obstacles, const NavRegion& region,
                               float agentRadius) {
  cells_.clear();
  neighbors_.clear();
  paddedFootprints_.clear();
  region_ = region;

  struct Footprint {
    float xMin, xMax, zMin, zMax;
  };
  std::vector<Footprint> footprints;
  footprints.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) {
    const float pad = ObstaclePad(obstacle, agentRadius);
    Footprint fp;
    fp.xMin = std::max(region.xMin, obstacle.bounds.min.x - pad);
    fp.xMax = std::min(region.xMax, obstacle.bounds.max.x + pad);
    fp.zMin = std::max(region.zMin, obstacle.bounds.min.z - pad);
    fp.zMax = std::min(region.zMax, obstacle.bounds.max.z + pad);
    if (fp.xMax > fp.xMin + kEps && fp.zMax > fp.zMin + kEps) {
      footprints.push_back(fp);
      // Give the padded footprint a generous Y range so it can be reused
      // directly with the 3D LineOfSightClear ray/AABB test below.
      paddedFootprints_.push_back(
          AABB{glm::vec3(fp.xMin, -1.0f, fp.zMin), glm::vec3(fp.xMax, 1000.0f, fp.zMax)});
    }
  }

  // Polygon scenes: the cells must match what ground pathing (the padded
  // polygons) treats as free, not the looser padded AABBs, or thin gaps
  // between rotated footprints vanish from the mesh. Each polygon contributes
  // its own z-extent per strip, with strips subdivided so slanted edges are
  // followed closely; a cell is only ever emitted where the whole strip is free.
  constexpr float kPolygonStripStep = 0.5f;
  struct PolyBox {
    const std::vector<glm::vec2>* polygon;
    float xMin, xMax;
  };
  std::vector<PolyBox> polyBoxes;
  if (polygonMode_) {
    footprints.clear();
    for (const auto& polygon : paddedPolygons_) {
      if (polygon.size() < 3) continue;
      PolyBox box{&polygon, polygon[0].x, polygon[0].x};
      for (const glm::vec2& p : polygon) {
        box.xMin = std::min(box.xMin, p.x);
        box.xMax = std::max(box.xMax, p.x);
      }
      if (box.xMax < region.xMin || box.xMin > region.xMax) continue;
      polyBoxes.push_back(box);
    }
  }

  std::vector<float> xs = {region.xMin, region.xMax};
  for (const auto& fp : footprints) {
    xs.push_back(fp.xMin);
    xs.push_back(fp.xMax);
  }
  for (const PolyBox& box : polyBoxes) {
    for (const glm::vec2& p : *box.polygon) xs.push_back(std::clamp(p.x, region.xMin, region.xMax));
    for (float x = box.xMin + kPolygonStripStep; x < box.xMax; x += kPolygonStripStep) {
      xs.push_back(std::clamp(x, region.xMin, region.xMax));
    }
  }
  std::sort(xs.begin(), xs.end());
  xs.erase(std::unique(xs.begin(), xs.end(),
                        [](float a, float b) { return std::fabs(a - b) < kEps; }),
           xs.end());

  std::vector<std::vector<int>> cellsByStrip(xs.empty() ? 0 : xs.size() - 1);

  for (size_t i = 0; i + 1 < xs.size(); ++i) {
    const float stripXMin = xs[i];
    const float stripXMax = xs[i + 1];
    if (stripXMax - stripXMin < kEps) continue;
    const float stripCenterX = (stripXMin + stripXMax) * 0.5f;

    std::vector<ZInterval> blocked;
    for (const auto& fp : footprints) {
      if (fp.xMin <= stripCenterX && fp.xMax >= stripCenterX) {
        blocked.push_back({fp.zMin, fp.zMax});
      }
    }
    for (const PolyBox& box : polyBoxes) {
      if (box.xMax <= stripXMin + kEps || box.xMin >= stripXMax - kEps) continue;
      // z-extent of the convex polygon within the strip: vertices inside plus
      // edge crossings of the two strip boundaries.
      float lo = std::numeric_limits<float>::infinity();
      float hi = -lo;
      const auto& poly = *box.polygon;
      auto take = [&](float z) {
        lo = std::min(lo, z);
        hi = std::max(hi, z);
      };
      for (size_t k = 0; k < poly.size(); ++k) {
        const glm::vec2 a = poly[k];
        const glm::vec2 b = poly[(k + 1) % poly.size()];
        if (a.x >= stripXMin && a.x <= stripXMax) take(a.y);
        for (float x : {stripXMin, stripXMax}) {
          if ((a.x < x) != (b.x < x)) take(a.y + (b.y - a.y) * (x - a.x) / (b.x - a.x));
        }
      }
      if (hi > lo) blocked.push_back({std::max(lo, region.zMin), std::min(hi, region.zMax)});
    }
    std::vector<ZInterval> merged = MergeIntervals(std::move(blocked));

    float cursor = region.zMin;
    for (const auto& iv : merged) {
      if (iv.lo - cursor > kEps) {
        cellsByStrip[i].push_back(static_cast<int>(cells_.size()));
        cells_.push_back(NavCell{stripXMin, stripXMax, cursor, iv.lo, 0.0f});
      }
      cursor = std::max(cursor, iv.hi);
    }
    if (region.zMax - cursor > kEps) {
      cellsByStrip[i].push_back(static_cast<int>(cells_.size()));
      cells_.push_back(NavCell{stripXMin, stripXMax, cursor, region.zMax, 0.0f});
    }
  }

  neighbors_.resize(cells_.size());
  for (size_t i = 0; i + 1 < cellsByStrip.size(); ++i) {
    for (int aIdx : cellsByStrip[i]) {
      for (int bIdx : cellsByStrip[i + 1]) {
        const NavCell& a = cells_[aIdx];
        const NavCell& b = cells_[bIdx];
        const float zLo = std::max(a.zMin, b.zMin);
        const float zHi = std::min(a.zMax, b.zMax);
        if (zHi - zLo < kEps) continue;
        neighbors_[aIdx].push_back(bIdx);
        neighbors_[bIdx].push_back(aIdx);
      }
    }
  }
}

void NavMesh::BuildSurfaceCaches(float agentRadius) {
  const size_t n = walkSurfaces_.size();
  surfaceBlockers_.assign(n, {});
  for (size_t i = 0; i < n; ++i) {
    for (const auto& blocker : walkSurfaces_[i].blockers) {
      // Reduced padding: roof furniture and parapets are knee-to-waist-high
      // scenery a figure may brush, and a half pad on top of the parapet's own
      // thickness left a wide blank band between the wall and the reach.
      const float pad = walkSurfaces_[i].furnished ? agentRadius
                                                   : std::min(agentRadius, constants::kNavWallPad);
      auto padded = ExpandConvexPolygon(blocker, pad);
      if (padded.empty()) continue;
      glm::vec2 lo = padded.front(), hi = lo;
      for (const auto& p : padded) {
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
      }
      surfaceBlockers_[i].push_back({std::move(padded), lo, hi});
    }
  }
  surfaceFootprints_.assign(n, {});
  surfaceBounds_.assign(n, glm::vec4(0.0f));
  surfaceCenters_.assign(n, glm::vec3(0.0f));
  surfaceParent_.clear();
  surfaceGrid_.clear();
  gridNx_ = gridNz_ = 0;
  if (n == 0) return;

  const float inf = std::numeric_limits<float>::infinity();
  float minX = inf, minZ = inf, maxX = -inf, maxZ = -inf;
  float meanSpan = 0.0f;
  for (size_t i = 0; i < n; ++i) {
    glm::vec4 bounds(inf, inf, -inf, -inf);
    for (const glm::vec3& v : walkSurfaces_[i].vertices) {
      surfaceFootprints_[i].emplace_back(v.x, v.z);
      bounds.x = std::min(bounds.x, v.x);
      bounds.y = std::min(bounds.y, v.z);
      bounds.z = std::max(bounds.z, v.x);
      bounds.w = std::max(bounds.w, v.z);
    }
    // Padded to cover PointInConvexPolygon's boundary epsilon.
    constexpr float kBoundsPad = 1e-3f;
    bounds += glm::vec4(-kBoundsPad, -kBoundsPad, kBoundsPad, kBoundsPad);
    surfaceBounds_[i] = bounds;
    surfaceCenters_[i] = SurfaceCenter(walkSurfaces_[i]);
    if (walkSurfaces_[i].vertices.empty()) continue;
    minX = std::min(minX, bounds.x);
    minZ = std::min(minZ, bounds.y);
    maxX = std::max(maxX, bounds.z);
    maxZ = std::max(maxZ, bounds.w);
    meanSpan += std::max(bounds.z - bounds.x, bounds.w - bounds.y);
  }

  // Uniform grid sized to the typical surface so each covers a few cells.
  if (minX <= maxX) {
    gridCell_ = std::max(meanSpan / static_cast<float>(n), 0.5f);
    gridMinX_ = minX;
    gridMinZ_ = minZ;
    gridNx_ = std::min(256, static_cast<int>((maxX - minX) / gridCell_) + 1);
    gridNz_ = std::min(256, static_cast<int>((maxZ - minZ) / gridCell_) + 1);
    gridCell_ = std::max(gridCell_, std::max((maxX - minX) / gridNx_, (maxZ - minZ) / gridNz_));
    surfaceGrid_.assign(static_cast<size_t>(gridNx_) * gridNz_, {});
    const auto clampCell = [](int v, int count) { return std::max(0, std::min(count - 1, v)); };
    for (size_t i = 0; i < n; ++i) {
      if (walkSurfaces_[i].vertices.empty()) continue;
      const glm::vec4& b = surfaceBounds_[i];
      const int x0 = clampCell(static_cast<int>(std::floor((b.x - gridMinX_) / gridCell_)), gridNx_);
      const int x1 = clampCell(static_cast<int>(std::floor((b.z - gridMinX_) / gridCell_)), gridNx_);
      const int z0 = clampCell(static_cast<int>(std::floor((b.y - gridMinZ_) / gridCell_)), gridNz_);
      const int z1 = clampCell(static_cast<int>(std::floor((b.w - gridMinZ_) / gridCell_)), gridNz_);
      for (int gz = z0; gz <= z1; ++gz) {
        for (int gx = x0; gx <= x1; ++gx) {
          surfaceGrid_[static_cast<size_t>(gz) * gridNx_ + gx].push_back(static_cast<int>(i));
        }
      }
    }
  }

  // All-pairs shortest routes over the center-to-center surface graph: one
  // Dijkstra per source, done once here instead of per FindSurfacePath call.
  surfaceParent_.assign(n, std::vector<int>(n, -1));
  using Entry = std::pair<float, int>;
  std::vector<float> distance(n);
  for (size_t src = 0; src < n; ++src) {
    std::fill(distance.begin(), distance.end(), inf);
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    distance[src] = 0.0f;
    open.push({0.0f, static_cast<int>(src)});
    while (!open.empty()) {
      const auto [d, current] = open.top();
      open.pop();
      if (d != distance[current]) continue;
      for (int next : walkSurfaces_[current].neighbors) {
        if (next < 0 || static_cast<size_t>(next) >= n) continue;
        const float edge = glm::distance(surfaceCenters_[current], surfaceCenters_[next]);
        if (d + edge < distance[next]) {
          distance[next] = d + edge;
          surfaceParent_[src][next] = current;
          open.push({distance[next], next});
        }
      }
    }
    surfaceParent_[src][src] = -1;
  }
}

bool NavMesh::SurfaceContains(int surface, float x, float z) const {
  const glm::vec4& b = surfaceBounds_[surface];
  if (x < b.x || x > b.z || z < b.y || z > b.w) return false;
  return PointInConvexPolygon({x, z}, surfaceFootprints_[surface]);
}

bool NavMesh::SurfaceBlocked(int surface, float x, float z) const {
  for (const auto& b : surfaceBlockers_[surface]) {
    if (b.Overlaps({x - kEps, z - kEps}, {x + kEps, z + kEps}) &&
        PointInConvexPolygon({x, z}, b.polygon)) return true;
  }
  return false;
}

const std::vector<int>& NavMesh::SurfaceCandidates(float x, float z) const {
  static const std::vector<int> kNone;
  if (surfaceGrid_.empty()) return kNone;
  const int gx = static_cast<int>(std::floor((x - gridMinX_) / gridCell_));
  const int gz = static_cast<int>(std::floor((z - gridMinZ_) / gridCell_));
  if (gx < 0 || gz < 0 || gx >= gridNx_ || gz >= gridNz_) return kNone;
  return surfaceGrid_[static_cast<size_t>(gz) * gridNx_ + gx];
}

bool ReachField::Admits(const glm::vec3& p, float layerTolerance) const {
  if (nx <= 0 || nz <= 0 || step <= 0.0f) return false;
  const float inf = std::numeric_limits<float>::infinity();
  // Price of node (ix, iz) on p's layer: its reached sample there (grid or
  // stacked), or none. *height is the sample's surface height.
  const auto reachedPrice = [&](int ix, int iz, float* height) {
    if (ix < 0 || iz < 0 || ix >= nx || iz >= nz) return inf;
    const int node = iz * nx + ix;
    float best = inf;
    if (Reached(ix, iz) && std::fabs(p.y - surfaceY[node]) <= layerTolerance) {
      best = dist[node];
      *height = surfaceY[node];
    }
    auto it = std::lower_bound(stacked.begin(), stacked.end(), node,
                               [](const StackedSample& s, int n) { return s.node < n; });
    for (; it != stacked.end() && it->node == node; ++it) {
      if (it->endpointBlocked || it->dist > budget || it->dist >= best) continue;
      if (std::fabs(p.y - it->surfaceY) > layerTolerance) continue;
      best = it->dist;
      *height = it->surfaceY;
    }
    return best;
  };
  static const int kMoves[16][2] = {{1, 0},  {-1, 0}, {0, 1},  {0, -1}, {1, 1},  {1, -1},
                                    {-1, 1}, {-1, -1}, {2, 1},  {2, -1}, {-2, 1}, {-2, -1},
                                    {1, 2},  {1, -2}, {-1, 2}, {-1, -2}};
  const float fx = (p.x - minX) / step, fz = (p.z - minZ) / step;
  const int ix = static_cast<int>(std::floor(fx)), iz = static_cast<int>(std::floor(fz));
  const float u = std::clamp(fx - ix, 0.0f, 1.0f), v = std::clamp(fz - iz, 0.0f, 1.0f);
  float corner[4];
  float fallback = inf;
  bool priced = true;
  for (int k = 0; k < 4; ++k) {
    const int cx = ix + (k & 1), cz = iz + (k >> 1);
    float height = p.y;
    const float reached = reachedPrice(cx, cz, &height);
    if (std::isfinite(reached)) {
      corner[k] = reached;
      continue;
    }
    // Unreached: priced from its reached neighbours (the frontier overlay's
    // estimate), never below the budget. A wall node has no price.
    const bool inGrid = cx >= 0 && cz >= 0 && cx < nx && cz < nz;
    const int node = inGrid ? cz * nx + cx : -1;
    const bool wall = !inGrid || (!walkable.empty() && walkable[node] == 0 &&
                                  std::fabs(p.y - surfaceY[node]) <= layerTolerance);
    float estimate = inf;
    if (!wall) {
      for (const auto& m : kMoves) {
        float unused = 0.0f;
        const float d = reachedPrice(cx + m[0], cz + m[1], &unused);
        estimate = std::min(estimate, d + step * std::hypot(static_cast<float>(m[0]),
                                                            static_cast<float>(m[1])));
      }
    }
    corner[k] = std::isfinite(estimate) ? std::max(estimate, std::nextafter(budget, inf)) : inf;
    priced &= std::isfinite(corner[k]);
  }
  // A reached node within a cell and a half, plus the straight hop: p on
  // an obstacle's padded face (the walk's own edge) sits past the last
  // walkable node, with only unwalkable corners around it.
  for (int cz = iz - 1; cz <= iz + 2; ++cz) {
    for (int cx = ix - 1; cx <= ix + 2; ++cx) {
      const glm::vec2 at(minX + cx * step, minZ + cz * step);
      if (glm::distance(at, glm::vec2(p.x, p.z)) > 1.5f * step) continue;
      float height = p.y;
      const float reached = reachedPrice(cx, cz, &height);
      if (!std::isfinite(reached)) continue;
      fallback = std::min(fallback, reached + glm::distance(glm::vec3(at.x, height, at.y), p));
    }
  }
  for (const glm::vec4& seed : seeds) {
    const glm::vec3 at(seed);
    if (std::fabs(at.y - p.y) > layerTolerance) continue;
    if (glm::length(glm::vec2(at.x - p.x, at.z - p.z)) > 1.5f * step) continue;
    fallback = std::min(fallback, seed.w + glm::distance(at, p));
  }
  if (fallback <= budget) return true;
  if (!priced) return false;
  const float bottom = corner[0] + (corner[1] - corner[0]) * u;
  const float top = corner[2] + (corner[3] - corner[2]) * u;
  return bottom + (top - bottom) * v <= budget;
}

ReachField NavMesh::ComputeReachField(const glm::vec3& start, float budget, float step,
                                      const MovingBlockers* blockers) const {
  ReachField field;
  field.step = step;
  field.budget = budget;
  if (budget <= 0.0f || step <= 0.0f) return field;
  if (blockers && (blockers->trajectories.empty() || blockers->dt <= 0.0f ||
                   blockers->speed <= 0.0f)) {
    blockers = nullptr;
  }
  // Blocker position when the mover has walked `distance` of the field.
  const auto blockerSampleAt = [&](const std::vector<glm::vec3>& traj, float distance) {
    const float t = (blockers->distanceOffset + distance) / blockers->speed;
    const size_t i = static_cast<size_t>(std::max(0L, std::lround(t / blockers->dt)));
    return traj[std::min(i, traj.size() - 1)];
  };
  const auto blockedAt = [&](const glm::vec3& p, float distance) {
    for (const auto& traj : blockers->trajectories) {
      if (traj.empty()) continue;
      const glm::vec3 s = blockerSampleAt(traj, distance);
      if (glm::length(glm::vec2(p.x - s.x, p.z - s.z)) < blockers->radius &&
          std::fabs(p.y - s.y) < blockers->height) {
        return true;
      }
    }
    return false;
  };
  const int startSurface = FindWalkSurfaceContaining(start.x, start.z, start.y);
  if (startSurface < 0 && !IsWalkable(start.x, start.z)) return field;

  // Pre-price each landing reached within the budget once.
  std::vector<Landing> groundLandings, surfaceLandings;
  float reach = budget;
  if (TraversalsFrom(start)) {
    for (const Landing& landing : LandingsWithin(budget)) {
      (landing.surface < 0 ? groundLandings : surfaceLandings).push_back(landing);
      field.seeds.emplace_back(landing.exit, landing.cost);
      const glm::vec3 d = glm::abs(landing.exit - start);
      reach = std::max(reach, std::max(d.x, d.z) + budget - landing.cost);
    }
  }
  // Align the grid so the source is exactly a node.
  const int radius = static_cast<int>(std::ceil(reach / step));
  field.minX = start.x - radius * step;
  field.minZ = start.z - radius * step;
  field.nx = field.nz = 2 * radius + 1;
  const float inf = std::numeric_limits<float>::infinity();
  field.dist.assign(static_cast<size_t>(field.nx) * field.nz, inf);
  field.surfaceY.resize(field.dist.size(), 0.0f);
  field.parent.assign(field.dist.size(), -1);
  for (int iz = 0; iz < field.nz; ++iz) {
    for (int ix = 0; ix < field.nx; ++ix) {
      const float x = field.minX + ix * field.step;
      const float z = field.minZ + iz * field.step;
      field.surfaceY[iz * field.nx + ix] = ground_.HeightAt(x, z);
    }
  }

  // Exact signed distance from each node to the union of padded obstacle
  // outlines, for nodes near one (see ReachField::wallDist): negative inside
  // any padded polygon. The sign matters where outlines nest or overlap -- a
  // pier shaft inside its wider footing, abutting buildings -- because an
  // unsigned "distance to the nearest outline" there measures the inner,
  // non-blocking outline and warps the drawn boundary. The min over signed
  // per-polygon distances is exact outside the union and along its boundary.
  // Only near-contour values are ever drawn, so nodes farther than
  // kWallDistRange from every outline stay at infinity and skip the work.
  constexpr float kWallDistRange = 2.0f;
  // The drawn boundary sits this far off an obstacle's real face.
  constexpr float kFaceGap = 0.05f;
  const float windowMaxX = field.minX + (field.nx - 1) * step;
  const float windowMaxZ = field.minZ + (field.nz - 1) * step;
  int wallOutlines = 0;
  const auto pushWallSegs = [&](const std::vector<glm::vec2>& polygon, float inset, bool ground,
                                float yMin, float yMax) {
    const int outline = wallOutlines++;
    for (size_t e = 0; e < polygon.size(); ++e) {
      BoundarySeg seg;
      seg.outline = outline;
      seg.a = polygon[e];
      seg.b = polygon[(e + 1) % polygon.size()];
      seg.inset = inset;
      seg.ground = ground;
      seg.yMin = yMin;
      seg.yMax = yMax;
      field.wallSegs.push_back(seg);
    }
  };
  field.wallDist.assign(field.dist.size(), inf);
  for (size_t polygonIndex = 0; polygonIndex < paddedPolygons_.size(); ++polygonIndex) {
    const std::vector<glm::vec2>& polygon = paddedPolygons_[polygonIndex];
    if (polygon.size() < 3) continue;
    glm::vec2 lo = polygon[0], hi = polygon[0];
    for (const glm::vec2& v : polygon) {
      lo = glm::min(lo, v);
      hi = glm::max(hi, v);
    }
    if (hi.x >= field.minX - 1.0f && hi.y >= field.minZ - 1.0f && lo.x <= windowMaxX + 1.0f &&
        lo.y <= windowMaxZ + 1.0f) {
      const float pad =
          polygonIndex < paddedPolygonPad_.size() ? paddedPolygonPad_[polygonIndex] : 0.0f;
      pushWallSegs(polygon, std::max(0.0f, pad - kFaceGap), /*ground=*/true, 0.0f, 0.0f);
    }
    const auto nodeMin = [&](float v, float minV) {
      return std::max(0, static_cast<int>(std::floor((v - kWallDistRange - minV) / step)));
    };
    const int ix0 = nodeMin(lo.x, field.minX), iz0 = nodeMin(lo.y, field.minZ);
    const int ix1 = std::min(
        field.nx - 1, static_cast<int>(std::ceil((hi.x + kWallDistRange - field.minX) / step)));
    const int iz1 = std::min(
        field.nz - 1, static_cast<int>(std::ceil((hi.y + kWallDistRange - field.minZ) / step)));
    for (int iz = iz0; iz <= iz1; ++iz) {
      for (int ix = ix0; ix <= ix1; ++ix) {
        const glm::vec2 p(field.minX + ix * step, field.minZ + iz * step);
        float& best = field.wallDist[iz * field.nx + ix];
        float edge = inf;
        bool inside = true;  // ExpandConvexPolygon output is counter-clockwise.
        for (size_t e = 0; e < polygon.size(); ++e) {
          const glm::vec2 a = polygon[e];
          const glm::vec2 ab = polygon[(e + 1) % polygon.size()] - a;
          const glm::vec2 ap = p - a;
          inside &= ab.x * ap.y - ab.y * ap.x >= 0.0f;
          const float t =
              std::clamp(glm::dot(ap, ab) / std::max(glm::dot(ab, ab), 1e-12f), 0.0f, 1.0f);
          edge = std::min(edge, glm::length(ap - t * ab));
        }
        best = std::min(best, inside ? -edge : edge);
      }
    }
  }

  // Broadphase for the Dijkstra below (issue #256): testing every node and
  // every short edge against every padded blocker polygon is
  // O(nodes x polygons) and cost ~0.5 s per move click on urban maps. Bucket
  // the polygons into a coarse grid over the field window so each query only
  // tests the polygons whose bounding box overlaps its cell(s); skipping
  // polygons whose box cannot touch the query leaves every result unchanged.
  const float span = (field.nx - 1) * step;
  const float gridCell = std::max(1.0f, 4.0f * step);
  const int gridN = std::max(1, static_cast<int>(std::ceil(span / gridCell)));
  std::vector<std::vector<int>> gridBuckets(static_cast<size_t>(gridN) * gridN);
  const auto gridIndex = [&](float v, float minV) {
    return std::clamp(static_cast<int>((v - minV) / gridCell), 0, gridN - 1);
  };
  if (polygonMode_) {
    for (size_t p = 0; p < paddedPolygons_.size(); ++p) {
      const std::vector<glm::vec2>& polygon = paddedPolygons_[p];
      if (polygon.empty()) continue;
      glm::vec2 lo = polygon[0], hi = polygon[0];
      for (const glm::vec2& v : polygon) {
        lo = glm::min(lo, v);
        hi = glm::max(hi, v);
      }
      if (hi.x < field.minX || hi.y < field.minZ || lo.x > field.minX + span ||
          lo.y > field.minZ + span) {
        continue;
      }
      const int x0 = gridIndex(lo.x, field.minX), x1 = gridIndex(hi.x, field.minX);
      const int z0 = gridIndex(lo.y, field.minZ), z1 = gridIndex(hi.y, field.minZ);
      for (int gz = z0; gz <= z1; ++gz) {
        for (int gx = x0; gx <= x1; ++gx) {
          gridBuckets[static_cast<size_t>(gz) * gridN + gx].push_back(static_cast<int>(p));
        }
      }
    }
  }
  // True if `test` holds for some polygon bucketed near the XZ rectangle
  // [lo, hi] (which must lie inside the field window).
  const auto anyPolygonNear = [&](const glm::vec2& lo, const glm::vec2& hi, const auto& test) {
    const int x0 = gridIndex(lo.x, field.minX), x1 = gridIndex(hi.x, field.minX);
    const int z0 = gridIndex(lo.y, field.minZ), z1 = gridIndex(hi.y, field.minZ);
    for (int gz = z0; gz <= z1; ++gz) {
      for (int gx = x0; gx <= x1; ++gx) {
        for (int p : gridBuckets[static_cast<size_t>(gz) * gridN + gx]) {
          if (test(paddedPolygons_[p])) return true;
        }
      }
    }
    return false;
  };

  // 16-neighbour moves (8 king + 8 knight) keep grid distance close to
  // Euclidean (< ~2% error) while still routing around obstacles.
  static const int kMoves[16][2] = {{1, 0},  {-1, 0}, {0, 1},  {0, -1}, {1, 1},  {1, -1},
                                    {-1, 1}, {-1, -1}, {2, 1},  {2, -1}, {-2, 1}, {-2, -1},
                                    {1, 2},  {1, -2}, {-1, 2}, {-1, -2}};
  field.walkable.assign(field.dist.size(), -1);  // -1 unknown, 0/1 cached.
  auto nodeWalkable = [&](int ix, int iz) {
    char& w = field.walkable[iz * field.nx + ix];
    if (w < 0) {
      const glm::vec3 p = field.Node(ix, iz);
      if (!polygonMode_) {
        w = IsWalkable(p.x, p.z) ? 1 : 0;
      } else if (p.x < region_.xMin || p.x > region_.xMax || p.z < region_.zMin ||
                 p.z > region_.zMax) {
        // Same answer as IsWalkable, through the grid broadphase.
        w = 0;
      } else {
        w = anyPolygonNear({p.x, p.z}, {p.x, p.z},
                           [&](const std::vector<glm::vec2>& polygon) {
                             return PointInConvexPolygon({p.x, p.z}, polygon);
                           })
                ? 0
                : 1;
      }
    }
    return w == 1;
  };
  // Node position on the walked surface: distances then include the vertical
  // component over hilly terrain, matching FindPath's terrain-lifted paths.
  auto nodeWorld = [&](int ix, int iz) {
    glm::vec3 p = field.Node(ix, iz);
    p.y = ground_.HeightAt(p.x, p.z);
    return p;
  };

  {
    using Entry = std::pair<float, int>;
    std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
    if (startSurface < 0) {
      const int startIdx = radius * field.nx + radius;
      field.dist[startIdx] = 0.0f;
      open.push({0.0f, startIdx});
    } else {
      // Standing on a surface: ground is reachable by walking to any declared
      // ground connection and stepping off there (as FindPath allows). Price
      // the route to each foot and seed the ground search from it.
      const std::vector<glm::vec3> hints = {start};
      for (size_t entry = 0; entry < walkSurfaces_.size(); ++entry) {
        for (const glm::vec3& connection :
             GroundConnectionPoints(static_cast<int>(entry), &hints)) {
          std::vector<glm::vec3> path;
          if (!FindSurfacePath(startSurface, start, static_cast<int>(entry), connection, &path)) {
            continue;
          }
          float cost = 0.0f;
          for (size_t i = 0; i + 1 < path.size(); ++i) {
            cost += glm::distance(path[i], path[i + 1]);
          }
          if (cost > budget) continue;
          const int ix = static_cast<int>(std::lround((connection.x - field.minX) / step));
          const int iz = static_cast<int>(std::lround((connection.z - field.minZ) / step));
          if (ix < 0 || iz < 0 || ix >= field.nx || iz >= field.nz) continue;
          if (!nodeWalkable(ix, iz)) continue;
          const glm::vec3 node = nodeWorld(ix, iz);
          const float d = cost + glm::distance(glm::vec2(node.x, node.z),
                                               glm::vec2(connection.x, connection.z));
          const int idx = iz * field.nx + ix;
          if (d > budget || d >= field.dist[idx]) continue;
          field.dist[idx] = d;
          open.push({d, idx});
        }
      }
    }
    // Seed the same flood at reachable landings. These roots deliberately
    // have no grid parent, so a dodge can never smooth away a traversal.
    for (const Landing& landing : groundLandings) {
      const glm::vec3 exit = landing.exit;
      const int x = static_cast<int>(std::lround((exit.x - field.minX) / step));
      const int z = static_cast<int>(std::lround((exit.z - field.minZ) / step));
      if (x < 0 || z < 0 || x >= field.nx || z >= field.nz || !nodeWalkable(x, z)) continue;
      const int idx = z * field.nx + x;
      const float d = landing.cost + glm::distance(exit, nodeWorld(x, z));
      if (d > budget || d >= field.dist[idx]) continue;
      field.dist[idx] = d;
      open.push({d, idx});
    }
    while (!open.empty()) {
      const auto [d, idx] = open.top();
      open.pop();
      if (d > field.dist[idx]) continue;
      const int ix = idx % field.nx, iz = idx / field.nx;
      const glm::vec3 from = nodeWorld(ix, iz);
      for (const auto& m : kMoves) {
        const int jx = ix + m[0], jz = iz + m[1];
        if (jx < 0 || jz < 0 || jx >= field.nx || jz >= field.nz) continue;
        if (!nodeWalkable(jx, jz)) continue;
        const glm::vec3 to = nodeWorld(jx, jz);
        // Sheer faces (stair/ramp/level sides) are not walkable.
        const float run = std::hypot(to.x - from.x, to.z - from.z);
        const float midY = ground_.HeightAt(0.5f * (from.x + to.x), 0.5f * (from.z + to.z));
        const float half = constants::kMaxWalkSlope * 0.5f * run + 1e-3f;
        if (std::fabs(midY - from.y) > half || std::fabs(to.y - midY) > half) continue;
        const float nd = d + glm::distance(from, to);
        const int jdx = jz * field.nx + jx;
        if (nd > budget || nd >= field.dist[jdx]) continue;
        bool clear = true;
        if (polygonMode_) {
          const glm::vec2 a(from.x, from.z), b(to.x, to.z);
          clear = !anyPolygonNear(glm::min(a, b), glm::max(a, b),
                                  [&](const std::vector<glm::vec2>& polygon) {
                                    return SegmentEntersConvexPolygon(a, b, polygon);
                                  });
        } else {
          clear = LineOfSightClear(from, to, paddedFootprints_);
        }
        if (!clear) continue;
        if (blockers) {
          // Space-time gate: the step must keep clear of every moving figure
          // both at its end and midpoint, at the times the mover is there.
          const glm::vec3 mid(0.5f * (from.x + to.x), midY, 0.5f * (from.z + to.z));
          if (blockedAt(to, nd) || blockedAt(mid, 0.5f * (d + nd))) continue;
        }
        field.dist[jdx] = nd;
        field.parent[jdx] = idx;
        open.push({nd, jdx});
      }
    }
  }

  // Routing snapshot for the dodge planner: the elevated and roof passes
  // below overwrite grid cells they price cheaper, cutting the ground
  // parent chains mid-route.
  if (blockers) {
    field.groundDist = field.dist;
    field.groundParent = field.parent;
  }

  std::vector<float> entryCost(walkSurfaces_.size(), inf);
  std::vector<glm::vec3> entryPoint(walkSurfaces_.size());
  if (startSurface < 0) {
    // With moving blockers, the walk to a surface's ground entry must obey
    // their timing too, or a floor would show reachable while every route to
    // its stairs is blocked at the time the mover needs them. The ground
    // grid above is already blocker-aware, so the foot is priced off its
    // reached nodes (within kReachFootSnap, the same window the planner's
    // dodge snaps a climb's foot to, so what prices in also routes); a foot
    // with walkable nodes around it but none reached is unreachable in
    // time. Only a foot the grid cannot see at all (e.g. wedged between
    // padded outlines narrower than the lattice) falls back to the
    // blocker-blind exact path. Returns the cost, inf when blocked, or a
    // negative sentinel for "no verdict, use the exact path".
    const auto timedGroundCost = [&](const glm::vec3& foot) -> float {
      if (!blockers) return -1.0f;
      const int gx = static_cast<int>(std::lround((foot.x - field.minX) / step));
      const int gz = static_cast<int>(std::lround((foot.z - field.minZ) / step));
      const int r = static_cast<int>(std::ceil(kReachFootSnap / step));
      float best = inf;
      bool sawWalkable = false;
      for (int iz = gz - r; iz <= gz + r; ++iz) {
        for (int ix = gx - r; ix <= gx + r; ++ix) {
          if (ix < 0 || iz < 0 || ix >= field.nx || iz >= field.nz) continue;
          const float x = field.minX + ix * step;
          const float z = field.minZ + iz * step;
          if (std::hypot(x - foot.x, z - foot.z) > kReachFootSnap) continue;
          if (!IsWalkable(x, z)) continue;
          sawWalkable = true;
          const float d = field.dist[iz * field.nx + ix];
          if (d > budget) continue;
          best = std::min(best, d + std::hypot(x - foot.x, z - foot.z));
        }
      }
      // Routing crosses the foot point itself, so it must also be passable
      // when the mover gets there (a figure parked on it seals the entry
      // even when the ground beside stays reachable).
      if (std::isfinite(best)) return blockedAt(foot, best) ? inf : best;
      return sawWalkable ? inf : -1.0f;
    };
    for (size_t entry = 0; entry < walkSurfaces_.size(); ++entry) {
      for (const glm::vec3& connection : GroundConnectionPoints(static_cast<int>(entry))) {
        glm::vec3 groundConnection = connection;
        groundConnection.y = ground_.HeightAt(connection.x, connection.z);
        float length = timedGroundCost(groundConnection);
        if (std::isinf(length)) continue;  // Blocked in time; this foot is out.
        if (length < 0.0f) {
          std::vector<glm::vec3> path;
          if (!FindGroundPath(start, groundConnection, &path)) continue;
          length = 0.0f;
          for (size_t i = 0; i + 1 < path.size(); ++i) {
            length += glm::distance(path[i], path[i + 1]);
          }
        }
        length += glm::distance(groundConnection, connection);
        if (length < entryCost[entry]) {
          entryCost[entry] = length;
          entryPoint[entry] = connection;
        }
      }
    }
  }

  // Add the explicit stacked layer without ever connecting it merely because
  // it overlaps ground in XZ. A ground start must first route to a declared
  // ramp foot; a surface start remains on its connected surface component.
  const auto pathLength = [](const std::vector<glm::vec3>& path) {
    float length = 0.0f;
    for (size_t i = 0; i + 1 < path.size(); ++i) length += glm::distance(path[i], path[i + 1]);
    return length;
  };
  field.elevated.assign(field.dist.size(), 0);
  // Blockers standing on walk surfaces (parapets, roof furniture) bound the
  // reach up there the way padded obstacles do on the ground.
  for (size_t s = 0; s < surfaceBlockers_.size() && s < walkSurfaces_.size(); ++s) {
    for (const auto& b : surfaceBlockers_[s]) {
      const auto& polygon = b.polygon;
      if (polygon.size() < 3) continue;
      const auto lo = b.lo, hi = b.hi;
      float yMin = inf, yMax = -inf;
      for (const glm::vec2& v : polygon) {
        const float y = SurfaceHeightAt(walkSurfaces_[s], v.x, v.y);
        yMin = std::min(yMin, y);
        yMax = std::max(yMax, y);
      }
      if (hi.x < field.minX - 1.0f || hi.y < field.minZ - 1.0f || lo.x > windowMaxX + 1.0f ||
          lo.y > windowMaxZ + 1.0f) {
        continue;
      }
      pushWallSegs(polygon,
                   std::max(0.0f, (walkSurfaces_[s].furnished ? constants::kAgentRadius
                                                               : constants::kNavWallPad) - kFaceGap),
                   /*ground=*/false, yMin, yMax);
    }
  }
  // Terrain height per node, snapshotted before the elevated pass overwrites
  // stacked nodes (dropped again below when nothing stacks).
  field.groundY = field.surfaceY;
  // Every reachable layer at the node under scrutiny: the grid keeps one of
  // them, the rest go to field.stacked (issue #292 follow-up).
  struct LayerCand {
    float dist = 0.0f;
    float y = 0.0f;
    char elevated = 1;
  };
  // Route-through gate for the elevated pass (blockers only): the walk
  // along a surface route must clear the moving figures at the times the
  // mover passes -- a figure parked beside a stair's bottom seals every
  // cell priced over it, exactly as the planner's authoritative sweep
  // will. `offset` is the distance already walked before the route starts
  // (the ground entry walk).
  const auto surfaceRouteBlocked = [&](const std::vector<glm::vec3>& path, float offset) {
    if (!blockers) return false;
    float walked = offset;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const glm::vec3 a = path[i], b = path[i + 1];
      const float len = glm::distance(a, b);
      const int steps = std::max(1, static_cast<int>(std::ceil(len / (0.5f * step))));
      for (int k = 1; k <= steps; ++k) {
        const float t = static_cast<float>(k) / steps;
        if (blockedAt(glm::mix(a, b, t), walked + len * t)) return true;
      }
      walked += len;
    }
    return false;
  };
  std::vector<LayerCand> layerCands;
  // A furnished deck and the flights meeting it have a fixed entry point
  // from the source. Price that approach only once per field, not per pixel.
  struct Approach {
    glm::vec3 entry;
    float cost = -1.0f;
    CornerTree corners;
  };
  std::vector<Approach> approaches;
  // Gate-graph reach of every surface landing (see GateReach); the slack
  // keeps float rounding in the path sums from ever tipping a real winner.
  constexpr float kGateSlack = 1e-3f;
  std::vector<std::vector<float>> landingGates(surfaceLandings.size());
  for (size_t l = 0; l < surfaceLandings.size(); ++l) {
    const Landing& landing = surfaceLandings[l];
    landingGates[l] = GateReach(landing.surface, landing.exit, budget - landing.cost + kGateSlack);
  }
  for (int iz = 0; iz < field.nz; ++iz) {
    for (int ix = 0; ix < field.nx; ++ix) {
      const int idx = iz * field.nx + ix;
      const float x = field.minX + ix * field.step;
      const float z = field.minZ + iz * field.step;
      const float groundDist = field.dist[idx];
      layerCands.clear();
      for (int surface : SurfaceCandidates(x, z)) {
        if (!SurfaceContains(surface, x, z)) continue;
        // On furnished decks the path test checks the goal against blockers
        // after the distance bound has ruled out unreachable decks.
        if (!walkSurfaces_[surface].furnished && SurfaceBlocked(surface, x, z)) continue;
        glm::vec3 goal(x, SurfaceHeightAt(walkSurfaces_[surface], x, z), z);
        std::vector<glm::vec3> path;
        bool found = false;
        float distance = 0.0f;
        if (startSurface >= 0) {
          const int prev = surfaceParent_[startSurface][surface];
          // No surface route from the start: only a landing (below) can
          // still reach this patch, e.g. a roof across a jumpable gap.
          const bool routed = surface == startSurface || prev >= 0;
          const auto& patch = walkSurfaces_[surface];
          if (routed && (patch.furnished ||
                         (patch.stair && prev >= 0 && walkSurfaces_[prev].furnished))) {
            if (approaches.empty()) approaches.resize(walkSurfaces_.size());
            Approach& via = approaches[surface];
            if (via.cost < 0) {
              via.entry = prev < 0 ? start : SurfaceTransition(walkSurfaces_[prev], patch);
              via.cost = prev < 0 ? 0.0f : inf;
              if (prev >= 0 && glm::distance(start, via.entry) <= budget &&
                  FindSurfacePath(startSurface, start, prev, via.entry, &path) &&
                  !surfaceRouteBlocked(path, 0.0f)) {
                via.cost = pathLength(path);
              }
            }
            if (via.cost + glm::distance(via.entry, goal) <= budget) {
              via.corners.budget = budget - via.cost;
              found = FindBlockedSurfacePath(surface, via.entry, goal, &path, &via.corners) &&
                      !surfaceRouteBlocked(path, via.cost);
              if (found) distance = via.cost + pathLength(path);
            }
          } else if (routed) {
            found = FindSurfacePath(startSurface, start, surface, goal, &path) &&
                    !surfaceRouteBlocked(path, 0.0f);
            if (found) distance = pathLength(path);
          }
        } else {
          // Cheapest ground entry overall, not the first that connects: the
          // deck and its ramps form one connected graph, so the first foot
          // always "succeeds" even when it routes the long way around and
          // prices the cell out of the budget.
          for (size_t entry = 0; entry < walkSurfaces_.size(); ++entry) {
            if (!std::isfinite(entryCost[entry])) continue;
            // Unreachable from this foot (cached routes), or provably no
            // better than the best/budget (a path is never shorter than the
            // straight line from the foot).
            if (static_cast<int>(entry) != surface &&
                surfaceParent_[entry][surface] < 0) {
              continue;
            }
            const glm::vec3& connection = entryPoint[entry];
            const float bound = entryCost[entry] + glm::distance(
                glm::vec2(connection.x, connection.z), glm::vec2(x, z));
            if (bound > budget || (found && bound >= distance)) continue;
            if (!FindSurfacePath(static_cast<int>(entry), connection, surface, goal, &path)) {
              continue;
            }
            if (surfaceRouteBlocked(path, entryCost[entry])) continue;
            const float total = entryCost[entry] + pathLength(path);
            if (!found || total < distance) distance = total;
            found = true;
          }
        }
        for (size_t l = 0; l < surfaceLandings.size(); ++l) {
          const Landing& landing = surfaceLandings[l];
          if (found && landing.cost >= distance) break;  // Cheapest first.
          const float bound = landing.cost + glm::distance(landing.exit, goal);
          if (bound > budget || (found && bound >= distance)) continue;
          if (landing.surface != surface && !landingGates[l].empty()) {
            // Through the gates to this patch: still a lower bound, but one
            // that counts the way round to the stairs (issue #585).
            const float through = landing.cost +
                                  GateBound(landingGates[l], surface, glm::vec2(x, z)) -
                                  kGateSlack;
            if (through > budget || (found && through >= distance)) continue;
          }
          if (!FindSurfacePath(landing.surface, landing.exit, surface, goal, &path)) continue;
          const float cost = landing.cost + pathLength(path);
          // The dodge sweep is the expensive part: only for a route that wins.
          // (A loser over budget leaves the node out either way.)
          if (cost > budget || (found && cost >= distance)) continue;
          if (surfaceRouteBlocked(path, landing.cost)) continue;
          if (!found || cost < distance) distance = cost;
          found = true;
        }
        if (!found) continue;
        if (distance <= budget) layerCands.push_back({distance, goal.y, 1});
        if (distance <= budget && (startSurface >= 0 || distance < field.dist[idx] + 0.5f)) {
          field.dist[idx] = distance;
          field.surfaceY[idx] = goal.y;
          field.elevated[idx] = 1;
          field.parent[idx] = -1;  // Priced over the surface graph, not this grid.
        }
      }
      if (layerCands.empty()) continue;
      // Stacked layers (issue #292 follow-up): everything reachable that the
      // grid's one sample per node cannot hold -- the ground sample when an
      // elevated one overwrote it, and elevated layers beyond the stored one.
      // Same-height duplicates (two floor pieces sharing an edge node)
      // collapse onto the cheapest.
      if (field.elevated[idx] && groundDist <= budget) {
        layerCands.push_back({groundDist, field.groundY[idx], 0});
      }
      std::sort(layerCands.begin(), layerCands.end(),
                [](const LayerCand& a, const LayerCand& b) { return a.dist < b.dist; });
      const size_t nodeBegin = field.stacked.size();
      for (const LayerCand& cand : layerCands) {
        if (std::fabs(cand.y - field.surfaceY[idx]) <= kReachLayerStep) continue;
        bool duplicate = false;
        for (size_t s = nodeBegin; s < field.stacked.size() && !duplicate; ++s) {
          duplicate = std::fabs(cand.y - field.stacked[s].surfaceY) <= kReachLayerStep;
        }
        if (duplicate) continue;
        field.stacked.push_back({idx, cand.dist, cand.y, cand.elevated});
      }
    }
  }
  if (field.stacked.empty()) field.groundY.clear();

  // A terrain roof meets the tier along its whole long edges: flood it from
  // every reached tier node under its outline (the overhang strip), so the
  // frontier carries onto the slab instead of stopping at its edge.
  if (startSurface < 0) {
    for (size_t r = 0; r < walkSurfaces_.size(); ++r) {
      const WalkSurface& roof = walkSurfaces_[r];
      if (!roof.terrain || roof.connectsToGround || roof.vertices.empty()) continue;
      const float roofY = roof.vertices.front().y;
      const auto onRoof = [&](float x, float z) {
        return SurfaceContains(static_cast<int>(r), x, z) &&
               !SurfaceBlocked(static_cast<int>(r), x, z);
      };
      std::vector<float> rd(field.dist.size(), inf);
      using Entry = std::pair<float, int>;
      std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
      for (int iz = 0; iz < field.nz; ++iz) {
        for (int ix = 0; ix < field.nx; ++ix) {
          const int idx = iz * field.nx + ix;
          if (field.dist[idx] > budget || field.surfaceY[idx] < roofY - 0.3f ||
              field.surfaceY[idx] > roofY + 0.3f) {
            continue;
          }
          const glm::vec3 p = field.Node(ix, iz);
          if (!onRoof(p.x, p.z)) continue;
          rd[idx] = field.dist[idx];
          open.push({rd[idx], idx});
        }
      }
      while (!open.empty()) {
        const auto [d, idx] = open.top();
        open.pop();
        if (d > rd[idx]) continue;
        const int ix = idx % field.nx, iz = idx / field.nx;
        const glm::vec3 from = field.Node(ix, iz);
        for (const auto& m : kMoves) {
          const int jx = ix + m[0], jz = iz + m[1];
          if (jx < 0 || jz < 0 || jx >= field.nx || jz >= field.nz) continue;
          const glm::vec3 to = field.Node(jx, jz);
          if (!onRoof(to.x, to.z) || !onRoof(0.5f * (from.x + to.x), 0.5f * (from.z + to.z))) {
            continue;
          }
          const float nd = d + std::hypot(to.x - from.x, to.z - from.z);
          const int jdx = jz * field.nx + jx;
          if (nd > budget || nd >= rd[jdx]) continue;
          if (blockers &&
              (blockedAt(glm::vec3(to.x, roofY, to.z), nd) ||
               blockedAt(glm::vec3(0.5f * (from.x + to.x), roofY, 0.5f * (from.z + to.z)),
                         0.5f * (d + nd)))) {
            continue;
          }
          rd[jdx] = nd;
          open.push({nd, jdx});
        }
      }
      for (size_t idx = 0; idx < rd.size(); ++idx) {
        if (rd[idx] > budget || rd[idx] >= field.dist[idx] + 0.5f) continue;
        field.dist[idx] = rd[idx];
        field.surfaceY[idx] = roofY;
        field.parent[idx] = -1;
      }
    }
  }

  if (blockers) {
    // Endpoint pass: a mover stopping on a node stands there for the rest of
    // the round, so the node is no valid destination if any blocker comes
    // within radius after the mover's arrival. Trajectory bounding boxes
    // (inflated by the radius) keep this pass to the nodes near a blocker.
    field.endpointBlocked.assign(field.dist.size(), 0);
    std::vector<glm::vec4> trajBounds;  // (xMin, zMin, xMax, zMax)
    trajBounds.reserve(blockers->trajectories.size());
    for (const auto& traj : blockers->trajectories) {
      glm::vec4 b(inf, inf, -inf, -inf);
      for (const glm::vec3& s : traj) {
        b.x = std::min(b.x, s.x - blockers->radius);
        b.y = std::min(b.y, s.z - blockers->radius);
        b.z = std::max(b.z, s.x + blockers->radius);
        b.w = std::max(b.w, s.z + blockers->radius);
      }
      trajBounds.push_back(b);
    }
    const auto standBlocked = [&](const glm::vec3& p, float dist) {
      const float arrival = (blockers->distanceOffset + dist) / blockers->speed;
      const size_t from = static_cast<size_t>(std::max(0L, std::lround(arrival / blockers->dt)));
      for (size_t k = 0; k < blockers->trajectories.size(); ++k) {
        const auto& traj = blockers->trajectories[k];
        if (traj.empty()) continue;
        const glm::vec4& b = trajBounds[k];
        if (p.x < b.x || p.z < b.y || p.x > b.z || p.z > b.w) continue;
        for (size_t i = std::min(from, traj.size() - 1); i < traj.size(); ++i) {
          if (glm::length(glm::vec2(p.x - traj[i].x, p.z - traj[i].z)) < blockers->radius &&
              std::fabs(p.y - traj[i].y) < blockers->height) {
            return true;
          }
        }
      }
      return false;
    };
    for (int iz = 0; iz < field.nz; ++iz) {
      for (int ix = 0; ix < field.nx; ++ix) {
        const int idx = iz * field.nx + ix;
        if (field.dist[idx] > budget) continue;
        const glm::vec3 p(field.minX + ix * step, field.surfaceY[idx], field.minZ + iz * step);
        if (standBlocked(p, field.dist[idx])) field.endpointBlocked[idx] = 1;
      }
    }
    // Stacked layers (an upper floor over a priced ground cell) get the same
    // carve, so the frontier never offers a spot another figure's plan
    // still occupies when the mover would stop there.
    for (ReachField::StackedSample& s : field.stacked) {
      const glm::vec3 p(field.minX + (s.node % field.nx) * step, s.surfaceY,
                        field.minZ + (s.node / field.nx) * step);
      if (standBlocked(p, s.dist)) s.endpointBlocked = 1;
    }
  }
  return field;
}

bool NavMesh::IsWalkable(float x, float z) const {
  if (!polygonMode_) return FindCellContaining(x, z) >= 0;
  if (x < region_.xMin || x > region_.xMax || z < region_.zMin || z > region_.zMax) return false;
  if (std::isnan(x) || std::isnan(z)) {  // The tolerance test admits NaN anywhere.
    for (const auto& polygon : paddedPolygons_) {
      ++walkablePolygonTests_;
      if (PointInConvexPolygon({x, z}, polygon)) return false;
    }
    return true;
  }
  for (int p : polyGridAlways_) {
    ++walkablePolygonTests_;
    if (PointInConvexPolygon({x, z}, paddedPolygons_[p])) return false;
  }
  // Outside every inflated box nothing can contain the point.
  const float gx = std::floor((x - polyGridMinX_) / polyGridCell_);
  const float gz = std::floor((z - polyGridMinZ_) / polyGridCell_);
  if (polyGrid_.empty() || !(gx >= 0.0f && gz >= 0.0f && gx < polyGridNx_ && gz < polyGridNz_)) {
    return true;
  }
  const std::vector<int>& cell =
      polyGrid_[static_cast<size_t>(gz) * polyGridNx_ + static_cast<size_t>(gx)];
  for (int p : cell) {
    ++walkablePolygonTests_;
    if (PointInConvexPolygon({x, z}, paddedPolygons_[p])) return false;
  }
  return true;
}

int NavMesh::FindCellContaining(float x, float z) const {
  for (size_t i = 0; i < cells_.size(); ++i) {
    if (cells_[i].Contains(x, z)) return static_cast<int>(i);
  }
  return -1;
}

int NavMesh::FindWalkSurfaceContaining(float x, float z, float yHint) const {
  int best = -1;
  float bestDy = std::fabs(ground_.HeightAt(x, z) - yHint) + 1e-4f;
  for (int i : SurfaceCandidates(x, z)) {
    if (!SurfaceContains(i, x, z)) continue;
    const float dy = std::fabs(SurfaceHeightAt(walkSurfaces_[i], x, z) - yHint);
    if (dy <= bestDy) {
      bestDy = dy;
      best = i;
    }
  }
  return best;
}

float NavMesh::ResolveSurfaceY(float x, float z, float yHint) const {
  const int surface = FindWalkSurfaceContaining(x, z, yHint);
  return surface >= 0 ? SurfaceHeightAt(walkSurfaces_[surface], x, z) : ground_.HeightAt(x, z);
}

namespace {
// Ground connections farther than this from their foot are not on the ground.
constexpr float kFootOffGround = 1.0f;
}  // namespace

std::vector<glm::vec3> NavMesh::GroundConnectionPoints(int surface,
                                                       const std::vector<glm::vec3>* hints) const {
  if (surface < 0 || static_cast<size_t>(surface) >= walkSurfaces_.size()) return {};
  const WalkSurface& patch = walkSurfaces_[surface];
  std::vector<glm::vec3> feet;
  if (!patch.groundConnections.empty()) {
    feet = patch.groundConnections;
  } else if (patch.connectsToGround && !patch.vertices.empty()) {
    float lowest = patch.vertices.front().y;
    for (const glm::vec3& v : patch.vertices) lowest = std::min(lowest, v.y);
    glm::vec3 sum(0.0f);
    int count = 0;
    for (const glm::vec3& v : patch.vertices) {
      if (std::fabs(v.y - lowest) < 1e-3f) {
        sum += v;
        ++count;
      }
    }
    feet.push_back(count ? sum / static_cast<float>(count) : SurfaceCenter(patch));
  }
  // A terrain roof rests on the tier along its two long edges, so a figure
  // steps on anywhere along them: offer the edge point nearest each hint.
  if (hints && patch.terrain && !patch.connectsToGround && patch.vertices.size() == 4) {
    for (const glm::vec3& hint : *hints) {
      for (size_t e : {size_t{0}, size_t{2}}) {
        const glm::vec3 a = patch.vertices[e], b = patch.vertices[e + 1];
        const glm::vec2 ab(b.x - a.x, b.z - a.z);
        const float len2 = glm::dot(ab, ab);
        if (len2 < 1e-6f) continue;
        const float u = std::clamp(glm::dot(glm::vec2(hint.x - a.x, hint.z - a.z), ab) / len2,
                                   0.02f, 0.98f);
        feet.push_back(a + (b - a) * u);
      }
    }
  }
  // A foot standing on a terrain roof is not on the ground below it (the
  // road in the bore): stepping off there would be a vertical hop. Such feet
  // join the roof surface instead (LinkTunnelRoofs).
  feet.erase(std::remove_if(feet.begin(), feet.end(),
                            [&](const glm::vec3& foot) {
                              return !ground_.Empty() &&
                                     std::fabs(ground_.HeightAt(foot.x, foot.z) - foot.y) >
                                         kFootOffGround;
                            }),
             feet.end());
  return feet;
}

void NavMesh::LinkTunnelRoofs(const std::vector<Obstacle>& obstacles) {
  if (ground_.Empty()) return;
  const int n = static_cast<int>(walkSurfaces_.size());
  const auto link = [&](int a, int b) {
    auto& na = walkSurfaces_[a].neighbors;
    if (std::find(na.begin(), na.end(), b) == na.end()) na.push_back(b);
    auto& nb = walkSurfaces_[b].neighbors;
    if (std::find(nb.begin(), nb.end(), a) == nb.end()) nb.push_back(a);
  };
  constexpr float kLevelSlack = 0.3f;
  for (int roofIdx = 0; roofIdx < n; ++roofIdx) {
    WalkSurface& roof = walkSurfaces_[roofIdx];
    if (!roof.terrain || roof.connectsToGround || roof.vertices.size() < 3) continue;
    const float roofY = roof.vertices.front().y;
    std::vector<glm::vec2> outline;
    for (const glm::vec3& v : roof.vertices) outline.emplace_back(v.x, v.z);
    // Walls, parapets and furniture standing on the roof level are solid for
    // it. Without them a figure on the roof walks straight through the shell
    // of a building raised over the bore (its ground floor is this roof).
    for (const Obstacle& o : obstacles) {
      if (std::fabs(o.bounds.min.y - roofY) > kLevelSlack || o.bounds.max.y - roofY < 0.9f) {
        continue;
      }
      std::vector<glm::vec2> poly = o.footprint;
      if (poly.size() < 3) {
        poly = {{o.bounds.min.x, o.bounds.min.z}, {o.bounds.max.x, o.bounds.min.z},
                {o.bounds.max.x, o.bounds.max.z}, {o.bounds.min.x, o.bounds.max.z}};
      }
      bool on = false;
      for (const glm::vec2& p : poly) on |= PointInConvexPolygon(p, outline);
      if (on) roof.blockers.push_back(std::move(poly));
    }
    // Stair and ramp flights whose foot stands on the roof start there.
    for (int i = 0; i < n; ++i) {
      if (i == roofIdx) continue;
      const WalkSurface& s = walkSurfaces_[i];
      if (s.terrain || !s.connectsToGround || s.vertices.empty()) continue;
      float lowest = s.vertices.front().y;
      for (const glm::vec3& v : s.vertices) lowest = std::min(lowest, v.y);
      if (std::fabs(lowest - roofY) > kLevelSlack) continue;
      glm::vec3 foot(0.0f);
      int count = 0;
      for (const glm::vec3& v : s.vertices) {
        if (std::fabs(v.y - lowest) < 1e-3f) {
          foot += v;
          ++count;
        }
      }
      foot /= static_cast<float>(std::max(count, 1));
      if (std::fabs(ground_.HeightAt(foot.x, foot.z) - foot.y) <= kFootOffGround) continue;
      if (SurfaceContainsXZ(roof, foot.x, foot.z)) link(roofIdx, i);
    }
  }
}

namespace {
// Where a route passes from patch `a` to the adjacent patch `b` when it does
// not cross a full shared seam: the shared corner(s); else, for a flight
// landing on a terrain roof, the middle of its foot on the roof plane; else
// a vertex contained by both (a ramp ending inside a wider deck), else the
// midpoint of the centers. Height is the mean of both planes there.
glm::vec3 SurfaceTransition(const WalkSurface& a, const WalkSurface& b) {
  // A narrow landing can meet the middle of a wide slab with no shared
  // corners. Use the common edge at the same height in either direction,
  // even when both ends of the flight lie over the lower floor in XZ.
  if (a.furnished || b.furnished) {
    glm::vec3 sum(0.0f);
    int count = 0;
    const auto collect = [&](const WalkSurface& s, const WalkSurface& other) {
      for (const auto& v : s.vertices) {
        if (SurfaceContainsXZ(other, v.x, v.z) &&
            std::fabs(v.y - SurfaceHeightAt(other, v.x, v.z)) < 0.01f) {
          sum += v;
          ++count;
        }
      }
    };
    collect(a, b);
    collect(b, a);
    if (count) return sum / static_cast<float>(count);
  }
  glm::vec3 transition(0.0f);
  int count = 0;
  for (const glm::vec3& av : a.vertices) {
    for (const glm::vec3& bv : b.vertices) {
      if (glm::distance(av, bv) < 1e-3f) {
        transition += (av + bv) * 0.5f;
        ++count;
      }
    }
  }
  if (count) {
    transition /= static_cast<float>(count);
  } else {
    const WalkSurface* roof = a.terrain ? &a : b.terrain ? &b : nullptr;
    const WalkSurface* flight = roof == &a ? &b : &a;
    if (roof && !roof->vertices.empty()) {
      for (const glm::vec3& v : flight->vertices) {
        if (std::fabs(v.y - roof->vertices.front().y) < 0.05f) {
          transition += v;
          ++count;
        }
      }
    }
    glm::vec2 seamU, seamV;
    if (count) {
      transition /= static_cast<float>(count);
    } else if (PartialSharedSeam(a, b, &seamU, &seamV)) {
      // Part of an edge shared (a balcony's doorway): its middle, whichever
      // way round. The contained-vertex fallback below only finds it from
      // the slab side; from the floor side it fell back to the centres'
      // midpoint and the leg from there cut through the wall (issue #530).
      const glm::vec2 m = 0.5f * (seamU + seamV);
      transition = glm::vec3(m.x, 0.0f, m.y);
    } else {
      for (const glm::vec3& v : a.vertices) {
        if (SurfaceContainsXZ(b, v.x, v.z)) {
          transition += v;
          ++count;
        }
      }
      if (count) transition /= static_cast<float>(count);
      else transition = (SurfaceCenter(a) + SurfaceCenter(b)) * 0.5f;
    }
  }
  transition.y = 0.5f * (SurfaceHeightAt(a, transition.x, transition.z) +
                         SurfaceHeightAt(b, transition.x, transition.z));
  return transition;
}
}  // namespace

namespace {

float PointSegmentXZ(glm::vec2 p, glm::vec2 a, glm::vec2 b) {
  const glm::vec2 d = b - a;
  const float length2 = glm::dot(d, d);
  const float t = length2 > 1e-12f ? std::clamp(glm::dot(p - a, d) / length2, 0.0f, 1.0f) : 0.0f;
  return glm::length(p - (a + d * t));
}

float SegmentSegmentXZ(glm::vec2 a, glm::vec2 b, glm::vec2 c, glm::vec2 d) {
  const auto cross = [](glm::vec2 u, glm::vec2 v) { return u.x * v.y - u.y * v.x; };
  const float d1 = cross(b - a, c - a), d2 = cross(b - a, d - a);
  const float d3 = cross(d - c, a - c), d4 = cross(d - c, b - c);
  if (((d1 > 0.0f && d2 < 0.0f) || (d1 < 0.0f && d2 > 0.0f)) &&
      ((d3 > 0.0f && d4 < 0.0f) || (d3 < 0.0f && d4 > 0.0f))) {
    return 0.0f;  // Proper crossing.
  }
  return std::min(std::min(PointSegmentXZ(a, c, d), PointSegmentXZ(b, c, d)),
                  std::min(PointSegmentXZ(c, a, b), PointSegmentXZ(d, a, b)));
}

using GatePieces = std::vector<std::pair<glm::vec2, glm::vec2>>;

float GateDistance(const GatePieces& g, glm::vec2 p) {
  float best = std::numeric_limits<float>::infinity();
  for (const auto& [a, b] : g) best = std::min(best, PointSegmentXZ(p, a, b));
  return best;
}

float GateDistance(const GatePieces& g, const GatePieces& h) {
  float best = std::numeric_limits<float>::infinity();
  for (const auto& [a, b] : g) {
    for (const auto& [c, d] : h) best = std::min(best, SegmentSegmentXZ(a, b, c, d));
  }
  return best;
}

}  // namespace

void NavMesh::BuildSurfaceGates() {
  gates_.clear();
  surfaceGates_.assign(walkSurfaces_.size(), {});
  gateEdges_.clear();
  const int n = static_cast<int>(walkSurfaces_.size());
  std::vector<std::pair<int, int>> pairs;
  for (int a = 0; a < n; ++a) {
    for (int b : walkSurfaces_[a].neighbors) {
      if (b < 0 || b >= n || b == a) continue;
      pairs.emplace_back(std::min(a, b), std::max(a, b));
    }
  }
  std::sort(pairs.begin(), pairs.end());
  pairs.erase(std::unique(pairs.begin(), pairs.end()), pairs.end());
  const auto xz = [](glm::vec3 p) { return glm::vec2(p.x, p.z); };
  for (const auto& [a, b] : pairs) {
    // Everywhere FindRoutePath / FindSurfacePath may cross from one to the
    // other, in either direction: the shared seam (whole, before the
    // doorway inset), a partial seam, and the pinned transition points.
    SurfaceGate gate;
    const WalkSurface& sa = walkSurfaces_[a];
    const WalkSurface& sb = walkSurfaces_[b];
    for (const auto& [u, v] : {std::pair{&sa, &sb}, std::pair{&sb, &sa}}) {
      const glm::vec2 t = xz(SurfaceTransition(*u, *v));
      gate.pieces.emplace_back(t, t);
      std::vector<glm::vec2> shared;
      for (const glm::vec3& uv : u->vertices) {
        for (const glm::vec3& vv : v->vertices) {
          if (glm::distance(uv, vv) < 1e-3f) shared.push_back(xz((uv + vv) * 0.5f));
        }
      }
      if (shared.size() == 2) gate.pieces.emplace_back(shared[0], shared[1]);
      glm::vec2 s0, s1;
      if (PartialSharedSeam(*u, *v, &s0, &s1)) gate.pieces.emplace_back(s0, s1);
    }
    surfaceGates_[a].push_back(static_cast<int>(gates_.size()));
    surfaceGates_[b].push_back(static_cast<int>(gates_.size()));
    gates_.push_back(std::move(gate));
  }
  gateEdges_.resize(gates_.size());
  for (const std::vector<int>& around : surfaceGates_) {
    for (size_t i = 0; i < around.size(); ++i) {
      for (size_t j = i + 1; j < around.size(); ++j) {
        const float d = GateDistance(gates_[around[i]].pieces, gates_[around[j]].pieces);
        gateEdges_[around[i]].emplace_back(around[j], d);
        gateEdges_[around[j]].emplace_back(around[i], d);
      }
    }
  }
}

std::vector<float> NavMesh::GateReach(int surface, glm::vec3 from, float cutoff) const {
  if (surfaceGates_.size() != walkSurfaces_.size() || surface < 0 ||
      static_cast<size_t>(surface) >= surfaceGates_.size()) {
    return {};
  }
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> reach(gates_.size(), inf);
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  for (int g : surfaceGates_[surface]) {
    const float d = GateDistance(gates_[g].pieces, glm::vec2(from.x, from.z));
    if (d <= cutoff && d < reach[g]) {
      reach[g] = d;
      open.push({d, g});
    }
  }
  while (!open.empty()) {
    const auto [d, g] = open.top();
    open.pop();
    if (d > reach[g]) continue;
    for (const auto& [next, edge] : gateEdges_[g]) {
      const float nd = d + edge;
      if (nd <= cutoff && nd < reach[next]) {
        reach[next] = nd;
        open.push({nd, next});
      }
    }
  }
  return reach;
}

float NavMesh::GateBound(const std::vector<float>& reach, int surface, glm::vec2 goal) const {
  float best = std::numeric_limits<float>::infinity();
  for (int g : surfaceGates_[surface]) {
    if (std::isfinite(reach[g])) best = std::min(best, reach[g] + GateDistance(gates_[g].pieces, goal));
  }
  return best;
}

bool NavMesh::FindSurfacePath(int startSurface, glm::vec3 start, int goalSurface,
                              glm::vec3 goal, std::vector<glm::vec3>* outPath) const {
  ++surfacePathSearches_;
  outPath->clear();
  if (startSurface < 0 || goalSurface < 0 ||
      static_cast<size_t>(startSurface) >= walkSurfaces_.size() ||
      static_cast<size_t>(goalSurface) >= walkSurfaces_.size()) {
    return false;
  }
  if (startSurface == goalSurface && !surfaceBlockers_[startSurface].empty()) {
    return FindBlockedSurfacePath(startSurface, start, goal, outPath);
  }
  if (startSurface != goalSurface && surfaceParent_[startSurface][goalSurface] < 0) return false;
  std::vector<int> route;
  for (int node = goalSurface; node >= 0; node = surfaceParent_[startSurface][node]) {
    route.push_back(node);
  }
  std::reverse(route.begin(), route.end());

  // A patch with blockers (a roof with walls standing on it) is crossed by
  // visibility-graph search, so cut the route there: the patch is walked
  // from where the route enters it to where it leaves, the rest as usual.
  // Terrain roofs and furnished decks only: ordinary parapets never cut a route
  // across several patches (their seam crossings sit on the rail line).
  const auto cutsRoute = [&](int surface) {
    return (walkSurfaces_[surface].terrain || walkSurfaces_[surface].furnished) &&
           !surfaceBlockers_[surface].empty();
  };
  bool blocked = false;
  for (int surface : route) blocked |= cutsRoute(surface);
  if (!blocked || route.size() < 2) return FindRoutePath(route, start, goal, outPath);
  const auto append = [&](const std::vector<glm::vec3>& piece) {
    for (const glm::vec3& p : piece) {
      if (outPath->empty() || glm::distance(p, outPath->back()) > kEps) outPath->push_back(p);
    }
  };
  glm::vec3 at = start;
  size_t next = 0;  // First route surface not yet walked.
  std::vector<glm::vec3> piece;
  for (size_t k = 0; k < route.size(); ++k) {
    if (!cutsRoute(route[k])) continue;
    const WalkSurface& patch = walkSurfaces_[route[k]];
    glm::vec3 enter = at, leave = goal;
    if (k > 0) enter = SurfaceTransition(walkSurfaces_[route[k - 1]], patch);
    if (k + 1 < route.size()) leave = SurfaceTransition(patch, walkSurfaces_[route[k + 1]]);
    if (k > next) {
      const std::vector<int> lead(route.begin() + next, route.begin() + k);
      if (!FindRoutePath(lead, at, enter, &piece)) return false;
      append(piece);
    }
    enter.y = SurfaceHeightAt(patch, enter.x, enter.z);
    leave.y = SurfaceHeightAt(patch, leave.x, leave.z);
    if (!FindBlockedSurfacePath(route[k], enter, leave, &piece)) return false;
    append(piece);
    at = leave;
    next = k + 1;
  }
  if (next < route.size()) {
    const std::vector<int> tail(route.begin() + next, route.end());
    if (!FindRoutePath(tail, at, goal, &piece)) return false;
    append(piece);
  }
  return true;
}

bool NavMesh::FindRoutePath(const std::vector<int>& route, glm::vec3 start, glm::vec3 goal,
                            std::vector<glm::vec3>* outPath) const {
  outPath->clear();
  const int startSurface = route.front();
  const int goalSurface = route.back();
  start.y = SurfaceHeightAt(walkSurfaces_[startSurface], start.x, start.z);
  goal.y = SurfaceHeightAt(walkSurfaces_[goalSurface], goal.x, goal.z);

  // Walk the surface corridor. Runs of seam-adjacent surfaces are pulled
  // taut with the funnel through the shared seam edges (instead of forcing
  // every seam midpoint, which dog-legged paths via the deck centerline);
  // transitions without a shared edge stay hard waypoints.
  //
  // Heights come from the corridor order, never from an XZ lookup: the
  // funnel is planar, so every corner is pinned to the seam it bends on and
  // every seam a straight run crosses gets its own waypoint, each on the
  // plane of the surface it leaves (both planes agree along a seam). Between
  // two pins the path lies on one planar patch, so straight 3D interpolation
  // is exact. Looking heights up by "the first route surface containing the
  // XZ" is not: a building's stair flights are stacked over one footprint,
  // which kept every stairwell corner on the ground flight and then made the
  // final step rise a whole storey or three straight up.
  outPath->push_back(start);
  glm::vec3 from = start;
  std::vector<Portal> portals;
  std::vector<int> portalSurface;  // Route surface each queued portal leaves.
  auto flush = [&](glm::vec3 to) {
    std::vector<glm::vec2> pts;
    std::vector<size_t> at;  // Portal (1-based) each funnel point lies on.
    Funnel({from.x, from.z}, {to.x, to.z}, portals, &pts, &at);
    const auto seamY = [&](size_t portal, glm::vec2 p) {
      return SurfaceHeightAt(walkSurfaces_[portalSurface[portal - 1]], p.x, p.y);
    };
    const auto emit = [&](const glm::vec3& p) {
      if (glm::distance(p, outPath->back()) > kEps) outPath->push_back(p);
    };
    constexpr float kSurfacePathStep = 1.5f;
    glm::vec3 last = from;
    size_t prevPortal = 0;
    for (size_t c = 0; c < pts.size(); ++c) {
      const glm::vec2 prev(last.x, last.z);
      const glm::vec2 pt = pts[c];
      const size_t portal = at[c];
      // Pins along this straight run, as (parameter, point): the seams
      // crossed strictly between the previous corner and this one, in
      // corridor order, then the corner itself.
      std::vector<std::pair<float, glm::vec3>> pins;
      float tPrev = 0.0f;
      for (size_t k = prevPortal + 1; k < portal && k <= portals.size(); ++k) {
        const float t = std::max(
            tPrev, PortalCrossingParam(prev, pt, portals[k - 1].left, portals[k - 1].right, tPrev));
        tPrev = t;
        const glm::vec2 x = prev + (pt - prev) * t;
        pins.emplace_back(t, glm::vec3(x.x, seamY(k, x), x.y));
      }
      // A corner on the goal pseudo-portal is `to`; one on the start
      // pseudo-portal (degenerate funnel) stays at the start's height.
      const float y = portal == 0 ? last.y : portal <= portals.size() ? seamY(portal, pt) : to.y;
      pins.emplace_back(1.0f, glm::vec3(pt.x, y, pt.y));
      // Densified at the same spacing as before (consumers sample the
      // polyline for figure overlap and frontier pricing), each sample
      // interpolated between the pins it falls between.
      const float len = glm::length(pt - prev);
      const int pieces = static_cast<int>(std::ceil(len / kSurfacePathStep));
      size_t pin = 0;
      glm::vec3 segStart = last;
      float segT = 0.0f;
      for (int k = 1; k < pieces; ++k) {
        const float t = static_cast<float>(k) / static_cast<float>(pieces);
        while (pin < pins.size() && pins[pin].first <= t) {
          emit(pins[pin].second);
          segStart = pins[pin].second;
          segT = pins[pin].first;
          ++pin;
        }
        const auto& next = pins[pin];  // The corner pin (t = 1) is always ahead.
        const float span = next.first - segT;
        const float u = span > 1e-6f ? (t - segT) / span : 0.0f;
        emit(segStart + (next.second - segStart) * u);
      }
      for (; pin < pins.size(); ++pin) emit(pins[pin].second);
      last = pins.back().second;
      prevPortal = portal;
    }
    outPath->back().y = to.y;
    portals.clear();
    portalSurface.clear();
    from = to;
  };
  for (size_t i = 0; i + 1 < route.size(); ++i) {
    const WalkSurface& a = walkSurfaces_[route[i]];
    const WalkSurface& b = walkSurfaces_[route[i + 1]];
    std::vector<glm::vec3> shared;
    for (const glm::vec3& av : a.vertices) {
      for (const glm::vec3& bv : b.vertices) {
        if (glm::distance(av, bv) < 1e-3f) shared.push_back((av + bv) * 0.5f);
      }
    }
    glm::vec2 u, v;
    bool seam = false;
    if (shared.size() == 2) {
      u = glm::vec2(shared[0].x, shared[0].z);
      v = glm::vec2(shared[1].x, shared[1].z);
      seam = true;
    } else if (PartialSharedSeam(a, b, &u, &v)) {
      // Part of an edge only (a balcony's doorway in a room's facade edge):
      // the seam ends sit on the jambs, so keep the portal a figure's radius
      // clear of them -- never collapsing it -- or the funnel shaves the wall.
      const float len = glm::distance(u, v);
      const float inset = std::min(constants::kAgentRadius, 0.5f * len - 0.05f);
      const glm::vec2 dir = (v - u) / len;
      if (inset > 0.0f) {
        u += dir * inset;
        v -= dir * inset;
      }
      seam = true;
    }
    if (seam) {
      // Shared seam: a funnel portal, oriented left/right for the direction
      // of travel (from the previous portal, or the funnel start).
      const glm::vec2 mid = (u + v) * 0.5f;
      const glm::vec2 ref = portals.empty()
                                ? glm::vec2(from.x, from.z)
                                : (portals.back().left + portals.back().right) * 0.5f;
      glm::vec2 d = mid - ref;
      if (glm::dot(d, d) < kEps * kEps) d = glm::vec2(goal.x, goal.z) - mid;
      const float crossU = d.x * (u.y - mid.y) - d.y * (u.x - mid.x);
      const float crossV = d.x * (v.y - mid.y) - d.y * (v.x - mid.x);
      portals.push_back(crossU >= crossV ? Portal{u, v} : Portal{v, u});
      portalSurface.push_back(route[i]);
      continue;
    }
    glm::vec3 transition = SurfaceTransition(a, b);
    flush(transition);
  }
  flush(goal);
  return true;
}

// Shortest path across one patch around its padded blockers (visibility
// graph over their corners). A start inside a padded blocker (a landing next
// to a parapet) may leave it; a goal inside one is refused.
bool NavMesh::FindBlockedSurfacePath(int surface, glm::vec3 start, glm::vec3 goal,
                                     std::vector<glm::vec3>* outPath, CornerTree* cache) const {
  const WalkSurface& patch = walkSurfaces_[surface];
  const auto& blockers = surfaceBlockers_[surface];
  const glm::vec2 s(start.x, start.z), g(goal.x, goal.z);
  if (SurfaceBlocked(surface, g.x, g.y)) return false;
  // Most legs are open: try the straight line before building the graph.
  const auto crossesBlocker = [&](glm::vec2 from, glm::vec2 to, bool skipStartInside) {
    const glm::vec2 lo = glm::min(from, to), hi = glm::max(from, to);
    for (const auto& blocker : blockers) {
      if (!blocker.Overlaps(lo, hi)) continue;
      if (skipStartInside && PointInConvexPolygon(s, blocker.polygon)) continue;
      if (SegmentEntersConvexPolygon(from, to, blocker.polygon)) return true;
    }
    return false;
  };
  if (!crossesBlocker(s, g, true)) {
    outPath->clear();
    outPath->emplace_back(s.x, SurfaceHeightAt(patch, s.x, s.y), s.y);
    outPath->emplace_back(g.x, SurfaceHeightAt(patch, g.x, g.y), g.y);
    return true;
  }
  CornerTree local;
  auto& [limit, nodes, distance, parent] = cache ? *cache : local;
  const float inf = std::numeric_limits<float>::infinity();
  if (nodes.empty()) {
    nodes = {s, g};
    for (const auto& blocker : blockers) {
      const auto& polygon = blocker.polygon;
      // Way-nodes sit a nudge outside their blocker: a corner on the boundary
      // itself would read as blocked, and a leg running exactly along an edge
      // is numerically unsafe against the strict-interior segment test.
      for (const glm::vec2& p : ExpandConvexPolygon(polygon, 1e-3f)) {
        if ((!cache || glm::distance(s, p) <= limit) &&
            SurfaceContains(surface, p.x, p.y) && !SurfaceBlocked(surface, p.x, p.y)) {
          nodes.push_back(p);
        }
      }
    }
    const size_t n = nodes.size();
    distance.assign(n, inf);
    parent.assign(n, -1);
    std::vector<char> closed(n, 0);
    distance[0] = 0.0f;
    for (;;) {
      int current = -1;
      for (size_t i = 0; i < n; ++i) {
        if (!closed[i] && distance[i] < inf && (current < 0 || distance[i] < distance[current])) {
          current = static_cast<int>(i);
        }
      }
      if (current < 0 || current == 1) break;
      closed[current] = 1;
      for (size_t next = 1; next < n; ++next) {
        if (closed[next] || (cache && next == 1)) continue;
        const float candidate = distance[current] + glm::distance(nodes[current], nodes[next]);
        if (candidate < distance[next] && (!cache || candidate <= limit) &&
            !crossesBlocker(nodes[current], nodes[next], current == 0)) {
          distance[next] = candidate;
          parent[next] = current;
        }
      }
    }
  }
  if (cache) {
    // Slot 1 is the varying goal. The other slots form a shortest-path
    // tree from the fixed source and cannot depend on this destination.
    nodes[1] = g;
    distance[1] = inf;
    for (size_t i = 2; i < nodes.size(); ++i) {
      const float d = distance[i] + glm::distance(nodes[i], g);
      if (d <= limit && d < distance[1] && !crossesBlocker(nodes[i], g, false)) {
        distance[1] = d;
        parent[1] = static_cast<int>(i);
      }
    }
  }
  if (!std::isfinite(distance[1])) return false;
  std::vector<int> route;
  for (int node = 1; node >= 0; node = parent[node]) route.push_back(node);
  std::reverse(route.begin(), route.end());
  outPath->clear();
  for (int node : route) {
    const glm::vec2 p = nodes[node];
    outPath->emplace_back(p.x, SurfaceHeightAt(patch, p.x, p.y), p.y);
  }
  return true;
}

bool NavMesh::FindPolygonGroundPath(glm::vec3 start, glm::vec3 goal,
                                    std::vector<glm::vec3>* outPath) const {
  outPath->clear();
  if (!IsWalkable(start.x, start.z) || !IsWalkable(goal.x, goal.z)) return false;
  std::vector<glm::vec2> nodes = {{start.x, start.z}, {goal.x, goal.z}};
  for (const auto& polygon : paddedPolygons_) {
    for (const glm::vec2& p : polygon) {
      if (p.x >= region_.xMin - kEps && p.x <= region_.xMax + kEps &&
          p.y >= region_.zMin - kEps && p.y <= region_.zMax + kEps) {
        nodes.push_back(p);
      }
    }
  }
  // Broad-phase bounds keep the O(nodes^2) visibility sweep cheap on dense
  // polygon scenes: most node pairs are nowhere near most footprints.
  std::vector<glm::vec4> polygonBounds;  // (xMin, zMin, xMax, zMax)
  polygonBounds.reserve(paddedPolygons_.size());
  for (const auto& polygon : paddedPolygons_) {
    glm::vec4 bounds(std::numeric_limits<float>::infinity(),
                     std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity(),
                     -std::numeric_limits<float>::infinity());
    for (const glm::vec2& p : polygon) {
      bounds.x = std::min(bounds.x, p.x);
      bounds.y = std::min(bounds.y, p.y);
      bounds.z = std::max(bounds.z, p.x);
      bounds.w = std::max(bounds.w, p.y);
    }
    polygonBounds.push_back(bounds);
  }
  // Bucket the polygons into a coarse grid so each visibility test only
  // walks the cells its segment crosses (the same broadphase trick as
  // ComputeReachField's Dijkstra): the previous full sweep over every
  // polygon per node pair cost ~0.3 s per path on enterable-building maps.
  glm::vec2 gridLo(std::min(start.x, goal.x), std::min(start.z, goal.z));
  glm::vec2 gridHi(std::max(start.x, goal.x), std::max(start.z, goal.z));
  for (const glm::vec4& bounds : polygonBounds) {
    if (bounds.x > bounds.z) continue;  // Empty polygon.
    gridLo = glm::min(gridLo, glm::vec2(bounds.x, bounds.y));
    gridHi = glm::max(gridHi, glm::vec2(bounds.z, bounds.w));
  }
  constexpr float kBucketCell = 4.0f;
  const int gridNx =
      std::max(1, static_cast<int>(std::ceil((gridHi.x - gridLo.x) / kBucketCell)));
  const int gridNz =
      std::max(1, static_cast<int>(std::ceil((gridHi.y - gridLo.y) / kBucketCell)));
  const auto cellX = [&](float x) {
    return std::clamp(static_cast<int>((x - gridLo.x) / kBucketCell), 0, gridNx - 1);
  };
  const auto cellZ = [&](float z) {
    return std::clamp(static_cast<int>((z - gridLo.y) / kBucketCell), 0, gridNz - 1);
  };
  std::vector<std::vector<int>> buckets(static_cast<size_t>(gridNx) * gridNz);
  for (size_t i = 0; i < paddedPolygons_.size(); ++i) {
    const glm::vec4& bounds = polygonBounds[i];
    if (bounds.x > bounds.z) continue;
    // The epsilon keeps a polygon whose box ends exactly on a cell boundary
    // bucketed on both sides of it.
    const int x0 = cellX(bounds.x - 1e-3f), x1 = cellX(bounds.z + 1e-3f);
    const int z0 = cellZ(bounds.y - 1e-3f), z1 = cellZ(bounds.w + 1e-3f);
    for (int gz = z0; gz <= z1; ++gz) {
      for (int gx = x0; gx <= x1; ++gx) {
        buckets[static_cast<size_t>(gz) * gridNx + gx].push_back(static_cast<int>(i));
      }
    }
  }
  // Each polygon is in every bucket its box overlaps, so a crossing polygon
  // always shares a cell with the segment; the stamp dedupes repeat visits.
  std::vector<int> stamp(paddedPolygons_.size(), -1);
  int query = 0;
  auto clear = [&](glm::vec2 a, glm::vec2 b) {
    ++query;
    const float xMin = std::min(a.x, b.x), xMax = std::max(a.x, b.x);
    const float zMin = std::min(a.y, b.y), zMax = std::max(a.y, b.y);
    const auto cellBlocked = [&](int gx, int gz) {
      for (int i : buckets[static_cast<size_t>(gz) * gridNx + gx]) {
        if (stamp[i] == query) continue;
        stamp[i] = query;
        const glm::vec4& bounds = polygonBounds[i];
        if (xMax < bounds.x || xMin > bounds.z || zMax < bounds.y || zMin > bounds.w) continue;
        if (SegmentEntersConvexPolygon(a, b, paddedPolygons_[i])) return true;
      }
      return false;
    };
    // Amanatides-Woo cell walk from a to b.
    int cx = cellX(a.x), cz = cellZ(a.y);
    const int ex = cellX(b.x), ez = cellZ(b.y);
    const glm::vec2 d = b - a;
    const int stepX = d.x > 0.0f ? 1 : -1, stepZ = d.y > 0.0f ? 1 : -1;
    const float inf = std::numeric_limits<float>::infinity();
    float tMaxX = inf, tDeltaX = inf, tMaxZ = inf, tDeltaZ = inf;
    if (std::fabs(d.x) > 1e-9f) {
      const float edge = gridLo.x + (cx + (stepX > 0 ? 1 : 0)) * kBucketCell;
      tMaxX = (edge - a.x) / d.x;
      tDeltaX = kBucketCell / std::fabs(d.x);
    }
    if (std::fabs(d.y) > 1e-9f) {
      const float edge = gridLo.y + (cz + (stepZ > 0 ? 1 : 0)) * kBucketCell;
      tMaxZ = (edge - a.y) / d.y;
      tDeltaZ = kBucketCell / std::fabs(d.y);
    }
    while (true) {
      if (cellBlocked(cx, cz)) return false;
      if (cx == ex && cz == ez) break;
      if (tMaxX < tMaxZ) {
        cx += stepX;
        tMaxX += tDeltaX;
      } else {
        cz += stepZ;
        tMaxZ += tDeltaZ;
      }
      if (cx < 0 || cz < 0 || cx >= gridNx || cz >= gridNz) break;
    }
    return true;
  };
  const size_t n = nodes.size();
  std::vector<float> distance(n, std::numeric_limits<float>::infinity());
  std::vector<int> parent(n, -1);
  std::vector<char> closed(n, false);
  // A* over the lazily discovered visibility graph: the straight-line
  // heuristic is admissible and consistent for Euclidean shortest paths, so
  // the result matches the previous Dijkstra; testing the distance
  // improvement before the (far costlier) visibility test and expanding
  // toward the goal first is what makes the sweep affordable.
  const glm::vec2 goalNode = nodes[1];
  using Entry = std::pair<float, int>;  // f = g + straight-line-to-goal, node.
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  distance[0] = 0.0f;
  open.push({glm::distance(nodes[0], goalNode), 0});
  while (!open.empty()) {
    const auto [f, current] = open.top();
    open.pop();
    if (closed[current]) continue;
    closed[current] = true;
    if (current == 1) break;
    const float d = distance[current];
    for (size_t next = 0; next < n; ++next) {
      if (next == static_cast<size_t>(current) || closed[next]) continue;
      const float candidate = d + glm::distance(nodes[current], nodes[next]);
      if (candidate >= distance[next]) continue;
      if (!clear(nodes[current], nodes[next])) continue;
      distance[next] = candidate;
      parent[next] = current;
      open.push({candidate + glm::distance(nodes[next], goalNode), static_cast<int>(next)});
    }
  }
  if (!std::isfinite(distance[1])) return false;
  std::vector<int> route;
  for (int node = 1; node >= 0; node = parent[node]) route.push_back(node);
  std::reverse(route.begin(), route.end());
  for (int node : route) {
    const glm::vec2 p = nodes[node];
    outPath->emplace_back(p.x, 0.0f, p.y);
  }
  LiftGroundPathOntoTerrain(outPath);
  return true;
}

bool NavMesh::FindPath(glm::vec3 start, glm::vec3 goal, std::vector<glm::vec3>* outPath) const {
  if (!outPath) return false;
  outPath->clear();
  const int startSurface = FindWalkSurfaceContaining(start.x, start.z, start.y);
  const int goalSurface = FindWalkSurfaceContaining(goal.x, goal.z, goal.y);
  if (startSurface < 0 && goalSurface < 0) return FindGroundPath(start, goal, outPath);
  if (startSurface >= 0 && goalSurface >= 0) {
    return FindSurfacePath(startSurface, start, goalSurface, goal, outPath);
  }

  // The only ground/surface transition is a patch that explicitly declares
  // a ramp foot. Try every such patch that is actually joined to the surface
  // end of the route (the cached surface graph says which; a stair foot in
  // another building never reaches this floor) and retain the shortest
  // complete route.
  std::vector<glm::vec3> best;
  float bestLength = std::numeric_limits<float>::infinity();
  const int surfaceEnd = startSurface >= 0 ? startSurface : goalSurface;
  const std::vector<glm::vec3> endpoints = {start, goal};
  for (size_t entry = 0; entry < walkSurfaces_.size(); ++entry) {
    if (static_cast<int>(entry) != surfaceEnd && surfaceParent_[entry][surfaceEnd] < 0) continue;
    for (const glm::vec3& connection :
         GroundConnectionPoints(static_cast<int>(entry), &endpoints)) {
      glm::vec3 groundConnection = connection;
      groundConnection.y = ground_.HeightAt(connection.x, connection.z);
      std::vector<glm::vec3> groundPath, surfacePath, candidate;
      bool found = false;
      if (startSurface < 0) {
        found = FindGroundPath(start, groundConnection, &groundPath) &&
                FindSurfacePath(static_cast<int>(entry), connection, goalSurface, goal,
                                &surfacePath);
        candidate = std::move(groundPath);
        candidate.insert(candidate.end(), surfacePath.begin(), surfacePath.end());
      } else {
        found = FindSurfacePath(startSurface, start, static_cast<int>(entry), connection,
                                &surfacePath) &&
                FindGroundPath(groundConnection, goal, &groundPath);
        candidate = std::move(surfacePath);
        candidate.insert(candidate.end(), groundPath.begin(), groundPath.end());
      }
      if (!found) continue;
      float length = 0.0f;
      for (size_t i = 0; i + 1 < candidate.size(); ++i) {
        length += glm::distance(candidate[i], candidate[i + 1]);
      }
      if (length < bestLength) {
        bestLength = length;
        best = std::move(candidate);
      }
    }
  }
  if (best.empty()) return false;
  *outPath = std::move(best);
  return true;
}

// The ground beneath the low part of a ramp (or any deck hugging the ground)
// has no headroom, so it is impassable: block the sub-polygon of each surface
// whose clearance lies in (kFootSlack, kMinDeckHeadroom). The slab plane is
// linear, so clipping the convex footprint against the two clearance levels
// stays convex. Clearance near zero (the ramp foot itself) stays open so the
// ground-to-ramp transition remains reachable.
void NavMesh::AddLowDeckBlockers(float agentRadius) {
  for (const WalkSurface& surface : walkSurfaces_) {
    if (surface.vertices.size() < 3) continue;
    // A restored terrain roof over a tunnel bore rests on the surrounding
    // tier along its long sides: its corners read near-zero clearance while
    // the bore beneath was planned with full headroom. The clip below only
    // sees the corners and would block the whole road through the tunnel.
    if (surface.terrain) continue;
    std::vector<glm::vec3> pts;
    for (const glm::vec3& v : surface.vertices) {
      pts.emplace_back(v.x, v.z, v.y - ground_.HeightAt(v.x, v.z));  // (x, z, clearance)
    }
    // Sutherland-Hodgman against clearance >= lo, then clearance <= hi.
    auto clip = [](const std::vector<glm::vec3>& in, float level, bool keepAbove) {
      std::vector<glm::vec3> out;
      for (size_t i = 0; i < in.size(); ++i) {
        const glm::vec3& a = in[i];
        const glm::vec3& b = in[(i + 1) % in.size()];
        const bool aIn = keepAbove ? a.z >= level : a.z <= level;
        const bool bIn = keepAbove ? b.z >= level : b.z <= level;
        if (aIn) out.push_back(a);
        if (aIn != bIn) {
          const float t = (level - a.z) / (b.z - a.z);
          out.push_back(a + (b - a) * t);
        }
      }
      return out;
    };
    constexpr float kFootSlack = 0.3f;
    float footSlack = kFootSlack;
    // A declared ground transition whose lowest edge is already raised is a
    // step up onto the slab, not a ramp foot: its connection stays reachable.
    if (surface.connectsToGround) {
      float lowest = pts.front().z;
      for (const glm::vec3& p : pts) lowest = std::min(lowest, p.z);
      if (lowest > kFootSlack) continue;
      // The agent padding below would otherwise creep back down a steep
      // ramp (a crate ramp, a stair flight) and swallow its foot, leaving the
      // ground connection unwalkable. Start the band higher by the clearance
      // the padding spans along the slope, so the padded blocker still
      // begins at kFootSlack above the foot.
      const glm::vec3 p0 = surface.vertices[0];
      glm::vec3 normal(0.0f);
      for (size_t i = 1; i + 1 < surface.vertices.size() && std::fabs(normal.y) < 1e-6f; ++i) {
        normal = glm::cross(surface.vertices[i] - p0, surface.vertices[i + 1] - p0);
      }
      if (std::fabs(normal.y) > 1e-6f) {
        const float slope = std::hypot(normal.x / normal.y, normal.z / normal.y);
        footSlack += agentRadius * slope;
      }
    }
    std::vector<glm::vec3> band = clip(pts, footSlack, true);
    band = clip(band, constants::kMinDeckHeadroom, false);
    if (band.size() < 3) continue;
    std::vector<glm::vec2> polygon;
    for (const glm::vec3& p : band) polygon.emplace_back(p.x, p.y);
    std::vector<glm::vec2> padded = ExpandConvexPolygon(polygon, agentRadius);
    if (padded.size() < 3) continue;
    polygonMode_ = true;
    paddedPolygons_.push_back(std::move(padded));
    paddedPolygonPad_.push_back(0.0f);
  }
}

bool NavMesh::GroundUnderLowDeck(float x, float z) const {
  // Below kFootSlack the deck is effectively at grade (a ramp foot or slab
  // edge), where the ground and the deck are the same place.
  constexpr float kFootSlack = 0.3f;
  const float groundY = ground_.HeightAt(x, z);
  for (int i : SurfaceCandidates(x, z)) {
    if (!SurfaceContains(i, x, z)) continue;
    const float clearance = SurfaceHeightAt(walkSurfaces_[i], x, z) - groundY;
    if (clearance > kFootSlack && clearance < constants::kMinDeckHeadroom) return true;
  }
  return false;
}

bool NavMesh::FindPlanarGroundPath(glm::vec3 start, glm::vec3 goal,
                                   std::vector<glm::vec3>* outPath) const {
  if (!outPath) return false;
  outPath->clear();

  if (polygonMode_) return FindPolygonGroundPath(start, goal, outPath);

  const int startCell = FindCellContaining(start.x, start.z);
  const int goalCell = FindCellContaining(goal.x, goal.z);
  if (startCell < 0 || goalCell < 0) return false;
  start.y = cells_[startCell].elevation;
  goal.y = cells_[goalCell].elevation;

  if (startCell == goalCell) {
    outPath->push_back(start);
    outPath->push_back(goal);
    // Same lift as the multi-cell exit below: without it a short move whose
    // start and goal share one slab cell would stay at flat-space y = 0 and
    // the figure would walk under the hills.
    LiftGroundPathOntoTerrain(outPath);
    return true;
  }

  // Where a path crosses from cell `a` into `b`: it walks to `approach` in
  // `a`, then continues from `landing` in `b`. Same-elevation borders use the
  // point on the border nearest the straight line from `from` to the goal; climbs walk to the point in `a` nearest `b`'s
  // top, then step straight up (or down) onto the nearest point within `b`.
  auto transition = [&](const NavCell& a, const NavCell& b, glm::vec3 from,
                        glm::vec3* approach, glm::vec3* landing) {
    if (std::fabs(a.elevation - b.elevation) > kEps) {
      const glm::vec3 bCenter = b.Center();
      *approach = glm::vec3(std::clamp(bCenter.x, a.xMin, a.xMax), a.elevation,
                            std::clamp(bCenter.z, a.zMin, a.zMax));
      *landing = glm::vec3(std::clamp(approach->x, b.xMin, b.xMax), b.elevation,
                           std::clamp(approach->z, b.zMin, b.zMax));
    } else {
      const float zLo = std::max(a.zMin, b.zMin);
      const float zHi = std::min(a.zMax, b.zMax);
      const float boundaryX = std::fabs(a.xMax - b.xMin) < kEps ? a.xMax : a.xMin;
      const float dx = goal.x - from.x;
      const float t = std::fabs(dx) > kEps ? std::clamp((boundaryX - from.x) / dx, 0.0f, 1.0f) : 0.0f;
      const float z = std::clamp(from.z + t * (goal.z - from.z), zLo, zHi);
      *approach = *landing = glm::vec3(boundaryX, a.elevation, z);
    }
  };

  // A* over cells, costed by the actual walking distance between the points
  // where the path enters each cell (not cell centers, which badly misjudge
  // large cells and can make crossing a crate look cheaper than walking
  // around it).
  const size_t n = cells_.size();
  std::vector<float> gScore(n, std::numeric_limits<float>::infinity());
  std::vector<int> cameFrom(n, -1);
  std::vector<bool> closed(n, false);
  std::vector<glm::vec3> entry(n, start);

  auto heuristic = [&](int cell) { return glm::distance(entry[cell], goal); };

  using QueueItem = std::pair<float, int>;
  std::priority_queue<QueueItem, std::vector<QueueItem>, std::greater<QueueItem>> open;
  gScore[startCell] = 0.0f;
  open.push({heuristic(startCell), startCell});

  bool found = false;
  while (!open.empty()) {
    const auto [f, current] = open.top();
    open.pop();
    (void)f;
    if (closed[current]) continue;
    closed[current] = true;
    if (current == goalCell) {
      found = true;
      break;
    }

    for (int next : neighbors_[current]) {
      if (closed[next]) continue;
      glm::vec3 approach, landing;
      transition(cells_[current], cells_[next], entry[current], &approach, &landing);
      const float tentativeG = gScore[current] + glm::distance(entry[current], approach) +
                               glm::distance(approach, landing);
      if (tentativeG < gScore[next]) {
        gScore[next] = tentativeG;
        cameFrom[next] = current;
        entry[next] = landing;
        open.push({tentativeG + heuristic(next), next});
      }
    }
  }

  if (!found) return false;

  std::vector<int> cellPath;
  for (int node = goalCell; node != -1; node = cameFrom[node]) {
    cellPath.push_back(node);
  }
  std::reverse(cellPath.begin(), cellPath.end());

  // Walk the cell corridor. Each maximal run of same-elevation cells is
  // pulled taut with the funnel algorithm through the shared cell borders;
  // climb transitions are hard waypoints (approach, then landing).
  outPath->push_back(start);
  glm::vec3 from = start;
  std::vector<Portal> portals;
  auto flush = [&](glm::vec3 to) {
    std::vector<glm::vec2> pts;
    Funnel({from.x, from.z}, {to.x, to.z}, portals, &pts);
    for (const auto& pt : pts) {
      const glm::vec3 p(pt.x, from.y, pt.y);
      if (glm::distance(p, outPath->back()) > kEps) outPath->push_back(p);
    }
    if (outPath->size() == 1 || glm::distance(outPath->back(), to) > kEps) {
      outPath->push_back(to);
    }
    outPath->back().y = to.y;
    portals.clear();
  };
  for (size_t i = 0; i + 1 < cellPath.size(); ++i) {
    const NavCell& a = cells_[cellPath[i]];
    const NavCell& b = cells_[cellPath[i + 1]];
    if (std::fabs(a.elevation - b.elevation) > kEps) {
      glm::vec3 approach, landing;
      transition(a, b, from, &approach, &landing);
      flush(approach);
      outPath->push_back(landing);
      from = landing;
    } else {
      const float zLo = std::max(a.zMin, b.zMin);
      const float zHi = std::min(a.zMax, b.zMax);
      const bool movingPosX = std::fabs(a.xMax - b.xMin) < kEps;
      const float boundaryX = movingPosX ? a.xMax : a.xMin;
      // Orientation matches TriArea2's handedness: moving +x, "left" is zHi.
      const glm::vec2 lo(boundaryX, zLo), hi(boundaryX, zHi);
      portals.push_back(movingPosX ? Portal{hi, lo} : Portal{lo, hi});
    }
  }
  flush(goal);

  LiftGroundPathOntoTerrain(outPath);
  return true;
}

bool NavMesh::GroundSegmentWalkable(glm::vec2 a, glm::vec2 b) const {
  if (ground_.Empty()) return true;
  constexpr float kSlopeSample = 0.25f;
  const float length = glm::distance(a, b);
  const int pieces = std::max(1, static_cast<int>(std::ceil(length / kSlopeSample)));
  const float ds = length / static_cast<float>(pieces);
  float prev = ground_.HeightAt(a.x, a.y);
  for (int k = 1; k <= pieces; ++k) {
    const glm::vec2 p = a + (b - a) * (static_cast<float>(k) / static_cast<float>(pieces));
    const float h = ground_.HeightAt(p.x, p.y);
    if (std::fabs(h - prev) > constants::kMaxWalkSlope * ds + 1e-3f) return false;
    prev = h;
  }
  return true;
}

bool NavMesh::GroundSegmentClear(glm::vec2 a, glm::vec2 b) const {
  if (!polygonMode_) {
    return LineOfSightClear(glm::vec3(a.x, 0.0f, a.y), glm::vec3(b.x, 0.0f, b.y), paddedFootprints_);
  }
  for (const auto& polygon : paddedPolygons_) {
    if (SegmentEntersConvexPolygon(a, b, polygon)) return false;
  }
  return true;
}

// Fallback for a planar route that would climb a sheer face: Dijkstra/A* over
// a 0.25 lattice anchored at `start` (the ReachField moves), skipping any move
// onto terrain steeper than the walkable slope, then pulled taut.
bool NavMesh::FindSlopeAwareGroundPath(glm::vec3 start, glm::vec3 goal,
                                       std::vector<glm::vec3>* outPath, float maxLength) const {
  outPath->clear();
  constexpr float kCell = 0.25f;
  constexpr float kMargin = 8.0f;
  constexpr float kGoalReach = 0.6f;
  const glm::vec2 s(start.x, start.z), g(goal.x, goal.z);
  if (!IsWalkable(s.x, s.y) || !IsWalkable(g.x, g.y)) return false;
  const float xMin = std::max(region_.xMin, std::min(s.x, g.x) - kMargin);
  const float xMax = std::min(region_.xMax, std::max(s.x, g.x) + kMargin);
  const float zMin = std::max(region_.zMin, std::min(s.y, g.y) - kMargin);
  const float zMax = std::min(region_.zMax, std::max(s.y, g.y) + kMargin);
  const int ix0 = static_cast<int>(std::ceil((xMin - s.x) / kCell));
  const int ix1 = static_cast<int>(std::floor((xMax - s.x) / kCell));
  const int iz0 = static_cast<int>(std::ceil((zMin - s.y) / kCell));
  const int iz1 = static_cast<int>(std::floor((zMax - s.y) / kCell));
  const int nx = ix1 - ix0 + 1, nz = iz1 - iz0 + 1;
  if (nx <= 0 || nz <= 0) return false;
  const auto indexOf = [&](int ix, int iz) { return (iz - iz0) * nx + (ix - ix0); };
  const auto pointOf = [&](int ix, int iz) { return s + glm::vec2(ix, iz) * kCell; };

  static const int kMoves[16][2] = {{1, 0},  {-1, 0}, {0, 1},  {0, -1}, {1, 1},  {1, -1},
                                    {-1, 1}, {-1, -1}, {2, 1},  {2, -1}, {-2, 1}, {-2, -1},
                                    {1, 2},  {1, -2}, {-1, 2}, {-1, -2}};
  // Polygon scenes: IsWalkable and GroundSegmentClear sweep every padded
  // polygon, and the lattice makes hundreds of thousands of point and short
  // segment queries. Bucket the polygons that can touch the window into a
  // coarse grid once and test only a query's own cells, each polygon behind
  // its bounding box.
  std::vector<const std::vector<glm::vec2>*> nearPolygons;
  std::vector<glm::vec4> nearBounds;  // (xMin, zMin, xMax, zMax)
  constexpr float kBucketCell = 2.0f;
  const int bucketNx = std::max(1, static_cast<int>(std::ceil((xMax - xMin) / kBucketCell)));
  const int bucketNz = std::max(1, static_cast<int>(std::ceil((zMax - zMin) / kBucketCell)));
  std::vector<std::vector<int>> buckets;
  const auto bucketX = [&](float x) {
    return std::clamp(static_cast<int>((x - xMin) / kBucketCell), 0, bucketNx - 1);
  };
  const auto bucketZ = [&](float z) {
    return std::clamp(static_cast<int>((z - zMin) / kBucketCell), 0, bucketNz - 1);
  };
  if (polygonMode_) {
    buckets.resize(static_cast<size_t>(bucketNx) * bucketNz);
    for (const auto& polygon : paddedPolygons_) {
      if (polygon.size() < 3) continue;
      glm::vec2 lo = polygon[0], hi = polygon[0];
      for (const glm::vec2& v : polygon) {
        lo = glm::min(lo, v);
        hi = glm::max(hi, v);
      }
      if (hi.x < xMin || lo.x > xMax || hi.y < zMin || lo.y > zMax) continue;
      const int index = static_cast<int>(nearPolygons.size());
      nearPolygons.push_back(&polygon);
      nearBounds.emplace_back(lo.x, lo.y, hi.x, hi.y);
      for (int gz = bucketZ(lo.y); gz <= bucketZ(hi.y); ++gz) {
        for (int gx = bucketX(lo.x); gx <= bucketX(hi.x); ++gx) {
          buckets[static_cast<size_t>(gz) * bucketNx + gx].push_back(index);
        }
      }
    }
  }
  // A polygon is in every bucket its box overlaps, so a hitting polygon
  // always shares a cell with the query's box; the repeat visits over a
  // multi-cell box only re-test by bounding box, which is cheap.
  const auto anyPolygonHits = [&](glm::vec2 lo, glm::vec2 hi, const auto& test) {
    for (int gz = bucketZ(lo.y); gz <= bucketZ(hi.y); ++gz) {
      for (int gx = bucketX(lo.x); gx <= bucketX(hi.x); ++gx) {
        for (int k : buckets[static_cast<size_t>(gz) * bucketNx + gx]) {
          const glm::vec4& bounds = nearBounds[k];
          if (hi.x < bounds.x || lo.x > bounds.z || hi.y < bounds.y || lo.y > bounds.w) continue;
          if (test(*nearPolygons[k])) return true;
        }
      }
    }
    return false;
  };
  const auto pointWalkable = [&](glm::vec2 p) {
    if (!polygonMode_) return IsWalkable(p.x, p.y);
    if (p.x < region_.xMin || p.x > region_.xMax || p.y < region_.zMin || p.y > region_.zMax) {
      return false;
    }
    return !anyPolygonHits(p, p, [&](const std::vector<glm::vec2>& polygon) {
      return PointInConvexPolygon(p, polygon);
    });
  };
  const auto segmentClear = [&](glm::vec2 a, glm::vec2 b) {
    if (!polygonMode_) return GroundSegmentClear(a, b);
    return !anyPolygonHits(glm::min(a, b), glm::max(a, b),
                           [&](const std::vector<glm::vec2>& polygon) {
                             return SegmentEntersConvexPolygon(a, b, polygon);
                           });
  };
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<float> dist(static_cast<size_t>(nx) * nz, inf);
  std::vector<int> parent(dist.size(), -1);
  std::vector<char> walkable(dist.size(), -1);
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  const int startIdx = indexOf(0, 0);
  dist[startIdx] = 0.0f;
  open.push({glm::distance(s, g), startIdx});
  int endIdx = -1;
  while (!open.empty()) {
    const auto [f, idx] = open.top();
    open.pop();
    // f is a lower bound on any route through this node, so once it passes
    // maxLength the caller's existing route cannot be beaten.
    if (f >= maxLength) return false;
    const int ix = idx % nx + ix0, iz = idx / nx + iz0;
    const glm::vec2 p = pointOf(ix, iz);
    if (glm::distance(p, g) <= kGoalReach && segmentClear(p, g) && GroundSegmentWalkable(p, g)) {
      endIdx = idx;
      break;
    }
    for (const auto& m : kMoves) {
      const int jx = ix + m[0], jz = iz + m[1];
      if (jx < ix0 || jx > ix1 || jz < iz0 || jz > iz1) continue;
      const int jdx = indexOf(jx, jz);
      const glm::vec2 q = pointOf(jx, jz);
      const float nd = dist[idx] + glm::distance(p, q);
      if (nd >= dist[jdx]) continue;
      char& w = walkable[jdx];
      if (w < 0) w = pointWalkable(q) ? 1 : 0;
      if (!w || !GroundSegmentWalkable(p, q) || !segmentClear(p, q)) continue;
      dist[jdx] = nd;
      parent[jdx] = idx;
      open.push({nd + glm::distance(q, g), jdx});
    }
  }
  if (endIdx < 0) return false;

  std::vector<glm::vec2> lattice;
  for (int node = endIdx; node >= 0; node = parent[node]) {
    lattice.push_back(pointOf(node % nx + ix0, node / nx + iz0));
  }
  std::reverse(lattice.begin(), lattice.end());
  lattice.front() = s;
  if (glm::distance(lattice.back(), g) > kEps) lattice.push_back(g);

  // Pull taut: from each kept point, jump to the farthest later point that is
  // still a clear, walkable straight line.
  constexpr size_t kLookahead = 48;
  outPath->push_back(glm::vec3(s.x, 0.0f, s.y));
  size_t i = 0;
  while (i + 1 < lattice.size()) {
    size_t j = std::min(lattice.size() - 1, i + kLookahead);
    while (j > i + 1 && !(segmentClear(lattice[i], lattice[j]) &&
                          GroundSegmentWalkable(lattice[i], lattice[j]))) {
      --j;
    }
    outPath->push_back(glm::vec3(lattice[j].x, 0.0f, lattice[j].y));
    i = j;
  }
  LiftGroundPathOntoTerrain(outPath);
  return true;
}

bool NavMesh::FindGroundPath(glm::vec3 start, glm::vec3 goal,
                             std::vector<glm::vec3>* outPath) const {
  if (!FindPlanarGroundPath(start, goal, outPath)) return false;
  if (polygonMode_) {
    // The visibility graph bends only at padded polygon corners, and where
    // polygons overlap (a wall run or slanted wall drawn as overlapping
    // pieces, a stair blocker across a wall) the union's boundary has
    // stretches without a single usable corner: the A* then detours far
    // around free space ComputeReachField walks straight through, and the
    // drawn move boundary covers spots whose click is priced out of budget.
    // When the route comes back well over the straight line, cross-check
    // with the same 0.25 lattice the reach field prices and keep the
    // shorter answer.
    float length = 0.0f;
    for (size_t i = 0; i + 1 < outPath->size(); ++i) {
      length += glm::distance((*outPath)[i], (*outPath)[i + 1]);
    }
    if (length > glm::distance(start, goal) + 2.0f) {
      std::vector<glm::vec3> lattice;
      if (FindSlopeAwareGroundPath(start, goal, &lattice, length)) {
        float latticeLength = 0.0f;
        for (size_t i = 0; i + 1 < lattice.size(); ++i) {
          latticeLength += glm::distance(lattice[i], lattice[i + 1]);
        }
        if (latticeLength < length) *outPath = std::move(lattice);
      }
    }
  }
  if (ground_.Empty()) return true;
  bool walkable = true;
  for (size_t i = 0; walkable && i + 1 < outPath->size(); ++i) {
    walkable = GroundSegmentWalkable({(*outPath)[i].x, (*outPath)[i].z},
                                     {(*outPath)[i + 1].x, (*outPath)[i + 1].z});
  }
  if (walkable) return true;
  return FindSlopeAwareGroundPath(start, goal, outPath);
}

// Lift a flat-space ground path onto the terrain: every ground-level waypoint
// (y == 0 in flat space; climb-top waypoints keep their obstacle height)
// gets its Y from the heightfield, and ground segments are densified so
// linear interpolation between waypoints tracks the slope.
void NavMesh::LiftGroundPathOntoTerrain(std::vector<glm::vec3>* outPath) const {
  if (ground_.Empty()) return;
  constexpr float kTerrainPathStep = 1.0f;
  std::vector<glm::vec3> lifted;
  lifted.reserve(outPath->size() * 4);
  const auto isGroundLevel = [](const glm::vec3& p) { return std::fabs(p.y) < kEps; };
  const auto lift = [&](glm::vec3 p) {
    if (isGroundLevel(p)) p.y = ground_.HeightAt(p.x, p.z);
    return p;
  };
  for (size_t i = 0; i < outPath->size(); ++i) {
    const glm::vec3& a = (*outPath)[i];
    lifted.push_back(lift(a));
    if (i + 1 >= outPath->size()) continue;
    const glm::vec3& b = (*outPath)[i + 1];
    if (!isGroundLevel(a) || !isGroundLevel(b)) continue;  // Climb steps stay two points.
    const float len = glm::length(glm::vec2(b.x - a.x, b.z - a.z));
    const int pieces = static_cast<int>(std::ceil(len / kTerrainPathStep));
    for (int k = 1; k < pieces; ++k) {
      const float t = static_cast<float>(k) / static_cast<float>(pieces);
      glm::vec3 p = a + (b - a) * t;
      p.y = ground_.HeightAt(p.x, p.z);
      lifted.push_back(p);
    }
  }
  *outPath = std::move(lifted);
}

std::vector<ReachField> SplitReachSheets(const ReachField& field) {
  std::vector<ReachField> sheets;
  const int nx = field.nx, nz = field.nz;
  const size_t total = static_cast<size_t>(nx) * nz;
  if (field.stacked.empty() || nx <= 0 || nz <= 0 || field.dist.size() != total ||
      field.surfaceY.size() != total) {
    return sheets;
  }

  // Every reached sample -- the grid's one per node plus the stacked ones --
  // flattened into a per-node CSR list.
  struct Sample {
    int node = 0;
    float dist = 0.0f;
    float y = 0.0f;
    char elevated = 0;
    int sheet = -1;
  };
  std::vector<int> start(total + 1, 0);
  std::vector<Sample> samples;
  {
    std::vector<int> count(total, 0);
    for (int iz = 0; iz < nz; ++iz) {
      for (int ix = 0; ix < nx; ++ix) {
        if (field.Reached(ix, iz)) ++count[iz * nx + ix];
      }
    }
    for (const ReachField::StackedSample& s : field.stacked) {
      if (!s.endpointBlocked) ++count[s.node];
    }
    for (size_t i = 0; i < total; ++i) start[i + 1] = start[i] + count[i];
    samples.resize(start[total]);
    std::vector<int> cursor(start.begin(), start.end() - 1);
    const bool haveElevated = field.elevated.size() == total;
    for (int iz = 0; iz < nz; ++iz) {
      for (int ix = 0; ix < nx; ++ix) {
        const int node = iz * nx + ix;
        if (!field.Reached(ix, iz)) continue;
        samples[cursor[node]++] = {node, field.dist[node], field.surfaceY[node],
                                   static_cast<char>(haveElevated ? field.elevated[node] : 0),
                                   -1};
      }
    }
    for (const ReachField::StackedSample& s : field.stacked) {
      if (s.endpointBlocked) continue;  // Carved: not steppable, so not drawn.
      samples[cursor[s.node]++] = {s.node, s.dist, s.surfaceY, s.elevated, -1};
    }
  }

  // Greedy sheet assignment, lowest seed first (the ground and whatever
  // climbs away from it, then each floor above): BFS over 8-neighbour sample
  // adjacency within kReachLayerStep, refusing nodes the sheet already holds
  // a sample at. A fragment the growth cuts off (a flight's top rows whose
  // nodes the ground sheet claimed) simply becomes its own small sheet; the
  // renderer's seam suppression (LayerContinues) hides every cut.
  std::vector<int> order(samples.size());
  for (size_t i = 0; i < order.size(); ++i) order[i] = static_cast<int>(i);
  std::sort(order.begin(), order.end(),
            [&](int a, int b) { return samples[a].y < samples[b].y; });
  constexpr size_t kMaxSheets = 32;
  std::vector<std::vector<int>> sheetSamples;
  std::vector<int> occupied;
  std::vector<int> queue;
  for (int seed : order) {
    if (samples[seed].sheet >= 0) continue;
    if (sheetSamples.size() >= kMaxSheets) break;
    const int sheet = static_cast<int>(sheetSamples.size());
    sheetSamples.emplace_back();
    occupied.assign(total, -1);
    samples[seed].sheet = sheet;
    occupied[samples[seed].node] = seed;
    sheetSamples[sheet].push_back(seed);
    queue.assign(1, seed);
    while (!queue.empty()) {
      const Sample s = samples[queue.back()];
      queue.pop_back();
      const int ix = s.node % nx, iz = s.node / nx;
      for (int dz = -1; dz <= 1; ++dz) {
        for (int dx = -1; dx <= 1; ++dx) {
          if (dx == 0 && dz == 0) continue;
          const int jx = ix + dx, jz = iz + dz;
          if (jx < 0 || jz < 0 || jx >= nx || jz >= nz) continue;
          const int m = jz * nx + jx;
          if (occupied[m] >= 0) continue;
          int best = -1;
          float bestDy = kReachLayerStep;
          for (int t = start[m]; t < start[m + 1]; ++t) {
            if (samples[t].sheet >= 0) continue;
            const float dy = std::fabs(samples[t].y - s.y);
            if (dy <= bestDy) {
              bestDy = dy;
              best = t;
            }
          }
          if (best < 0) continue;
          samples[best].sheet = sheet;
          occupied[m] = best;
          sheetSamples[sheet].push_back(best);
          queue.push_back(best);
        }
      }
    }
  }

  // Emit each sheet windowed to its samples plus the margin the frontier
  // smoothing and outline passes look past the reach.
  constexpr int kSheetMargin = 18;
  const float inf = std::numeric_limits<float>::infinity();
  const bool haveGround = field.groundY.size() == total;
  const bool haveWalkable = field.walkable.size() == total;
  const bool haveWall = field.wallDist.size() == total;
  const bool haveEdge = field.edgeDist.size() == total;
  const bool haveElevated = field.elevated.size() == total;
  for (const std::vector<int>& ids : sheetSamples) {
    if (ids.empty()) continue;
    int x0 = nx, x1 = -1, z0 = nz, z1 = -1;
    for (int sid : ids) {
      const int ix = samples[sid].node % nx, iz = samples[sid].node / nx;
      x0 = std::min(x0, ix);
      x1 = std::max(x1, ix);
      z0 = std::min(z0, iz);
      z1 = std::max(z1, iz);
    }
    x0 = std::max(0, x0 - kSheetMargin);
    z0 = std::max(0, z0 - kSheetMargin);
    x1 = std::min(nx - 1, x1 + kSheetMargin);
    z1 = std::min(nz - 1, z1 + kSheetMargin);
    ReachField sheet;
    sheet.step = field.step;
    sheet.budget = field.budget;
    sheet.revision = field.revision;
    sheet.minX = field.minX + x0 * field.step;
    sheet.minZ = field.minZ + z0 * field.step;
    sheet.nx = x1 - x0 + 1;
    sheet.nz = z1 - z0 + 1;
    const size_t sheetTotal = static_cast<size_t>(sheet.nx) * sheet.nz;
    sheet.dist.assign(sheetTotal, inf);
    sheet.surfaceY.resize(sheetTotal);
    if (haveElevated) sheet.elevated.assign(sheetTotal, 0);
    if (haveWalkable) sheet.walkable.resize(sheetTotal);
    if (haveWall) sheet.wallDist.resize(sheetTotal);
    if (haveEdge) sheet.edgeDist.resize(sheetTotal);
    sheet.layerStart.assign(sheetTotal + 1, 0);
    for (int iz = 0; iz < sheet.nz; ++iz) {
      for (int ix = 0; ix < sheet.nx; ++ix) {
        const size_t local = static_cast<size_t>(iz) * sheet.nx + ix;
        const size_t parent = static_cast<size_t>(iz + z0) * nx + (ix + x0);
        sheet.surfaceY[local] = haveGround ? field.groundY[parent] : field.surfaceY[parent];
        if (haveWalkable) sheet.walkable[local] = field.walkable[parent];
        if (haveWall) sheet.wallDist[local] = field.wallDist[parent];
        if (haveEdge) sheet.edgeDist[local] = field.edgeDist[parent];
        sheet.layerStart[local + 1] =
            sheet.layerStart[local] + (start[parent + 1] - start[parent]);
      }
    }
    sheet.layerY.resize(sheet.layerStart[sheetTotal]);
    for (int iz = 0; iz < sheet.nz; ++iz) {
      for (int ix = 0; ix < sheet.nx; ++ix) {
        const size_t local = static_cast<size_t>(iz) * sheet.nx + ix;
        const size_t parent = static_cast<size_t>(iz + z0) * nx + (ix + x0);
        int k = sheet.layerStart[local];
        for (int t = start[parent]; t < start[parent + 1]; ++t) sheet.layerY[k++] = samples[t].y;
      }
    }
    for (int sid : ids) {
      const Sample& s = samples[sid];
      const int ix = s.node % nx, iz = s.node / nx;
      const size_t local = static_cast<size_t>(iz - z0) * sheet.nx + (ix - x0);
      sheet.dist[local] = s.dist;
      sheet.surfaceY[local] = s.y;
      if (haveElevated) sheet.elevated[local] = s.elevated;
    }
    sheet.wallSegs = field.wallSegs;
    sheet.edgeSegs = field.edgeSegs;
    sheets.push_back(std::move(sheet));
  }
  return sheets;
}

}  // namespace tactics
