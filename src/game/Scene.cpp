#include "game/Scene.h"
#include "game/Geometry.h"
#include "game/NavMesh.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

namespace tactics {

const char* BuildingKindName(BuildingKind kind) {
  switch (kind) {
    case BuildingKind::Residential: return "residential";
    case BuildingKind::MixedUse: return "mixed-use";
    case BuildingKind::Office: return "office";
    case BuildingKind::Commercial: return "commercial";
    case BuildingKind::Civic: return "civic";
    case BuildingKind::Garage: return "garage";
  }
  return "unknown";
}
namespace {

constexpr float kPi = 3.14159265358979323846f;

Obstacle MakeObstacle(float centerX, float centerZ, float halfWidthX, float halfWidthZ,
                       float height) {
  return Obstacle{AABB{glm::vec3(centerX - halfWidthX, 0.0f, centerZ - halfWidthZ),
                        glm::vec3(centerX + halfWidthX, height, centerZ + halfWidthZ)}};
}

}  // namespace

int AddClimbRamp(Scene* scene, int obstacle, glm::vec2 rampSide, float maxRun) {
  Obstacle& box = scene->obstacles[obstacle];
  const float top = box.bounds.max.y;
  const float base = box.bounds.min.y;
  const float rise = top - base;
  if (rise <= kClimbTopLift) return -1;
  box.bounds.max.y = top - kClimbTopLift;
  const glm::vec3 lo = box.bounds.min, hi = box.bounds.max;
  // Counter-clockwise from above (positive x*z' - x'*z area), like every
  // other walk surface.
  const auto push = [&](std::vector<glm::vec3> vertices, bool connectsToGround) {
    float area = 0.0f;
    for (size_t i = 0; i < vertices.size(); ++i) {
      const glm::vec3& p = vertices[i];
      const glm::vec3& q = vertices[(i + 1) % vertices.size()];
      area += p.x * q.z - q.x * p.z;
    }
    if (area < 0.0f) std::reverse(vertices.begin(), vertices.end());
    WalkSurface surface;
    surface.vertices = std::move(vertices);
    surface.connectsToGround = connectsToGround;
    surface.climbProxy = true;
    scene->walkSurfaces.push_back(std::move(surface));
    return static_cast<int>(scene->walkSurfaces.size()) - 1;
  };
  const int topIndex = push({{lo.x, top, lo.z}, {hi.x, top, lo.z}, {hi.x, top, hi.z},
                             {lo.x, top, hi.z}},
                            /*connectsToGround=*/false);
  // The ramp hangs off the face `rampSide` points through, as wide as that
  // face, and lands `run` further out at the box's underside height.
  const glm::vec2 side = std::fabs(rampSide.x) >= std::fabs(rampSide.y)
                             ? glm::vec2(rampSide.x < 0.0f ? -1.0f : 1.0f, 0.0f)
                             : glm::vec2(0.0f, rampSide.y < 0.0f ? -1.0f : 1.0f);
  const float run = std::min(rise / kClimbRampSlope, std::max(maxRun, 0.2f));
  glm::vec3 a, b;  // The top edge along the face.
  if (side.x != 0.0f) {
    const float x = side.x > 0.0f ? hi.x : lo.x;
    a = glm::vec3(x, top, lo.z);
    b = glm::vec3(x, top, hi.z);
  } else {
    const float z = side.y > 0.0f ? hi.z : lo.z;
    a = glm::vec3(lo.x, top, z);
    b = glm::vec3(hi.x, top, z);
  }
  const glm::vec3 out(side.x * run, base - top, side.y * run);
  const int ramp = push({a, b, b + out, a + out}, /*connectsToGround=*/base < 1e-4f);
  scene->walkSurfaces[topIndex].neighbors.push_back(ramp);
  scene->walkSurfaces[ramp].neighbors.push_back(topIndex);
  return topIndex;
}

int AddClimbableBox(Scene* scene, const AABB& box, glm::vec2 rampSide) {
  Obstacle o;
  o.bounds = box;
  scene->obstacles.push_back(o);
  const int index = static_cast<int>(scene->obstacles.size()) - 1;
  AddClimbRamp(scene, index, rampSide);
  return index;
}

Obstacle TreeOccluder(const TreeDecoration& tree) {
  Obstacle solid;
  const float r = 1.4f * tree.scale;
  const float x = tree.position.x, y = tree.position.y, z = tree.position.z;
  for (int i = 0; i < 8; ++i) {
    const float a = 2.0f * kPi * static_cast<float>(i) / 8.0f;
    solid.footprint.emplace_back(x + r * std::cos(a), z + r * std::sin(a));
  }
  solid.bounds.min = {x - r, y, z - r};
  solid.bounds.max = {x + r, y + 5.0f * tree.scale, z + r};
  solid.navOnly = true;
  return solid;
}

Scene BuildDefaultScene() {
  Scene scene;

  // 30x30 field. Walls and fences are fully impassable to the navmesh and
  // block shots; the squads start at opposite ends with no clear sightline
  // between them.
  constexpr float kWallHeight = 2.5f;
  constexpr float kFenceHeight = 1.7f;
  auto wall = [&](float cx, float cz, float hx, float hz) {
    scene.obstacles.push_back(MakeObstacle(cx, cz, hx, hz, kWallHeight));
  };
  auto fence = [&](float cx, float cz, float hx, float hz) {
    scene.obstacles.push_back(MakeObstacle(cx, cz, hx, hz, kFenceHeight));
  };

  // Central building: a walled room with a door gap (x in [-1, 1]) in its
  // south wall, blocking the middle lane.
  wall(0.0f, -3.5f, 3.75f, 0.25f);   // North wall.
  wall(-3.5f, 0.0f, 0.25f, 3.25f);   // West wall.
  wall(3.5f, 0.0f, 0.25f, 3.25f);    // East wall.
  wall(-2.25f, 3.5f, 1.5f, 0.25f);   // South wall, west of the door.
  wall(2.25f, 3.5f, 1.5f, 0.25f);    // South wall, east of the door.

  // Two small solid buildings in the outer corners.
  wall(-8.0f, -11.5f, 2.0f, 1.5f);
  wall(8.0f, 11.5f, 2.0f, 1.5f);

  // Fences screening the outer lanes near each squad, plus a pair guarding
  // the approach to the central building.
  fence(-7.0f, -6.0f, 0.15f, 2.5f);
  fence(7.0f, 6.0f, 0.15f, 2.5f);
  fence(-7.0f, 6.0f, 2.4f, 0.15f);
  fence(7.0f, -6.0f, 2.4f, 0.15f);

  // A handful of standalone crates for extra path variety. Each carries a
  // walkable top and a little ramp (issue #40), so the navmesh connects
  // ground level to their tops over the ramp; the ramp side keeps clear of
  // the fences and the central building.
  auto crate = [&](float cx, float cz, glm::vec2 rampSide) {
    AddClimbableBox(&scene, MakeObstacle(cx, cz, 0.6f, 0.6f, 1.2f).bounds, rampSide);
  };
  crate(-4.0f, 6.5f, {1.0f, 0.0f});
  crate(4.0f, -6.5f, {-1.0f, 0.0f});
  crate(-3.5f, -7.5f, {1.0f, 0.0f});
  crate(3.5f, 7.5f, {0.0f, 1.0f});
  crate(0.0f, 0.0f, {0.0f, 1.0f});  // Toward the room's door.

  const float spawnX = 12.0f;
  const float rows[3] = {-6.0f, 0.0f, 6.0f};

  for (int i = 0; i < 3; ++i) {
    Unit blue;
    blue.id = i;
    blue.team = Team::Blue;
    blue.position = glm::vec3(-spawnX, 0.0f, rows[i]);
    blue.facingYaw = 0.0f;  // Faces +X, toward the Red side.
    blue.weapon = DefaultWeaponForUnit(blue.id);
    scene.units.push_back(blue);
  }
  for (int i = 0; i < 3; ++i) {
    Unit red;
    red.id = 3 + i;
    red.team = Team::Red;
    red.position = glm::vec3(spawnX, 0.0f, rows[i]);
    red.facingYaw = kPi;  // Faces -X, toward the Blue side.
    red.weapon = DefaultWeaponForUnit(red.id);
    scene.units.push_back(red);
  }

  return scene;
}

bool InsidePlayableArea(const Scene& scene, float x, float z, float margin) {
  const float half = scene.mapHalfExtent - margin;
  if (std::abs(x) > half || std::abs(z) > half) return false;
  if (scene.mapRadius <= 0.0f) return true;
  const float r = scene.mapRadius - margin;
  return r > 0.0f && x * x + z * z <= r * r;
}

bool IsFreeSpot(const Scene& scene, float x, float z) {
  if (scene.ground.HasWater() && scene.ground.Depth(x, z) > 0.0f) return false;
  if (!InsidePlayableArea(scene, x, z)) return false;
  const float m = constants::kAgentRadius;
  for (const Obstacle& o : scene.obstacles) {
    if (o.dead) continue;
    if (x > o.bounds.min.x - m && x < o.bounds.max.x + m && z > o.bounds.min.z - m &&
        z < o.bounds.max.z + m) {
      return false;
    }
  }
  // Ground beneath the low part of a ramp or deck has no headroom (the
  // navmesh blocks it, padded by the agent radius), so a figure spawned there
  // could never move. Same clearance band as NavMesh::AddLowDeckBlockers.
  constexpr float kFootSlack = 0.3f;
  const float groundY = scene.ground.HeightAt(x, z);
  for (const WalkSurface& surface : scene.walkSurfaces) {
    // The navmesh pads the blocked band by the agent radius, so probe a grid
    // over the whole padded square (slightly oversized), not just its edges.
    for (int ix = -3; ix <= 3; ++ix) {
      for (int iz = -3; iz <= 3; ++iz) {
        const float px = x + ix * m * 0.4f, pz = z + iz * m * 0.4f;
        if (!SurfaceContainsXZ(surface, px, pz)) continue;
        const float clearance = SurfaceHeightAt(surface, px, pz) - groundY;
        if (clearance > kFootSlack && clearance < constants::kMinDeckHeadroom) return false;
      }
    }
  }
  return true;
}

glm::vec2 NearestFreeSpot(const Scene& scene, glm::vec2 target) {
  constexpr float kStep = 0.5f;
  if (IsFreeSpot(scene, target.x, target.y)) return target;
  for (int ring = 1; ring * kStep <= scene.mapHalfExtent * 2.0f; ++ring) {
    float bestD = 1e30f;
    glm::vec2 best = target;
    for (int ix = -ring; ix <= ring; ++ix) {
      for (int iz = -ring; iz <= ring; ++iz) {
        if (std::max(std::abs(ix), std::abs(iz)) != ring) continue;
        const glm::vec2 p = target + glm::vec2(ix, iz) * kStep;
        const float d = ix * ix + iz * iz;
        if (d < bestD && IsFreeSpot(scene, p.x, p.y)) {
          bestD = d;
          best = p;
        }
      }
    }
    if (bestD < 1e29f) return best;
  }
  return target;
}

void SuggestSpawnHints(Scene* scene) {
  // Round maps keep the corners inside the circle (0.85 of the radius out).
  const float corner = scene->mapRadius > 0.0f
                           ? std::min(scene->mapHalfExtent, scene->mapRadius) * 0.85f * 0.70710678f
                           : scene->mapHalfExtent * 0.8f;
  scene->spawnHints.blue = glm::vec2(-corner, -corner);
  scene->spawnHints.red = glm::vec2(corner, corner);
  scene->spawnHints.flag = glm::vec2(0.0f, 0.0f);
}

void ApplySpawnHints(Scene* scene) {
  const auto& hints = scene->spawnHints;
  for (const Team team : {Team::Blue, Team::Red}) {
    const auto& hint = team == Team::Blue ? hints.blue : hints.red;
    const auto& other = team == Team::Blue ? hints.red : hints.blue;
    if (!hint) continue;
    // Squad row perpendicular to the corner's diagonal, 2 units apart.
    const glm::vec2 toCenter = glm::normalize(-*hint + glm::vec2(1e-3f));
    const glm::vec2 across(-toCenter.y, toCenter.x);
    const float yaw = other ? std::atan2(other->y - hint->y, other->x - hint->x)
                            : std::atan2(toCenter.y, toCenter.x);
    std::vector<glm::vec2> taken;
    int slot = 0;
    for (Unit& unit : scene->units) {
      if (unit.team != team) continue;
      const float offset = (slot++ % 3 - 1) * 2.0f;
      glm::vec2 want = *hint + across * offset;
      glm::vec2 p = NearestFreeSpot(*scene, want);
      // Keep figures apart when a blocked spot snaps onto a neighbour.
      for (int tries = 0; tries < 8; ++tries) {
        bool clash = false;
        for (const glm::vec2& t : taken) clash |= glm::distance(t, p) < 1.0f;
        if (!clash) break;
        want += toCenter * 1.0f;
        p = NearestFreeSpot(*scene, want);
      }
      taken.push_back(p);
      unit.position = glm::vec3(p.x, scene->ground.HeightAt(p.x, p.y), p.y);
      unit.facingYaw = yaw;
    }
  }
}

namespace {

// Sutherland-Hodgman clip of a convex polygon to the half-plane
// side * (dot(n, p) - d) >= 0.
std::vector<glm::vec2> ClipHalfPlane(const std::vector<glm::vec2>& polygon, glm::vec2 n, float d,
                                     float side) {
  std::vector<glm::vec2> out;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    const float sa = side * (glm::dot(n, a) - d), sb = side * (glm::dot(n, b) - d);
    if (sa >= 0.0f) out.push_back(a);
    if ((sa < 0.0f && sb > 0.0f) || (sa > 0.0f && sb < 0.0f)) {
      out.push_back(a + (b - a) * (sa / (sa - sb)));
    }
  }
  return out;
}

// A clipped piece worth keeping: at least three vertices and a real width.
// Clipping a polygon against a line that runs along its own edge (a ramp
// corridor's start edge lies on the step line that already bounds the
// tier) leaves a zero-width sliver of vertices on that line; an area test
// alone keeps it when it is long, and its prism would stand as a thin
// wall right across the road where the real tier is cut away.
bool UsablePiece(const std::vector<glm::vec2>& polygon) {
  if (polygon.size() < 3) return false;
  constexpr float kMinWidth = 0.05f;
  float width = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], e = polygon[(i + 1) % polygon.size()] - a;
    const float length = glm::length(e);
    if (length < 1e-6f) continue;
    float farthest = 0.0f;
    for (const glm::vec2& p : polygon) {
      farthest = std::max(farthest, std::fabs(e.x * (p.y - a.y) - e.y * (p.x - a.x)) / length);
    }
    width = std::min(width, farthest);
  }
  return width >= kMinWidth;
}

}  // namespace

std::vector<glm::vec2> TerrainWallPolyline(const TerrainWall& wall) {
  if (wall.points.size() >= 2) return wall.points;
  constexpr float kFar = 1.0e4f;
  return {wall.lineOrigin - wall.dir * kFar, wall.lineOrigin + wall.dir * kFar};
}

float LevelEdgeOffset(const std::vector<glm::vec2>& points, glm::vec2 dir, glm::vec2 up,
                      glm::vec2 p) {
  if (points.size() < 2) return glm::dot(up, p - (points.empty() ? glm::vec2(0.0f) : points[0]));
  const float u = glm::dot(dir, p);
  // Last vertex at or before u (the first segment's ray covers anything
  // before the first vertex, the last one's anything past the end).
  size_t lo = 0, hi = points.size() - 1;
  while (hi - lo > 1) {
    const size_t mid = (lo + hi) / 2;
    if (glm::dot(dir, points[mid]) <= u) lo = mid;
    else hi = mid;
  }
  const glm::vec2 a = points[lo], b = points[hi];
  const float ua = glm::dot(dir, a), ub = glm::dot(dir, b);
  const float t = ub - ua > 1e-6f ? (u - ua) / (ub - ua) : 0.0f;
  return glm::dot(up, p - (a + (b - a) * t));
}

float TerrainWallOffset(const TerrainWall& wall, glm::vec2 p) {
  if (wall.points.size() >= 2) return LevelEdgeOffset(wall.points, wall.dir, wall.raisedNormal, p);
  return glm::dot(wall.raisedNormal, p - wall.lineOrigin);
}

std::vector<std::vector<glm::vec2>> ClipToLevelEdgeSide(const std::vector<glm::vec2>& polygon,
                                                        const std::vector<glm::vec2>& points,
                                                        glm::vec2 dir, glm::vec2 up) {
  std::vector<std::vector<glm::vec2>> out;
  if (polygon.size() < 3 || points.size() < 2) return out;
  const size_t n = points.size();
  // Slope of each segment along `up` per unit along `dir`.
  std::vector<float> slope(n - 1);
  for (size_t k = 0; k + 1 < n; ++k) {
    const glm::vec2 e = points[k + 1] - points[k];
    slope[k] = glm::dot(up, e) / std::max(1e-6f, glm::dot(dir, e));
  }
  // The side is convex wherever the edge bends toward it; split at every
  // vertex where it bends away (a reflex corner of the region).
  std::vector<size_t> splits;
  for (size_t k = 1; k + 1 < n; ++k) {
    if (slope[k] < slope[k - 1] - 1e-6f) splits.push_back(k);
  }
  // Pieces between consecutive splits: clipped to their stretch along
  // `dir`, then to the `up` side of each segment line in it.
  size_t first = 0;
  for (size_t i = 0; i <= splits.size(); ++i) {
    const size_t last = i < splits.size() ? splits[i] : n - 1;  // Vertex range [first, last].
    std::vector<glm::vec2> piece = polygon;
    if (first > 0) piece = ClipHalfPlane(piece, dir, glm::dot(dir, points[first]), 1.0f);
    if (last < n - 1 && piece.size() >= 3) {
      piece = ClipHalfPlane(piece, dir, glm::dot(dir, points[last]), -1.0f);
    }
    for (size_t k = first; k < last && piece.size() >= 3; ++k) {
      const glm::vec2 normal = up - dir * slope[k];
      piece = ClipHalfPlane(piece, normal, glm::dot(normal, points[k]), 1.0f);
    }
    if (UsablePiece(piece)) out.push_back(std::move(piece));
    first = last;
  }
  return out;
}

std::vector<TerrainTier> TerrainTiers(const std::vector<TerrainWall>& walls,
                                      const std::vector<std::vector<glm::vec2>>& cutouts,
                                      const std::vector<glm::vec2>& square) {
  // Split by each step line, then cut by each ramp corridor (kept as the
  // convex pieces outside it).
  std::vector<std::vector<glm::vec2>> tiers = {square};
  for (const TerrainWall& wall : walls) {
    const std::vector<glm::vec2> line = TerrainWallPolyline(wall);
    std::vector<std::vector<glm::vec2>> split;
    for (const auto& polygon : tiers) {
      for (const glm::vec2 up : {-wall.raisedNormal, wall.raisedNormal}) {
        for (auto& piece : ClipToLevelEdgeSide(polygon, line, wall.dir, up)) {
          split.push_back(std::move(piece));
        }
      }
    }
    tiers = std::move(split);
  }
  for (const auto& cutout : cutouts) {
    if (cutout.size() < 3) continue;
    float signedArea = 0.0f;
    for (size_t i = 0; i < cutout.size(); ++i) {
      const glm::vec2 a = cutout[i], b = cutout[(i + 1) % cutout.size()];
      signedArea += a.x * b.y - b.x * a.y;
    }
    std::vector<std::vector<glm::vec2>> outside;
    for (const auto& polygon : tiers) {
      std::vector<glm::vec2> inside = polygon;
      for (size_t i = 0; i < cutout.size() && inside.size() >= 3; ++i) {
        const glm::vec2 a = cutout[i], b = cutout[(i + 1) % cutout.size()];
        const glm::vec2 edge = b - a;
        glm::vec2 inward(-edge.y, edge.x);
        if (signedArea < 0.0f) inward = -inward;
        const float d = glm::dot(inward, a);
        auto piece = ClipHalfPlane(inside, inward, d, -1.0f);
        if (UsablePiece(piece)) outside.push_back(std::move(piece));
        inside = ClipHalfPlane(inside, inward, d, 1.0f);
      }
    }
    tiers = std::move(outside);
  }
  std::vector<TerrainTier> out;
  out.reserve(tiers.size());
  for (auto& polygon : tiers) {
    glm::vec2 center(0.0f);
    for (glm::vec2 p : polygon) center += p;
    center /= static_cast<float>(polygon.size());
    float height = 0.0f;
    for (const TerrainWall& wall : walls) {
      if (TerrainWallOffset(wall, center) >= 0.0f) height += wall.rise;
    }
    out.push_back({std::move(polygon), height});
  }
  return out;
}

std::vector<Obstacle> SightObstacles(const Scene& scene) {
  std::vector<Obstacle> out = scene.obstacles;
  out.reserve(out.size() + scene.massing.size());
  for (const MassingDetail& d : scene.massing) {
    if (d.footprint.size() < 3 || d.y1 <= d.y0) continue;
    Obstacle prism;
    prism.footprint = d.footprint;
    prism.bounds.min.y = d.y0;
    prism.bounds.max.y = d.y1;
    constexpr float kInf = std::numeric_limits<float>::infinity();
    prism.bounds.min.x = prism.bounds.min.z = kInf;
    prism.bounds.max.x = prism.bounds.max.z = -kInf;
    for (const glm::vec2& p : d.footprint) {
      prism.bounds.min.x = std::min(prism.bounds.min.x, p.x);
      prism.bounds.max.x = std::max(prism.bounds.max.x, p.x);
      prism.bounds.min.z = std::min(prism.bounds.min.z, p.y);
      prism.bounds.max.z = std::max(prism.bounds.max.z, p.y);
    }
    prism.building = d.building;
    // Deck rails and roof parapets (the wraparound a figure on a walkable
    // roof leans on) are elbow rests; ClassifyAttackPosition still checks
    // the height against the feet.
    prism.leanable =
        d.kind == MassingDetail::Kind::DeckRail || d.kind == MassingDetail::Kind::Parapet;
    out.push_back(std::move(prism));
  }
  return out;
}

bool OnStairSurface(const Scene& scene, const glm::vec3& position) {
  for (const WalkSurface& surface : scene.walkSurfaces) {
    if (!surface.stair || surface.dead || surface.vertices.size() < 3) continue;
    // Cheap broad phase: a flight is small, so reject on its bounds first.
    glm::vec3 lo = surface.vertices[0], hi = surface.vertices[0];
    for (const glm::vec3& v : surface.vertices) {
      lo = glm::min(lo, v);
      hi = glm::max(hi, v);
    }
    if (position.x < lo.x - 0.05f || position.x > hi.x + 0.05f || position.z < lo.z - 0.05f ||
        position.z > hi.z + 0.05f || position.y < lo.y - 0.5f || position.y > hi.y + 0.5f) {
      continue;
    }
    if (!SurfaceContainsXZ(surface, position.x, position.z)) continue;
    if (std::fabs(SurfaceHeightAt(surface, position.x, position.z) - position.y) <= 0.4f) {
      return true;
    }
  }
  return false;
}

std::vector<char> BuildingsContainingPoints(const Scene& scene,
                                            const std::vector<glm::vec3>& points) {
  std::vector<char> inside(scene.buildings.size(), 0);
  for (size_t b = 0; b < scene.buildings.size(); ++b) {
    const Building& building = scene.buildings[b];
    if (!building.enterable || building.obstacle < 0 ||
        building.obstacle >= static_cast<int>(scene.obstacles.size())) {
      continue;
    }
    const Obstacle& roof = scene.obstacles[building.obstacle];
    // A roof-access building's `obstacle` is one piece of its split slab
    // (issue #160); the full outline lives in Building::footprint.
    const std::vector<glm::vec2>& outline =
        building.footprint.size() >= 3 ? building.footprint : roof.footprint;
    if (outline.size() < 3) continue;
    glm::vec2 lo(outline[0]), hi(outline[0]);
    for (const glm::vec2& v : outline) {
      lo = glm::min(lo, v);
      hi = glm::max(hi, v);
    }
    const float floorY = building.baseY - 0.5f;
    const float ceilingY = roof.bounds.min.y;
    for (const glm::vec3& p : points) {
      if (p.y < floorY || p.y >= ceilingY) continue;
      if (p.x < lo.x || p.x > hi.x || p.z < lo.y || p.z > hi.y) continue;
      if (PointInConvexPolygon(glm::vec2(p.x, p.z), outline)) {
        inside[b] = 1;
        break;
      }
    }
  }
  return inside;
}

float RoofSlabTop(const Scene& scene, const Building& building) {
  if (building.obstacle < 0 || building.obstacle >= static_cast<int>(scene.obstacles.size())) {
    return -std::numeric_limits<float>::infinity();
  }
  return scene.obstacles[building.obstacle].bounds.max.y;
}

int BuildingRoofUnder(const Scene& scene, const glm::vec3& point) {
  // Roof walk pieces float a few cm over the slab; the band above covers a
  // figure's feet, its probes and the frontier nodes on the roof.
  constexpr float kBelow = 0.1f, kAbove = 2.5f;
  for (size_t b = 0; b < scene.buildings.size(); ++b) {
    const Building& building = scene.buildings[b];
    if (building.roofSurfaces.empty() || building.footprint.size() < 3) continue;
    const float top = RoofSlabTop(scene, building);
    if (point.y < top - kBelow || point.y > top + kAbove) continue;
    if (PointInConvexPolygon(glm::vec2(point.x, point.z), building.footprint)) {
      return static_cast<int>(b);
    }
  }
  return -1;
}

void FillLevelEdgeDistances(const Scene& scene, ReachField* field) {
  if (!field || field->nx <= 0 || field->nz <= 0 || field->step <= 0.0f ||
      field->dist.size() != static_cast<size_t>(field->nx) * field->nz) {
    return;
  }
  // Only nodes this close to an edge line get a distance; farther nodes stay
  // at infinity (matches ReachField::wallDist's range).
  constexpr float kRange = 2.0f;
  // A candidate edge span is a real level edge only when the walkable
  // heights on its two sides differ by at least this much. Keeps sidewalk
  // curbs, tier-split seams and at-grade transitions out.
  constexpr float kMinDrop = 0.45f;
  // Candidate edges are tested (and kept or dropped) per span of about this
  // length, so a stair flank or ramp mouth keeps only its cliff-like part.
  constexpr float kSpanLength = 1.0f;
  const float wx0 = field->minX - kRange;
  const float wz0 = field->minZ - kRange;
  const float wx1 = field->minX + (field->nx - 1) * field->step + kRange;
  const float wz1 = field->minZ + (field->nz - 1) * field->step + kRange;
  const auto inWindow = [&](glm::vec2 a, glm::vec2 b) {
    return std::max(a.x, b.x) >= wx0 && std::min(a.x, b.x) <= wx1 &&
           std::max(a.y, b.y) >= wz0 && std::min(a.y, b.y) <= wz1;
  };

  // Walk surfaces near the window, each with its supporting plane, for the
  // "is the far side still walkable at this height" test below.
  struct SurfacePlane {
    const WalkSurface* surface;
    std::vector<glm::vec2> footprint;
    glm::vec3 point{0.0f};
    glm::vec3 normal{0.0f, 1.0f, 0.0f};
  };
  std::vector<SurfacePlane> nearby;
  for (const WalkSurface& s : scene.walkSurfaces) {
    if (s.vertices.size() < 3) continue;
    glm::vec2 lo(s.vertices[0].x, s.vertices[0].z), hi = lo;
    std::vector<glm::vec2> footprint;
    footprint.reserve(s.vertices.size());
    for (const glm::vec3& v : s.vertices) {
      footprint.emplace_back(v.x, v.z);
      lo = glm::min(lo, footprint.back());
      hi = glm::max(hi, footprint.back());
    }
    if (!inWindow(lo, hi)) continue;
    SurfacePlane plane;
    plane.surface = &s;
    plane.point = s.vertices[0];
    for (size_t i = 2; i < s.vertices.size(); ++i) {
      const glm::vec3 n = glm::cross(s.vertices[1] - s.vertices[0],
                                     s.vertices[i] - s.vertices[0]);
      if (std::fabs(n.y) > 1e-6f) {
        plane.normal = n;
        break;
      }
    }
    plane.footprint = std::move(footprint);
    nearby.push_back(std::move(plane));
  }
  // Walkable height at `p` on or beside a level edge: the highest candidate
  // among the terrain and every walk surface whose footprint covers `p`,
  // preferring the one nearest `yHint` (a deck below a reference roof must
  // not read as the roof's own level continuing).
  const auto walkableYNear = [&](glm::vec2 p, float yHint) {
    float best = scene.ground.HeightAt(p.x, p.y);
    for (const SurfacePlane& plane : nearby) {
      if (!PointInConvexPolygon(p, plane.footprint)) continue;
      const glm::vec3& n = plane.normal;
      const float y = plane.point.y -
                      ((p.x - plane.point.x) * n.x + (p.y - plane.point.z) * n.z) / n.y;
      if (std::fabs(y - yHint) < std::fabs(best - yHint)) best = y;
    }
    return best;
  };

  struct Seg {
    glm::vec2 a, b;
    // Height band the span's two sides cover, so a node only measures spans
    // of its own storey: a roof outline six units up must not bend the
    // ground boundary below it, but a cliff span serves both its top and
    // its base.
    float yMin = 0.0f, yMax = 0.0f;
  };
  std::vector<Seg> segments;
  // Keeps the sub-spans of a -> b that behave like a cliff: the walkable
  // height a probe away on one side differs from the edge's own height by
  // more than kMinDrop.
  const auto pushCliffSpans = [&](glm::vec2 a, glm::vec2 b, float ya, float yb) {
    if (!inWindow(a, b)) return;
    const glm::vec2 d = b - a;
    const float length = glm::length(d);
    if (length < 1e-4f) return;
    const glm::vec2 n = glm::vec2(-d.y, d.x) / length;
    constexpr float kProbe = 0.4f;
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / kSpanLength)));
    int runStart = -1;
    float runYMin = 0.0f, runYMax = 0.0f;
    for (int k = 0; k <= pieces; ++k) {
      bool cliff = false;
      float yLo = 0.0f, yHi = 0.0f;
      if (k < pieces) {
        const float t = (k + 0.5f) / pieces;
        const glm::vec2 m = a + d * t;
        const float yEdge = ya + (yb - ya) * t;
        const float yLeft = walkableYNear(m + n * kProbe, yEdge);
        const float yRight = walkableYNear(m - n * kProbe, yEdge);
        cliff = std::fabs(yLeft - yEdge) > kMinDrop || std::fabs(yRight - yEdge) > kMinDrop;
        yLo = std::min({yEdge, yLeft, yRight});
        yHi = std::max({yEdge, yLeft, yRight});
      }
      if (cliff) {
        if (runStart < 0) {
          runStart = k;
          runYMin = yLo;
          runYMax = yHi;
        } else {
          runYMin = std::min(runYMin, yLo);
          runYMax = std::max(runYMax, yHi);
        }
      } else if (runStart >= 0) {
        segments.push_back({a + d * (static_cast<float>(runStart) / pieces),
                            a + d * (static_cast<float>(k) / pieces), runYMin, runYMax});
        runStart = -1;
      }
    }
  };

  // Terrain tier cliff lines: the same polygons the renderer extrudes, so
  // the drawn boundary and the drawn cliff faces agree. Edges whose two
  // sides are level (tier-split seams, the map border, at-grade ramp
  // corridors) are dropped by the height test.
  if (!scene.terrainWalls.empty() && !scene.ground.Empty()) {
    const float half = scene.mapHalfExtent;
    const std::vector<glm::vec2> square = {
        {-half, -half}, {half, -half}, {half, half}, {-half, half}};
    for (const TerrainTier& tier : TerrainTiers(scene.terrainWalls, scene.terrainCutouts, square)) {
      for (size_t i = 0; i < tier.polygon.size(); ++i) {
        const glm::vec2 a = tier.polygon[i];
        const glm::vec2 b = tier.polygon[(i + 1) % tier.polygon.size()];
        pushCliffSpans(a, b, tier.height, tier.height);
      }
    }
    // Stair flanks and landing rims (their grades live in the heightfield;
    // the foot and the mouth onto the level are at grade and drop out).
    for (const TerrainStair& stair : scene.terrainStairs) {
      for (const std::vector<glm::vec3>* quad : {&stair.flight, &stair.landing}) {
        for (size_t i = 0; i < quad->size(); ++i) {
          const glm::vec3& a = (*quad)[i];
          const glm::vec3& b = (*quad)[(i + 1) % quad->size()];
          pushCliffSpans({a.x, a.z}, {b.x, b.z}, a.y, b.y);
        }
      }
    }
  }
  // Walk-surface outlines (decks, roofs, ramps, crate tops). Shared joints
  // between chained patches and ground-level ramp feet are level on both
  // sides, so only true dropoffs survive.
  for (const SurfacePlane& plane : nearby) {
    const std::vector<glm::vec3>& vertices = plane.surface->vertices;
    for (size_t i = 0; i < vertices.size(); ++i) {
      const glm::vec3& a = vertices[i];
      const glm::vec3& b = vertices[(i + 1) % vertices.size()];
      pushCliffSpans({a.x, a.z}, {b.x, b.z}, a.y, b.y);
    }
  }
  if (segments.empty()) return;
  field->edgeSegs.clear();
  for (const Seg& s : segments) {
    BoundarySeg seg;
    seg.a = s.a;
    seg.b = s.b;
    seg.inset = 0.06f;  // gfx::kLevelEdgeInset.
    seg.yMin = s.yMin;
    seg.yMax = s.yMax;
    seg.ground = false;
    field->edgeSegs.push_back(seg);
  }

  const float inf = std::numeric_limits<float>::infinity();
  field->edgeDist.assign(field->dist.size(), inf);
  for (const Seg& s : segments) {
    const glm::vec2 lo = glm::min(s.a, s.b), hi = glm::max(s.a, s.b);
    const auto clampNode = [&](float v, float minV, int n) {
      return std::clamp(static_cast<int>(std::floor((v - minV) / field->step)), 0, n - 1);
    };
    const int ix0 = clampNode(lo.x - kRange, field->minX, field->nx);
    const int ix1 = clampNode(hi.x + kRange + field->step, field->minX, field->nx);
    const int iz0 = clampNode(lo.y - kRange, field->minZ, field->nz);
    const int iz1 = clampNode(hi.y + kRange + field->step, field->minZ, field->nz);
    const glm::vec2 ab = s.b - s.a;
    const float abLen2 = std::max(glm::dot(ab, ab), 1e-12f);
    const bool haveY = field->surfaceY.size() == field->dist.size();
    constexpr float kStoreyTolerance = 1.0f;
    for (int iz = iz0; iz <= iz1; ++iz) {
      for (int ix = ix0; ix <= ix1; ++ix) {
        const size_t i = static_cast<size_t>(iz) * field->nx + ix;
        if (haveY && (field->surfaceY[i] < s.yMin - kStoreyTolerance ||
                      field->surfaceY[i] > s.yMax + kStoreyTolerance)) {
          continue;
        }
        const glm::vec2 p(field->minX + ix * field->step, field->minZ + iz * field->step);
        const float t = std::clamp(glm::dot(p - s.a, ab) / abLen2, 0.0f, 1.0f);
        const float d = glm::length(p - s.a - ab * t);
        float& best = field->edgeDist[i];
        best = std::min(best, d);
      }
    }
  }
}

}  // namespace tactics
