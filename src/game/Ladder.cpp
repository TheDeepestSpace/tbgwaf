#include "game/Ladder.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <random>

#include <glm/gtc/matrix_transform.hpp>

#include "game/DebrisPhysics.h"
#include "game/Destruction.h"
#include "game/Geometry.h"
#include "game/WorldChange.h"

namespace tactics {
namespace {

// Ground/roof spots a climber stands on: clear of the wall by the nav
// mesh's agent padding (see Traversal.cpp's kInset).
constexpr float kFootOut = constants::kAgentRadius + 0.15f;
constexpr float kLandingIn = constants::kAgentRadius + 0.15f;
// A bracket's bolt: this far into the wall behind the section.
constexpr float kBoltDepth = 0.06f;
constexpr float kBracketInset = 0.3f;  // Brackets sit this far inside a section's ends.

glm::vec2 XZ(glm::vec3 p) { return {p.x, p.z}; }

// Inside standing geometry (a fractured wall piece's torn silhouette
// included). Rubble and nav-only walls are not something a ladder bolts to.
bool SolidAt(const Scene& scene, glm::vec3 p) {
  const glm::vec2 xz(p.x, p.z);
  for (const Obstacle& o : scene.obstacles) {
    if (o.dead || o.navOnly || o.kind == ObstacleKind::Rubble) continue;
    const AABB& b = o.bounds;
    if (p.y < b.min.y || p.y > b.max.y || p.x < b.min.x - 1e-3f || p.x > b.max.x + 1e-3f ||
        p.z < b.min.z - 1e-3f || p.z > b.max.z + 1e-3f) {
      continue;
    }
    const std::vector<glm::vec2> fp = ObstacleFootprint(o);
    if (!PointInConvexPolygon(xz, fp, 1e-3f)) continue;
    if (!o.profile.empty() && fp.size() >= 2) {
      const glm::vec2 ab = fp[1] - fp[0];
      const float len = glm::length(ab);
      if (len < 1e-5f) continue;
      const glm::vec2 u(glm::dot(xz - fp[0], ab / len), p.y);
      if (!PointInConvexPolygon(u, o.profile, 1e-3f)) continue;
    }
    return true;
  }
  return false;
}

// Bracket heights of a section: near both ends, on wall (not parapet).
std::vector<float> Brackets(const WallLadder& ladder, const LadderSection& s) {
  const float lo = s.y0 + kBracketInset;
  const float hi = std::min(s.y1, ladder.roofY) - kBracketInset;
  if (hi <= lo) return {0.5f * (s.y0 + std::min(s.y1, ladder.roofY))};
  return {lo, hi};
}

// The section as a rigid body on the wall: a slab across the ladder's width,
// its height, and (caged) the cage's depth.
DebrisBodyDesc SectionBody(const WallLadder& ladder, const LadderSection& s) {
  const float depth = ladder.caged ? constants::kLadderStandOff + 2.0f * constants::kLadderCageRadius
                                   : constants::kLadderStandOff + 0.08f;
  const float halfW = (ladder.caged ? constants::kLadderCageRadius : constants::kLadderHalfWidth) + 0.04f;
  const float halfH = 0.5f * (s.y1 - s.y0);
  DebrisBodyDesc body;
  body.shape.outline = {{-halfW, -halfH}, {halfW, -halfH}, {halfW, halfH}, {-halfW, halfH}};
  body.shape.thickness = depth;
  const glm::vec2 n = ladder.normal;
  const glm::vec2 along(-n.y, n.x);
  const glm::vec2 c = ladder.base + n * (0.5f * depth + 0.02f);
  glm::mat4 pose(1.0f);
  pose[0] = glm::vec4(along.x, 0.0f, along.y, 0.0f);
  pose[1] = glm::vec4(0.0f, 1.0f, 0.0f, 0.0f);
  pose[2] = glm::vec4(glm::cross(glm::vec3(along.x, 0.0f, along.y), glm::vec3(0, 1, 0)), 0.0f);
  pose[3] = glm::vec4(c.x, 0.5f * (s.y0 + s.y1), c.y, 1.0f);
  body.shape.pose = pose;
  // Let go and tip outwards: the top swings away from the wall.
  const glm::vec3 out(n.x, 0.0f, n.y);
  body.velocity = out * 0.6f;
  body.angularVelocity = glm::cross(glm::vec3(0, 1, 0), out) * 0.9f;
  return body;
}

// Seed-stable draws (the <random> distributions are not portable; see
// MapGenerator's Rng).
class Draws {
 public:
  explicit Draws(uint32_t seed) : engine_(seed) {}
  float Unit01() { return static_cast<float>(engine_() >> 8) / 16777216.0f; }

 private:
  std::mt19937 engine_;
};

constexpr uint32_t kLadderStream = 0x1add3e59u;

}  // namespace

bool FacadeOpeningSpan(const Scene& scene, const FacadeOpening& op, glm::vec2* s0, glm::vec2* s1) {
  glm::vec2 ea, eb;
  if (op.detached) {
    ea = op.edgeA;
    eb = op.edgeB;
  } else {
    // The edge indexes the building's outline when it has one (a split
    // roof slab's piece is not the whole outline), else the prism's own.
    std::vector<glm::vec2> fp;
    if (op.building >= 0 && op.building < static_cast<int>(scene.buildings.size()) &&
        scene.buildings[op.building].footprint.size() >= 3) {
      fp = scene.buildings[op.building].footprint;
    } else if (op.obstacle >= 0 && op.obstacle < static_cast<int>(scene.obstacles.size())) {
      fp = ObstacleFootprint(scene.obstacles[op.obstacle]);
    }
    if (fp.size() < 2) return false;
    ea = fp[op.wallEdge % fp.size()];
    eb = fp[(op.wallEdge + 1) % fp.size()];
  }
  const float len = glm::distance(ea, eb);
  if (len < 1e-4f) return false;
  const glm::vec2 dir = (eb - ea) / len;
  *s0 = ea + dir * op.u0;
  *s1 = ea + dir * op.u1;
  return true;
}

WallLadder MakeWallLadder(glm::vec2 base, glm::vec2 normal, float groundY, float roofY,
                          float sill, float parapetDepth, const std::vector<float>& breaks,
                          bool caged, int building) {
  WallLadder ladder;
  ladder.base = base;
  ladder.normal = glm::normalize(normal);
  ladder.groundY = groundY;
  ladder.roofY = roofY;
  ladder.sill = std::max(sill, roofY);
  ladder.railTop = ladder.sill + constants::kLadderGrabHeight;
  const glm::vec2 foot = base + ladder.normal * kFootOut;
  const glm::vec2 landing = base - ladder.normal * (parapetDepth + kLandingIn);
  ladder.foot = glm::vec3(foot.x, groundY, foot.y);
  ladder.landing = glm::vec3(landing.x, roofY, landing.y);
  ladder.caged = caged;
  ladder.building = building;
  float y = groundY;
  for (float b : breaks) {
    if (b <= y + 0.5f || b >= roofY - 0.5f) continue;
    ladder.sections.push_back({y, b});
    y = b;
  }
  ladder.sections.push_back({y, ladder.railTop});
  return ladder;
}

TraversalLink LadderClimbLink(const WallLadder& ladder) {
  return {TraversalKind::Ladder, ladder.foot, ladder.landing, ladder.sill};
}

std::vector<TraversalLink> IntactLadderLinks(const Scene& scene) {
  std::vector<TraversalLink> links;
  for (const WallLadder& ladder : scene.ladders) {
    if (ladder.Intact()) links.push_back(LadderClimbLink(ladder));
  }
  return links;
}

int LadderOfLink(const Scene& scene, const TraversalLink& link) {
  if (link.kind != TraversalKind::Ladder) return -1;
  for (size_t i = 0; i < scene.ladders.size(); ++i) {
    const TraversalLink up = LadderClimbLink(scene.ladders[i]);
    const auto near = [](glm::vec3 a, glm::vec3 b) { return glm::distance(a, b) < 0.05f; };
    if ((near(up.from, link.from) && near(up.to, link.to)) ||
        (near(up.from, link.to) && near(up.to, link.from))) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

bool LadderSectionAnchored(const Scene& scene, const WallLadder& ladder,
                           const LadderSection& section) {
  const glm::vec2 bolt = ladder.base - ladder.normal * kBoltDepth;
  for (float y : Brackets(ladder, section)) {
    if (!SolidAt(scene, glm::vec3(bolt.x, y, bolt.y))) return false;
  }
  return true;
}

int DetachLadderSections(Scene* scene, int round, float at) {
  int count = 0;
  for (WallLadder& ladder : scene->ladders) {
    for (LadderSection& section : ladder.sections) {
      if (section.detached || LadderSectionAnchored(*scene, ladder, section)) continue;
      section.detached = true;
      section.fallRound = round;
      section.fallAt = at;
      section.fallPosition.clear();
      section.fallRotation.clear();
      ++count;
      const DebrisBodyDesc body = SectionBody(ladder, section);
      const glm::vec3 centre(body.shape.pose[3]);
      const DebrisWorldDesc world =
          DescribeDebrisWorld(*scene, glm::vec2(centre.x, centre.z), 14.0f, /*figurePosts=*/false);
      const std::vector<DebrisTrack> tracks = SimulateDebris(world, {body}, 6.0f);
      if (tracks.empty() || tracks[0].keys.empty()) {
        section.fallPosition.push_back(centre);
        section.fallRotation.push_back(glm::quat(1.0f, 0.0f, 0.0f, 0.0f));
        continue;
      }
      const glm::quat start = tracks[0].keys.front().rotation;
      for (const DebrisKey& key : tracks[0].keys) {
        section.fallPosition.push_back(key.position);
        section.fallRotation.push_back(glm::normalize(key.rotation * glm::inverse(start)));
      }
    }
  }
  return count;
}

glm::mat4 LadderSectionTransform(const LadderSection& section, int round, bool executing,
                                 float elapsed) {
  if (!section.detached || section.fallPosition.empty()) return glm::mat4(1.0f);
  float t = std::numeric_limits<float>::infinity();
  if (round < section.fallRound) return glm::mat4(1.0f);
  if (round == section.fallRound && executing) t = std::max(0.0f, elapsed - section.fallAt);
  const size_t last = section.fallPosition.size() - 1;
  const float k = std::isfinite(t) ? t / kDebrisKeyDt : static_cast<float>(last);
  const size_t i = std::min(last, static_cast<size_t>(std::floor(k)));
  const size_t j = std::min(last, i + 1);
  const float s = std::clamp(k - static_cast<float>(i), 0.0f, 1.0f);
  const glm::vec3 p = glm::mix(section.fallPosition[i], section.fallPosition[j], s);
  const glm::quat q = glm::slerp(section.fallRotation[i], section.fallRotation[j], s);
  const glm::vec3 p0 = section.fallPosition.front();
  return glm::translate(glm::mat4(1.0f), p) * glm::mat4_cast(q) *
         glm::translate(glm::mat4(1.0f), -p0);
}

void PlaceWallLadders(Scene* scene, uint32_t seed, float chance) {
  if (!(chance > 0.0f)) return;
  Draws draws(seed ^ kLadderStream);
  const float limit = scene->mapRadius > 0.0f ? scene->mapRadius - 2.0f : scene->mapHalfExtent - 2.0f;
  for (size_t bi = 0; bi < scene->buildings.size(); ++bi) {
    // Three draws for every building, eligible or not, so one building's
    // rules never reshuffle another's ladder.
    const float pick = draws.Unit01();
    const float style = draws.Unit01();
    const float start = draws.Unit01();
    const Building& b = scene->buildings[bi];
    if (pick >= chance || b.simplified || b.dead || b.floorCount < 1 ||
        b.floorCount > kMaxLadderFloors || b.upperObstacle >= 0 || b.footprint.size() < 3 ||
        b.obstacle < 0 || b.obstacle >= static_cast<int>(scene->obstacles.size())) {
      continue;
    }
    const std::vector<glm::vec2>& fp = b.footprint;
    const float orient = PolygonSignedArea(fp) >= 0.0f ? 1.0f : -1.0f;
    const float roofTop = scene->obstacles[b.obstacle].bounds.max.y;

    // Storey breaks for the sections.
    std::vector<float> breaks;
    for (size_t f = 0; f + 1 < b.floors.size(); ++f) breaks.push_back(b.floors[f].y1);
    if (b.floors.empty()) {
      for (int f = 1; f < b.floorCount; ++f) {
        breaks.push_back(b.baseY + b.groundFloorHeight + static_cast<float>(f - 1) * b.floorHeight);
      }
    }

    // Rear wall first, then the sides, the frontage last.
    std::vector<int> edges;
    const int n = static_cast<int>(fp.size());
    if (b.courtyardEdge >= 0 && b.courtyardEdge < n) edges.push_back(b.courtyardEdge);
    const int offset = static_cast<int>(start * static_cast<float>(n));
    for (int k = 0; k < n; ++k) {
      const int e = (k + offset) % n;
      if (e != b.courtyardEdge && e != b.frontageEdge) edges.push_back(e);
    }
    if (b.frontageEdge >= 0 && b.frontageEdge < n && b.frontageEdge != b.courtyardEdge) {
      edges.push_back(b.frontageEdge);
    }

    bool placed = false;
    for (int e : edges) {
      if (placed) break;
      const glm::vec2 a = fp[e], c = fp[(e + 1) % n];
      const float len = glm::distance(a, c);
      constexpr float kEnd = 1.2f;  // Keep off the corners.
      if (len < 2.0f * kEnd + 0.2f) continue;
      const glm::vec2 along = (c - a) / len;
      const glm::vec2 normal = glm::vec2(along.y, -along.x) * orient;
      // Stations from the middle outwards (the drawn start picks the side).
      std::vector<float> stations;
      const float mid = 0.5f * len;
      const int steps = static_cast<int>((mid - kEnd) / 0.5f);
      stations.push_back(mid);
      for (int k = 1; k <= steps; ++k) {
        const float d = 0.5f * static_cast<float>(k);
        const bool leftFirst = std::fmod(start * 7.0f, 1.0f) < 0.5f;
        stations.push_back(leftFirst ? mid - d : mid + d);
        stations.push_back(leftFirst ? mid + d : mid - d);
      }
      for (float u : stations) {
        const glm::vec2 base = a + along * u;
        const glm::vec2 foot = base + normal * kFootOut;
        if (glm::length(foot) > limit || std::fabs(foot.x) > scene->mapHalfExtent - 2.0f ||
            std::fabs(foot.y) > scene->mapHalfExtent - 2.0f) {
          continue;
        }
        const float groundY = scene->ground.HeightAt(foot.x, foot.y);
        if (std::fabs(groundY - b.baseY) > 0.25f) continue;

        // No window or door anywhere along the run (its width and cage,
        // with a margin), on any storey.
        constexpr float kClear = constants::kLadderCageRadius + 0.5f;
        bool opening = false;
        for (const FacadeOpening& op : scene->facadeOpenings) {
          if (op.dead) continue;
          glm::vec2 s0, s1;
          if (!FacadeOpeningSpan(*scene, op, &s0, &s1)) continue;
          const float off0 = std::fabs(glm::dot(s0 - base, normal));
          const float off1 = std::fabs(glm::dot(s1 - base, normal));
          if (off0 > 0.6f || off1 > 0.6f) continue;  // Another wall.
          const float t0 = glm::dot(s0 - base, along), t1 = glm::dot(s1 - base, along);
          if (std::max(t0, t1) > -kClear && std::min(t0, t1) < kClear) {
            opening = true;
            break;
          }
        }
        if (opening) continue;

        // Roof landing and the lip over it.
        float sill = roofTop, depth = 0.0f;
        const glm::vec2 strip = base - normal * 0.12f;
        for (const MassingDetail& m : scene->massing) {
          if (m.dead || m.kind != MassingDetail::Kind::Parapet || m.building != static_cast<int>(bi) ||
              m.footprint.size() < 3 || !PointInConvexPolygon(strip, m.footprint, 1e-3f)) {
            continue;
          }
          sill = std::max(sill, m.y1);
          depth = 0.25f;
        }
        const glm::vec2 landing = base - normal * (depth + kLandingIn);
        float roofY = std::numeric_limits<float>::quiet_NaN();
        for (const WalkSurface& w : scene->walkSurfaces) {
          if (w.dead || w.stair || w.terrain || w.vertices.size() < 3 ||
              !SurfaceContainsXZ(w, landing.x, landing.y)) {
            continue;
          }
          const float h = SurfaceHeightAt(w, landing.x, landing.y);
          if (std::fabs(h - roofTop) < 0.5f && !(h <= roofY)) roofY = h;
        }
        if (std::isnan(roofY)) continue;
        sill = std::max(sill, roofY);
        // Nothing on the roof in the way of stepping down onto it.
        bool cluttered = false;
        for (const MassingDetail& m : scene->massing) {
          if (m.dead || m.kind == MassingDetail::Kind::Parapet || m.footprint.size() < 3) continue;
          if (m.y1 < roofY + 0.05f || m.y0 > roofY + constants::kUnitHeight) continue;
          if (PointInConvexPolygon(landing, ExpandConvexPolygon(m.footprint, 0.6f))) {
            cluttered = true;
            break;
          }
        }
        if (cluttered) continue;

        // Clear air for the ladder and cage, the foot and the landing.
        const float railTop = sill + constants::kLadderGrabHeight;
        bool blocked = false;
        const auto blockedAt = [&](glm::vec2 p, float y0, float y1) {
          for (const Obstacle& o : scene->obstacles) {
            if (o.dead || o.bounds.max.y <= y0 || o.bounds.min.y >= y1) continue;
            const AABB& ob = o.bounds;
            if (p.x < ob.min.x || p.x > ob.max.x || p.y < ob.min.z || p.y > ob.max.z) continue;
            if (PointInConvexPolygon(p, ObstacleFootprint(o), 0.0f)) return true;
          }
          for (const MassingDetail& m : scene->massing) {
            if (m.dead || m.kind == MassingDetail::Kind::Parapet || m.footprint.size() < 3 ||
                m.y1 <= y0 || m.y0 >= y1) {
              continue;
            }
            if (PointInConvexPolygon(p, m.footprint, 0.0f)) return true;
          }
          return false;
        };
        for (float across : {0.15f, 0.5f, 0.85f}) {
          for (float side : {-0.5f, 0.0f, 0.5f}) {
            if (blockedAt(base + normal * across + along * side, groundY + 0.05f, railTop)) {
              blocked = true;
            }
          }
        }
        for (float side : {-0.45f, 0.0f, 0.45f}) {
          blocked |= blockedAt(foot + normal * 0.3f + along * side, groundY + 0.05f,
                               groundY + constants::kUnitHeight);
          blocked |= blockedAt(landing + along * side, roofY + 0.05f, roofY + constants::kUnitHeight);
        }
        // The foot and landing need a figure's padding clear of everything
        // (the nav mesh's agent radius), as any standing spot does.
        const auto crowded = [&](glm::vec2 p, float y) {
          constexpr float m = constants::kAgentRadius;
          for (const Obstacle& o : scene->obstacles) {
            const AABB& ob = o.bounds;
            if (o.dead || ob.max.y <= y + 0.05f || ob.min.y >= y + constants::kUnitHeight ||
                p.x < ob.min.x - m || p.x > ob.max.x + m || p.y < ob.min.z - m || p.y > ob.max.z + m) {
              continue;
            }
            if (PointInConvexPolygon(p, ExpandConvexPolygon(ObstacleFootprint(o), m - 0.02f), 0.0f)) {
              return true;
            }
          }
          return false;
        };
        if (blocked || crowded(foot, groundY) || crowded(landing, roofY)) continue;
        // A stoop, platform or ramp at the foot is not ground to start from.
        for (const WalkSurface& w : scene->walkSurfaces) {
          if (w.dead || w.terrain || w.vertices.size() < 3) continue;
          for (float side : {-0.4f, 0.0f, 0.4f}) {
            const glm::vec2 p = foot + along * side;
            if (SurfaceContainsXZ(w, p.x, p.y) &&
                SurfaceHeightAt(w, p.x, p.y) < groundY + constants::kUnitHeight + 0.5f) {
              blocked = true;
            }
          }
        }
        for (const Zipline& z : scene->ziplines) {
          if (glm::distance(XZ(z.a), foot) < 2.0f || glm::distance(XZ(z.b), landing) < 2.0f) blocked = true;
        }
        for (const WallLadder& other : scene->ladders) {
          if (glm::distance(other.base, base) < 3.0f) blocked = true;
        }
        if (blocked) continue;

        WallLadder ladder = MakeWallLadder(base, normal, groundY, roofY, sill, depth, breaks,
                                           style >= 0.5f, static_cast<int>(bi));
        // Bolted to wall all the way up (no doorway or gap behind it).
        if (!std::all_of(ladder.sections.begin(), ladder.sections.end(),
                         [&](const LadderSection& s) {
                           return LadderSectionAnchored(*scene, ladder, s);
                         })) {
          continue;
        }
        scene->ladders.push_back(std::move(ladder));
        placed = true;
        break;
      }
    }
  }
}

}  // namespace tactics
