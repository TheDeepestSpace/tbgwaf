#include "game/Collapse.h"

#include <algorithm>
#include <cmath>
#include <random>

#include <glm/gtc/matrix_transform.hpp>

#include "game/DebrisPhysics.h"
#include "game/Geometry.h"
#include "game/Support.h"

namespace tactics {
namespace {

// Collapse tuning (issue #351). The caps bound the whole chain per
// detonation: how deep a cascade may run, how many impact cuts a wave may
// spark, how many chunks a cluster may shed and how long each rigid-body
// settle may simulate.
constexpr int kMaxCascadeDepth = 2;       // blast -> collapse -> impacts -> collapse.
constexpr int kMaxCollapseWaves = 4;      // Solve/collapse rounds per detonation.
constexpr size_t kMaxImpactCuts = 3;      // Secondary cuts sparked per wave.
// Bodies per cluster. Everything that breaks off is shattered into cells
// about kCollapseCell across; the cell size grows until the cluster fits
// the cap, and past that the smallest chunks are dropped (slivers only).
constexpr size_t kMaxCollapseChunks = 160;
constexpr float kCollapseCell = 1.1f;
constexpr float kCollapseSimSeconds = 12.0f;
constexpr size_t kMaxCollapseKeys = static_cast<size_t>(kCollapseSimSeconds * 20.0f) + 2;
constexpr float kDropSpeed = 0.3f;        // Initial sag, m/s: clusters drop, not fly.
constexpr float kToppleNudge = 0.35f;     // rad/s about the hinge edge.
constexpr float kSolidChunkArea = 0.1f;   // Same rubble threshold as PlanExplosion.
constexpr float kSurfaceThickness = 0.45f;
constexpr float kMaxWallThickness = 0.7f; // Same upright cut as Destruction/Support.
constexpr float kMinChunkArea = 0.02f;
// A chunk slower than this dents nothing; score = volume * speed^2 must
// also clear kMinImpactScore for a hit to cut the building it struck.
constexpr float kImpactSpeed = 5.0f;
constexpr float kMinImpactScore = 25.0f;
constexpr float kImpactRadius = 1.8f;     // Secondary cut radius at a hard hit.
constexpr float kImpactImpulse = 0.6f;
// Rubble: the largest settled chunks stay cover prisms; the rest of the
// pile inside the fallen building becomes a low walkable mound.
constexpr size_t kMaxCoverRubble = 5;
constexpr float kMoundOuter = 0.18f;      // Ground rise of the mound's skirt...
constexpr float kMoundInner = 0.22f;      // ...plus this much over its core.
constexpr size_t kMaxWokenLitter = 160;   // Litter chunks a collapse picks up at most.
// A chunk within this of landing counts as landed (one pose sample).
constexpr float kAirborneSlack = 0.05f;
// Chunks that lose their landing spot while still in flight are carried on
// in groups landing within this of each other.
constexpr float kCarryBucket = 0.25f;
constexpr float kFrameBar = 0.08f;        // Window-frame bar width / depth (as the blast's).
constexpr size_t kMaxFrameBars = 240;     // Bars one wave's orphaned frames shed at most.

using Poly = std::vector<glm::vec2>;

// Same hand-drawn mt19937 draws as MapGenerator / Destruction: fully
// specified by the standard, so a seed collapses identically everywhere.
class Rng {
 public:
  explicit Rng(uint32_t seed) : engine_(seed) {}
  int Int(int lo, int hi) {
    return lo + static_cast<int>(engine_() % static_cast<uint32_t>(hi - lo + 1));
  }
  float Unit01() { return static_cast<float>(engine_() >> 8) / 16777216.0f; }
  float Float(float lo, float hi) { return lo + (hi - lo) * Unit01(); }

 private:
  std::mt19937 engine_;
};

uint32_t Mix(uint32_t h, uint32_t v) {
  h ^= v;
  h *= 16777619u;  // FNV-1a prime.
  return h;
}

glm::vec2 Perp(glm::vec2 v) { return {-v.y, v.x}; }

// Distance from `point` to the prism (footprint x [min.y, max.y]), and the
// closest point of the prism (where an impacting chunk actually strikes).
float PointPrismDistance(const glm::vec3& point, const Obstacle& o,
                         glm::vec3* closest = nullptr) {
  const Poly f = ObstacleFootprint(o);
  const glm::vec2 p(point.x, point.z);
  glm::vec2 near = p;
  float dxz = 0.0f;
  if (!PointInConvexPolygon(p, f)) {
    float best = 1e30f;
    for (size_t i = 0; i < f.size(); ++i) {
      const glm::vec2 a = f[i], b = f[(i + 1) % f.size()];
      const glm::vec2 ab = b - a;
      const float len2 = glm::dot(ab, ab);
      const float t = len2 > 1e-9f ? std::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
      const glm::vec2 q = a + ab * t;
      const float dist = glm::distance(p, q);
      if (dist < best) {
        best = dist;
        near = q;
      }
    }
    dxz = best;
  }
  const float y = std::clamp(point.y, o.bounds.min.y, o.bounds.max.y);
  if (closest) *closest = glm::vec3(near.x, y, near.y);
  const float dy = point.y - y;
  return std::sqrt(dxz * dxz + dy * dy);
}

// Upright wall-thickness frame (the same cut Destruction and Support use):
// footprint edge 0 (profiled) or the long face, with its lateral axis.
struct WallFrame {
  glm::vec2 a{0.0f}, d{1.0f, 0.0f};
  float len = 0.0f, thickness = 0.0f;
};

bool WallFrameOf(const Obstacle& o, WallFrame* out) {
  const Poly f = ObstacleFootprint(o);
  if (f.size() != 4) return false;
  const bool profiled = o.profile.size() >= 3;
  const size_t e =
      profiled || glm::distance(f[0], f[1]) >= glm::distance(f[1], f[2]) ? 0 : 1;
  out->a = f[e];
  out->len = glm::distance(f[e], f[(e + 1) % 4]);
  out->thickness = glm::length(f[(e + 3) % 4] - f[e]);
  if (out->len < 0.02f || out->thickness < 1e-3f || out->thickness > kMaxWallThickness) {
    return false;
  }
  // A sharp corner's fill is not a rectangle: it fractures as a solid, or
  // cutting it as a wall would push it back out past the neighbouring face.
  if (o.kind == ObstacleKind::Wall && !profiled &&
      glm::distance(f[(e + 2) % 4] - f[(e + 1) % 4], f[(e + 3) % 4] - f[e]) > 0.01f) {
    return false;
  }
  if (o.bounds.max.y - o.bounds.min.y < 0.05f) return false;
  out->d = (f[(e + 1) % 4] - f[e]) / out->len;
  return true;
}

// A box chunk: `footprint` (counter-clockwise XZ) through heights y0..y1.
Obstacle BoxChunk(Poly footprint, float y0, float y1) {
  Obstacle piece;
  piece.kind = ObstacleKind::Rubble;
  piece.building = -1;
  if (PolygonSignedArea(footprint) < 0.0f) std::reverse(footprint.begin(), footprint.end());
  piece.footprint = std::move(footprint);
  piece.bounds.min = glm::vec3(1e30f, y0, 1e30f);
  piece.bounds.max = glm::vec3(-1e30f, y1, -1e30f);
  for (const glm::vec2& v : piece.footprint) {
    piece.bounds.min.x = std::min(piece.bounds.min.x, v.x);
    piece.bounds.max.x = std::max(piece.bounds.max.x, v.x);
    piece.bounds.min.z = std::min(piece.bounds.min.z, v.y);
    piece.bounds.max.z = std::max(piece.bounds.max.z, v.y);
  }
  return piece;
}

// A chunk cut in a wall's plane: silhouette `shape` in (u, y), u running
// along `d` from `a`, extruded through `tv` (the wall's thickness).
Obstacle WallPlaneChunk(glm::vec2 a, glm::vec2 d, glm::vec2 tv, const Poly& shape) {
  glm::vec2 lo = shape.front(), hi = shape.front();
  for (const glm::vec2& p : shape) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  const glm::vec2 s0 = a + d * lo.x, s1 = a + d * hi.x;
  Obstacle piece = BoxChunk({s0, s1, s1 + tv, s0 + tv}, lo.y, hi.y);
  // Footprint edge 0 is the profile's u axis, whatever BoxChunk made of the
  // winding.
  piece.footprint = {s0, s1, s1 + tv, s0 + tv};
  for (const glm::vec2& p : shape) piece.profile.emplace_back(p.x - lo.x, p.y);
  return piece;
}

// A settled-looking chunk that is in fact still in flight when the collapse
// takes away the spot it was going to land on: it cannot be picked up yet
// (that would snap it out of the air to its landing spot). It is carried on
// from `at` -- seconds after the detonation, the moment it lands -- instead.
struct Deferred {
  bool litter = false;
  int index = -1;   // Scene::litter / Scene::obstacles.
  float at = 0.0f;
};

struct Impact {
  glm::vec3 position{0.0f};
  float time = 0.0f;   // Seconds after the detonation.
  float score = 0.0f;  // volume * speed^2.
  int building = -1;   // The building the chunk struck.
};

// Scans a chunk's pose track for the first hard deceleration near another
// building's standing prism and registers it as an impact.
void GatherImpacts(const Scene& scene, int sourceBuilding, const Obstacle& piece,
                   const DebrisTrack& track, float delay, std::vector<Impact>* out) {
  DebrisShape shape;
  if (!DebrisPieceShape(piece, &shape)) return;
  const float volume =
      std::max(1e-4f, PolygonArea(shape.outline) * std::max(shape.thickness, 1e-3f));
  float radius = 0.5f * shape.thickness;
  for (const glm::vec2& p : shape.outline) radius = std::max(radius, glm::length(p));
  const std::vector<DebrisKey>& keys = track.keys;
  for (size_t k = 0; k + 1 < keys.size(); ++k) {
    const float speed = glm::distance(keys[k + 1].position, keys[k].position) / kDebrisKeyDt;
    if (speed < kImpactSpeed) continue;
    const bool last = k + 2 >= keys.size();
    const float next =
        last ? 0.0f : glm::distance(keys[k + 2].position, keys[k + 1].position) / kDebrisKeyDt;
    if (!last && next > 0.65f * speed) continue;  // Still flying, not a hit.
    const float score = volume * speed * speed;
    if (score < kMinImpactScore) continue;
    const glm::vec3 at = keys[k + 1].position;
    for (size_t i = 0; i < scene.obstacles.size(); ++i) {
      const Obstacle& o = scene.obstacles[i];
      if (o.dead || o.navOnly || o.building < 0 || o.building == sourceBuilding ||
          o.kind == ObstacleKind::Rubble) {
        continue;
      }
      // Past the playable circle a building is solid scenery (issue #398):
      // a chunk bounces off it but never cuts it.
      if (o.building < static_cast<int>(scene.buildings.size()) &&
          scene.buildings[o.building].simplified) {
        continue;
      }
      if (at.x < o.bounds.min.x - radius - 0.4f || at.x > o.bounds.max.x + radius + 0.4f ||
          at.z < o.bounds.min.z - radius - 0.4f || at.z > o.bounds.max.z + radius + 0.4f ||
          at.y < o.bounds.min.y - radius - 0.4f || at.y > o.bounds.max.y + radius + 0.4f) {
        continue;
      }
      glm::vec3 struck(0.0f);
      if (PointPrismDistance(at, o, &struck) > radius + 0.4f) continue;
      Impact hit;
      hit.position = struck;  // The cut lands on the wall, not at the chunk's core.
      hit.time = delay + static_cast<float>(k + 1) * kDebrisKeyDt;
      hit.score = score;
      hit.building = o.building;
      out->push_back(hit);
      return;  // One hit per chunk: the first.
    }
  }
}

// Convex hull of a building's live prism footprints.
Poly BuildingHull(const Scene& scene, int building) {
  std::vector<glm::vec2> points;
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const Obstacle& o = scene.obstacles[i];
    const bool owned =
        o.building == building ||
        (building >= 0 && building < static_cast<int>(scene.buildings.size()) &&
         scene.buildings[building].obstacle == static_cast<int>(i));
    if (!owned || o.dead || o.navOnly || o.kind == ObstacleKind::Rubble) continue;
    for (const glm::vec2& p : ObstacleFootprint(o)) points.push_back(p);
  }
  return ConvexHull2D(std::move(points));
}

float BuildingTop(const Scene& scene, int building) {
  float top = -1e30f;
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const Obstacle& o = scene.obstacles[i];
    const bool owned =
        o.building == building ||
        (building >= 0 && building < static_cast<int>(scene.buildings.size()) &&
         scene.buildings[building].obstacle == static_cast<int>(i));
    if (!owned || o.dead || o.navOnly || o.kind == ObstacleKind::Rubble) continue;
    top = std::max(top, o.bounds.max.y);
  }
  return top;
}

// Brings one unsupported cluster down against `scratch`, appending its
// changes (all stamped with the relative `delay`) and any chunk impacts on
// other buildings. The rubble mound rises when the pile settles, later than
// anything else the plan stamps at `delay`: it goes to `mounds` (planned, not
// yet applied), which PlanDestruction appends once every wave is planned so
// the log stays in time order. Mirrors PlanExplosion's rule: an element whose removal
// does not apply keeps standing and sheds no chunk. `blast` (nullable) is
// the detonation that sparked this collapse: chunks inside its radius are
// thrown like blast debris, not just dropped.
void CollapseCluster(Scene* scratch, const SupportCluster& cluster, uint32_t seed, float delay,
                     bool wantImpacts, const BombSpec& bomb, const BombSpec* blast,
                     std::vector<WorldChange>* plan, std::vector<Impact>* impacts,
                     std::vector<WorldChange>* mounds, std::vector<Deferred>* deferred) {
  const auto planChange = [&](WorldChange change) {
    change.at = delay;
    if (!ApplyPlannedChange(scratch, change, bomb, delay)) return false;
    plan->push_back(std::move(change));
    return true;
  };

  // Captured before the removals clear them.
  const Poly hull = BuildingHull(*scratch, cluster.building);
  struct Member {
    Obstacle obstacle;
    bool removed = false;
  };
  std::vector<Member> prisms;
  for (const int index : cluster.obstacles) {
    if (index < 0 || index >= static_cast<int>(scratch->obstacles.size())) continue;
    prisms.push_back({scratch->obstacles[index], false});
  }
  struct SurfaceMember {
    std::vector<glm::vec3> vertices;
    bool stair = false;
    bool removed = false;
  };
  std::vector<SurfaceMember> floors;
  for (const int index : cluster.surfaces) {
    if (index < 0 || index >= static_cast<int>(scratch->walkSurfaces.size())) continue;
    const WalkSurface& s = scratch->walkSurfaces[index];
    floors.push_back({s.vertices, s.stair, false});
  }
  struct MassingMember {
    Poly footprint;
    float y0 = 0.0f, y1 = 0.0f;
    bool removed = false;
  };
  std::vector<MassingMember> details;
  for (const int index : cluster.massing) {
    if (index < 0 || index >= static_cast<int>(scratch->massing.size())) continue;
    const MassingDetail& d = scratch->massing[index];
    details.push_back({d.footprint, d.y0, d.y1, false});
  }

  // --- Remove the cluster from the world: floors and stairs first (figures
  // standing on them fall with them -- GameLogic::DropFiguresThroughHole),
  // then the massing, then the prisms.
  for (size_t i = 0; i < floors.size(); ++i) {
    WorldChange gone;
    gone.kind = WorldChangeKind::SurfaceRemoved;
    gone.target = cluster.surfaces[i];
    floors[i].removed = planChange(std::move(gone));
  }
  for (size_t i = 0; i < details.size(); ++i) {
    WorldChange cut;
    cut.kind = WorldChangeKind::MassingCut;
    cut.target = cluster.massing[i];
    glm::vec2 lo(1e30f), hi(-1e30f);
    for (const glm::vec2& p : details[i].footprint) {
      lo = glm::min(lo, p);
      hi = glm::max(hi, p);
    }
    cut.rect = glm::vec4(lo.x - 0.1f, lo.y - 0.1f, hi.x + 0.1f, hi.y + 0.1f);
    details[i].removed = planChange(std::move(cut));
  }
  // Partial massing failures (a parapet ring snapping where its footing
  // fell): the cut keeps the standing segments as their own details; the
  // removed spans join this cluster's debris.
  for (const SupportCluster::MassingBreak& brk : cluster.massingBreaks) {
    if (brk.massing < 0 || brk.massing >= static_cast<int>(scratch->massing.size())) continue;
    const MassingDetail& d = scratch->massing[brk.massing];
    if (d.dead || d.footprint.size() < 3 || d.y1 <= d.y0) continue;
    const float y0 = d.y0, y1 = d.y1;
    WorldChange cut;
    cut.kind = WorldChangeKind::MassingCut;
    cut.target = brk.massing;
    cut.rect = brk.rect;
    for (const Poly& keep : brk.kept) {
      Obstacle piece;
      piece.footprint = keep;
      piece.bounds.min = glm::vec3(1e30f, y0, 1e30f);
      piece.bounds.max = glm::vec3(-1e30f, y1, -1e30f);
      for (const glm::vec2& p : keep) {
        piece.bounds.min.x = std::min(piece.bounds.min.x, p.x);
        piece.bounds.max.x = std::max(piece.bounds.max.x, p.x);
        piece.bounds.min.z = std::min(piece.bounds.min.z, p.y);
        piece.bounds.max.z = std::max(piece.bounds.max.z, p.y);
      }
      cut.pieces.push_back(std::move(piece));
    }
    if (!planChange(std::move(cut))) continue;
    for (const Poly& gone : brk.removed) details.push_back({gone, y0, y1, true});
  }
  for (size_t i = 0; i < prisms.size(); ++i) {
    WorldChange gone;
    gone.kind = WorldChangeKind::ObstacleRemoved;
    gone.target = cluster.obstacles[i];
    // Frames laid out on this prism must not blink out with it: a plain
    // removal kills them all on the spot, wherever they hang (every window of
    // an enterable building is indexed on its roof slab). Replaced by nothing
    // instead, the prism goes and its frames stay, detached; the ones left
    // with no wall around them drop as bars (RemoveOrphanOpenings).
    for (const FacadeOpening& f : scratch->facadeOpenings) {
      if (!f.dead && !f.detached && f.obstacle == gone.target &&
          f.kind != FacadeOpening::Kind::Breach) {
        gone.kind = WorldChangeKind::ObstacleReplaced;
        break;
      }
    }
    prisms[i].removed = planChange(std::move(gone));
  }

  // Settled rubble and litter lying on (or against) what just came off loses
  // its support with it: picked up here and carried down with the cluster
  // from where it lay -- never left hanging where the roof used to be.
  std::vector<AABB> goneBoxes;
  for (const Member& m : prisms) {
    if (m.removed) goneBoxes.push_back(m.obstacle.bounds);
  }
  for (const SurfaceMember& f : floors) {
    if (!f.removed || f.vertices.empty()) continue;
    AABB box{f.vertices.front(), f.vertices.front()};
    for (const glm::vec3& v : f.vertices) {
      box.min = glm::min(box.min, v);
      box.max = glm::max(box.max, v);
    }
    goneBoxes.push_back(box);
  }
  for (const MassingMember& d : details) {
    if (!d.removed || d.footprint.empty()) continue;
    AABB box{glm::vec3(1e30f, d.y0, 1e30f), glm::vec3(-1e30f, d.y1, -1e30f)};
    for (const glm::vec2& p : d.footprint) {
      box.min.x = std::min(box.min.x, p.x);
      box.max.x = std::max(box.max.x, p.x);
      box.min.z = std::min(box.min.z, p.y);
      box.max.z = std::max(box.max.z, p.y);
    }
    goneBoxes.push_back(box);
  }
  struct Woken {
    Obstacle piece;
    bool litter = false;
  };
  std::vector<Woken> woken;
  if (!goneBoxes.empty()) {
    const RestingDebris resting = WakeRestingDebris(
        *scratch,
        [&](const Obstacle& o) {
          constexpr float pad = 0.3f;
          for (const AABB& b : goneBoxes) {
            if (o.bounds.max.x < b.min.x - pad || o.bounds.min.x > b.max.x + pad ||
                o.bounds.max.z < b.min.z - pad || o.bounds.min.z > b.max.z + pad ||
                o.bounds.min.y > b.max.y + pad || o.bounds.max.y < b.min.y - 0.05f) {
              continue;
            }
            return true;
          }
          return false;
        },
        kMaxWokenLitter);
    // Only what has landed by now can fall with the cluster. A chunk still
    // in the air keeps flying and is carried on when it arrives.
    const auto inFlight = [&](const Obstacle& o, bool litter, int index) {
      const float wait = DebrisRestDelay(o, bomb.round, bomb.at + delay);
      if (wait <= kAirborneSlack) return false;
      deferred->push_back({litter, index, delay + wait});
      return true;
    };
    for (const int i : resting.rubble) {
      const Obstacle piece = scratch->obstacles[i];
      if (inFlight(piece, false, i)) continue;
      WorldChange pick;
      pick.kind = WorldChangeKind::ObstacleRemoved;
      pick.target = i;
      if (planChange(std::move(pick))) woken.push_back({piece, false});
    }
    for (const int i : resting.litter) {
      const Obstacle piece = scratch->litter[i];
      if (inFlight(piece, true, i)) continue;
      WorldChange pick;
      pick.kind = WorldChangeKind::LitterRemoved;
      pick.target = i;
      if (planChange(std::move(pick))) woken.push_back({piece, true});
    }
  }

  // --- Break what came loose into chunks. Nothing falls as the clean panel
  // it was built as: every wall is shattered in its own plane and every slab,
  // thick solid, floor and massing detail in XZ (ShatterConvex), so the
  // chunks are torn cells like the blast's own. Material is conserved: the
  // cells tile exactly the solid that stood -- a fracture piece its torn
  // profile, intact rect panels the contiguous run they form in a wall plane
  // and height band (never across a gap the blast already blew out: those
  // cells left as blast debris, and a box over the hole would mint the same
  // concrete twice). Floor surfaces ride the ceiling slab under them; a
  // stair flight comes down in one piece.
  struct WallSolid {
    glm::vec2 a{0.0f}, d{1.0f, 0.0f}, tv{0.0f};  // Frame: u along d from a, through tv.
    Poly shape;                                  // Silhouette in (u, y).
  };
  struct FlatSolid {
    Poly footprint;
    float y0 = 0.0f, y1 = 0.0f;
  };
  std::vector<WallSolid> wallSolids;
  std::vector<FlatSolid> flatSolids;
  struct WallGroup {
    glm::vec2 d{1.0f, 0.0f};
    float offset = 0.0f, thickness = 0.1f;
    float y0 = 0.0f, y1 = 0.0f;
    long key0 = 0, key1 = 0, key2 = 0, key3 = 0;
    std::vector<glm::vec2> spans;  // (u0, u1) runs along the wall line.
  };
  std::vector<WallGroup> groups;
  struct Chunk {
    Obstacle piece;
    float volume = 0.0f;
    bool woken = false;   // Settled debris picked up: falls from rest.
    bool litter = false;  // ...and stays litter wherever it lands.
  };
  std::vector<Chunk> whole;  // Chunks that are not shattered (stairs, odd pieces).
  const auto pushChunk = [&](std::vector<Chunk>* into, Obstacle piece) {
    if (piece.footprint.size() < 3) return;
    const float area = PolygonArea(piece.footprint);
    const float height = piece.bounds.max.y - piece.bounds.min.y;
    if (area < kMinChunkArea || height < 1e-3f) return;
    into->push_back({std::move(piece), area * height});
  };

  for (const Member& m : prisms) {
    if (!m.removed) continue;
    WallFrame frame;
    const bool upright = WallFrameOf(m.obstacle, &frame);
    if (m.obstacle.profile.size() >= 3) {
      // A fracture piece: the torn shape it stood as, broken further.
      const Poly f = ObstacleFootprint(m.obstacle);
      if (upright && f.size() == 4) {
        wallSolids.push_back({frame.a, frame.d, f[3] - f[0], m.obstacle.profile});
        continue;
      }
      Obstacle piece = m.obstacle;
      piece.kind = ObstacleKind::Rubble;
      piece.building = -1;
      piece.dead = false;
      piece.navOnly = false;
      const float face = PolygonArea(piece.profile);
      const float thickness =
          f.size() == 4 ? std::max(glm::length(f[3] - f[0]), 1e-3f) : kSurfaceThickness;
      if (face >= kMinChunkArea) whole.push_back({std::move(piece), face * thickness});
      continue;
    }
    if (!upright) {
      // A slab, a thick solid layer or an odd prism.
      flatSolids.push_back({ObstacleFootprint(m.obstacle), m.obstacle.bounds.min.y,
                            m.obstacle.bounds.max.y});
      continue;
    }
    // Canonical direction so both windings of a wall line share a group.
    glm::vec2 d = frame.d;
    glm::vec2 a = frame.a;
    if (d.x < -1e-6f || (std::fabs(d.x) <= 1e-6f && d.y < 0.0f)) {
      d = -d;
      a = frame.a + frame.d * frame.len;
    }
    const glm::vec2 n = Perp(d);
    const float offset = glm::dot(n, a) + 0.5f * frame.thickness;
    const float u0 = glm::dot(d, a);
    const long key0 = std::lround(std::atan2(d.y, d.x) * 100.0f);
    const long key1 = std::lround(offset * 20.0f);
    const long key2 = std::lround(frame.thickness * 50.0f);
    // Panels merge only when their height band matches: a sill strip boxed
    // with a full panel would cover the window that was never concrete.
    const long key3 = std::lround(m.obstacle.bounds.min.y * 20.0f) * 4096 +
                      std::lround(m.obstacle.bounds.max.y * 20.0f);
    WallGroup* group = nullptr;
    for (WallGroup& g : groups) {
      if (g.key0 == key0 && g.key1 == key1 && g.key2 == key2 && g.key3 == key3) {
        group = &g;
        break;
      }
    }
    if (!group) {
      groups.push_back(WallGroup{});
      group = &groups.back();
      group->d = d;
      group->offset = offset;
      group->thickness = frame.thickness;
      group->y0 = m.obstacle.bounds.min.y;
      group->y1 = m.obstacle.bounds.max.y;
      group->key0 = key0;
      group->key1 = key1;
      group->key2 = key2;
      group->key3 = key3;
    }
    group->spans.emplace_back(u0, u0 + frame.len);
  }
  for (WallGroup& g : groups) {
    if (g.spans.empty() || g.y1 - g.y0 < 0.03f) continue;
    std::sort(g.spans.begin(), g.spans.end(),
              [](const glm::vec2& a, const glm::vec2& b) { return a.x < b.x; });
    const glm::vec2 n = Perp(g.d);
    const auto emit = [&](float u0, float u1) {
      if (u1 - u0 < 0.03f) return;
      const glm::vec2 s0 = g.d * u0 + n * (g.offset - 0.5f * g.thickness);
      const glm::vec2 s1 = g.d * u1 + n * (g.offset - 0.5f * g.thickness);
      const float len = u1 - u0;
      wallSolids.push_back(
          {s0, g.d, n * g.thickness, {{0.0f, g.y0}, {len, g.y0}, {len, g.y1}, {0.0f, g.y1}}});
      (void)s1;
    };
    float u0 = g.spans[0].x, u1 = g.spans[0].y;
    for (size_t i = 1; i < g.spans.size(); ++i) {
      if (g.spans[i].x <= u1 + 0.05f) {
        u1 = std::max(u1, g.spans[i].y);
      } else {
        emit(u0, u1);  // A gap (blown-out cells already in flight): new run.
        u0 = g.spans[i].x;
        u1 = g.spans[i].y;
      }
    }
    emit(u0, u1);
  }
  for (const SurfaceMember& s : floors) {
    if (!s.removed || s.vertices.size() < 3) continue;
    Poly outline;
    float yMin = s.vertices.front().y, yMax = yMin;
    for (const glm::vec3& v : s.vertices) {
      outline.emplace_back(v.x, v.z);
      yMin = std::min(yMin, v.y);
      yMax = std::max(yMax, v.y);
    }
    if (s.stair) {
      const float mid = 0.5f * (yMin + yMax);
      pushChunk(&whole, BoxChunk(std::move(outline), mid - 0.5f * kSurfaceThickness,
                                 mid + 0.5f * kSurfaceThickness));
      continue;
    }
    // A flat floor is the walkable top of the ceiling slab under it: when any
    // of that slab's concrete (whole, or the standing pieces of a fractured
    // one) falls in this cluster, the floor is already in those chunks and
    // sheds none of its own. Only a standalone surface with no slab under it
    // at all (an overpass deck) is its own material.
    glm::vec2 flo(1e30f), fhi(-1e30f);
    for (const glm::vec2& p : outline) {
      flo = glm::min(flo, p);
      fhi = glm::max(fhi, p);
    }
    bool carried = false;
    for (const Member& m : prisms) {
      if (!m.removed) continue;
      WallFrame unused;
      if (WallFrameOf(m.obstacle, &unused)) continue;
      if (std::fabs(m.obstacle.bounds.max.y - yMin) > 0.8f) continue;
      if (m.obstacle.bounds.max.x < flo.x - 0.3f || m.obstacle.bounds.min.x > fhi.x + 0.3f ||
          m.obstacle.bounds.max.z < flo.y - 0.3f || m.obstacle.bounds.min.z > fhi.y + 0.3f) {
        continue;
      }
      carried = true;
      break;
    }
    if (!carried) flatSolids.push_back({std::move(outline), yMin - kSurfaceThickness, yMin});
  }
  for (const MassingMember& d : details) {
    if (!d.removed || d.footprint.size() < 3 || d.y1 <= d.y0) continue;
    flatSolids.push_back({d.footprint, d.y0, d.y1});
  }

  // Shatter. The cell size grows until the cluster fits the chunk cap, so a
  // whole building coming down breaks coarser than a corner of it.
  std::vector<Chunk> chunks;
  float cell = kCollapseCell;
  for (int attempt = 0; attempt < 8; ++attempt, cell *= 1.3f) {
    chunks = whole;
    for (const WallSolid& w : wallSolids) {
      // Pattern space: (canonical along-coordinate, height), shared by every
      // solid of the same wall plane whichever way its own frame runs.
      const bool flip = w.d.x < -1e-6f || (std::fabs(w.d.x) <= 1e-6f && w.d.y < 0.0f);
      const float sign = flip ? -1.0f : 1.0f;
      const float c0 = sign * glm::dot(w.d, w.a);
      const float thickness = glm::length(w.tv);
      const float plane = glm::dot(Perp(sign * w.d), w.a + 0.5f * w.tv);
      Poly pattern;
      for (const glm::vec2& p : w.shape) pattern.emplace_back(c0 + sign * p.x, p.y);
      const uint32_t planeSeed =
          Mix(Mix(seed, 0x3c6ef372u + static_cast<uint32_t>(std::lround(plane * 20.0f))),
              static_cast<uint32_t>(std::lround(std::atan2(sign * w.d.y, sign * w.d.x) * 100.0f)));
      for (Poly& shape : ShatterConvex(pattern, planeSeed, cell)) {
        for (glm::vec2& p : shape) p.x = sign * (p.x - c0);
        if (PolygonSignedArea(shape) < 0.0f) std::reverse(shape.begin(), shape.end());
        const float face = PolygonArea(shape);
        if (face < kMinChunkArea) continue;
        chunks.push_back({WallPlaneChunk(w.a, w.d, w.tv, shape), face * thickness});
      }
    }
    for (const FlatSolid& f : flatSolids) {
      const uint32_t levelSeed =
          Mix(seed, 0xa54ff53au + static_cast<uint32_t>(std::lround(f.y1 * 10.0f)));
      for (Poly& cellPoly : ShatterConvex(f.footprint, levelSeed, cell)) {
        pushChunk(&chunks, BoxChunk(std::move(cellPoly), f.y0, f.y1));
      }
    }
    if (chunks.size() <= kMaxCollapseChunks) break;
  }
  if (chunks.size() > kMaxCollapseChunks) {
    std::stable_sort(chunks.begin(), chunks.end(),
                     [](const Chunk& a, const Chunk& b) { return a.volume > b.volume; });
    chunks.resize(kMaxCollapseChunks);
  }
  // Picked-up debris is already off the scene: it always rides along.
  for (Woken& w : woken) {
    Chunk chunk;
    chunk.piece = std::move(w.piece);
    chunk.piece.dead = false;
    chunk.volume = PolygonArea(chunk.piece.rubble.outline) * chunk.piece.rubble.thickness;
    chunk.woken = true;
    chunk.litter = w.litter;
    chunks.push_back(std::move(chunk));
  }
  if (chunks.empty()) return;

  // --- The chunks drop under gravity, nudged about the hinge edge, and
  // settle against whatever the removals left standing.
  Rng rng(Mix(seed, 0x2545f491u));
  const bool hinged = glm::distance(cluster.hingeA, cluster.hingeB) > 0.1f;
  glm::vec3 hingeAxis(1.0f, 0.0f, 0.0f), hingeMid(0.0f);
  if (hinged) {
    hingeAxis = glm::normalize(cluster.hingeB - cluster.hingeA);
    hingeMid = 0.5f * (cluster.hingeA + cluster.hingeB);
  }
  std::vector<DebrisBodyDesc> bodies;
  bodies.reserve(chunks.size());
  std::vector<Chunk> shaped;
  shaped.reserve(chunks.size());
  for (const Chunk& chunk : chunks) {
    DebrisBodyDesc body;
    if (!DebrisPieceShape(chunk.piece, &body.shape)) continue;
    shaped.push_back(chunk);
    body.light = PolygonArea(body.shape.outline) < kSolidChunkArea;
    if (chunk.woken) {
      bodies.push_back(std::move(body));  // At rest: gravity alone takes it down.
      continue;
    }
    body.velocity = glm::vec3(rng.Float(-0.1f, 0.1f), -kDropSpeed, rng.Float(-0.1f, 0.1f));
    if (hinged) {
      glm::vec3 w = hingeAxis * (kToppleNudge * rng.Float(0.8f, 1.2f));
      const glm::vec3 c(body.shape.pose[3]);
      const glm::vec3 v = glm::cross(w, c - hingeMid);
      if (v.y > 0.0f) w = -w;  // Rotate so the cluster's weight falls, never rises.
      body.angularVelocity = w;
    } else {
      body.angularVelocity = glm::vec3(rng.Float(-0.1f, 0.1f), rng.Float(-0.1f, 0.1f),
                                       rng.Float(-0.1f, 0.1f));
    }
    if (blast) {
      // Standing next to the detonation, an unsupported piece is thrown like
      // the knocked-out cells around it (PlanExplosion step 8), fading to a
      // plain drop at the blast's radius.
      const glm::vec3 c(body.shape.pose[3]);
      const glm::vec3 radial = c - blast->position;
      const float dist = glm::length(radial);
      const float push =
          std::clamp(1.0f - dist / std::max(blast->radius, 0.1f), 0.0f, 1.0f);
      if (push > 0.0f) {
        glm::vec2 away(radial.x, radial.z);
        away = glm::length(away) > 1e-3f ? glm::normalize(away) : glm::vec2(1.0f, 0.0f);
        const float turn = rng.Float(-0.45f, 0.45f);
        const glm::vec2 dir(away.x * std::cos(turn) - away.y * std::sin(turn),
                            away.x * std::sin(turn) + away.y * std::cos(turn));
        const float speed = (2.5f + 5.5f * push + rng.Float(0.0f, 1.5f)) * blast->impulse;
        const float vy = (0.6f + 2.6f * push + rng.Float(0.0f, 1.0f)) * blast->impulse;
        body.velocity += glm::vec3(dir.x * speed, vy, dir.y * speed);
        body.angularVelocity += push * glm::vec3(rng.Float(-2.5f, 2.5f), rng.Float(-1.5f, 1.5f),
                                                 rng.Float(-2.5f, 2.5f));
      }
    }
    bodies.push_back(std::move(body));
  }
  chunks = std::move(shaped);
  if (chunks.empty()) return;
  const glm::vec2 centerXZ(cluster.center.x, cluster.center.z);
  const DebrisWorldDesc world =
      DescribeDebrisWorld(*scratch, centerXZ, 45.0f, /*figurePosts=*/false);
  const std::vector<DebrisTrack> tracks = SimulateDebris(world, bodies, kCollapseSimSeconds);

  // --- Rubble: keep the largest settled chunks as cover prisms; the rest of
  // the pile inside the fallen building becomes a walkable mound. Chunks are
  // demoted to litter before the Debris change ships, so every peer applies
  // the same solidity.
  std::vector<DebrisFlight> flights(chunks.size());
  float settle = 0.0f;
  std::vector<size_t> solidIdx;
  for (size_t i = 0; i < chunks.size(); ++i) {
    flights[i].keys = tracks[i].keys;
    if (flights[i].keys.size() > kMaxCollapseKeys) flights[i].keys.resize(kMaxCollapseKeys);
    settle = std::max(settle, flights[i].Duration());
    bool solid = !chunks[i].litter && tracks[i].settled &&
                 PolygonArea(chunks[i].piece.footprint) >= kSolidChunkArea;
    if (solid) solid = !DebrisRestPinsFigure(*scratch, chunks[i].piece, flights[i]);
    flights[i].solid = solid;
    if (solid) solidIdx.push_back(i);
  }
  const Poly moundHull = hull.size() >= 3 ? ExpandConvexPolygon(hull, 2.0f) : hull;
  std::vector<size_t> demoted;
  if (!moundHull.empty() && solidIdx.size() > kMaxCoverRubble) {
    std::stable_sort(solidIdx.begin(), solidIdx.end(), [&](size_t a, size_t b) {
      return chunks[a].volume > chunks[b].volume;
    });
    for (size_t k = kMaxCoverRubble; k < solidIdx.size(); ++k) {
      const size_t i = solidIdx[k];
      const Obstacle rest = DebrisRestObstacle(chunks[i].piece, flights[i]);
      const glm::vec3 c = rest.bounds.Center();
      if (!PointInConvexPolygon(glm::vec2(c.x, c.z), moundHull)) continue;
      flights[i].solid = false;
      demoted.push_back(i);
    }
  }

  WorldChange debris;
  debris.kind = WorldChangeKind::Debris;
  debris.target = -1;
  for (size_t i = 0; i < chunks.size(); ++i) {
    if (flights[i].keys.size() < 2) continue;
    debris.pieces.push_back(chunks[i].piece);
    debris.flights.push_back(flights[i]);
  }
  if (!debris.pieces.empty()) planChange(std::move(debris));

  // The mound: two nested height patches over where the demoted pile lies
  // (bilinear ground sampling rounds the steps into walkable slopes). Kept
  // clear of live figures and other buildings' standing prisms.
  if (!scratch->ground.Empty() && demoted.size() >= 2) {
    glm::vec2 lo(1e30f), hi(-1e30f);
    for (const size_t i : demoted) {
      const Obstacle rest = DebrisRestObstacle(chunks[i].piece, flights[i]);
      lo = glm::min(lo, glm::vec2(rest.bounds.min.x, rest.bounds.min.z));
      hi = glm::max(hi, glm::vec2(rest.bounds.max.x, rest.bounds.max.z));
    }
    // The mound stays where the building stood, however far a chunk slid.
    glm::vec2 hullLo(1e30f), hullHi(-1e30f);
    for (const glm::vec2& p : moundHull) {
      hullLo = glm::min(hullLo, p);
      hullHi = glm::max(hullHi, p);
    }
    lo = glm::max(lo, hullLo);
    hi = glm::min(hi, hullHi);
    const auto patchOk = [&](glm::vec2 a, glm::vec2 b) {
      if (b.x - a.x < 1.0f || b.y - a.y < 1.0f) return false;
      for (const Unit& unit : scratch->units) {
        if (!unit.alive) continue;
        if (unit.position.x >= a.x - 0.5f && unit.position.x <= b.x + 0.5f &&
            unit.position.z >= a.y - 0.5f && unit.position.z <= b.y + 0.5f) {
          return false;
        }
      }
      for (size_t i = 0; i < scratch->obstacles.size(); ++i) {
        const Obstacle& o = scratch->obstacles[i];
        if (o.dead || o.navOnly || o.kind == ObstacleKind::Rubble ||
            o.building == cluster.building || IsStreetFixture(o.kind)) {
          continue;
        }
        if (o.building < 0) continue;
        if (o.bounds.max.x < a.x || o.bounds.min.x > b.x || o.bounds.max.z < a.y ||
            o.bounds.min.z > b.y) {
          continue;
        }
        return false;
      }
      return true;
    };
    const auto patch = [&](glm::vec2 a, glm::vec2 b, float delta) {
      if (!patchOk(a, b)) return;
      WorldChange rise;
      rise.kind = WorldChangeKind::HeightPatch;
      rise.rect = glm::vec4(a.x, a.y, b.x, b.y);
      rise.delta = delta;
      rise.at = delay + settle;
      mounds->push_back(std::move(rise));
    };
    patch(lo, hi, kMoundOuter);
    const glm::vec2 inset = 0.3f * (hi - lo);
    patch(lo + inset, hi - inset, kMoundInner);
  }

  if (wantImpacts) {
    for (size_t i = 0; i < chunks.size(); ++i) {
      GatherImpacts(*scratch, cluster.building, chunks[i].piece, tracks[i], delay, impacts);
    }
  }
}

// True when live wall material (a fractured piece judged by its real profile,
// never a thin floor/roof slab) covers any of the `count` probes -- (u, y)
// points in the wall plane running from `a` along `d`. Only walls reaching
// the y band [yLo, yHi] are looked at.
bool StandingWallAt(const Scene& scene, const glm::vec2& a, const glm::vec2& d,
                    const glm::vec2* probes, int count, float yLo, float yHi) {
  for (const Obstacle& w : scene.obstacles) {
    if (w.dead || w.navOnly || w.kind == ObstacleKind::Rubble) continue;
    if (w.bounds.max.y < yLo || w.bounds.min.y > yHi) continue;
    const Poly f = ObstacleFootprint(w);
    if (f.size() < 3) continue;
    const Poly fat = ExpandConvexPolygon(f, 0.05f);
    if (fat.empty()) continue;
    WallFrame frame;
    const bool wall = WallFrameOf(w, &frame);
    if (!wall && w.bounds.max.y - w.bounds.min.y < 0.6f) continue;  // A slab.
    for (int i = 0; i < count; ++i) {
      const glm::vec2& pr = probes[i];
      const glm::vec2 xz = a + d * pr.x;
      if (pr.y < w.bounds.min.y || pr.y > w.bounds.max.y) continue;
      if (!PointInConvexPolygon(xz, fat)) continue;
      if (wall && w.profile.size() >= 3) {
        const glm::vec2 local(glm::dot(xz - f[0], frame.d), pr.y);
        if (!PointInConvexPolygon(local, ExpandConvexPolygon(w.profile, 0.05f))) continue;
      }
      return true;
    }
  }
  return false;
}

// Street-level awnings hang off the wall behind them: once no wall stands at
// their back edge any more they are cut away (MassingCut) with the wall.
void RemoveOrphanAwnings(Scene* scratch, float delay, const BombSpec& bomb,
                         std::vector<WorldChange>* plan) {
  for (size_t i = 0; i < scratch->massing.size(); ++i) {
    const MassingDetail m = scratch->massing[i];
    if (m.dead || m.kind != MassingDetail::Kind::Awning || m.footprint.size() < 4) continue;
    const glm::vec2 a = m.footprint[0], b = m.footprint[1];
    const glm::vec2 out = m.footprint[3] - m.footprint[0];
    if (glm::length(b - a) < 1e-4f || glm::length(out) < 1e-4f) continue;
    const glm::vec2 d = glm::normalize(b - a);
    const float len = glm::length(b - a);
    const glm::vec2 in = -glm::normalize(out);
    // Probe just behind the back edge (into the wall) at both ends and the middle.
    const glm::vec2 a2 = a + in * 0.1f;
    const float ym = 0.5f * (m.y0 + m.y1);
    const glm::vec2 probes[3] = {{0.1f * len, ym}, {0.5f * len, ym}, {0.9f * len, ym}};
    if (StandingWallAt(*scratch, a2, d, probes, 3, m.y0 - 0.35f, m.y1 + 0.35f)) continue;
    glm::vec2 lo(1e30f), hi(-1e30f);
    for (const glm::vec2& p : m.footprint) {
      lo = glm::min(lo, p);
      hi = glm::max(hi, p);
    }
    WorldChange cut;
    cut.kind = WorldChangeKind::MassingCut;
    cut.target = static_cast<int>(i);
    cut.at = delay;
    cut.rect = glm::vec4(lo.x - 0.1f, lo.y - 0.1f, hi.x + 0.1f, hi.y + 0.1f);
    if (ApplyPlannedChange(scratch, cut, bomb, delay)) plan->push_back(std::move(cut));
  }
}

// A window frame or door leaf is laid out on the wall around it. Once no wall
// piece stands near it any more (everything it hung from was blasted away or
// came down with a collapse) it would float in the air: it goes too -- its
// bars (or the door leaf) drop as chunks from where the frame hung, like the
// frames a blast blows off, so nothing just blinks out of the facade while
// the wall around it is still on its way down.
void RemoveOrphanOpenings(Scene* scratch, float delay, const BombSpec& bomb, uint32_t seed,
                          std::vector<WorldChange>* plan) {
  constexpr float kMargin = 0.35f;
  std::vector<Obstacle> bars;
  for (size_t i = 0; i < scratch->facadeOpenings.size(); ++i) {
    const FacadeOpening o = scratch->facadeOpenings[i];
    if (o.dead || o.kind == FacadeOpening::Kind::Breach) continue;
    glm::vec2 a, b;
    if (!FacadeOpeningEdge(*scratch, o, &a, &b)) continue;
    const glm::vec2 d = glm::normalize(b - a);
    const glm::vec2 n(-d.y, d.x);
    // Held only if solid material stands right against the frame: probe a
    // point just outside each of its four sides, in the wall plane. A
    // fractured wall piece must actually cover the probe (its profile, not
    // its bounding box), and thin horizontal slabs (floors, roofs) never hold
    // a frame -- otherwise a frame left in a column of destroyed wall stays
    // hanging against the neighbouring slab or pillar box.
    constexpr float kProbe = 0.12f;
    const float um = 0.5f * (o.u0 + o.u1), ym = 0.5f * (o.y0 + o.y1);
    const glm::vec2 probes[4] = {{um, o.y0 - kProbe}, {um, o.y1 + kProbe},
                                 {o.u0 - kProbe, ym}, {o.u1 + kProbe, ym}};
    const bool held = StandingWallAt(*scratch, a, d, probes, 4, o.y0 - kMargin, o.y1 + kMargin);
    if (held) continue;
    WorldChange gone;
    gone.kind = WorldChangeKind::OpeningRemoved;
    gone.target = static_cast<int>(i);
    gone.at = delay;
    if (!ApplyPlannedChange(scratch, gone, bomb, delay)) continue;
    plan->push_back(std::move(gone));
    // An enterable building's doorway is a real gap: no leaf to drop.
    const bool realGap = o.kind == FacadeOpening::Kind::Door && o.building >= 0 &&
                         o.building < static_cast<int>(scratch->buildings.size()) &&
                         scratch->buildings[o.building].enterable;
    if (realGap || !(o.u1 > o.u0) || !(o.y1 > o.y0)) continue;
    // Proud of the facade (which faces -n), like the blast's frame bars.
    const glm::vec2 origin = a - n * kFrameBar;
    const auto bar = [&](float u0, float u1, float y0, float y1) {
      if (u1 - u0 < 1e-3f || y1 - y0 < 1e-3f || bars.size() >= kMaxFrameBars) return;
      bars.push_back(
          WallPlaneChunk(origin, d, n * kFrameBar, {{u0, y0}, {u1, y0}, {u1, y1}, {u0, y1}}));
    };
    const float w = std::min({kFrameBar, 0.25f * (o.u1 - o.u0), 0.25f * (o.y1 - o.y0)});
    if (o.kind == FacadeOpening::Kind::Door) {
      bar(o.u0, o.u1, o.y0, o.y1);  // The leaf.
    } else {
      bar(o.u0, o.u1, o.y0, o.y0 + w);
      bar(o.u0, o.u1, o.y1 - w, o.y1);
      bar(o.u0, o.u0 + w, o.y0 + w, o.y1 - w);
      bar(o.u1 - w, o.u1, o.y0 + w, o.y1 - w);
    }
  }
  if (bars.empty()) return;
  Rng rng(Mix(seed, 0x7f4a7c15u));
  std::vector<DebrisBodyDesc> bodies;
  std::vector<Obstacle> pieces;
  glm::vec2 centre(0.0f);
  for (Obstacle& piece : bars) {
    DebrisBodyDesc body;
    if (!DebrisPieceShape(piece, &body.shape)) continue;
    body.light = PolygonArea(body.shape.outline) < kSolidChunkArea;
    body.velocity = glm::vec3(rng.Float(-0.1f, 0.1f), -kDropSpeed, rng.Float(-0.1f, 0.1f));
    body.angularVelocity =
        glm::vec3(rng.Float(-0.6f, 0.6f), rng.Float(-0.3f, 0.3f), rng.Float(-0.6f, 0.6f));
    centre += glm::vec2(body.shape.pose[3].x, body.shape.pose[3].z);
    bodies.push_back(std::move(body));
    pieces.push_back(std::move(piece));
  }
  if (bodies.empty()) return;
  centre /= static_cast<float>(bodies.size());
  const DebrisWorldDesc world = DescribeDebrisWorld(*scratch, centre, 45.0f, /*figurePosts=*/false);
  const std::vector<DebrisTrack> tracks = SimulateDebris(world, bodies, kCollapseSimSeconds);
  WorldChange debris;
  debris.kind = WorldChangeKind::Debris;
  debris.target = -1;
  debris.at = delay;
  const auto flush = [&]() {
    if (debris.pieces.empty()) return;
    if (ApplyPlannedChange(scratch, debris, bomb, delay)) plan->push_back(debris);
    debris.pieces.clear();
    debris.flights.clear();
  };
  for (size_t i = 0; i < pieces.size(); ++i) {
    DebrisFlight flight;
    flight.keys = tracks[i].keys;
    if (flight.keys.size() > kMaxCollapseKeys) flight.keys.resize(kMaxCollapseKeys);
    if (flight.keys.size() < 2) continue;
    bool solid = tracks[i].settled && !bodies[i].light;
    if (solid) solid = !DebrisRestPinsFigure(*scratch, pieces[i], flight);
    flight.solid = solid;
    debris.pieces.push_back(pieces[i]);
    debris.flights.push_back(std::move(flight));
    if (debris.pieces.size() >= 120) flush();
  }
  flush();
}

// Carries on the chunks that were still in flight when a collapse took their
// landing spot away (Deferred): each lands where its recorded flight ends --
// on a roof or floor that is no longer there -- and falls on from rest at
// that very moment, so its motion is one continuous track on every clock.
// Groups landing close together fall in one simulation. Appends the changes
// (already applied to `scratch`) to `tail`.
void CarryDeferred(Scene* scratch, std::vector<Deferred> deferred, const BombSpec& bomb,
                   std::vector<WorldChange>* tail) {
  std::stable_sort(deferred.begin(), deferred.end(),
                   [](const Deferred& a, const Deferred& b) { return a.at < b.at; });
  size_t begin = 0;
  while (begin < deferred.size()) {
    size_t end = begin + 1;
    while (end < deferred.size() && deferred[end].at <= deferred[begin].at + kCarryBucket &&
           end - begin < 120) {
      ++end;
    }
    const float at = deferred[end - 1].at;  // Once the group's last has landed.
    struct Carried {
      Obstacle piece;
      bool litter = false;
    };
    std::vector<Carried> carried;
    for (size_t k = begin; k < end; ++k) {
      const Deferred& item = deferred[k];
      const std::vector<Obstacle>& from = item.litter ? scratch->litter : scratch->obstacles;
      if (item.index < 0 || item.index >= static_cast<int>(from.size())) continue;
      Obstacle piece = from[item.index];
      if (piece.dead) continue;  // Listed twice, or a later wave took it.
      WorldChange pick;
      pick.kind = item.litter ? WorldChangeKind::LitterRemoved : WorldChangeKind::ObstacleRemoved;
      pick.target = item.index;
      pick.at = at;
      if (!ApplyPlannedChange(scratch, pick, bomb, at)) continue;
      tail->push_back(std::move(pick));
      piece.dead = false;
      carried.push_back({std::move(piece), item.litter});
    }
    begin = end;
    std::vector<DebrisBodyDesc> bodies;
    std::vector<Carried> shaped;
    glm::vec2 centre(0.0f);
    for (Carried& c : carried) {
      DebrisBodyDesc body;
      if (!DebrisPieceShape(c.piece, &body.shape)) continue;
      body.light = PolygonArea(body.shape.outline) < kSolidChunkArea;
      centre += glm::vec2(body.shape.pose[3].x, body.shape.pose[3].z);
      bodies.push_back(std::move(body));  // From rest: gravity alone takes it on.
      shaped.push_back(std::move(c));
    }
    if (bodies.empty()) continue;
    centre /= static_cast<float>(bodies.size());
    const DebrisWorldDesc world =
        DescribeDebrisWorld(*scratch, centre, 45.0f, /*figurePosts=*/false);
    const std::vector<DebrisTrack> tracks = SimulateDebris(world, bodies, kCollapseSimSeconds);
    WorldChange debris;
    debris.kind = WorldChangeKind::Debris;
    debris.target = -1;
    debris.at = at;
    for (size_t i = 0; i < shaped.size(); ++i) {
      DebrisFlight flight;
      flight.keys = tracks[i].keys;
      if (flight.keys.size() > kMaxCollapseKeys) flight.keys.resize(kMaxCollapseKeys);
      if (flight.keys.empty()) continue;
      if (flight.keys.size() < 2) flight.keys.push_back(flight.keys.front());  // Stays put.
      bool solid = !shaped[i].litter && tracks[i].settled && !bodies[i].light;
      if (solid) solid = !DebrisRestPinsFigure(*scratch, shaped[i].piece, flight);
      flight.solid = solid;
      debris.pieces.push_back(shaped[i].piece);
      debris.flights.push_back(std::move(flight));
    }
    if (ApplyPlannedChange(scratch, debris, bomb, at)) tail->push_back(std::move(debris));
  }
}

}  // namespace

std::vector<WorldChange> PlanDestruction(const Scene& scene, const BombSpec& bomb) {
  std::vector<WorldChange> plan = PlanExplosion(scene, bomb);
  if (plan.empty()) return plan;
  Scene scratch = scene;
  std::vector<int> touched;
  const auto touch = [&](std::vector<int>* into, int b) {
    if (b < 0 || b >= static_cast<int>(scratch.buildings.size())) return;
    if (std::find(into->begin(), into->end(), b) == into->end()) into->push_back(b);
  };
  const auto touchChange = [&](std::vector<int>* into, const WorldChange& c) {
    switch (c.kind) {
      case WorldChangeKind::ObstacleRemoved:
      case WorldChangeKind::ObstacleReplaced:
      case WorldChangeKind::WallHole:
        if (c.target >= 0 && c.target < static_cast<int>(scratch.obstacles.size())) {
          touch(into, scratch.obstacles[c.target].building);
          for (int b = 0; b < static_cast<int>(scratch.buildings.size()); ++b) {
            if (scratch.buildings[b].obstacle == c.target) {
              touch(into, b);
            }
          }
        }
        break;
      case WorldChangeKind::SurfaceRemoved:
      case WorldChangeKind::SurfaceCut:
      case WorldChangeKind::FloorHole:
        if (c.target >= 0 && c.target < static_cast<int>(scratch.walkSurfaces.size())) {
          touch(into, scratch.walkSurfaces[c.target].building);
        }
        break;
      case WorldChangeKind::MassingCut:
        if (c.target >= 0 && c.target < static_cast<int>(scratch.massing.size())) {
          touch(into, scratch.massing[c.target].building);
        }
        break;
      default:
        break;
    }
  };
  for (const WorldChange& c : plan) {
    touchChange(&touched, c);
    ApplyPlannedChange(&scratch, c, bomb, 0.0f);
  }

  float waveDelay = 0.0f;
  int depth = 0;
  std::vector<WorldChange> mounds;  // Rise when their pile settles: planned last.
  std::vector<Deferred> deferred;   // Chunks in flight whose landing spot went.
  for (int wave = 0; wave < kMaxCollapseWaves && !touched.empty(); ++wave) {
    std::sort(touched.begin(), touched.end());
    // Building tops before this wave's collapse, for the ziplines anchored
    // on a roof about to go.
    struct Roof {
      int building = -1;
      Poly hull;
      float top = 0.0f;
    };
    std::vector<Roof> roofs;
    for (const int b : touched) {
      Roof roof;
      roof.building = b;
      roof.hull = BuildingHull(scratch, b);
      roof.top = BuildingTop(scratch, b);
      if (roof.hull.size() >= 3) roofs.push_back(std::move(roof));
    }

    const std::vector<SupportCluster> clusters = SolveSupport(scratch, touched);
    std::vector<Impact> impacts;
    for (size_t i = 0; i < clusters.size(); ++i) {
      const uint32_t seed = Mix(Mix(bomb.seed, 0x51ed270bu + static_cast<uint32_t>(wave)),
                                static_cast<uint32_t>(i) * 2654435761u);
      CollapseCluster(&scratch, clusters[i], seed, waveDelay, depth < kMaxCascadeDepth, bomb,
                      wave == 0 ? &bomb : nullptr, &plan, &impacts, &mounds, &deferred);
    }

    // Ziplines whose roof anchor no longer exists come down with it.
    for (size_t zi = 0; zi < scratch.ziplines.size(); ++zi) {
      const Zipline& line = scratch.ziplines[zi];
      if (line.dead) continue;
      const glm::vec3 top = line.a.y >= line.b.y ? line.a : line.b;
      if (top.y < 1.0f) continue;  // Both ends on the ground: nothing to lose.
      for (const Roof& roof : roofs) {
        if (std::fabs(top.y - (roof.top + 0.05f)) > 1.6f) continue;
        const Poly fat = ExpandConvexPolygon(roof.hull, 0.6f);
        if (fat.empty() || !PointInConvexPolygon(glm::vec2(top.x, top.z), fat)) continue;
        if (BuildingTop(scratch, roof.building) >= top.y - 1.0f) continue;
        WorldChange gone;
        gone.kind = WorldChangeKind::ZiplineRemoved;
        gone.target = static_cast<int>(zi);
        gone.at = waveDelay;
        if (ApplyPlannedChange(&scratch, gone, bomb, waveDelay)) plan.push_back(std::move(gone));
        break;
      }
    }

    // Frames left on nothing by this wave go with it.
    RemoveOrphanOpenings(&scratch, waveDelay, bomb,
                         Mix(Mix(bomb.seed, 0x1b873593u), static_cast<uint32_t>(wave)), &plan);
    RemoveOrphanAwnings(&scratch, waveDelay, bomb, &plan);

    if (impacts.empty() || depth >= kMaxCascadeDepth) break;
    // The strongest hit per struck building, hardest first, capped.
    std::stable_sort(impacts.begin(), impacts.end(), [](const Impact& a, const Impact& b) {
      if (a.score != b.score) return a.score > b.score;
      return a.time < b.time;
    });
    std::vector<Impact> cuts;
    for (const Impact& hit : impacts) {
      bool dup = false;
      for (const Impact& kept : cuts) dup |= kept.building == hit.building;
      if (!dup) cuts.push_back(hit);
      if (cuts.size() >= kMaxImpactCuts) break;
    }
    // Planned in the order they land, so the log runs forward in time.
    std::stable_sort(cuts.begin(), cuts.end(),
                     [](const Impact& a, const Impact& b) { return a.time < b.time; });
    ++depth;
    std::vector<int> next;
    float nextDelay = waveDelay;
    for (size_t i = 0; i < cuts.size(); ++i) {
      const Impact& hit = cuts[i];
      BombSpec spark;
      spark.position = hit.position;
      spark.radius = kImpactRadius;
      spark.impulse = kImpactImpulse;
      spark.seed = Mix(Mix(bomb.seed, 0x94d049bbu), static_cast<uint32_t>(i) * 40503u +
                                                        static_cast<uint32_t>(hit.building));
      // The spark's own clock: what is still flying when the chunk strikes
      // (its fellows, the striking chunk itself) flies on.
      spark.round = bomb.round;
      spark.at = std::max(bomb.at, 0.0f) + hit.time;
      for (WorldChange c : PlanExplosion(scratch, spark)) {
        touchChange(&next, c);
        c.at = hit.time;
        if (ApplyPlannedChange(&scratch, c, bomb, hit.time)) plan.push_back(std::move(c));
      }
      nextDelay = std::max(nextDelay, hit.time);
    }
    if (next.empty()) break;
    touched = std::move(next);
    waveDelay = nextDelay;
  }
  // Every stamp so far is at or before the end of the cascade.
  float end = 0.0f;
  for (const WorldChange& c : plan) end = std::max(end, c.at);
  RemoveOrphanOpenings(&scratch, end, bomb, Mix(bomb.seed, 0xcc9e2d51u), &plan);
  RemoveOrphanAwnings(&scratch, end, bomb, &plan);
  // The tail, in time order: chunks carried on from where they land, and the
  // mounds. (A height patch touches no obstacle or litter index, so the two
  // interleave freely.)
  std::vector<WorldChange> tail;
  CarryDeferred(&scratch, std::move(deferred), bomb, &tail);
  for (WorldChange& rise : mounds) {
    if (ApplyWorldChange(&scratch, rise)) tail.push_back(std::move(rise));
  }
  std::stable_sort(tail.begin(), tail.end(),
                   [](const WorldChange& a, const WorldChange& b) { return a.at < b.at; });
  for (WorldChange& c : tail) plan.push_back(std::move(c));
  // Clients apply the log strictly in order, holding at the first entry
  // whose stamp is still ahead of the round clock (RemoteClient,
  // replay history): a stamp that ran backwards would hold everything
  // after it -- an impact cut, a whole later wave -- until the late entry's
  // moment (often the turn's end), so the wall a chunk hit would only break
  // after the round. Stamps never decrease along the plan.
  float run = 0.0f;
  for (WorldChange& c : plan) {
    run = std::max(run, c.at);
    c.at = run;
  }
  return plan;
}

}  // namespace tactics
