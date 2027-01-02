#include "gfx/Ragdoll.h"
#include "game/BlastModel.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "game/Geometry.h"
#include "game/Types.h"
#include "gfx/FigureRig.h"

using tactics::Unit;

namespace gfx {
namespace {

constexpr float kGravity = 14.0f;
constexpr float kAirDamping = 0.992f;
constexpr float kGroundFriction = 0.80f;  // Horizontal velocity kept per step on the ground.
constexpr float kLaunchSpeed = 3.4f;      // Shot impulse on the head/shoulders, units/s.
constexpr float kLaunchLift = 1.1f;
constexpr int kConstraintIterations = 6;
constexpr float kSleepSpeed = 0.05f;      // Units/s; below this a step counts as still.
constexpr float kStaticSpeed = 0.15f;     // Units/s; slower floor contacts stick (no sliding)...
constexpr float kStickBreak = 0.02f;      // ...unless pushed further than this in one step.
constexpr int kSleepSteps = 6;
constexpr int kMaxSimSteps = kRagdollSteps;  // Hard cap on simulated steps.
static_assert(kMaxSimSteps * kRagdollStep >= tactics::constants::kKnockdownMaxSeconds - 1e-3f,
              "ragdoll must cover the longest knockdown timer");

// Height of each joint's centre above the ground when resting on it.
const float kGroundOffset[kRagJointCount] = {
    0.36f, 0.14f, 0.20f, 0.16f, 0.16f, 0.10f, 0.10f, 0.08f,
    0.08f, 0.14f, 0.14f, 0.12f, 0.12f, 0.06f, 0.06f,
};

// Launch weight per joint: the upper body takes the hit, the legs lag.
const float kLaunchWeight[kRagJointCount] = {
    1.0f, 1.0f, 0.55f, 1.0f, 1.0f, 0.8f, 0.8f, 0.7f,
    0.7f, 0.35f, 0.35f, 0.25f, 0.25f, 0.15f, 0.15f,
};

constexpr float kGunRestitution = 0.35f;
constexpr float kGunFriction = 0.7f;      // Horizontal velocity kept per contact step.
constexpr float kGunSpinDamping = 0.6f;   // Angular velocity kept per contact step.
constexpr float kGunInertia = 0.03f;      // Unit mass, roughly a thin box.
constexpr float kGunRestSpeed = 0.6f;     // Slower contact approaches do not bounce.
constexpr float kGunSettleSpeed = 0.5f;   // Contact speed/spin below which the gun is settling;
constexpr float kGunSettleSpin = 2.5f;    // a few such steps in a row put it to sleep.
constexpr int kGunSettleSteps = 8;
constexpr float kGunSpin = 9.0f;          // Max tumble rate on release, rad/s.

// Weapon-local extent of the (largest) weapon, used for ground contact. The
// grip top is the origin, +X is the barrel, the magazine/grip hang below.
const glm::vec3 kGunLo(-0.10f, -0.20f, -0.04f);
const glm::vec3 kGunHi(0.55f, 0.09f, 0.04f);

// Whether the unit lets go of its weapon, decided from the id alone.
bool DropsWeapon(int id) {
  unsigned h = static_cast<unsigned>(id) * 2654435761u;
  h ^= h >> 15;
  return (h & 1u) != 0u;
}

// Map obstacles the ragdoll collides with, set by the renderer. Changing them
// drops every cached trajectory.
std::vector<tactics::AABB>& Colliders() {
  static std::vector<tactics::AABB> boxes;
  return boxes;
}
// Convex CCW XZ footprint of each collider (Obstacle::footprint), empty for a
// plain box. A rotated building's storey or wall prism has a bounding box
// that reaches well past its faces; colliding with that box held a body shot
// off a balcony up in the air beside the building.
std::vector<std::vector<glm::vec2>>& Footprints() {
  static std::vector<std::vector<glm::vec2>> footprints;
  return footprints;
}

// Signed XZ distance (outside positive) of `p` from collider `index`: the
// largest over its faces, so a point within `r` of the solid has a value
// below `r`. `normal` receives that face's outward normal.
float ColliderDistance(size_t index, const glm::vec2& p, glm::vec2* normal) {
  const tactics::AABB& b = Colliders()[index];
  const std::vector<glm::vec2>& fp = Footprints()[index];
  if (fp.size() < 3) {
    // Box faces in -X, +X, -Z, +Z order (ties keep the first).
    const float d[4] = {b.min.x - p.x, p.x - b.max.x, b.min.z - p.y, p.y - b.max.z};
    const glm::vec2 n[4] = {{-1.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, -1.0f}, {0.0f, 1.0f}};
    int best = 0;
    for (int i = 1; i < 4; ++i) if (d[i] > d[best]) best = i;
    *normal = n[best];
    return d[best];
  }
  float best = -1e30f;
  for (size_t i = 0; i < fp.size(); ++i) {
    const glm::vec2 e = fp[(i + 1) % fp.size()] - fp[i];
    const float len = glm::length(e);
    if (len < 1e-6f) continue;
    const glm::vec2 en(e.y / len, -e.x / len);  // Outward for CCW.
    const float d = glm::dot(en, p - fp[i]);
    if (d > best) { best = d; *normal = en; }
  }
  return best;
}

// Uniform XZ grid over Colliders(): the ragdoll solver queries walls per joint
// per constraint iteration per step (300 steps), so a linear scan of the
// ~13k map obstacles made the first sample of a fallen figure a 100+ ms
// frame spike (#413). Boxes are listed in every cell they overlap; queries
// return candidate indices in ascending order so contact order (and thus the
// result) matches the old full scan.
struct ColliderGrid {
  static constexpr float kCell = 4.0f;
  float minX = 0.0f, minZ = 0.0f;
  int nx = 0, nz = 0;
  std::vector<std::vector<int>> cells;
  void Build(const std::vector<tactics::AABB>& boxes) {
    cells.clear();
    nx = nz = 0;
    if (boxes.empty()) return;
    glm::vec2 lo(boxes[0].min.x, boxes[0].min.z), hi(boxes[0].max.x, boxes[0].max.z);
    for (const tactics::AABB& b : boxes) {
      lo = glm::min(lo, glm::vec2(b.min.x, b.min.z));
      hi = glm::max(hi, glm::vec2(b.max.x, b.max.z));
    }
    minX = lo.x;
    minZ = lo.y;
    nx = static_cast<int>((hi.x - lo.x) / kCell) + 1;
    nz = static_cast<int>((hi.y - lo.y) / kCell) + 1;
    cells.resize(static_cast<size_t>(nx) * static_cast<size_t>(nz));
    for (size_t i = 0; i < boxes.size(); ++i) {
      const int x0 = CellX(boxes[i].min.x), x1 = CellX(boxes[i].max.x);
      const int z0 = CellZ(boxes[i].min.z), z1 = CellZ(boxes[i].max.z);
      for (int z = z0; z <= z1; ++z)
        for (int x = x0; x <= x1; ++x)
          cells[static_cast<size_t>(z) * static_cast<size_t>(nx) + static_cast<size_t>(x)]
              .push_back(static_cast<int>(i));
    }
  }
  int CellX(float x) const { return std::clamp(static_cast<int>(std::floor((x - minX) / kCell)), 0, nx - 1); }
  int CellZ(float z) const { return std::clamp(static_cast<int>(std::floor((z - minZ) / kCell)), 0, nz - 1); }
  // Indices of boxes overlapping the XZ square p +/- q, ascending, unique.
  void Query(float x, float z, float q, std::vector<int>* out) const {
    out->clear();
    if (cells.empty()) return;
    const int x0 = CellX(x - q), x1 = CellX(x + q), z0 = CellZ(z - q), z1 = CellZ(z + q);
    for (int cz = z0; cz <= z1; ++cz)
      for (int cx = x0; cx <= x1; ++cx) {
        const std::vector<int>& c =
            cells[static_cast<size_t>(cz) * static_cast<size_t>(nx) + static_cast<size_t>(cx)];
        out->insert(out->end(), c.begin(), c.end());
      }
    if (x0 != x1 || z0 != z1) {
      std::sort(out->begin(), out->end());
      out->erase(std::unique(out->begin(), out->end()), out->end());
    }
  }
};
ColliderGrid& Grid() {
  static ColliderGrid grid;
  return grid;
}
std::vector<int>& GridScratch() {
  static std::vector<int> scratch;
  return scratch;
}

// Bridge deck rails and roof parapets (MassingDetail::Kind::DeckRail /
// Parapet, issue #514): thin convex prisms that are not in Scene::obstacles,
// so they need their own collider. Changing them drops every cached
// trajectory.
struct RailCollider {
  std::vector<glm::vec2> footprint;  // Convex, counter-clockwise.
  float yLo = 0.0f, yHi = 0.0f;
};

// Body capsules against the rails (issue #522): segment a-b swept by
// `radius`, sized to the parts BuildRagdollFigure draws (FigureRig.cpp), so
// the whole drawn body -- not just its joints -- stays out of a rail. A thin
// parapet could otherwise sit between two joints (head on the far side, neck
// buried in the wall). a == b is a sphere.
struct BodyCapsule {
  int a, b;
  float radius;
};
const BodyCapsule kBodyCapsules[] = {
    {kRagHead, kRagHead, 0.36f},           // Head sphere (kHeadRadius).
    {kRagHead, kRagNeck, 0.14f},           // Neck: head into the torso top.
    {kRagNeck, kRagPelvis, 0.23f},         // Torso ellipsoid core (half depth)...
    {kRagShoulderL, kRagHipL, 0.12f},      // ...and its flanks (half width 0.31).
    {kRagShoulderR, kRagHipR, 0.12f},
    {kRagShoulderL, kRagShoulderR, 0.14f},
    {kRagShoulderL, kRagElbowL, 0.11f},    // Upper arms (kArmRadius)...
    {kRagShoulderR, kRagElbowR, 0.11f},
    {kRagElbowL, kRagHandL, 0.10f},        // ...forearms (0.92x).
    {kRagElbowR, kRagHandR, 0.10f},
    {kRagHipL, kRagKneeL, 0.14f},          // Thighs (kLegRadius)...
    {kRagHipR, kRagKneeR, 0.14f},
    {kRagKneeL, kRagFootL, 0.135f},        // ...shins (0.94x).
    {kRagKneeR, kRagFootR, 0.135f},
};
std::vector<RailCollider>& Rails() {
  static std::vector<RailCollider> rails;
  return rails;
}
// Every roof carries a parapet ring, so a city has thousands of rail pieces:
// bucket them like the obstacles (#413) instead of scanning them all per
// joint per iteration.
ColliderGrid& RailGrid() {
  static ColliderGrid grid;
  return grid;
}
std::vector<int>& RailScratch() {
  static std::vector<int> scratch;
  return scratch;
}

// Ramps, decks and the terrain heightfield, set by the renderer alongside the
// obstacles. Changing them drops every cached trajectory.
struct Walkable {
  tactics::WalkSurface surface;
  glm::vec2 lo{0.0f}, hi{0.0f};  // XZ bounds, a cheap reject.
};
std::vector<Walkable>& Surfaces() {
  static std::vector<Walkable> surfaces;
  return surfaces;
}
tactics::HeightField& Terrain() {
  static tactics::HeightField terrain;
  return terrain;
}

// How far below a surface a point may be and still be lifted onto it, so a
// body slides along a ramp instead of tunnelling under it.
constexpr float kSurfaceStep = 0.3f;

// Height of the walkable ground the body can rest on at (x, z): the terrain
// (or `base` on a flat map), then any ramp/deck/obstacle top the point was
// already at or above (`refY`, the point's previous height), so a body beside
// a wall is never lifted onto it, nor one under a bridge onto the deck.
float FloorAt(float x, float z, float refY, float r, float base) {
  float floorY = Terrain().Empty() ? base : Terrain().HeightAt(x, z);
  for (const Walkable& w : Surfaces()) {
    if (x < w.lo.x || x > w.hi.x || z < w.lo.y || z > w.hi.y) continue;
    if (!tactics::SurfaceContainsXZ(w.surface, x, z)) continue;
    const float h = tactics::SurfaceHeightAt(w.surface, x, z);
    if (refY >= h - kSurfaceStep) floorY = std::max(floorY, h);
  }
  std::vector<int>& near = GridScratch();
  Grid().Query(x, z, r, &near);
  for (const int index : near) {
    const tactics::AABB& b = Colliders()[static_cast<size_t>(index)];
    if (refY < b.max.y - 0.1f || b.max.y <= floorY) continue;
    glm::vec2 n;
    if (ColliderDistance(static_cast<size_t>(index), glm::vec2(x, z), &n) > r) continue;
    floorY = b.max.y;
  }
  return floorY;
}

// Pushes a point of radius `r` out of any obstacle it is beside (below the
// top, not resting on it) through the nearest side face. Returns the normal
// of the last face used (zero if none).
// Largest correction one push-out may apply. Overlapping colliders (a curb on
// a sidewalk, a body spawned inside a box) would otherwise teleport a joint
// metres in one step, which Verlet reads as a huge velocity.
constexpr float kMaxJointStep = 0.25f;  // m per step (15 m/s).
constexpr float kMaxPushPerIter = 0.015f;
// Hits on a falling body stack (up to 8, even at the same instant). Uncapped,
// that is 8x the launch speed: the body outruns the capped wall push-out and
// tunnels through thin walls, and the one-step safety cap below then reads as
// a violent jerk (#377). The summed shove is limited to this joint speed.
constexpr float kMaxShoveSpeed = 2.0f * 3.4f;  // m/s (2x the launch speed).
constexpr float kMaxGunSpeed = 8.0f;           // m/s for a thrown weapon.

glm::vec3 PushOutOfWalls(glm::vec3& p, float refY, float r) {
  glm::vec3 normal(0.0f);
  // Margin covers p moving while earlier boxes push it (<= kMaxPushPerIter each).
  std::vector<int>& near = GridScratch();
  Grid().Query(p.x, p.z, r + 0.25f, &near);
  for (const int index : near) {
    const tactics::AABB& b = Colliders()[static_cast<size_t>(index)];
    if (refY >= b.max.y - 0.1f || p.y > b.max.y + r || p.y < b.min.y - r) continue;
    glm::vec2 n;
    const float m = r - ColliderDistance(static_cast<size_t>(index), glm::vec2(p.x, p.z), &n);
    if (m <= 0.0f) continue;
    const float push = std::min(m, kMaxPushPerIter);
    p.x += n.x * push;
    p.z += n.y * push;
    normal = glm::vec3(n.x, 0.0f, n.y);
  }
  return normal;
}

std::vector<RagdollFigureCollider>& Figures() {
  static std::vector<RagdollFigureCollider> figures;
  return figures;
}

// Pushes a joint of radius `r` out of every living-figure capsule (vertical
// segment with hemispherical caps), through the nearest surface point and by
// at most kMaxPushPerIter. Returns the summed contact normals (zero if none).
glm::vec3 PushOutOfFigures(glm::vec3& p, float r) {
  glm::vec3 total(0.0f);
  for (const RagdollFigureCollider& f : Figures()) {
    const float lo = f.base.y + f.radius, hi = f.base.y + f.height - f.radius;
    const glm::vec3 axisPt(f.base.x, glm::clamp(p.y, lo, std::max(lo, hi)), f.base.z);
    glm::vec3 d = p - axisPt;
    const float len = glm::length(d);
    const float minDist = f.radius + r;
    if (len >= minDist) continue;
    const glm::vec3 n = len > 1e-5f ? d / len : glm::vec3(1.0f, 0.0f, 0.0f);
    p += n * std::min(minDist - len, kMaxPushPerIter);
    total += n;
  }
  return total;
}

// Exact signed distance (outside positive) from `p` to a rail's prism, and
// its outward gradient in `normal`. The prism is convex, so this is convex
// along any line (one minimum along a bone).
float RailDistance(const RailCollider& rail, const glm::vec3& p, glm::vec3* normal) {
  const glm::vec2 q(p.x, p.z);
  const size_t n = rail.footprint.size();
  float maxLine = -1e30f;  // Largest edge-line distance (the inside distance).
  glm::vec2 lineN(0.0f);
  float best2 = 1e30f;     // Squared distance to the outline (used when outside).
  glm::vec2 bestQ = q;
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 a = rail.footprint[i], b = rail.footprint[(i + 1) % n];
    const glm::vec2 e = b - a;
    const float len2 = glm::dot(e, e);
    if (len2 < 1e-12f) continue;
    const float len = std::sqrt(len2);
    const glm::vec2 en(e.y / len, -e.x / len);  // Outward for CCW.
    const float d = glm::dot(en, q - a);
    if (d > maxLine) { maxLine = d; lineN = en; }
    const glm::vec2 c = a + e * glm::clamp(glm::dot(q - a, e) / len2, 0.0f, 1.0f);
    const float c2 = glm::dot(q - c, q - c);
    if (c2 < best2) { best2 = c2; bestQ = c; }
  }
  glm::vec2 nxz = lineN;
  float dxz = maxLine;
  if (maxLine > 0.0f) {  // Outside the footprint: true distance to its outline.
    dxz = std::sqrt(best2);
    nxz = dxz > 1e-6f ? (q - bestQ) / dxz : lineN;
  }
  const float dyTop = p.y - rail.yHi, dyBot = rail.yLo - p.y;
  const float dy = std::max(dyTop, dyBot);
  const float ny = dyTop >= dyBot ? 1.0f : -1.0f;
  if (dxz > 0.0f && dy > 0.0f) {
    const float d = std::sqrt(dxz * dxz + dy * dy);
    *normal = glm::vec3(nxz.x * dxz, ny * dy, nxz.y * dxz) / d;
    return d;
  }
  if (dxz >= dy) {
    *normal = glm::vec3(nxz.x, 0.0f, nxz.y);
    return dxz;
  }
  *normal = glm::vec3(0.0f, ny, 0.0f);
  return dy;
}

// The face of the rail `prev` (where the contact point was last step) lies
// furthest outside of -- the side it came from -- as an outward normal and
// that face's plane offset. Picks the exit for a point already inside, so a
// thin rail is never tunnelled through nor the body popped out the far side.
glm::vec3 RailEntryFace(const RailCollider& rail, const glm::vec3& prev, float* offset) {
  glm::vec3 bestN(0.0f, 1.0f, 0.0f);
  float bestD = prev.y - rail.yHi;
  *offset = rail.yHi;
  if (rail.yLo - prev.y > bestD) {
    bestD = rail.yLo - prev.y;
    bestN = glm::vec3(0.0f, -1.0f, 0.0f);
    *offset = -rail.yLo;
  }
  const size_t n = rail.footprint.size();
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 a = rail.footprint[i], b = rail.footprint[(i + 1) % n];
    const glm::vec2 e = b - a;
    const float len = glm::length(e);
    if (len < 1e-6f) continue;
    const glm::vec2 en(e.y / len, -e.x / len);
    const float d = glm::dot(en, glm::vec2(prev.x, prev.z) - a);
    if (d > bestD) {
      bestD = d;
      bestN = glm::vec3(en.x, 0.0f, en.y);
      *offset = glm::dot(en, a);
    }
  }
  return bestN;
}

// Pushes the capsule a-b (radius r; a sphere when &a == &b) out of every
// rail it overlaps. The deepest point along the segment is found by
// golden-section search (the distance is convex along it), then a and b are
// moved so that point clears the rail by r. A point on the segment's axis
// already inside the rail leaves through the face its previous position came
// from. `wa`/`wb` receive each end's share of the push (0 = untouched) and
// `normal` the last contact normal (zero if none).
glm::vec3 PushCapsuleOutOfRails(glm::vec3& a, glm::vec3& b, const glm::vec3& prevA,
                                const glm::vec3& prevB, float r, float* wa, float* wb) {
  glm::vec3 normal(0.0f);
  *wa = *wb = 0.0f;
  const bool sphere = &a == &b;
  const glm::vec3 mid = (a + b) * 0.5f;
  const float half = 0.5f * glm::length(b - a);
  // Generous margin: earlier rails may push the capsule (by up to r plus a
  // rail's thickness) before later ones are tested, as in a full scan.
  std::vector<int>& near = RailScratch();
  RailGrid().Query(mid.x, mid.z, half + r + 1.0f, &near);
  for (const int index : near) {
    const RailCollider& rail = Rails()[static_cast<size_t>(index)];
    const glm::vec3 m = (a + b) * 0.5f;
    const float h = 0.5f * glm::length(b - a);
    glm::vec3 n;
    // 1-Lipschitz: no point of the segment is closer than this.
    if (RailDistance(rail, m, &n) - h >= r) continue;
    float t = 0.0f;
    float d = 0.0f;
    if (sphere) {
      d = RailDistance(rail, a, &n);
    } else {
      // Golden-section search for the deepest point along the segment.
      constexpr float kInvPhi = 0.61803398875f;
      float lo = 0.0f, hi = 1.0f;
      float x1 = hi - kInvPhi, x2 = lo + kInvPhi;
      float f1 = RailDistance(rail, a + (b - a) * x1, &n);
      float f2 = RailDistance(rail, a + (b - a) * x2, &n);
      for (int it = 0; it < 14; ++it) {
        if (f1 <= f2) {
          hi = x2; x2 = x1; f2 = f1;
          x1 = hi - kInvPhi * (hi - lo);
          f1 = RailDistance(rail, a + (b - a) * x1, &n);
        } else {
          lo = x1; x1 = x2; f1 = f2;
          x2 = lo + kInvPhi * (hi - lo);
          f2 = RailDistance(rail, a + (b - a) * x2, &n);
        }
      }
      t = 0.5f * (lo + hi);
      // The ends themselves (the minimum may sit on a flat stretch there).
      const float d0 = RailDistance(rail, a, &n), d1 = RailDistance(rail, b, &n);
      d = RailDistance(rail, a + (b - a) * t, &n);
      if (d0 < d) { d = d0; t = 0.0f; }
      if (d1 < d) { d = d1; t = 1.0f; }
      d = RailDistance(rail, a + (b - a) * t, &n);
    }
    if (d >= r) continue;
    const glm::vec3 c = a + (b - a) * t;
    float push = r - d;
    if (d <= 0.0f) {  // Axis inside the rail: back out the side it came from.
      float offset = 0.0f;
      n = RailEntryFace(rail, prevA + (prevB - prevA) * t, &offset);
      push = r - (glm::dot(n, c) - offset);
      if (push <= 0.0f) continue;
    }
    if (sphere) {
      a += n * push;
      *wa = 1.0f;
    } else {
      // Move the ends so the contact point moves by exactly `push`.
      const float u = 1.0f - t;
      const float s = 1.0f / (u * u + t * t);
      a += n * (push * u * s);
      b += n * (push * t * s);
      *wa = std::max(*wa, std::min(1.0f, u * s));
      *wb = std::max(*wb, std::min(1.0f, t * s));
    }
    normal = n;
  }
  return normal;
}

struct Link {
  int a, b;
  float rest;
};

const std::vector<Link>& Links() {
  static const std::vector<Link> links = [] {
    const int pairs[][2] = {
        {kRagHead, kRagNeck},
        {kRagNeck, kRagPelvis},
        {kRagNeck, kRagShoulderL},
        {kRagNeck, kRagShoulderR},
        {kRagShoulderL, kRagShoulderR},
        {kRagShoulderL, kRagPelvis},
        {kRagShoulderR, kRagPelvis},
        {kRagPelvis, kRagHipL},
        {kRagPelvis, kRagHipR},
        {kRagHipL, kRagHipR},
        {kRagShoulderL, kRagHipL},
        {kRagShoulderR, kRagHipR},
        {kRagShoulderL, kRagHipR},
        {kRagShoulderR, kRagHipL},
        {kRagShoulderL, kRagElbowL},
        {kRagElbowL, kRagHandL},
        {kRagShoulderR, kRagElbowR},
        {kRagElbowR, kRagHandR},
        {kRagHipL, kRagKneeL},
        {kRagKneeL, kRagFootL},
        {kRagHipR, kRagKneeR},
        {kRagKneeR, kRagFootR},
        // Soft stops that keep elbows/knees from folding flat through the body.
        {kRagShoulderL, kRagHandL},
        {kRagShoulderR, kRagHandR},
        {kRagHipL, kRagFootL},
        {kRagHipR, kRagFootR},
    };
    const RagdollPose bind = JointPositions(FigureBindPose().World());
    std::vector<Link> out;
    for (const auto& p : pairs) {
      out.push_back({p[0], p[1], glm::length(bind[p[0]] - bind[p[1]])});
    }
    return out;
  }();
  return links;
}

// ---------------------------------------------------------------------------
// Soft joint limits (issue #558).
//
// The skeleton is bare particles, so each limit is an angle of the pose in
// the torso frame (the same frame FigureRig transports the drawn bones with):
//  - Planar: the bone's heading about a torso axis `n`, zero along `z`.
//  - Elevation: asin of the bone's component along `n` (out of a plane).
//  - Cone: the bone's angle from the axis `n` (ball joints).
//  - Hinge bend / twist: elbows and knees. The hinge axis is the rest axis
//    `z` (at parent bone direction `n`) swung onto the parent bone by the
//    shortest rotation, as AimBone swings the drawn bone; bend is the angle
//    about it (flexion positive, one way only), twist the out-of-plane part.
// A violation is corrected by rotating the distal chain about the pivot,
// which changes exactly that angle.

struct TorsoFrame {
  glm::vec3 front{1.0f, 0.0f, 0.0f}, up{0.0f, 1.0f, 0.0f}, right{0.0f, 0.0f, 1.0f};
  glm::vec3 World(const glm::vec3& l) const { return front * l.x + up * l.y + right * l.z; }
  glm::vec3 Local(const glm::vec3& w) const {
    return glm::vec3(glm::dot(w, front), glm::dot(w, up), glm::dot(w, right));
  }
};

TorsoFrame FrameOf(const RagdollPose& p) {
  TorsoFrame f;
  const glm::vec3 up = p[kRagNeck] - p[kRagPelvis];
  const float ul = glm::length(up);
  if (ul > 1e-6f) f.up = up / ul;
  glm::vec3 front = glm::cross(f.up, p[kRagShoulderR] - p[kRagShoulderL]);
  float fl = glm::length(front);
  if (fl < 1e-6f) {
    front = glm::cross(f.up, glm::vec3(0.0f, 0.0f, 1.0f));
    fl = glm::length(front);
    if (fl < 1e-6f) { front = glm::vec3(1.0f, 0.0f, 0.0f); fl = 1.0f; }
  }
  f.front = front / fl;
  f.right = glm::cross(f.front, f.up);
  return f;
}

// Shortest rotation taking unit `from` onto unit `to`.
glm::quat Swing(const glm::vec3& from, const glm::vec3& to) {
  const float c = glm::dot(from, to);
  if (c < -0.99999f) {
    glm::vec3 axis = glm::cross(from, glm::vec3(1.0f, 0.0f, 0.0f));
    if (glm::dot(axis, axis) < 1e-6f) axis = glm::cross(from, glm::vec3(0.0f, 0.0f, 1.0f));
    return glm::angleAxis(glm::pi<float>(), glm::normalize(axis));
  }
  return glm::normalize(glm::quat(1.0f + c, glm::cross(from, to)));
}

enum class LimitKind { Planar, Elevation, Cone, HingeBend, HingeTwist };

struct LimitDef {
  const char* name;
  LimitKind kind;
  int parent, pivot, child;  // Bone = child - pivot; hinges also use pivot - parent.
  glm::vec3 n, z;            // Torso-local, see above.
  float lo, hi;              // Radians.
  std::array<int, 2> chain;  // Particles rotated to correct it (-1 = none).
};

constexpr float kDeg = glm::pi<float>() / 180.0f;
// Width of the soft zone at each end of a range, where the approach is damped.
constexpr float kSoftZone = 20.0f * kDeg;
constexpr float kHingeStraightZone = 5.0f * kDeg;
// A start pose already past a limit (the animated pose at the hit) is not
// snapped back: that end of the range relaxes to its value at this rate.
constexpr float kLimitRelax = 2.5f;  // rad/s.
constexpr float kMaxLimitFix = 0.08f;  // rad per constraint pass.
constexpr float kHeadShare = 0.6f;  // Of a neck correction, the head's part (the torso turns the rest).

glm::vec3 ArmAxis(float side) { return glm::normalize(glm::vec3(0.5f, 0.1f, 0.6f * side)); }
const glm::vec3 kThighAxis = glm::normalize(glm::vec3(0.7071f, -0.7071f, 0.0f));  // 45 deg flexed.
// Elbow hinge at the arm cone axis: the hanging arm's (right, flexion forward).
glm::vec3 ElbowHinge(float side) {
  return Swing(glm::vec3(0.0f, -1.0f, 0.0f), ArmAxis(side)) * glm::vec3(0.0f, 0.0f, 1.0f);
}

const std::vector<LimitDef>& Limits() {
  static const std::vector<LimitDef> limits = [] {
    const glm::vec3 up(0, 1, 0), down(0, -1, 0), right(0, 0, 1), left(0, 0, -1);
    std::vector<LimitDef> l;
    // Neck: head forward (chin down) / back, and side tilt.
    l.push_back({"neck_flex", LimitKind::Planar, -1, kRagNeck, kRagHead, left, up,
                 -60 * kDeg, 50 * kDeg, {kRagHead, -1}});
    l.push_back({"neck_tilt", LimitKind::Elevation, -1, kRagNeck, kRagHead, right, {},
                 -35 * kDeg, 35 * kDeg, {kRagHead, -1}});
    const int shoulder[2] = {kRagShoulderL, kRagShoulderR}, elbow[2] = {kRagElbowL, kRagElbowR},
              hand[2] = {kRagHandL, kRagHandR}, hip[2] = {kRagHipL, kRagHipR},
              knee[2] = {kRagKneeL, kRagKneeR}, foot[2] = {kRagFootL, kRagFootR};
    const char* names[2][8] = {
        {"shoulder_l", "elbow_l_bend", "elbow_l_twist", "hip_l_flex", "hip_l_abduct",
         "knee_l_bend", "knee_l_twist", ""},
        {"shoulder_r", "elbow_r_bend", "elbow_r_twist", "hip_r_flex", "hip_r_abduct",
         "knee_r_bend", "knee_r_twist", ""}};
    for (int s = 0; s < 2; ++s) {
      const float side = s == 0 ? -1.0f : 1.0f;
      const glm::vec3 out(0, 0, side);
      // Shoulder: a wide cone out and forward; excludes the arm reaching far
      // behind the back or across/into the chest.
      l.push_back({names[s][0], LimitKind::Cone, -1, shoulder[s], elbow[s], ArmAxis(side), {},
                   -1.0f, 125 * kDeg, {elbow[s], hand[s]}});
      l.push_back({names[s][1], LimitKind::HingeBend, shoulder[s], elbow[s], hand[s],
                   ArmAxis(side), ElbowHinge(side), -10 * kDeg, 145 * kDeg, {hand[s], -1}});
      l.push_back({names[s][2], LimitKind::HingeTwist, shoulder[s], elbow[s], hand[s],
                   ArmAxis(side), ElbowHinge(side), -65 * kDeg, 65 * kDeg, {hand[s], -1}});
      // Hip: flexion (thigh forward) / extension, abduction (outward) /
      // adduction across the other leg. The torso is one rigid segment, so
      // these also carry the lower back's share: hip plus lumbar range.
      l.push_back({names[s][3], LimitKind::Planar, -1, hip[s], knee[s], right, down,
                   -55 * kDeg, 140 * kDeg, {knee[s], foot[s]}});
      l.push_back({names[s][4], LimitKind::Elevation, -1, hip[s], knee[s], out, {},
                   -40 * kDeg, 60 * kDeg, {knee[s], foot[s]}});
      // Knee: folds backward only, little sideways give.
      l.push_back({names[s][5], LimitKind::HingeBend, hip[s], knee[s], foot[s], kThighAxis, left,
                   -5 * kDeg, 150 * kDeg, {foot[s], -1}});
      l.push_back({names[s][6], LimitKind::HingeTwist, hip[s], knee[s], foot[s], kThighAxis, left,
                   -25 * kDeg, 25 * kDeg, {foot[s], -1}});
    }
    // Spine/pelvis: the hip line against the shoulder line (twist about the
    // spine, and tilt out of the plane square to it). The torso links make
    // this a rigid frame, so these are monitored, not enforced: they only
    // read how far the solver lets the frame give under load.
    l.push_back({"spine_twist", LimitKind::Planar, -1, kRagHipL, kRagHipR, up, right,
                 -30 * kDeg, 30 * kDeg, {-1, -1}});
    l.push_back({"spine_tilt", LimitKind::Elevation, -1, kRagHipL, kRagHipR, up, {},
                 -25 * kDeg, 25 * kDeg, {-1, -1}});
    return l;
  }();
  return limits;
}

// The limit's angle in `p` (frame `f`), and the world axis about the pivot
// along which rotating the chain by +delta raises the angle by delta (zero
// when degenerate).
float MeasureLimit(const LimitDef& l, const RagdollPose& p, const TorsoFrame& f, glm::vec3* axis) {
  *axis = glm::vec3(0.0f);
  glm::vec3 d = p[l.child] - p[l.pivot];
  const float dl = glm::length(d);
  if (dl < 1e-6f) return 0.0f;
  d /= dl;
  switch (l.kind) {
    case LimitKind::Planar: {
      const glm::vec3 n = f.World(l.n), z = f.World(l.z), y = glm::cross(n, z);
      *axis = n;
      return std::atan2(glm::dot(d, y), glm::dot(d, z));
    }
    case LimitKind::Elevation: {
      const glm::vec3 n = f.World(l.n);
      const glm::vec3 k = glm::cross(d, n);
      const float kl = glm::length(k);
      if (kl > 1e-5f) *axis = k / kl;
      return std::asin(glm::clamp(glm::dot(d, n), -1.0f, 1.0f));
    }
    case LimitKind::Cone: {
      const glm::vec3 c = f.World(l.n);
      const glm::vec3 k = glm::cross(c, d);
      const float kl = glm::length(k);
      if (kl > 1e-5f) *axis = k / kl;
      return std::acos(glm::clamp(glm::dot(d, c), -1.0f, 1.0f));
    }
    case LimitKind::HingeBend:
    case LimitKind::HingeTwist: {
      glm::vec3 a = p[l.pivot] - p[l.parent];
      const float al = glm::length(a);
      if (al < 1e-6f) return 0.0f;
      a /= al;
      const glm::vec3 h = f.World(Swing(l.n, f.Local(a)) * l.z);
      if (l.kind == LimitKind::HingeBend) {
        *axis = h;
        return std::atan2(glm::dot(d, glm::cross(h, a)), glm::dot(d, a));
      }
      const glm::vec3 k = glm::cross(d, h);
      const float kl = glm::length(k);
      if (kl > 1e-5f) *axis = k / kl;
      return std::asin(glm::clamp(glm::dot(d, h), -1.0f, 1.0f));
    }
  }
  return 0.0f;
}

// Turns the limit's chain rigidly about its pivot by `delta`.
void RotateChain(const LimitDef& l, RagdollPose& p, const glm::vec3& axis, float delta) {
  const glm::quat q = glm::angleAxis(delta, axis);
  const glm::vec3 pivot = p[l.pivot];
  for (const int j : l.chain) {
    if (j >= 0) p[j] = pivot + q * (p[j] - pivot);
  }
}

// Turns the torso about the limit's pivot by `delta`: the other side of the
// neck joint (the chain, the head, is left to RotateChain).
void RotateTorso(const LimitDef& l, RagdollPose& p, const glm::vec3& axis, float delta) {
  static const int kTorso[] = {kRagHead, kRagNeck, kRagPelvis, kRagShoulderL, kRagShoulderR, kRagHipL, kRagHipR};
  const glm::quat q = glm::angleAxis(delta, axis);
  const glm::vec3 pivot = p[l.pivot];
  for (const int j : kTorso) {
    if (j != l.pivot && j != l.chain[0] && j != l.chain[1]) p[j] = pivot + q * (p[j] - pivot);
  }
}

float WrapAngle(float a) {
  const float tau = 2.0f * glm::pi<float>();
  while (a > glm::pi<float>()) a -= tau;
  while (a < -glm::pi<float>()) a += tau;
  return a;
}

// Effective range of each limit in one fall (widened to the start pose).
struct LimitRange {
  float lo, hi;
};

// Hard stop: any enforced angle past its range is rotated back onto it.
// Position only (prev turns along): the stop never throws the limb back.
// The swing into the limit is killed by DampLimits, whose brake is total at
// the limit, so the stop is inelastic; a joint pressed over by a contact (a
// foot wedged in a curb, a head on its own forearm) is turned back without
// the correction turning into velocity.
void ProjectLimits(RagdollPose& pos, RagdollPose& prev, const std::vector<LimitRange>& range) {
  const std::vector<LimitDef>& limits = Limits();
  // A chain never holds a frame joint (neck, pelvis, shoulders): only the
  // neck's torso turn changes the frames.
  TorsoFrame f = FrameOf(pos), fp = FrameOf(prev);
  for (size_t i = 0; i < limits.size(); ++i) {
    const LimitDef& l = limits[i];
    if (l.chain[0] < 0) continue;
    glm::vec3 axis;
    const float x = MeasureLimit(l, pos, f, &axis);
    if (axis == glm::vec3(0.0f)) continue;
    if (x <= range[i].hi && x >= range[i].lo) continue;
    // Back to the nearer end of the range, going round the circle for the
    // atan2 angles (a knee folded past its end reads as hyperextended).
    float delta = x > range[i].hi ? range[i].hi - x : range[i].lo - x;
    if (l.kind == LimitKind::Planar || l.kind == LimitKind::HingeBend) {
      const float toHi = WrapAngle(range[i].hi - x), toLo = WrapAngle(range[i].lo - x);
      delta = std::fabs(toHi) < std::fabs(toLo) ? toHi : toLo;
    }
    // Bounded per pass, so a limb forced far over (a foot wedged in a curb)
    // swings back over a few steps instead of teleporting.
    delta = glm::clamp(delta, -kMaxLimitFix, kMaxLimitFix);
    // The limb end turns back, position only (its swing into the limit is
    // braked by DampLimits). At the neck the torso also turns the other way:
    // a body landing head first is stopped by its pinned head instead of
    // folding the neck past its range.
    const float share = l.pivot == kRagNeck ? kHeadShare : 1.0f;
    RotateChain(l, pos, axis, delta * share);
    glm::vec3 axisPrev;
    MeasureLimit(l, prev, fp, &axisPrev);
    if (axisPrev != glm::vec3(0.0f)) RotateChain(l, prev, axisPrev, delta * share);
    if (share < 1.0f) {
      RotateTorso(l, pos, axis, -delta * (1.0f - share));
      if (axisPrev != glm::vec3(0.0f)) RotateTorso(l, prev, axisPrev, -delta * (1.0f - share));
      f = FrameOf(pos);
      fp = FrameOf(prev);
    }
  }
}

// Soft stop, once per step after the constraints: in the last kSoftZone of
// a range, the joint's angular speed toward that end is cut by a share that
// ramps from 0 to 1 at the limit (Verlet: the chain's previous positions
// turn toward the current ones), so the limb slows into the limit and stops
// there.
void DampLimits(const RagdollPose& pos, RagdollPose& prev, const std::vector<LimitRange>& range) {
  const std::vector<LimitDef>& limits = Limits();
  const TorsoFrame f = FrameOf(pos), fp = FrameOf(prev);
  for (size_t i = 0; i < limits.size(); ++i) {
    const LimitDef& l = limits[i];
    if (l.chain[0] < 0) continue;
    glm::vec3 axis, axisPrev;
    const float x = MeasureLimit(l, pos, f, &axis);
    const float xp = MeasureLimit(l, prev, fp, &axisPrev);
    if (axisPrev == glm::vec3(0.0f)) continue;
    const float w = WrapAngle(x - xp);
    if (std::fabs(w) > 0.5f) continue;  // Measurement jump (degenerate frame), not a swing.
    const float zone = std::min(kSoftZone, 0.3f * (range[i].hi - range[i].lo));
    // A straight elbow/knee is the common state: only its last few degrees
    // toward hyperextension are soft.
    const float zoneLo = l.kind == LimitKind::HingeBend ? kHingeStraightZone : zone;
    float s = 0.0f;
    if (w > 0.0f) s = (x - (range[i].hi - zone)) / zone;
    else if (w < 0.0f) s = ((range[i].lo + zoneLo) - x) / zoneLo;
    if (s <= 0.0f) continue;
    s = std::min(s, 1.0f);
    s = s * s * (3.0f - 2.0f * s);
    RotateChain(l, prev, axisPrev, w * s);
  }
}

// ---------------------------------------------------------------------------
// Self-collision (issue #558): the body's own parts as capsules sized to the
// drawn skin (FigureSkin.cpp, FigureDimensions.h).

enum class VolumeKind { Bone, Torso };
struct VolumeDef {
  VolumeKind kind;
  int a, b;      // Joints (a == b: a ball at the joint).
  float side;    // Torso: which of the two capsules (-1 left, +1 right).
  float radius;
  float mass;    // Share of a push each side takes.
};

// The torso ellipsoid (half depth 0.23, half width 0.31, y 0.386..1.024 in
// the bind pose) as two upright capsules side by side.
constexpr float kTorsoCapRadius = 0.21f;
constexpr float kTorsoCapSide = 0.10f;
constexpr float kTorsoCapLo = 0.176f, kTorsoCapHi = 0.394f;  // Above the pelvis.
const int kTorsoJoints[] = {kRagNeck, kRagPelvis, kRagShoulderL, kRagShoulderR, kRagHipL, kRagHipR};

enum {
  kVolHead, kVolTorsoL, kVolTorsoR, kVolUpperArmL, kVolUpperArmR, kVolForearmL, kVolForearmR,
  kVolThighL, kVolThighR, kVolShinL, kVolShinR, kVolElbowL, kVolElbowR, kVolKneeL, kVolKneeR,
  kVolCount,
};
const VolumeDef kVolumes[kVolCount] = {
    {VolumeKind::Bone, kRagHead, kRagHead, 0, 0.36f, 2.0f},  // kHeadRadius.
    {VolumeKind::Torso, -1, -1, -1.0f, kTorsoCapRadius, 3.0f},
    {VolumeKind::Torso, -1, -1, 1.0f, kTorsoCapRadius, 3.0f},
    {VolumeKind::Bone, kRagShoulderL, kRagElbowL, 0, 0.11f, 1.0f},  // kArmRadius.
    {VolumeKind::Bone, kRagShoulderR, kRagElbowR, 0, 0.11f, 1.0f},
    {VolumeKind::Bone, kRagElbowL, kRagHandL, 0, 0.10f, 1.0f},  // 0.92x, capped at the hand.
    {VolumeKind::Bone, kRagElbowR, kRagHandR, 0, 0.10f, 1.0f},
    {VolumeKind::Bone, kRagHipL, kRagKneeL, 0, 0.14f, 1.0f},  // kLegRadius.
    {VolumeKind::Bone, kRagHipR, kRagKneeR, 0, 0.14f, 1.0f},
    {VolumeKind::Bone, kRagKneeL, kRagFootL, 0, 0.13f, 1.0f},  // 0.94x, to the foot.
    {VolumeKind::Bone, kRagKneeR, kRagFootR, 0, 0.13f, 1.0f},
    // Elbow and knee balls: the ends of the upper arms and thighs, which
    // collide with the torso (the rest of those bones shares the shoulder /
    // hip with it).
    {VolumeKind::Bone, kRagElbowL, kRagElbowL, 0, 0.11f, 1.0f},
    {VolumeKind::Bone, kRagElbowR, kRagElbowR, 0, 0.11f, 1.0f},
    {VolumeKind::Bone, kRagKneeL, kRagKneeL, 0, 0.14f, 1.0f},
    {VolumeKind::Bone, kRagKneeR, kRagKneeR, 0, 0.14f, 1.0f},
};

void VolumeEnds(const VolumeDef& v, const RagdollPose& p, const TorsoFrame& f, glm::vec3* a,
                glm::vec3* b) {
  switch (v.kind) {
    case VolumeKind::Bone:
      *a = p[v.a];
      *b = p[v.b];
      return;
    case VolumeKind::Torso: {
      const glm::vec3 base = p[kRagPelvis] + f.right * (kTorsoCapSide * v.side);
      *a = base + f.up * kTorsoCapLo;
      *b = base + f.up * kTorsoCapHi;
      return;
    }
  }
}

// Closest points between segments p1-q1 and p2-q2 (Ericson, RTCD 5.1.9).
void ClosestSegments(const glm::vec3& p1, const glm::vec3& q1, const glm::vec3& p2,
                     const glm::vec3& q2, float* s, float* t) {
  const glm::vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const float a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
  if (a <= 1e-10f && e <= 1e-10f) { *s = *t = 0.0f; return; }
  if (a <= 1e-10f) { *s = 0.0f; *t = glm::clamp(f / e, 0.0f, 1.0f); return; }
  const float c = glm::dot(d1, r);
  if (e <= 1e-10f) { *t = 0.0f; *s = glm::clamp(-c / a, 0.0f, 1.0f); return; }
  const float b = glm::dot(d1, d2), denom = a * e - b * b;
  *s = denom > 1e-10f ? glm::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
  *t = (b * *s + f) / e;
  if (*t < 0.0f) { *t = 0.0f; *s = glm::clamp(-c / a, 0.0f, 1.0f); }
  else if (*t > 1.0f) { *t = 1.0f; *s = glm::clamp((b - c) / a, 0.0f, 1.0f); }
}

// How far volumes i and j overlap in `p` (0 = apart), and the unit direction
// from j to i.
float VolumeOverlap(int i, int j, const RagdollPose& p, const TorsoFrame& f, float* si, float* sj,
                    glm::vec3* dir) {
  glm::vec3 a1, b1, a2, b2;
  VolumeEnds(kVolumes[i], p, f, &a1, &b1);
  VolumeEnds(kVolumes[j], p, f, &a2, &b2);
  ClosestSegments(a1, b1, a2, b2, si, sj);
  const glm::vec3 d = (a1 + (b1 - a1) * *si) - (a2 + (b2 - a2) * *sj);
  const float len = glm::length(d);
  *dir = len > 1e-6f ? d / len : glm::vec3(0.0f);
  return std::max(0.0f, kVolumes[i].radius + kVolumes[j].radius - len);
}

// Moves the point at parameter `s` of volume `v` by `delta`.
void MoveVolume(const VolumeDef& v, float s, const glm::vec3& delta, RagdollPose& p) {
  if (v.kind == VolumeKind::Torso) {
    for (const int j : kTorsoJoints) p[j] += delta;
    return;
  }
  if (v.a == v.b) {
    p[v.a] += delta;
    return;
  }
  const float t = s;
  const float u = 1.0f - t;
  const float k = 1.0f / (u * u + t * t);
  p[v.a] += delta * (u * k);
  p[v.b] += delta * (t * k);
}

bool SharesJoint(int i, int j) {
  auto joints = [](int v, int out[6]) {
    const VolumeDef& d = kVolumes[v];
    if (d.kind == VolumeKind::Torso) {
      for (int k = 0; k < 6; ++k) out[k] = kTorsoJoints[k];
      return 6;
    }
    out[0] = d.a;
    out[1] = d.b;
    return d.a == d.b ? 1 : 2;
  };
  int a[6], b[6];
  const int na = joints(i, a), nb = joints(j, b);
  for (int x = 0; x < na; ++x)
    for (int y = 0; y < nb; ++y)
      if (a[x] == b[y]) return true;
  return false;
}

constexpr float kHeadArmRadius = 0.22f;

const std::vector<RagdollVolumePair>& SelfPairs() {
  static const std::vector<RagdollVolumePair> pairs = [] {
    const RagdollPose bind = JointPositions(FigureBindPose().World());
    const TorsoFrame f = FrameOf(bind);
    std::vector<RagdollVolumePair> out;
    for (int i = 0; i < kVolCount; ++i) {
      for (int j = i + 1; j < kVolCount; ++j) {
        const bool torsoI = kVolumes[i].kind == VolumeKind::Torso;
        const bool torsoJ = kVolumes[j].kind == VolumeKind::Torso;
        if (torsoI && torsoJ) continue;  // One body part.
        // The elbow/knee balls stand in for their bone against the torso only.
        const bool ballI = i >= kVolElbowL, ballJ = j >= kVolElbowL;
        if ((ballI || ballJ) && !(torsoI || torsoJ)) continue;
        // The head sits on the torso through the neck, whose limits keep it
        // out of the chest.
        if ((i == kVolHead && torsoJ) || (j == kVolHead && torsoI)) continue;
        if (SharesJoint(i, j)) continue;
        float si, sj;
        glm::vec3 dir;
        float slack = VolumeOverlap(i, j, bind, f, &si, &sj, &dir);
        // Against the arms the head collides as its core (kHeadArmRadius),
        // not the full drawn sphere: a head propped on its forearm by the
        // whole sphere sits beyond the neck's range, and the neck limit and
        // the contact then push each other round every step -- the body
        // crawls across the floor and never sleeps.
        if (i == kVolHead && j >= kVolUpperArmL && j <= kVolForearmR) {
          slack = std::max(slack, kVolumes[kVolHead].radius - kHeadArmRadius);
        }
        out.push_back({i, j, slack});
      }
    }
    return out;
  }();
  return pairs;
}

// Pushes every overlapping pair apart (beyond its allowance), split by mass.
// While a pair is still easing out of an overlap it started in, the push is
// position only (prev moves along): the part is slid out, not thrown.
void SolveSelfCollision(RagdollPose& pos, RagdollPose& prev, const std::vector<float>& allowance,
                        const std::array<glm::vec3, kRagJointCount>& wallNormal) {
  // A part braced on a wall does not give (as for the limits): the other
  // part takes the whole push.
  const auto braced = [&](const VolumeDef& v) {
    if (v.kind == VolumeKind::Torso) return false;
    return wallNormal[v.a] != glm::vec3(0.0f) || wallNormal[v.b] != glm::vec3(0.0f);
  };
  constexpr float kMaxSelfPush = 0.015f;  // Per pair per pass (as the wall push-out, kMaxPushPerIter).
  const std::vector<RagdollVolumePair>& pairs = SelfPairs();
  // The torso frame and a bounding sphere per volume, refreshed only after a
  // push moves the pose (most pairs are apart).
  TorsoFrame f;
  std::array<glm::vec3, kVolCount> centre;
  std::array<float, kVolCount> reach;
  bool stale = true;
  const auto refresh = [&] {
    f = FrameOf(pos);
    for (int v = 0; v < kVolCount; ++v) {
      glm::vec3 a, b;
      VolumeEnds(kVolumes[v], pos, f, &a, &b);
      centre[v] = (a + b) * 0.5f;
      reach[v] = glm::length(b - a) * 0.5f + kVolumes[v].radius;
    }
    stale = false;
  };
  for (size_t k = 0; k < pairs.size(); ++k) {
    const int i = pairs[k].p, j = pairs[k].q;
    if (stale) refresh();
    // Clearly apart (with margin, so the exact test below would agree).
    if (glm::length(centre[i] - centre[j]) > reach[i] + reach[j] + 1e-3f) continue;
    float si, sj;
    glm::vec3 dir;
    const float overlap = VolumeOverlap(i, j, pos, f, &si, &sj, &dir);
    const float push = std::min(overlap - allowance[k], kMaxSelfPush);
    if (push <= 0.0f) continue;
    if (dir == glm::vec3(0.0f)) {
      // Axes crossing: separate along last step's offset, else sideways.
      float a, b;
      VolumeOverlap(i, j, prev, FrameOf(prev), &a, &b, &dir);
      if (dir == glm::vec3(0.0f)) dir = f.right;
    }
    bool bi = braced(kVolumes[i]), bj = braced(kVolumes[j]);
    if (bi && bj) {
      // Both pinned to a wall (an arm between the head and the wall): they
      // part along the wall, never into it.
      const VolumeDef& v = kVolumes[i];
      const glm::vec3 n = wallNormal[v.a] != glm::vec3(0.0f) ? wallNormal[v.a] : wallNormal[v.b];
      dir -= glm::dot(dir, n) * n;
      const float len = glm::length(dir);
      if (len < 0.3f) continue;
      dir /= len;
      bi = bj = false;
    }
    const float mi = bi ? 1e6f : kVolumes[i].mass, mj = bj ? 1e6f : kVolumes[j].mass;
    const glm::vec3 di = dir * (push * mj / (mi + mj)), dj = -dir * (push * mi / (mi + mj));
    // Only the share of the push that undoes this step's approach may turn
    // into (separating) velocity; the rest -- an overlap the parts started
    // in, or one other constraints pressed them into (a limb between the
    // torso and the floor) -- is position only, or resting contact jitters.
    float still = push;
    if (allowance[k] <= pairs[k].slack) {
      glm::vec3 a1, b1, a2, b2, pa1, pb1, pa2, pb2;
      const TorsoFrame fp = FrameOf(prev);
      VolumeEnds(kVolumes[i], pos, f, &a1, &b1);
      VolumeEnds(kVolumes[j], pos, f, &a2, &b2);
      VolumeEnds(kVolumes[i], prev, fp, &pa1, &pb1);
      VolumeEnds(kVolumes[j], prev, fp, &pa2, &pb2);
      const glm::vec3 rel = (glm::mix(a1, b1, si) - glm::mix(pa1, pb1, si)) -
                            (glm::mix(a2, b2, sj) - glm::mix(pa2, pb2, sj));
      still = std::max(0.0f, push - std::max(0.0f, -glm::dot(rel, dir)));
    }
    MoveVolume(kVolumes[i], si, di, pos);
    MoveVolume(kVolumes[j], sj, dj, pos);
    stale = true;
    if (still > 0.0f) {
      const float share = still / push;
      MoveVolume(kVolumes[i], si, di * share, prev);
      MoveVolume(kVolumes[j], sj, dj * share, prev);
    }
  }
}

struct Trajectory {
  int id = 0;
  glm::vec3 position{0.0f};
  float yaw = 0.0f;
  glm::vec3 axis{0.0f};
  glm::vec3 momentum{0.0f};
  Unit anim;  // Only the animation fields that set the starting pose are compared.
  std::vector<Unit::KnockdownImpact> impacts;
  unsigned long stamp = 0;
  std::vector<RagdollPose> frames;  // Up to kRagdollSteps + 1 entries.
  std::vector<RagdollGun> guns;     // Same length as frames.
};

bool SameAnimation(const Unit& a, const Unit& b) {
  return a.walkPhase == b.walkPhase && a.walkBlend == b.walkBlend &&
         a.climbBlend == b.climbBlend && a.traversal.link.kind == b.traversal.link.kind &&
         a.traversal.phase == b.traversal.phase &&
         a.turnLag == b.turnLag &&
         a.coverBlend == b.coverBlend && a.coverKind == b.coverKind && a.coverYaw == b.coverYaw &&
         a.facingPitch == b.facingPitch && a.peekElapsed == b.peekElapsed &&
         a.peekYaw == b.peekYaw && a.peekLean == b.peekLean && a.peekLegYaw == b.peekLegYaw &&
         a.peekWallYaw == b.peekWallYaw &&
         a.idleElapsed == b.idleElapsed && a.shootElapsed == b.shootElapsed &&
         a.shootAimYaw == b.shootAimYaw && a.grabElapsed == b.grabElapsed && a.throwElapsed == b.throwElapsed &&
         a.knockdownRideTravel == b.knockdownRideTravel &&
         a.rideTravel == b.rideTravel && a.rideLength == b.rideLength &&
         a.rideSlope == b.rideSlope && a.weapon == b.weapon;
}

bool SameImpacts(const std::vector<Unit::KnockdownImpact>& a,
                 const std::vector<Unit::KnockdownImpact>& b) {
  return a.size() == b.size() &&
         std::equal(a.begin(), a.end(), b.begin(), [](const auto& x, const auto& y) {
           return x.at == y.at && x.axis == y.axis;
         });
}

bool SameKey(const Trajectory& t, const Unit& u) {
  return t.id == u.id && t.position == u.position && t.yaw == u.facingYaw &&
         t.axis == u.knockdownAxis && t.momentum == u.knockdownVelocity && t.anim.knockdownDrop == u.knockdownDrop && SameAnimation(t.anim, u) &&
         SameImpacts(t.impacts, u.knockdownImpacts);
}

Trajectory Simulate(const Unit& unit) {
  Trajectory traj;
  traj.id = unit.id;
  traj.position = unit.position;
  traj.yaw = unit.facingYaw;
  traj.axis = unit.knockdownAxis;
  traj.momentum = unit.knockdownVelocity;
  traj.anim = unit;
  traj.impacts = unit.knockdownImpacts;

  // KnockDown() stores axis = up x dir, so the shot direction is (-axis.z, axis.x).
  const auto shotDir = [&unit](const glm::vec3& axis) {
    const glm::vec3 d(-axis.z, 0.0f, axis.x);
    return glm::length(d) < 1e-4f ? unit.FacingDirection() : glm::normalize(d);
  };
  // Vary the strength along the hit line so neighbours do not fall
  // identically.  Do not add a sideways component here: there is no lateral
  // force in the replicated hit state, and doing so made a body drift (and
  // appear to snap) across the shot line as the fall played out.
  const float impactScale =
      1.0f + 0.12f * std::sin(static_cast<float>(unit.id) * 12.9898f);

  // A blast victim's axis is longer than 1 (1 + push, see game/BlastModel.h): it is thrown with
  // the same away+up velocity a debris chunk gets at that push, instead of a bullet's shove.
  const auto launchVelocity = [&](const glm::vec3& axis, const glm::vec3& d) {
    if (glm::length(axis) > 1.0f + 1e-3f) {
      return tactics::BlastVelocity(d, tactics::PushFromAxisLength(glm::length(axis)),
                                    0.5f + 0.5f * impactScale);
    }
    return d * (kLaunchSpeed * impactScale) + glm::vec3(0.0f, kLaunchLift, 0.0f);
  };
  const glm::vec3 dir = shotDir(unit.knockdownAxis);
  const glm::vec3 side(-dir.z, 0.0f, dir.x);
  // Start from the pose the figure was actually in when it was hit (the
  // animation state is frozen from then on), not a neutral stand.
  const BoneMatrices start = AnimatedFigurePose(unit).World();
  RagdollPose pos = JointPositions(start), prev;
  for (int i = 0; i < kRagJointCount; ++i) {
    const glm::vec3 v =
        launchVelocity(unit.knockdownAxis, dir) * kLaunchWeight[i] + unit.knockdownVelocity;
    prev[i] = pos[i] - v * kRagdollStep;
  }
  // The living pose may reach into a rail (a figure leaning on a parapet
  // rests its arms in it): clear the body's capsules of the rails before the
  // first frame, keeping each joint's launch velocity (#522).
  for (int it = 0; it < kConstraintIterations; ++it) {
    for (const BodyCapsule& cap : kBodyCapsules) {
      const glm::vec3 a0 = pos[cap.a], b0 = pos[cap.b];
      float wa = 0.0f, wb = 0.0f;
      PushCapsuleOutOfRails(pos[cap.a], pos[cap.b], a0, b0, cap.radius, &wa, &wb);
      prev[cap.a] += pos[cap.a] - a0;
      if (cap.b != cap.a) prev[cap.b] += pos[cap.b] - b0;
    }
  }
  traj.frames.reserve(kRagdollSteps + 1);
  traj.frames.push_back(pos);

  // Joint limits and self-collision (#558) start from the pose as drawn: a
  // joint already past a limit, or parts already overlapping deeper than in
  // the bind pose, are eased back over the first steps instead of snapped.
  const std::vector<LimitDef>& limits = Limits();
  std::vector<float> startAngle(limits.size());
  {
    const TorsoFrame f = FrameOf(pos);
    glm::vec3 axis;
    for (size_t i = 0; i < limits.size(); ++i) startAngle[i] = MeasureLimit(limits[i], pos, f, &axis);
  }
  std::vector<LimitRange> range(limits.size());
  const std::vector<RagdollVolumePair>& selfPairs = SelfPairs();
  std::vector<float> startOverlap(selfPairs.size()), allowance(selfPairs.size());
  {
    const TorsoFrame f = FrameOf(pos);
    for (size_t k = 0; k < selfPairs.size(); ++k) {
      float si, sj;
      glm::vec3 dir;
      startOverlap[k] = VolumeOverlap(selfPairs[k].p, selfPairs[k].q, pos, f, &si, &sj, &dir);
    }
  }
  const auto easeIn = [&](int step) {
    const float t = static_cast<float>(step + 1) * kRagdollStep;
    for (size_t i = 0; i < limits.size(); ++i) {
      range[i].lo = std::min(limits[i].lo, startAngle[i] + kLimitRelax * t);
      range[i].hi = std::max(limits[i].hi, startAngle[i] - kLimitRelax * t);
    }
    for (size_t k = 0; k < selfPairs.size(); ++k) {
      allowance[k] = std::max(selfPairs[k].slack, startOverlap[k] - kRagdollSelfSlackDecay * t);
    }
  };

  // A released gun inherits the animated grip and the hand velocity.
  const bool drops = DropsWeapon(unit.id);
  glm::vec3 gunPos(start[Weapon][3]);
  glm::vec3 gunVel = (pos[kRagHandR] - prev[kRagHandR]) / kRagdollStep;
  glm::vec3 gunSpin(0.0f);
  glm::quat gunRot = glm::quat_cast(start[Weapon]);
  {
    // Tumble about the sideways axis (barrel flips over), plus a little yaw.
    const float s = std::sin(static_cast<float>(unit.id) * 7.531f);
    gunSpin = side * (kGunSpin * (0.5f + 0.5f * std::fabs(s)) * (s < 0 ? -1.0f : 1.0f)) +
              glm::vec3(0.0f, 0.7f * std::sin(static_cast<float>(unit.id) * 12.9898f), 0.0f);
    gunVel += dir * 0.8f + glm::vec3(0.0f, 0.6f, 0.0f);
  }
  bool gunAsleep = false;
  int gunSettling = 0;
  auto gunFrame = [&]() { return RagdollGun{drops, gunPos, gunRot}; };
  traj.guns.reserve(kRagdollSteps + 1);
  traj.guns.push_back(gunFrame());

  // A figure shot while standing on top of an obstacle falls to the real
  // ground (y = 0); otherwise the ground is wherever it was standing.
  float groundY = unit.position.y - unit.knockdownDrop;
  for (size_t i = 0; i < Colliders().size(); ++i) {
    const tactics::AABB& b = Colliders()[i];
    glm::vec2 n;
    if (unit.position.x >= b.min.x && unit.position.x <= b.max.x && unit.position.z >= b.min.z &&
        unit.position.z <= b.max.z && std::fabs(unit.position.y - b.max.y) < 0.15f &&
        ColliderDistance(i, glm::vec2(unit.position.x, unit.position.z), &n) <= 0.0f) {
      groundY = 0.0f;
    }
  }
  // Likewise a figure on a ramp or deck: the surface is a floor (FloorAt),
  // not the flat ground the body lands on past its edge.
  for (const Walkable& w : Surfaces()) {
    if (tactics::SurfaceContainsXZ(w.surface, unit.position.x, unit.position.z) &&
        std::fabs(unit.position.y -
                  tactics::SurfaceHeightAt(w.surface, unit.position.x, unit.position.z)) < 0.15f) {
      groundY = 0.0f;
    }
  }
  // Killed in mid-crossing: nothing is underfoot, so only the real floor
  // (and whatever FloorAt finds below) catches the body.
  if (unit.traversal.Active()) groundY = 0.0f;
  int still = 0;
  std::array<bool, kRagJointCount> onFloor{};
  // Each joint's wall contact normal from the latest constraint pass (zero
  // when free); carried across steps so the first pass knows it too.
  std::array<glm::vec3, kRagJointCount> wallNormal{};
  // Later hits on the falling body, in time order, applied as extra shoves.
  std::vector<Unit::KnockdownImpact> impacts = unit.knockdownImpacts;
  std::stable_sort(impacts.begin(), impacts.end(),
                   [](const auto& a, const auto& b) { return a.at < b.at; });
  size_t nextImpact = 0;
  // Run until body and (dropped) gun are at rest, up to the cap: a fall from
  // an obstacle top takes a while.
  for (int step = 0; step < kMaxSimSteps; ++step) {
    while (nextImpact < impacts.size() &&
           std::lround(impacts[nextImpact].at / kRagdollStep) <= step) {
      const glm::vec3 hitDir = shotDir(impacts[nextImpact].axis);
      const glm::vec3 hitV = launchVelocity(impacts[nextImpact].axis, hitDir);
      for (int i = 0; i < kRagJointCount; ++i) {
        prev[i] -= hitV * kLaunchWeight[i] * kRagdollStep;
        const glm::vec3 stepV = pos[i] - prev[i];
        const float len = glm::length(stepV);
        const float maxLen = kMaxShoveSpeed * kRagdollStep;
        if (!(len <= maxLen)) prev[i] = pos[i] - (len > 0.0f ? stepV * (maxLen / len) : stepV);
      }
      if (drops) {
        gunVel += hitDir * 0.8f + glm::vec3(0.0f, 0.6f, 0.0f);
        const float gl = glm::length(gunVel);
        if (gl > kMaxGunSpeed) gunVel *= kMaxGunSpeed / gl;
        gunAsleep = false;
        gunSettling = 0;
      }
      still = 0;
      ++nextImpact;
    }
    if (still >= kSleepSteps && (!drops || gunAsleep) && nextImpact >= impacts.size()) break;
    if (drops && !gunAsleep) {
      gunVel.y -= kGravity * kRagdollStep;
      const float gunRefY = gunPos.y;
      gunPos += gunVel * kRagdollStep;
      {
        glm::vec3 n = PushOutOfWalls(gunPos, gunRefY, 0.15f);
        float wa = 0.0f, wb = 0.0f;
        const glm::vec3 rn = PushCapsuleOutOfRails(gunPos, gunPos, gunPos - gunVel * kRagdollStep,
                                                   gunPos - gunVel * kRagdollStep, 0.15f, &wa, &wb);
        if (rn != glm::vec3(0.0f)) n = rn;
        const float into = glm::dot(gunVel, n);
        if (into < 0.0f) gunVel -= (1.0f + kGunRestitution) * into * n;
      }
      const glm::quat dq = glm::quat(0.0f, gunSpin.x * kRagdollStep, gunSpin.y * kRagdollStep,
                                   gunSpin.z * kRagdollStep) * gunRot;
      gunRot = glm::normalize(glm::quat(gunRot.w + 0.5f * dq.w, gunRot.x + 0.5f * dq.x,
                                        gunRot.y + 0.5f * dq.y, gunRot.z + 0.5f * dq.z));
      const glm::mat3 R = glm::mat3_cast(gunRot);
      const glm::vec3 centre = gunPos + R * ((kGunLo + kGunHi) * 0.5f);
      bool touched = false;
      for (int c = 0; c < 8; ++c) {
        const glm::vec3 local((c & 1) ? kGunHi.x : kGunLo.x, (c & 2) ? kGunHi.y : kGunLo.y,
                              (c & 4) ? kGunHi.z : kGunLo.z);
        const glm::vec3 corner = gunPos + R * local;
        const float pen = FloorAt(corner.x, corner.z, gunRefY, 0.0f, groundY) - corner.y;
        if (pen <= 0.0f) continue;
        gunPos.y += pen;
        const glm::vec3 r = corner - centre;
        const glm::vec3 cv = gunVel + glm::cross(gunSpin, r);
        if (cv.y < 0.0f) {
          const glm::vec3 rn = glm::cross(r, glm::vec3(0.0f, 1.0f, 0.0f));
          // No restitution for gentle contacts, or a resting gun micro-bounces
          // (gravity alone adds ~0.23 per step) and never settles on a slope.
          const float e = cv.y > -kGunRestSpeed ? 0.0f : kGunRestitution;
          const float j =
              -(1.0f + e) * cv.y / (1.0f + glm::dot(rn, rn) / kGunInertia);
          gunVel.y += j;
          gunSpin += glm::cross(r, glm::vec3(0.0f, j, 0.0f)) / kGunInertia;
        }
        touched = true;
      }
      if (touched) {
        gunVel.x *= kGunFriction;
        gunVel.z *= kGunFriction;
        gunSpin *= kGunSpinDamping;
        const bool slow =
            glm::length(gunVel) < kGunSettleSpeed && glm::length(gunSpin) < kGunSettleSpin;
        gunSettling = slow ? gunSettling + 1 : 0;
        if (gunSettling >= kGunSettleSteps) {
          gunAsleep = true;
          gunVel = glm::vec3(0.0f);
          gunSpin = glm::vec3(0.0f);
        }
      }
    }
    if (still >= kSleepSteps) {  // Asleep: hold the pose while the gun settles.
      traj.frames.push_back(pos);
      traj.guns.push_back(gunFrame());
      continue;
    }
    // Static friction: a joint resting on the floor and barely sliding holds
    // its place this step. The limits and self-collision can disagree with
    // the floor at rest (a head resting on its own forearm at full neck
    // extension); without this the solver settles that by sliding the whole
    // body a little every step, and it never comes to rest.
    std::array<bool, kRagJointCount> stick{};
    std::array<glm::vec2, kRagJointCount> anchor{};
    for (int i = 0; i < kRagJointCount; ++i) {
      const glm::vec2 slide(pos[i].x - prev[i].x, pos[i].z - prev[i].z);
      stick[i] = onFloor[i] && glm::length(slide) < kStaticSpeed * kRagdollStep;
      anchor[i] = glm::vec2(pos[i].x, pos[i].z);
    }
    for (int i = 0; i < kRagJointCount; ++i) {
      const glm::vec3 vel = (pos[i] - prev[i]) * kAirDamping;
      prev[i] = pos[i];
      pos[i] += vel + glm::vec3(0.0f, -kGravity, 0.0f) * (kRagdollStep * kRagdollStep);
    }
    easeIn(step);
    for (int it = 0; it < kConstraintIterations; ++it) {
      for (const Link& l : Links()) {
        glm::vec3 d = pos[l.b] - pos[l.a];
        const float len = glm::length(d);
        if (len < 1e-6f) continue;
        const float diff = (len - l.rest) / len * 0.5f;
        pos[l.a] += d * diff;
        pos[l.b] -= d * diff;
      }
      ProjectLimits(pos, prev, range);
      SolveSelfCollision(pos, prev, allowance, wallNormal);
      // Rails collide with the body's capsules, not its joints (#522).
      std::array<bool, kRagJointCount> onRail{};
      for (const BodyCapsule& cap : kBodyCapsules) {
        float wa = 0.0f, wb = 0.0f;
        const glm::vec3 rn = PushCapsuleOutOfRails(pos[cap.a], pos[cap.b], prev[cap.a],
                                                   prev[cap.b], cap.radius, &wa, &wb);
        if (rn == glm::vec3(0.0f)) continue;
        // Kill the velocity into the rail at each moved end; one resting on
        // its top (draped over a parapet) also takes floor friction.
        const int ends[2] = {cap.a, cap.b};
        const float w[2] = {wa, wb};
        for (int e = 0; e < (cap.a == cap.b ? 1 : 2); ++e) {
          if (w[e] <= 0.0f) continue;
          const int j = ends[e];
          const float into = glm::dot(pos[j] - prev[j], rn);
          if (into < 0.0f) prev[j] += into * rn * w[e];
          if (rn.y > 0.5f) onRail[j] = true;
        }
      }
      for (int i = 0; i < kRagJointCount; ++i) {
        const float r = kGroundOffset[i];
        const float refY = prev[i].y;
        const glm::vec3 n = PushOutOfWalls(pos[i], refY, r);
        wallNormal[i] = n;
        if (n != glm::vec3(0.0f)) {
          // Kill the velocity into the wall (Verlet: move prev onto pos along n).
          const float into = glm::dot(pos[i] - prev[i], n);
          if (into < 0.0f) prev[i] += into * n;
        }
        const glm::vec3 fn = PushOutOfFigures(pos[i], r);
        if (fn != glm::vec3(0.0f)) {
          const glm::vec3 fnn = glm::normalize(fn);
          const float into = glm::dot(pos[i] - prev[i], fnn);
          if (into < 0.0f) prev[i] += into * fnn;
        }
        const float floorY = FloorAt(pos[i].x, pos[i].z, refY, r, groundY) + r;
        if (pos[i].y < floorY) pos[i].y = floorY;
        const bool onGround = pos[i].y <= floorY + 1e-3f;
        if (stick[i] && onGround) {
          // Static friction has a limit: pushed further than this within a
          // step (a limb swung by a joint stop, a shove), the joint slides.
          if (glm::length(glm::vec2(pos[i].x, pos[i].z) - anchor[i]) < kStickBreak) {
            pos[i].x = anchor[i].x;
            pos[i].z = anchor[i].y;
          } else {
            stick[i] = false;
          }
        }
        onFloor[i] = onGround || onRail[i];
      }
    }
    DampLimits(pos, prev, range);
    for (int i = 0; i < kRagJointCount; ++i) {
      // The brake turned velocities; keep a joint against a wall from
      // being turned back into it.
      if (wallNormal[i] == glm::vec3(0.0f)) continue;
      const float into = glm::dot(pos[i] - prev[i], wallNormal[i]);
      if (into < 0.0f) prev[i] += into * wallNormal[i];
    }
    float maxSpeed = 0.0f;
    for (int i = 0; i < kRagJointCount; ++i) {
      // Safety cap: no joint may move further than this in one step.
      const glm::vec3 step = pos[i] - prev[i];
      const float stepLen = glm::length(step);
      if (stepLen > kMaxJointStep) prev[i] = pos[i] - step * (kMaxJointStep / stepLen);
      if (onFloor[i]) {
        // Resting on the ground: bleed off horizontal motion (friction).
        prev[i].x = pos[i].x - (pos[i].x - prev[i].x) * kGroundFriction;
        prev[i].z = pos[i].z - (pos[i].z - prev[i].z) * kGroundFriction;
      }
      maxSpeed = std::max(maxSpeed, glm::length(pos[i] - prev[i]) / kRagdollStep);
    }
    still = maxSpeed < kSleepSpeed ? still + 1 : 0;
    traj.frames.push_back(pos);
    traj.guns.push_back(gunFrame());
  }
  return traj;
}

}  // namespace

namespace {
std::vector<Trajectory>& Cache() {
  static std::vector<Trajectory> cache;
  return cache;
}
bool& KeepInFlight() {
  static bool keep = false;
  return keep;
}
// Collider set changed: drop cached falls, unless the change is an in-match
// world change (SetRagdollKeepInFlight), where each fall keeps the colliders
// it was simulated with and only new/evicted falls see the new world.
void OnCollidersChanged() {
  if (!KeepInFlight()) Cache().clear();
}
}  // namespace

void SetRagdollKeepInFlight(bool keep) { KeepInFlight() = keep; }

void SetRagdollObstacles(const std::vector<tactics::Obstacle>& obstacles) {
  std::vector<tactics::AABB> boxes;
  std::vector<std::vector<glm::vec2>> footprints;
  boxes.reserve(obstacles.size());
  footprints.reserve(obstacles.size());
  for (const tactics::Obstacle& o : obstacles) {
    boxes.push_back(o.bounds);
    footprints.push_back(o.footprint);
  }
  std::vector<tactics::AABB>& cur = Colliders();
  const bool same = boxes.size() == cur.size() &&
                    std::equal(boxes.begin(), boxes.end(), cur.begin(),
                               [](const tactics::AABB& a, const tactics::AABB& b) {
                                 return a.min == b.min && a.max == b.max;
                               }) &&
                    footprints == Footprints();
  if (same) return;
  cur = std::move(boxes);
  Footprints() = std::move(footprints);
  Grid().Build(cur);
  OnCollidersChanged();
}

void SetRagdollFigures(const std::vector<RagdollFigureCollider>& figures) {
  Figures() = figures;
}

void SetRagdollRails(const std::vector<tactics::MassingDetail>& massing) {
  std::vector<RailCollider> rails;
  for (const tactics::MassingDetail& d : massing) {
    // Roof parapets (issue #514) are walls a body at the roof edge falls
    // against. Other massing stays out: roof fixtures are knee-high clutter,
    // a bulkhead's walls are already obstacles and its cap is overhead,
    // awnings and pier caps hang over the street.
    const bool collides = d.kind == tactics::MassingDetail::Kind::DeckRail ||
                          d.kind == tactics::MassingDetail::Kind::Parapet;
    if (!collides || d.dead || d.footprint.size() < 3) continue;
    rails.push_back({d.footprint, d.y0, d.y1});
  }
  std::vector<RailCollider>& cur = Rails();
  const bool same = rails.size() == cur.size() &&
                    std::equal(rails.begin(), rails.end(), cur.begin(),
                               [](const RailCollider& a, const RailCollider& b) {
                                 return a.footprint == b.footprint && a.yLo == b.yLo &&
                                        a.yHi == b.yHi;
                               });
  if (same) return;
  cur = std::move(rails);
  std::vector<tactics::AABB> bounds;
  bounds.reserve(cur.size());
  for (const RailCollider& rail : cur) {
    tactics::AABB b;
    b.min = glm::vec3(rail.footprint[0].x, rail.yLo, rail.footprint[0].y);
    b.max = glm::vec3(rail.footprint[0].x, rail.yHi, rail.footprint[0].y);
    for (const glm::vec2& q : rail.footprint) {
      b.min = glm::min(b.min, glm::vec3(q.x, rail.yLo, q.y));
      b.max = glm::max(b.max, glm::vec3(q.x, rail.yHi, q.y));
    }
    bounds.push_back(b);
  }
  RailGrid().Build(bounds);
  OnCollidersChanged();
}

void SetRagdollGround(const std::vector<tactics::WalkSurface>& surfaces,
                      const tactics::HeightField& terrain) {
  std::vector<Walkable>& cur = Surfaces();
  const bool same =
      surfaces.size() == cur.size() && terrain.heights == Terrain().heights &&
      terrain.nx == Terrain().nx && terrain.nz == Terrain().nz &&
      terrain.minX == Terrain().minX && terrain.minZ == Terrain().minZ &&
      terrain.step == Terrain().step &&
      std::equal(surfaces.begin(), surfaces.end(), cur.begin(),
                 [](const tactics::WalkSurface& a, const Walkable& b) {
                   return a.vertices == b.surface.vertices;
                 });
  if (same) return;
  cur.clear();
  for (const tactics::WalkSurface& surface : surfaces) {
    if (surface.vertices.empty()) continue;
    Walkable w{surface, glm::vec2(surface.vertices[0].x, surface.vertices[0].z), {}};
    w.hi = w.lo;
    for (const glm::vec3& v : surface.vertices) {
      w.lo = glm::min(w.lo, glm::vec2(v.x, v.z));
      w.hi = glm::max(w.hi, glm::vec2(v.x, v.z));
    }
    w.surface.neighbors.clear();
    w.surface.blockers.clear();
    cur.push_back(std::move(w));
  }
  Terrain() = terrain;
  OnCollidersChanged();
}

bool RagdollActive(const Unit& unit) { return !unit.alive && unit.knockdownElapsed >= 0.0f; }

namespace {

const Trajectory& CachedTrajectory(const Unit& unit) {
  // Small LRU cache of full trajectories, so the several draw passes per
  // frame share one simulation and the number of live ragdolls stays bounded
  // (an evicted one is simply re-simulated if it's drawn again).
  std::vector<Trajectory>& cache = Cache();
  static unsigned long clock = 0;
  Trajectory* hit = nullptr;
  for (Trajectory& t : cache) {
    if (SameKey(t, unit)) {
      hit = &t;
      break;
    }
  }
  if (!hit) {
    if (static_cast<int>(cache.size()) < kRagdollMaxCached) {
      cache.push_back(Simulate(unit));
      hit = &cache.back();
    } else {
      hit = &*std::min_element(cache.begin(), cache.end(),
                               [](const Trajectory& a, const Trajectory& b) {
                                 return a.stamp < b.stamp;
                               });
      *hit = Simulate(unit);
    }
  }
  hit->stamp = ++clock;
  return *hit;
}

}  // namespace

bool RagdollCached(const Unit& unit) {
  for (const Trajectory& t : Cache()) {
    if (SameKey(t, unit)) return true;
  }
  return false;
}

RagdollPose SampleRagdollStep(const Unit& unit, int step) {
  const std::vector<RagdollPose>& frames = CachedTrajectory(unit).frames;
  return frames[static_cast<size_t>(glm::clamp(step, 0, static_cast<int>(frames.size()) - 1))];
}

RagdollGun SampleRagdollGunStep(const Unit& unit, int step) {
  const std::vector<RagdollGun>& guns = CachedTrajectory(unit).guns;
  return guns[static_cast<size_t>(glm::clamp(step, 0, static_cast<int>(guns.size()) - 1))];
}

namespace {
int CurrentStep(const Unit& unit) {
  return static_cast<int>(std::lround(std::max(0.0f, unit.knockdownElapsed) / kRagdollStep));
}
}  // namespace

RagdollPose SampleRagdoll(const Unit& unit) { return SampleRagdollStep(unit, CurrentStep(unit)); }

int RagdollJointLimitCount() { return static_cast<int>(Limits().size()); }

RagdollJointLimit RagdollJointLimitInfo(int index) {
  const LimitDef& l = Limits()[static_cast<size_t>(index)];
  return {l.name, l.lo, l.hi, l.chain[0] >= 0};
}

float RagdollJointAngle(const RagdollPose& pose, int index) {
  glm::vec3 axis;
  return MeasureLimit(Limits()[static_cast<size_t>(index)], pose, FrameOf(pose), &axis);
}

int RagdollVolumeCount() { return kVolCount; }

RagdollVolume RagdollVolumeAt(const RagdollPose& pose, int index) {
  RagdollVolume v;
  VolumeEnds(kVolumes[index], pose, FrameOf(pose), &v.a, &v.b);
  v.radius = kVolumes[index].radius;
  return v;
}

const std::vector<RagdollVolumePair>& RagdollSelfCollisionPairs() { return SelfPairs(); }

RagdollGun SampleRagdollGun(const Unit& unit) {
  return SampleRagdollGunStep(unit, CurrentStep(unit));
}

}  // namespace gfx
