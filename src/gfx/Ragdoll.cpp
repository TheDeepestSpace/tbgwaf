#include "gfx/Ragdoll.h"
#include "game/BlastModel.h"

#include <algorithm>
#include <cmath>
#include <vector>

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
  // Later hits on the falling body, in time order, applied as extra shoves.
  std::vector<Unit::KnockdownImpact> impacts = unit.knockdownImpacts;
  std::stable_sort(impacts.begin(), impacts.end(),
                   [](const auto& a, const auto& b) { return a.at < b.at; });
  size_t nextImpact = 0;
  // Run until body and (dropped) gun are at rest, up to the cap: a fall from
  // an obstacle top takes a while.
  const int maxSteps = Terrain().HasWater()
      ? static_cast<int>(std::lround(tactics::constants::kWaterFallSeconds / kRagdollStep))
      : kMaxSimSteps;
  for (int step = 0; step < maxSteps; ++step) {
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
      if (gunPos.y < Terrain().waterLevel) {
        gunVel = glm::mix(gunVel, glm::vec3(0, -0.6f, 0), 0.24f);
        gunSpin *= 0.93f;
      } else {
        gunVel.y -= kGravity * kRagdollStep;
      }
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
    for (int i = 0; i < kRagJointCount; ++i) {
      const glm::vec3 delta = pos[i] - prev[i];
      prev[i] = pos[i];
      if (pos[i].y < Terrain().waterLevel) {
        // Submerged joints brake independently. Above-water limbs keep
        // tipping the body until it is fully immersed.
        pos[i] += glm::mix(delta, glm::vec3(0, -0.38f, 0) * kRagdollStep, 0.24f);
      } else {
        pos[i] += delta * kAirDamping + glm::vec3(0, -kGravity, 0) * (kRagdollStep * kRagdollStep);
      }
    }
    for (int it = 0; it < kConstraintIterations; ++it) {
      for (const Link& l : Links()) {
        glm::vec3 d = pos[l.b] - pos[l.a];
        const float len = glm::length(d);
        if (len < 1e-6f) continue;
        const float diff = (len - l.rest) / len * 0.5f;
        pos[l.a] += d * diff;
        pos[l.b] -= d * diff;
      }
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
        onFloor[i] = pos[i].y <= floorY + 1e-3f || onRail[i];
      }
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
      terrain.step == Terrain().step && terrain.waterLevel == Terrain().waterLevel &&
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

RagdollGun SampleRagdollGun(const Unit& unit) {
  return SampleRagdollGunStep(unit, CurrentStep(unit));
}

}  // namespace gfx
