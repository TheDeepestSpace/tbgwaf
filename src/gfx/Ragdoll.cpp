#include "gfx/Ragdoll.h"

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

// Standing pose in the figure frame (+X forward, +Y up, +Z right), matching
// the proportions in FigureRig.cpp.
const glm::vec3 kStanding[kRagJointCount] = {
    {0.0f, 1.375f, 0.0f},    // Head
    {0.0f, 1.0f, 0.0f},      // Neck
    {0.0f, 0.42f, 0.0f},     // Pelvis
    {0.0f, 0.93f, -0.30f},   // ShoulderL
    {0.0f, 0.93f, 0.30f},    // ShoulderR
    {0.0f, 0.67f, -0.33f},   // ElbowL
    {0.0f, 0.67f, 0.33f},    // ElbowR
    {0.0f, 0.44f, -0.33f},   // HandL
    {0.0f, 0.44f, 0.33f},    // HandR
    {0.0f, 0.42f, -0.16f},   // HipL
    {0.0f, 0.42f, 0.16f},    // HipR
    {0.0f, 0.20f, -0.16f},   // KneeL
    {0.0f, 0.20f, 0.16f},    // KneeR
    {0.0f, 0.0f, -0.16f},    // FootL
    {0.0f, 0.0f, 0.16f},     // FootR
};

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

// Pushes a point of radius `r` out of any deck rail it overlaps, back through
// the face on the side `prev` (its previous position) came from, so a thin
// rail can't be tunnelled through or the body popped out the far side.
// Returns the normal used (zero if none).
glm::vec3 PushOutOfRails(glm::vec3& p, const glm::vec3& prev, float r) {
  glm::vec3 normal(0.0f);
  // Generous margin: earlier rails may push p (each by up to r plus a rail's
  // thickness) before later ones are tested, as in a full scan.
  std::vector<int>& near = RailScratch();
  RailGrid().Query(p.x, p.z, r + 1.0f, &near);
  for (const int index : near) {
    const RailCollider& rail = Rails()[static_cast<size_t>(index)];
    if (p.y > rail.yHi + r || p.y < rail.yLo - r) continue;
    const size_t n = rail.footprint.size();
    // Signed distance (outside positive) of p and prev to each edge line.
    float maxP = -1e30f;
    float bestPrev = -1e30f;
    glm::vec2 bestN(0.0f);
    float bestD = 0.0f;  // Offset of the chosen edge line, from the origin.
    for (size_t i = 0; i < n; ++i) {
      const glm::vec2 a = rail.footprint[i], b = rail.footprint[(i + 1) % n];
      const glm::vec2 e = b - a;
      const float len = glm::length(e);
      if (len < 1e-6f) continue;
      const glm::vec2 en(e.y / len, -e.x / len);  // Outward for CCW.
      const float d = glm::dot(en, a);
      maxP = std::max(maxP, glm::dot(en, glm::vec2(p.x, p.z)) - d);
      const float dp = glm::dot(en, glm::vec2(prev.x, prev.z)) - d;
      if (dp > bestPrev) { bestPrev = dp; bestN = en; bestD = d; }
    }
    if (maxP >= r) continue;  // Clear of the rail (or beyond its end).
    const float dist = glm::dot(bestN, glm::vec2(p.x, p.z)) - bestD;
    const float push = r - dist;
    if (push <= 0.0f) continue;
    p.x += bestN.x * push;
    p.z += bestN.y * push;
    normal = glm::vec3(bestN.x, 0.0f, bestN.y);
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
    std::vector<Link> out;
    for (const auto& p : pairs) {
      out.push_back({p[0], p[1], glm::length(kStanding[p[0]] - kStanding[p[1]])});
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
  Unit anim;  // Only the animation fields that set the starting pose are compared.
  std::vector<Unit::KnockdownImpact> impacts;
  unsigned long stamp = 0;
  std::vector<RagdollPose> frames;  // Up to kRagdollSteps + 1 entries.
  std::vector<RagdollGun> guns;     // Same length as frames.
};

bool SameAnimation(const Unit& a, const Unit& b) {
  return a.walkPhase == b.walkPhase && a.walkBlend == b.walkBlend &&
         a.climbBlend == b.climbBlend &&
         a.idleElapsed == b.idleElapsed && a.shootElapsed == b.shootElapsed &&
         a.shootAimYaw == b.shootAimYaw && a.grabElapsed == b.grabElapsed && a.throwElapsed == b.throwElapsed &&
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
         t.axis == u.knockdownAxis && t.anim.knockdownDrop == u.knockdownDrop && SameAnimation(t.anim, u) &&
         SameImpacts(t.impacts, u.knockdownImpacts);
}

Trajectory Simulate(const Unit& unit) {
  Trajectory traj;
  traj.id = unit.id;
  traj.position = unit.position;
  traj.yaw = unit.facingYaw;
  traj.axis = unit.knockdownAxis;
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

  // A blast victim's axis is longer than 1 (see constants::kBlastAxisLength): a harder jolt than
  // a bullet, but still a tumble rather than a launch, so the lift grows far less than the speed.
  const auto blastness = [](const glm::vec3& axis) {
    return glm::clamp(glm::length(axis) - 1.0f, 0.0f, 1.0f) / (tactics::constants::kBlastAxisLength - 1.0f);
  };
  const auto launchVelocity = [&](const glm::vec3& axis, const glm::vec3& d) {
    const float b = blastness(axis);
    return d * (kLaunchSpeed * impactScale * (1.0f + 1.2f * b)) +
           glm::vec3(0.0f, kLaunchLift * (1.0f + 0.35f * b), 0.0f);
  };
  const glm::vec3 dir = shotDir(unit.knockdownAxis);
  const glm::vec3 side(-dir.z, 0.0f, dir.x);
  // Start from the pose the figure was actually in when it was hit (the
  // animation state is frozen from then on), not a neutral stand.
  RagdollPose pos = AnimatedPose(unit), prev;
  for (int i = 0; i < kRagJointCount; ++i) {
    const glm::vec3 v = launchVelocity(unit.knockdownAxis, dir) * kLaunchWeight[i];
    prev[i] = pos[i] - v * kRagdollStep;
  }
  traj.frames.reserve(kRagdollSteps + 1);
  traj.frames.push_back(pos);

  // Weapon: starts in the right hand (barrel along the forearm, as drawn
  // while held) and, if released, flies off with the hand's velocity.
  const bool drops = DropsWeapon(unit.id);
  glm::vec3 gunPos = pos[kRagHandR];
  glm::vec3 gunVel = (pos[kRagHandR] - prev[kRagHandR]) / kRagdollStep;
  glm::vec3 gunSpin(0.0f);
  glm::quat gunRot(1.0f, 0.0f, 0.0f, 0.0f);
  {
    glm::vec3 x = pos[kRagHandR] - pos[kRagElbowR];
    x = glm::length(x) > 1e-5f ? glm::normalize(x) : dir;
    glm::vec3 z = glm::cross(x, glm::vec3(0.0f, 1.0f, 0.0f));
    z = glm::length(z) < 1e-4f ? glm::vec3(0.0f, 0.0f, 1.0f) : glm::normalize(z);
    gunRot = glm::quat_cast(glm::mat3(x, glm::cross(z, x), z));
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
  int still = 0;
  std::array<bool, kRagJointCount> onFloor{};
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
        const glm::vec3 rn = PushOutOfRails(gunPos, gunPos - gunVel * kRagdollStep, 0.15f);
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
      const glm::vec3 vel = (pos[i] - prev[i]) * kAirDamping;
      prev[i] = pos[i];
      pos[i] += vel + glm::vec3(0.0f, -kGravity, 0.0f) * (kRagdollStep * kRagdollStep);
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
      for (int i = 0; i < kRagJointCount; ++i) {
        const float r = kGroundOffset[i];
        const float refY = prev[i].y;
        glm::vec3 n = PushOutOfWalls(pos[i], refY, r);
        const glm::vec3 rn = PushOutOfRails(pos[i], prev[i], r);
        if (rn != glm::vec3(0.0f)) n = rn;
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
        onFloor[i] = pos[i].y <= floorY + 1e-3f;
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
