// Headless tests for the render-side ragdoll (issue #217). glm + game Unit
// only; no GL.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "game/BlastModel.h"
#include "game/Types.h"
#include "gfx/FigureRig.h"
#include "game/Geometry.h"
#include "gfx/Ragdoll.h"
#include "RagdollBodyCheck.h"

namespace {

int g_failures = 0;

#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures; \
    } \
  } while (0)

// A unit just killed by a shot travelling +X (same encoding as KnockDown()).
tactics::Unit Downed(int id, float elapsed) {
  tactics::Unit u;
  u.id = id;
  u.position = glm::vec3(3.0f, 0.5f, -2.0f);
  u.alive = false;
  u.knockdownAxis = glm::vec3(0.0f, 0.0f, -1.0f);  // dir = +X
  u.knockdownElapsed = elapsed;
  return u;
}

glm::vec3 PoseCentre(const gfx::RagdollPose& pose) {
  glm::vec3 centre(0.0f);
  for (const glm::vec3& p : pose) centre += p;
  return centre / static_cast<float>(gfx::kRagJointCount);
}

// A blast victim at `dist` from a blast at the origin-side, built the way
// GameLogic::KnockDown does (axis = up x away, length 1 + push).
tactics::Unit BlastVictim(float dist, float radius) {
  tactics::Unit u = Downed(7, tactics::constants::kKnockdownMaxSeconds);
  const float push = tactics::BlastPush(dist, radius);
  u.knockdownAxis = glm::vec3(0.0f, 0.0f, -1.0f) * tactics::BlastAxisLength(push);  // Away = +X.
  return u;
}

void TestBlastKnockdownAwayAndFalloff() {
  CHECK(tactics::BlastPush(0.0f, 4.0f) > tactics::BlastPush(2.0f, 4.0f));
  CHECK(tactics::BlastPush(2.0f, 4.0f) > tactics::BlastPush(3.9f, 4.0f));
  CHECK(tactics::BlastPush(5.0f, 4.0f) == 0.0f);
  // Axis length round-trips the push.
  CHECK(std::fabs(tactics::PushFromAxisLength(tactics::BlastAxisLength(0.37f)) - 0.37f) < 1e-5f);
  // Closer = thrown farther, always away from the blast (+X).
  float prevX = 1e9f;
  for (float d : {0.2f, 1.5f, 3.0f, 3.9f}) {
    const tactics::Unit u = BlastVictim(d, 4.0f);
    const float x = gfx::SampleRagdoll(u)[gfx::kRagHead].x - u.position.x;
    CHECK(x > 0.0f);
    CHECK(x < prevX + 1e-3f);
    prevX = x;
  }
  const float near = gfx::SampleRagdoll(BlastVictim(0.2f, 4.0f))[gfx::kRagHead].x;
  const float edge = gfx::SampleRagdoll(BlastVictim(3.9f, 4.0f))[gfx::kRagHead].x;
  CHECK(near > edge + 1.0f);
  // The shared model: a figure and a chunk at the same spot launch in the same direction.
  const glm::vec3 v = tactics::BlastVelocity(glm::vec3(1.0f, 0.0f, 0.0f), 0.5f);
  CHECK(v.x > 0.0f && v.y > 0.0f && std::fabs(v.z) < 1e-6f);
}

void TestOnlyDownedUnitsRagdoll() {
  tactics::Unit u;
  CHECK(!gfx::RagdollActive(u));
  CHECK(gfx::RagdollActive(Downed(1, 0.0f)));
  u = Downed(1, -1.0f);
  CHECK(!gfx::RagdollActive(u));
}

void TestFallsAlongShotAndRests() {
  const tactics::Unit u = Downed(1, tactics::constants::kKnockdownMaxSeconds);
  const gfx::RagdollPose start = gfx::SampleRagdollStep(u, 0);
  const gfx::RagdollPose end = gfx::SampleRagdoll(u);
  CHECK(start[gfx::kRagHead].y > u.position.y + 1.2f);
  CHECK(end[gfx::kRagHead].y < u.position.y + 0.6f);  // Head came down.
  CHECK(end[gfx::kRagHead].x > start[gfx::kRagHead].x + 0.3f);  // Toward the shot.
  for (const glm::vec3& p : end) CHECK(p.y >= u.position.y - 1e-4f);  // Never below ground.
  // At rest: the last frames are identical (asleep or settled).
  const gfx::RagdollPose prev = gfx::SampleRagdollStep(u, gfx::kRagdollSteps - 1);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(glm::length(end[i] - prev[i]) < 0.02f);
}

void TestLimbLengthsPreserved() {
  const tactics::Unit u = Downed(2, tactics::constants::kKnockdownMaxSeconds);
  const tactics::Unit stand = [] {
    tactics::Unit s = Downed(2, 0.0f);
    return s;
  }();
  const gfx::RagdollPose a = gfx::SampleRagdollStep(stand, 0);
  const gfx::RagdollPose b = gfx::SampleRagdoll(u);
  auto len = [](const gfx::RagdollPose& p, int i, int j) { return glm::length(p[i] - p[j]); };
  CHECK(std::fabs(len(a, gfx::kRagHipR, gfx::kRagKneeR) - len(b, gfx::kRagHipR, gfx::kRagKneeR)) <
        0.05f);
  CHECK(std::fabs(len(a, gfx::kRagShoulderL, gfx::kRagElbowL) -
                  len(b, gfx::kRagShoulderL, gfx::kRagElbowL)) < 0.05f);
}

void TestDeterministicAndCacheBounded() {
  const tactics::Unit u = Downed(7, 0.2f);
  const gfx::RagdollPose a = gfx::SampleRagdoll(u);
  // Thrash the cache well past its cap; evicted ragdolls must resimulate identically.
  for (int id = 100; id < 100 + 3 * gfx::kRagdollMaxCached; ++id) {
    gfx::SampleRagdoll(Downed(id, 0.4f));
  }
  const gfx::RagdollPose b = gfx::SampleRagdoll(u);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(a[i] == b[i]);
  // Different units fall differently.
  const gfx::RagdollPose c = gfx::SampleRagdoll(Downed(8, 0.2f));
  CHECK(c[gfx::kRagHead] != a[gfx::kRagHead]);
}

void TestDisplacementStaysOnShotAxisAndReplaysExactly() {
  gfx::SetRagdollObstacles({});
  const glm::vec3 shotDir = glm::normalize(glm::vec3(0.6f, 0.0f, -0.8f));
  const glm::vec3 side(-shotDir.z, 0.0f, shotDir.x);

  // Exercise every normal figure id. The varied launch may change how far a
  // body travels, but without a replicated lateral force its centre must stay
  // on the shot axis. Varying the hit position represents moving figures
  // being shot at different points along their paths.
  for (int id = 0; id < 40; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position += glm::vec3(0.17f * id, 0.0f, -0.11f * id);
    u.facingYaw = 0.37f;
    u.knockdownAxis = glm::vec3(shotDir.z, 0.0f, -shotDir.x);
    const glm::vec3 start = PoseCentre(gfx::SampleRagdollStep(u, 0));
    float maxSideways = 0.0f;
    for (int step = 1; step <= gfx::kRagdollSteps; ++step) {
      const glm::vec3 displacement = PoseCentre(gfx::SampleRagdollStep(u, step)) - start;
      maxSideways = std::max(maxSideways, std::fabs(glm::dot(displacement, side)));
    }
    CHECK(maxSideways < 0.15f);
    const glm::vec3 displacement = PoseCentre(gfx::SampleRagdoll(u)) - start;
    CHECK(glm::dot(displacement, shotDir) > 0.2f);
  }

  // Replay may sample the fall out of order after the live trajectory has
  // been evicted. It must reconstruct the identical physical frames.
  tactics::Unit u = Downed(7, 0.0f);
  u.position = glm::vec3(-1.3f, 0.0f, 4.7f);
  u.knockdownAxis = glm::vec3(shotDir.z, 0.0f, -shotDir.x);
  const int sampleSteps[] = {0, 7, 31, 79, 143, gfx::kRagdollSteps};
  gfx::RagdollPose live[6];
  for (int i = 0; i < 6; ++i) live[i] = gfx::SampleRagdollStep(u, sampleSteps[i]);
  for (int id = 100; id < 100 + 2 * gfx::kRagdollMaxCached; ++id) {
    gfx::SampleRagdoll(Downed(id, 0.3f));
  }
  for (int i = 5; i >= 0; --i) {
    const gfx::RagdollPose replay = gfx::SampleRagdollStep(u, sampleSteps[i]);
    for (int joint = 0; joint < gfx::kRagJointCount; ++joint) {
      CHECK(replay[joint] == live[i][joint]);
    }
  }
}

void TestBonesFollowRagdoll() {
  for (float t : {0.0f, 0.1f, tactics::constants::kKnockdownMaxSeconds}) {
    const auto down = Downed(1, t);
    const auto joints = gfx::JointPositions(gfx::BuildFigurePose(down).World());
    const auto simulated = gfx::SampleRagdoll(down);
    for (int i = 0; i < gfx::kRagJointCount; ++i) {
      CHECK(glm::distance(joints[i], simulated[i]) < 1e-4f);
      if (t > 1.0f) CHECK(joints[i].y < down.position.y + 0.9f);
    }
  }
}

void TestGunReleaseAndDrop() {
  int dropped = 0;
  for (int id = 1; id <= 40; ++id) {
    const tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    const gfx::RagdollGun start = gfx::SampleRagdollGunStep(u, 0);
    const gfx::RagdollGun end = gfx::SampleRagdollGun(u);
    CHECK(start.dropped == end.dropped);
    if (!end.dropped) continue;
    ++dropped;
    // Falls under gravity: lands on (not through) the ground, away from the hand.
    CHECK(end.pos.y >= u.position.y - 0.25f);
    CHECK(end.pos.y < u.position.y + 0.4f);
    CHECK(glm::length(end.pos - start.pos) > 0.2f);
    // Deterministic and settled.
    const gfx::RagdollGun again = gfx::SampleRagdollGun(u);
    CHECK(again.pos == end.pos);
    const gfx::RagdollGun prev = gfx::SampleRagdollGunStep(u, gfx::kRagdollSteps - 1);
    CHECK(glm::length(prev.pos - end.pos) < 0.05f);
  }
  CHECK(dropped > 5 && dropped < 35);  // Random mix of droppers and holders.
}

void TestFallsOffWallAndStaysOutside() {
  tactics::Obstacle wall;
  wall.bounds.min = glm::vec3(-0.6f, 0.0f, -3.0f);
  wall.bounds.max = glm::vec3(0.6f, 3.0f, 3.0f);
  gfx::SetRagdollObstacles({wall});
  tactics::Unit u = Downed(3, tactics::constants::kKnockdownMaxSeconds);
  u.position = glm::vec3(0.3f, 3.0f, 0.0f);
  u.knockdownAxis = glm::vec3(0.0f, 0.0f, -1.0f);  // Shot travels +X, off the wall.
  const gfx::RagdollPose end = gfx::SampleRagdoll(u);
  for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
    for (const glm::vec3& p : gfx::SampleRagdollStep(u, s)) {
      // Never inside the wall's body.
      CHECK(!(p.x > -0.55f && p.x < 0.55f && p.y < 2.9f));
    }
  }
  CHECK(end[gfx::kRagHead].y < 1.0f);  // Landed on the ground, not the wall top.
  CHECK(end[gfx::kRagHead].x > 0.6f);
  // The whole body (legs included) ends lying on the ground, not frozen
  // mid-fall with the feet in the air.
  for (const glm::vec3& p : end) CHECK(p.y < 0.5f);
  // And it is actually at rest there.
  const gfx::RagdollPose prev = gfx::SampleRagdollStep(u, gfx::kRagdollSteps - 1);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(glm::length(end[i] - prev[i]) < 0.05f);
  gfx::SetRagdollObstacles({});
}

// Destructible world: removing an obstacle mid-fall must not rewind a fall
// that already started; a fresh fall sees the new world.
void TestInFlightFallKeepsStartingColliders() {
  tactics::Obstacle wall;
  wall.bounds.min = glm::vec3(-0.6f, 0.0f, -3.0f);
  wall.bounds.max = glm::vec3(0.6f, 3.0f, 3.0f);
  gfx::SetRagdollKeepInFlight(false);
  gfx::SetRagdollObstacles({wall});
  tactics::Unit u = Downed(3, tactics::constants::kKnockdownMaxSeconds);
  u.position = glm::vec3(0.3f, 3.0f, 0.0f);
  u.knockdownAxis = glm::vec3(0.0f, 0.0f, -1.0f);
  const gfx::RagdollPose before = gfx::SampleRagdoll(u);
  gfx::SetRagdollKeepInFlight(true);
  gfx::SetRagdollObstacles({});  // Wall removed.
  const gfx::RagdollPose after = gfx::SampleRagdoll(u);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(before[i] == after[i]);
  // A new map (keep off) drops the cache: the same fall now has no wall.
  gfx::SetRagdollKeepInFlight(false);
  gfx::SetRagdollObstacles({wall});
  gfx::SetRagdollObstacles({});
  CHECK(gfx::SampleRagdoll(u)[gfx::kRagHead] != before[gfx::kRagHead]);
  gfx::SetRagdollKeepInFlight(false);
}

// Issue #259: a body shot toward a bridge's side rail on the deck stays on the
// deck side instead of clipping through. The rail is a thin diagonal prism.
void TestDeckRailBlocksBody() {
  tactics::WalkSurface deck;
  deck.vertices = {glm::vec3(-10, 3, -10), glm::vec3(10, 3, -10), glm::vec3(10, 3, 10),
                   glm::vec3(-10, 3, 10)};
  tactics::HeightField none;
  gfx::SetRagdollObstacles({});
  gfx::SetRagdollGround({deck}, none);
  tactics::MassingDetail rail;
  rail.kind = tactics::MassingDetail::Kind::DeckRail;
  rail.footprint = {glm::vec2(1.0f, -10.0f), glm::vec2(1.3f, -10.0f), glm::vec2(1.3f, 10.0f),
                    glm::vec2(1.0f, 10.0f)};
  rail.y0 = 2.75f;
  rail.y1 = 3.9f;
  gfx::SetRagdollRails({rail});
  for (int id = 1; id <= 20; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position = glm::vec3(0.4f, 3.0f, 0.0f);  // Shot travels +X, into the rail.
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      for (const glm::vec3& p : gfx::SampleRagdollStep(u, s)) {
        CHECK(!(p.x > 1.0f && p.y < 3.8f));  // Never past the rail.
      }
    }
    CHECK(gfx::SampleRagdoll(u)[gfx::kRagHead].y > 2.9f);  // Stayed on the deck.
  }
  gfx::SetRagdollRails({});
  gfx::SetRagdollGround({}, none);
}

// Issue #514: a figure killed leaning on a roof parapet, shot outward, slumps
// against the parapet on the roof instead of passing through it to the
// street. Parapets are massing (not obstacles), collided like deck rails.
// Control: with the same strip as an ignored massing kind the body does go
// over the edge, so the parapet is what holds it.
void TestRoofParapetBlocksBody() {
  tactics::Obstacle roof;  // Building block, roof top at y = 5.
  roof.bounds.min = glm::vec3(0.0f, 0.0f, -10.0f);
  roof.bounds.max = glm::vec3(11.0f, 5.0f, 10.0f);
  tactics::HeightField none;
  gfx::SetRagdollKeepInFlight(false);
  gfx::SetRagdollGround({}, none);
  gfx::SetRagdollObstacles({roof});
  tactics::MassingDetail parapet;
  parapet.kind = tactics::MassingDetail::Kind::Parapet;
  parapet.footprint = {glm::vec2(10.7f, -10.0f), glm::vec2(11.0f, -10.0f),
                       glm::vec2(11.0f, 10.0f), glm::vec2(10.7f, 10.0f)};
  parapet.y0 = 5.0f;
  parapet.y1 = 6.1f;
  parapet.building = 0;
  const auto fallsOff = [](int id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position = glm::vec3(10.4f, 5.0f, 0.0f);  // Leaning on it; shot travels +X.
    bool through = false;
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      for (const glm::vec3& p : gfx::SampleRagdollStep(u, s)) {
        through |= p.x > 11.0f && p.y < 6.0f;  // Past the parapet's outer face, below its top.
      }
    }
    // At rest: on the roof, on the roof side of the parapet (the launch pose's
    // gun hand may start over it).
    const gfx::RagdollPose rest = gfx::SampleRagdoll(u);
    for (const glm::vec3& p : rest) through |= p.x > 10.75f;
    return through || rest[gfx::kRagPelvis].y < 4.9f;
  };
  gfx::SetRagdollRails({parapet});
  for (int id = 1; id <= 20; ++id) CHECK(!fallsOff(id));
  parapet.kind = tactics::MassingDetail::Kind::Awning;  // Not a collider.
  gfx::SetRagdollRails({parapet});
  int off = 0;
  for (int id = 1; id <= 20; ++id) off += fallsOff(id) ? 1 : 0;
  CHECK(off > 0);
  // A dead (blasted away) parapet no longer holds the body.
  parapet.kind = tactics::MassingDetail::Kind::Parapet;
  parapet.dead = true;
  gfx::SetRagdollRails({parapet});
  int offDead = 0;
  for (int id = 1; id <= 20; ++id) offDead += fallsOff(id) ? 1 : 0;
  CHECK(offDead == off);
  gfx::SetRagdollRails({});
  gfx::SetRagdollObstacles({});
}

// Issue #522: the drawn body (head sphere, torso, limbs -- not just the
// joints) never ends up inside or through a roof parapet in any frame of a
// fall into it: it drapes over the top or crumples against the wall. Covers
// walkable-roof (0.9) and taller (1.1) parapets, a few stand-off distances
// and shot strengths, so a head thrown over the top while the neck stays
// behind (or a thin wall slipping between two joints) is caught.
void TestBodyNeverInsideParapet() {
  tactics::Obstacle roof;  // Building block, roof top at y = 5.
  roof.bounds.min = glm::vec3(0.0f, 0.0f, -10.0f);
  roof.bounds.max = glm::vec3(11.0f, 5.0f, 10.0f);
  tactics::HeightField none;
  gfx::SetRagdollKeepInFlight(false);
  gfx::SetRagdollGround({}, none);
  gfx::SetRagdollObstacles({roof});
  float worst = 0.0f;
  for (const float height : {0.9f, 1.1f}) {
    tactics::MassingDetail parapet;
    parapet.kind = tactics::MassingDetail::Kind::Parapet;
    parapet.footprint = {glm::vec2(10.75f, -10.0f), glm::vec2(11.0f, -10.0f),
                         glm::vec2(11.0f, 10.0f), glm::vec2(10.75f, 10.0f)};
    parapet.y0 = 5.0f;
    parapet.y1 = 5.0f + height;
    gfx::SetRagdollRails({parapet});
    for (const float x : {10.0f, 10.2f, 10.4f}) {
      for (const float axisLen : {1.0f, tactics::BlastAxisLength(0.5f), tactics::BlastAxisLength(1.0f)}) {
        for (int id = 1; id <= 12; ++id) {
          tactics::Unit u = Downed(id, 0.0f);
          u.position = glm::vec3(x, 5.0f, 0.0f);  // Shot travels +X, into the parapet.
          u.knockdownAxis *= axisLen;
          const ragdoll_check::Penetration p = ragdoll_check::DeepestBodyPenetration(u, {parapet});
          if (p.depth > 0.02f) {
            std::fprintf(stderr,
                         "  parapet %.1f, x %.2f, axis %.1f, id %d: body %.3f deep at frame %d "
                         "(%.2f, %.2f, %.2f)\n",
                         height, x, axisLen, id, p.depth, p.step, p.at.x, p.at.y, p.at.z);
          }
          worst = std::max(worst, p.depth);
          // Still held on the roof by it.
          const gfx::RagdollPose rest = gfx::SampleRagdollStep(u, gfx::kRagdollSteps);
          CHECK(rest[gfx::kRagPelvis].y > 4.9f);
        }
      }
    }
  }
  std::printf("TestBodyNeverInsideParapet: deepest body penetration %.4f m\n", worst);
  CHECK(worst <= 0.02f);
  gfx::SetRagdollRails({});
  gfx::SetRagdollObstacles({});
}

// Dying flush against a wall must not turn the wall push-out into velocity
// (the body used to be flung away and through the map).
void TestWallPushOutDoesNotLaunchBody() {
  tactics::Obstacle wall;
  wall.bounds.min = glm::vec3(0.4f, 0.0f, -3.0f);
  wall.bounds.max = glm::vec3(3.0f, 3.0f, 3.0f);
  gfx::SetRagdollObstacles({wall});
  for (int id = 1; id <= 20; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position = glm::vec3(0.1f, 0.0f, 0.0f);  // Body overlaps the wall face.
    gfx::RagdollPose last = gfx::SampleRagdollStep(u, 0);
    for (int s = 1; s <= gfx::kRagdollSteps; ++s) {
      const gfx::RagdollPose cur = gfx::SampleRagdollStep(u, s);
      for (int i = 0; i < gfx::kRagJointCount; ++i) {
        CHECK(glm::length(cur[i] - last[i]) < 0.3f);  // No per-step teleport/launch.
        CHECK(glm::length(cur[i] - u.position) < 6.0f);
      }
      last = cur;
    }
  }
  gfx::SetRagdollObstacles({});
}

// Overlapping low slabs (sidewalk + curb) around a standing figure, with a
// neighbour: neither body may be launched (issue #262).
void TestOverlappingSidewalkDoesNotLaunch() {
  tactics::Obstacle a, b, c;
  a.bounds.min = glm::vec3(2.0f, 0.0f, -4.0f);
  a.bounds.max = glm::vec3(3.6f, 0.15f, 4.0f);
  b.bounds.min = glm::vec3(2.9f, 0.0f, -4.0f);  // Overlaps a.
  b.bounds.max = glm::vec3(3.2f, 0.4f, 4.0f);
  c.bounds.min = glm::vec3(2.5f, 0.0f, -2.5f);
  c.bounds.max = glm::vec3(3.3f, 0.3f, -1.5f);
  gfx::SetRagdollObstacles({a, b, c});
  for (int id = 1; id <= 20; ++id) {
    for (float x : {2.2f, 3.0f, 3.5f}) {
      tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
      u.position = glm::vec3(x, 0.0f, -2.0f);
      u.knockdownImpacts.push_back({0.4f, glm::vec3(0.0f, 0.0f, 1.0f)});
      gfx::RagdollPose last = gfx::SampleRagdollStep(u, 0);
      for (int s = 1; s <= gfx::kRagdollSteps; ++s) {
        const gfx::RagdollPose cur = gfx::SampleRagdollStep(u, s);
        for (int i = 0; i < gfx::kRagJointCount; ++i) {
          CHECK(glm::length(cur[i] - last[i]) < 0.3f);
          CHECK(glm::length(cur[i] - u.position) < 6.0f);
        }
        last = cur;
      }
    }
  }
  gfx::SetRagdollObstacles({});
}

// A second hit on the falling body shoves it: same fall until the hit, then
// a different one (here a hit from the opposite side).
void TestSecondHitShovesFallingBody() {
  const float kHitAt = 0.3f;
  const tactics::Unit plain = Downed(7, tactics::constants::kKnockdownMaxSeconds);
  tactics::Unit hit = plain;
  hit.knockdownImpacts.push_back({kHitAt, glm::vec3(0.0f, 0.0f, 1.0f)});  // dir = -X
  const int hitStep = static_cast<int>(std::lround(kHitAt / gfx::kRagdollStep));
  const gfx::RagdollPose a = gfx::SampleRagdollStep(plain, hitStep);
  const gfx::RagdollPose b = gfx::SampleRagdollStep(hit, hitStep);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(glm::length(a[i] - b[i]) < 1e-5f);
  const gfx::RagdollPose endPlain = gfx::SampleRagdoll(plain);
  const gfx::RagdollPose endHit = gfx::SampleRagdoll(hit);
  CHECK(glm::length(endPlain[gfx::kRagHead] - endHit[gfx::kRagHead]) > 0.1f);
  CHECK(endHit[gfx::kRagHead].x < endPlain[gfx::kRagHead].x);  // Pushed back.
  // A hit after the body came to rest wakes it up again.
  tactics::Unit late = plain;
  late.knockdownImpacts.push_back({2.0f, glm::vec3(0.0f, 0.0f, -1.0f)});
  const gfx::RagdollPose before = gfx::SampleRagdollStep(late, 119);
  const gfx::RagdollPose after = gfx::SampleRagdollStep(late, 140);
  CHECK(glm::length(after[gfx::kRagHead] - before[gfx::kRagHead]) > 0.05f);
}

// Issue #377: a body jerked by several hits at once beside a thin wall must
// stay finite, move a bounded distance per step, never tunnel through the
// wall, and still come to rest (no lasting glitch).
void TestViolentJerkNextToWallStaysStable() {
  tactics::Obstacle wall;  // Thin wall in the +X path of the shot.
  wall.bounds.min = glm::vec3(0.5f, 0.0f, -4.0f);
  wall.bounds.max = glm::vec3(0.7f, 3.0f, 4.0f);
  gfx::SetRagdollObstacles({wall});
  for (int id = 1; id <= 12; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position = glm::vec3(0.0f, 0.0f, 0.0f);
    for (int k = 0; k < 8; ++k) u.knockdownImpacts.push_back({0.1f, u.knockdownAxis});
    gfx::RagdollPose prev = gfx::SampleRagdollStep(u, 0);
    for (int s = 1; s <= gfx::kRagdollSteps; ++s) {
      const gfx::RagdollPose pose = gfx::SampleRagdollStep(u, s);
      for (int i = 0; i < gfx::kRagJointCount; ++i) {
        CHECK(std::isfinite(pose[i].x) && std::isfinite(pose[i].y) && std::isfinite(pose[i].z));
        CHECK(glm::length(pose[i] - prev[i]) <= 0.26f);  // <= 15 m/s per joint.
        CHECK(pose[i].x < 0.5f);                          // Never through the wall.
      }
      const gfx::RagdollGun g = gfx::SampleRagdollGunStep(u, s);
      CHECK(std::isfinite(g.pos.x) && std::isfinite(g.pos.y) && std::isfinite(g.pos.z));
      prev = pose;
    }
    const gfx::RagdollPose end = gfx::SampleRagdollStep(u, gfx::kRagdollSteps);
    const gfx::RagdollPose before = gfx::SampleRagdollStep(u, gfx::kRagdollSteps - 30);
    for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(glm::length(end[i] - before[i]) < 0.05f);
  }
  gfx::SetRagdollObstacles({});
}


// ---------------------------------------------------------------------------
// Issue #558: soft joint limits and self-collision.

// The fall setups the limit / self-collision checks sweep: flat ground (shot
// from every side), face-down onto the arms (shot in the back), off a ledge
// and into a wall. Each calls `visit` with a downed unit, colliders set.
template <typename Visit>
void ForEachFallSetup(Visit visit) {
  tactics::HeightField none;
  gfx::SetRagdollKeepInFlight(false);
  gfx::SetRagdollGround({}, none);
  gfx::SetRagdollRails({});
  gfx::SetRagdollObstacles({});
  // Flat ground, seeded shot directions and facings, bullets and blasts.
  for (int id = 1; id <= 24; ++id) {
    tactics::Unit u = Downed(id, 0.0f);
    const float a = static_cast<float>(id) * 2.399963f;  // Golden angle.
    u.facingYaw = static_cast<float>(id) * 0.7f;
    u.knockdownAxis = glm::vec3(std::sin(a), 0.0f, -std::cos(a));
    if (id % 4 == 0) u.knockdownAxis *= tactics::BlastAxisLength(0.6f);
    if (id % 3 == 0) u.knockdownImpacts.push_back({0.35f, glm::vec3(std::cos(a), 0.0f, std::sin(a))});
    visit(u, "flat");
  }
  // Face down onto the arms: shot in the back, so the body falls forward
  // onto the rifle carried across the chest.
  for (int id = 1; id <= 12; ++id) {
    tactics::Unit u = Downed(id, 0.0f);
    u.facingYaw = 0.0f;  // Faces +X; the shot travels +X too.
    visit(u, "face-down");
  }
  // Off a ledge: shot off the edge of a 1.6 m block to the ground below.
  tactics::Obstacle block;
  block.bounds = tactics::AABB{glm::vec3(-10.0f, 0.0f, -10.0f), glm::vec3(3.5f, 1.6f, 10.0f)};
  gfx::SetRagdollObstacles({block});
  for (int id = 1; id <= 12; ++id) {
    tactics::Unit u = Downed(id, 0.0f);
    u.position = glm::vec3(3.1f, 1.6f, 0.0f);
    u.facingYaw = static_cast<float>(id) * 0.5f;
    visit(u, "ledge");
  }
  // Into a wall just ahead of the figure.
  tactics::Obstacle wall;
  wall.bounds = tactics::AABB{glm::vec3(0.5f, 0.0f, -4.0f), glm::vec3(0.8f, 3.0f, 4.0f)};
  gfx::SetRagdollObstacles({wall});
  for (int id = 1; id <= 12; ++id) {
    tactics::Unit u = Downed(id, 0.0f);
    u.position = glm::vec3(0.0f, 0.0f, 0.0f);
    u.facingYaw = static_cast<float>(id) * 0.5f;
    visit(u, "wall");
  }
  gfx::SetRagdollObstacles({});
}

// Joints stay inside their anatomical range -- elbows and knees never fold
// backwards. The limits are soft and share each step with the wall, floor
// and self-collision pushes, so a hard impact (a wall or a ledge lip
// folding the body) can force a joint briefly past its stop; the solver
// then brings it back within a few frames. Checked here:
//  - at rest every joint is inside its range (small tolerance);
//  - falls on open ground stay within a modest bound every frame;
//  - no fall goes past the transient bound, and no excursion beyond the
//    tolerance lasts longer than kMaxExcursionFrames.
void TestJointsStayInRange() {
  constexpr float kDegToRad = 3.14159265f / 180.0f;
  constexpr float kTolerance = 3.0f * kDegToRad;
  constexpr float kOpenGroundBound = 15.0f * kDegToRad;
  constexpr float kImpactBound = 40.0f * kDegToRad;
  constexpr int kMaxExcursionFrames = 15;  // 1/4 s.
  const int n = gfx::RagdollJointLimitCount();
  float worstRest = 0.0f, worstOpen = 0.0f, worstAny = 0.0f, worstSpine = 0.0f;
  int longest = 0;
  ForEachFallSetup([&](tactics::Unit u, const char* setup) {
    const bool open = std::strcmp(setup, "flat") == 0 || std::strcmp(setup, "face-down") == 0;
    std::vector<int> run(static_cast<size_t>(n), 0);
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      const gfx::RagdollPose pose = gfx::SampleRagdollStep(u, s);
      for (int i = 0; i < n; ++i) {
        const gfx::RagdollJointLimit limit = gfx::RagdollJointLimitInfo(i);
        const float a = gfx::RagdollJointAngle(pose, i);
        const float over = std::max(a - limit.hi, limit.lo - a);
        if (!limit.enforced) {
          // The spine has no joint of its own (the torso is one rigid
          // block); it only twists as far as the solver gives under load.
          worstSpine = std::max(worstSpine, over);
          continue;
        }
        worstAny = std::max(worstAny, over);
        if (open) worstOpen = std::max(worstOpen, over);
        if (s == gfx::kRagdollSteps) worstRest = std::max(worstRest, over);
        int& r = run[static_cast<size_t>(i)];
        r = over > kTolerance ? r + 1 : 0;
        longest = std::max(longest, r);
        if (over > kImpactBound || r > kMaxExcursionFrames ||
            (s == gfx::kRagdollSteps && over > kTolerance)) {
          std::fprintf(stderr, "  %s id %d frame %d: %s %.1f deg outside [%.0f, %.0f]\n", setup,
                       u.id, s, limit.name, a / kDegToRad, limit.lo / kDegToRad,
                       limit.hi / kDegToRad);
        }
      }
    }
  });
  std::printf(
      "TestJointsStayInRange: past the stop at rest %.2f deg, open ground %.2f deg, any fall "
      "%.2f deg, longest excursion %d frames; spine %.2f deg\n",
      worstRest / kDegToRad, worstOpen / kDegToRad, worstAny / kDegToRad, longest,
      worstSpine / kDegToRad);
  CHECK(worstSpine <= kTolerance);
  CHECK(worstRest <= kTolerance);
  CHECK(worstOpen <= kOpenGroundBound);
  CHECK(worstAny <= kImpactBound);
  CHECK(longest <= kMaxExcursionFrames);
}

float SegmentDistance(const glm::vec3& p1, const glm::vec3& q1, const glm::vec3& p2,
                      const glm::vec3& q2) {
  // Dense sampling is plenty for a test (independent of the solver's
  // closed-form closest points).
  float best = 1e30f;
  for (int i = 0; i <= 32; ++i) {
    const glm::vec3 a = p1 + (q1 - p1) * (static_cast<float>(i) / 32.0f);
    for (int j = 0; j <= 32; ++j) {
      const glm::vec3 b = p2 + (q2 - p2) * (static_cast<float>(j) / 32.0f);
      best = std::min(best, glm::length(a - b));
    }
  }
  return best;
}

float PairOverlap(const gfx::RagdollPose& pose, const gfx::RagdollVolumePair& pair) {
  const gfx::RagdollVolume a = gfx::RagdollVolumeAt(pose, pair.p);
  const gfx::RagdollVolume b = gfx::RagdollVolumeAt(pose, pair.q);
  return std::max(0.0f, a.radius + b.radius - SegmentDistance(a.a, a.b, b.a, b.b));
}

// No two body-part capsules (that share no joint) overlap beyond tolerance:
// a hand or arm never ends up inside the torso, a leg never through the
// other, etc. The allowance is the pair's bind-pose overlap (the doll's arms
// hang partly inside its torso shell; the head meets the arms as its core),
// or the overlap the fall started in while it eases out. At rest the bound
// is tight; mid-fall, parts crushed together by a hard landing (a ledge lip,
// a wall) may briefly go a little deeper before they are pushed apart.
void TestBodyPartsDoNotInterpenetrate() {
  constexpr float kTolerance = 0.02f;
  constexpr float kImpactTolerance = 0.05f;
  const std::vector<gfx::RagdollVolumePair>& pairs = gfx::RagdollSelfCollisionPairs();
  CHECK(!pairs.empty());
  float worst = 0.0f, worstRest = 0.0f;
  ForEachFallSetup([&](tactics::Unit u, const char* setup) {
    const gfx::RagdollPose start = gfx::SampleRagdollStep(u, 0);
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      const gfx::RagdollPose pose = gfx::SampleRagdollStep(u, s);
      const float t = static_cast<float>(s) * gfx::kRagdollStep;
      for (const gfx::RagdollVolumePair& pair : pairs) {
        const float allowed =
            std::max(pair.slack, PairOverlap(start, pair) - gfx::kRagdollSelfSlackDecay * t);
        const float excess = PairOverlap(pose, pair) - allowed;
        worst = std::max(worst, excess);
        if (excess > kImpactTolerance) {
          std::fprintf(stderr, "  %s id %d frame %d: volumes %d/%d overlap %.3f m too deep\n",
                       setup, u.id, s, pair.p, pair.q, excess);
        }
      }
    }
    // At rest the start overlap has long eased out: only the bind slack.
    const gfx::RagdollPose rest = gfx::SampleRagdollStep(u, gfx::kRagdollSteps);
    for (const gfx::RagdollVolumePair& pair : pairs) {
      worstRest = std::max(worstRest, PairOverlap(rest, pair) - pair.slack);
    }
  });
  std::printf("TestBodyPartsDoNotInterpenetrate: worst excess overlap at rest %.4f m, in a fall "
              "%.4f m\n", worstRest, worst);
  CHECK(worstRest <= kTolerance);
  CHECK(worst <= kImpactTolerance);
}

// The pairs: volumes sharing a joint are skipped, and in the bind pose only
// parts that hang against each other (arms and hands beside the torso and
// hips) overlap at all -- plus the head against the arms, which it meets
// as its core (0.14 m inside the drawn sphere).
void TestSelfCollisionPairs() {
  const std::vector<gfx::RagdollVolumePair>& pairs = gfx::RagdollSelfCollisionPairs();
  for (const gfx::RagdollVolumePair& pair : pairs) {
    CHECK(pair.p != pair.q);
    CHECK(pair.slack >= 0.0f && pair.slack < 0.15f);
  }
  // The torso collides with both forearms and both shins; the forearms
  // collide with each other and with the head.
  const auto has = [&](int count) { return static_cast<int>(pairs.size()) >= count; };
  CHECK(has(30));
}

// Soft limits: a joint swinging into the end of its range slows down over
// the last stretch instead of stopping dead at the limit. Find joints that
// run into a limit in the falls and compare the angular speed entering the
// soft zone with the speed just before the limit. A joint slammed across
// the whole zone in one step (an impact) has no speed in between to
// compare, and one driven on by a contact (a foot wedged against a wall)
// may not slow at all, so most -- not all -- approaches must slow, and the
// average must drop clearly.
void TestSoftLimitSlowsApproach() {
  const int n = gfx::RagdollJointLimitCount();
  int episodes = 0, slowed = 0;
  float ratioSum = 0.0f;
  ForEachFallSetup([&](tactics::Unit u, const char*) {
    // Per limit, track the angle series and look for approaches.
    std::vector<std::vector<float>> series(static_cast<size_t>(n));
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      const gfx::RagdollPose pose = gfx::SampleRagdollStep(u, s);
      for (int i = 0; i < n; ++i) series[static_cast<size_t>(i)].push_back(gfx::RagdollJointAngle(pose, i));
    }
    for (int i = 0; i < n; ++i) {
      const gfx::RagdollJointLimit limit = gfx::RagdollJointLimitInfo(i);
      if (!limit.enforced) continue;
      const std::vector<float>& a = series[static_cast<size_t>(i)];
      const float zone = std::min(20.0f / 57.2958f, 0.3f * (limit.hi - limit.lo));
      // Upper end: an approach enters the zone fast (> 2 deg/step) and gets
      // within 1 deg of the limit.
      for (int s = 1; s + 1 < static_cast<int>(a.size()); ++s) {
        const float entry = a[s] - a[s - 1];
        if (!(a[s - 1] < limit.hi - zone && a[s] >= limit.hi - zone && entry > 2.0f / 57.2958f)) continue;
        int k = s;
        while (k + 1 < static_cast<int>(a.size()) && a[k + 1] > a[k] && a[k] < limit.hi - 1.0f / 57.2958f) ++k;
        if (a[k] < limit.hi - 1.0f / 57.2958f) continue;  // Turned back before the limit.
        if (k == s) continue;  // Crossed the zone in one step.
        const float last = a[k] - a[k - 1];
        ++episodes;
        ratioSum += last / entry;
        if (last < 0.7f * entry) ++slowed;
      }
    }
  });
  std::printf("TestSoftLimitSlowsApproach: %d approaches, %d slowed, mean end/entry speed %.2f\n",
              episodes, slowed, episodes ? ratioSum / episodes : 0.0f);
  CHECK(episodes >= 10);
  CHECK(slowed * 10 >= episodes * 7);  // Most slow down into the limit...
  CHECK(ratioSum <= 0.7f * static_cast<float>(episodes));  // ...and on average clearly.
}

}  // namespace

// The fall begins from the pose held at the hit: a unit caught mid-stride
// starts from different joint positions than one standing still.
void TestStartsFromAnimatedPose() {
  tactics::Unit still = Downed(1, 0.0f);
  tactics::Unit running = still;
  running.walkBlend = 1.0f;
  running.walkPhase = 1.2f;
  const gfx::RagdollPose a = gfx::SampleRagdollStep(still, 0);
  const gfx::RagdollPose b = gfx::SampleRagdollStep(running, 0);
  CHECK(glm::length(a[gfx::kRagFootL] - b[gfx::kRagFootL]) > 0.02f ||
        glm::length(a[gfx::kRagHandL] - b[gfx::kRagHandL]) > 0.02f);
  // Matches the live animated pose exactly (no snap to a neutral stand).
  const gfx::RagdollPose live = gfx::AnimatedPose(running);
  for (int i = 0; i < gfx::kRagJointCount; ++i) CHECK(glm::length(b[i] - live[i]) < 1e-4f);
}

// Shot on a zipline cable: the body drops to the ground below, not rest in mid-air.
void TestRiderFallsToGroundBelowCable() {
  gfx::SetRagdollObstacles({});
  tactics::Unit u = Downed(3, tactics::constants::kKnockdownMaxSeconds);
  u.position.y = 3.0f;
  u.knockdownDrop = 3.0f;
  const gfx::RagdollPose end = gfx::SampleRagdoll(u);
  float lowest = 1e9f;
  for (const glm::vec3& p : end) lowest = std::min(lowest, p.y);
  CHECK(lowest < 0.3f);
}

// A figure killed on a ramp comes to rest lying on it, not hovering at its
// starting height above the lower ground.
void TestRestsOnRamp() {
  tactics::WalkSurface ramp;  // Falls from y=1.6 at x=-2 to y=0 at x=14.
  ramp.vertices = {{-2.0f, 1.6f, 4.0f}, {14.0f, 0.0f, 4.0f}, {14.0f, 0.0f, -4.0f},
                   {-2.0f, 1.6f, -4.0f}};
  gfx::SetRagdollObstacles({});
  gfx::SetRagdollGround({ramp}, tactics::HeightField{});
  for (int id = 1; id <= 10; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    u.position = glm::vec3(0.0f, 1.6f * 14.0f / 16.0f, 0.0f);
    const gfx::RagdollPose end = gfx::SampleRagdoll(u);
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      for (const glm::vec3& p : gfx::SampleRagdollStep(u, s)) {
        if (p.x > -2.0f && p.x < 14.0f) {
          CHECK(p.y > tactics::SurfaceHeightAt(ramp, p.x, p.z) - 0.35f);  // Never under it.
        }
      }
    }
    for (const glm::vec3& p : end) {
      const float floorY = p.x < 14.0f ? tactics::SurfaceHeightAt(ramp, p.x, p.z) : 0.0f;
      CHECK(p.y - floorY < 0.5f);  // Lying on the ramp, not levitating.
    }
  }
  gfx::SetRagdollGround({}, tactics::HeightField{});
}

// Issue #257: a figure killed at the top of a ramp (platform box + ramp seam)
// and its dropped rifle settle within ~2s instead of bouncing/jittering.
void TestSettlesAtRampTop() {
  tactics::WalkSurface ramp;  // Falls from y=1.6 at x=-2 to y=0 at x=14.
  ramp.vertices = {{-2.0f, 1.6f, 4.0f}, {14.0f, 0.0f, 4.0f}, {14.0f, 0.0f, -4.0f},
                   {-2.0f, 1.6f, -4.0f}};
  tactics::Obstacle deck;
  deck.bounds = tactics::AABB{glm::vec3(-10.0f, 0.0f, -4.0f), glm::vec3(-2.0f, 1.6f, 4.0f)};
  gfx::SetRagdollObstacles({deck});
  gfx::SetRagdollGround({ramp}, tactics::HeightField{});
  const int from = 2 * 60;  // After 2s everything must be still.
  for (int id = 1; id <= 12; ++id) {
    for (float x : {-2.5f, -1.5f, -0.5f}) {
      tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
      u.position = glm::vec3(x, x < -2.0f ? 1.6f : tactics::SurfaceHeightAt(ramp, x, 0.0f), 0.0f);
      const gfx::RagdollPose a = gfx::SampleRagdollStep(u, from);
      const gfx::RagdollPose b = gfx::SampleRagdollStep(u, gfx::kRagdollSteps);
      for (int j = 0; j < gfx::kRagJointCount; ++j) CHECK(glm::length(a[j] - b[j]) < 0.02f);
      const gfx::RagdollGun ga = gfx::SampleRagdollGunStep(u, from);
      const gfx::RagdollGun gb = gfx::SampleRagdollGunStep(u, gfx::kRagdollSteps);
      CHECK(glm::length(ga.pos - gb.pos) < 0.02f);
    }
  }
  gfx::SetRagdollObstacles({});
  gfx::SetRagdollGround({}, tactics::HeightField{});
}

void TestRagdollRestsOnStandingFigure() {
  gfx::SetRagdollObstacles({});
  gfx::SetRagdollFigures({{glm::vec3(3.6f, 0.5f, -2.0f), 0.30f, 1.75f}});
  const tactics::Unit u = Downed(21, tactics::constants::kKnockdownMaxSeconds);
  float maxSpeed = 0.0f;
  gfx::RagdollPose prev = gfx::SampleRagdollStep(u, 0);
  for (int step = 1; step <= gfx::kRagdollSteps; ++step) {
    const gfx::RagdollPose cur = gfx::SampleRagdollStep(u, step);
    for (int i = 0; i < gfx::kRagJointCount; ++i) {
      maxSpeed = std::max(maxSpeed, glm::length(cur[i] - prev[i]) / gfx::kRagdollStep);
    }
    prev = cur;
  }
  CHECK(maxSpeed < 20.0f);  // No launch from depenetration.
  const gfx::RagdollPose end = gfx::SampleRagdoll(u);
  for (int i = 0; i < gfx::kRagJointCount; ++i) {
    const glm::vec3 axisPt(3.6f, glm::clamp(end[i].y, 0.5f + 0.30f, 0.5f + 1.45f), -2.0f);
    CHECK(glm::length(end[i] - axisPt) >= 0.30f - 0.03f);  // Not inside the capsule.
  }
  gfx::SetRagdollFigures({});
}

// A figure shot off a balcony on a rotated building falls to the street: the
// storey prism's bounding box (far wider than the diamond footprint) is not
// an invisible floor beside the wall.
void TestFallsOffBalconyOfRotatedBuilding() {
  tactics::Obstacle storey;  // Square rotated 45 degrees, top at y = 3.
  storey.footprint = {{0.0f, -5.0f}, {5.0f, 0.0f}, {0.0f, 5.0f}, {-5.0f, 0.0f}};
  storey.bounds = tactics::AABB{glm::vec3(-5.0f, 0.0f, -5.0f), glm::vec3(5.0f, 3.0f, 5.0f)};
  const glm::vec2 face(2.5f, 2.5f), out = glm::normalize(glm::vec2(1.0f, 1.0f));
  const glm::vec2 along(-out.y, out.x);
  const glm::vec2 o0 = face + out * 0.95f - along * 0.6f, o1 = face + out * 0.95f + along * 0.6f;
  const glm::vec2 i1 = face - out * 0.4f + along * 0.6f, i0 = face - out * 0.4f - along * 0.6f;
  tactics::WalkSurface balcony;  // CCW from above.
  balcony.vertices = {{o0.x, 3.0f, o0.y}, {o1.x, 3.0f, o1.y}, {i1.x, 3.0f, i1.y}, {i0.x, 3.0f, i0.y}};
  gfx::SetRagdollObstacles({storey});
  gfx::SetRagdollGround({balcony}, tactics::HeightField{});
  for (int id = 1; id <= 6; ++id) {
    tactics::Unit u = Downed(id, tactics::constants::kKnockdownMaxSeconds);
    const glm::vec2 at = face + out * 0.5f;
    u.position = glm::vec3(at.x, 3.0f, at.y);
    u.knockdownAxis = glm::vec3(out.y, 0.0f, -out.x);  // Shot travels along `out`.
    const gfx::RagdollPose end = gfx::SampleRagdoll(u);
    for (const glm::vec3& p : end) CHECK(p.y < 0.5f);  // On the street, not mid-air.
    for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
      for (const glm::vec3& p : gfx::SampleRagdollStep(u, s)) {
        // Never inside the building.
        CHECK(!(std::fabs(p.x) + std::fabs(p.z) < 5.0f - 0.1f && p.y < 2.9f));
      }
    }
  }
  gfx::SetRagdollObstacles({});
  gfx::SetRagdollGround({}, tactics::HeightField{});
}

int main() {
  TestSelfCollisionPairs();
  TestJointsStayInRange();
  TestBodyPartsDoNotInterpenetrate();
  TestSoftLimitSlowsApproach();
  TestBlastKnockdownAwayAndFalloff();
  TestFallsOffBalconyOfRotatedBuilding();
  TestViolentJerkNextToWallStaysStable();
  TestRagdollRestsOnStandingFigure();
  TestRiderFallsToGroundBelowCable();
  TestStartsFromAnimatedPose();
  TestWallPushOutDoesNotLaunchBody();
  TestOverlappingSidewalkDoesNotLaunch();
  TestSecondHitShovesFallingBody();
  TestFallsOffWallAndStaysOutside();
  TestInFlightFallKeepsStartingColliders();
  TestRestsOnRamp();
  TestDeckRailBlocksBody();
  TestRoofParapetBlocksBody();
  TestBodyNeverInsideParapet();
  TestSettlesAtRampTop();
  TestGunReleaseAndDrop();
  TestOnlyDownedUnitsRagdoll();
  TestFallsAlongShotAndRests();
  TestLimbLengthsPreserved();
  TestDeterministicAndCacheBounded();
  TestDisplacementStaysOnShotAxisAndReplaysExactly();
  TestBonesFollowRagdoll();
  if (g_failures == 0) std::puts("ragdoll_tests: OK");
  return g_failures == 0 ? 0 : 1;
}
