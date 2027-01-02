#pragma once

#include <array>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

#include "game/Unit.h"

namespace gfx {

// Render-side ragdoll for downed figures (issue #217). A small Verlet
// particle skeleton (head, torso, limbs) is launched from the unit's standing
// pose with an impulse along the shot direction and falls under gravity onto
// the ground plane until it comes to rest.
//
// Purely visual and stateless from the caller's view: the pose is a pure
// function of (id, position, facingYaw, knockdownAxis, knockdownElapsed), all
// of which are already replicated/replayed state, so every client and every
// replay reproduces the same result. Nothing here reads or writes game logic.
// Collision is against the ground plane at unit.position.y plus the map's
// obstacle boxes, ramps/decks and terrain (see SetRagdollObstacles,
// SetRagdollGround): a figure shot on top of an
// obstacle falls off its edge to the ground, and obstacle sides block it.

enum RagdollJoint {
  kRagHead,
  kRagNeck,
  kRagPelvis,
  kRagShoulderL,
  kRagShoulderR,
  kRagElbowL,
  kRagElbowR,
  kRagHandL,
  kRagHandR,
  kRagHipL,
  kRagHipR,
  kRagKneeL,
  kRagKneeR,
  kRagFootL,
  kRagFootR,
  kRagJointCount,
};

using RagdollPose = std::array<glm::vec3, kRagJointCount>;  // World positions.

// Fixed simulation step, the most steps a fall is simulated for (it stops
// earlier once the body is at rest; later frames repeat the last), and the
// cap on simultaneously cached (i.e. actively evaluated) ragdolls. Playback is
// real time: knockdownElapsed seconds = elapsed / kRagdollStep steps.
constexpr float kRagdollStep = 1.0f / 60.0f;
constexpr int kRagdollSteps = 300;
constexpr int kRagdollMaxCached = 16;

// The weapon of a downed unit. Roughly half of all figures (decided
// deterministically from the unit id) let go of it when shot: it then tumbles
// as a free rigid body, bounces and settles on the ground. Otherwise it
// stays gripped in the right hand and `dropped` is false (pos/rot unused).
struct RagdollGun {
  bool dropped = false;
  glm::vec3 pos{0.0f};  // World position of the weapon-local origin (grip top).
  glm::quat rot{1.0f, 0.0f, 0.0f, 0.0f};  // Weapon-local -> world (+X is the barrel).
};

// While true, a change to the obstacles/rails/ground below does NOT drop
// cached trajectories: in-flight falls keep the colliders they started with
// (destructible world: a removed obstacle must not rewind a fall). Set it per
// frame before the Set* calls; false (default) clears on any change, which is
// right for a new map.
void SetRagdollKeepInFlight(bool keep);

// Obstacles the ragdolls collide with. Call before sampling (cheap when
// unchanged; a change drops all cached trajectories).
void SetRagdollObstacles(const std::vector<tactics::Obstacle>& obstacles);

// Bridge deck rails and roof parapets (the DeckRail and Parapet entries of
// Scene::massing; others are ignored), so a body on a deck or roof is stopped
// by its side rail / parapet instead of falling through it (issues #259,
// #514). The body collides with them as capsules sized to the drawn parts
// (head sphere, torso, limb segments), so no drawn part ends up inside or
// through one: it drapes over the top or crumples against it (#522). Same
// calling convention as SetRagdollObstacles.
void SetRagdollRails(const std::vector<tactics::MassingDetail>& massing);

// Ramps/decks and the terrain heightfield the ragdolls rest on, so a body on
// a ramp slides down it and one on hilly ground lies on the slope. Same
// calling convention as SetRagdollObstacles.
void SetRagdollGround(const std::vector<tactics::WalkSurface>& surfaces,
                      const tactics::HeightField& terrain);

// A living figure as an abstracted collider (issue #266): a vertical capsule
// standing on `base` (feet). Falling bodies are pushed out of it (bounded per
// step) so they rest on / slide off a standing figure instead of passing
// through it. Visual only: the figure itself is never moved.
struct RagdollFigureCollider {
  glm::vec3 base{0.0f};
  float radius = 0.30f;
  float height = 1.75f;
};

// Living figures at the moment a fall is first simulated. Unlike obstacles,
// changing these does NOT drop cached trajectories (figures move every
// frame); a fall uses the figures as they were when it was first evaluated.
void SetRagdollFigures(const std::vector<RagdollFigureCollider>& figures);

// True for a downed unit whose knockdown animation has started: such units
// are drawn as a ragdoll instead of a rigid tip-over.
bool RagdollActive(const tactics::Unit& unit);

// True when this unit's fall is already simulated (cached), i.e. sampling it
// will not run a new simulation against the colliders set now.
bool RagdollCached(const tactics::Unit& unit);

// GameLogic's body locator (GameLogic::SetBodyLocator) backed by this
// ragdoll: a downed body is where its fall has taken it (its lowest joint),
// and is seen when its head, pelvis or a foot is in the viewer team's FOV --
// the test the renderer draws it by (IsUnitVisibleForRender). A fall not yet
// simulated first loads the game's world as its colliders, so headless
// runners (no renderer setting them each frame) get the same fall.
// Call once per process.
void InstallRagdollBodyLocator();

// The full-fall trajectory frame `step` for this unit (clamped to the
// frames simulated, i.e. the rest pose once the fall is over).
RagdollPose SampleRagdollStep(const tactics::Unit& unit, int step);

// The weapon state matching SampleRagdollStep / SampleRagdoll.
RagdollGun SampleRagdollGunStep(const tactics::Unit& unit, int step);
RagdollGun SampleRagdollGun(const tactics::Unit& unit);

// The pose for the unit's current knockdownElapsed, in real time. The timer
// only advances while a round executes, so a fall cut off by the end of the
// round freezes mid-air and resumes (same state) in the next one.
RagdollPose SampleRagdoll(const tactics::Unit& unit);

// Soft joint limits (issue #558). Each limit is one angle of the pose,
// measured in the torso frame (front, up, right from the neck, pelvis and
// shoulders), with an anatomical range. Approaching an end of its range the
// joint's angular speed is damped harder and harder, so motion slows into the
// limit and stops there. A joint forced past its end (by a wall, the floor,
// another body part) is turned back a bounded amount per solver pass, so a
// hard impact can overshoot briefly but the pose comes back into range.
// `enforced` is false for the spine: the torso is a cross-braced rigid
// frame, so its twist/tilt can only be monitored.
struct RagdollJointLimit {
  const char* name;
  float lo, hi;  // Radians.
  bool enforced;
};
int RagdollJointLimitCount();
RagdollJointLimit RagdollJointLimitInfo(int index);
float RagdollJointAngle(const RagdollPose& pose, int index);  // Radians.

// Self-collision volumes (issue #558): capsules a-b swept by `radius` (a == b
// is a sphere) sized to the drawn skin -- head sphere, the torso ellipsoid as
// two side-by-side capsules, upper arms, forearms (to the hand), thighs and
// shins (to the foot), plus elbow and knee balls that stand in for those
// bones against the torso (an upper arm or thigh shares its shoulder/hip
// with the torso, so the bone itself is skipped there). Pairs that share a
// joint are not collided. `slack` is how far a pair may overlap: its
// bind-pose overlap (the doll's arms hang partly inside its torso shell), or
// for the head against the arms the gap between the drawn head sphere and
// the head's core.
// A fall starting with a pair overlapping deeper than that (the animated pose
// at the hit) separates gradually: that pair's allowance shrinks from the
// starting overlap at kRagdollSelfSlackDecay m/s.
struct RagdollVolume {
  glm::vec3 a, b;
  float radius;
};
struct RagdollVolumePair {
  int p, q;
  float slack;
};
constexpr float kRagdollSelfSlackDecay = 0.6f;
int RagdollVolumeCount();
RagdollVolume RagdollVolumeAt(const RagdollPose& pose, int index);
const std::vector<RagdollVolumePair>& RagdollSelfCollisionPairs();

}  // namespace gfx
