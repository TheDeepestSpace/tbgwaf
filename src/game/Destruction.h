#pragma once

// Destruction I (issue #350): deterministic explosion -> fracture planning.
//
// An explosion is described by a compact record (position, radius, seed); the
// debug bomb and grenade detonations both emit it.
// PlanExplosion turns one such record plus the current scene into an ordered
// list of WorldChanges (see game/WorldChange.h), the way pre-fractured
// destruction usually works (Voronoi cells, damage by radius): every concrete
// element the blast reaches is pre-cracked into seeded Voronoi cells --
// walls, the jamb / sill / head strips around windows and corner posts in
// the wall plane; ceiling / roof slabs, floors, overpass decks and ramps and
// the massing (parapets, deck rails, pier caps) in XZ; thick solids
// (overpass piers, solid building blocks) in XZ per layer of their height.
// The crack pattern is world-anchored, so coplanar elements crack along the
// same lines. Cells near the blast are knocked out; the others stay standing
// as convex pieces (wall pieces carry the cell as their wall-plane profile),
// so every torn edge sits at the fracture's own angle. A stair flight the
// blast reaches comes down whole; window frames in the blast are blown off,
// the others stay on what is left standing. Terrain is not cut.
//
// Everything knocked out is accounted for: each cell becomes a debris chunk
// of exactly that shape, a rigid body thrown by the blast and simulated here
// (game/DebrisPhysics.h) against the post-cut scene: it tumbles, bounces off
// standing geometry, the ground, floors, figures and the other chunks, and
// comes to rest in whatever pose the contacts leave it in -- flat, tilted,
// leaning on a neighbour, heaped in the breach if that is where it lands.
// Chunks of 0.1 m^2 and up that settle are rubble obstacles (blocking
// movement and sight through their vertical envelope), smaller ones litter;
// the Debris changes carry each chunk's sampled pose track so clients replay
// the very same collisions. The plan is a pure function of (scene, spec): the
// server applies it through GameLogic::ApplyWorldChange and ships the
// resulting log entries, so every client rebuilds exactly the same holes and
// rubble.

#include <cstdint>
#include <functional>
#include <vector>

#include <glm/glm.hpp>

#include "game/DebrisPhysics.h"
#include "game/Scene.h"
#include "game/WorldChange.h"

namespace tactics {

struct BombSpec {
  glm::vec3 position{0.0f};
  float radius = 3.5f;
  uint32_t seed = 0;
  // Scales every chunk's launch velocity (1 = the stock blast).
  float impulse = 1.0f;
  // The round clock at the detonation: `at` seconds into round `round`'s
  // execution (0 between rounds). Never part of the fracture itself -- it
  // only tells the planner which settled-looking debris is in fact still in
  // flight at that moment (DebrisRestDelay), so nothing is picked up from a
  // spot it has not reached yet.
  int round = 1;
  float at = 0.0f;
};

constexpr float kDefaultBombRadius = 3.5f;
constexpr float kDefaultBombImpulse = 1.0f;
constexpr float kMaxBombImpulse = 6.0f;
// Grenade blasts take explosion ids from here (+ thrower id), clear of the
// debug bomb's running counter.
constexpr int kGrenadeBombIdBase = 1000;

// Explosion seed = hash(match seed, round, bomb id): stable across replays
// and reconnects, never derived from a clock.
uint32_t ExplosionSeed(uint32_t matchSeed, int round, int bombId);

// Issue #398: destruction stops at the playable circle. A simplified
// building -- one past the circle, or the outer part of one the circle cuts
// in two -- is solid scenery: it blocks movement, sight and debris but never
// fractures, collapses or takes impact cuts. Neither does anything else whose
// whole outline lies on or past the circle (Scene::mapRadius). `building` is
// a Scene::buildings index or -1; `outline` an XZ footprint (may be empty).
bool Indestructible(const Scene& scene, int building, const std::vector<glm::vec2>& outline);

// Deterministic fracture plan for one blast against the current scene. The
// plan must be applied in order (GameLogic::ApplyWorldChange does; ids/time
// stamps are its job). Bounded by a cut budget (elements past it are left
// intact, never cut without their chunks); empty when nothing destructible
// is in range.
std::vector<WorldChange> PlanExplosion(const Scene& scene, const BombSpec& spec);

// Breaks convex `solid` (any 2D pattern space: a wall's (along, height)
// plane, a slab's XZ) into the convex Voronoi cells of a jittered grid of
// sites `cell` apart. The sites are a pure function of (seed, grid square),
// so solids cut in the same pattern space crack along the same lines. The
// cells keep the solid's winding and tile it exactly. Collapse uses it so
// what breaks off a building comes down as torn chunks, not whole panels.
std::vector<std::vector<glm::vec2>> ShatterConvex(const std::vector<glm::vec2>& solid,
                                                 uint32_t seed, float cell);

// The prism of a Debris change's `piece` at launch (in the wall or slab it
// was cut from), or of a rubble obstacle where it lies. False when `piece`
// has no usable outline.
bool DebrisPieceShape(const Obstacle& piece, DebrisShape* shape);

// The transform to apply to a chunk's launch geometry `t` seconds after
// launch: its sampled track, linearly interpolated (identity at t = 0; held
// at the rest pose from the end of the track on).
glm::mat4 DebrisPose(const DebrisFlight& flight, float t);

// How long a Debris change's flights have been running in a game showing
// `round`, `elapsed` seconds into its execution (`executing`: the round is
// playing, live or replayed). A blast inside a round (`at` > 0) runs on the
// round clock alone: 0 on the frame it goes off, the same age for the same
// clock (so a paused replay holds the chunks still), frozen at the turn's end
// and carried on through the turns that follow. Negative for a change made
// outside a round, unless the scene holds these changes for the next
// execution too (waterfronts start their debug blasts at time zero).
float DebrisRoundAge(const WorldChange& change, int round, bool executing, float elapsed,
                     bool startWithRound = false);

// The rubble obstacle a settled chunk becomes: its body at rest, with the
// footprint / bounds of its vertical envelope. Used by both the planner and
// every client applying the change, so they agree to the bit.
Obstacle DebrisRestObstacle(const Obstacle& piece, const DebrisFlight& flight);

// Everything debris collides with in `scene` within `range` of `center`
// (XZ): the standing prisms and massing, floors / roofs / ramps, the ground,
// the map edge and -- with `figurePosts` -- the live figures (immovable
// posts a chunk deflects off; collapse omits them so a falling building
// sweeps through whoever is inside and the crush check decides who dies).
// Deck pointers borrow from the scene: keep it alive and unmoved while the
// simulation runs.
DebrisWorldDesc DescribeDebrisWorld(const Scene& scene, glm::vec2 center, float range,
                                    bool figurePosts = true);

// True when the chunk's rest pose would entomb a live figure or pin it where
// it stands (the navmesh pads every blocking footprint by kAgentRadius, so
// rubble that close would swallow its start node). Such a chunk must stay
// litter, never a rubble obstacle.
bool DebrisRestPinsFigure(const Scene& scene, const Obstacle& piece, const DebrisFlight& flight);

// Settled debris that may have lost what held it up: every live rubble
// obstacle (Scene::obstacles index) and litter chunk (Scene::litter index)
// `seed` picks, plus -- transitively -- whatever lies on top of a picked
// piece. At most `maxLitter` litter chunks (lowest indices first). A blast
// wakes what lies near it, a collapse what lay on the cluster it brought
// down; the woken pieces are carried on by the planner's own Debris flights
// (from rest) so nothing is left hanging in the air.
struct RestingDebris {
  std::vector<int> rubble;
  std::vector<int> litter;
};
// `ignore` (optional) leaves pieces out altogether -- neither picked nor a
// support for others: the blast uses it for chunks still in flight.
RestingDebris WakeRestingDebris(const Scene& scene,
                                const std::function<bool(const Obstacle&)>& seed,
                                size_t maxLitter,
                                const std::function<bool(const Obstacle&)>& ignore = nullptr);

// Seconds from the round-clock moment (`round`, `at` seconds into its
// execution) until the settled chunk `o` (a rubble obstacle or a litter
// entry) really lies where the scene has it: the scene holds every chunk at
// its rest pose from the moment its Debris change applies, while its flight
// is still playing out on the round clock. <= 0 once it has landed.
float DebrisRestDelay(const Obstacle& o, int round, float at);

// Applies a planner's `change` to its scratch scene stamped as it will be
// logged -- `delay` seconds after the bomb's moment on the round clock -- so
// the scratch scene's debris carries the landing times DebrisRestDelay reads.
// The change itself is left untouched (plans carry relative delays).
bool ApplyPlannedChange(Scene* scratch, const WorldChange& change, const BombSpec& bomb,
                        float delay);

}  // namespace tactics
