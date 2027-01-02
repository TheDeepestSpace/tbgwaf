#pragma once

#include <vector>

#include <glm/glm.hpp>

#include "game/Types.h"
#include "game/Unit.h"

namespace tactics {

// One grenade throw's simulated flight (issue #349): the ballistic arc from
// the thrower's hand, every bounce, and where/when it detonates. Produced by
// SimulateThrow, a pure function of (thrower, aim point, static geometry), so
// the planning preview and the round's execution share the exact same flight
// ("drawn == simulated").
struct ThrowPreview {
  // Grenade position every constants::kSimStepSeconds (30 Hz) from release
  // (arc[0], t = 0) to detonation (arc.back(), t = fuse).
  std::vector<glm::vec3> arc;
  // Impact points where the grenade rebounded off an obstacle, a walk
  // surface or the terrain, in flight order, and the seconds after release
  // each happened at (parallel to `bounces`).
  std::vector<glm::vec3> bounces;
  std::vector<float> bounceTimes;
  glm::vec3 landing{0.0f};  // Where it detonates (== arc.back()).
  float blastRadius = constants::kGrenadeBlastRadius;
  float fuse = constants::kGrenadeFuseSeconds;  // Seconds from release to blast.
  // Seconds into the round the grenade leaves the hand. Not part of the
  // flight (SimulateThrow leaves it 0); planning previews set it so the
  // overlay can tell what falls past the 5 s mark (issue #513).
  float releaseAt = 0.0f;
};

// Seconds from release to blast for a planned throw: its airburst fuse, or
// the full kGrenadeFuseSeconds (issue #513).
float ThrowFuseOf(const PlannedAction& action);
// Canonical airburst fuse: 0 (the full fuse) for anything non-finite, <= 0
// or within half a step of the full fuse; otherwise snapped to whole
// kSimStepSeconds steps and clamped to [kMinThrowFuseSeconds, full fuse).
float NormalizeThrowFuse(float seconds);

// Horizontal distance from `unit` to `point`.
float ThrowDistance(const Unit& unit, const glm::vec3& point);

// True if `unit` may plan a throw at `point`: alive, has supply, in range.
bool CanThrowAt(const Unit& unit, const glm::vec3& point);

// Deterministic 30 Hz flight of a grenade thrown by `unit` at `point`:
// a gravity arc tuned to pass through `point`, bounced off the given
// geometry on each short step segment, detonating `fuse` seconds after
// release (the full fuse by default; a shorter airburst fuse cuts the same
// flight short, wherever it is then -- on the ground or in the air).
ThrowPreview SimulateThrow(const Unit& unit, const glm::vec3& point,
                           const std::vector<Obstacle>& obstacles,
                           const std::vector<WalkSurface>& walkSurfaces,
                           const HeightField& terrain,
                           float fuse = constants::kGrenadeFuseSeconds);

// Debug grenade (debug menu): a grenade launched from an arbitrary point
// (the camera) along `direction` at kDebugGrenadeSpeed, under the same
// gravity and against the same geometry as a thrown grenade, with no range
// limit. It does not bounce or wait for a fuse: it detonates on its first
// contact with an obstacle, walk surface or the terrain. The flight is
// capped at the round window (kRoundDuration); one that touches nothing by
// then yields an empty arc (no grenade).
// Launch direction (unit) that makes a debug grenade flying at
// kDebugGrenadeSpeed from `origin` land on `target` (the low arc). When the
// target is beyond reach it falls back to the 45-degree max-range lob toward
// it. False for non-finite input or a target on top of the origin.
bool DebugGrenadeAimDirection(const glm::vec3& origin, const glm::vec3& target, glm::vec3* out);

ThrowPreview SimulateDebugGrenade(const glm::vec3& origin, const glm::vec3& direction,
                                  const std::vector<Obstacle>& obstacles,
                                  const std::vector<WalkSurface>& walkSurfaces,
                                  const HeightField& terrain);

// Flight position `t` seconds after release (clamped to [0, fuse]),
// interpolated between the 30 Hz samples.
glm::vec3 ThrowPositionAt(const ThrowPreview& flight, float t);

}  // namespace tactics
