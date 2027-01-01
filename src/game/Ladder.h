#pragma once

// Exterior wall ladders (issue #559): placement, the climb crossing, and the
// rigid sections that come off when the wall behind them is destroyed. See
// WallLadder (game/Types.h) for the model.

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"
#include "game/Traversal.h"

namespace tactics {

// Builds a ladder against the wall face at `base` (XZ, on the outer face)
// with outward normal `normal`: rails from `groundY` to a grab height over
// `sill` (the parapet top, or `roofY` when there is none), one section per
// storey (`breaks`: the world heights between storeys, bottom-up, strictly
// inside (groundY, roofY)). `parapetDepth` is how far in from the face the
// roof landing has to clear.
WallLadder MakeWallLadder(glm::vec2 base, glm::vec2 normal, float groundY, float roofY,
                          float sill, float parapetDepth, const std::vector<float>& breaks,
                          bool caged, int building);

// World XZ of a facade opening's two ends on its wall (false if unknown).
bool FacadeOpeningSpan(const Scene& scene, const FacadeOpening& op, glm::vec2* s0, glm::vec2* s1);

// The ladder's climb up (foot -> roof landing); the way down is its reverse.
TraversalLink LadderClimbLink(const WallLadder& ladder);

// Up crossings of every ladder that is still whole (NavMesh::SetLadderLinks).
std::vector<TraversalLink> IntactLadderLinks(const Scene& scene);

// Index of the ladder `link` climbs (up or down), or -1.
int LadderOfLink(const Scene& scene, const TraversalLink& link);

// True while the wall behind `section` still stands at both its brackets.
bool LadderSectionAnchored(const Scene& scene, const WallLadder& ladder,
                           const LadderSection& section);

// Detaches every still-attached section whose wall is gone: it lets go at
// (round, at) and falls whole, its flight simulated as one rigid body
// against the standing world (DebrisPhysics). Returns how many let go.
int DetachLadderSections(Scene* scene, int round, float at);

// Transform taking `section`'s geometry from its place on the wall to where
// it is at the given moment of the round clock (identity while attached;
// along its flight, then its rest pose, once detached).
glm::mat4 LadderSectionTransform(const LadderSection& section, int round, bool executing,
                                 float elapsed);

// Generator pass: each low building (at most kMaxLadderFloors storeys, not
// set back, inside the playable area) gets a ladder with probability
// `chance`, on a stretch of wall no window or door runs beside (rear wall
// first), with clear ground at the foot and a clear roof landing past the
// parapet. Caged or open at random. Deterministic in `seed`, and drawn
// from its own stream, so it never moves anything else.
constexpr int kMaxLadderFloors = 6;
void PlaceWallLadders(Scene* scene, uint32_t seed, float chance);

}  // namespace tactics
