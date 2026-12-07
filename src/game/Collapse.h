#pragma once

// Destruction II (issue #351): structural collapse, falling bodies, rubble
// and chain reactions, planned as one deterministic world-change list.
//
// PlanDestruction is the debug bomb's (and later the grenade's) entry point.
// It plans the blast itself (PlanExplosion), then keeps solving the damaged
// buildings' support (game/Support.h) and bringing every unsupported cluster
// down until the world is stable or the caps are hit:
//
//   - A cluster's floors / stairs leave navigation (SurfaceRemoved; figures
//     standing on them fall with them), its massing breaks off (MassingCut)
//     and its prisms die (ObstacleRemoved). What stood there detaches as
//     torn chunks of exactly the material that stood, never as the clean
//     panels it was built from: every wall is shattered in its own plane
//     and every slab / thick solid / massing detail in XZ (ShatterConvex),
//     intact rect wall panels first merged into contiguous runs (never
//     across a blown-out gap, so nothing is minted twice); a stair flight
//     comes down whole. The chunks drop under
//     gravity, topple about the cluster's hinge -- and, inside the blast's
//     own radius, are thrown like blast debris -- and land as Debris
//     changes whose pose tracks clients replay verbatim; a figure a falling
//     chunk reaches is killed by the authority's tick loop
//     (GameLogic::CrushFiguresUnderDebris).
//   - A chunk that slams into another building converts its impact into
//     panel damage: a small seeded cut at the impact point (the same
//     fracture machinery as the blast), stamped with the impact's own time
//     so clients see the wall break when the chunk arrives. The damaged
//     building is re-solved; cascade depth and the per-wave caps below
//     bound the chain.
//   - Once a collapsed building's pile settles, most of it becomes a low
//     walkable heightfield mound (HeightPatch changes) with the largest
//     chunks left standing as cover-height rubble prisms; ziplines anchored
//     to a roof that no longer exists are removed (ZiplineRemoved).
//
// Every change's `at` field holds a *relative* delay in seconds after the
// detonation (0 = at the blast), never decreasing along the plan. Inside a
// round GameLogic applies each change when the round clock gets there
// (DebugDetonateBomb queues them), so the log's stamps are the moments things
// really happened on every peer. The plan is a pure function of (scene,
// spec); the spec's round clock only decides which settled-looking debris is
// still in flight (never picked up before it lands).

#include <vector>

#include "game/Destruction.h"
#include "game/Scene.h"
#include "game/WorldChange.h"

namespace tactics {

// Full destruction plan for one blast: fracture, collapse, chain reactions,
// rubble. Apply in order (GameLogic::ApplyWorldChange).
std::vector<WorldChange> PlanDestruction(const Scene& scene, const BombSpec& bomb);

}  // namespace tactics
