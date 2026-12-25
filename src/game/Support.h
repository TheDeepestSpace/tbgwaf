#pragma once

// Structural support solve (Destruction II, issue #351).
//
// A building is one uniform material: no panel, wall or storey is special
// or load-bearing by decree. Its elements -- wall panels (and the pieces
// blasts leave of them), ceiling / roof slabs, floor and stair walk
// surfaces, the massing riding on the roof -- form a contact graph: edges
// where two elements touch (a wall standing on a slab, a slab lying on the
// walls, panels side by side), anchors where an element rests on the
// ground. Two rules decide what stays up:
//
//   - Connectivity. Support floods from the anchors, never downward (a
//     piece cannot hang from what stands on it); whatever the flood misses
//     is held by nothing and falls.
//   - Overhang. A piece is a *column* piece when an unbroken stack of
//     concrete runs from the ground up under its centre. The columns
//     reaching a level hold up what stands between them (their convex
//     hull: a floor spanning wall to wall, a pier bridging a window). A
//     piece whose centre of mass is over that hull rests on it; one whose
//     centre hangs outside is a cantilever and holds only while no part of
//     it reaches more than kMaxOverhang past the columns -- longer than
//     that it cracks off at its root and falls. So upper floors whose
//     supports were blown out from under them, left hanging off one
//     remaining wall, break off and come down, while a building that keeps
//     columns around it stands however many panels it lost.
//
// The solve is a pure function of the scene -- damage is whatever the
// world-change log already did to it -- so every peer that replays the log
// computes the same clusters. Each cluster is one connected set of
// unsupported elements with its mass, centre and the hinge edge it would
// topple about (the edge of the standing columns it broke off from; zero
// length means a straight drop).

#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"

namespace tactics {

// How far (m, in plan) a piece whose centre is not over the columns standing
// under its level may reach past their hull before it breaks off.
constexpr float kMaxOverhang = 1.5f;

// A carried column stack feeds the spanning hull only when its
// contact-connected group of columns stands on at least this much anchored
// plan area (m^2). Slimmer remains -- the door-jamb stubs and torn slivers a
// blast leaves at a corner -- still stand (unbroken material to the ground)
// but carry nothing: a facade, roof strip or parapet ring cannot ride on
// them (issue #445: the top of a collapsed tower floating on two 0.4 m^2
// corner stubs).
constexpr float kMinBearingArea = 0.75f;

struct SupportCluster {
  int building = -1;
  std::vector<int> obstacles;  // Live obstacle indices that detach.
  std::vector<int> surfaces;   // Floor / stair surfaces going with them.
  std::vector<int> massing;    // Massing details riding on them.
  // A massing detail that keeps part of its footing does not ride whole: it
  // snaps. Each break removes the spans of one detail that reach more than
  // kMaxOverhang past every standing supporter; the `kept` segments stay as
  // their own details (MassingCut's pieces form) and the `removed` outlines
  // fall with this cluster.
  struct MassingBreak {
    int massing = -1;
    glm::vec4 rect{0.0f};  // x0, z0, x1, z1 over the removed spans.
    std::vector<std::vector<glm::vec2>> kept;
    std::vector<std::vector<glm::vec2>> removed;
  };
  std::vector<MassingBreak> massingBreaks;
  float mass = 0.0f;           // Sum of member volumes (m^3).
  glm::vec3 center{0.0f};      // Volume-weighted centroid.
  // Horizontal edge the cluster topples about: the nearest edge of the
  // standing columns it hung from, at the height it breaks off.
  // hingeA == hingeB means no such edge: it drops straight down.
  glm::vec3 hingeA{0.0f}, hingeB{0.0f};
};

// Unsupported clusters of the scene's buildings, deterministically ordered
// (by building, then lowest member index). `buildings` restricts the solve
// to those building indices; empty solves every building.
std::vector<SupportCluster> SolveSupport(const Scene& scene,
                                         const std::vector<int>& buildings = {});

// True when some live obstacle of the scene still stands under `detail` (the
// same supporter rule the massing ride uses). The `no_floating` scenario
// assertion uses this to catch roof dressing stranded in the air.
bool MassingHasFooting(const Scene& scene, const MassingDetail& detail);

}  // namespace tactics
