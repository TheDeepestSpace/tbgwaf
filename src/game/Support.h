#pragma once

// Structural support solve (Destruction II, issue #351).
//
// A building's elements -- wall panels (and the pieces blasts leave of
// them), ceiling / roof slabs, floor and stair walk surfaces, the massing
// riding on the roof -- form a contact graph: edges where two elements
// touch (a wall standing on a slab, a slab lying on the walls, panels side
// by side), anchors where an element rests on the ground. Support floods
// from the anchors, never downward (a piece cannot hang from what stands on
// it), so whatever the flood misses is no longer held up. On top of the
// connectivity rule each storey of an enterable building needs enough of
// its wall perimeter standing full-height: when the remaining supporting
// run falls under kMinStoreySupport of the footprint perimeter, the storey
// gives way and everything above it comes down even where a thread of
// panels still connects it to the ground. Fractured panels (the profiled
// pieces PlanExplosion leaves standing) are cracked: they count
// kCrackedSupport of their covered run.
//
// The solve is a pure function of the scene -- damage is whatever the
// world-change log already did to it -- so every peer that replays the log
// computes the same clusters. Each cluster is one connected set of
// unsupported elements with its mass, centre and the hinge edge it would
// topple about (the strongest supporting run left under it; zero length
// means a straight drop).

#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"

namespace tactics {

// Fraction of a building's footprint perimeter that must still carry a
// storey full-height for it to hold what is above.
constexpr float kMinStoreySupport = 0.35f;
// A cracked (fracture-profiled) panel's weight when measuring that run.
constexpr float kCrackedSupport = 0.6f;

struct SupportCluster {
  int building = -1;
  std::vector<int> obstacles;  // Live obstacle indices that detach.
  std::vector<int> surfaces;   // Floor / stair surfaces going with them.
  std::vector<int> massing;    // Massing details riding on them.
  float mass = 0.0f;           // Sum of member volumes (m^3).
  glm::vec3 center{0.0f};      // Volume-weighted centroid.
  // Horizontal edge the cluster topples about: along the strongest
  // supporting wall run left below it, at the height it gives way.
  // hingeA == hingeB means no such run: it drops straight down.
  glm::vec3 hingeA{0.0f}, hingeB{0.0f};
};

// Unsupported clusters of the scene's buildings, deterministically ordered
// (by building, then lowest member index). `buildings` restricts the solve
// to those building indices; empty solves every building.
std::vector<SupportCluster> SolveSupport(const Scene& scene,
                                         const std::vector<int>& buildings = {});

}  // namespace tactics
