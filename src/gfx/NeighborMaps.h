#pragma once

// Urban-map surroundings (CPU side, glm + game types only so it is unit
// testable without GL): the solid underside slab beneath our map and the
// layout/haze/meshes of the hazy floating neighbor maps around it.

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "game/MapGenerator.h"
#include "game/Scene.h"
#include "game/Types.h"

namespace gfx {

struct NeighborVertex {
  glm::vec3 pos;
  glm::vec3 normal;
};

struct NeighborMesh {
  std::vector<NeighborVertex> vertices;
  std::vector<uint32_t> indices;
};

constexpr int kNeighborRings = 3;        // 7x7 grid minus ours = 48 neighbors.
constexpr float kNeighborGapWidths = 0.6f;   // Void between maps, in map widths.
constexpr float kUndersideDepth = 3.5f;  // Slab thickness below y = 0.
constexpr int kNeighborVariants = 4;     // Distinct terrains shared by instancing.

struct NeighborPlacement {
  glm::vec2 center{0.0f};  // World XZ of the neighbor's middle.
  int ring = 1;            // 1..kNeighborRings (Chebyshev distance on the grid).
  int variant = 0;         // Which shared terrain mesh.
  int quarterTurns = 0;    // 0..3 rotation about the vertical axis.
};

// Every cell of the (2*rings+1)^2 grid but the centre, spaced so the gap
// between maps is kNeighborGapWidths map widths. Deterministic in `seed`.
std::vector<NeighborPlacement> BuildNeighborLayout(float mapHalfExtent, uint32_t seed,
                                                   int variants = kNeighborVariants,
                                                   int rings = kNeighborRings);

// Fraction (0..1) of the void/fog colour mixed into a ring's surfaces, and
// the brightness multiplier applied before it. Both grow monotonically
// with the ring.
float NeighborFog(int ring);
float NeighborDim(int ring);

// Stable seed from the scene's content, so each game gets one set of neighbors.
uint32_t NeighborSeed(const tactics::Scene& scene);

// Flat-bottomed slab under [-h, h]^2: bottom face plus four side walls that
// run from the ground's edge height (the heightfield's, else 0) down to
// -depth. The top is left open: the ground draws it.
NeighborMesh BuildUndersideMesh(float mapHalfExtent, const tactics::HeightField& terrain,
                                float depth = kUndersideDepth);

// Cheap GenerateUrbanMap tuning for the neighbors (solid buildings, no
// interiors, ziplines, overpass or terrain levels): generation dominates the
// cost, and none of that detail is visible from a map-gap away.
tactics::MapGeneratorConfig NeighborMapConfig();

// Low-detail copy of `scene`: building/obstacle prisms extruded from their
// footprints (top + sides, no interiors, fixtures, props or terrain).
NeighborMesh BuildSimplifiedSceneMesh(const tactics::Scene& scene);

// Neighbor ground slab: top at y=0, `depth` thick, spanning [-h, h]^2.
NeighborMesh BuildNeighborSlabMesh(float mapHalfExtent, float depth = kUndersideDepth);

}  // namespace gfx
