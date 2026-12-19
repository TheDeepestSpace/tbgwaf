#pragma once

#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"

namespace tactics {

// The loose trim a blast knocks off a building: what stands in a hollow
// building's window (mullion, transom, garage hood) once its frame is blown
// out, and the roof's chimney, aerial, sign, solar array, skylight and dish.
// Everything else on a facade (courses, lintels, balconies, fire escapes,
// signs) is part of the wall: it is cut where the wall is and flies on the
// wall's own chunks (gfx/BuildingExterior.h), so it never comes off alone.
// These are the separate pieces each loose part breaks into, shaped by what
// it is made of -- a dish comes off its post, a mullion is one piece.
//
// Coordinates are in the wall's frame: u along the edge from its start `a`
// (the way FacadeOpeningEdge runs), y world height, d out of the wall (roof
// pieces sit at d < 0, over the building).
struct TrimPiece {
  // Convex outline in the (u, y) plane extruded along d over [lo, hi]; or,
  // when `side`, in the (d, y) plane extruded along u over [lo, hi].
  std::vector<glm::vec2> shape;
  float lo = 0.0f, hi = 0.0f;
  bool side = false;
};

// The world-space edge a trim frame runs along.
struct TrimWall {
  glm::vec2 a{0.0f}, dir{1.0f, 0.0f};
  float length = 0.0f;
};

// Is the dressing still there? Mirrors what the facade mesh draws, so a
// part that was there before a blast and is not after is what the blast
// broke. `OpeningTrimShown` covers what stands in one hollow building's
// window, `RoofTrimShown` the frontage roof's dressing.
bool OpeningTrimShown(const Scene& scene, int opening);
bool RoofTrimShown(const Scene& scene, int building);

// Frame of a building wall's trim (false when it has none, as the mesh).
bool TrimWallFrame(const Scene& scene, int building, int wallEdge, TrimWall* wall);

void OpeningTrimPieces(const Scene& scene, int opening, std::vector<TrimPiece>* out);
void RoofTrimPieces(const Scene& scene, int building, std::vector<TrimPiece>* out);

}  // namespace tactics
