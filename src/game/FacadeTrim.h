#pragma once

#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"

namespace tactics {

// The loose trim a blast knocks off a building facade: window lintels,
// shutters and sills, balcony and fire-escape slabs, floor courses, the
// roof's chimney, aerial, sign, solar array, skylight and dish. The facade
// mesh (gfx/BuildingExterior.cpp) draws the very same parts as one-piece
// dressing that simply disappears; these are the separate pieces each part
// breaks into, shaped by what it is made of -- a long slab snaps into a few
// long lengths, a dish comes off its post, a sill or shutter is one piece.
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

// Is the dressing still on the wall? Mirrors what the facade mesh draws, so
// a part that was there before a blast and is not after is what the blast
// broke. `OpeningTrimShown` covers one window / entrance, `WallTrimShown` a
// wall's courses, balconies, fire escape and sign, `RoofTrimShown` the
// frontage roof's dressing.
bool OpeningTrimShown(const Scene& scene, int opening);
bool WallTrimShown(const Scene& scene, int building, int wallEdge);
bool RoofTrimShown(const Scene& scene, int building);

// Frame of a building wall's trim (false when it has none, as the mesh).
bool TrimWallFrame(const Scene& scene, int building, int wallEdge, TrimWall* wall);

void OpeningTrimPieces(const Scene& scene, int opening, std::vector<TrimPiece>* out);
void WallTrimPieces(const Scene& scene, int building, int wallEdge, std::vector<TrimPiece>* out);
void RoofTrimPieces(const Scene& scene, int building, std::vector<TrimPiece>* out);

}  // namespace tactics
