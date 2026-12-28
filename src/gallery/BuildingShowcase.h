#pragma once

#include <glm/glm.hpp>

#include "game/Scene.h"
#include "game/Types.h"

namespace gallery {

// One generated building of a given kind, cut out of a real city so the
// game's own SceneRenderer draws it exactly as in a match (facade trim,
// openings, roof dressing, interiors), with nothing else around it. Shared
// by the gallery's "Buildings" items and the building goldens
// (tests/visual/map_visual_main.cpp).
struct BuildingShowcase {
  tactics::Scene scene;   // Everything but the building is dead or cleared.
  int building = -1;      // Index into scene.buildings.
  uint32_t seed = 0;      // City seed the building was taken from.
  glm::vec3 focus{0.0f};  // Footprint centroid, at about half the height.
  float radius = 0.0f;    // Furthest footprint corner from the centroid.
  float height = 0.0f;    // Ground to the top of the tallest prism.
  // OrbitCamera yaw that puts the camera square in front of the frontage.
  float frontYaw = 0.0f;
  // Camera distance from `focus` that fits the whole building in view.
  float viewDistance = 0.0f;
};

// Deterministic: the same kind always picks the same building. Draws from a
// flat 4x4 city without overpass, ziplines or street furniture, searching
// seeds from 7 up; picks the richest whole building of the kind inside the
// playable circle (enterable first, then the most floors, then the largest
// footprint). Returns building == -1 if none is found.
BuildingShowcase MakeBuildingShowcase(tactics::BuildingKind kind);

// Sidebar label and file slug per kind ("Residential", "residential").
const char* BuildingShowcaseLabel(tactics::BuildingKind kind);
const char* BuildingShowcaseSlug(tactics::BuildingKind kind);

}  // namespace gallery
