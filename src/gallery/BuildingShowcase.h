#pragma once

#include <cstdint>
#include <vector>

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

// The richest building of `kind` in that one seed's showcase city (same
// pick as above); building == -1 if the city has none.
BuildingShowcase MakeBuildingShowcase(tactics::BuildingKind kind, uint32_t seed);

// Seed variants (issue #560): how a kind randomizes, one building per city
// seed. BuildingVariantSeeds scans seeds kFirstSeed .. kFirstSeed +
// kVariantSeedRange - 1 in order and keeps every seed whose pick is not a
// near-duplicate (same style, floors, enterability, corner count and about
// the same footprint area) of one already kept, stopping at
// kMaxBuildingVariants. The first entry is always MakeBuildingShowcase(kind)'s
// seed, so the default view and its golden are variant 0. Deterministic; the
// scan generates one city per seed, shared by all kinds and cached for the
// process, so only the first call pays for it. A rare kind may come back
// with fewer than kMinBuildingVariants seeds: that is all the range holds.
constexpr uint32_t kFirstShowcaseSeed = 7;
constexpr int kVariantSeedRange = 80;
constexpr int kMinBuildingVariants = 10;
constexpr int kMaxBuildingVariants = 20;
const std::vector<uint32_t>& BuildingVariantSeeds(tactics::BuildingKind kind);

// Sidebar label and file slug per kind ("Residential", "residential").
const char* BuildingShowcaseLabel(tactics::BuildingKind kind);
const char* BuildingShowcaseSlug(tactics::BuildingKind kind);

}  // namespace gallery
