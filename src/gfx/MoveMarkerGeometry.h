#pragma once

// World-space geometry of the move-destination marker (the strike mark and its
// leg number), GL-free so it can be tested and profiled headlessly. Positions
// only: the renderer colours and uploads them.

#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"

namespace gfx {

// True when (x, z) is inside the convex patch's XZ footprint.
bool PatchContainsXZ(const tactics::RoadSurface& patch, float x, float z);

// The walkable surfaces around one marker. A dense city has thousands of walk
// surfaces and a marker probes its surface over a thousand times, so the
// scene is narrowed once to the few surfaces within `radius` (XZ) of
// `centre`. Holds pointers into `scene`.
class MarkerSurface {
 public:
  MarkerSurface(const tactics::Scene& scene, const glm::vec3& centre, float radius);

  // Height of the surface a marker drapes over at (x, z), which must lie within
  // `radius` of the centre: the highest walkable surface drawn there within
  // kMarkerDrape of the centre's height (curbs, ramps, stair treads), so the
  // other floors of a building and the ground under a deck are ignored. The
  // centre's height where there is none, e.g. past the edge of a deck.
  float HeightAt(float x, float z) const;

  // Surfaces kept after narrowing.
  size_t CandidateCount() const { return slabs_.size() + patches_.size() + walks_.size(); }

 private:
  struct Walk {
    const tactics::WalkSurface* surface;
    std::vector<glm::vec2> footprint;
    float lo, hi;
  };

  const tactics::Scene& scene_;
  float refY_;
  std::vector<const tactics::AABB*> slabs_;
  std::vector<const tactics::RoadSurface*> patches_;
  std::vector<Walk> walks_;
};

// Half the strike mark's arm length: the old next-position ring's radius.
constexpr float kStrikeMarkArm = 0.5f;

// Triangles of the flat X at `position`, its arms diagonal to the camera's
// ground-plane `right` direction and draped over the surface under them.
std::vector<glm::vec3> BuildStrikeMarkGeometry(const tactics::Scene& scene,
                                               const glm::vec3& position, const glm::vec3& right);

// Triangles of the leg number `n` (1-99) beyond the strike mark at `position`,
// one flat box per digit cell, for the camera with view matrix `view`.
std::vector<glm::vec3> BuildLegNumberGeometry(const tactics::Scene& scene,
                                              const glm::vec3& position, const glm::mat4& view,
                                              int n);

}  // namespace gfx
