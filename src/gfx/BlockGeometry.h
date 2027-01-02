#pragma once

// The CPU side of the block-like static geometry: prisms, holed walls,
// facade openings, deck slabs and stairs, together with their soft-bevel
// data (issue #507, see gfx/BlockBevel.h). No GL calls, so the tests run
// exactly the geometry the renderer uploads.

#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include "game/DebrisPhysics.h"  // kDeckThickness.
#include "game/Scene.h"
#include "gfx/BlockBevel.h"
#include "gfx/StreetFixtureMesh.h"  // LitVertices, AppendTriangle.

namespace gfx {

glm::vec3 PolygonNormal(const std::vector<glm::vec3>& polygon);
void AppendQuad(glm::vec3 a, glm::vec3 right, glm::vec3 up, LitVertices* vertices,
                std::vector<GLuint>* indices);
void AppendWallFaceWithHoles(glm::vec2 a, glm::vec2 b, float lo, float hi,
                             const std::vector<glm::vec4>& holes, LitVertices* vertices,
                             std::vector<GLuint>* indices);
void AppendProfilePiece(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices);
void AppendPolygonPrism(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices,
                        const std::vector<std::vector<glm::vec4>>* holesPerEdge = nullptr);
void AppendSurfacePatch(const std::vector<glm::vec3>& polygon, float thickness,
                        LitVertices* vertices, std::vector<GLuint>* indices,
                        const std::vector<char>* hiddenEdges = nullptr);
void AppendStairSteps(const std::vector<glm::vec3>& quad, LitVertices* vertices,
                      std::vector<GLuint>* indices);
// The detail's solid alone: sight tests and the FOV depth maps.
void AppendMassingPrism(const tactics::MassingDetail& detail, LitVertices* vertices,
                        std::vector<GLuint>* indices);
// The solid plus a water tank's lid and fittings, `materials` (per vertex,
// optional) finishing those.
void AppendMassingDetail(const tactics::MassingDetail& detail, LitVertices* vertices,
                         std::vector<GLuint>* indices,
                         std::vector<uint8_t>* materials = nullptr);
std::vector<char> SharedEdges(const std::vector<tactics::WalkSurface>& surfaces,
                              const tactics::WalkSurface& surface);
void AppendWalkSurface(const std::vector<tactics::WalkSurface>& surfaces, int index,
                       LitVertices* vertices, std::vector<GLuint>* indices);
std::unordered_map<int, std::vector<std::vector<glm::vec4>>> RecessHolesByObstacle(
    const tactics::Scene& scene);
// The same openings as volumes, for the bevel occluders and the walls' rims.
std::vector<BevelNiche> RecessNiches(const tactics::Scene& scene);

// One building's finished facade mesh (split and bevelled).
struct FacadePiece {
  uint64_t hash = 0;  // Of the unbevelled triangles it was made from.
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  std::vector<uint8_t> materials;
  std::vector<BevelVertex> bevel;
  size_t firstDetail = 0;  // First trim index.
};
// Per building (and one last entry for openings without one).
using FacadeBevelCache = std::unordered_map<int, FacadePiece>;

struct FacadeGeometry {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;  // [0, N) frames, [N, 2N) trim, N = buildings.
  std::vector<uint8_t> materials;
  std::vector<BevelVertex> bevel;
  size_t firstDetail = 0;  // First trim index.
};
// Every facade opening and every building's exterior trim, bevelled.
// `cache` (optional) keeps the meshes of buildings `changes` does not touch.
void BuildFacadeGeometry(const tactics::Scene& scene, const BevelOccluders& world,
                         const BevelChanges& changes, FacadeBevelCache* cache,
                         FacadeGeometry* out);

// StampBevel for one solid's triangles (indices[firstIndex..]), cut first
// where a partly exposed edge ends so its bevel stops there instead of
// running on along a seam a neighbour covers.
void StampSolidBevel(const BevelBlock& block, size_t firstIndex, LitVertices* vertices,
                     std::vector<GLuint>* indices, std::vector<BevelVertex>* out);

struct DeckGeometry {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;  // Walk surface index per triangle.
  std::vector<BevelVertex> bevel;
  std::vector<BevelBlock> blocks;  // Per chain, at its root walk surface.
  std::vector<int> chain;          // Per walk surface, its chain's root.
  // Facade-drawn balcony slabs, for the shadow pass only.
  LitVertices casterVertices;
  std::vector<GLuint> casterIndices;
  std::vector<int> casterGroups;
};
// Every walk surface as one mesh (slabs, shared chain edges hidden): decks,
// ramps, roof slabs, stairs, stoops and rear platforms.
void BuildDeckGeometry(const tactics::Scene& scene, const BevelOccluders& world,
                       DeckGeometry* out);

// Bevels the triangles of indices[firstIndex..] as one surface. Triangles
// may be cut where an edge ends (in place, keeping their order): `groups`
// (per triangle) and `materials` (per vertex) follow when given.
void StampMeshBevel(const BevelOccluders* world, LitVertices* vertices,
                    std::vector<GLuint>* indices, size_t firstIndex,
                    std::vector<BevelVertex>* bevel, std::vector<GLuint>* copied = nullptr,
                    const BevelOccluders* local = nullptr, std::vector<int>* groups = nullptr,
                    std::vector<uint8_t>* materials = nullptr);

// A water tank's lid and fittings, bevelled as their own pieces (the drum,
// whose vertices start at `drumStart`, is bevelled with the massing).
// `materials` also finishes the drum. Nothing for other details.
void AppendBeveledTankFittings(const tactics::MassingDetail& detail, const BevelOccluders& world,
                               LitVertices* vertices, std::vector<GLuint>* indices,
                               std::vector<BevelVertex>* bevel,
                               std::vector<uint8_t>* materials, size_t drumStart = 0);

}  // namespace gfx
