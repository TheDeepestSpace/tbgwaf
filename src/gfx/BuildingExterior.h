#pragma once

#include <cstdint>
#include <vector>

#include "game/Scene.h"
#include "gfx/Mesh.h"

namespace gfx {

// One byte per vertex of the two static city meshes. Keep in sync with
// FacadeColor in the lit shader. Unmarked meshes use the draw's base color.
enum class Finish : uint8_t { Plain, Brick, Render, Concrete, Stone, Iron, Glass, Sign, Copper };

// Tag the exterior faces in the vertices just appended for this obstacle.
void AppendWallMaterials(const tactics::Scene& scene, size_t obstacleIndex,
                         const std::vector<LitTriangleMesh::Vertex>& vertices,
                         std::vector<uint8_t>* materials);

// Append the close-up portion of the facade mesh. Group ids [0, N) belong
// to the ordinary frames, [N, 2N) to their buildings' close-up geometry.
// The trim is part of the wall: it is cut to the wall pieces still
// standing (and the live openings in them), so a blast breaks it along the
// very cracks it breaks the wall.
// `solids` (optional, one list per building) receives the trim parts that
// have a volume, which cover each other's edges for the soft bevel.
void AppendBuildingExteriors(const tactics::Scene& scene,
                             std::vector<LitTriangleMesh::Vertex>* vertices,
                             std::vector<GLuint>* indices, std::vector<int>* groups,
                             std::vector<uint8_t>* materials,
                             std::vector<std::vector<tactics::Obstacle>>* solids = nullptr);

// The trim a debris chunk carries away from its wall: every part of the
// facade over the chunk's outer face, in world space at launch (pose it with
// the chunk). `piece` is the chunk as it left the wall (a Debris change's
// piece). False when it was not part of a dressed wall.
bool AppendChunkExterior(const tactics::Scene& scene, const tactics::Obstacle& piece,
                         std::vector<LitTriangleMesh::Vertex>* vertices,
                         std::vector<GLuint>* indices, std::vector<uint8_t>* materials);

// AppendWallMaterials for a debris chunk's own prism (`vertices`, in world
// space at launch): the faces that were the building's outer wall keep its
// finish. Nothing for a chunk thrown again (it no longer sits in its wall).
void AppendChunkWallMaterials(const tactics::Scene& scene, const tactics::Obstacle& piece,
                              const std::vector<LitTriangleMesh::Vertex>& vertices,
                              std::vector<uint8_t>* materials);

}  // namespace gfx
