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
void AppendBuildingExteriors(const tactics::Scene& scene,
                             std::vector<LitTriangleMesh::Vertex>* vertices,
                             std::vector<GLuint>* indices, std::vector<int>* groups,
                             std::vector<uint8_t>* materials);

}  // namespace gfx
