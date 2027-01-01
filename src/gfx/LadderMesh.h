#pragma once

// Wall ladder geometry (issue #559): rails, rungs, wall brackets and (caged)
// the safety hoops and their bars, one rigid section at a time, so a section
// that came off its wall is drawn whole along its fall.

#include <vector>

#include <GLES3/gl3.h>
#include <glm/glm.hpp>

#include "game/Scene.h"
#include "gfx/Mesh.h"
#include "gfx/StreetFixtureMesh.h"

namespace gfx {

// Appends `section` of `ladder` as placed on its wall, moved by `move`
// (see tactics::LadderSectionTransform).
void AppendLadderSection(const tactics::WallLadder& ladder, const tactics::LadderSection& section,
                         const glm::mat4& move, LitVertices* vertices, std::vector<GLuint>* indices);

// Every ladder of `scene` at the given moment of the round clock.
void BuildLadderMesh(const tactics::Scene& scene, int round, bool executing, float elapsed,
                     LitTriangleMesh* mesh);

}  // namespace gfx
