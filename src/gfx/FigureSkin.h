#pragma once

#include "gfx/FigureRig.h"

namespace gfx {

// The original head, hands and clothing all use the same team paint.
// Gear with its own colours stays on the rigid attachment meshes.
enum class FigureRegion : uint8_t { Team, Skin, Gear };

struct SkinVertex {
  glm::vec3 position;
  glm::vec3 normal;
  std::array<uint8_t, 2> bones;
  glm::vec2 weights;
  FigureRegion region;
};

struct FigureSkin {
  std::vector<SkinVertex> vertices;
  std::vector<uint16_t> triangles;
  std::vector<uint16_t> wire;  // Sparse meridians and parallels, no diagonals.
};

// One immutable bind mesh for the game's single set of proportions.
const FigureSkin& GetFigureSkin();
BoneMatrices SkinMatrices(const BoneMatrices& world);
tactics::AABB FigureBounds(const tactics::Unit& unit);
glm::vec3 SkinPosition(const SkinVertex& vertex, const BoneMatrices& skin);

}  // namespace gfx
