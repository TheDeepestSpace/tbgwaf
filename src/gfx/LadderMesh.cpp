#include "gfx/LadderMesh.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include "game/Ladder.h"

namespace gfx {
namespace {

constexpr float kRail = 0.055f;     // Rail bar section.
constexpr float kRung = 0.032f;
constexpr float kHoop = 0.035f;
constexpr float kCageFrom = 2.2f;   // Hoops start above head height.
constexpr float kHoopSpacing = 0.75f;
constexpr int kHoopSegments = 7;

// A square bar from `a` to `b`, `w` thick, moved by `move`.
void Bar(const glm::mat4& move, glm::vec3 a, glm::vec3 b, float w, LitVertices* vertices,
         std::vector<GLuint>* indices) {
  const glm::vec3 x = b - a;
  if (glm::length(x) < 1e-4f) return;
  const glm::vec3 dir = glm::normalize(x);
  const glm::vec3 up = std::abs(dir.y) < 0.99f ? glm::vec3(0, 1, 0) : glm::vec3(1, 0, 0);
  const glm::vec3 z = glm::normalize(glm::cross(x, up)) * w;
  const glm::vec3 y = glm::normalize(glm::cross(z, x)) * w;
  const glm::mat4 model(glm::vec4(x, 0), glm::vec4(y, 0), glm::vec4(z, 0),
                        glm::vec4(a - 0.5f * (y + z), 1));
  AppendBoxModel(move * model, vertices, indices);
}

}  // namespace

void AppendLadderSection(const tactics::WallLadder& ladder, const tactics::LadderSection& section,
                         const glm::mat4& move, LitVertices* vertices, std::vector<GLuint>* indices) {
  namespace k = tactics::constants;
  const glm::vec3 n(ladder.normal.x, 0.0f, ladder.normal.y);
  const glm::vec3 along(-ladder.normal.y, 0.0f, ladder.normal.x);
  const glm::vec3 face(ladder.base.x, 0.0f, ladder.base.y);
  const glm::vec3 line = face + n * k::kLadderStandOff;  // Rung line (rail centres).
  const auto at = [](glm::vec3 p, float y) { return glm::vec3(p.x, y, p.z); };
  const float y0 = section.y0, y1 = section.y1;
  // Rails.
  for (float side : {-1.0f, 1.0f}) {
    const glm::vec3 rail = line + along * (side * k::kLadderHalfWidth);
    Bar(move, at(rail, y0), at(rail, y1), kRail, vertices, indices);
    // Wall brackets, near both ends of the section (on wall, not parapet).
    const float top = std::min(y1, ladder.roofY) - 0.3f;
    for (float y : {y0 + 0.3f, top}) {
      if (y < y0 || y > y1) continue;
      Bar(move, at(face + along * (side * k::kLadderHalfWidth), y), at(rail, y), 0.04f, vertices,
          indices);
    }
  }
  // Rungs, evenly up from the ground to the lip.
  const float first = ladder.groundY + k::kLadderRungSpacing;
  for (int r = 0;; ++r) {
    const float y = first + static_cast<float>(r) * k::kLadderRungSpacing;
    if (y > ladder.sill + 0.01f) break;
    if (y < y0 || y >= y1) continue;
    Bar(move, at(line - along * k::kLadderHalfWidth, y), at(line + along * k::kLadderHalfWidth, y),
        kRung, vertices, indices);
  }
  if (!ladder.caged) return;
  // Safety cage: hoops around the climber's back, rail to rail, and three
  // bars tying them together.
  const float cageFrom = ladder.groundY + kCageFrom;
  const float lo = std::max(y0, cageFrom), hi = y1;
  if (hi <= lo) return;
  const float r = k::kLadderCageRadius;
  const glm::vec3 centre = line + n * 0.02f;
  const auto hoopPoint = [&](float a, float y) {
    // a = 0 at one rail side, pi at the other, pi/2 straight out.
    return at(centre + along * (std::cos(a) * r) + n * (std::sin(a) * r), y);
  };
  for (int h = 0;; ++h) {
    const float y = cageFrom + static_cast<float>(h) * kHoopSpacing;
    if (y > ladder.railTop + 1e-3f) break;
    if (y < y0 || y >= y1) continue;
    for (int s = 0; s < kHoopSegments; ++s) {
      const float a0 = glm::pi<float>() * static_cast<float>(s) / kHoopSegments;
      const float a1 = glm::pi<float>() * static_cast<float>(s + 1) / kHoopSegments;
      Bar(move, hoopPoint(a0, y), hoopPoint(a1, y), kHoop, vertices, indices);
    }
    // Hoop ends tie back to the rails.
    Bar(move, hoopPoint(0.0f, y), at(line + along * k::kLadderHalfWidth, y), kHoop, vertices, indices);
    Bar(move, hoopPoint(glm::pi<float>(), y), at(line - along * k::kLadderHalfWidth, y), kHoop,
        vertices, indices);
  }
  for (float a : {0.35f, 0.5f * glm::pi<float>(), glm::pi<float>() - 0.35f}) {
    Bar(move, hoopPoint(a, lo), hoopPoint(a, hi), kHoop, vertices, indices);
  }
}

void BuildLadderMesh(const tactics::Scene& scene, int round, bool executing, float elapsed,
                     LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  for (const tactics::WallLadder& ladder : scene.ladders) {
    for (const tactics::LadderSection& section : ladder.sections) {
      AppendLadderSection(ladder, section,
                          tactics::LadderSectionTransform(section, round, executing, elapsed),
                          &vertices, &indices);
    }
  }
  mesh->SetMesh(vertices, indices);
}

}  // namespace gfx
