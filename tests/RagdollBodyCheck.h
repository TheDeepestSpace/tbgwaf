#pragma once
// Issue #522: how far the *drawn* body of a downed figure reaches into the
// deck rails / roof parapets, over every frame of its fall. Shared by
// ragdoll_tests and the scenario `ragdoll_clear_of_rails` assertion.
//
// Deliberately independent of the ragdoll solver's collision code: it
// samples the surface of the skinned body mesh both renderers draw (the
// weapon is not body) and measures how deep each sample lies inside a rail's
// prism.

#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"
#include "game/Unit.h"
#include "gfx/FigureRig.h"
#include "gfx/FigureSkin.h"
#include "gfx/Ragdoll.h"

namespace ragdoll_check {

struct Penetration {
  float depth = 0.0f;  // Deepest sample inside a rail, metres (0 = clear).
  int step = -1;       // Fall frame it happened in.
  glm::vec3 at{0.0f};  // Where.
};

// The rail colliders the ragdoll uses: live DeckRail / Parapet massing.
inline std::vector<tactics::MassingDetail> Rails(const std::vector<tactics::MassingDetail>& massing) {
  std::vector<tactics::MassingDetail> out;
  for (const tactics::MassingDetail& d : massing) {
    const bool rail = d.kind == tactics::MassingDetail::Kind::DeckRail ||
                      d.kind == tactics::MassingDetail::Kind::Parapet;
    if (rail && !d.dead && d.footprint.size() >= 3) out.push_back(d);
  }
  return out;
}

// Depth of `p` inside the convex CCW prism (0 when outside).
inline float DepthInside(const tactics::MassingDetail& d, const glm::vec3& p) {
  float m = std::max(d.y0 - p.y, p.y - d.y1);
  const size_t n = d.footprint.size();
  for (size_t i = 0; i < n && m < 0.0f; ++i) {
    const glm::vec2 a = d.footprint[i], b = d.footprint[(i + 1) % n];
    const glm::vec2 e = b - a;
    const float len = glm::length(e);
    if (len < 1e-6f) continue;
    const glm::vec2 out(e.y / len, -e.x / len);
    m = std::max(m, glm::dot(out, glm::vec2(p.x, p.z) - a));
  }
  return m < 0.0f ? -m : 0.0f;
}

// Surface samples of the skinned body mesh in `unit`'s current pose: every
// vertex and triangle centroid. Rigid attachments (gear, weapon) are not body.
inline std::vector<glm::vec3> BodySamples(const tactics::Unit& unit) {
  const gfx::FigureSkin& skin = gfx::GetFigureSkin();
  const gfx::BoneMatrices palette = gfx::SkinMatrices(gfx::BuildFigurePose(unit).World());
  std::vector<glm::vec3> out;
  out.reserve(skin.vertices.size() + skin.triangles.size() / 3);
  for (const gfx::SkinVertex& v : skin.vertices) out.push_back(gfx::SkinPosition(v, palette));
  for (size_t i = 0; i + 2 < skin.triangles.size(); i += 3) {
    out.push_back((out[skin.triangles[i]] + out[skin.triangles[i + 1]] + out[skin.triangles[i + 2]]) /
                  3.0f);
  }
  return out;
}

// Deepest drawn-body penetration into `rails` over every simulated frame of
// `unit`'s fall (unit must be downed with its knockdown started). Uses the
// ragdoll colliders currently set (SetRagdoll*).
inline Penetration DeepestBodyPenetration(tactics::Unit unit,
                                          const std::vector<tactics::MassingDetail>& rails) {
  Penetration worst;
  for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
    unit.knockdownElapsed = static_cast<float>(s) * gfx::kRagdollStep;
    for (const glm::vec3& p : BodySamples(unit)) {
      for (const tactics::MassingDetail& rail : rails) {
        const float depth = DepthInside(rail, p);
        if (depth > worst.depth) worst = {depth, s, p};
      }
    }
  }
  return worst;
}

}  // namespace ragdoll_check
