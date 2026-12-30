#pragma once
// Issue #522: how far the *drawn* body of a downed figure reaches into the
// deck rails / roof parapets, over every frame of its fall. Shared by
// ragdoll_tests and the scenario `ragdoll_clear_of_rails` assertion.
//
// Deliberately independent of the ragdoll solver's collision code: it
// samples the surface (and centre) of every body part BuildFigure draws --
// head sphere, torso ellipsoid, limb segments and joint balls; the weapon is
// not body -- and measures how deep each sample lies inside a rail's prism.

#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"
#include "game/Unit.h"
#include "gfx/FigureRig.h"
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

// Unit-sphere samples (centre, poles and 10 x 20 latitude/longitude rings).
inline const std::vector<glm::vec3>& SphereSamples() {
  static const std::vector<glm::vec3> samples = [] {
    std::vector<glm::vec3> s{glm::vec3(0.0f), {0.0f, 1.0f, 0.0f}, {0.0f, -1.0f, 0.0f}};
    constexpr int kLat = 10, kLon = 20;
    for (int i = 1; i <= kLat; ++i) {
      const float th = 3.14159265f * static_cast<float>(i) / (kLat + 1);
      for (int j = 0; j < kLon; ++j) {
        const float ph = 6.2831853f * static_cast<float>(j) / kLon;
        s.emplace_back(std::sin(th) * std::cos(ph), std::cos(th), std::sin(th) * std::sin(ph));
      }
    }
    return s;
  }();
  return samples;
}

// Deepest drawn-body penetration into `rails` over every simulated frame of
// `unit`'s fall (unit must be downed with its knockdown started). Uses the
// ragdoll colliders currently set (SetRagdoll*).
inline Penetration DeepestBodyPenetration(tactics::Unit unit,
                                          const std::vector<tactics::MassingDetail>& rails) {
  Penetration worst;
  const glm::vec4 team = unit.team == tactics::Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, 1.0f)
                                                          : glm::vec4(0.9f, 0.25f, 0.22f, 1.0f);
  for (int s = 0; s <= gfx::kRagdollSteps; ++s) {
    unit.knockdownElapsed = static_cast<float>(s) * gfx::kRagdollStep;
    for (const gfx::FigurePart& part : gfx::BuildFigure(unit)) {
      // Body parts are the team-coloured spheres; the weapon is not body.
      if (part.primitive != gfx::FigurePrimitive::Rounded || part.color != team) continue;
      const glm::vec3 centre(part.model[3]);
      const float reach = glm::length(glm::vec3(part.model[0])) +
                          glm::length(glm::vec3(part.model[1])) +
                          glm::length(glm::vec3(part.model[2]));
      for (const tactics::MassingDetail& rail : rails) {
        glm::vec2 lo = rail.footprint[0], hi = lo;
        for (const glm::vec2& q : rail.footprint) {
          lo = glm::min(lo, q);
          hi = glm::max(hi, q);
        }
        if (centre.x + reach < lo.x || centre.x - reach > hi.x || centre.z + reach < lo.y ||
            centre.z - reach > hi.y || centre.y + reach < rail.y0 || centre.y - reach > rail.y1) {
          continue;
        }
        for (const glm::vec3& u : SphereSamples()) {
          const glm::vec3 p(part.model * glm::vec4(u, 1.0f));
          const float depth = DepthInside(rail, p);
          if (depth > worst.depth) worst = {depth, s, p};
        }
      }
    }
  }
  return worst;
}

}  // namespace ragdoll_check
