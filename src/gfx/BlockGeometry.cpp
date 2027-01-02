#include "gfx/BlockGeometry.h"

#include <algorithm>
#include <cmath>
#include <numeric>

#include "game/Geometry.h"
#include "gfx/BuildingExterior.h"

namespace gfx {
namespace {

// --- Facade openings as pane extrusions (issue #152 follow-up) ---------------
//
// Windows carry a rectangular frame extruded out of the wall (plus an
// exterior sill on some residential buildings); doors and factory-style
// commercial windows are pushed into the building body instead: the wall
// face gets a real hole (see AppendWallFaceWithHoles) lined with reveal
// faces, the leaf/glazing sits at the back of the niche, and factory
// windows add a grid of mullion bars. Offices keep flatter, thinner frames
// over their full-floor ribbon glazing. All of it stays visual-only: the
// gameplay Obstacle prism is untouched.

// The opening's frame on its wall: `base` is the world point at (u=0, y=0),
// `right` runs along the edge, `normal` points out of the wall.

// The opening's frame on its wall: `base` is the world point at (u=0, y=0),
// `right` runs along the edge, `normal` points out of the wall.
struct OpeningBasis {
  glm::vec3 base{0.0f};
  glm::vec3 right{0.0f};
  glm::vec3 normal{0.0f};
  bool valid = false;
};

OpeningBasis OpeningBasisFor(const tactics::Scene& scene,
                             const tactics::FacadeOpening& opening) {
  OpeningBasis basis;
  // The wall edge: the opening's own once its prism was fractured (it then
  // sits on the pieces left standing), else read off the prism's footprint.
  glm::vec2 a, b;
  if (opening.u1 <= opening.u0 || opening.y1 <= opening.y0 ||
      !tactics::FacadeOpeningEdge(scene, opening, &a, &b)) {
    return basis;
  }
  const float len = glm::length(b - a);
  if (len < 1e-4f) return basis;
  const glm::vec2 dir = (b - a) / len;
  basis.base = glm::vec3(a.x, 0.0f, a.y);
  basis.right = glm::vec3(dir.x, 0.0f, dir.y);
  basis.normal = glm::vec3(dir.y, 0.0f, -dir.x);  // Outward, as AppendPolygonPrism.
  basis.valid = true;
  return basis;
}

// How the opening is built, decided from its kind and building archetype.
struct PaneStyle {
  bool recessed = false;  // Pushed into the wall instead of extruded from it.
  float depth = 0.0f;     // Extrusion out of / recess into the wall.
  float bar = 0.0f;       // Frame bar width (0: no frame, doors).
  bool sill = false;      // Exterior sill under the window.
  int gridU = 1, gridV = 1;  // Mullion grid panes (factory windows).
};

PaneStyle PaneStyleFor(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  if (opening.kind == tactics::FacadeOpening::Kind::Door) return {true, 0.22f, 0.0f, false, 1, 1};
  tactics::BuildingKind kind = tactics::BuildingKind::Residential;
  if (opening.building >= 0 && opening.building < static_cast<int>(scene.buildings.size())) {
    kind = scene.buildings[opening.building].kind;
  }
  // Stable per-building draw for the touches that only some buildings get
  // (residential sills, a factory window's mullion grid).
  uint32_t h = static_cast<uint32_t>(opening.building) * 2654435761u;
  h ^= h >> 16;
  switch (kind) {
    case tactics::BuildingKind::Residential:
      return {false, 0.09f, 0.08f, (h % 100u) < 55u, 1, 1};
    case tactics::BuildingKind::MixedUse:
    case tactics::BuildingKind::Civic:
      return {false, 0.09f, 0.08f, false, 1, 1};
    case tactics::BuildingKind::Office:  // Flatter, thinner ribbon framing.
    case tactics::BuildingKind::Garage:
      return {false, 0.03f, 0.05f, false, 1, 1};
    case tactics::BuildingKind::Commercial: {  // Factory-style grid panes.
      constexpr int kGrids[4][2] = {{3, 3}, {4, 4}, {3, 4}, {4, 3}};
      const int* grid = kGrids[h % 4u];
      return {true, 0.16f, 0.06f, false, grid[0], grid[1]};
    }
  }
  return {false, 0.09f, 0.08f, false, 1, 1};
}

bool OpeningRecessed(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  return PaneStyleFor(scene, opening).recessed;
}

// An enterable building's doorway is a real gap in its walls (cut by
// EmitHollowBuilding); its Door record exists so the see-through pass can
// outline it like the windows, and must get no pane geometry or recessed
// niche — a leaf at the back of a niche would plug the open doorway.
bool OpeningIsRealGap(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  return opening.kind == tactics::FacadeOpening::Kind::Door && opening.building >= 0 &&
         opening.building < static_cast<int>(scene.buildings.size()) &&
         scene.buildings[opening.building].enterable;
}

// The volume of a box in the opening's wall frame (see AppendOpeningBox).
void AddOpeningSolid(const OpeningBasis& f, float u0, float u1, float y0, float y1, float d0,
                     float d1, std::vector<tactics::Obstacle>* solids) {
  if (!solids) return;
  tactics::Obstacle o;
  for (const glm::vec3& p : {f.base + f.right * u0 + f.normal * d0,
                             f.base + f.right * u1 + f.normal * d0,
                             f.base + f.right * u1 + f.normal * d1,
                             f.base + f.right * u0 + f.normal * d1}) {
    o.footprint.emplace_back(p.x, p.z);
  }
  o.bounds.min = glm::vec3(1e9f, y0, 1e9f);
  o.bounds.max = glm::vec3(-1e9f, y1, -1e9f);
  for (const glm::vec2& p : o.footprint) {
    o.bounds.min.x = std::min(o.bounds.min.x, p.x);
    o.bounds.min.z = std::min(o.bounds.min.z, p.y);
    o.bounds.max.x = std::max(o.bounds.max.x, p.x);
    o.bounds.max.z = std::max(o.bounds.max.z, p.y);
  }
  solids->push_back(std::move(o));
}

// A box in the opening's wall frame: u along the edge, y up, d along the
// outward normal (negative reaches into the wall). `skipBack` leaves out the
// -normal face when it rests flush against the wall.
void AppendOpeningBox(const OpeningBasis& f, float u0, float u1, float y0, float y1, float d0,
                      float d1, bool skipBack, LitVertices* vertices,
                      std::vector<GLuint>* indices, std::vector<tactics::Obstacle>* solids) {
  if (u1 - u0 < 1e-4f || y1 - y0 < 1e-4f || d1 - d0 < 1e-4f) return;
  AddOpeningSolid(f, u0, u1, y0, y1, d0, d1, solids);
  const auto at = [&](float u, float y, float d) {
    return f.base + f.right * u + glm::vec3(0.0f, y, 0.0f) + f.normal * d;
  };
  const glm::vec3 U = f.right * (u1 - u0);
  const glm::vec3 Y(0.0f, y1 - y0, 0.0f);
  const glm::vec3 D = f.normal * (d1 - d0);
  AppendQuad(at(u0, y0, d1), U, Y, vertices, indices);                    // Front.
  if (!skipBack) AppendQuad(at(u1, y0, d0), -U, Y, vertices, indices);    // Back.
  AppendQuad(at(u0, y0, d0), D, Y, vertices, indices);                    // Left.
  AppendQuad(at(u1, y0, d1), -D, Y, vertices, indices);                   // Right.
  AppendQuad(at(u0, y1, d1), U, -D, vertices, indices);                   // Top.
  AppendQuad(at(u0, y0, d0), U, D, vertices, indices);                    // Bottom.
}

// One facade opening's geometry for `part`; see the section comment above
// for the shapes per kind.
void AppendFacadeOpening(const tactics::Scene& scene, const tactics::FacadeOpening& opening,
                         LitVertices* vertices, std::vector<GLuint>* indices,
                         std::vector<tactics::Obstacle>* solids) {
  if (OpeningIsRealGap(scene, opening)) return;
  const OpeningBasis f = OpeningBasisFor(scene, opening);
  if (!f.valid) return;
  const PaneStyle style = PaneStyleFor(scene, opening);
  const float u0 = opening.u0, u1 = opening.u1, y0 = opening.y0, y1 = opening.y1;
  const auto quad = [&](float qu0, float qu1, float qy0, float qy1, float d) {
    const glm::vec3 a = f.base + f.right * qu0 + glm::vec3(0.0f, qy0, 0.0f) + f.normal * d;
    AppendQuad(a, f.right * (qu1 - qu0), glm::vec3(0.0f, qy1 - qy0, 0.0f), vertices, indices);
  };
  if (style.recessed && opening.detached) {
    // Its prism was fractured: the standing pieces have no niche cut for it,
    // so the pane and its mullions sit flush on the wall face instead.
    const float bar = style.bar;
    for (int i = 1; i < style.gridU; ++i) {
      const float u = u0 + (u1 - u0) * static_cast<float>(i) / style.gridU;
      AppendOpeningBox(f, u - 0.5f * bar, u + 0.5f * bar, y0, y1, 0.0f, 0.05f, true, vertices,
                       indices, solids);
    }
    for (int i = 1; i < style.gridV; ++i) {
      const float y = y0 + (y1 - y0) * static_cast<float>(i) / style.gridV;
      AppendOpeningBox(f, u0, u1, y - 0.5f * bar, y + 0.5f * bar, 0.0f, 0.05f, true, vertices,
                       indices, solids);
    }
    quad(u0, u1, y0, y1, 0.015f);
    return;
  }
  if (style.recessed) {
    const float d = style.depth;
    {
      // Reveal faces lining the niche, wound to face into it.
      const glm::vec3 Y(0.0f, y1 - y0, 0.0f);
      const glm::vec3 U = f.right * (u1 - u0);
      const glm::vec3 D = f.normal * d;
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y0, 0.0f), -D, Y, vertices, indices);
      AppendQuad(f.base + f.right * u1 + glm::vec3(0.0f, y0, 0.0f) - D, D, Y, vertices, indices);
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y1, 0.0f) - D, U, D, vertices, indices);
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y0, 0.0f), U, -D, vertices, indices);
      // Factory windows: mullion bars gridding the glazing at the niche back.
      const float bar = style.bar;
      for (int i = 1; i < style.gridU; ++i) {
        const float u = u0 + (u1 - u0) * static_cast<float>(i) / style.gridU;
        AppendOpeningBox(f, u - 0.5f * bar, u + 0.5f * bar, y0, y1, -d, -d + 0.10f, true,
                         vertices, indices, solids);
      }
      for (int i = 1; i < style.gridV; ++i) {
        const float y = y0 + (y1 - y0) * static_cast<float>(i) / style.gridV;
        AppendOpeningBox(f, u0, u1, y - 0.5f * bar, y + 0.5f * bar, -d, -d + 0.10f, true,
                         vertices, indices, solids);
      }
    }
    quad(u0, u1, y0, y1, -d);  // Back of the niche.
    return;
  }
  // Extruded frame: four bars ringing the rect, emitted as one ring (its
  // front, outer and inner faces) rather than four boxes, whose butted
  // faces would only be hidden inside it. Frames are most of a city's
  // facade triangles, so the 24 instead of 40 per window add up.
  const float bar = std::min({style.bar, 0.25f * (y1 - y0), 0.25f * (u1 - u0)});
  if (bar > 1e-3f) {
    const float d = style.depth;
    const auto at = [&](float u, float y, float depth) {
      return f.base + f.right * u + glm::vec3(0.0f, y, 0.0f) + f.normal * depth;
    };
    const glm::vec3 D = f.normal * d;
    const glm::vec3 U = f.right * (u1 - u0), innerU = f.right * (u1 - u0 - 2.0f * bar);
    const glm::vec3 Y(0.0f, y1 - y0, 0.0f), innerY(0.0f, y1 - y0 - 2.0f * bar, 0.0f);
    const glm::vec3 barU = f.right * bar, barY(0.0f, bar, 0.0f);
    // The front is mitred, so its only edges are the frame's true rims.
    const auto front = [&](float au, float ay, float bu, float by, float cu, float cy, float du,
                           float dy) {
      const GLuint i = static_cast<GLuint>(vertices->size());
      vertices->insert(vertices->end(), {{at(au, ay, d), f.normal},
                                         {at(bu, by, d), f.normal},
                                         {at(cu, cy, d), f.normal},
                                         {at(du, dy, d), f.normal}});
      indices->insert(indices->end(), {i, i + 1, i + 2, i, i + 2, i + 3});
    };
    const float iu0 = u0 + bar, iu1 = u1 - bar, iy0 = y0 + bar, iy1 = y1 - bar;
    front(u0, y0, u1, y0, iu1, iy0, iu0, iy0);  // Bottom bar,
    front(iu0, iy1, iu1, iy1, u1, y1, u0, y1);  // top bar,
    front(u0, y0, iu0, iy0, iu0, iy1, u0, y1);  // left bar,
    front(iu1, iy0, u1, y0, u1, y1, iu1, iy1);  // right bar.
    AddOpeningSolid(f, u0, u1, y0, iy0, 0.0f, d, solids);
    AddOpeningSolid(f, u0, u1, iy1, y1, 0.0f, d, solids);
    AddOpeningSolid(f, u0, iu0, iy0, iy1, 0.0f, d, solids);
    AddOpeningSolid(f, iu1, u1, iy0, iy1, 0.0f, d, solids);
    AppendQuad(at(u0, y0, 0.0f), U, D, vertices, indices);                    // Outer: bottom,
    AppendQuad(at(u0, y1, d), U, -D, vertices, indices);                      // top,
    AppendQuad(at(u0, y0, 0.0f), D, Y, vertices, indices);                    // left,
    AppendQuad(at(u1, y0, d), -D, Y, vertices, indices);                      // right.
    AppendQuad(at(u0 + bar, y0 + bar, d), innerU, -D, vertices, indices);     // Inner: bottom,
    AppendQuad(at(u0 + bar, y1 - bar, 0.0f), innerU, D, vertices, indices);   // top,
    AppendQuad(at(u0 + bar, y0 + bar, d), -D, innerY, vertices, indices);     // left,
    AppendQuad(at(u1 - bar, y0 + bar, 0.0f), D, innerY, vertices, indices);   // right.
    if (style.sill) {
      AppendOpeningBox(f, u0 - 0.08f, u1 + 0.08f, y0 - 0.08f, y0, 0.0f, 0.14f, true, vertices,
                       indices, solids);
    }
  }
}

}  // namespace

// Unnormalised polygon normal (Newell), so collinear leading vertices --
// fracture cells have plenty -- cannot zero it the way a cross product of the
// first three vertices does (a NaN normal made the drawn floor top vanish).
glm::vec3 PolygonNormal(const std::vector<glm::vec3>& polygon) {
  glm::vec3 n(0.0f);
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec3& a = polygon[i];
    const glm::vec3& b = polygon[(i + 1) % polygon.size()];
    n.x += (a.y - b.y) * (a.z + b.z);
    n.y += (a.z - b.z) * (a.x + b.x);
    n.z += (a.x - b.x) * (a.y + b.y);
  }
  return n;
}


// A quad from corner `a` spanned by `right` and `up`, facing up-cross-right
// (the clockwise-outward winding the scene meshes use throughout).
void AppendQuad(glm::vec3 a, glm::vec3 right, glm::vec3 up, LitVertices* vertices,
                std::vector<GLuint>* indices) {
  const glm::vec3 n = glm::normalize(glm::cross(up, right));
  const GLuint i = static_cast<GLuint>(vertices->size());
  vertices->insert(vertices->end(), {{a, n}, {a + right, n}, {a + right + up, n}, {a + up, n}});
  indices->insert(indices->end(), {i, i + 1, i + 2, i, i + 2, i + 3});
}

// One wall face of a prism (edge a->b, heights lo..hi) minus the `holes`
// rectangles (u0, y0, u1, y1 along the edge): recessed facade openings
// (doors, factory windows) show their niche instead of a flat wall. The
// face is split into vertical strips at every hole edge; each strip emits
// the wall pieces between the holes stacked inside it.
void AppendWallFaceWithHoles(glm::vec2 a, glm::vec2 b, float lo, float hi,
                             const std::vector<glm::vec4>& holes, LitVertices* vertices,
                             std::vector<GLuint>* indices) {
  const float len = glm::distance(a, b);
  if (len < 1e-4f) return;
  const glm::vec2 dir = (b - a) / len;
  const glm::vec3 right(dir.x, 0.0f, dir.y);
  constexpr float kEps = 1e-3f;
  std::vector<float> cuts{0.0f, len};
  for (const glm::vec4& h : holes) {
    cuts.push_back(glm::clamp(h.x, 0.0f, len));
    cuts.push_back(glm::clamp(h.z, 0.0f, len));
  }
  std::sort(cuts.begin(), cuts.end());
  std::vector<float> levels;
  for (const glm::vec4& h : holes) {
    levels.push_back(h.y);
    levels.push_back(h.w);
  }
  std::sort(levels.begin(), levels.end());
  const auto rect = [&](float u0, float u1, float y0, float y1) {
    if (u1 - u0 < kEps || y1 - y0 < kEps) return;
    const glm::vec2 p = a + dir * u0;
    AppendQuad(glm::vec3(p.x, y0, p.y), right * (u1 - u0), glm::vec3(0.0f, y1 - y0, 0.0f),
               vertices, indices);
  };
  for (size_t i = 0; i + 1 < cuts.size(); ++i) {
    const float u0 = cuts[i], u1 = cuts[i + 1];
    if (u1 - u0 < kEps) continue;
    std::vector<glm::vec2> spans;  // y-ranges the holes cover in this strip.
    for (const glm::vec4& h : holes) {
      if (h.x <= u0 + kEps && h.z >= u1 - kEps) {
        spans.emplace_back(glm::clamp(h.y, lo, hi), glm::clamp(h.w, lo, hi));
      }
    }
    std::sort(spans.begin(), spans.end(),
              [](const glm::vec2& p, const glm::vec2& q) { return p.x < q.x; });
    // Also split at every hole's top and bottom, so each piece sits beside
    // at most one hole edge per side (the soft bevel has four edge slots).
    const auto pieces = [&](float y0, float y1) {
      for (const float cut : levels) {
        if (cut > y0 + kEps && cut < y1 - kEps) {
          rect(u0, u1, y0, cut);
          y0 = cut;
        }
      }
      rect(u0, u1, y0, y1);
    };
    float y = lo;
    for (const glm::vec2& s : spans) {
      pieces(y, s.x);
      y = std::max(y, s.y);
    }
    pieces(y, hi);
  }
}

// A fractured wall piece with a wall-plane silhouette (Obstacle::profile):
// the convex (u, y) polygon extruded through the wall's thickness, so the
// drawn torn edges match the gameplay raycast exactly.
void AppendProfilePiece(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  const std::vector<glm::vec2>& fp = obstacle.footprint;
  const std::vector<glm::vec2>& profile = obstacle.profile;
  const glm::vec2 a = fp[0];
  const glm::vec2 ab = fp[1] - a;
  const float len = glm::length(ab);
  if (len < 1e-5f) return;
  const glm::vec2 d = ab / len;
  const glm::vec2 tv = fp[3] - fp[0];
  auto at = [&](const glm::vec2& p, float side) {
    const glm::vec2 xz = a + d * p.x + tv * side;
    return glm::vec3(xz.x, p.y, xz.y);
  };
  auto triangle = [&](glm::vec3 p, glm::vec3 q, glm::vec3 r, glm::vec3 normal) {
    AppendTriangle(p, q, r, normal, vertices, indices);
  };
  const glm::vec3 outNormal(d.y, 0.0f, -d.x);  // As AppendPolygonPrism's faces.
  // Both wall faces (the profile polygon is CCW seen from the +normal side).
  for (size_t i = 1; i + 1 < profile.size(); ++i) {
    triangle(at(profile[0], 0.0f), at(profile[i], 0.0f), at(profile[i + 1], 0.0f), outNormal);
    triangle(at(profile[0], 1.0f), at(profile[i + 1], 1.0f), at(profile[i], 1.0f), -outNormal);
  }
  // The rim: one quad per profile edge, through the thickness.
  for (size_t i = 0; i < profile.size(); ++i) {
    const glm::vec2 p = profile[i], q = profile[(i + 1) % profile.size()];
    const glm::vec3 p0 = at(p, 0.0f), q0 = at(q, 0.0f);
    const glm::vec3 p1 = at(p, 1.0f), q1 = at(q, 1.0f);
    const glm::vec2 edge = q - p;
    const float edgeLen = glm::length(edge);
    if (edgeLen < 1e-6f) continue;
    // Edge normal in the wall plane (outward for a CCW profile), to world.
    const glm::vec2 n2(edge.y / edgeLen, -edge.x / edgeLen);
    const glm::vec3 normal = glm::normalize(glm::vec3(d.x, 0.0f, d.y) * n2.x +
                                            glm::vec3(0.0f, 1.0f, 0.0f) * n2.y);
    triangle(p0, q1, q0, normal);  // Clockwise outward, as the prism faces.
    triangle(p0, p1, q1, normal);
  }
}

// `holesPerEdge` (optional, indexed like the footprint's edges) cuts the
// listed opening rectangles out of the wall faces; see
// AppendWallFaceWithHoles. Box-bounds obstacles never carry openings.
void AppendPolygonPrism(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices,
                        const std::vector<std::vector<glm::vec4>>* holesPerEdge) {
  if (obstacle.profile.size() >= 3 && obstacle.footprint.size() == 4) {
    AppendProfilePiece(obstacle, vertices, indices);
    return;
  }
  const std::vector<glm::vec2> polygon = tactics::ObstacleFootprint(obstacle);
  auto triangle = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 normal) {
    AppendTriangle(a, b, c, normal, vertices, indices);
  };
  const float lo = obstacle.bounds.min.y, hi = obstacle.bounds.max.y;
  if (polygon.size() <= 4) {
    for (size_t i = 1; i + 1 < polygon.size(); ++i) {
      triangle({polygon[0].x, hi, polygon[0].y}, {polygon[i].x, hi, polygon[i].y},
               {polygon[i + 1].x, hi, polygon[i + 1].y}, {0.0f, 1.0f, 0.0f});
      triangle({polygon[0].x, lo, polygon[0].y}, {polygon[i + 1].x, lo, polygon[i + 1].y},
               {polygon[i].x, lo, polygon[i].y}, {0.0f, -1.0f, 0.0f});
    }
  } else {
    // Larger caps fan from the centroid, so each triangle touches at most
    // three footprint edges and the soft bevel's four edge slots cover
    // every edge near it (issue #507; see StampBevel).
    glm::vec2 c(0.0f);
    for (const glm::vec2& p : polygon) c += p;
    c /= static_cast<float>(polygon.size());
    for (size_t i = 0; i < polygon.size(); ++i) {
      const glm::vec2 p = polygon[i], q = polygon[(i + 1) % polygon.size()];
      triangle({c.x, hi, c.y}, {p.x, hi, p.y}, {q.x, hi, q.y}, {0.0f, 1.0f, 0.0f});
      triangle({c.x, lo, c.y}, {q.x, lo, q.y}, {p.x, lo, p.y}, {0.0f, -1.0f, 0.0f});
    }
  }
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    if (holesPerEdge && i < holesPerEdge->size() && !(*holesPerEdge)[i].empty() &&
        !obstacle.footprint.empty()) {
      AppendWallFaceWithHoles(a, b, lo, hi, (*holesPerEdge)[i], vertices, indices);
      continue;
    }
    const glm::vec2 edge = glm::normalize(b - a);
    const glm::vec3 normal(edge.y, 0.0f, -edge.x);
    const glm::vec3 a0(a.x, lo, a.y), a1(a.x, hi, a.y);
    const glm::vec3 b0(b.x, lo, b.y), b1(b.x, hi, b.y);
    const GLuint j = static_cast<GLuint>(vertices->size());
    vertices->insert(vertices->end(), {{a0, normal}, {b0, normal}, {b1, normal}, {a1, normal}});
    indices->insert(indices->end(), {j, j + 1, j + 2, j, j + 2, j + 3});
  }
}

// `hiddenEdges[i]` (optional) skips the side wall under polygon edge i, for
// edges butted against a neighbouring slab: the wall would only show as a
// seam, most visibly through the faded see-through pass.
void AppendSurfacePatch(const std::vector<glm::vec3>& polygon, float thickness,
                        LitVertices* vertices, std::vector<GLuint>* indices,
                        const std::vector<char>* hiddenEdges) {
  if (polygon.size() < 3) return;
  glm::vec3 topNormal = PolygonNormal(polygon);
  if (glm::length(topNormal) < 1e-9f) return;
  topNormal = glm::normalize(topNormal);
  if (topNormal.y < 0.0f) topNormal = -topNormal;
  auto triangle = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 normal) {
    AppendTriangle(a, b, c, normal, vertices, indices);
  };
  for (size_t i = 1; i + 1 < polygon.size(); ++i) {
    triangle(polygon[0], polygon[i], polygon[i + 1], topNormal);
    if (thickness > 0.0f) {
      triangle(polygon[0] - glm::vec3(0, thickness, 0),
               polygon[i + 1] - glm::vec3(0, thickness, 0),
               polygon[i] - glm::vec3(0, thickness, 0), -topNormal);
    }
  }
  glm::vec3 centre(0.0f);
  for (const glm::vec3& v : polygon) centre += v / static_cast<float>(polygon.size());
  if (thickness > 0.0f) {
    for (size_t i = 0; i < polygon.size(); ++i) {
      if (hiddenEdges && (*hiddenEdges)[i]) continue;
      const glm::vec3 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
      glm::vec3 normal = glm::cross(b - a, glm::vec3(0, -1, 0));
      if (glm::length(normal) > 1e-6f) normal = glm::normalize(normal);
      // Outward whichever way the polygon winds (the soft bevel reads it).
      if (glm::dot(normal, a - centre) < 0.0f) normal = -normal;
      triangle(a, b - glm::vec3(0, thickness, 0), b, normal);
      triangle(a, a - glm::vec3(0, thickness, 0), b - glm::vec3(0, thickness, 0), normal);
    }
  }
}

// Steps drawn over a stair flight (WalkSurface::stair, roadmap 5.5): the
// flight is a sloped quad whose two lowest vertices form the bottom edge and
// two highest the top edge. Each step is a flat tread at the slope's height
// at its upper end, a vertical riser at its lower end and two side
// triangles, so a sawtooth sits on the slab that movement actually follows.
// Non-quads (or flat patches) fall back to nothing extra.
void AppendStairSteps(const std::vector<glm::vec3>& quad, LitVertices* vertices,
                      std::vector<GLuint>* indices) {
  if (quad.size() != 4) return;
  // Pair the vertices: bottom edge = the two lowest, top edge = the rest,
  // matched so the two side rails do not cross.
  std::vector<int> order = {0, 1, 2, 3};
  std::sort(order.begin(), order.end(), [&](int a, int b) { return quad[a].y < quad[b].y; });
  glm::vec3 b0 = quad[order[0]], b1 = quad[order[1]];
  glm::vec3 t0 = quad[order[2]], t1 = quad[order[3]];
  const float rise = 0.5f * (t0.y + t1.y) - 0.5f * (b0.y + b1.y);
  if (rise < 0.1f) return;
  if (glm::distance(b0, t0) + glm::distance(b1, t1) > glm::distance(b0, t1) + glm::distance(b1, t0)) {
    std::swap(t0, t1);
  }
  constexpr float kRiser = 0.19f;
  const int steps = std::max(1, static_cast<int>(std::lround(rise / kRiser)));
  const glm::vec3 along0 = t0 - b0, along1 = t1 - b1;  // Lower to upper rail.
  glm::vec3 across = b1 - b0;
  const glm::vec3 up(0.0f, 1.0f, 0.0f);
  glm::vec3 forward = glm::normalize(glm::vec3(along0.x + along1.x, 0.0f, along0.z + along1.z));
  if (glm::dot(glm::cross(across, forward), up) < 0.0f) {
    // Make (across, forward, up) right-handed so faces wind outward.
    std::swap(b0, b1);
    std::swap(t0, t1);
    across = -across;
  }
  auto tri = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 n) {
    AppendTriangle(a, b, c, n, vertices, indices);
  };
  for (int i = 0; i < steps; ++i) {
    const float s0 = static_cast<float>(i) / steps, s1 = static_cast<float>(i + 1) / steps;
    // Slope points at the step's lower and upper ends on both rails.
    const glm::vec3 lo0 = b0 + (t0 - b0) * s0, lo1 = b1 + (t1 - b1) * s0;
    const glm::vec3 hi0 = b0 + (t0 - b0) * s1, hi1 = b1 + (t1 - b1) * s1;
    const float treadY = 0.5f * (hi0.y + hi1.y);
    const glm::vec3 r0(lo0.x, treadY, lo0.z), r1(lo1.x, treadY, lo1.z);  // Riser top corners.
    // Tread (up), riser (facing down the flight), two side triangles.
    tri(r0, r1, glm::vec3(hi1.x, treadY, hi1.z), up);
    tri(r0, glm::vec3(hi1.x, treadY, hi1.z), glm::vec3(hi0.x, treadY, hi0.z), up);
    tri(lo0, r1, r0, -forward);
    tri(lo0, lo1, r1, -forward);
    const glm::vec3 side = glm::normalize(across);
    tri(lo1, glm::vec3(hi1.x, treadY, hi1.z), r1, side);   // Right side (b1 rail).
    tri(lo0, r0, glm::vec3(hi0.x, treadY, hi0.z), -side);  // Left side (b0 rail).
  }
}

void AppendTankFittings(const tactics::MassingDetail& tank, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  const auto& ring = tank.footprint;
  const glm::vec2 center = (ring[0] + ring[ring.size() / 2]) * 0.5f;
  const float height = tank.y1 - tank.y0;
  // The hoops get closer together towards the bottom of the drum.
  tactics::Obstacle hoop;
  for (const auto& p : ring) hoop.footprint.push_back(center + (p - center) * 1.04f);
  for (float t : {0.04f, 0.16f, 0.32f, 0.53f, 0.76f}) {
    hoop.bounds.min.y = tank.y0 + height * t;
    hoop.bounds.max.y = hoop.bounds.min.y + 0.035f;
    AppendPolygonPrism(hoop, vertices, indices);
  }
  // Overhanging eave and shallow conical lid.
  for (auto& p : hoop.footprint) p += (p - center) * 0.05f;
  hoop.bounds.min.y = tank.y1 - 0.055f;
  hoop.bounds.max.y = tank.y1;
  AppendPolygonPrism(hoop, vertices, indices);
  const glm::vec3 apex(center.x, tank.y1 + tank.tankRoofRise, center.y);
  const auto rim = [&](size_t i) {
    const auto& p = hoop.footprint[i % ring.size()];
    return glm::vec3(p.x, tank.y1, p.y);
  };
  for (size_t i = 0; i < ring.size(); ++i) {
    const auto a = rim(i), b = rim(i + 1);
    AppendTriangle(a, b, apex, glm::normalize(glm::cross(apex - a, b - a)), vertices, indices);
  }

  // Raised vent at the peak.
  for (auto& p : hoop.footprint) p = center + (p - center) * 0.09f;
  hoop.bounds.min.y = apex.y - 0.06f;
  hoop.bounds.max.y = apex.y + 0.07f;
  AppendPolygonPrism(hoop, vertices, indices);

  // A short service ladder, mounted off the first facet to clear the hoops.
  const glm::vec2 mid = (ring[0] + ring[1]) * 0.5f;
  const glm::vec2 dir = glm::normalize(ring[1] - ring[0]);
  const OpeningBasis face{{mid.x, 0, mid.y}, {dir.x, 0, dir.y}, {dir.y, 0, -dir.x}, true};
  for (float x : {-0.17f, 0.17f}) {
    AppendOpeningBox(face, x - 0.02f, x + 0.02f, tank.y0, tank.y1 + 0.12f,
                     0.08f, 0.12f, false, vertices, indices, nullptr);
    for (float y : {tank.y0 + 0.1f, tank.y1 - 0.1f}) {
      AppendOpeningBox(face, x - 0.02f, x + 0.02f, y, y + 0.04f, -0.04f, 0.08f,
                       true, vertices, indices, nullptr);
    }
  }
  for (float y = tank.y0 + 0.22f; y < tank.y1; y += 0.25f) {
    AppendOpeningBox(face, -0.15f, 0.15f, y, y + 0.03f, 0.085f, 0.115f, false, vertices, indices, nullptr);
  }
}

void AppendMassingPrism(const tactics::MassingDetail& detail, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  if (detail.top.size() == detail.footprint.size() && detail.top.size() >= 3 &&
      detail.depth > 0.0f) {
    AppendSurfacePatch(detail.top, detail.depth, vertices, indices);
    return;
  }
  if (detail.footprint.size() < 3 || detail.y1 <= detail.y0) return;
  tactics::Obstacle prism;
  prism.footprint = detail.footprint;
  prism.bounds.min.y = detail.y0;
  prism.bounds.max.y = detail.y1;
  AppendPolygonPrism(prism, vertices, indices);
}

// Keep the lid and fittings out of the FOV depth maps. Sight tests use
// the drum alone, while lighting and the see-through pass use the full mesh.
void AppendMassingDetail(const tactics::MassingDetail& detail, LitVertices* vertices,
                         std::vector<GLuint>* indices, std::vector<uint8_t>* materials) {
  const size_t start = vertices->size();
  AppendMassingPrism(detail, vertices, indices);
  if (detail.tankRoofRise <= 0 || detail.dead) return;
  if (materials) {
    materials->resize(start, 0);
    materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Copper));
  }
  AppendTankFittings(detail, vertices, indices);
  if (materials) materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Iron));
}

// Edges of `surface` shared (same endpoints, either direction) with one of its
// chain neighbours, i.e. the joints between consecutive deck/ramp slabs.
std::vector<char> SharedEdges(const std::vector<tactics::WalkSurface>& surfaces,
                              const tactics::WalkSurface& surface) {
  const std::vector<glm::vec3>& v = surface.vertices;
  std::vector<char> shared(v.size(), 0);
  auto same = [](const glm::vec3& p, const glm::vec3& q) { return glm::distance(p, q) < 1e-3f; };
  for (int neighbor : surface.neighbors) {
    const std::vector<glm::vec3>& w = surfaces[neighbor].vertices;
    for (size_t i = 0; i < v.size(); ++i) {
      const glm::vec3& a = v[i];
      const glm::vec3& b = v[(i + 1) % v.size()];
      for (size_t j = 0; j < w.size(); ++j) {
        const glm::vec3& c = w[j];
        const glm::vec3& d = w[(j + 1) % w.size()];
        if ((same(a, c) && same(b, d)) || (same(a, d) && same(b, c))) shared[i] = 1;
      }
    }
  }
  return shared;
}

// One walk surface exactly as the deck mesh draws it (slab with shared chain
// edges hidden, steps over a stair flight), for the per-surface see-through
// re-draw.
void AppendWalkSurface(const std::vector<tactics::WalkSurface>& surfaces, int index,
                       LitVertices* vertices, std::vector<GLuint>* indices) {
  const tactics::WalkSurface& surface = surfaces[index];
  const std::vector<char> hidden = SharedEdges(surfaces, surface);
  AppendSurfacePatch(surface.vertices, tactics::kDeckThickness, vertices, indices, &hidden);
  if (surface.stair) AppendStairSteps(surface.vertices, vertices, indices);
}

// Opening rectangles each obstacle's wall faces must cut out (recessed
// doors and factory windows), keyed by obstacle index, per footprint edge:
// (u0, y0, u1, y1) along the edge, as AppendWallFaceWithHoles reads them.
std::unordered_map<int, std::vector<std::vector<glm::vec4>>> RecessHolesByObstacle(
    const tactics::Scene& scene) {
  std::unordered_map<int, std::vector<std::vector<glm::vec4>>> holes;
  for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
    if (o.dead) continue;
    if (o.detached || OpeningIsRealGap(scene, o) || !OpeningRecessed(scene, o)) continue;
    if (o.obstacle < 0 || o.obstacle >= static_cast<int>(scene.obstacles.size())) continue;
    const tactics::Obstacle& wall = scene.obstacles[o.obstacle];
    if (wall.footprint.empty() || o.wallEdge < 0 ||
        o.wallEdge >= static_cast<int>(wall.footprint.size())) {
      continue;
    }
    auto& perEdge = holes[o.obstacle];
    perEdge.resize(wall.footprint.size());
    perEdge[o.wallEdge].emplace_back(o.u0, o.y0, o.u1, o.y1);
  }
  return holes;
}

std::vector<BevelNiche> RecessNiches(const tactics::Scene& scene) {
  std::vector<BevelNiche> niches;
  for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
    if (o.dead || o.detached || OpeningIsRealGap(scene, o)) continue;
    const PaneStyle style = PaneStyleFor(scene, o);
    if (!style.recessed) continue;
    if (o.obstacle < 0 || o.obstacle >= static_cast<int>(scene.obstacles.size())) continue;
    const std::vector<glm::vec2>& fp = scene.obstacles[o.obstacle].footprint;
    if (fp.empty() || o.wallEdge < 0 || o.wallEdge >= static_cast<int>(fp.size())) continue;
    const OpeningBasis basis = OpeningBasisFor(scene, o);
    if (!basis.valid) continue;
    niches.push_back({o.obstacle,
                      {basis.base.x, basis.base.z},
                      {basis.right.x, basis.right.z},
                      o.u0,
                      o.u1,
                      o.y0,
                      o.y1,
                      style.depth});
  }
  return niches;
}

namespace {

std::vector<BevelTriangle> Triangles(const LitVertices& vertices,
                                     const std::vector<GLuint>& indices,
                                     const std::vector<size_t>& triangles) {
  std::vector<BevelTriangle> out;
  out.reserve(triangles.size());
  for (const size_t t : triangles) {
    out.push_back({vertices[indices[t]].pos, vertices[indices[t + 1]].pos,
                   vertices[indices[t + 2]].pos, vertices[indices[t]].normal});
  }
  return out;
}

// Cuts triangles across the ends of their block's edges: wherever a triangle
// reaches from alongside an edge to past its end, within the bevel's reach
// of the line, it is split square to the edge there, so no triangle carries
// an edge's line on into a covered stretch. The pieces replace their
// triangle in place: `groups` (per triangle, optional), `materials` (per
// vertex, optional) and `detail` (an index offset, optional) follow.
// `blockFor(triangle number)` names each one's block.
template <class BlockFor>
void SplitAtEdgeEnds(const BlockFor& blockFor, LitVertices* vertices, std::vector<GLuint>* indices,
                     size_t firstIndex, std::vector<int>* groups,
                     std::vector<uint8_t>* materials, size_t* detail) {
  constexpr float kMargin = 5e-3f;
  constexpr float kOverrun = 0.02f;  // Bevel past an end too short to see.
  std::vector<GLuint> out(indices->begin(), indices->begin() + firstIndex);
  std::vector<int> outGroups;
  if (groups) outGroups.assign(groups->begin(), groups->begin() + firstIndex / 3);
  size_t outDetail = 0;
  struct Tri {
    GLuint v[3];
  };
  std::vector<Tri> work;
  // Cuts `tri` by the plane dot(x - origin, dir) == 0 into `work`.
  const auto cut = [&](const Tri& tri, const glm::vec3& origin, const glm::vec3& dir) {
    float side[3];
    for (int k = 0; k < 3; ++k) {
      side[k] = glm::dot((*vertices)[tri.v[k]].pos - origin, dir);
      if (std::fabs(side[k]) < 1e-4f) side[k] = 0.0f;
    }
    std::vector<GLuint> behind, ahead;
    for (int k = 0; k < 3; ++k) {
      const int n = (k + 1) % 3;
      if (side[k] <= 0.0f) behind.push_back(tri.v[k]);
      if (side[k] >= 0.0f) ahead.push_back(tri.v[k]);
      if (side[k] * side[n] >= 0.0f) continue;
      const float t = side[k] / (side[k] - side[n]);
      const glm::vec3 p = (*vertices)[tri.v[k]].pos, q = (*vertices)[tri.v[n]].pos;
      const GLuint m = static_cast<GLuint>(vertices->size());
      vertices->push_back({p + (q - p) * t, (*vertices)[tri.v[k]].normal});
      if (materials) materials->push_back((*materials)[tri.v[k]]);
      behind.push_back(m);
      ahead.push_back(m);
    }
    for (const auto* loop : {&behind, &ahead}) {
      for (size_t k = 1; k + 1 < loop->size(); ++k) {
        work.push_back({{(*loop)[0], (*loop)[k], (*loop)[k + 1]}});
      }
    }
  };
  // Whether the part of `tri` past `end` (heading `ahead`) comes close enough
  // to the edge's line for the bevel to show there. Only then is it cut off.
  const auto bleeds = [&](const Tri& tri, const BevelEdge& edge, const glm::vec3& end,
                          const glm::vec3& ahead, float reach) {
    float nearest = 1e9f;
    for (int k = 0; k < 3; ++k) {
      const glm::vec3 p = (*vertices)[tri.v[k]].pos - end;
      const glm::vec3 q = (*vertices)[tri.v[(k + 1) % 3]].pos - end;
      const float sp = glm::dot(p, ahead) - kOverrun, sq = glm::dot(q, ahead) - kOverrun;
      if (sp >= 0.0f) nearest = std::min(nearest, glm::dot(p, edge.inward));
      if (sp * sq < 0.0f) {
        nearest = std::min(nearest, glm::dot(p + (q - p) * (sp / (sp - sq)), edge.inward));
      }
    }
    return nearest < reach;
  };
  // Another true edge of the face leaves `end` heading `ahead`, near enough
  // straight that this edge's bevel reaching past its end lands on it (a
  // curved run of short slabs): nothing to cut, and cutting would shred it.
  const auto carriesOn = [&](const BevelFace& face, const BevelEdge& edge, const glm::vec3& end,
                             const glm::vec3& ahead) {
    constexpr float kStraight = 0.985f;  // About 10 degrees.
    for (const BevelEdge& f : face.edges) {
      if (&f == &edge || !f.exposed || !f.segment) continue;
      for (const auto& [from, to] : {std::make_pair(f.a, f.b), std::make_pair(f.b, f.a)}) {
        if (glm::distance(from, end) < 1e-2f &&
            glm::dot(glm::normalize(to - from), ahead) > kStraight) {
          return true;
        }
      }
    }
    return false;
  };
  for (size_t t = firstIndex; t + 2 < indices->size(); t += 3) {
    if (detail && t == *detail) outDetail = out.size();
    const BevelBlock* block = blockFor(t / 3);
    const Tri whole = {{(*indices)[t], (*indices)[t + 1], (*indices)[t + 2]}};
    const glm::vec3 normal = (*vertices)[whole.v[0]].normal;
    const BevelFace* face = nullptr;
    if (block) {
      float best = 0.01f;
      for (const BevelFace& f : block->faces) {
        const float off =
            std::fabs(glm::dot(f.normal, (*vertices)[whole.v[0]].pos) - f.offset);
        if (off < best && glm::dot(f.normal, normal) > 0.999f) {
          best = off;
          face = &f;
        }
      }
    }
    work.assign(1, whole);
    while (!work.empty()) {
      const Tri tri = work.back();
      work.pop_back();
      bool split = false;
      for (size_t k = 0; face && !split && k < face->edges.size(); ++k) {
        const BevelEdge& e = face->edges[k];
        if (!e.exposed || !e.segment) continue;
        // Broad phase: a face can hold many short edges.
        glm::vec3 lo(1e9f), hi(-1e9f);
        for (const GLuint i : tri.v) {
          lo = glm::min(lo, (*vertices)[i].pos - glm::vec3(kBevelMaxRadius));
          hi = glm::max(hi, (*vertices)[i].pos + glm::vec3(kBevelMaxRadius));
        }
        if (glm::any(glm::greaterThan(glm::min(e.a, e.b), hi)) ||
            glm::any(glm::lessThan(glm::max(e.a, e.b), lo))) {
          continue;
        }
        const float len = glm::distance(e.a, e.b);
        if (len < kMargin) continue;
        const glm::vec3 dir = (e.b - e.a) / len;
        float nearest = 1e9f, lowest = 1e9f, first = 1e9f, last = -1e9f;
        for (const GLuint i : tri.v) {
          const glm::vec3 d = (*vertices)[i].pos - e.a;
          lowest = std::min(lowest, glm::dot(d, e.inward));
          nearest = std::min(nearest, std::fabs(glm::dot(d, e.inward)));
          first = std::min(first, glm::dot(d, dir));
          last = std::max(last, glm::dot(d, dir));
        }
        // Only triangles that would take the edge (SelectBevelEdges).
        if (lowest < -3e-3f || nearest > std::min(e.cap, kBevelMaxRadius) || last < kMargin ||
            first > len - kMargin) {
          continue;
        }
        const float reach = std::min(e.cap, kBevelMaxRadius);
        if (first < -kOverrun && bleeds(tri, e, e.a, -dir, reach) &&
            !carriesOn(*face, e, e.a, -dir)) {
          cut(tri, e.a, dir);
          split = true;
        } else if (last > len + kOverrun && bleeds(tri, e, e.b, dir, reach) &&
                   !carriesOn(*face, e, e.b, dir)) {
          cut(tri, e.b, dir);
          split = true;
        }
      }
      if (split) continue;
      out.insert(out.end(), {tri.v[0], tri.v[1], tri.v[2]});
      if (groups) outGroups.push_back((*groups)[t / 3]);
    }
  }
  if (detail) *detail = *detail >= indices->size() ? out.size() : outDetail;
  *indices = std::move(out);
  if (groups) *groups = std::move(outGroups);
}

// The wall faces round a recessed opening: context for the facade mesh's
// edge finding, so the reveals meet the wall in a true edge.
void AppendNicheRim(const tactics::Scene& scene, const tactics::FacadeOpening& opening,
                    std::vector<BevelTriangle>* out) {
  if (opening.dead || opening.detached || OpeningIsRealGap(scene, opening) ||
      !PaneStyleFor(scene, opening).recessed) {
    return;
  }
  const OpeningBasis f = OpeningBasisFor(scene, opening);
  if (!f.valid) return;
  constexpr float kRim = 0.1f;
  const auto quad = [&](float u0, float u1, float y0, float y1) {
    const auto at = [&](float u, float y) {
      return f.base + f.right * u + glm::vec3(0.0f, y, 0.0f);
    };
    out->push_back({at(u0, y0), at(u1, y0), at(u1, y1), f.normal});
    out->push_back({at(u0, y0), at(u1, y1), at(u0, y1), f.normal});
  };
  quad(opening.u0 - kRim, opening.u0, opening.y0, opening.y1);
  quad(opening.u1, opening.u1 + kRim, opening.y0, opening.y1);
  quad(opening.u0, opening.u1, opening.y1, opening.y1 + kRim);
  quad(opening.u0, opening.u1, opening.y0 - kRim, opening.y0);
}

uint64_t Hash(const void* data, size_t size, uint64_t hash) {
  const unsigned char* bytes = static_cast<const unsigned char*>(data);
  for (size_t i = 0; i < size; ++i) {
    hash ^= bytes[i];
    hash *= 1099511628211ull;
  }
  return hash;
}

}  // namespace

void BuildFacadeGeometry(const tactics::Scene& scene, const BevelOccluders& world,
                         const BevelChanges& changes, FacadeBevelCache* cache,
                         FacadeGeometry* out) {
  LitVertices& vertices = out->vertices;
  std::vector<GLuint>& indices = out->indices;
  std::vector<int>& groups = out->groups;
  const int count = static_cast<int>(scene.buildings.size());
  // Per building, plus one for openings without one.
  std::vector<std::vector<tactics::Obstacle>> solids(count + 1);
  std::vector<std::vector<BevelTriangle>> rims(count + 1);
  const auto owner = [count](int building) {
    return building >= 0 && building < count ? building : count;
  };
  for (const tactics::FacadeOpening& opening : scene.facadeOpenings) {
    if (opening.dead) continue;
    AppendFacadeOpening(scene, opening, &vertices, &indices, &solids[owner(opening.building)]);
    AppendNicheRim(scene, opening, &rims[owner(opening.building)]);
    groups.resize(indices.size() / 3, opening.building);
  }
  out->firstDetail = indices.size();
  out->materials.assign(vertices.size(), 0);
  std::vector<std::vector<tactics::Obstacle>> trim(count);
  AppendBuildingExteriors(scene, &vertices, &indices, &groups, &out->materials, &trim);
  for (int i = 0; i < count; ++i) {
    solids[i].insert(solids[i].end(), trim[i].begin(), trim[i].end());
  }

  // Each building is bevelled as its own mesh, so an unchanged one is reused
  // whole; the pieces are then joined, every frame before any trim.
  std::vector<std::vector<size_t>> members(count + 1);
  for (size_t t = 0; t < groups.size(); ++t) {
    members[owner(groups[t] >= count ? groups[t] - count : groups[t])].push_back(3 * t);
  }
  std::vector<FacadePiece> fresh(cache ? 0 : count + 1);
  std::vector<const FacadePiece*> pieces;
  std::vector<GLuint> local(vertices.size(), 0);
  std::vector<char> seen(vertices.size(), 0);
  for (int i = 0; i <= count; ++i) {
    if (members[i].empty()) continue;
    FacadePiece piece;
    piece.hash = 1469598103934665603ull;
    glm::vec3 lo(1e9f), hi(-1e9f);
    for (const size_t t : members[i]) {
      piece.hash = Hash(&groups[t / 3], sizeof(int), piece.hash);
      for (size_t k = 0; k < 3; ++k) {
        const GLuint v = indices[t + k];
        if (!seen[v]) {
          seen[v] = 1;
          local[v] = static_cast<GLuint>(piece.vertices.size());
          piece.vertices.push_back(vertices[v]);
          piece.materials.push_back(out->materials[v]);
          piece.hash = Hash(&vertices[v], sizeof(vertices[v]), piece.hash);
          piece.hash = Hash(&out->materials[v], 1, piece.hash);
          lo = glm::min(lo, vertices[v].pos);
          hi = glm::max(hi, vertices[v].pos);
        }
        piece.indices.push_back(local[v]);
      }
      piece.groups.push_back(groups[t / 3]);
      if (t < out->firstDetail) piece.firstDetail += 3;
    }
    FacadePiece& slot = cache ? (*cache)[i] : fresh[i];
    pieces.push_back(&slot);
    if (cache && slot.hash == piece.hash && !changes.Touches(lo, hi)) continue;
    const BevelOccluders own = BevelOccluders::Of(solids[i]);
    std::vector<size_t> triangles(piece.indices.size() / 3);
    for (size_t t = 0; t < triangles.size(); ++t) triangles[t] = 3 * t;
    const BevelBlock block = BevelBlockFromTriangles(
        Triangles(piece.vertices, piece.indices, triangles), &world, &own, rims[i]);
    SplitAtEdgeEnds([&](size_t) { return &block; }, &piece.vertices, &piece.indices, 0,
                    &piece.groups, &piece.materials, &piece.firstDetail);
    triangles.resize(piece.indices.size() / 3);
    for (size_t t = 0; t < triangles.size(); ++t) triangles[t] = 3 * t;
    std::vector<GLuint> copied;
    StampBevelTriangles(block, triangles, &piece.vertices, &piece.indices, &piece.bevel, &copied);
    // Vertices the stamping duplicated keep their source's material.
    for (const GLuint source : copied) piece.materials.push_back(piece.materials[source]);
    piece.bevel.resize(piece.vertices.size());
    slot = std::move(piece);
  }

  vertices.clear();
  indices.clear();
  groups.clear();
  out->materials.clear();
  std::vector<GLuint> first(pieces.size());
  for (size_t p = 0; p < pieces.size(); ++p) {
    const FacadePiece& piece = *pieces[p];
    first[p] = static_cast<GLuint>(vertices.size());
    vertices.insert(vertices.end(), piece.vertices.begin(), piece.vertices.end());
    out->materials.insert(out->materials.end(), piece.materials.begin(), piece.materials.end());
    out->bevel.insert(out->bevel.end(), piece.bevel.begin(), piece.bevel.end());
  }
  for (const bool trimPass : {false, true}) {
    if (trimPass) out->firstDetail = indices.size();
    for (size_t p = 0; p < pieces.size(); ++p) {
      const FacadePiece& piece = *pieces[p];
      const size_t from = trimPass ? piece.firstDetail : 0;
      const size_t to = trimPass ? piece.indices.size() : piece.firstDetail;
      for (size_t k = from; k < to; ++k) indices.push_back(first[p] + piece.indices[k]);
      groups.insert(groups.end(), piece.groups.begin() + from / 3, piece.groups.begin() + to / 3);
    }
  }
}

void StampSolidBevel(const BevelBlock& block, size_t firstIndex, LitVertices* vertices,
                     std::vector<GLuint>* indices, std::vector<BevelVertex>* out) {
  // Only partly exposed edges (and niche rims) end short of their face.
  bool partial = false;
  for (const BevelFace& f : block.faces) {
    for (const BevelEdge& e : f.edges) partial = partial || (e.exposed && e.segment);
  }
  if (partial) {
    SplitAtEdgeEnds([&](size_t) { return &block; }, vertices, indices, firstIndex, nullptr,
                    nullptr, nullptr);
  }
  StampBevel(block, firstIndex, vertices, indices, out);
}

void StampMeshBevel(const BevelOccluders* world, LitVertices* vertices,
                    std::vector<GLuint>* indices, size_t firstIndex,
                    std::vector<BevelVertex>* bevel, std::vector<GLuint>* copied,
                    const BevelOccluders* local, std::vector<int>* groups,
                    std::vector<uint8_t>* materials) {
  std::vector<size_t> triangles;
  for (size_t t = firstIndex; t + 2 < indices->size(); t += 3) triangles.push_back(t);
  if (triangles.empty()) return;
  const BevelBlock block = BevelBlockFromTriangles(Triangles(*vertices, *indices, triangles),
                                                   world, local);
  SplitAtEdgeEnds([&](size_t) { return &block; }, vertices, indices, firstIndex, groups, materials,
                  nullptr);
  triangles.clear();
  for (size_t t = firstIndex; t + 2 < indices->size(); t += 3) triangles.push_back(t);
  StampBevelTriangles(block, triangles, vertices, indices, bevel, copied);
}

void AppendBeveledTankFittings(const tactics::MassingDetail& detail, const BevelOccluders& world,
                               LitVertices* vertices, std::vector<GLuint>* indices,
                               std::vector<BevelVertex>* bevel, std::vector<uint8_t>* materials,
                               size_t drumStart) {
  if (detail.tankRoofRise <= 0 || detail.dead) return;
  const size_t firstIndex = indices->size();
  if (materials) {
    materials->resize(drumStart, 0);
    materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Copper));
  }
  AppendTankFittings(detail, vertices, indices);
  if (materials) materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Iron));
  StampMeshBevel(&world, vertices, indices, firstIndex, bevel, nullptr, nullptr, nullptr,
                 materials);
  // Vertices the stamping duplicated are iron too.
  if (materials) materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Iron));
}

void BuildDeckGeometry(const tactics::Scene& scene, const BevelOccluders& world,
                       DeckGeometry* out) {
  LitVertices& vertices = out->vertices;
  std::vector<GLuint>& indices = out->indices;
  std::vector<int>& groups = out->groups;
  const int count = static_cast<int>(scene.walkSurfaces.size());
  for (int i = 0; i < count; ++i) {
    const tactics::WalkSurface& surface = scene.walkSurfaces[i];
    if (surface.terrain) continue;
    // The facade draws a balcony's slab (its Landing); the walk surface
    // only casts its shadow.
    if (surface.facadeDrawn) {
      AppendSurfacePatch(surface.vertices, tactics::kDeckThickness, &out->casterVertices,
                         &out->casterIndices);
      out->casterGroups.resize(out->casterIndices.size() / 3, i);
    } else if (!surface.climbProxy) {
      AppendWalkSurface(scene.walkSurfaces, i, &vertices, &indices);
    }
    groups.resize(indices.size() / 3, i);
  }
  // Chains of linked slabs are one surface: their joints must cancel.
  std::vector<int> root(count);
  std::iota(root.begin(), root.end(), 0);
  const auto find = [&](int i) {
    while (root[i] != i) i = root[i] = root[root[i]];
    return i;
  };
  for (int i = 0; i < count; ++i) {
    for (const int n : scene.walkSurfaces[i].neighbors) {
      if (n >= 0 && n < count) root[find(i)] = find(n);
    }
  }
  const auto membersOf = [&] {
    std::vector<std::vector<size_t>> members(count);
    for (size_t t = 0; t < groups.size(); ++t) members[find(groups[t])].push_back(3 * t);
    return members;
  };
  std::vector<std::vector<size_t>> members = membersOf();
  std::vector<BevelBlock> chains(count);
  for (int i = 0; i < count; ++i) {
    if (members[i].empty()) continue;
    chains[i] = BevelBlockFromTriangles(Triangles(vertices, indices, members[i]), &world, nullptr);
  }
  SplitAtEdgeEnds([&](size_t t) { return &chains[find(groups[t])]; }, &vertices, &indices, 0,
                  &groups, nullptr, nullptr);
  members = membersOf();
  for (int i = 0; i < count; ++i) {
    StampBevelTriangles(chains[i], members[i], &vertices, &indices, &out->bevel);
  }
  out->bevel.resize(vertices.size());
  // One block per chain (at its root surface): a long overpass is hundreds
  // of surfaces, too many to hold a copy each.
  out->chain.resize(count);
  for (int i = 0; i < count; ++i) out->chain[i] = find(i);
  out->blocks = std::move(chains);
}

}  // namespace gfx
