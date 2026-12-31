#include "game/FacadeTrim.h"

#include <algorithm>
#include <cmath>

#include "game/Geometry.h"
#include "game/WorldChange.h"

namespace tactics {
namespace {

using Opening = FacadeOpening;
using Kind = BuildingKind;

bool Usable(const Scene& scene, int building) {
  if (building < 0 || building >= static_cast<int>(scene.buildings.size())) return false;
  const Building& b = scene.buildings[building];
  return !b.dead && !b.simplified && b.frontageEdge >= 0 && b.obstacle >= 0 &&
         b.obstacle < static_cast<int>(scene.obstacles.size());
}

// The walls' openings in the order the mesh walks them (scene order).
std::vector<int> EdgeOpenings(const Scene& scene, int building, int edge) {
  std::vector<int> out;
  for (size_t i = 0; i < scene.facadeOpenings.size(); ++i) {
    const Opening& o = scene.facadeOpenings[i];
    if (o.building == building && o.wallEdge == edge && o.kind != Opening::Kind::Breach)
      out.push_back(static_cast<int>(i));
  }
  return out;
}

TrimPiece Box(float u0, float u1, float y0, float y1, float d0, float d1) {
  TrimPiece p;
  p.shape = {{u0, y0}, {u1, y0}, {u1, y1}, {u0, y1}};
  p.lo = d0;
  p.hi = d1;
  return p;
}

// Plane polygon (d, y) extruded along u: pieces of the roof dressing that
// are not boxes (a pitched skylight, an inclined panel, a dish).
TrimPiece Side(std::vector<glm::vec2> shape, float u0, float u1) {
  TrimPiece p;
  p.shape = std::move(shape);
  p.lo = u0;
  p.hi = u1;
  p.side = true;
  return p;
}

}  // namespace

bool TrimWallFrame(const Scene& scene, int building, int wallEdge, TrimWall* wall) {
  if (!Usable(scene, building)) return false;
  for (int i : EdgeOpenings(scene, building, wallEdge)) {
    const Opening& o = scene.facadeOpenings[i];
    glm::vec2 a, q;
    if (o.dead || !FacadeOpeningEdge(scene, o, &a, &q)) continue;
    wall->a = a;
    wall->length = glm::distance(a, q);
    if (wall->length < 1.5f) return false;
    wall->dir = (q - a) / wall->length;
    return true;
  }
  return false;
}

bool OpeningTrimShown(const Scene& scene, int opening) {
  const Opening& o = scene.facadeOpenings[opening];
  if (o.dead || o.kind != Opening::Kind::Window || !Usable(scene, o.building)) return false;
  TrimWall w;
  return scene.buildings[o.building].enterable && TrimWallFrame(scene, o.building, o.wallEdge, &w);
}

bool RoofTrimShown(const Scene& scene, int building) {
  if (!Usable(scene, building)) return false;
  const Building& b = scene.buildings[building];
  if (b.kind == Kind::House) return false;  // Pitched roof is solid geometry.
  TrimWall w;
  if (!TrimWallFrame(scene, building, b.frontageEdge, &w)) return false;
  const Obstacle& base = scene.obstacles[b.obstacle];
  if (base.dead || b.upperObstacle >= static_cast<int>(scene.obstacles.size())) return false;
  const Obstacle& roof = b.upperObstacle >= 0 ? scene.obstacles[b.upperObstacle] : base;
  if (roof.dead || roof.footprint.empty()) return false;
  for (const auto& line : scene.ziplines) {
    for (const glm::vec3& p : {line.a, line.b}) {
      if (std::abs(p.y - roof.bounds.max.y) < 0.2f &&
          PointInConvexPolygon({p.x, p.z}, roof.footprint))
        return false;
    }
  }
  for (const MassingDetail& d : scene.massing)
    if (d.building == building && d.kind == MassingDetail::Kind::RoofFixture && d.dead) return false;
  return true;
}

void OpeningTrimPieces(const Scene& scene, int opening, std::vector<TrimPiece>* out) {
  const Opening& o = scene.facadeOpenings[opening];
  if (o.kind != Opening::Kind::Window) return;
  const Building& b = scene.buildings[o.building];
  const float a = o.u0, z = o.u1, x = 0.5f * (a + z), y = o.y0, h = o.y1 - o.y0;
  if (b.kind == Kind::Garage) {
    out->push_back(Box(a, z, y + 0.14f, y + 0.225f, 0, 0.13f));  // Hood.
  } else if (b.kind == Kind::Office || (b.kind == Kind::MixedUse && o.floor == 0)) {
    out->push_back(Box(x - 0.035f, x + 0.035f, y, y + h, 0, 0.09f));    // Mullion.
    out->push_back(Box(a, z, o.y1 - 0.52f, o.y1 - 0.445f, 0, 0.095f));  // Transom.
  }
}

void RoofTrimPieces(const Scene& scene, int building, std::vector<TrimPiece>* out) {
  const Building& b = scene.buildings[building];
  TrimWall w;
  if (!TrimWallFrame(scene, building, b.frontageEdge, &w)) return;
  const Obstacle& base = scene.obstacles[b.obstacle];
  const Obstacle& roof = b.upperObstacle >= 0 ? scene.obstacles[b.upperObstacle] : base;
  const float y = roof.bounds.max.y;
  const glm::vec2 outDir(w.dir.y, -w.dir.x);
  const auto world = [&](float u, float d) { return w.a + w.dir * u + outDir * d; };
  for (float fraction : {0.5f, 0.27f, 0.73f}) {
    const float x = w.length * fraction;
    const glm::vec2 center = world(x, -1.8f);
    bool fits = true;
    for (float u : {-1.65f, 1.65f}) {
      for (float d : {-1.2f, 1.2f}) fits &= PointInConvexPolygon(world(x + u, d - 1.8f), roof.footprint);
    }
    for (const MassingDetail& f : scene.massing) {
      if (f.building != building || f.kind != MassingDetail::Kind::RoofFixture) continue;
      glm::vec2 c(0.0f);
      for (const glm::vec2& q : f.footprint) c += q / static_cast<float>(f.footprint.size());
      fits &= glm::distance(c, center) > 3.0f;
    }
    if (!fits) continue;
    switch ((b.exteriorSeed >> 8) % 6) {
      case 0:  // Chimney: the stack, its cap, the pots.
        out->push_back(Box(x - 0.6f, x + 0.6f, y, y + 1.25f, -2.1f, -1.5f));
        out->push_back(Box(x - 0.7f, x + 0.7f, y + 1.25f, y + 1.36f, -2.2f, -1.4f));
        for (float u : {x - 0.4f, x + 0.1f}) out->push_back(Box(u, u + 0.3f, y + 1.36f, y + 1.64f, -1.95f, -1.65f));
        break;
      case 1:  // Aerial mast and its cross bars, vent stack and cap.
        out->push_back(Box(x, x + 0.07f, y, y + 2.7f, -1.8f, -1.73f));
        out->push_back(Box(x - 0.7f, x + 0.7f, y + 1.9f, y + 2.7f, -1.79f, -1.74f));
        out->push_back(Box(x - 1, x - 0.5f, y, y + 0.74f, -2, -1.5f));
        out->push_back(Box(x - 1.1f, x - 0.4f, y + 0.74f, y + 0.84f, -2.1f, -1.4f));
        break;
      case 2:  // Sign: two standards and the board.
        for (float u : {x - 1, x + 1}) out->push_back(Box(u, u + 0.1f, y, y + 1.8f, -1.9f, -1.8f));
        out->push_back(Box(x - 1.5f, x + 1.5f, y + 0.95f, y + 2.05f, -1.8f, -1.65f));
        break;
      case 3:  // Solar array: two posts, four inclined panels.
        for (float u : {x - 1.25f, x + 0.96f}) out->push_back(Box(u, u + 0.22f, y, y + 0.65f, -2.4f, -2.28f));
        for (int i = 0; i < 4; ++i) {
          const float u = x - 1.44f + 0.72f * i;
          out->push_back(Side({{-1.1f, y + 0.1f}, {-2.5f, y + 0.71f}, {-2.5f, y + 0.76f}, {-1.1f, y + 0.15f}},
                              u, u + 0.69f));
        }
        break;
      case 4:  // Skylight: curb, then the glazed roof as one piece.
        out->push_back(Box(x - 1.42f, x + 1.42f, y, y + 0.26f, -2.6f, -1));
        out->push_back(Side({{-2.6f, y + 0.82f}, {-1.0f, y + 0.82f}, {-1.8f, y + 1.38f}}, x - 1.4f, x + 1.4f));
        break;
      case 5: {  // Dish: its post, and the bowl lifts off it.
        out->push_back(Box(x - 0.08f, x + 0.08f, y, y + 1.05f, -1.88f, -1.72f));
        const float cy = y + 1.0f + 0.14f;
        // The bowl, seen face-on: a disc against the sky.
        TrimPiece disc;
        for (int i = 0; i < 8; ++i) {
          const float t = 0.78539816f * i;
          disc.shape.emplace_back(x + 0.77f * std::cos(t), cy + 0.62f * std::sin(t));
        }
        disc.lo = -1.8f - 0.02f;
        disc.hi = -1.8f + 0.16f;
        out->push_back(std::move(disc));
        break;
      }
    }
    return;
  }
}

}  // namespace tactics
