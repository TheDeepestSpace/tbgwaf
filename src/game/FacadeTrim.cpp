#include "game/FacadeTrim.h"

#include <algorithm>
#include <cmath>

#include "game/Geometry.h"
#include "game/WorldChange.h"

namespace tactics {
namespace {

using Opening = FacadeOpening;
using Kind = BuildingKind;

constexpr float kMaxSlabLength = 1.6f;  // Longest run a slab snaps into.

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

bool WallLost(const Scene& scene, int building, const TrimWall& w) {
  for (const Obstacle& o : scene.obstacles) {
    if (!o.dead || o.kind != ObstacleKind::Wall || o.building != building) continue;
    const glm::vec2 p(o.bounds.min.x, o.bounds.min.z);
    const float u = std::clamp(glm::dot(p - w.a, w.dir), 0.0f, w.length);
    if (glm::distance(w.a + u * w.dir, p) < 0.4f) return true;
  }
  return false;
}

TrimPiece Box(float u0, float u1, float y0, float y1, float d0, float d1) {
  TrimPiece p;
  p.shape = {{u0, y0}, {u1, y0}, {u1, y1}, {u0, y1}};
  p.lo = d0;
  p.hi = d1;
  return p;
}

// A slab / course snapped into `kMaxSlabLength` runs, longest-first split.
void Slab(float u0, float u1, float y0, float y1, float d0, float d1, std::vector<TrimPiece>* out) {
  if (u1 - u0 < 1e-3f || y1 - y0 < 1e-3f) return;
  const int n = std::max(1, static_cast<int>(std::ceil((u1 - u0) / kMaxSlabLength - 1e-3f)));
  for (int i = 0; i < n; ++i)
    out->push_back(Box(u0 + (u1 - u0) * i / n, u0 + (u1 - u0) * (i + 1) / n, y0, y1, d0, d1));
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

// What the mesh calls `Landing`: a slab with a returned handrail.
void Landing(float a, float b, float y, bool escape, std::vector<TrimPiece>* out) {
  const float d = escape ? 0.82f : 0.95f;
  Slab(a, b, y - 0.13f, y, 0, d, out);
  out->push_back(Box(a, b, y + 0.86f, y + 0.915f, 0, d));  // Top rail, one length.
}

uint32_t OpeningSeed(const Scene& scene, int opening) {
  const Opening& target = scene.facadeOpenings[opening];
  const Building& b = scene.buildings[target.building];
  uint32_t seed = b.exteriorSeed ^ static_cast<uint32_t>(target.wallEdge);
  for (int i : EdgeOpenings(scene, target.building, target.wallEdge)) {
    seed = 1664525u * seed + 1013904223u;
    if (i == opening) break;
  }
  return seed >> 16;
}

void FireEscape(const Building& b, float length, std::vector<TrimPiece>* out) {
  if (length < 5.5f || b.floors.size() < 3) return;
  const float a = length * 0.5f - 2.1f, z = a + 4.2f;
  for (size_t i = 1; i < b.floors.size(); ++i) {
    const float y = b.floors[i].y0;
    Landing(a, z, y, true, out);
    if (i + 1 == b.floors.size()) break;
    const float x = i % 2 ? a + 0.38f : z - 0.38f;
    const float run = (i % 2 ? 1 : -1) * 3.44f, rise = b.floors[i].y1 - y;
    // One flight: a sloped tread run, in a single piece.
    const float lo = std::min(x, x + run), hi = std::max(x, x + run);
    const bool up = run > 0;
    out->push_back(TrimPiece{{{lo, up ? y - 0.1f : y - 0.1f + rise},
                              {hi, up ? y - 0.1f + rise : y - 0.1f},
                              {hi, (up ? y - 0.1f + rise : y - 0.1f) + 0.14f},
                              {lo, (up ? y - 0.1f : y - 0.1f + rise) + 0.14f}},
                             0.19f, 0.78f, false});
  }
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
  if (o.dead || o.kind == Opening::Kind::Breach || !Usable(scene, o.building)) return false;
  if (scene.obstacles[scene.buildings[o.building].obstacle].dead) return false;
  TrimWall w;
  return TrimWallFrame(scene, o.building, o.wallEdge, &w) && !WallLost(scene, o.building, w) &&
         (o.kind == Opening::Kind::Window || o.floor == 0);
}

bool WallTrimShown(const Scene& scene, int building, int wallEdge) {
  TrimWall w;
  if (!TrimWallFrame(scene, building, wallEdge, &w)) return false;
  if (scene.obstacles[scene.buildings[building].obstacle].dead || WallLost(scene, building, w))
    return false;
  for (int i : EdgeOpenings(scene, building, wallEdge)) {
    const Opening& o = scene.facadeOpenings[i];
    if (o.dead || o.detached) return false;
  }
  return true;
}

bool RoofTrimShown(const Scene& scene, int building) {
  if (!Usable(scene, building)) return false;
  const Building& b = scene.buildings[building];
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
  const Building& b = scene.buildings[o.building];
  const bool front = o.wallEdge == b.frontageEdge;
  const float a = o.u0, z = o.u1, x = 0.5f * (a + z), y = o.y0, h = o.y1 - o.y0;
  if (o.kind == Opening::Kind::Door) {
    if (o.floor != 0) return;
    if (front && b.kind == Kind::Commercial) {
      out->push_back(Box(a - 0.12f, z + 0.12f, o.y1, o.y1 + 0.24f, 0, 0.27f));  // Roll-up housing.
    } else if (b.kind != Kind::MixedUse || !front) {
      out->push_back(Box(a - 0.23f, z + 0.23f, o.y1 + 0.04f, o.y1 + 0.16f, 0, 0.83f));  // Canopy.
    }
    return;
  }
  const bool shop = b.kind == Kind::MixedUse && o.floor == 0;
  const uint32_t seed = OpeningSeed(scene, opening);
  if (b.kind == Kind::Garage) {
    out->push_back(Box(a, z, y + 0.14f, y + 0.225f, 0, 0.13f));          // Hood.
    out->push_back(Box(z + 0.18f, z + 0.36f, y - 0.78f, y + h + 0.92f, 0, 0.32f));  // Pier.
  } else if (b.kind == Kind::Office || shop) {
    out->push_back(Box(x - 0.035f, x + 0.035f, y, y + h, 0, 0.09f));     // Mullion.
    out->push_back(Box(a, z, o.y1 - 0.52f, o.y1 - 0.445f, 0, 0.095f));   // Transom.
    if (shop) out->push_back(Box(a, z, y - 0.15f, y, 0, 0.14f));          // Sill.
  } else if (b.kind == Kind::Civic || (b.exteriorSeed % 4 == 0 && o.floor == 0)) {
    // The segmental arch breaks into its voussoir runs.
    glm::vec2 p[7];
    for (int i = 0; i <= 6; ++i) {
      const float t = i / 6.0f;
      p[i] = {a - 0.08f + (z - a + 0.16f) * t, o.y1 + 1.04f * t * (1 - t)};
    }
    for (int i = 0; i < 6; i += 2) {
      TrimPiece piece;
      piece.shape = {p[i], p[i + 2], p[i + 2] + glm::vec2(0, 0.14f), p[i] + glm::vec2(0, 0.14f)};
      piece.lo = 0.0f;
      piece.hi = 0.11f;
      out->push_back(std::move(piece));
    }
  } else {
    out->push_back(Box(a - 0.1f, z + 0.1f, o.y1, o.y1 + 0.11f, 0, 0.13f));  // Lintel.
    if (front && b.exteriorSeed % 3 == 0) {
      for (float u : {a - 0.33f, z + 0.04f}) out->push_back(Box(u, u + 0.29f, y, y + h, 0, 0.055f));
    }
    if (seed % 8 == 0) out->push_back(Box(x - 0.35f, x + 0.35f, y - 0.36f, y - 0.01f, 0, 0.36f));
  }
}

void WallTrimPieces(const Scene& scene, int building, int wallEdge, std::vector<TrimPiece>* out) {
  TrimWall w;
  if (!TrimWallFrame(scene, building, wallEdge, &w)) return;
  const Building& b = scene.buildings[building];
  const Obstacle& base = scene.obstacles[b.obstacle];
  const bool front = wallEdge == b.frontageEdge, rear = wallEdge == b.courtyardEdge;
  const float end = w.length, top = base.bounds.max.y;
  const bool garage = b.kind == Kind::Garage;
  const bool apartment = b.kind == Kind::Residential || b.kind == Kind::MixedUse;
  Slab(0, end, top - 0.2f, top + 0.01f, 0, 0.29f, out);  // Cornice.
  for (const auto& floor : b.floors) {
    if (floor.y0 <= b.baseY || floor.y0 >= top - 0.1f) continue;
    Slab(0, end, floor.y0 - 0.12f, floor.y0 + (garage ? 0.2f : 0.04f), 0, garage ? 0.35f : 0.14f, out);
  }
  if (apartment && rear) FireEscape(b, end, out);
  if (apartment && front && end > 4.0f) {
    const int column = b.exteriorSeed % 2;
    int lastFloor = -1;
    for (int i : EdgeOpenings(scene, building, wallEdge)) {
      const Opening& o = scene.facadeOpenings[i];
      if (o.kind == Opening::Kind::Door && o.floor >= 1) {
        // The iron doorway frame stays in its bars; the balcony comes off.
        Landing(o.u0 - 0.42f, o.u1 + 0.42f, o.y0, false, out);
        continue;
      }
      if (b.enterable || o.kind != Opening::Kind::Window) continue;
      if (o.floor == lastFloor || o.floor < (b.kind == Kind::MixedUse ? 2 : 1)) continue;
      if ((o.u0 < end * 0.5f) != (column == 0)) continue;
      lastFloor = o.floor;
      float slab = o.y0 - 0.56f;
      for (const auto& fl : b.floors)
        if (fl.y0 > b.baseY + 0.1f && fl.y0 <= o.y0 - 0.3f) slab = std::min(slab, fl.y0);
      for (float u : {o.u0 - 0.07f, o.u1}) out->push_back(Box(u, u + 0.07f, slab, o.y1, 0, 0.09f));
      Landing(o.u0 - 0.42f, o.u1 + 0.42f, slab, false, out);
    }
  }
  if (front && b.kind == Kind::MixedUse) {
    // Fascia board, and the projecting sign on its bracket.
    const float y = b.baseY + b.groundFloorHeight - 0.7f, x = end * 0.5f, r = std::min(2.4f, x - 0.34f);
    out->push_back(Box(x - r, x + r, y, y + 0.53f, 0, 0.14f));
    out->push_back(Box(0.52f, 0.65f, y - 0.12f, y + 0.48f, 0.68f, 1.42f));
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
