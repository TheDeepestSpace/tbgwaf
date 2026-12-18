#include "gfx/BuildingExterior.h"

#include <algorithm>
#include <cmath>
#include <map>

#include "game/Geometry.h"
#include "game/WorldChange.h"

namespace gfx {
namespace {

using Kind = tactics::BuildingKind;
using Opening = tactics::FacadeOpening;
using Building = tactics::Building;

// Local coordinates are distance along the edge, world height, distance
// out from the wall. Small rails and trim use two-sided strips. Boxes that
// sit on the wall omit their hidden back. No separate draws per part.
struct Wall {
  glm::vec3 origin, along, out;
  float length;
  std::vector<LitTriangleMesh::Vertex>& vertices;
  std::vector<GLuint>& indices;
  std::vector<uint8_t>& materials;

  glm::vec3 Point(float u, float y, float d) const {
    return origin + along * u + glm::vec3(0, y, 0) + out * d;
  }

  void Quad(glm::vec3 p, glm::vec3 u, glm::vec3 v, Finish finish, float topScale = 1) const {
    glm::vec3 n = glm::cross(v, u);
    if (glm::dot(n, n) < 1e-12f) return;
    n = glm::normalize(n);
    const GLuint i = static_cast<GLuint>(vertices.size());
    vertices.insert(vertices.end(), {{p, n}, {p + u, n}, {p + u * topScale + v, n}, {p + v, n}});
    indices.insert(indices.end(), {i, i + 1, i + 2, i, i + 2, i + 3});
    materials.resize(vertices.size(), static_cast<uint8_t>(finish));
  }

  void Strip(float a, float b, float y, float h, float d, Finish finish = Finish::Iron) const {
    Quad(Point(a, y, d), along * (b - a), {0, h, 0}, finish);
  }

  void Box(float a, float b, float y, float h, float back, float front, Finish finish) const {
    if (b <= a || h <= 0 || front <= back) return;
    const glm::vec3 u = along * (b - a), v(0, h, 0), d = out * (front - back);
    const glm::vec3 p = Point(a, y, back);
    Quad(p + d, u, v, finish);
    if (back != 0) Quad(p + u, -u, v, finish);
    Quad(p, d, v, finish);
    Quad(p + u + d, -d, v, finish);
    Quad(p + v + d, u, -d, finish);
    Quad(p, u, d, finish);
  }
};

// A landing with returned handrails. Stairs alternate ends up the rear
// facade. Keep them above the ground-floor door and sidewalk.
void Landing(const Wall& w, float a, float b, float y, bool escape) {
  const float d = escape ? 0.82f : 0.95f;
  w.Box(a, b, y - 0.13f, 0.13f, 0, d, escape ? Finish::Iron : Finish::Stone);
  for (float rail : {0.36f, 0.86f}) {
    w.Strip(a, b, y + rail, 0.055f, d);
    for (float u : {a, b})
      w.Quad(w.Point(u, y + rail, 0), w.out * d, {0, 0.055f, 0}, Finish::Iron);
  }
  const int count = static_cast<int>(std::ceil((b - a) / 0.48f));
  for (int i = 0; i <= count; ++i) {
    const float u = a + (b - a - 0.05f) * i / count;
    w.Strip(u, u + 0.05f, y, 0.9f, d);
  }
}

void FireEscape(const Wall& w, const Building& b) {
  if (w.length < 5.5f || b.floors.size() < 3) return;
  const float a = w.length * 0.5f - 2.1f, z = a + 4.2f;
  for (size_t i = 1; i < b.floors.size(); ++i) {
    const float y = b.floors[i].y0;
    Landing(w, a, z, y, true);
    if (i + 1 == b.floors.size()) break;
    const float x = i % 2 ? a + 0.38f : z - 0.38f;
    const float run = (i % 2 ? 1 : -1) * 3.44f, rise = b.floors[i].y1 - y;
    const glm::vec3 flight = w.along * run + glm::vec3(0, rise, 0);
    for (float d : {0.19f, 0.78f}) {
      w.Quad(w.Point(x, y - 0.1f, d), flight, {0, 0.14f, 0}, Finish::Iron);
      w.Quad(w.Point(x, y + 0.83f, d), flight, {0, 0.065f, 0}, Finish::Iron);
    }
    for (int j = 1; j < 12; ++j)
      w.Quad(w.Point(x, y, 0.19f) + flight * (j / 12.0f),
             w.along * (run / 12), w.out * 0.59f, Finish::Iron);
  }
}

// Simple seven-segment lettering, wound to read from outside.
void Letter(const Wall& w, float x, float y, float d, float size, int mask) {
  const glm::vec2 starts[] = {{0, 2}, {1, 1}, {1, 0}, {0, 0}, {0, 0}, {0, 1}, {0, 1}};
  const float stroke = size * 0.22f;
  for (int i = 0; i < 7; ++i) {
    if (!(mask & (1 << i))) continue;
    const float u = x + size * (0.5f - starts[i].x);
    const bool flat = i == 0 || i == 3 || i == 6;
    w.Strip(u - (flat ? size : 0), u + stroke, y + size * starts[i].y,
            flat ? stroke : size, d, Finish::Stone);
  }
}

void Entrance(const Wall& w, const Building& b, const Opening& door, bool front) {
  const float a = door.u0, z = door.u1, y = door.y1;
  if (front && b.kind == Kind::Commercial) {
    // Roll-up door and slats. Never fill a playable loading bay.
    w.Box(a - 0.12f, z + 0.12f, y, 0.24f, 0, 0.27f, Finish::Iron);
    const float bottom = b.enterable ? y : door.y0;
    const float top = b.enterable ? b.baseY + b.groundFloorHeight - 0.55f : y;
    for (float h = bottom + 0.12f; h < top; h += 0.21f)
      w.Strip(a, z, h, 0.044f, b.enterable ? 0.28f : -0.09f);
  } else if (b.kind != Kind::MixedUse || !front) {
    w.Box(a - 0.23f, z + 0.23f, y + 0.04f, 0.12f, 0, 0.83f, Finish::Stone);
    for (float u : {a - 0.1f, z + 0.1f})
      w.Quad(w.Point(u, y - 0.35f, 0), w.out * 0.72f + glm::vec3(0, 0.4f, 0),
             {0, 0.06f, 0}, Finish::Iron);
  }
  if (!front) return;
  constexpr int digits[] = {0x3f, 6, 0x5b, 0x4f, 0x66, 0x6d, 0x7d, 7, 0x7f, 0x6f};
  w.Strip(z + 0.08f, z + 0.32f, door.y0 + 1.45f, 0.32f, 0.025f);
  Letter(w, z + 0.19f, door.y0 + 1.5f, 0.032f, 0.1f, digits[b.exteriorSeed % 10]);
  // Only a front walk-up has a straight ramp. Rear platforms can exit
  // on any side and must keep that exit clear.
  const float rise = door.y0 - b.baseY;
  if (rise < 0.1f) return;
  const float run = std::max(0.9f, rise / 0.4f);
  for (int i = 0; i < 3; ++i)
    w.Box(a - 0.12f, z + 0.12f, b.baseY + rise * (2 - i) / 3, rise / 3,
          i * run / 3, (i + 1) * run / 3, Finish::Stone);
  for (float u : {a - 0.1f, z + 0.1f}) {
    w.Box(u, u + 0.05f, door.y0, 0.83f, 0.04f, 0.09f, Finish::Iron);
    w.Box(u, u + 0.05f, b.baseY, 0.83f, run - 0.05f, run, Finish::Iron);
    w.Quad(w.Point(u, door.y0 + 0.8f, 0), w.out * run - glm::vec3(0, rise, 0),
           {0, 0.07f, 0}, Finish::Iron);
  }
}

void Window(const Wall& w, const Building& b, const Opening& o, bool front, uint32_t seed) {
  const float a = o.u0, z = o.u1, x = (a + z) * 0.5f, y = o.y0, h = o.y1 - y;
  const bool shop = b.kind == Kind::MixedUse && o.floor == 0;
  // A dark backing for solid prisms only. Hollow windows are real holes.
  if (!b.enterable) w.Strip(a, z, y, h, 0.012f, Finish::Glass);
  if (b.kind == Kind::Garage) {
    w.Box(a, z, y + 0.14f, 0.085f, 0, 0.13f, Finish::Iron);
    w.Strip(x - 0.045f, x + 0.045f, y, 0.24f, 0.13f);
    w.Box(z + 0.18f, z + 0.36f, y - 0.78f, h + 1.7f, 0, 0.32f, Finish::Concrete);
  } else if (b.kind == Kind::Office || shop) {
    w.Box(x - 0.035f, x + 0.035f, y, h, 0, 0.09f, Finish::Iron);
    w.Strip(a, z, o.y1 - 0.52f, 0.075f, 0.095f);
    if (shop) w.Box(a, z, y - 0.15f, 0.15f, 0, 0.14f, Finish::Iron);
  } else if (b.kind == Kind::Civic || (b.exteriorSeed % 4 == 0 && o.floor == 0)) {
    // Shallow segmental arch, leaving the rectangular opening clear.
    glm::vec3 p = w.Point(a - 0.08f, o.y1, 0.11f);
    for (int i = 1; i <= 6; ++i) {
      const float t = i / 6.0f;
      const glm::vec3 q = w.Point(a - 0.08f + (z - a + 0.16f) * t,
                                  o.y1 + 1.04f * t * (1 - t), 0.11f);
      w.Quad(p, q - p, {0, 0.14f, 0}, Finish::Stone);
      w.Quad(p + glm::vec3(0, 0.14f, 0), q - p, -w.out * 0.11f, Finish::Stone);
      p = q;
    }
  } else {
    w.Box(a - 0.1f, z + 0.1f, o.y1, 0.11f, 0, 0.13f, Finish::Stone);
    if (front && b.exteriorSeed % 3 == 0) {
      for (float u : {a - 0.33f, z + 0.04f})
        w.Box(u, u + 0.29f, y, h, 0, 0.055f, Finish::Sign);
    }
    if (seed % 8 == 0) {
      w.Box(x - 0.35f, x + 0.35f, y - 0.36f, 0.35f, 0, 0.36f, Finish::Stone);
      for (int j = 0; j < 3; ++j)
        w.Strip(x - 0.28f, x + 0.28f, y - 0.29f + j * 0.08f, 0.04f, 0.37f);
    }
  }
}

void ShopSign(const Wall& w, float y, uint32_t seed) {
  // Fascia just above the existing awning, with a projecting double-sided
  // sign on a bracket at the end of the shop.
  const float x = w.length * 0.5f, r = std::min(2.4f, x - 0.34f);
  const Finish paint = seed % 3 == 0 ? Finish::Sign : Finish::Copper;
  w.Box(x - r, x + r, y, 0.53f, 0, 0.14f, paint);
  // CAFE, SALE and DELI. Positive u runs to the viewer's left.
  constexpr int letters[][4] = {{0x39, 0x77, 0x71, 0x79},
                                {0x6d, 0x77, 0x38, 0x79},
                                {0x5e, 0x79, 0x38, 0x06}};
  for (int i = 0; i < 4; ++i)
    Letter(w, x + (1.5f - i) * 0.38f, y + 0.115f, 0.15f, 0.15f, letters[seed % 3][i]);
  w.Box(0.55f, 0.62f, y + 0.48f, 0.06f, 0, 1.48f, Finish::Iron);
  w.Box(0.52f, 0.65f, y - 0.12f, 0.6f, 0.68f, 1.42f, paint);
  for (float u : {0.51f, 0.66f})
    w.Quad(w.Point(u, y + 0.09f, 0.82f), w.out * 0.46f, {0, 0.16f, 0}, Finish::Stone);
}

void Courses(const Wall& w, const Building& b, float top, bool front, bool rear,
             const std::vector<const Opening*>& openings) {
  const float y = b.baseY, end = w.length;
  const bool garage = b.kind == Kind::Garage;
  const bool apartment = b.kind == Kind::Residential || b.kind == Kind::MixedUse;
  float left = end, right = end;
  for (const Opening* o : openings) {
    if (o->kind == Opening::Kind::Door && o->floor == 0) {
      left = o->u0;
      right = o->u1;
    }
  }
  w.Box(0, left, y, 0.32f, 0, 0.115f, Finish::Concrete);
  w.Box(right, end, y, 0.32f, 0, 0.115f, Finish::Concrete);
  w.Box(0, end, top - 0.2f, 0.21f, 0, 0.29f, Finish::Stone);
  w.Box(0, end, top - 0.34f, 0.14f, 0, 0.17f, Finish::Concrete);
  for (float u : {0.0f, end - 0.28f})
    w.Box(u, u + 0.28f, y + 0.32f, top - y - 0.66f, 0, 0.16f, Finish::Stone);
  for (const auto& floor : b.floors) {
    if (floor.y0 <= y || floor.y0 >= top - 0.1f) continue;
    w.Box(0, end, floor.y0 - 0.12f, garage ? 0.32f : 0.16f, 0,
          garage ? 0.35f : 0.14f, garage ? Finish::Concrete : Finish::Stone);
    if (garage && end > 5) {
      // The rising edge of a ramp visible behind the deck guard.
      w.Quad(w.Point(0.34f, floor.y0 + 0.18f, 0.08f),
             w.along * (end - 0.68f) + glm::vec3(0, 0.55f, 0), {0, 0.12f, 0}, Finish::Stone);
    }
  }
  if (b.kind == Kind::Office || b.kind == Kind::Civic) {
    // Put a pier midway between each pair of neighbouring windows, so every
    // window sits centred in its bay. Skip the piers on a building whose
    // windows are unevenly spaced or whose upper openings would be clipped.
    std::vector<const Opening*> row;
    for (const Opening* o : openings)
      if (o->kind == Opening::Kind::Window && o->floor == 1) row.push_back(o);
    std::sort(row.begin(), row.end(),
              [](const Opening* p, const Opening* q) { return p->u0 < q->u0; });
    constexpr float kPier = 0.17f;
    std::vector<float> mids;
    bool ok = row.size() >= 3;
    float gap0 = 0;
    for (size_t i = 1; ok && i < row.size(); ++i) {
      const float gap = row[i]->u0 - row[i - 1]->u1;
      if (i == 1) gap0 = gap;
      ok = gap >= kPier + 0.3f && std::abs(gap - gap0) < 0.1f &&
           std::abs((row[i]->u1 - row[i]->u0) - (row[0]->u1 - row[0]->u0)) < 0.1f;
      mids.push_back((row[i - 1]->u1 + row[i]->u0) * 0.5f);
    }
    for (float m : mids)
      for (const Opening* o : openings)
        if (o->floor >= 1 && o->u0 < m + kPier * 0.5f + 0.05f &&
            o->u1 > m - kPier * 0.5f - 0.05f)
          ok = false;
    if (ok) {
      const float base = y + b.groundFloorHeight;
      for (float m : mids)
        w.Box(m - kPier * 0.5f, m + kPier * 0.5f, base, top - base, 0, 0.24f, Finish::Stone);
    }
  }
  if (apartment && rear) FireEscape(w, b);
  if (apartment && front && end > 4.0f) {
    // Stack balconies on the same bay. Leave room for the shop awning.
    const int column = b.exteriorSeed % 2;
    int lastFloor = -1;
    for (const Opening* o : openings) {
      // Enterable buildings carry a real balcony doorway (a Door record on
      // an upper floor); solid ones paint the same doorway over a window.
      const bool real = o->kind == Opening::Kind::Door && o->floor >= 1;
      if (real) {
        const float slab = o->y0;
        for (float u : {o->u0 - 0.1f, o->u1})
          w.Box(u, u + 0.1f, slab, o->y1 - slab + 0.08f, 0, 0.12f, Finish::Iron);
        w.Box(o->u0 - 0.1f, o->u1 + 0.1f, o->y1, 0.08f, 0, 0.12f, Finish::Iron);
        Landing(w, o->u0 - 0.42f, o->u1 + 0.42f, slab, false);
        continue;
      }
      if (b.enterable || o->kind != Opening::Kind::Window) continue;
      if (o->floor == lastFloor || o->floor < (b.kind == Kind::MixedUse ? 2 : 1)) continue;
      if ((o->u0 < end * 0.5f) != (column == 0)) continue;
      lastFloor = o->floor;
      // Painted doorway: the window extends down to the slab as glass.
      float slab = o->y0 - 0.56f;
      for (const auto& fl : b.floors)
        if (fl.y0 > y + 0.1f && fl.y0 <= o->y0 - 0.3f) slab = std::min(slab, fl.y0);
      w.Strip(o->u0, o->u1, slab, o->y0 - slab, 0.012f, Finish::Glass);
      for (float u : {o->u0 - 0.07f, o->u1})
        w.Box(u, u + 0.07f, slab, o->y1 - slab, 0, 0.09f, Finish::Iron);
      w.Box(o->u0, o->u1, o->y0 - 0.04f, 0.08f, 0, 0.09f, Finish::Iron);
      Landing(w, o->u0 - 0.42f, o->u1 + 0.42f, slab, false);
    }
  }
  if (front && b.kind == Kind::MixedUse) ShopSign(w, y + b.groundFloorHeight - 0.7f, b.exteriorSeed);
  if (rear || b.kind == Kind::Commercial || (front && apartment)) {
    w.Box(0.35f, 0.45f, y, top - y - 0.2f, 0.08f, 0.19f, Finish::Copper);
    w.Box(0.31f, 0.49f, y + 0.22f, 0.12f, 0, 0.24f, Finish::Iron);
    if (rear || b.kind == Kind::Commercial) {
      w.Box(0.54f, 0.61f, y, 1.35f, 0, 0.12f, Finish::Iron);
      w.Box(0.46f, 0.69f, y + 1.35f, 0.46f, 0, 0.18f, Finish::Concrete);
      w.Strip(0.49f, 0.66f, y + 1.62f, 0.12f, 0.19f);
      w.Strip(0.4f, left, y + 2.72f, 0.048f, 0.12f);
      if (right < end) w.Strip(right, end - 0.28f, y + 2.72f, 0.048f, 0.12f);
      if (end > 6 && (left == end || right < end - 1.6f)) {
        w.Box(end - 1.55f, end - 0.6f, y + 2, 0.68f, 0, 0.37f, Finish::Stone);
        for (int i = 0; i < 5; ++i)
          w.Strip(end - 1.45f, end - 0.7f, y + 2.09f + i * 0.11f, 0.06f, 0.38f);
      }
    }
  }
}

// Dress one clear patch per roof. Keep zipline roofs clear for pedestrians,
// and reject patches over the parapet or an existing fixture.
void Roof(const Wall& w, const Building& b, const tactics::Obstacle& roof,
          const std::vector<const tactics::MassingDetail*>& fixtures) {
  const float y = roof.bounds.max.y;
  // Give some stair bulkheads a mansard cap. Confine both pitches to
  // their footprint so the playable roof stays flat and clear.
  for (const auto* f : fixtures) {
    if (b.exteriorSeed % 2 == 0 || f->footprint.size() != 4) continue;
    const auto& fp = f->footprint;
    const glm::vec2 center = (fp[0] + fp[2]) * 0.5f;
    if (glm::distance(fp[0], fp[2]) < 2.4f) continue;  // Smaller tank or AC unit.
    const auto corner = [&](int i, float scale, float rise) {
      const auto p = center + (fp[i % 4] - center) * scale;
      return glm::vec3(p.x, f->y1 + rise, p.y);
    };
    for (int i = 0; i < 4; ++i) {
      const auto p = corner(i, 1, 0), q = corner(i, 0.72f, 0.48f);
      w.Quad(p, corner(i + 1, 1, 0) - p, q - p, Finish::Iron, 0.72f);
      w.Quad(q, corner(i + 1, 0.72f, 0.48f) - q, corner(i, 0, 0.64f) - q,
             Finish::Iron, 0);
    }
  }
  for (float fraction : {0.5f, 0.27f, 0.73f}) {
    const float x = w.length * fraction;
    const auto p = w.Point(x, y, -1.8f);
    const glm::vec2 center(p.x, p.z);
    bool fits = true;
    for (float u : {-1.65f, 1.65f}) {
      for (float d : {-1.2f, 1.2f}) {
        auto q = w.Point(x + u, y, d - 1.8f);
        fits &= tactics::PointInConvexPolygon({q.x, q.z}, roof.footprint);
      }
    }
    for (auto* fixture : fixtures) {
      glm::vec2 c(0);
      for (auto q : fixture->footprint) c += q / static_cast<float>(fixture->footprint.size());
      fits &= glm::distance(c, center) > 3.0f;
    }
    if (!fits) continue;
    switch ((b.exteriorSeed >> 8) % 6) {
      case 0:  // Chimney with a projecting cap and two clay pots.
        w.Box(x - 0.6f, x + 0.6f, y, 1.25f, -2.1f, -1.5f, Finish::Brick);
        w.Box(x - 0.7f, x + 0.7f, y + 1.25f, 0.11f, -2.2f, -1.4f, Finish::Stone);
        for (float u : {x - 0.4f, x + 0.1f})
          w.Box(u, u + 0.3f, y + 1.36f, 0.28f, -1.95f, -1.65f, Finish::Copper);
        break;
      case 1:  // TV aerial and vent stack.
        w.Box(x, x + 0.07f, y, 2.7f, -1.8f, -1.73f, Finish::Iron);
        for (int i = 0; i < 4; ++i)
          w.Box(x - 0.7f, x + 0.7f, y + 1.9f + i * 0.22f, 0.045f, -1.79f, -1.74f, Finish::Iron);
        w.Box(x - 1, x - 0.5f, y, 0.74f, -2, -1.5f, Finish::Concrete);
        w.Box(x - 1.1f, x - 0.4f, y + 0.74f, 0.1f, -2.1f, -1.4f, Finish::Iron);
        break;
      case 2:  // Roof sign on twin standards.
        for (float u : {x - 1, x + 1})
          w.Box(u, u + 0.1f, y, 1.8f, -1.9f, -1.8f, Finish::Iron);
        w.Box(x - 1.5f, x + 1.5f, y + 0.95f, 1.1f, -1.8f, -1.65f, Finish::Sign);
        for (float u : {x - 1.2f, x - 0.4f, x + 0.4f})
          w.Strip(u, u + 0.66f, y + 1.4f, 0.22f, -1.63f, Finish::Stone);
        break;
      case 3:  // Tilted solar array.
        for (float u : {x - 1.25f, x + 0.96f})
          w.Box(u, u + 0.22f, y, 0.65f, -2.4f, -2.28f, Finish::Iron);
        for (int i = 0; i < 4; ++i)
          w.Quad(w.Point(x - 1.44f + 0.72f * i, y + 0.1f, -1.1f),
                 w.along * 0.69f, -w.out * 1.4f + glm::vec3(0, 0.61f, 0), Finish::Glass);
        break;
      case 4:  // Pitched glazed skylight with a ridge and end frames.
        w.Box(x - 1.42f, x + 1.42f, y, 0.26f, -2.6f, -1, Finish::Concrete);
        for (float side : {-1.0f, 1.0f}) {
          const auto pitch = w.out * (0.8f * side) - glm::vec3(0, 0.56f, 0);
          w.Quad(w.Point(x - 1.4f, y + 0.82f, -1.8f), w.along * 2.8f, pitch, Finish::Glass);
          for (int i = -2; i <= 2; ++i)
            w.Quad(w.Point(x + 0.68f * i, y + 0.84f, -1.8f), w.along * 0.05f, pitch, Finish::Stone);
        }
        break;
      case 5: {  // Satellite dish with an inclined octagonal bowl.
        w.Box(x - 0.08f, x + 0.08f, y, 1.05f, -1.88f, -1.72f, Finish::Iron);
        const auto hub = w.Point(x, y + 1, -1.8f);
        const auto up = glm::vec3(0, 0.8f, 0) - w.out * 0.6f;
        const auto axis = glm::vec3(0, 0.6f, 0) + w.out * 0.8f;
        const auto rim = [&](float angle) {
          return hub + 0.18f * axis +
                 0.77f * (std::cos(angle) * w.along + std::sin(angle) * up);
        };
        for (int i = 0; i < 8; ++i) {
          const auto p = rim(0.78539816f * i), q = rim(0.78539816f * (i + 1));
          const auto n = glm::normalize(glm::cross(p - hub, q - hub));
          const GLuint k = static_cast<GLuint>(w.vertices.size());
          w.vertices.insert(w.vertices.end(), {{hub, n}, {p, n}, {q, n}});
          w.indices.insert(w.indices.end(), {k, k + 1, k + 2});
          w.materials.resize(w.vertices.size(), static_cast<uint8_t>(Finish::Stone));
        }
        w.Quad(hub, axis * 0.6f, w.along * 0.05f, Finish::Iron);
        break;
      }
    }
    return;
  }
}

Finish WallFinish(const Building& b) {
  if (b.simplified || b.frontageEdge < 0) return Finish::Plain;
  if (b.kind == Kind::Residential || b.kind == Kind::MixedUse)
    return b.style % 2 ? Finish::Brick : Finish::Render;
  return b.kind == Kind::Civic ? Finish::Stone : Finish::Concrete;
}

}  // namespace

void AppendWallMaterials(const tactics::Scene& scene, size_t obstacleIndex,
                         const std::vector<LitTriangleMesh::Vertex>& vertices,
                         std::vector<uint8_t>* materials) {
  const auto& obstacle = scene.obstacles[obstacleIndex];
  const size_t first = materials->size();
  materials->resize(vertices.size(), 0);
  if (obstacle.building < 0 || obstacle.building >= static_cast<int>(scene.buildings.size())) return;
  const auto& b = scene.buildings[obstacle.building];
  const Finish finish = WallFinish(b);
  if (finish == Finish::Plain || b.obstacle < 0 ||
      b.obstacle >= static_cast<int>(scene.obstacles.size())) return;

  // The ceiling edges share the outer wall plane. Give both faces
  // the same finish, but leave indoor reveals and horizontal slabs plain.
  const bool upper = static_cast<int>(obstacleIndex) == b.upperObstacle;
  const auto& footprint = upper ? obstacle.footprint : scene.obstacles[b.obstacle].footprint;
  for (size_t j = first; j < vertices.size(); ++j) {
    const auto& v = vertices[j];
    if (std::abs(v.normal.y) > 0.01f) continue;
    const glm::vec2 n(v.normal.x, v.normal.z), p(v.pos.x, v.pos.z);
    for (size_t k = 0; k < footprint.size(); ++k) {
      const auto a = footprint[k], d = footprint[(k + 1) % footprint.size()] - a;
      if (std::abs(glm::dot(p - a, n)) < 0.002f && std::abs(glm::dot(d, n)) < 0.002f &&
          glm::dot(n, glm::vec2(d.y, -d.x)) > 0.0f) {
        (*materials)[j] = static_cast<uint8_t>(finish);
        break;
      }
    }
  }
}

void AppendBuildingExteriors(const tactics::Scene& scene,
                             std::vector<LitTriangleMesh::Vertex>* vertices,
                             std::vector<GLuint>* indices, std::vector<int>* groups,
                             std::vector<uint8_t>* materials) {
  struct Exterior {
    std::map<int, std::vector<const Opening*>> walls;
    std::vector<const tactics::MassingDetail*> fixtures;
    std::vector<glm::vec2> breaks;
  };
  const int count = static_cast<int>(scene.buildings.size());
  std::vector<Exterior> exteriors(count);
  for (const auto& o : scene.facadeOpenings) {
    if (o.building >= 0 && o.building < count && o.kind != Opening::Kind::Breach)
      exteriors[o.building].walls[o.wallEdge].push_back(&o);
  }
  for (const auto& d : scene.massing) {
    if (d.building >= 0 && d.building < count && d.kind == tactics::MassingDetail::Kind::RoofFixture)
      exteriors[d.building].fixtures.push_back(&d);
  }
  // Enterable buildings index openings on the roof slab. Their actual
  // wall prisms can die independently. KillObstacle preserves the XZ
  // centre of each dead piece, even after its footprint has been cleared.
  for (const auto& o : scene.obstacles) {
    if (o.dead && o.kind == tactics::ObstacleKind::Wall && o.building >= 0 && o.building < count)
      exteriors[o.building].breaks.emplace_back(o.bounds.min.x, o.bounds.min.z);
  }
  for (int i = 0; i < count; ++i) {
    const auto& b = scene.buildings[i];
    if (b.dead || b.simplified || b.frontageEdge < 0 || b.obstacle < 0 ||
        b.obstacle >= static_cast<int>(scene.obstacles.size())) continue;
    const auto& base = scene.obstacles[b.obstacle];
    const auto& exterior = exteriors[i];
    for (const auto& [edge, openings] : exterior.walls) {
      glm::vec2 a, q;
      const auto live = std::find_if(openings.begin(), openings.end(),
                                     [](const Opening* o) { return !o->dead; });
      if (live == openings.end() || !tactics::FacadeOpeningEdge(scene, **live, &a, &q)) continue;
      const float length = glm::distance(a, q);
      if (length < 1.5f) continue;
      const glm::vec2 dir = (q - a) / length;
      const Wall w{{a.x, 0, a.y}, {dir.x, 0, dir.y}, {dir.y, 0, -dir.x}, length,
                   *vertices, *indices, *materials};
      const bool front = edge == b.frontageEdge;
      const bool rear = edge == b.courtyardEdge;
      bool wallLost = false;
      for (const auto& p : exterior.breaks) {
        const float u = std::clamp(glm::dot(p - a, dir), 0.0f, length);
        if (glm::distance(a + u * dir, p) < 0.4f) wallLost = true;
      }
      bool broken = base.dead || wallLost;
      uint32_t seed = b.exteriorSeed ^ static_cast<uint32_t>(edge);
      for (const auto* o : openings) {
        seed = 1664525u * seed + 1013904223u;
        broken |= o->dead || o->detached;
        if (o->dead || wallLost) continue;
        if (o->kind == Opening::Kind::Window) Window(w, b, *o, front, seed >> 16);
        else if (o->floor == 0) Entrance(w, b, *o, front);
      }
      if (!broken) Courses(w, b, base.bounds.max.y, front, rear, openings);
      if (!front || base.dead) continue;
      if (b.upperObstacle >= static_cast<int>(scene.obstacles.size())) continue;
      const auto& roof = b.upperObstacle >= 0 ? scene.obstacles[b.upperObstacle] : base;
      if (roof.dead || roof.footprint.empty()) continue;
      bool clear = true;
      for (const auto& line : scene.ziplines) {
        for (auto p : {line.a, line.b}) {
          if (std::abs(p.y - roof.bounds.max.y) < 0.2f &&
              tactics::PointInConvexPolygon({p.x, p.z}, roof.footprint)) clear = false;
        }
      }
      for (const auto* fixture : exterior.fixtures) clear &= !fixture->dead;
      if (clear) Roof(w, b, roof, exterior.fixtures);
    }
    groups->resize(indices->size() / 3, count + i);
  }
}

}  // namespace gfx
