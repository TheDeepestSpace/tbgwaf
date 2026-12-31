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

using Poly = std::vector<glm::vec2>;

float SignedArea(const Poly& p) {
  float a = 0;
  for (size_t i = 0; i < p.size(); ++i) {
    const glm::vec2 q = p[i], r = p[(i + 1) % p.size()];
    a += q.x * r.y - r.x * q.y;
  }
  return 0.5f * a;
}

// Where trim may stand on one wall: the (u, y) outlines of the faces still
// standing there, each convex and counter-clockwise. Trim is the wall's own
// surface, so it is cut wherever the wall under it is cut. `start` / `end`
// are the y-ranges the faces cover at either corner, where the bands wrap.
struct Patches {
  std::vector<Poly> faces;
  std::vector<glm::vec2> start, end;
  std::vector<glm::vec4> bounds;  // Per face (lo.u, lo.y, hi.u, hi.y), see Seal.

  void Seal() {
    bounds.clear();
    for (const Poly& f : faces) {
      glm::vec4 b(1e9f, 1e9f, -1e9f, -1e9f);
      for (const auto& v : f) b = {std::min(b.x, v.x), std::min(b.y, v.y), std::max(b.z, v.x), std::max(b.w, v.y)};
      bounds.push_back(b);
    }
  }
  // The faces whose bounds overlap [lo, hi]; true when one of them holds
  // all of `corners` (the part is whole on it, nothing to cut).
  bool Near(glm::vec2 lo, glm::vec2 hi, const std::vector<glm::vec2>& corners,
            std::vector<size_t>* out) const {
    out->clear();
    for (size_t i = 0; i < faces.size(); ++i) {
      const glm::vec4& b = bounds[i];
      if (b.x > hi.x + 1e-4f || b.z < lo.x - 1e-4f || b.y > hi.y + 1e-4f || b.w < lo.y - 1e-4f)
        continue;
      bool all = true;
      for (const auto& c : corners) all = all && tactics::PointInConvexPolygon(c, faces[i]);
      if (all) return true;
      out->push_back(i);
    }
    return false;
  }
};

// Keep the part of a convex polygon on the left of each edge of `clip`.
// `uy` maps a vertex into the clip's (u, y) plane.
template <typename P, typename F>
std::vector<P> ClipConvex(std::vector<P> poly, const Poly& clip, F uy) {
  for (size_t i = 0; i < clip.size() && poly.size() >= 3; ++i) {
    const glm::vec2 e0 = clip[i], e = clip[(i + 1) % clip.size()] - e0;
    const auto side = [&](const P& p) {
      const glm::vec2 q = uy(p) - e0;
      return e.x * q.y - e.y * q.x;
    };
    std::vector<P> next;
    for (size_t k = 0; k < poly.size(); ++k) {
      const P& a = poly[k];
      const P& b = poly[(k + 1) % poly.size()];
      const float sa = side(a), sb = side(b);
      if (sa >= 0) next.push_back(a);
      if ((sa >= 0) != (sb >= 0)) next.push_back(a + (b - a) * (sa / (sa - sb)));
    }
    poly = std::move(next);
  }
  if (poly.size() < 3) poly.clear();
  return poly;
}

float Area3(const std::vector<glm::vec3>& p) {
  glm::vec3 n(0);
  for (size_t i = 1; i + 1 < p.size(); ++i) n += glm::cross(p[i] - p[0], p[i + 1] - p[0]);
  return 0.5f * glm::length(n);
}

// Local coordinates are distance along the edge, world height, distance
// out from the wall. Small rails and trim use two-sided strips. Boxes that
// sit on the wall omit their hidden back. No separate draws per part.
// With `patches`, every part is cut to the faces behind it, and the cut
// faces of a box are closed, so trim breaks exactly where its wall does.
struct Wall {
  glm::vec3 origin, along, out;
  float length;
  std::vector<LitTriangleMesh::Vertex>& vertices;
  std::vector<GLuint>& indices;
  std::vector<uint8_t>& materials;
  const Patches* patches = nullptr;
  // Parts that stand on the ground rather than the wall (an entrance's
  // steps). Drawn uncut with a live door, never on a chunk.
  bool grounded = true;

  glm::vec3 Point(float u, float y, float d) const {
    return origin + along * u + glm::vec3(0, y, 0) + out * d;
  }
  glm::vec2 UY(const glm::vec3& p) const { return {glm::dot(p - origin, along), p.y}; }

  Wall Uncut() const {
    Wall w = *this;
    w.patches = nullptr;
    return w;
  }

  // A convex polygon facing `n`, wound like Quad whichever way it is given.
  void Polygon(const std::vector<glm::vec3>& p, glm::vec3 n, Finish finish) const {
    if (p.size() < 3) return;
    glm::vec3 g(0);
    for (size_t k = 1; k + 1 < p.size(); ++k) g += glm::cross(p[k] - p[0], p[k + 1] - p[0]);
    const bool flip = glm::dot(g, n) > 0;
    const GLuint i = static_cast<GLuint>(vertices.size());
    for (size_t k = 0; k < p.size(); ++k) vertices.push_back({p[flip ? p.size() - 1 - k : k], n});
    for (GLuint k = 1; k + 1 < p.size(); ++k) indices.insert(indices.end(), {i, i + k, i + k + 1});
    materials.resize(vertices.size(), static_cast<uint8_t>(finish));
  }

  void Quad(glm::vec3 p, glm::vec3 u, glm::vec3 v, Finish finish, float topScale = 1) const {
    glm::vec3 n = glm::cross(v, u);
    if (glm::dot(n, n) < 1e-12f) return;
    n = glm::normalize(n);
    if (!patches) {
      const GLuint i = static_cast<GLuint>(vertices.size());
      vertices.insert(vertices.end(), {{p, n}, {p + u, n}, {p + u * topScale + v, n}, {p + v, n}});
      indices.insert(indices.end(), {i, i + 1, i + 2, i, i + 2, i + 3});
      materials.resize(vertices.size(), static_cast<uint8_t>(finish));
      return;
    }
    const std::vector<glm::vec3> quad = {p, p + u, p + u * topScale + v, p + v};
    std::vector<glm::vec2> corners;
    glm::vec2 lo(1e9f), hi(-1e9f);
    for (const auto& q : quad) {
      corners.push_back(UY(q));
      lo = glm::min(lo, corners.back());
      hi = glm::max(hi, corners.back());
    }
    std::vector<size_t> near;
    if (patches->Near(lo, hi, corners, &near)) return Polygon(quad, n, finish);
    std::vector<std::vector<glm::vec3>> parts;
    float area = 0;
    const auto uy = [this](const glm::vec3& q) { return UY(q); };
    for (const size_t k : near) {
      auto part = ClipConvex(quad, patches->faces[k], uy);
      if (part.empty()) continue;
      area += Area3(part);
      parts.push_back(std::move(part));
    }
    if (area >= 0.999f * Area3(quad)) return Polygon(quad, n, finish);
    for (const auto& part : parts) Polygon(part, n, finish);
  }

  void Strip(float a, float b, float y, float h, float d, Finish finish = Finish::Iron) const {
    Quad(Point(a, y, d), along * (b - a), {0, h, 0}, finish);
  }

  // The (u, y) outline `p` (counter-clockwise) extruded from back to front.
  void Prism(const Poly& p, float back, float front, Finish finish) const {
    std::vector<glm::vec3> face;
    for (const auto& q : p) face.push_back(Point(q.x, q.y, front));
    Polygon(face, out, finish);
    if (back != 0) {
      face.clear();
      for (const auto& q : p) face.push_back(Point(q.x, q.y, back));
      Polygon(face, -out, finish);
    }
    for (size_t i = 0; i < p.size(); ++i) {
      const glm::vec2 a = p[i], b = p[(i + 1) % p.size()];
      if (glm::distance(a, b) < 1e-5f) continue;
      const glm::vec2 e = glm::normalize(b - a);
      const glm::vec3 n = along * e.y - glm::vec3(0, e.x, 0);
      Polygon({Point(b.x, b.y, back), Point(a.x, a.y, back), Point(a.x, a.y, front),
               Point(b.x, b.y, front)},
              n, finish);
    }
  }

  void Box(float a, float b, float y, float h, float back, float front, Finish finish) const {
    if (b <= a || h <= 0 || front <= back) return;
    if (patches) {
      const Poly rect = {{a, y}, {b, y}, {b, y + h}, {a, y + h}};
      std::vector<size_t> near;
      if (patches->Near(rect[0], rect[2], rect, &near)) return Uncut().Box(a, b, y, h, back, front, finish);
      std::vector<Poly> parts;
      float area = 0;
      for (const size_t k : near) {
        Poly part = ClipConvex(rect, patches->faces[k], [](const glm::vec2& q) { return q; });
        if (part.empty()) continue;
        area += std::abs(SignedArea(part));
        parts.push_back(std::move(part));
      }
      if (area < 0.999f * (b - a) * h) {
        for (const Poly& part : parts) Prism(part, back, front, finish);
        return;
      }
      return Uncut().Box(a, b, y, h, back, front, finish);
    }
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

// Where this wall meets the next dressed one round a convex corner: its
// own end, and the next wall's outward normal. A band of depth `t` on
// both walls leaves a wedge open at the corner; the cap fills it, mitred
// on the bisector, so courses, cornice and quoins wrap round as one.
struct Corner {
  glm::vec3 nextOut;
  bool wraps = false;
};

void CornerCap(const Wall& w, const Corner& c, float y, float h, float t, Finish finish) {
  if (!c.wraps || h <= 0 || t <= 0) return;
  const glm::vec3 corner = w.Point(w.length, 0, 0);
  const glm::vec3 m = (w.out + c.nextOut) * (t / (1 + glm::dot(w.out, c.nextOut)));
  const glm::vec3 p0 = corner + w.out * t, p1 = corner + m, p2 = corner + c.nextOut * t;
  const auto cap = [&](float y0, float y1) {
    if (y1 - y0 < 1e-3f) return;
    const glm::vec3 lo(0, y0, 0), hi(0, y1, 0);
    w.Polygon({corner + hi, p2 + hi, p1 + hi, p0 + hi}, {0, 1, 0}, finish);
    w.Polygon({corner + lo, p0 + lo, p1 + lo, p2 + lo}, {0, -1, 0}, finish);
    for (const auto& [a, b] : {std::pair{p0, p1}, std::pair{p1, p2}}) {
      const glm::vec3 n = glm::normalize(glm::cross(glm::vec3(0, 1, 0), b - a));
      w.Polygon({a + lo, a + hi, b + hi, b + lo}, n, finish);
    }
  };
  if (!w.patches) return cap(y, y + h);
  for (const glm::vec2& span : w.patches->end) cap(std::max(y, span.x), std::min(y + h, span.y));
}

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
  if (front && b.kind == Kind::House) {
    const float d = std::min(b.setback + 0.12f, 1.45f);
    const Finish paint = (b.exteriorSeed & 16) ? Finish::Sign : Finish::Copper;
    // Lintel, deep reveals and an optional porch with paired columns.
    w.Box(a - 0.17f, z + 0.17f, y, 0.16f, 0, 0.16f, paint);
    for (float u : {a - 0.15f, z})
      w.Box(u, u + 0.15f, door.y0, y - door.y0, 0, 0.14f, paint);
    if (b.exteriorSeed % 4 != 1) {
      w.Box(a - 0.42f, z + 0.42f, y + 0.09f, 0.14f, 0, d, Finish::Slate);
      if (w.grounded && !door.dead) {
        for (float u : {a - 0.29f, z + 0.15f}) {
          w.Box(u, u + 0.14f, door.y0, y + 0.09f - door.y0, d - 0.22f, d - 0.08f, Finish::Stone);
          w.Box(u - 0.04f, u + 0.18f, door.y0, 0.38f, d - 0.26f, d - 0.04f, paint);
        }
      }
    }
    if (w.grounded && !door.dead) {
      // Lawn and a low planting bed beside the path, clear of the gate.
      for (bool left : {true, false}) {
        const float lo = left ? 0 : z + 0.45f, hi = left ? a - 0.45f : w.length;
        w.Uncut().Box(lo, hi, door.y0, 0.025f, 0, b.setback, Finish::Foliage);
        if (b.setback > 0.92f && (b.exteriorSeed >> (left ? 6 : 7)) % 2) {
          w.Uncut().Box(lo, hi, door.y0, 0.2f, 0.1f, 0.55f, Finish::Copper);
          for (float u = lo + 0.06f; u + 0.30f < hi; u += 0.38f)
            w.Uncut().Box(u, u + 0.30f, door.y0 + 0.2f, 0.18f, 0.15f, 0.5f, Finish::Foliage);
        }
      }
      // Pavers stop at the sidewalk. No raised lip across the entrance.
      const int count = static_cast<int>(std::ceil(b.setback / 0.45f));
      for (int i = 0; i < count; ++i)
        w.Uncut().Box(a, z, door.y0, 0.04f, i * b.setback / count,
                      (i + 1) * b.setback / count - 0.025f, Finish::Stone);
    }
  } else if (front && b.kind == Kind::Commercial) {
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
  // The steps stand on the pavement, not the wall: they stay while the door
  // does and never ride off on a chunk.
  const float rise = door.y0 - b.baseY;
  if (rise < 0.1f || !w.grounded || (w.patches && door.dead)) return;
  const Wall ground = w.Uncut();
  const float run = std::max(0.9f, rise / 0.4f);
  for (int i = 0; i < 3; ++i)
    ground.Box(a - 0.12f, z + 0.12f, b.baseY + rise * (2 - i) / 3, rise / 3,
               i * run / 3, (i + 1) * run / 3, Finish::Stone);
  for (float u : {a - 0.1f, z + 0.1f}) {
    ground.Box(u, u + 0.05f, door.y0, 0.83f, 0.04f, 0.09f, Finish::Iron);
    ground.Box(u, u + 0.05f, b.baseY, 0.83f, run - 0.05f, run, Finish::Iron);
    ground.Quad(ground.Point(u, door.y0 + 0.8f, 0), w.out * run - glm::vec3(0, rise, 0),
                {0, 0.07f, 0}, Finish::Iron);
  }
}

void Window(const Wall& w, const Building& b, const Opening& o, bool front, uint32_t seed) {
  const float a = o.u0, z = o.u1, x = (a + z) * 0.5f, y = o.y0, h = o.y1 - y;
  const bool shop = b.kind == Kind::MixedUse && o.floor == 0;
  // A dark backing for solid prisms only. Hollow windows are real holes.
  if (!b.enterable) w.Strip(a, z, y, h, 0.012f, Finish::Glass);
  if (b.kind == Kind::House) {
    w.Box(a - 0.12f, z + 0.12f, o.y1, 0.10f, 0, 0.15f, Finish::Stone);
    w.Box(a - 0.13f, z + 0.13f, y - 0.14f, 0.08f, 0, 0.21f, Finish::Stone);
    if (b.exteriorSeed % 3 != 0) {
      const Finish paint = b.exteriorSeed % 3 == 1 ? Finish::Iron : Finish::Sign;
      for (float u : {a - 0.32f, z + 0.07f}) {
        w.Box(u, u + 0.25f, y, h, 0, 0.065f, paint);
        for (float dy : {0.12f, h - 0.18f})
          w.Box(u, u + 0.25f, y + dy, 0.06f, 0.065f, 0.084f, Finish::Copper);
      }
    }
    if (front && seed % 3 == 0) {
      w.Box(a, z, y - 0.34f, 0.19f, 0, 0.32f, Finish::Copper);
      for (float u : {a + 0.06f, x - 0.09f, z - 0.24f})
        w.Box(u, u + 0.18f, y - 0.15f, 0.13f, 0.15f, 0.30f, Finish::Foliage);
    }
  } else if (b.kind == Kind::Garage) {
    w.Box(a, z, y + 0.14f, 0.085f, 0, 0.13f, Finish::Iron);
    w.Strip(x - 0.045f, x + 0.045f, y, 0.24f, 0.13f);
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
             const std::vector<const Opening*>& openings, const Corner& corner) {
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
  // Each wall closes the corner at its far end, so every wedge is drawn once.
  CornerCap(w, corner, y, 0.32f, 0.115f, Finish::Concrete);
  CornerCap(w, corner, top - 0.2f, 0.21f, 0.29f, Finish::Stone);
  CornerCap(w, corner, top - 0.34f, 0.14f, 0.17f, Finish::Concrete);
  CornerCap(w, corner, y + 0.32f, top - y - 0.66f, 0.16f, Finish::Stone);
  for (const auto& floor : b.floors) {
    if (floor.y0 <= y || floor.y0 >= top - 0.1f) continue;
    w.Box(0, end, floor.y0 - 0.12f, garage ? 0.32f : 0.16f, 0,
          garage ? 0.35f : 0.14f, garage ? Finish::Concrete : Finish::Stone);
    CornerCap(w, corner, floor.y0 - 0.12f, garage ? 0.32f : 0.16f, garage ? 0.35f : 0.14f,
              garage ? Finish::Concrete : Finish::Stone);
  }
  if (b.kind == Kind::Office || b.kind == Kind::Civic || garage) {
    // Put a pier midway between each pair of neighbouring windows, so every
    // window sits centred in its bay. Skip the piers on a building whose
    // windows are unevenly spaced or whose upper openings would be clipped.
    std::vector<const Opening*> row;
    for (const Opening* o : openings)
      if (o->kind == Opening::Kind::Window && o->floor == 1) row.push_back(o);
    std::sort(row.begin(), row.end(),
              [](const Opening* p, const Opening* q) { return p->u0 < q->u0; });
    const float kPier = garage ? 0.18f : 0.17f;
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
        w.Box(m - kPier * 0.5f, m + kPier * 0.5f, base, top - base, 0, garage ? 0.32f : 0.24f,
              garage ? Finish::Concrete : Finish::Stone);
    }
  }
  if (apartment && rear) FireEscape(w, b);
  if ((apartment || b.kind == Kind::House) && front && end > 4.0f) {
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
        // Threshold over the floor inset, between the wall's inner face and
        // the floor piece. The balcony's walk surface isn't drawn (the
        // Landing is its slab), so this closes the gap in the doorway.
        w.Box(o->u0, o->u1, slab - 0.13f, 0.13f, -0.55f, -0.3f, Finish::Stone);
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
  if (b.kind == Kind::House) {
    constexpr Finish paint[] = {Finish::Brick, Finish::Render, Finish::Sage, Finish::Ochre, Finish::Blue};
    return paint[(b.exteriorSeed >> 8) % 5];
  }
  if (b.kind == Kind::Residential || b.kind == Kind::MixedUse)
    return b.style % 2 ? Finish::Brick : Finish::Render;
  return b.kind == Kind::Civic ? Finish::Stone : Finish::Concrete;
}

constexpr float kOnLine = 0.03f;      // A face this close to an edge line lies on it.
constexpr float kReach = 1.0f;        // Trim may overhang a wall's outline this far.
constexpr float kWallDepth = 0.6f;    // Thicker than any hollow building's wall.
constexpr float kMinWallChunk = 0.15f;  // Thinner chunks are frame bars and trim.

struct Edge {
  glm::vec2 a{0}, dir{1, 0};
  float length = 0;
};

// The edge as it was laid out, however damaged the wall is now: the
// building's outline, or the line its openings recorded.
bool EdgeOf(const tactics::Scene& scene, const Building& b, int edge,
            const std::vector<const Opening*>& openings, Edge* e) {
  glm::vec2 a, q;
  bool ok = false;
  const size_t n = b.footprint.size();
  if (n >= 3 && edge >= 0 && edge < static_cast<int>(n) && !openings.empty() &&
      openings.front()->obstacle == b.obstacle) {
    a = b.footprint[edge];
    q = b.footprint[(edge + 1) % n];
    ok = true;
  }
  for (size_t i = 0; !ok && i < openings.size(); ++i) {
    const Opening& o = *openings[i];
    if (o.detached) {
      a = o.edgeA;
      q = o.edgeB;
      ok = true;
    } else if (o.obstacle >= 0 && o.obstacle < static_cast<int>(scene.obstacles.size()) &&
               !scene.obstacles[o.obstacle].dead) {
      ok = tactics::FacadeOpeningEdge(scene, o, &a, &q);
    }
  }
  if (!ok) return false;
  e->a = a;
  e->length = glm::distance(a, q);
  if (e->length < 1.5f) return false;
  e->dir = (q - a) / e->length;
  return true;
}

// Top of the walls the courses run under, as built.
float TopOf(const tactics::Scene& scene, const Building& b) {
  const bool live = b.obstacle >= 0 && b.obstacle < static_cast<int>(scene.obstacles.size()) &&
                    !scene.obstacles[b.obstacle].dead;
  if (!b.enterable && live) return scene.obstacles[b.obstacle].bounds.max.y;
  if (!b.floors.empty()) return b.floors.back().y1;
  return b.baseY + b.Height();
}

// The faces of `o` lying on the edge, as (u, y) outlines. A hollow
// building's wall shows only its outer face there, never the end of the
// wall that runs inward from the corner.
void FacesOn(const tactics::Obstacle& o, const Edge& e, bool hollow, std::vector<Poly>* out) {
  const glm::vec2 n(e.dir.y, -e.dir.x);
  // Broad phase: the bounds must reach the line.
  float lo = 1e9f, hi = -1e9f;
  for (const float x : {o.bounds.min.x, o.bounds.max.x}) {
    for (const float z : {o.bounds.min.z, o.bounds.max.z}) {
      const float d = glm::dot(glm::vec2(x, z) - e.a, n);
      lo = std::min(lo, d);
      hi = std::max(hi, d);
    }
  }
  if (lo > kOnLine || hi < -kOnLine) return;
  const std::vector<glm::vec2> fp = tactics::ObstacleFootprint(o);
  if (fp.size() < 3) return;
  glm::vec2 c(0);
  float depth = 0;
  for (const auto& p : fp) {
    c += p / static_cast<float>(fp.size());
    depth = std::max(depth, -glm::dot(p - e.a, n));
  }
  if (glm::dot(c - e.a, n) > -1e-3f || (hollow && depth > kWallDepth)) return;
  for (size_t k = 0; k < fp.size(); ++k) {
    const glm::vec2 p = fp[k], q = fp[(k + 1) % fp.size()];
    if (std::abs(glm::dot(p - e.a, n)) > kOnLine || std::abs(glm::dot(q - e.a, n)) > kOnLine)
      continue;
    const float u0 = glm::dot(p - e.a, e.dir), u1 = glm::dot(q - e.a, e.dir);
    if (std::abs(u1 - u0) < 1e-3f) continue;
    Poly face;
    if (o.profile.size() >= 3 && fp.size() == 4 && k % 2 == 0) {
      const glm::vec2 d = glm::normalize(fp[1] - fp[0]);
      for (const auto& v : o.profile) face.emplace_back(glm::dot(fp[0] + d * v.x - e.a, e.dir), v.y);
    } else {
      const float lo = std::min(u0, u1), hi = std::max(u0, u1);
      face = {{lo, o.bounds.min.y}, {hi, o.bounds.min.y}, {hi, o.bounds.max.y}, {lo, o.bounds.max.y}};
    }
    const float area = SignedArea(face);
    if (std::abs(area) < 1e-4f) continue;
    if (area < 0) std::reverse(face.begin(), face.end());
    out->push_back(std::move(face));
  }
}

// Let the faces along the wall's outline carry what overhangs it: the
// cornice lip above the top, the wedges round either corner.
void Extend(Patches* p, float length, float bottom, float top) {
  std::vector<Poly> extra;
  const auto span = [](const Poly& f, auto on, int axis, glm::vec2* out) {
    int hits = 0;
    glm::vec2 s(1e9f, -1e9f);
    for (const auto& v : f) {
      if (!on(v)) continue;
      ++hits;
      s = {std::min(s.x, v[axis]), std::max(s.y, v[axis])};
    }
    *out = s;
    return hits >= 2 && s.y - s.x > 1e-3f;
  };
  const auto near = [](float a, float b) { return std::abs(a - b) < kOnLine; };
  for (const Poly& f : p->faces) {
    glm::vec2 s;
    for (int side = 0; side < 2; ++side) {
      const float u = side ? length : 0;
      if (!span(f, [&](const glm::vec2& v) { return near(v.x, u); }, 1, &s)) continue;
      if (near(s.x, bottom)) s.x -= kReach;
      if (near(s.y, top)) s.y += kReach;
      const float a = side ? length : -kReach, b = side ? length + kReach : 0;
      extra.push_back({{a, s.x}, {b, s.x}, {b, s.y}, {a, s.y}});
      (side ? p->end : p->start).push_back(s);
    }
    for (int side = 0; side < 2; ++side) {
      const float y = side ? top : bottom;
      if (!span(f, [&](const glm::vec2& v) { return near(v.y, y); }, 0, &s)) continue;
      const float a = side ? top : bottom - kReach, b = side ? top + kReach : bottom;
      extra.push_back({{s.x, a}, {s.y, a}, {s.y, b}, {s.x, b}});
    }
  }
  p->faces.insert(p->faces.end(), extra.begin(), extra.end());
}

// The corner at the edge's far end, when the next edge is dressed too and
// the outline turns inward there.
Corner CornerOf(const Building& b, const std::map<int, Edge>& edges, int edge) {
  Corner c;
  const int n = static_cast<int>(b.footprint.size());
  const auto self = edges.find(edge);
  const auto next = edges.find(n >= 3 ? (edge + 1) % n : -1);
  if (self == edges.end() || next == edges.end()) return c;
  const Edge& e = self->second;
  const Edge& f = next->second;
  const glm::vec2 out(e.dir.y, -e.dir.x);
  if (glm::distance(e.a + e.dir * e.length, f.a) > 0.05f || glm::dot(f.dir, out) > -0.2f)
    return c;
  c.nextOut = {f.dir.y, 0, -f.dir.x};
  c.wraps = true;
  return c;
}

// Everything one wall wears, cut to `patches` (null: whole).
void DressWall(const tactics::Scene& scene, const Building& b, int edge, const Edge& e,
               const std::vector<const Opening*>& openings, const Corner& corner,
               const Patches* patches, bool grounded,
               std::vector<LitTriangleMesh::Vertex>* vertices, std::vector<GLuint>* indices,
               std::vector<uint8_t>* materials) {
  const Wall w{{e.a.x, 0, e.a.y}, {e.dir.x, 0, e.dir.y}, {e.dir.y, 0, -e.dir.x}, e.length,
               *vertices, *indices, *materials, patches, grounded};
  const bool front = edge == b.frontageEdge;
  const bool rear = edge == b.courtyardEdge;
  uint32_t seed = b.exteriorSeed ^ static_cast<uint32_t>(edge);
  for (const auto* o : openings) {
    seed = 1664525u * seed + 1013904223u;
    if (o->kind == Opening::Kind::Window) Window(w, b, *o, front, seed >> 16);
    else if (o->floor == 0) Entrance(w, b, *o, front);
  }
  Courses(w, b, TopOf(scene, b), front, rear, openings, corner);
}

using EdgeOpenings = std::map<int, std::vector<const Opening*>>;

void EdgesOf(const tactics::Scene& scene, const Building& b, const EdgeOpenings& walls,
             std::map<int, Edge>* edges) {
  for (const auto& [edge, openings] : walls) {
    Edge e;
    if (EdgeOf(scene, b, edge, openings, &e)) (*edges)[edge] = e;
  }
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
    if (b.kind == Kind::House && !obstacle.profile.empty() &&
        obstacle.kind == tactics::ObstacleKind::Generic && obstacle.bounds.min.y > b.baseY + 2.0f) {
      constexpr Finish tiles[] = {Finish::Slate, Finish::Clay, Finish::Zinc};
      (*materials)[j] = static_cast<uint8_t>(v.normal.y > 0.01f
          ? tiles[b.style % 3] : finish);
      continue;
    }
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
    EdgeOpenings walls;
    std::vector<const tactics::MassingDetail*> fixtures;
    std::vector<const tactics::Obstacle*> pieces;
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
  // Whatever of each building still stands. The trim is drawn only on it.
  for (const auto& o : scene.obstacles) {
    if (!o.dead && o.kind != tactics::ObstacleKind::Rubble && o.building >= 0 && o.building < count)
      exteriors[o.building].pieces.push_back(&o);
  }
  for (int i = 0; i < count; ++i) {
    const auto& b = scene.buildings[i];
    if (b.dead || b.simplified || b.frontageEdge < 0 || b.obstacle < 0 ||
        b.obstacle >= static_cast<int>(scene.obstacles.size())) continue;
    const auto& base = scene.obstacles[b.obstacle];
    auto& exterior = exteriors[i];
    if (!b.enterable) {
      for (int k : {b.obstacle, b.upperObstacle}) {
        if (k < 0 || k >= static_cast<int>(scene.obstacles.size())) continue;
        const auto* o = &scene.obstacles[k];
        if (!o->dead && o->building != i) exterior.pieces.push_back(o);
      }
    }
    std::map<int, Edge> edges;
    EdgesOf(scene, b, exterior.walls, &edges);
    const float top = TopOf(scene, b);
    for (const auto& [edge, e] : edges) {
      const auto& openings = exterior.walls[edge];
      Patches patches;
      for (const auto* o : exterior.pieces) {
        if (b.enterable && o->kind != tactics::ObstacleKind::Wall) continue;
        FacesOn(*o, e, b.enterable, &patches.faces);
      }
      // A wall that stands whole needs nothing cut: its faces and live
      // openings tile it.
      const Poly whole = {{0, b.baseY}, {e.length, b.baseY}, {e.length, top}, {0, top}};
      float standing = 0;
      for (const Poly& f : patches.faces) {
        bool inside = true;
        for (const auto& v : f) {
          inside = inside && v.x > -kOnLine && v.x < e.length + kOnLine && v.y > b.baseY - kOnLine &&
                   v.y < top + kOnLine;
        }
        standing += std::abs(SignedArea(
            inside ? f : ClipConvex(f, whole, [](const glm::vec2& q) { return q; })));
      }
      patches.Seal();
      // A live window or door carries what stands in it (mullions, glass)
      // or in front of it (balcony rails) where the wall has a hole.
      // Not once the wall round it is gone, though its record outlives it.
      const size_t walls = patches.faces.size();
      std::vector<Poly> holes;
      for (const auto* o : openings) {
        if (o->dead) continue;
        const glm::vec2 c(0.5f * (o->u0 + o->u1), 0.5f * (o->y0 + o->y1));
        bool covered = false, framed = false;
        for (size_t k = 0; k < walls && !covered; ++k) {
          const glm::vec4 bb = patches.bounds[k];
          if (bb.x > o->u1 + 0.05f || bb.z < o->u0 - 0.05f || bb.y > o->y1 + 0.05f ||
              bb.w < o->y0 - 0.05f) {
            continue;
          }
          framed = true;
          covered = tactics::PointInConvexPolygon(c, patches.faces[k]);
        }
        if (!framed || covered) continue;
        // A loading bay's hole runs on above its door to the wall's head.
        float head = o->y1;
        for (size_t k = 0; k < walls; ++k) {
          const glm::vec4 bb = patches.bounds[k];
          if (bb.x < o->u1 - 0.01f && bb.z > o->u0 + 0.01f && bb.y > o->y1 - 0.01f &&
              (head == o->y1 || bb.y < head)) {
            head = bb.y;
          }
        }
        if (head - o->y1 > 3.0f) head = o->y1;
        holes.push_back({{o->u0, o->y0}, {o->u1, o->y0}, {o->u1, head}, {o->u0, head}});
        standing += (o->u1 - o->u0) * (head - o->y0);
      }
      const bool intact = standing >= 0.999f * e.length * (top - b.baseY);
      if (!intact) {
        Extend(&patches, e.length, b.baseY, top);
        patches.faces.insert(patches.faces.end(), holes.begin(), holes.end());
        patches.Seal();
      }
      if (!patches.faces.empty())
        DressWall(scene, b, edge, e, openings, CornerOf(b, edges, edge), intact ? nullptr : &patches,
                  true, vertices, indices, materials);
      if (edge != b.frontageEdge || base.dead || b.kind == Kind::House) continue;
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
      const Wall w{{e.a.x, 0, e.a.y}, {e.dir.x, 0, e.dir.y}, {e.dir.y, 0, -e.dir.x}, e.length,
                   *vertices, *indices, *materials};
      if (clear) Roof(w, b, roof, exterior.fixtures);
    }
    groups->resize(indices->size() / 3, count + i);
  }
}

void AppendChunkWallMaterials(const tactics::Scene& scene, const tactics::Obstacle& piece,
                              const std::vector<LitTriangleMesh::Vertex>& vertices,
                              std::vector<uint8_t>* materials) {
  const size_t first = materials->size();
  materials->resize(vertices.size(), 0);
  if (piece.rubble.outline.size() >= 3) return;
  const Building* b = nullptr;
  if (piece.building >= 0 && piece.building < static_cast<int>(scene.buildings.size())) {
    b = &scene.buildings[piece.building];
  } else {
    const std::vector<glm::vec2> fp = tactics::ObstacleFootprint(piece);
    if (fp.size() < 3) return;
    glm::vec2 c(0);
    for (const auto& p : fp) c += p / static_cast<float>(fp.size());
    for (const Building& candidate : scene.buildings) {
      if (candidate.footprint.size() >= 3 && tactics::PointInConvexPolygon(c, candidate.footprint)) {
        b = &candidate;
        break;
      }
    }
  }
  if (!b) return;
  const Finish finish = WallFinish(*b);
  if (finish == Finish::Plain) return;
  // The outlines the static walls take their finish from (AppendWallMaterials):
  // the building's, and a stepped-back top floor's.
  std::vector<const std::vector<glm::vec2>*> outlines{&b->footprint};
  if (b->upperObstacle >= 0 && b->upperObstacle < static_cast<int>(scene.obstacles.size()))
    outlines.push_back(&scene.obstacles[b->upperObstacle].footprint);
  for (const auto* outline : outlines) {
    const auto& fp = *outline;
    if (fp.size() < 3) continue;
    glm::vec2 c(0);
    for (const auto& p : fp) c += p / static_cast<float>(fp.size());
    for (size_t k = 0; k < fp.size(); ++k) {
      const glm::vec2 a = fp[k], d = fp[(k + 1) % fp.size()] - a;
      const float length = glm::length(d);
      if (length < 1e-4f) continue;
      const glm::vec2 dir = d / length;
      glm::vec2 out(dir.y, -dir.x);
      if (glm::dot(c - a, out) > 0.0f) out = -out;
      for (size_t j = first; j < vertices.size(); ++j) {
        const auto& v = vertices[j];
        if (std::abs(v.normal.y) > 0.01f) continue;
        const glm::vec2 n(v.normal.x, v.normal.z), p = glm::vec2(v.pos.x, v.pos.z) - a;
        const float u = glm::dot(p, dir);
        if (glm::dot(n, out) > 0.999f && std::abs(glm::dot(p, out)) < kOnLine &&
            u > -kOnLine && u < length + kOnLine) {
          (*materials)[j] = static_cast<uint8_t>(finish);
        }
      }
    }
  }
}

bool AppendChunkExterior(const tactics::Scene& scene, const tactics::Obstacle& piece,
                         std::vector<LitTriangleMesh::Vertex>* vertices,
                         std::vector<GLuint>* indices, std::vector<uint8_t>* materials) {
  // A body thrown again lies anywhere; only a fresh cell is still in its wall.
  if (piece.rubble.outline.size() >= 3) return false;
  const std::vector<glm::vec2> fp = tactics::ObstacleFootprint(piece);
  if (fp.size() < 3) return false;
  glm::vec2 c(0);
  for (const auto& p : fp) c += p / static_cast<float>(fp.size());
  const bool upright = piece.profile.size() >= 3 && fp.size() == 4 &&
                       glm::distance(fp[0], fp[3]) >= kMinWallChunk;
  const size_t before = indices->size();
  for (size_t i = 0; i < scene.buildings.size(); ++i) {
    const Building& b = scene.buildings[i];
    if (b.simplified || b.frontageEdge < 0 || b.footprint.size() < 3) continue;
    if ((b.enterable && !upright) || !tactics::PointInConvexPolygon(c, b.footprint)) continue;
    EdgeOpenings walls;
    for (const auto& o : scene.facadeOpenings) {
      if (o.building == static_cast<int>(i) && o.kind != Opening::Kind::Breach)
        walls[o.wallEdge].push_back(&o);
    }
    std::map<int, Edge> edges;
    EdgesOf(scene, b, walls, &edges);
    for (const auto& [edge, e] : edges) {
      Patches patches;
      FacesOn(piece, e, b.enterable, &patches.faces);
      if (patches.faces.empty()) continue;
      Extend(&patches, e.length, b.baseY, TopOf(scene, b));
      patches.Seal();
      DressWall(scene, b, edge, e, walls[edge], CornerOf(b, edges, edge), &patches, false,
                vertices, indices, materials);
    }
    break;
  }
  return indices->size() > before;
}

}  // namespace gfx
