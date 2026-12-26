#include "game/MapGenerator.h"
#include "game/Weapon.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include <glm/gtc/constants.hpp>

namespace tactics {
namespace {

using glm::vec2;
using glm::vec3;
using Paint = Beam::Paint;
using Polygon = std::vector<vec2>;

constexpr float kLanding = 1, kCellar = 6, kMain = 11, kDrill = 16, kHelipad = 23;
constexpr float kSlab = 0.45f;

Polygon Rect(float x0, float z0, float x1, float z1) {
  return {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};
}

vec3 At(vec2 p, float y) { return {p.x, y, p.y}; }

Polygon Strip(vec2 a, vec2 b, float width) {
  const vec2 n = glm::normalize(vec2(a.y - b.y, b.x - a.x)) * (width * 0.5f);
  return {a - n, b - n, b + n, a + n};
}

vec2 Radial(int i, int count) {
  const float angle = glm::two_pi<float>() * i / count;
  return {std::cos(angle), std::sin(angle)};
}

// Only trim uses beams. The walls, working decks, machinery and cover below
// them are ordinary Scene geometry, shared by visibility, nav and destruction.
struct Platform {
  Scene scene;
  uint32_t rng;

  int Draw(int n) {
    rng = rng * 1664525u + 1013904223u;
    return static_cast<int>((rng >> 8) % n);
  }

  int Solid(Polygon outline, float bottom, float top, int building = -1) {
    Obstacle o;
    o.bounds = {At(outline.front(), bottom), At(outline.front(), top)};
    for (vec2 v : outline) {
      o.bounds.min = glm::min(o.bounds.min, At(v, bottom));
      o.bounds.max = glm::max(o.bounds.max, At(v, top));
    }
    o.footprint = std::move(outline);
    o.building = building;
    scene.obstacles.push_back(std::move(o));
    return static_cast<int>(scene.obstacles.size()) - 1;
  }

  int Box(vec2 center, vec2 size, float y, float height, int building = -1) {
    const vec2 a = center - 0.5f * size, b = center + 0.5f * size;
    return Solid(Rect(a.x, a.y, b.x, b.y), y, y + height, building);
  }

  // A partition or piece of furniture inside module `building`.
  int Fit(vec2 center, vec2 size, float y, float height, int building) {
    const int id = Box(center, size, y, height, building);
    scene.obstacles[id].kind = ObstacleKind::Interior;
    return id;
  }

  int Cylinder(vec2 center, float radius, float y, float h) {
    Polygon outline;
    for (int i = 0; i < 12; ++i) outline.push_back(center + radius * Radial(i, 12));
    return Solid(std::move(outline), y, y + h);
  }

  void Bar(vec3 a, vec3 b, float width, Paint paint, int obstacle = -1,
           int surface = -1, float depth = 0) {
    scene.beams.push_back({a, b, width, depth > 0 ? depth : width, paint, obstacle, surface});
  }

  void Stripe(vec2 a, vec2 b, float y, float width, Paint paint, int deck) {
    Bar(At(a, y + 0.02f), At(b, y + 0.02f), width, paint, -1, deck, 0.02f);
  }

  int Deck(const Polygon& outline, float y, int building = -1) {
    WalkSurface s;
    for (vec2 p : outline) s.vertices.push_back(At(p, y));
    s.furnished = true;
    s.building = building;
    scene.walkSurfaces.push_back(std::move(s));
    return static_cast<int>(scene.walkSurfaces.size()) - 1;
  }

  void Link(int a, int b) {
    scene.walkSurfaces[a].neighbors.push_back(b);
    scene.walkSurfaces[b].neighbors.push_back(a);
  }

  // Endpoints are the centres of the two landings' open edges.
  void Flight(int from, int to, vec2 foot, vec2 head, int building = -1) {
    const float lo = scene.walkSurfaces[from].vertices.front().y;
    const float hi = scene.walkSurfaces[to].vertices.front().y;
    const Polygon p = Strip(foot, head, 2.4f);
    const int stair = Deck(p, lo, building);
    WalkSurface& s = scene.walkSurfaces[stair];
    s.furnished = false;
    s.stair = true;
    s.vertices[1].y = s.vertices[2].y = hi;
    Link(from, stair);
    Link(stair, to);
    for (int i : {0, 3}) {
      const vec3 start = s.vertices[i], end = s.vertices[i == 0 ? 1 : 2];
      const vec3 up(0, 1, 0);
      Bar(start + up, end + up, 0.1f, Paint::Yellow, -1, stair);
      for (int j = 0; j <= 4; ++j) {
        const vec3 v = glm::mix(start, end, j / 4.0f);
        Bar(v, v + up, 0.075f, Paint::Steel, -1, stair);
      }
    }
    if (building >= 0) scene.buildings[building].stairSurfaces.push_back(stair);
  }

  void Rail(vec2 a, vec2 b, float y) {
    const int id = Solid(Strip(a, b, 0.16f), y, y + 0.82f);
    scene.obstacles[id].leanable = true;
    Bar(At(a, y + 1), At(b, y + 1), 0.12f, Paint::Yellow, id);
    const int n = static_cast<int>(std::ceil(glm::distance(a, b) / 2.5f));
    for (int i = 0; i <= n; ++i) {
      const vec2 v = glm::mix(a, b, static_cast<float>(i) / n);
      Bar(At(v, y), At(v, y + 1), 0.21f, Paint::Steel, id, -1, 0.12f);
    }
  }

  // Window and door records are measured on the roof outline, as for
  // enterable city parcels. Leave a real gap between the sill and header.
  void Facade(int id, int floor, int edge, int bays, std::vector<int> doors = {}) {
    const Building& b = scene.buildings[id];
    const auto& outline = scene.obstacles[b.obstacle].footprint;
    const vec2 a = outline[edge], end = outline[(edge + 1) % 4];
    const vec2 d = glm::normalize(end - a), inward(-d.y, d.x);
    const float bay = glm::length(end - a) / bays;
    const float y = b.floors[floor].y0, ceiling = b.floors[floor].y1 - kSlab;
    const auto wall = [&](float u, float v, float bottom, float top) {
      const vec2 l = a + u * d, r = a + v * d, t = 0.24f * inward;
      const int i = Solid({l, r, r + t, l + t}, bottom, top, id);
      scene.obstacles[i].kind = ObstacleKind::Wall;
      return i;
    };
    float cursor = 0;
    for (int i = 0; i < bays; ++i) {
      const bool door = std::find(doors.begin(), doors.end(), i) != doors.end();
      const float center = (i + 0.5f) * bay;
      const float half = door ? b.doorWidth * 0.5f : 0.85f + 0.1f * Draw(4);
      const float u = center - half, v = center + half;
      const float sill = y + (door ? 0 : 0.94f), head = y + b.doorHeight;
      wall(cursor, u, y, ceiling);
      if (!door) scene.obstacles[wall(u, v, y, sill)].leanable = true;
      const int header = wall(u, v, head, ceiling);
      // Painted steel reveals and doorway hazard caps.
      const Paint paint = door ? Paint::Yellow : Paint::White;
      const vec2 l = a + u * d + 0.12f * inward, r = a + v * d + 0.12f * inward;
      Bar(At(l, head), At(r, head), 0.32f, paint, header, -1, 0.12f);
      for (vec2 p : {l, r}) {
        Bar(At(p, sill), At(p, head), 0.11f, paint, header);
      }
      scene.facadeOpenings.push_back({door ? FacadeOpening::Kind::Door : FacadeOpening::Kind::Window,
                                       id, b.obstacle, edge, u, v, sill, head, floor});
      cursor = v;
    }
    wall(cursor, bay * bays, y, ceiling);
    Bar(At(a, ceiling + 0.17f), At(end, ceiling + 0.17f), 0.15f,
        floor == 0 ? Paint::Orange : Paint::Teal, b.obstacle, -1, 0.28f);
  }

  int Module(const Polygon& plan, int floors, float height, BuildingKind kind) {
    const int id = static_cast<int>(scene.buildings.size());
    scene.buildings.emplace_back();
    Building& b = scene.buildings.back();
    b.kind = kind;
    b.baseY = kMain;
    b.groundFloorHeight = b.floorHeight = height;
    b.floorCount = floors;
    b.doorWidth = 2.2f;
    b.doorHeight = 2.55f;
    b.enterable = true;
    for (int i = 0; i < floors; ++i) {
      const float top = kMain + (i + 1) * height;
      b.floors.push_back({top - height, top});
      // Like urban, the ceiling is a destructible prism. The walking
      // surface immediately above is linked to an external stair landing.
      b.obstacle = Solid(plan, top - kSlab, top - 0.02f, id);
      b.floorSurfaces.push_back(Deck(plan, top, id));
    }
    return id;
  }

  void Quarters(int main) {
    const int id = Module(Rect(-27, -18, -7, -4), 3, 4, BuildingKind::Residential);
    const auto& floors = scene.buildings[id].floorSurfaces;
    // Continuous corner posts carry the upper modules and stair landings.
    for (float x : {-26.8f, -7.2f}) {
      for (float z : {-17.8f, -4.2f}) Box({x, z}, {0.5f, 0.5f}, kMain, 12, id);
    }
    // Stair piers run along the landings' railed outer edges, clear of the
    // route, and are deep enough to bear a span (kMinBearingArea).
    Box({-26, -1.2f}, {1.9f, 0.4f}, kMain, 8, id);
    Box({-12, -1.2f}, {1.9f, 0.4f}, kMain, 12, id);
    for (int f = 0; f < 3; ++f) {
      Facade(id, f, 0, 5, f == 0 ? std::vector<int>{2} : std::vector<int>{});
      Facade(id, f, 1, 3, f == 0 ? std::vector<int>{1} : std::vector<int>{});
      Facade(id, f, 2, 5, {1, 4});
      Facade(id, f, 3, 3, f == 0 ? std::vector<int>{1} : std::vector<int>{});
    }
    // The mess, bunks and control consoles leave a cross-passage clear.
    for (float x : {-23.f, -11.f}) {
      for (float z : {-14.7f, -7.8f}) {
        Fit({x, z}, {3, 1.2f}, kMain, 0.86f, id);
        for (float dz : {-1.2f, 1.2f}) Fit({x, z + dz}, {3, 0.45f}, kMain, 0.5f, id);
      }
    }
    for (int i = 0; i < 4; ++i) {
      const float x = -27 + 5 * i;
      if (i) Fit({x, -14.5f}, {0.18f, 7}, 15, 3.55f, id);
      const bool left = Draw(2) == 0;
      Fit({x + (left ? 1.5f : 3.5f), -11}, {3, 0.2f}, 15, 3.55f, id);
      const float bed = x + (left ? 1 : 4);
      const int berth = Fit({bed, -15.4f}, {1.3f, 3.2f}, 15, 1.1f, id);
      for (float y : {15.5f, 16.2f}) {
        Bar({bed, y, -17}, {bed, y, -13.8f}, 1.4f, Paint::Teal, berth, -1, 0.23f);
        Bar({bed, y + 0.2f, -17}, {bed, y + 0.2f, -16.3f}, 1.1f, Paint::White, berth, -1, 0.2f);
      }
      const int locker = Fit({x + (left ? 4 : 1), -16.6f}, {1, 1}, 15, 2.2f, id);
      for (int j = 0; j < 4; ++j) {
        const float l = scene.obstacles[locker].bounds.min.x;
        Bar({l + 0.16f, 16.6f + 0.09f * j, -16.1f}, {l + 0.84f, 16.6f + 0.09f * j, -16.1f},
            0.08f, Paint::Steel, locker, -1, 0.05f);
      }
      const float jamb = x + (left ? 3 : 2);
      Bar({jamb, 15, -11}, {jamb, 18.5f, -11}, 0.24f, Paint::Teal, -1, floors[0]);
      const int console = Fit({x + 2.5f, -15.5f}, {3.6f, 1.2f}, 19, 1.1f, id);
      Bar({x + 1, 20.25f, -15.8f}, {x + 4, 20.25f, -15.8f}, 0.28f, Paint::Steel,
          console, -1, 0.65f);
      for (int j = 0; j < 3; ++j) {
        const float u = x + 1 + j;
        Bar({u, 20.25f, -15.64f}, {u + 0.9f, 20.25f, -15.64f}, 0.055f, Paint::Teal,
            console, -1, 0.47f);
        Bar({u, 20.11f, -15.3f}, {u + 0.6f, 20.11f, -15.3f}, 0.22f, Paint::White,
            console, -1, 0.06f);
      }
    }
    Fit({-17, -8}, {6, 2}, 19, 1, id);
    // Continuous gangway stripes connect the two stair doors.
    for (int i : {0, 1}) {
      for (float z : {-10.4f, -5.7f}) {
        Stripe({-26, z}, {-8, z}, 15 + i * 4, 0.12f, Paint::Yellow, floors[i]);
      }
      for (float x : {-24.f, -19.f, -14.f, -9.f}) {
        Bar({x, 18.45f + 4 * i, -10}, {x, 18.45f + 4 * i, -6}, 0.42f,
            Paint::White, -1, floors[i + 1], 0.12f);
      }
    }
    // The return between flights runs through the module, door to door.
    int foot = main;
    for (int i = 0; i < 3; ++i) {
      const float y = 15 + i * 4;
      const int head = Deck(Rect(-15, -4, -11, -1), y, id);
      Link(head, floors[i]);
      Flight(foot, head, {-22, -2.5f}, {-15, -2.5f}, id);
      Rail({-15, -1}, {-11, -1}, y);
      Rail({-11, -1}, {-11, -4}, y);
      if (i == 2) break;
      foot = Deck(Rect(-27, -4, -22, -1), y, id);
      Link(foot, floors[i]);
      Rail({-27, -1}, {-22, -1}, y);
      Rail({-27, -4}, {-27, -1}, y);
    }
    const int pad = floors.back();
    const vec2 c(-17, -11);
    Stripe({-26.8f, -11}, {-7.2f, -11}, kHelipad, 13.6f, Paint::Teal, pad);
    for (int i = 0; i < 40; ++i) {
      Stripe(c + Radial(i, 40) * 5.8f, c + Radial(i + 1, 40) * 5.8f,
             kHelipad + 0.025f, 0.36f, Paint::Yellow, pad);
    }
    for (float x : {-19.f, -15.f}) {
      Stripe({x, -14.5f}, {x, -7.5f}, kHelipad + 0.025f, 1, Paint::White, pad);
    }
    Stripe({-18.5f, -11}, {-15.5f, -11}, kHelipad + 0.025f, 1, Paint::White, pad);
    for (float x : {-26.5f, -7.5f}) {
      for (float z : {-17.5f, -4.5f}) {
        Bar({x, 23, z}, {x, 23.6f, z}, 0.3f, Paint::Orange, -1, pad);
      }
    }
  }

  void Derrick(int main) {
    const int drill = Deck(Rect(5, -16, 23, 1), kDrill);
    Flight(main, drill, {9, 7}, {9, 1});
    Rail({5, -16}, {5, 1}, kDrill);
    Rail({5, -16}, {23, -16}, kDrill);
    Rail({23, -16}, {23, 1}, kDrill);
    Rail({10.6f, 1}, {19.4f, 1}, kDrill);
    const vec2 center(14, -8);
    Cylinder(center, 1.65f, kDrill, 1.1f);
    Bar({14, 17, -8}, {14, 44, -8}, 0.55f, Paint::Steel, -1, drill);
    const Polygon corners = Rect(-1, -1, 1, 1);
    for (int i = 0; i < 4; ++i) {
      const vec2 p = corners[i], q = corners[(i + 1) % 4];
      Box(center + 4.5f * p, {1.4f, 1.4f}, kMain, 6);
      // A tapering truss with alternating red and white bays.
      for (int j = 0; j < 7; ++j) {
        const float y = kDrill + 4 * j, r = 4.5f - 0.45f * j;
        const Paint paint = j % 2 ? Paint::White : Paint::Orange;
        const vec3 a = At(center + r * p, y), b = At(center + r * q, y);
        const vec3 c = At(center + (r - 0.45f) * p, y + 4);
        const vec3 d = At(center + (r - 0.45f) * q, y + 4);
        Bar(a, c, 0.42f, paint, -1, drill);
        Bar(c, d, 0.24f, paint, -1, drill);
        Bar(a, d, 0.15f, paint, -1, drill);
        Bar(b, c, 0.15f, paint, -1, drill);
      }
    }
    Bar({12, 44, -8}, {16, 44, -8}, 4, Paint::Yellow, -1, drill, 1);
    for (int i = 0; i < 6; ++i) Cylinder({6.5f, -13.f + i}, 0.35f, kDrill, 5 + Draw(5));

    const int shop = Module(Rect(3, 10, 23, 19), 1, 5, BuildingKind::Commercial);
    Facade(shop, 0, 0, 5, {2});
    Facade(shop, 0, 1, 2, {0});
    Facade(shop, 0, 2, 5, {2});
    Facade(shop, 0, 3, 2, {1});
    for (float x : {7.f, 19.f}) {
      Fit({x, 15}, {4, 2}, kMain, 1.4f, shop);
      Fit({x, 17.8f}, {5, 1}, kMain, 2.4f, shop);
    }
    const int roof = scene.buildings[shop].floorSurfaces.front();
    Flight(main, roof, {18, 4}, {18, 10});
    const int bridge = Deck(Rect(20, 1, 22.6f, 10), kDrill);
    Link(drill, bridge);
    Link(bridge, roof);
    for (float x : {20.f, 22.6f}) Rail({x, 1.3f}, {x, 9.7f}, kDrill);
    for (float x : {6.f, 11.f, 16.f}) {
      const int vent = Box({x, 16}, {3, 2}, kDrill, 1.4f);
      for (int i = 0; i < 8; ++i) {
        const float u = x - 1.05f + i * 0.3f;
        Bar({u, 17.4f, 15.3f}, {u, 17.4f, 16.7f}, 0.15f, Paint::Steel, vent);
      }
    }
  }

  void Tank(vec2 p, float y, float radius, float h) {
    const int tank = Cylinder(p, radius, y, h);
    for (float band : {0.25f, h - 0.45f}) {
      for (int j = 0; j < 12; ++j) {
        Bar(At(p + radius * Radial(j, 12), y + band),
            At(p + radius * Radial(j + 1, 12), y + band), 0.13f, Paint::Orange, tank, -1, 0.26f);
      }
    }
    Bar(At(p, y + h), At(p, y + h + 0.32f), radius * 0.65f, Paint::Steel, tank);
  }

  void Container(vec2 p, float y) {
    const int id = Box(p, {6, 2.6f}, y, 2.6f);
    const Paint color = Draw(2) ? Paint::Orange : Paint::Teal;
    for (int i = 0; i <= 12; ++i) {
      const float x = p.x - 3 + 0.5f * i;
      Bar({x, y + 2.6f, p.y - 1.3f}, {x, y + 2.6f, p.y + 1.3f}, 0.13f, color, id);
      for (float z : {p.y - 1.3f, p.y + 1.3f}) {
        Bar({x, y, z}, {x, y + 2.6f, z}, 0.13f, color, id);
      }
    }
  }

  void Crane(vec2 p, float sign) {
    const int id = Cylinder(p, 1.8f, kMain, 8);
    const vec3 pivot = At(p, 20), end = pivot + vec3(12 * sign, 9, -10);
    const vec3 up(0, 1.5f, 0), side(0.65f, 0, sign * 0.78f);
    Bar(pivot - vec3(2, 0, 0), pivot + vec3(2, 0, 0), 3.8f, Paint::Yellow, id, -1, 2);
    Bar(pivot, pivot + 4.f * up, 0.35f, Paint::Yellow, id);
    Bar(pivot + 4.f * up, end + up, 0.09f, Paint::Steel, id);
    Bar(pivot + up, end + up, 0.24f, Paint::Yellow, id);
    for (float s : {-1.f, 1.f}) {
      Bar(pivot + side * s, end + side * s, 0.28f, Paint::Yellow, id);
      for (int i = 0; i < 10; ++i) {
        const vec3 a = glm::mix(pivot, end, i / 10.f);
        const vec3 b = glm::mix(pivot, end, (i + 1) / 10.f);
        Bar(a + side * s, b + up, 0.16f, Paint::Yellow, id);
        Bar(a + side * s, a + up, 0.13f, Paint::Yellow, id);
      }
    }
    Bar(end, end - 6.f * up, 0.1f, Paint::Steel, id);
    Bar(end - 6.f * up, end - 7.f * up, 0.65f, Paint::Orange, id);
  }

  void Process(int main) {
    for (int i = 0; i < 4; ++i) Tank({-24.f + 5 * i, 15}, kMain, 2, 4 + Draw(4));
    for (float x : {-26.f, -17.f, -8.f}) {
      const int id = Box({x, 11}, {0.55f, 2}, kMain, 3.5f);
      Bar({x, 14.5f, 9.5f}, {x, 14.5f, 12.5f}, 0.36f, Paint::Steel, id);
    }
    for (int i = 0; i < 4; ++i) {
      const float z = 10 + i * 0.65f;
      const Paint color = i % 2 ? Paint::Yellow : Paint::Teal;
      Bar({-27, 14.9f, z}, {-7, 14.9f, z}, 0.48f, color, -1, main);
    }
    // Preserve the deployment strips and the open central flag lane.
    for (float sign : {-1.f, 1.f}) {
      for (float z : {-8.f, 2.f, 9.f}) {
        const float x = sign * (28.5f + 0.5f * Draw(4));
        // Keep the random draws in the same order on native and web builds.
        const float height = Draw(2) ? 2.4f : 1.15f;
        Box({x, z + Draw(3) - 1}, {1.5f, 4}, kMain, height);
      }
      Container({sign * (12 + Draw(2)), sign < 0 ? 3.f : -8.f}, kMain);
      Box({sign * 4, -1}, {1.5f, 4}, kMain, 1.2f);
      Crane({sign * 32, -17}, sign);
      // Davits and enclosed orange lifeboats along the south edge.
      for (float x : {sign * 13, sign * 23}) {
        const int id = Box({x, 21}, {6, 1}, kMain, 1);
        for (float d : {-2.4f, 2.4f}) {
          Bar({x + d, 11, 21}, {x + d, 14, 24}, 0.26f, Paint::Steel, id);
          Bar({x + d, 14, 24}, {x + d, 11, 24}, 0.09f, Paint::Steel, id);
        }
        Bar({x - 3, 11, 24}, {x + 3, 11, 24}, 2, Paint::Orange, id, -1, 1.5f);
        Bar({x - 2, 12, 24}, {x + 2, 12, 24}, 1.5f, Paint::White, id, -1, 0.7f);
        for (float d : {-3.f, 3.f}) {
          Bar({x + d, 11, 24}, {x + 1.3f * d, 11.35f, 24}, 1.6f, Paint::Orange, id);
        }
      }
    }
    for (int i = -5; i <= 5; ++i) {
      Stripe({-2, i * 4.f - 1}, {-2, i * 4.f + 1}, kMain, 0.18f, Paint::Yellow, main);
      Stripe({2, i * 4.f - 1}, {2, i * 4.f + 1}, kMain, 0.18f, Paint::Yellow, main);
    }
    // Flare boom cantilevered out past the north rail.
    const int burner = Box({0, -20}, {2, 2}, kMain, 3);
    for (float x : {-1.f, 1.f}) {
      Bar({x, 13, -20}, {x, 21, -41}, 0.28f, Paint::Steel, burner);
      for (int i = 0; i < 7; ++i) {
        const float z = -20 - 3 * i, y = 13 + 8 * i / 7.f;
        Bar({x, y, z}, {0, y + 2.8f, z - 3}, 0.18f, Paint::Steel, burner);
      }
    }
    Bar({0, 14.6f, -20}, {0, 22.6f, -41}, 0.55f, Paint::Orange, burner);
    Bar({0, 21, -41}, {0, 25, -41}, 0.9f, Paint::Steel, burner);
    Bar({0, 25, -41}, {0.6f, 28, -42}, 1, Paint::Orange, burner);
    Bar({0, 25, -41}, {-0.3f, 27, -41}, 0.75f, Paint::Yellow, burner);
  }

  void Jacket(int cellar) {
    for (float x : {-30.f, -10.f, 10.f, 30.f}) {
      for (float z : {-13.f, 13.f}) {
        const int leg = Cylinder({x, z}, 1.15f, -1, 12 - kSlab);
        Cylinder({x, z}, 1.55f, 0, 1.8f);
        if (x < 30) {
          for (float dx : {0.f, 20.f}) {
            Bar({x + dx, 0, z}, {x + 20 - dx, 6, z}, 0.52f, Paint::Yellow, leg);
          }
        }
        if (z < 0) {
          Bar({x, 0, z}, {x, 6, -z}, 0.55f, Paint::Steel, leg);
          Bar({x, 6, z}, {x, 0, -z}, 0.55f, Paint::Steel, leg);
        }
      }
      Bar({x, 5.2f, -16}, {x, 5.2f, 16}, 0.55f, Paint::Steel, -1, cellar);
    }
    for (float z : {-9.f, 9.f}) {
      Bar({-36, 5.2f, z}, {36, 5.2f, z}, 0.65f, Paint::Steel, -1, cellar);
      for (float x : {-21.f, 0.f, 21.f}) {
        Tank({x, z}, kCellar, 1.65f, 3.4f);
        for (float dx : {-5.f, 5.f}) {
          const int pump = Box({x + dx, z}, {4, 1.6f}, kCellar, 1.3f);
          Bar({x + dx - 2, 7.5f, z}, {x + dx + 2, 7.5f, z}, 1.2f, Paint::Teal, pump);
          Bar({x, 8.5f, z}, {x + dx, 8.5f, z}, 0.44f, Paint::Orange, pump);
          Bar({x + dx, 8.5f, z}, {x + dx, 7.5f, z}, 0.44f, Paint::Orange, pump);
          // Shutoff wheel and ribs on the motor housing.
          for (int j = 0; j < 12; ++j) {
            const auto wheel = [&](int k) {
              const vec2 v = 0.38f * Radial(k, 12);
              return vec3(x + dx + v.x, 8.5f + v.y, z + 0.36f);
            };
            Bar(wheel(j), wheel(j + 1), 0.09f, Paint::Yellow, pump);
            if (!(j % 3)) Bar({x + dx, 8.5f, z + 0.36f}, wheel(j), 0.06f, Paint::Yellow, pump);
          }
          for (int j = 1; j <= 6; ++j) {
            const float u = x + dx + j * 0.54f - 1.9f;
            Bar({u, 7.5f, z - 0.66f}, {u, 7.5f, z + 0.66f}, 0.075f, Paint::White,
                pump, -1, 1.32f);
          }
        }
      }
    }
    for (float x : {-24.f, -12.f, 0.f, 12.f, 24.f}) {
      Container({x, Draw(2) ? 2.f : -2.f}, kCellar);
    }
  }

  void Build() {
    scene.water = true;
    scene.mapHalfExtent = 39;
    // Block the entire ground layer below the waterline. No flight connects
    // to ground. Once a slab goes, the usual unsupported-figure rules apply.
    scene.obstacles.push_back(Obstacle{AABB{{-39, -0.2f, -39}, {39, 0, 39}}});
    scene.obstacles.back().navOnly = true;
    const int dock = Deck(Rect(-29, 22, 29, 26), kLanding);
    const int cellar = Deck(Rect(-36, -16, 36, 16), kCellar);
    const int main = Deck(Rect(-36, -22, 36, 22), kMain);
    for (float z : {-21.4f, 21.4f}) {
      Bar({-36, 10.1f, z}, {36, 10.1f, z}, 0.6f, Paint::Yellow, -1, main, 1);
    }
    for (float x : {-35.f, 35.f}) Stripe({x, -20}, {x, 21}, kMain, 0.16f, Paint::Yellow, main);
    for (int i = -14; i <= 14; ++i) {
      Stripe({2.f * i, 25}, {2.f * i + 0.8f, 25.9f}, kLanding, 0.52f, Paint::Yellow, dock);
    }
    Rail({-36, -22}, {36, -22}, kMain);
    Rail({-30, 22}, {30, 22}, kMain);
    Rail({-36, -16}, {36, -16}, kCellar);
    Rail({-22, 16}, {22, 16}, kCellar);
    for (float s : {-1.f, 1.f}) {
      Rail({36 * s, -22}, {36 * s, 22}, kMain);
      Rail({36 * s, -16}, {36 * s, 16}, kCellar);
      Rail({26 * s, 16}, {30 * s, 16}, kCellar);
      Flight(dock, cellar, {24 * s, 22}, {24 * s, 16});
      // Walk out below the upper flight, then double back towards the
      // process deck. The outer half of each landing stays clear of treads.
      const float x = 33 * s;
      const int turn = Deck(Rect(x - 3, 16, x + 3, 31), kCellar);
      Link(turn, cellar);
      Flight(turn, main, {32 * s, 28}, {32 * s, 22});
      Rail({x - 3, 31}, {x + 3, 31}, kCellar);
      Rail({36 * s, 16}, {36 * s, 31}, kCellar);
      Rail({30 * s, 16}, {30 * s, 31}, kCellar);
      for (float u : {6.f, 16.f, 27.f}) Cylinder({u * s, 25.4f}, 0.42f, -0.3f, 2.2f);
    }
    Jacket(cellar);
    Quarters(main);
    Derrick(main);
    Process(main);
    scene.flag.position = vec3(0, kMain, 0);
    for (Team team : {Team::Blue, Team::Red}) {
      // Offset the two rows behind cover to avoid a spawn-to-spawn shot.
      for (float z : {4.f, 7.f, 10.f}) {
        Unit u;
        u.id = static_cast<int>(scene.units.size());
        u.team = team;
        u.weapon = DefaultWeaponForUnit(u.id);
        u.position = {team == Team::Blue ? -33.f : 33.f, kMain, team == Team::Blue ? -z : z};
        u.facingYaw = team == Team::Blue ? 0.f : glm::pi<float>();
        scene.units.push_back(u);
      }
    }
  }
};

}  // namespace

Scene GenerateOilRigMap(uint32_t seed) {
  Platform rig{{}, seed};
  rig.Build();
  return std::move(rig.scene);
}

}  // namespace tactics
