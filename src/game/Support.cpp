#include "game/Support.h"

#include <algorithm>
#include <cmath>

#include "game/Geometry.h"

namespace tactics {
namespace {

// Solve tuning. Contacts are geometric: two elements touch when their
// bounds and footprints come within these slacks of each other.
constexpr float kContactPad = 0.12f;   // XZ slack for touching footprints.
constexpr float kContactPadY = 0.12f;  // Vertical slack for touching bounds.
constexpr float kAnchorTol = 0.35f;    // An element this close to the ground is founded on it.
constexpr float kBelowTol = 0.1f;      // Support never flows to something below the supporter.
constexpr float kMaxWallThickness = 0.7f;  // Same cut as Destruction's UprightOf.
constexpr float kSurfaceThickness = 0.45f;  // Drawn slab under a walk surface.
constexpr float kSlabHeight = 0.7f;    // Flat plates this thin never act as columns.
// A column carries what starts no higher than this above its top (walls of
// two storeys with the ceiling slab sandwiched between them still stack).
constexpr float kStackGap = 0.6f;
constexpr float kCentreSlack = 0.05f;  // A centre this close to the hull edge is over it.
constexpr float kLevelTol = 0.15f;     // A column this short of a level still reaches it.

using Poly = std::vector<glm::vec2>;

glm::vec2 Perp(glm::vec2 v) { return {-v.y, v.x}; }

// Orientation-independent SAT: true when convex `a` and `b` come within
// `pad` of each other (overlap counts).
bool ConvexTouch(const Poly& a, const Poly& b, float pad) {
  if (a.size() < 3 || b.size() < 3) return false;
  const auto separated = [&](const Poly& edges) {
    for (size_t i = 0; i < edges.size(); ++i) {
      const glm::vec2 e = edges[(i + 1) % edges.size()] - edges[i];
      if (glm::dot(e, e) < 1e-10f) continue;
      const glm::vec2 n = Perp(glm::normalize(e));
      float loA = 1e30f, hiA = -1e30f, loB = 1e30f, hiB = -1e30f;
      for (const glm::vec2& p : a) {
        const float d = glm::dot(p, n);
        loA = std::min(loA, d);
        hiA = std::max(hiA, d);
      }
      for (const glm::vec2& p : b) {
        const float d = glm::dot(p, n);
        loB = std::min(loB, d);
        hiB = std::max(hiB, d);
      }
      if (loB > hiA + pad || loA > hiB + pad) return true;
    }
    return false;
  };
  return !separated(a) && !separated(b);
}

// One building element in the contact graph.
struct Element {
  bool isSurface = false;
  int index = -1;      // Obstacle or walk-surface index.
  AABB bounds;         // Surfaces get a synthesized kSurfaceThickness slab.
  Poly footprint;      // XZ outline.
  float volume = 0.0f;
  glm::vec3 centroid{0.0f};
  bool anchored = false;
  bool column = false;   // May carry: anything but a flat plate or a surface.
  // Stands on the ground through an unbroken stack of material under its
  // own centre (see the overhang rule in SolveSupport).
  bool carried = false;
};

// Volume of a fracture piece: its wall-plane silhouette through the wall's
// thickness (footprint edge 0 is the silhouette's u axis). 0 when `o` is not
// such a piece.
float ProfiledVolume(const Obstacle& o, const Poly& footprint) {
  if (o.profile.size() < 3 || footprint.size() != 4) return 0.0f;
  const float thickness = glm::distance(footprint[3], footprint[0]);
  if (thickness < 1e-3f || thickness > kMaxWallThickness) return 0.0f;
  return PolygonArea(o.profile) * thickness;
}

glm::vec2 MeanOf(const Poly& poly) {
  glm::vec2 mean(0.0f);
  for (const glm::vec2& p : poly) mean += p;
  return mean / static_cast<float>(std::max<size_t>(poly.size(), 1));
}

float SegmentDistance(glm::vec2 p, glm::vec2 a, glm::vec2 b, glm::vec2* closest = nullptr) {
  const glm::vec2 ab = b - a;
  const float len2 = glm::dot(ab, ab);
  const float t = len2 > 1e-9f ? std::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
  const glm::vec2 q = a + ab * t;
  if (closest) *closest = q;
  return glm::distance(p, q);
}

// Distance from `p` to the convex `hull` (a polygon, or the segment / point
// it degenerates to when the columns stand in one line); 0 inside. `edge`
// receives the nearest hull edge. Infinite for an empty hull.
float HullDistance(glm::vec2 p, const Poly& hull, glm::vec2* edgeA = nullptr,
                   glm::vec2* edgeB = nullptr) {
  if (hull.empty()) return 1e30f;
  float best = 1e30f;
  for (size_t i = 0; i < hull.size(); ++i) {
    const glm::vec2 a = hull[i], b = hull[(i + 1) % hull.size()];
    const float d = SegmentDistance(p, a, b);
    if (d < best) {
      best = d;
      if (edgeA) *edgeA = a;
      if (edgeB) *edgeB = b;
    }
  }
  if (hull.size() >= 3 && PolygonArea(hull) > 1e-4f && PointInConvexPolygon(p, hull)) return 0.0f;
  return best;
}

// Convex `poly` clipped to the axis-aligned rect (x0,z0)-(x1,z1); winding
// preserved. Fewer than three vertices mean the rect misses it.
Poly ClipConvexToRect(Poly poly, float x0, float z0, float x1, float z1) {
  const auto clip = [](const Poly& in, auto inside) {
    Poly out;
    for (size_t i = 0; i < in.size(); ++i) {
      const glm::vec2 a = in[i], b = in[(i + 1) % in.size()];
      const float da = inside(a), db = inside(b);
      if (da >= 0.0f) out.push_back(a);
      if ((da < 0.0f) != (db < 0.0f)) out.push_back(a + (b - a) * (da / (da - db)));
    }
    return out;
  };
  poly = clip(poly, [&](glm::vec2 p) { return p.x - x0; });
  poly = clip(poly, [&](glm::vec2 p) { return x1 - p.x; });
  poly = clip(poly, [&](glm::vec2 p) { return p.y - z0; });
  poly = clip(poly, [&](glm::vec2 p) { return z1 - p.y; });
  return poly;
}

// Massing supporter rule, shared by the ride solve and MassingHasFooting: a
// supporter's top reaches the detail's base and their outlines touch.
constexpr float kMassingLevelTol = 0.4f;
constexpr float kMassingTouchPad = 0.35f;

}  // namespace

std::vector<SupportCluster> SolveSupport(const Scene& scene,
                                         const std::vector<int>& buildings) {
  std::vector<SupportCluster> clusters;
  const auto wanted = [&](int b) {
    if (b < 0 || b >= static_cast<int>(scene.buildings.size())) return false;
    if (scene.buildings[b].dead) return false;
    // Solid scenery past the playable circle never comes down (issue #398).
    if (scene.buildings[b].simplified) return false;
    return buildings.empty() ||
           std::find(buildings.begin(), buildings.end(), b) != buildings.end();
  };

  for (int b = 0; b < static_cast<int>(scene.buildings.size()); ++b) {
    if (!wanted(b)) continue;
    const Building& building = scene.buildings[b];

    // --- Gather the building's elements. An element is founded when it
    // reaches the terrain under it or the building's own base level (a
    // building at the lip of a slope stands on its base, not on the terrain
    // sampled under each wall).
    const auto foundation = [&](const glm::vec3& at) {
      return std::max(scene.ground.HeightAt(at.x, at.z), building.baseY);
    };
    std::vector<Element> elems;
    for (int i = 0; i < static_cast<int>(scene.obstacles.size()); ++i) {
      const Obstacle& o = scene.obstacles[i];
      const bool owned = o.building == b || building.obstacle == i || building.upperObstacle == i;
      if (!owned || o.dead || o.navOnly || o.kind == ObstacleKind::Rubble ||
          IsStreetFixture(o.kind)) {
        continue;
      }
      Element e;
      e.index = i;
      e.bounds = o.bounds;
      e.footprint = ObstacleFootprint(o);
      if (e.footprint.size() < 3) continue;
      const float height = o.bounds.max.y - o.bounds.min.y;
      const float profiled = ProfiledVolume(o, e.footprint);
      e.volume = profiled > 0.0f ? profiled : PolygonArea(e.footprint) * std::max(height, 0.01f);
      e.centroid = o.bounds.Center();
      e.column = o.kind == ObstacleKind::Wall || height > kSlabHeight;
      e.anchored = o.bounds.min.y <= foundation(e.centroid) + kAnchorTol;
      elems.push_back(std::move(e));
    }
    const size_t obstacleCount = elems.size();
    for (int i = 0; i < static_cast<int>(scene.walkSurfaces.size()); ++i) {
      const WalkSurface& s = scene.walkSurfaces[i];
      if (s.building != b || s.dead || s.climbProxy || s.vertices.size() < 3) continue;
      Element e;
      e.isSurface = true;
      e.index = i;
      glm::vec3 lo(1e30f), hi(-1e30f);
      for (const glm::vec3& v : s.vertices) {
        e.footprint.emplace_back(v.x, v.z);
        lo = glm::min(lo, v);
        hi = glm::max(hi, v);
      }
      e.bounds.min = glm::vec3(lo.x, lo.y - kSurfaceThickness, lo.z);
      e.bounds.max = hi;
      e.volume = PolygonArea(e.footprint) * kSurfaceThickness;
      e.centroid = e.bounds.Center();
      e.anchored = s.connectsToGround || !s.groundConnections.empty() ||
                   lo.y <= foundation(e.centroid) + kAnchorTol;
      elems.push_back(std::move(e));
    }
    if (elems.empty()) continue;

    // --- Contacts. An element supports a neighbour that is not below it.
    const size_t n = elems.size();
    std::vector<std::vector<int>> touch(n);
    const auto contact = [&](const Element& p, const Element& q) {
      if (p.bounds.min.y > q.bounds.max.y + kContactPadY ||
          q.bounds.min.y > p.bounds.max.y + kContactPadY) {
        return false;
      }
      if (p.bounds.min.x > q.bounds.max.x + kContactPad ||
          q.bounds.min.x > p.bounds.max.x + kContactPad ||
          p.bounds.min.z > q.bounds.max.z + kContactPad ||
          q.bounds.min.z > p.bounds.max.z + kContactPad) {
        return false;
      }
      return ConvexTouch(p.footprint, q.footprint, kContactPad);
    };
    for (size_t i = 0; i < n; ++i) {
      for (size_t j = i + 1; j < n; ++j) {
        if (!contact(elems[i], elems[j])) continue;
        touch[i].push_back(static_cast<int>(j));
        touch[j].push_back(static_cast<int>(i));
      }
    }
    // Walk-surface neighbour links (floor seams, stair ends) are contacts
    // even where the outlines only meet at an edge.
    for (size_t i = obstacleCount; i < n; ++i) {
      for (const int other : scene.walkSurfaces[elems[i].index].neighbors) {
        for (size_t j = obstacleCount; j < n; ++j) {
          if (elems[j].index != other) continue;
          if (std::find(touch[i].begin(), touch[i].end(), static_cast<int>(j)) ==
              touch[i].end()) {
            touch[i].push_back(static_cast<int>(j));
            touch[j].push_back(static_cast<int>(i));
          }
        }
      }
    }

    // --- Columns. The whole building is one material with no special
    // members: a piece is *carried* when it stands on the ground or sits,
    // centre over footprint, on a carried piece -- an unbroken stack of
    // concrete from the ground up to it.
    for (size_t i = 0; i < n; ++i) elems[i].carried = elems[i].anchored;
    {
      std::vector<int> work;
      for (size_t i = 0; i < n; ++i) {
        if (elems[i].carried && elems[i].column) work.push_back(static_cast<int>(i));
      }
      while (!work.empty()) {
        const Element& under = elems[work.back()];
        const std::vector<int>& near = touch[work.back()];
        work.pop_back();
        const Poly fat = ExpandConvexPolygon(under.footprint, kContactPad);
        for (const int next : near) {
          Element& over = elems[next];
          if (over.carried || !over.column) continue;
          if (over.bounds.min.y < under.bounds.min.y - kBelowTol ||
              over.bounds.min.y > under.bounds.max.y + kStackGap ||
              over.bounds.max.y <= under.bounds.max.y) {
            continue;
          }
          if (fat.empty() || !PointInConvexPolygon(MeanOf(over.footprint), fat)) continue;
          over.carried = true;
          work.push_back(next);
        }
      }
    }

    // --- Bearing. Only column stacks with real footing may carry spans: a
    // contact-connected group of carried columns qualifies when its anchored
    // members stand on at least kMinBearingArea of plan area. A slimmer
    // remnant (the torn corner stub a blast leaves) keeps standing itself
    // but feeds no hull, so nothing rides on it.
    std::vector<char> bearing(n, 0);
    {
      std::vector<char> seen(n, 0);
      for (size_t i = 0; i < n; ++i) {
        if (seen[i] || !elems[i].carried || !elems[i].column) continue;
        std::vector<int> members;
        std::vector<int> stack{static_cast<int>(i)};
        seen[i] = 1;
        float area = 0.0f;
        while (!stack.empty()) {
          const int at = stack.back();
          stack.pop_back();
          members.push_back(at);
          if (elems[at].anchored) area += PolygonArea(elems[at].footprint);
          for (const int next : touch[at]) {
            if (seen[next] || !elems[next].carried || !elems[next].column) continue;
            seen[next] = 1;
            stack.push_back(next);
          }
        }
        if (area < kMinBearingArea) continue;
        for (const int member : members) bearing[member] = 1;
      }
    }

    // --- Overhang rule. What the columns reaching a level stand around --
    // their convex hull -- is held up at that level: it spans between them.
    // A piece whose centre of mass lies over that hull rests on it; one
    // whose centre hangs outside is a cantilever, and holds only while no
    // part of it reaches more than kMaxOverhang past the columns. Longer
    // than that it cracks off at its root (and takes whatever only it was
    // holding).
    struct Level {
      long key;
      Poly hull;
    };
    std::vector<Level> levels;
    const auto hullAt = [&](float y) -> const Poly& {
      const long key = std::lround(y * 10.0f);
      for (const Level& level : levels) {
        if (level.key == key) return level.hull;
      }
      std::vector<glm::vec2> points;
      for (size_t i = 0; i < n; ++i) {
        const Element& e = elems[i];
        if (!bearing[i] || e.bounds.max.y < y - kLevelTol) continue;
        for (const glm::vec2& p : e.footprint) points.push_back(p);
      }
      levels.push_back({key, ConvexHull2D(std::move(points))});
      return levels.back().hull;
    };
    std::vector<char> holds(n, 0);
    for (size_t i = 0; i < n; ++i) {
      const Element& e = elems[i];
      if (e.carried) {
        holds[i] = 1;
        continue;
      }
      const Poly& hull = hullAt(e.bounds.min.y);
      if (HullDistance(glm::vec2(e.centroid.x, e.centroid.z), hull) <= kCentreSlack) {
        holds[i] = 1;
        continue;
      }
      float reach = 0.0f;
      for (const glm::vec2& p : e.footprint) reach = std::max(reach, HullDistance(p, hull));
      holds[i] = reach <= kMaxOverhang;
    }

    // --- Flood support from the anchors through what holds; never to
    // something below the supporter (a piece cannot hang from what rests on
    // it).
    std::vector<char> supported(n, 0);
    std::vector<int> work;
    for (size_t i = 0; i < n; ++i) {
      if (!elems[i].anchored) continue;
      supported[i] = 1;
      work.push_back(static_cast<int>(i));
    }
    while (!work.empty()) {
      const int at = work.back();
      work.pop_back();
      for (const int next : touch[at]) {
        if (supported[next] || !holds[next]) continue;
        if (elems[next].bounds.min.y < elems[at].bounds.min.y - kBelowTol) continue;
        supported[next] = 1;
        work.push_back(next);
      }
    }

    // --- Cluster what is left unsupported (undirected components).
    std::vector<int> component(n, -1);
    std::vector<SupportCluster> local;
    for (size_t i = 0; i < n; ++i) {
      if (supported[i] || component[i] >= 0) continue;
      const int id = static_cast<int>(local.size());
      SupportCluster cluster;
      cluster.building = b;
      std::vector<int> stack{static_cast<int>(i)};
      component[i] = id;
      glm::vec3 weighted(0.0f);
      while (!stack.empty()) {
        const int at = stack.back();
        stack.pop_back();
        const Element& e = elems[at];
        if (e.isSurface) {
          cluster.surfaces.push_back(e.index);
        } else {
          cluster.obstacles.push_back(e.index);
        }
        cluster.mass += e.volume;
        weighted += e.centroid * e.volume;
        for (const int next : touch[at]) {
          if (supported[next] || component[next] >= 0) continue;
          component[next] = id;
          stack.push_back(next);
        }
      }
      if (cluster.mass > 1e-6f) cluster.center = weighted / cluster.mass;
      // It topples about the edge of the standing columns it broke off from.
      float bottom = 1e30f;
      for (size_t k = 0; k < n; ++k) {
        if (component[k] == id) bottom = std::min(bottom, elems[k].bounds.min.y);
      }
      const Poly& hull = hullAt(bottom);
      glm::vec2 a(0.0f), q(0.0f);
      const float out = HullDistance(glm::vec2(cluster.center.x, cluster.center.z), hull, &a, &q);
      if (hull.size() >= 2 && out > 0.0f && out < 1e29f) {
        cluster.hingeA = glm::vec3(a.x, bottom, a.y);
        cluster.hingeB = glm::vec3(q.x, bottom, q.y);
      }
      std::sort(cluster.obstacles.begin(), cluster.obstacles.end());
      std::sort(cluster.surfaces.begin(), cluster.surfaces.end());
      local.push_back(std::move(cluster));
    }
    if (local.empty()) continue;

    // --- Massing rides on the elements it stands on: it goes with them
    // when every supporter detaches. A detail that keeps only part of its
    // footing snaps instead (issue #445: a parapet ring left whole because
    // one segment of it still had a supporter): the spans reaching more than
    // kMaxOverhang past every standing supporter break off and ride, the
    // rest stays.
    for (int m = 0; m < static_cast<int>(scene.massing.size()); ++m) {
      const MassingDetail& detail = scene.massing[m];
      if (detail.building != b || detail.dead || detail.footprint.size() < 3) continue;
      std::vector<int> standing, fallen;
      for (size_t i = 0; i < obstacleCount; ++i) {
        const Element& e = elems[i];
        if (std::fabs(e.bounds.max.y - detail.y0) > kMassingLevelTol) continue;
        if (!ConvexTouch(e.footprint, detail.footprint, kMassingTouchPad)) continue;
        (supported[i] ? standing : fallen).push_back(static_cast<int>(i));
      }
      if (fallen.empty()) continue;
      const float height = std::max(detail.y1 - detail.y0, 0.01f);
      const auto accrue = [&](SupportCluster* cluster, const Poly& piece) {
        const float volume = PolygonArea(piece) * height;
        const glm::vec2 mean = MeanOf(piece);
        cluster->center = (cluster->center * cluster->mass +
                           glm::vec3(mean.x, 0.5f * (detail.y0 + detail.y1), mean.y) * volume) /
                          (cluster->mass + volume);
        cluster->mass += volume;
      };
      if (standing.empty()) {
        SupportCluster& cluster = local[component[fallen.front()]];
        cluster.massing.push_back(m);
        accrue(&cluster, detail.footprint);
        continue;
      }
      // Partial footing: snap along the detail's long axis. A sloped-top
      // detail (deck rail) cannot be partially cut; it stays whole on what
      // still holds it.
      if (!detail.top.empty()) continue;
      glm::vec2 lo(1e30f), hi(-1e30f);
      for (const glm::vec2& p : detail.footprint) {
        lo = glm::min(lo, p);
        hi = glm::max(hi, p);
      }
      const bool alongX = hi.x - lo.x >= hi.y - lo.y;
      const auto proj = [&](const glm::vec2& p) { return alongX ? p.x : p.y; };
      std::vector<glm::vec2> covered;  // Held spans: standing footings + overhang.
      for (const int i : standing) {
        float s0 = 1e30f, s1 = -1e30f;
        for (const glm::vec2& p : elems[i].footprint) {
          s0 = std::min(s0, proj(p));
          s1 = std::max(s1, proj(p));
        }
        covered.emplace_back(s0 - kMaxOverhang, s1 + kMaxOverhang);
      }
      std::sort(covered.begin(), covered.end(),
                [](const glm::vec2& a, const glm::vec2& p) { return a.x < p.x; });
      const float d0 = alongX ? lo.x : lo.y, d1 = alongX ? hi.x : hi.y;
      std::vector<glm::vec2> runs;  // Unsupported spans of [d0, d1].
      float at = d0;
      for (const glm::vec2& c : covered) {
        if (c.x > at) runs.emplace_back(at, std::min(c.x, d1));
        at = std::max(at, c.y);
        if (at >= d1) break;
      }
      if (at < d1) runs.emplace_back(at, d1);
      SupportCluster::MassingBreak brk;
      brk.massing = m;
      glm::vec2 cutLo(1e30f), cutHi(-1e30f);
      for (const glm::vec2& run : runs) {
        if (run.y - run.x < 0.2f) continue;
        const float a0 = alongX ? run.x : lo.x - 0.1f;
        const float a1 = alongX ? run.y : hi.x + 0.1f;
        const float c0 = alongX ? lo.y - 0.1f : run.x;
        const float c1 = alongX ? hi.y + 0.1f : run.y;
        Poly piece = ClipConvexToRect(detail.footprint, a0, c0, a1, c1);
        if (piece.size() < 3 || PolygonArea(piece) < 0.02f) continue;
        brk.removed.push_back(std::move(piece));
        cutLo = glm::min(cutLo, glm::vec2(a0, c0));
        cutHi = glm::max(cutHi, glm::vec2(a1, c1));
      }
      if (brk.removed.empty()) continue;
      // What stays: the held spans, clipped back to the detail.
      float keep = d0;
      std::vector<glm::vec2> keptRuns;
      for (const glm::vec2& run : runs) {
        if (run.x > keep) keptRuns.emplace_back(keep, run.x);
        keep = std::max(keep, run.y);
      }
      if (keep < d1) keptRuns.emplace_back(keep, d1);
      for (const glm::vec2& run : keptRuns) {
        const float a0 = alongX ? run.x : lo.x - 0.1f;
        const float a1 = alongX ? run.y : hi.x + 0.1f;
        const float c0 = alongX ? lo.y - 0.1f : run.x;
        const float c1 = alongX ? hi.y + 0.1f : run.y;
        Poly piece = ClipConvexToRect(detail.footprint, a0, c0, a1, c1);
        if (piece.size() >= 3 && PolygonArea(piece) >= 0.02f) brk.kept.push_back(std::move(piece));
      }
      if (brk.kept.empty()) {
        // Nothing worth keeping after all: the whole detail rides.
        SupportCluster& cluster = local[component[fallen.front()]];
        cluster.massing.push_back(m);
        accrue(&cluster, detail.footprint);
        continue;
      }
      brk.rect = glm::vec4(cutLo.x, cutLo.y, cutHi.x, cutHi.y);
      // The cluster of the fallen supporter nearest the removed spans owns
      // the break (deterministic: ties keep the lowest element index).
      float mid = 0.0f, span = 0.0f;
      for (const Poly& piece : brk.removed) {
        const float area = PolygonArea(piece);
        mid += proj(MeanOf(piece)) * area;
        span += area;
      }
      mid /= std::max(span, 1e-6f);
      int owner = fallen.front();
      float best = 1e30f;
      for (const int i : fallen) {
        const float d =
            std::fabs(proj(glm::vec2(elems[i].centroid.x, elems[i].centroid.z)) - mid);
        if (d < best - 1e-6f) {
          best = d;
          owner = i;
        }
      }
      SupportCluster& cluster = local[component[owner]];
      for (const Poly& piece : brk.removed) accrue(&cluster, piece);
      cluster.massingBreaks.push_back(std::move(brk));
    }
    for (SupportCluster& cluster : local) clusters.push_back(std::move(cluster));
  }
  return clusters;
}

bool MassingHasFooting(const Scene& scene, const MassingDetail& detail) {
  if (detail.dead || detail.footprint.size() < 3) return true;
  const Building* home =
      detail.building >= 0 && detail.building < static_cast<int>(scene.buildings.size())
          ? &scene.buildings[detail.building]
          : nullptr;
  for (int i = 0; i < static_cast<int>(scene.obstacles.size()); ++i) {
    const Obstacle& o = scene.obstacles[i];
    if (o.dead || o.navOnly || o.kind == ObstacleKind::Rubble || IsStreetFixture(o.kind)) {
      continue;
    }
    const bool owned = o.building == detail.building ||
                       (home && (home->obstacle == i || home->upperObstacle == i));
    if (detail.building >= 0 && !owned) continue;
    if (std::fabs(o.bounds.max.y - detail.y0) > kMassingLevelTol) continue;
    const Poly footprint = ObstacleFootprint(o);
    if (footprint.size() < 3) continue;
    if (ConvexTouch(footprint, detail.footprint, kMassingTouchPad)) return true;
  }
  return false;
}

}  // namespace tactics
