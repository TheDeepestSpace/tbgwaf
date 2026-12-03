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
constexpr float kSampleStep = 0.1f;    // Wall-run sampling for the storey rule.
constexpr float kMaxWallThickness = 0.7f;  // Same cut as Destruction's UprightOf.
constexpr float kSurfaceThickness = 0.45f;  // Drawn slab under a walk surface.
// Wall columns must clear the storey's walk level and reach the ceiling
// slab bottom (kCeilingThickness in MapGenerator) to carry the floor above.
constexpr float kBandLift = 0.15f;
constexpr float kBandCeiling = 0.55f;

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
  // Upright wall-thickness prism (a storey-support candidate), in the frame
  // it was fractured in: (u, y) along `a -> a + d * len`.
  bool wall = false;
  glm::vec2 a{0.0f}, d{1.0f, 0.0f};
  float len = 0.0f, thickness = 0.0f;
  Poly silhouette;     // (u, y); empty = the plain bounds rect.
  bool cracked = false;
};

// Mirror of Destruction's UprightOf, against the same tolerances: a prism of
// wall thickness, with the (u, y) frame of its long face.
bool WallFrameOf(const Obstacle& o, Element* e) {
  const Poly f = ObstacleFootprint(o);
  if (f.size() != 4) return false;
  const bool profiled = o.profile.size() >= 3;
  const size_t edge =
      profiled || glm::distance(f[0], f[1]) >= glm::distance(f[1], f[2]) ? 0 : 1;
  e->a = f[edge];
  e->len = glm::distance(f[edge], f[(edge + 1) % 4]);
  const glm::vec2 tv = f[(edge + 3) % 4] - f[edge];
  e->thickness = glm::length(tv);
  if (e->len < 0.02f || e->thickness < 1e-3f || e->thickness > kMaxWallThickness) return false;
  if (o.bounds.max.y - o.bounds.min.y < 0.05f) return false;
  e->d = (f[(edge + 1) % 4] - f[edge]) / e->len;
  if (profiled) e->silhouette = o.profile;
  e->cracked = profiled;
  return true;
}

// True when the wall's silhouette holds the full column (u, lo)..(u, hi).
bool ColumnCovered(const Element& w, float u, float lo, float hi) {
  if (w.silhouette.empty()) {
    return w.bounds.min.y <= lo && w.bounds.max.y >= hi;
  }
  return PointInConvexPolygon(glm::vec2(u, lo), w.silhouette) &&
         PointInConvexPolygon(glm::vec2(u, hi), w.silhouette);
}

// Length of the wall's run whose columns span [lo, hi], and that run's
// u-extent (for the hinge edge).
float CoveredRun(const Element& w, float lo, float hi, float* u0, float* u1) {
  *u0 = 1e30f;
  *u1 = -1e30f;
  if (w.silhouette.empty()) {
    if (w.bounds.min.y <= lo && w.bounds.max.y >= hi) {
      *u0 = 0.0f;
      *u1 = w.len;
      return w.len;
    }
    return 0.0f;
  }
  float run = 0.0f;
  for (float u = 0.5f * kSampleStep; u < w.len; u += kSampleStep) {
    if (!ColumnCovered(w, u, lo, hi)) continue;
    run += kSampleStep;
    *u0 = std::min(*u0, u - 0.5f * kSampleStep);
    *u1 = std::max(*u1, u + 0.5f * kSampleStep);
  }
  return run;
}

float PerimeterOf(const Poly& poly) {
  float out = 0.0f;
  for (size_t i = 0; i < poly.size(); ++i) {
    out += glm::distance(poly[i], poly[(i + 1) % poly.size()]);
  }
  return out;
}

}  // namespace

std::vector<SupportCluster> SolveSupport(const Scene& scene,
                                         const std::vector<int>& buildings) {
  std::vector<SupportCluster> clusters;
  const auto wanted = [&](int b) {
    if (b < 0 || b >= static_cast<int>(scene.buildings.size())) return false;
    if (scene.buildings[b].dead) return false;
    return buildings.empty() ||
           std::find(buildings.begin(), buildings.end(), b) != buildings.end();
  };

  for (int b = 0; b < static_cast<int>(scene.buildings.size()); ++b) {
    if (!wanted(b)) continue;
    const Building& building = scene.buildings[b];

    // --- Gather the building's elements.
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
      e.wall = WallFrameOf(o, &e);
      const float height = o.bounds.max.y - o.bounds.min.y;
      e.volume = e.wall && !e.silhouette.empty()
                     ? PolygonArea(e.silhouette) * e.thickness
                     : PolygonArea(e.footprint) * std::max(height, 0.01f);
      e.centroid = o.bounds.Center();
      e.anchored =
          o.bounds.min.y <= scene.ground.HeightAt(e.centroid.x, e.centroid.z) + kAnchorTol;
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
                   lo.y <= scene.ground.HeightAt(e.centroid.x, e.centroid.z) + kAnchorTol;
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

    // --- Flood support from the anchors; never to something below the
    // supporter (a piece cannot hang from what rests on it).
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
        if (supported[next]) continue;
        if (elems[next].bounds.min.y < elems[at].bounds.min.y - kBelowTol) continue;
        supported[next] = 1;
        work.push_back(next);
      }
    }

    // --- Storey rule (enterable buildings): a storey keeping less than
    // kMinStoreySupport of the footprint perimeter standing full-height
    // drops everything above its ceiling. The hinge is the strongest
    // supporting run left in the lowest failed storey.
    glm::vec3 hingeA(0.0f), hingeB(0.0f);
    bool hinged = false;
    if (building.enterable && !building.floors.empty()) {
      Poly outline;
      if (building.obstacle >= 0 &&
          building.obstacle < static_cast<int>(scene.obstacles.size()) &&
          !scene.obstacles[building.obstacle].dead) {
        outline = ObstacleFootprint(scene.obstacles[building.obstacle]);
      } else {
        std::vector<glm::vec2> points;
        for (const Element& e : elems) {
          if (!e.wall) continue;
          for (const glm::vec2& p : e.footprint) points.push_back(p);
        }
        outline = ConvexHull2D(std::move(points));
      }
      const float perimeter = PerimeterOf(outline);
      for (size_t k = 0; perimeter > 1.0f && k < building.floors.size(); ++k) {
        const float lo = building.floors[k].y0 + kBandLift;
        const float hi = building.floors[k].y1 - kBandCeiling;
        if (hi - lo < 0.3f) continue;
        float run = 0.0f;
        const Element* best = nullptr;
        float bestRun = 0.0f, bestU0 = 0.0f, bestU1 = 0.0f;
        for (size_t i = 0; i < obstacleCount; ++i) {
          const Element& w = elems[i];
          if (!w.wall || !supported[i]) continue;
          float u0 = 0.0f, u1 = 0.0f;
          const float covered = CoveredRun(w, lo, hi, &u0, &u1);
          if (covered <= 0.0f) continue;
          run += covered * (w.cracked ? kCrackedSupport : 1.0f);
          if (covered > bestRun) {
            bestRun = covered;
            best = &w;
            bestU0 = u0;
            bestU1 = u1;
          }
        }
        if (run >= kMinStoreySupport * perimeter) continue;
        // The storey gives way: everything above its ceiling detaches.
        for (size_t i = 0; i < n; ++i) {
          if (elems[i].bounds.min.y >= hi - kBelowTol) supported[i] = 0;
        }
        if (best) {
          const glm::vec2 a = best->a + best->d * bestU0;
          const glm::vec2 q = best->a + best->d * bestU1;
          hingeA = glm::vec3(a.x, hi, a.y);
          hingeB = glm::vec3(q.x, hi, q.y);
          hinged = true;
        }
        break;  // Lower storeys carry the upper ones: the lowest failure rules.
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
      if (hinged) {
        cluster.hingeA = hingeA;
        cluster.hingeB = hingeB;
      }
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
      std::sort(cluster.obstacles.begin(), cluster.obstacles.end());
      std::sort(cluster.surfaces.begin(), cluster.surfaces.end());
      local.push_back(std::move(cluster));
    }
    if (local.empty()) continue;

    // --- Massing rides on the elements it stands on: it goes with them
    // when every supporter detaches.
    for (int m = 0; m < static_cast<int>(scene.massing.size()); ++m) {
      const MassingDetail& detail = scene.massing[m];
      if (detail.building != b || detail.dead || detail.footprint.size() < 3) continue;
      bool anySupporter = false, anyStanding = false;
      int rideCluster = -1;
      for (size_t i = 0; i < obstacleCount; ++i) {
        const Element& e = elems[i];
        if (std::fabs(e.bounds.max.y - detail.y0) > 0.4f) continue;
        if (!ConvexTouch(e.footprint, detail.footprint, 0.35f)) continue;
        anySupporter = true;
        if (supported[i]) {
          anyStanding = true;
          break;
        }
        if (rideCluster < 0) rideCluster = component[i];
      }
      if (!anySupporter || anyStanding || rideCluster < 0) continue;
      SupportCluster& cluster = local[rideCluster];
      cluster.massing.push_back(m);
      const float volume =
          PolygonArea(detail.footprint) * std::max(detail.y1 - detail.y0, 0.01f);
      glm::vec2 mean(0.0f);
      for (const glm::vec2& p : detail.footprint) mean += p;
      mean /= static_cast<float>(detail.footprint.size());
      cluster.center = (cluster.center * cluster.mass +
                        glm::vec3(mean.x, 0.5f * (detail.y0 + detail.y1), mean.y) * volume) /
                       (cluster.mass + volume);
      cluster.mass += volume;
    }
    for (SupportCluster& cluster : local) clusters.push_back(std::move(cluster));
  }
  return clusters;
}

}  // namespace tactics
