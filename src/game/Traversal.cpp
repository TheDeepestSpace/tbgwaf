#include "game/Traversal.h"

#include <algorithm>
#include <cmath>
#include <istream>
#include <limits>
#include <ostream>
#include <queue>

#include "game/Geometry.h"
#include "game/NavMesh.h"

namespace tactics {

glm::vec3 TraversalLink::Position(float phase) const {
  const float t = std::clamp(phase, 0.0f, 1.0f);
  glm::vec3 p = glm::mix(from, to, t);
  switch (kind) {
    case TraversalKind::Window: {
      // Pull up, pass the sill tucked, then lower the feet.
      p = glm::mix(from, to, glm::smoothstep(0.18f, 0.82f, t));
      p.y = glm::mix(from.y, sill, glm::smoothstep(0.0f, 0.30f, t));
      p.y = glm::mix(p.y, to.y, glm::smoothstep(0.70f, 1.0f, t));
      break;
    }
    case TraversalKind::Climb:
      p = glm::mix(from, to, glm::smoothstep(0.25f, 1.0f, t));
      p.y = glm::mix(from.y, to.y, glm::smoothstep(0.0f, 0.55f, t));
      break;
    case TraversalKind::Jump:
      p.y += 4.0f * 0.65f * t * (1.0f - t);
      break;
    case TraversalKind::Drop: {
      // Push off the edge, accelerate downward, leave time for the landing.
      p = glm::mix(from, to, glm::smoothstep(0.0f, 0.75f, t));
      const float fall = std::clamp((t - 0.38f) / 0.48f, 0.0f, 1.0f);
      p.y = glm::mix(from.y, to.y, fall * fall);
      break;
    }
    case TraversalKind::None: break;
  }
  return p;
}

float TraversalState::Tuck() const {
  if (!Active()) return 0.0f;
  if (link.kind == TraversalKind::Window) {
    return glm::smoothstep(0.0f, 0.25f, phase) * (1.0f - glm::smoothstep(0.75f, 1.0f, phase));
  }
  if (link.kind == TraversalKind::Drop) {
    return 0.65f * glm::smoothstep(0.68f, 0.86f, phase) * (1.0f - glm::smoothstep(0.86f, 1.0f, phase));
  }
  return 0.4f * std::sin(3.14159265f * phase);
}

const PathRide* RideAtSegment(const std::vector<PathRide>& rides, size_t segment) {
  for (const PathRide& ride : rides) {
    if (ride.segment >= 0 && static_cast<size_t>(ride.segment) == segment) return &ride;
  }
  return nullptr;
}

float SegmentCost(float length, const PathRide* ride, float speed) {
  if (!ride) return length;
  if (ride->traversal.Active()) return speed * ride->traversal.Remaining();
  return length * constants::kZiplineCostFactor;
}

float MovePathCost(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                   float speed) {
  float cost = 0.0f;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    cost += SegmentCost(glm::distance(path[i], path[i + 1]), RideAtSegment(rides, i), speed);
  }
  return cost;
}

glm::vec3 PathPositionAt(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                         float speed, float seconds, TraversalState* pose) {
  if (pose) *pose = {};
  if (path.empty()) return glm::vec3(0.0f);
  float budget = seconds * speed;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const PathRide* ride = RideAtSegment(rides, i);
    const float cost = SegmentCost(glm::distance(path[i], path[i + 1]), ride, speed);
    if (cost > budget) {
      const float t = budget / cost;
      if (ride && ride->traversal.Active()) {
        const float phase = glm::mix(ride->traversal.phase, 1.0f, t);
        if (pose) *pose = {ride->traversal.link, phase};
        return ride->traversal.link.Position(phase);
      }
      return glm::mix(path[i], path[i + 1], t);
    }
    budget -= cost;
  }
  return path.back();
}

void WriteTraversal(std::ostream& out, const TraversalState& state) {
  const auto& l = state.link;
  out << ' ' << static_cast<int>(l.kind) << ' ' << state.phase << ' ' << l.sill
      << ' ' << l.from.x << ' ' << l.from.y << ' ' << l.from.z
      << ' ' << l.to.x << ' ' << l.to.y << ' ' << l.to.z;
}

bool ReadTraversal(std::istream& in, TraversalState* state) {
  int kind;
  auto& l = state->link;
  if (!(in >> kind >> state->phase >> l.sill >> l.from.x >> l.from.y >> l.from.z
           >> l.to.x >> l.to.y >> l.to.z)) return false;
  if (kind < 1 || kind > static_cast<int>(TraversalKind::Drop) ||
      !(state->phase >= 0.0f && state->phase < 1.0f)) return false;
  l.kind = static_cast<TraversalKind>(kind);
  return true;
}

void WriteRide(std::ostream& out, const PathRide& ride) {
  out << ' ' << ride.segment << ' ' << ride.zipline;
  if (ride.traversal.Active()) WriteTraversal(out, ride.traversal);
}

bool ReadRide(std::istream& in, PathRide* ride) {
  if (!(in >> ride->segment >> ride->zipline) || ride->segment < 0) return false;
  return ride->zipline >= 0 || (ride->zipline == -1 && ReadTraversal(in, &ride->traversal));
}

namespace {

glm::vec2 XZ(glm::vec3 p) { return {p.x, p.z}; }
glm::vec3 At(glm::vec2 p, float y) { return {p.x, y, p.y}; }

constexpr float kInset = constants::kAgentRadius + 0.12f;
constexpr float kLevel = 0.20f;
constexpr float kEpsilon = 1e-4f;

}  // namespace

void NavMesh::GenerateLinks(const std::vector<Obstacle>& obstacles) {
  links_.clear();
  // Keep the clearance pass local even when the scene has thousands of
  // building fragments. Window sills are explicitly marked by CutWindows.
  std::vector<const Obstacle*> nearby;
  for (const auto& o : obstacles) {
    const auto& b = o.bounds;
    if (o.dead || b.max.x < region_.xMin || b.min.x > region_.xMax ||
        b.max.z < region_.zMin || b.min.z > region_.zMax) continue;
    nearby.push_back(&o);
  }
  auto standable = [&](glm::vec3 p) {
    if (p.x < region_.xMin || p.x > region_.xMax || p.z < region_.zMin || p.z > region_.zMax)
      return false;
    const int s = FindWalkSurfaceContaining(p.x, p.z, p.y);
    return s < 0 ? IsWalkable(p.x, p.z) : !SurfaceBlocked(s, p.x, p.z);
  };
  // Any unblocked flat walk surface level with y at p, or -1.
  auto levelAt = [&](glm::vec2 p, float y) {
    if (p.x < region_.xMin || p.x > region_.xMax || p.y < region_.zMin || p.y > region_.zMax)
      return -1;
    for (int c : SurfaceCandidates(p.x, p.y)) {
      const WalkSurface& w = walkSurfaces_[c];
      if (w.dead || w.stair || w.terrain || !SurfaceContains(c, p.x, p.y) ||
          SurfaceBlocked(c, p.x, p.y) || std::abs(SurfaceHeightAt(w, p.x, p.y) - y) > kLevel)
        continue;
      return c;
    }
    return -1;
  };
  // `span`: a drop or climb across open air between two roofs. The figure
  // clears anything no higher than the upper lip before it changes level,
  // unless that thing roofs the lower spot (a neighbour's top floor).
  auto clear = [&](const TraversalLink& link, const Obstacle* sill, bool span = false) {
    if (!standable(link.from) || !standable(link.to)) return false;
    const glm::vec3 lo = glm::min(link.from, link.to), hi = glm::max(link.from, link.to);
    constexpr float r = constants::kUnitHalfWidth;
    for (const Obstacle* o : nearby) {
      const auto& b = o->bounds;
      if (o == sill || b.max.x < lo.x - r || b.min.x > hi.x + r ||
          b.max.z < lo.z - r || b.min.z > hi.z + r || b.max.y <= lo.y + kEpsilon) continue;
      // A supporting prism ends at the upper lip. A wall rising above
      // the lip, or a lintel lower than a tucked figure, blocks the link.
      float top = hi.y + constants::kUnitHeight;
      if (sill) top = std::max(top, link.sill + constants::kCrouchedHeight);
      if (link.kind == TraversalKind::Jump) top += 0.65f;
      if (b.min.y >= top - kEpsilon) continue;
      if (!sill && b.max.y <= hi.y + kEpsilon) {
        const auto footprint = ObstacleFootprint(*o);
        const bool rising = link.from.y < link.to.y;
        const glm::vec3 upper = rising ? link.to : link.from;
        const glm::vec3 lower = rising ? link.from : link.to;
        if (PointInConvexPolygon(XZ(upper), footprint)) continue;
        if (span && !PointInConvexPolygon(XZ(lower), footprint)) continue;
      }
      const auto padded = ExpandConvexPolygon(ObstacleFootprint(*o), r);
      if (SegmentEntersConvexPolygon(XZ(link.from), XZ(link.to), padded)) return false;
    }
    return true;
  };

  // Link two roof spots across a gap: a jump between level roofs, a drop
  // onto a lower one (and a climb back when it is low enough). Both ways.
  auto bridge = [&](glm::vec3 a, glm::vec3 b) {
    const glm::vec3 high = a.y >= b.y ? a : b, low = a.y >= b.y ? b : a;
    const float rise = high.y - low.y;
    std::vector<TraversalLink> candidates;
    if (rise <= kLevel) {
      candidates = {{TraversalKind::Jump, a, b}, {TraversalKind::Jump, b, a}};
    } else if (rise <= kMaxDrop + kEpsilon) {
      candidates = {{TraversalKind::Drop, high, low}};
      if (rise <= kMaxClimb + kEpsilon) candidates.push_back({TraversalKind::Climb, low, high});
    }
    for (const TraversalLink& link : candidates) {
      if (std::find(links_.begin(), links_.end(), link) == links_.end() &&
          clear(link, nullptr, link.kind != TraversalKind::Jump))
        links_.push_back(link);
    }
  };

  for (const Obstacle* o : nearby) {
    if (!o->leanable || o->navOnly || !o->profile.empty()) continue;
    const auto f = ObstacleFootprint(*o);
    if (f.size() != 4) continue;
    const glm::vec2 u = f[1] - f[0], v = f[3] - f[0];
    const float width = std::max(glm::length(u), glm::length(v));
    const float depth = std::min(glm::length(u), glm::length(v));
    if (width < 2.0f * constants::kAgentRadius || depth > 0.5f || depth < kEpsilon) continue;
    const glm::vec2 n = (glm::length(u) < glm::length(v) ? u : v) / depth;
    const glm::vec2 mid = 0.5f * (f[0] + f[2]);
    const float sill = o->bounds.max.y;
    auto foot = [&](float sign) {
      const glm::vec2 p = mid + n * (sign * (0.5f * depth + kInset));
      return At(p, ResolveSurfaceY(p.x, p.y, sill - 0.75f));
    };
    const glm::vec3 a = foot(-1), b = foot(1);
    if (std::abs(a.y - b.y) > kLevel || sill <= std::max(a.y, b.y) ||
        sill - std::min(a.y, b.y) > kMaxClimb + kEpsilon) continue;
    const TraversalLink link{TraversalKind::Window, a, b, sill};
    if (!clear(link, o)) continue;
    links_.push_back(link);
    links_.push_back({TraversalKind::Window, b, a, sill});
  }

  // Sample real exposed slab edges, including oblique roofs. A lip can
  // lead down to the next support, or across open air to a facing edge.
  // Ramps, stairs and tunnel proxies already have explicit transitions.
  for (size_t s = 0; s < walkSurfaces_.size(); ++s) {
    const WalkSurface& surface = walkSurfaces_[s];
    const auto& f = surfaceFootprints_[s];
    if (surface.dead || surface.stair || surface.terrain || f.size() < 3) continue;
    const float y = surface.vertices.front().y;
    if (std::any_of(surface.vertices.begin(), surface.vertices.end(),
                    [&](glm::vec3 p) { return std::abs(p.y - y) > kEpsilon; })) continue;
    const float sign = PolygonSignedArea(f) > 0.0f ? 1.0f : -1.0f;
    for (size_t i = 0; i < f.size(); ++i) {
      const glm::vec2 edge = f[(i + 1) % f.size()] - f[i];
      const float length = glm::length(edge);
      if (length < 0.1f) continue;
      const glm::vec2 n = glm::vec2(edge.y, -edge.x) * (sign / length);
      const int samples = std::max(1, static_cast<int>(std::ceil(length / 3.0f)));
      for (int j = 0; j < samples; ++j) {
        const glm::vec2 edgePoint = f[i] + edge * ((j + 0.5f) / samples);
        const glm::vec2 inside = edgePoint - n * kInset;
        const glm::vec2 outside = edgePoint + n * kInset;
        // A roof is often several convex pieces (around a hatch); the
        // take-off spot may sit in the neighbouring piece of a thin strip.
        if (levelAt(inside, y) < 0) continue;
        const glm::vec3 high = At(inside, y);
        if (!standable(high)) continue;
        float below = ground_.HeightAt(outside.x, outside.y);
        for (int other : SurfaceCandidates(outside.x, outside.y)) {
          if (!SurfaceContains(other, outside.x, outside.y)) continue;
          const float h = SurfaceHeightAt(walkSurfaces_[other], outside.x, outside.y);
          if (h < y + constants::kUnitHeight) below = std::max(below, h);
        }
        // Skip seams (including a stairwell's subdivisions). Jumping
        // requires an actual gap immediately beyond the take-off edge --
        // unless the level patch beyond is another building's roof, flush
        // against this one: step over the party wall onto it. The walls
        // under the lips are spanned like a drop's.
        const glm::vec2 probe = edgePoint + n * 0.01f;
        bool seam = false;
        int flush = -1;
        for (int other : SurfaceCandidates(probe.x, probe.y)) {
          if (other == static_cast<int>(s) || !SurfaceContains(other, probe.x, probe.y)) continue;
          const float h = SurfaceHeightAt(walkSurfaces_[other], probe.x, probe.y);
          if (std::abs(h - y) > kLevel) continue;
          const int building = walkSurfaces_[other].building;
          if (surface.building >= 0 && building >= 0 && building != surface.building) {
            flush = other;
          } else {
            seam = true;
          }
        }
        if (seam) continue;
        if (flush >= 0) {
          const int landing = levelAt(outside, SurfaceHeightAt(walkSurfaces_[flush], probe.x, probe.y));
          if (landing < 0) continue;
          const glm::vec3 far = At(outside, SurfaceHeightAt(walkSurfaces_[landing], outside.x, outside.y));
          for (const TraversalLink& step : {TraversalLink{TraversalKind::Jump, high, far},
                                            TraversalLink{TraversalKind::Jump, far, high}}) {
            if (std::find(links_.begin(), links_.end(), step) == links_.end() &&
                clear(step, nullptr, true))
              links_.push_back(step);
          }
          continue;
        }
        const float drop = y - below;
        if (drop > kLevel && drop <= kMaxDrop + kEpsilon) {
          const glm::vec3 low = At(outside, below);
          const TraversalLink down{TraversalKind::Drop, high, low};
          if (clear(down, nullptr)) {
            links_.push_back(down);
            if (drop <= kMaxClimb + kEpsilon) links_.push_back({TraversalKind::Climb, low, high});
          }
        }

        // Intersect the outward ray with the other polygon's boundary.
        // Measure the actual gap, excluding both standing insets. Keep
        // only the nearest landing: it is the facing edge across the gap.
        // The far roof may be lower (a drop) or a little higher (a climb).
        float nearest = std::numeric_limits<float>::infinity();
        TraversalLink jump;
        for (size_t t = 0; t < walkSurfaces_.size(); ++t) {
          const float dy = surfaceCenters_[t].y - y;
          if (s == t || walkSurfaces_[t].stair || walkSurfaces_[t].terrain ||
              dy < -kMaxDrop - kEpsilon || dy > kMaxClimb + kEpsilon) continue;
          const auto& bounds = surfaceBounds_[t];
          if (edgePoint.x < bounds.x - kMaxJumpGap || edgePoint.y < bounds.y - kMaxJumpGap ||
              edgePoint.x > bounds.z + kMaxJumpGap || edgePoint.y > bounds.w + kMaxJumpGap) continue;
          const auto& g = surfaceFootprints_[t];
          for (size_t k = 0; k < g.size(); ++k) {
            const glm::vec2 across = g[(k + 1) % g.size()] - g[k];
            const glm::vec2 normal(across.y, -across.x);
            const float denom = glm::dot(normal, n);
            if (std::abs(denom) < kEpsilon) continue;
            const float gap = glm::dot(normal, g[k] - edgePoint) / denom;
            if (gap <= kEpsilon || gap > kMaxJumpGap + kEpsilon || gap >= nearest) continue;
            const glm::vec2 hit = edgePoint + n * gap;
            const float u = glm::dot(hit - g[k], across) / glm::dot(across, across);
            if (u < 0.0f || u > 1.0f) continue;
            const glm::vec2 land = hit + n * kInset;
            const int landing = levelAt(land, surfaceCenters_[t].y);
            if (landing < 0) continue;
            const float h = SurfaceHeightAt(walkSurfaces_[landing], land.x, land.y);
            const glm::vec3 far = At(land, h);
            TraversalLink candidate{TraversalKind::Jump, high, far};
            if (std::abs(h - y) > kLevel) {
              // Probe the way that is always allowed: down.
              candidate = h < y ? TraversalLink{TraversalKind::Drop, high, far}
                                : TraversalLink{TraversalKind::Drop, far, high};
            }
            if (!clear(candidate, nullptr, candidate.kind != TraversalKind::Jump)) continue;
            nearest = gap;
            jump = candidate;
          }
        }
        if (jump.kind == TraversalKind::Jump) {
          if (std::find(links_.begin(), links_.end(), jump) == links_.end()) links_.push_back(jump);
        } else if (jump.kind == TraversalKind::Drop) {
          bridge(jump.from, jump.to);
        }
      }
    }
  }

  // Edge samples miss the gap between two roofs when a hatch leaves only a
  // thin strip or a corner facing the neighbour. Also link each pair of
  // level patches at their closest approach.
  auto flat = [&](size_t i) {
    const WalkSurface& w = walkSurfaces_[i];
    if (w.dead || w.stair || w.terrain || surfaceFootprints_[i].size() < 3) return false;
    const float y = w.vertices.front().y;
    return std::all_of(w.vertices.begin(), w.vertices.end(),
                       [&](glm::vec3 p) { return std::abs(p.y - y) <= kEpsilon; });
  };
  auto closest = [](glm::vec2 p, glm::vec2 a, glm::vec2 b) {
    const glm::vec2 d = b - a;
    const float t = std::clamp(glm::dot(p - a, d) / std::max(glm::dot(d, d), 1e-8f), 0.0f, 1.0f);
    return a + d * t;
  };
  std::vector<size_t> level;
  for (size_t i = 0; i < walkSurfaces_.size(); ++i) {
    if (!flat(i)) continue;
    const glm::vec4& b = surfaceBounds_[i];
    if (b.z < region_.xMin || b.x > region_.xMax || b.w < region_.zMin || b.y > region_.zMax) continue;
    level.push_back(i);
  }
  for (size_t ii = 0; ii < level.size(); ++ii) {
    const size_t s = level[ii];
    const auto& f = surfaceFootprints_[s];
    const glm::vec4& bs = surfaceBounds_[s];
    for (size_t jj = ii + 1; jj < level.size(); ++jj) {
      const size_t t = level[jj];
      const auto& g = surfaceFootprints_[t];
      const glm::vec4& bt = surfaceBounds_[t];
      if (std::abs(walkSurfaces_[s].vertices.front().y - walkSurfaces_[t].vertices.front().y) >
              kMaxDrop + kEpsilon ||
          bt.x > bs.z + kMaxJumpGap || bs.x > bt.z + kMaxJumpGap ||
          bt.y > bs.w + kMaxJumpGap || bs.y > bt.w + kMaxJumpGap) continue;
      // Convex and disjoint: the closest pair has a vertex at one end.
      float best = std::numeric_limits<float>::infinity();
      glm::vec2 ps(0.0f), pt(0.0f);
      auto consider = [&](glm::vec2 a, glm::vec2 b) {
        const float d = glm::distance(a, b);
        if (d < best) { best = d; ps = a; pt = b; }
      };
      for (size_t k = 0; k < g.size(); ++k) {
        for (const glm::vec2& v : f) consider(v, closest(v, g[k], g[(k + 1) % g.size()]));
      }
      for (size_t k = 0; k < f.size(); ++k) {
        for (const glm::vec2& v : g) consider(closest(v, f[k], f[(k + 1) % f.size()]), v);
      }
      // Touching patches are seams; overlapping ones are stacked floors.
      if (best <= 0.05f || best > kMaxJumpGap + kEpsilon) continue;
      if (PointInConvexPolygon(pt, f) || PointInConvexPolygon(ps, g)) continue;
      const glm::vec2 dir = (pt - ps) / best;
      auto inset = [&](size_t i, glm::vec2 edge, glm::vec2 away) {
        const glm::vec2 c(surfaceCenters_[i].x, surfaceCenters_[i].z);
        const glm::vec2 toCenter = glm::length(c - edge) > kEpsilon ? glm::normalize(c - edge) : away;
        const float y = walkSurfaces_[i].vertices.front().y;
        for (glm::vec2 d : {away, toCenter}) {
          const glm::vec2 p = edge + d * kInset;
          if (const int on = levelAt(p, y); on >= 0)
            return glm::vec3(p.x, SurfaceHeightAt(walkSurfaces_[on], p.x, p.y), p.y);
        }
        return glm::vec3(std::numeric_limits<float>::quiet_NaN());
      };
      const glm::vec3 a = inset(s, ps, -dir), b = inset(t, pt, dir);
      if (std::isnan(a.x) || std::isnan(b.x)) continue;
      bridge(a, b);
    }
  }
}

// Ground hops between portals are visibility edges. Avoid running a
// polygon shortest-path search for every pair of windows on urban maps.
bool NavMesh::LinkApproach(glm::vec3 from, glm::vec3 to, std::vector<glm::vec3>* path) const {
  const int a = FindWalkSurfaceContaining(from.x, from.z, from.y);
  const int b = FindWalkSurfaceContaining(to.x, to.z, to.y);
  if (a >= 0 && b >= 0) return FindSurfacePath(a, from, b, to, path);
  if (a >= 0 || b >= 0 || !IsWalkable(to.x, to.z)) return false;
  if (!GroundSegmentTraversable(XZ(from), XZ(to))) {
    // The rectangular mesh also has a cheap funnel route around corners.
    return !polygonMode_ && FindGroundPath(from, to, path);
  }
  to.y = ground_.HeightAt(to.x, to.z);
  *path = {from, to};
  LiftGroundPathOntoTerrain(path);
  return true;
}

void NavMesh::PrepareTraversals(const std::vector<Obstacle>& obstacles, glm::vec3 start,
                                float speed, float budget) {
  GenerateLinks(obstacles);
  linkRoutes_.clear();
  routeOrigin_ = start;
  routeSpeed_ = speed;
  if (links_.empty() || speed <= 0.0f) return;
  // Dijkstra over directed links. Cache the cheapest prefix through each
  // exit; subsequent cursor samples need only the walk from exit to goal.
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::vector<LinkRoute> routes(links_.size());
  for (auto& r : routes) r.cost = std::numeric_limits<float>::infinity();
  open.push({0.0f, -1});
  while (!open.empty()) {
    const auto [cost, index] = open.top();
    open.pop();
    if (index >= 0 && routes[index].cost < cost) continue;
    const glm::vec3 from = index < 0 ? start : links_[index].to;
    if (index >= 0) linkRoutes_.push_back(routes[index]);
    if (cost >= budget) continue;
    for (size_t i = 0; i < links_.size(); ++i) {
      const auto& link = links_[i];
      const float price = link.Seconds() * speed;
      const float bound = cost + glm::distance(from, link.from);
      if (bound >= budget || bound + price >= routes[i].cost) continue;
      std::vector<glm::vec3> walk;
      if (!LinkApproach(from, link.from, &walk) || walk.empty()) continue;
      const float arrival = cost + MovePathCost(walk, {}, speed);
      if (arrival + price > budget || arrival + price >= routes[i].cost) continue;
      auto& route = routes[i];
      if (index >= 0) route = routes[index];
      route.cost = arrival + price;
      route.path.insert(route.path.end(), walk.begin() + (index >= 0 ? 1 : 0), walk.end());
      route.rides.push_back({static_cast<int>(route.path.size()) - 1, -1, {link}});
      route.path.push_back(link.to);
      route.surface = FindWalkSurfaceContaining(link.to.x, link.to.z, link.to.y);
      open.push({route.cost, static_cast<int>(i)});
    }
  }
}

bool NavMesh::FindMovePath(glm::vec3 start, glm::vec3 goal, float budget,
                          std::vector<glm::vec3>* path, std::vector<PathRide>* rides) const {
  rides->clear();
  float best = std::numeric_limits<float>::infinity();
  if (FindPath(start, goal, path)) {
    const float cost = MovePathCost(*path, {}, routeSpeed_);
    if (cost <= budget) best = cost;
  }
  if (start == routeOrigin_) {
    for (const auto& route : linkRoutes_) {
      const float left = route.WalkOutBudget(budget);
      const float bound = glm::distance(route.path.back(), goal);
      if (bound > left || route.cost + bound >= best) continue;
      std::vector<glm::vec3> walk;
      if (!LinkApproach(route.path.back(), goal, &walk) || walk.empty()) continue;
      const float walkCost = MovePathCost(walk, {}, routeSpeed_);
      const float cost = route.cost + walkCost;
      if (cost >= best || walkCost > left) continue;
      *path = route.path;
      path->insert(path->end(), walk.begin() + 1, walk.end());
      *rides = route.rides;
      best = cost;
    }
  }
  if (std::isfinite(best)) return true;
  path->clear();
  return false;
}

}  // namespace tactics
