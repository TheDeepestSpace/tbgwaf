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
    case TraversalKind::Ladder: {
      // Canonical climb up from the lower end: step onto the bottom rung,
      // straight up the rail line (the lower end's XZ) until the feet reach
      // the lip, then over it onto the upper end. Climbing down replays it
      // backwards.
      const bool down = to.y < from.y;
      const glm::vec3 lo = down ? to : from, hi = down ? from : to;
      const float tau = (down ? 1.0f - t : t) * Seconds();
      const float mount = constants::kLadderMountSeconds;
      const float climb = std::max(0.0f, sill - lo.y) * constants::kLadderSecondsPerMetre;
      if (tau <= mount) {
        p = lo;
      } else if (tau <= mount + climb) {
        p = glm::vec3(lo.x, lo.y + (tau - mount) / constants::kLadderSecondsPerMetre, lo.z);
      } else {
        const float u = std::clamp((tau - mount - climb) / constants::kLadderOverSeconds, 0.0f, 1.0f);
        p = glm::mix(lo, hi, glm::smoothstep(0.15f, 0.85f, u));
        p.y = glm::mix(std::max(sill, lo.y), hi.y, glm::smoothstep(0.55f, 1.0f, u));
      }
      break;
    }
    case TraversalKind::None: break;
  }
  return p;
}

float TraversalLink::LadderGrip(float phase) const {
  if (kind != TraversalKind::Ladder) return 0.0f;
  const float t = std::clamp(phase, 0.0f, 1.0f);
  if (from == to) {
    // A remote client's public pose has no ends: on the rungs throughout.
    return glm::smoothstep(0.0f, 0.02f, t) * (1.0f - glm::smoothstep(0.98f, 1.0f, t));
  }
  const bool down = to.y < from.y;
  const float lower = std::min(from.y, to.y);
  const float tau = (down ? 1.0f - t : t) * Seconds();
  const float mount = constants::kLadderMountSeconds;
  const float climb = std::max(0.0f, sill - lower) * constants::kLadderSecondsPerMetre;
  return glm::smoothstep(0.0f, mount, tau) *
         (1.0f - glm::smoothstep(mount + climb, mount + climb + 0.8f * constants::kLadderOverSeconds,
                                 tau));
}

float TraversalSpan::Closest(glm::vec3 p) const {
  const glm::vec2 a(fromA.x, fromA.z), d = glm::vec2(fromB.x, fromB.z) - a;
  const float length2 = glm::dot(d, d);
  if (length2 < 1e-8f) return 0.0f;
  return std::clamp(glm::dot(glm::vec2(p.x, p.z) - a, d) / length2, 0.0f, 1.0f);
}

bool TraversalSpan::Contains(const TraversalLink& link) const {
  if (link.kind != kind || link.sill != sill) return false;
  const TraversalLink on = At(Closest(link.from));
  return glm::distance(on.from, link.from) < 0.05f && glm::distance(on.to, link.to) < 0.05f;
}

float TraversalState::Tuck() const {
  // Upright on the rungs: a climber is exposed at full height.
  if (!Active() || link.kind == TraversalKind::Ladder) return 0.0f;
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
  if (ride->traversal.Active()) {
    return TraversalCost(ride->traversal.link, speed, ride->traversal.phase);
  }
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
  if (kind < 1 || kind > static_cast<int>(TraversalKind::Ladder) ||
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

constexpr float kSpanStep = 0.6f;

// Whether `next` continues the run of crossings first..last (at distances
// d0..d1 along the edge): same kind, both ends moving along straight lines.
bool Continues(const TraversalLink& first, float d0, const TraversalLink& last, float d1,
               const TraversalLink& next, float d) {
  if (next.kind != first.kind) return false;
  const float step = d - d1;
  if (glm::distance(next.from, last.from) > step + 0.02f ||
      glm::distance(next.to, last.to) > 2.0f * step + 0.02f ||
      std::abs(next.from.y - last.from.y) > 0.05f || std::abs(next.to.y - last.to.y) > 0.05f)
    return false;
  if (d1 - d0 < kEpsilon) return true;
  const float t = (d - d0) / (d1 - d0);
  return glm::distance(first.from + (last.from - first.from) * t, next.from) < 0.02f &&
         glm::distance(first.to + (last.to - first.to) * t, next.to) < 0.02f;
}

// Sweeps one edge and reports each maximal span, its ends bisected to about
// a centimetre. Returns false if nothing crosses anywhere along it.
template <typename Sample, typename Add>
bool SpanEdge(float length, float support, const Sample& sample, const Add& add) {
  struct Run {
    TraversalLink first, last;
    float d0, d1;
    bool live;
  };
  const float margin = std::min(0.01f, 0.5f * length);
  const int steps = std::max(1, static_cast<int>(std::ceil((length - 2.0f * margin) / kSpanStep)));
  const float step = (length - 2.0f * margin) / steps;
  // The furthest distance from `valid` towards `invalid` still on the run.
  auto refine = [&](Run* run, float valid, float invalid, bool atEnd) {
    TraversalLink found = atEnd ? run->last : run->first;
    for (int it = 0; it < 6; ++it) {
      const float mid = 0.5f * (valid + invalid);
      const std::vector<TraversalLink> links = sample(mid, support);
      const auto hit = std::find_if(links.begin(), links.end(), [&](const TraversalLink& l) {
        return l.kind == found.kind && glm::distance(l.from, found.from) < kSpanStep &&
               std::abs(l.to.y - found.to.y) <= 0.05f && glm::distance(l.to, found.to) < 2.0f * kSpanStep;
      });
      if (hit != links.end()) {
        valid = mid;
        found = *hit;
      } else {
        invalid = mid;
      }
    }
    (atEnd ? run->last : run->first) = found;
  };
  std::vector<Run> runs;
  bool any = false;
  auto finish = [&](const Run& run) {
    add(TraversalSpan{run.first.kind, run.first.from, run.last.from, run.first.to, run.last.to,
                      run.first.sill});
  };
  for (int j = 0; j <= steps; ++j) {
    const float d = margin + step * j;
    std::vector<TraversalLink> links = sample(d, support);
    any |= !links.empty();
    std::vector<Run> next;
    std::vector<bool> used(links.size(), false);
    for (Run& run : runs) {
      size_t k = 0;
      while (k < links.size() &&
             (used[k] || !Continues(run.first, run.d0, run.last, run.d1, links[k], d))) ++k;
      if (k < links.size()) {
        used[k] = true;
        next.push_back({run.first, links[k], run.d0, d, true});
      } else {
        refine(&run, run.d1, d, true);
        finish(run);
      }
    }
    for (size_t k = 0; k < links.size(); ++k) {
      if (used[k]) continue;
      Run run{links[k], links[k], d, d, true};
      if (j > 0) refine(&run, d, d - step, false);
      next.push_back(run);
    }
    runs = std::move(next);
  }
  for (const Run& run : runs) finish(run);
  return any;
}

}  // namespace

void NavMesh::GenerateLinks(const std::vector<Obstacle>& obstacles) {
  links_.clear();
  spans_.clear();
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
  auto clear = [&](const std::vector<const Obstacle*>& around, const TraversalLink& link,
                   const Obstacle* sill, bool span = false) {
    if (!standable(link.from) || !standable(link.to)) return false;
    const glm::vec3 lo = glm::min(link.from, link.to), hi = glm::max(link.from, link.to);
    constexpr float r = constants::kUnitHalfWidth;
    for (const Obstacle* o : around) {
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
  auto bridge = [&](const std::vector<const Obstacle*>& around, glm::vec3 a, glm::vec3 b,
                    std::vector<TraversalLink>* out) {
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
      if (clear(around, link, nullptr, link.kind != TraversalKind::Jump)) out->push_back(link);
    }
  };
  auto add = [&](const TraversalSpan& span) {
    const TraversalLink a = span.At(0.0f), b = span.At(1.0f);
    for (const TraversalSpan& other : spans_) {
      if (other.kind == span.kind && other.Contains(a) && other.Contains(b)) return;
    }
    spans_.push_back(span);
    links_.push_back(span.At(0.5f));
  };
  auto addPoint = [&](const TraversalLink& link) {
    add({link.kind, link.from, link.from, link.to, link.to, link.sill});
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
    if (!clear(nearby, link, o)) continue;
    addPoint(link);
    addPoint({TraversalKind::Window, b, a, sill});
  }

  // Walk real exposed slab edges, including oblique roofs. A lip can
  // lead down to the next support, or across open air to a facing edge.
  // Ramps, stairs and tunnel proxies already have explicit transitions.
  // Neighbouring positions that offer the same crossing merge into a span.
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
      const glm::vec2 along = edge / length;
      const glm::vec2 n = glm::vec2(edge.y, -edge.x) * (sign / length);
      // Only what lies near this edge can block or receive a crossing.
      constexpr float kAround = kMaxJumpGap + 2.0f * kInset + constants::kUnitHalfWidth;
      const glm::vec2 lo = glm::min(f[i], f[i] + edge) - glm::vec2(kAround);
      const glm::vec2 hi = glm::max(f[i], f[i] + edge) + glm::vec2(kAround);
      std::vector<const Obstacle*> local;
      for (const Obstacle* o : nearby) {
        const auto& b = o->bounds;
        if (b.max.x >= lo.x && b.min.x <= hi.x && b.max.z >= lo.y && b.min.z <= hi.y)
          local.push_back(o);
      }
      std::vector<size_t> targets;
      for (size_t t = 0; t < walkSurfaces_.size(); ++t) {
        const float dy = surfaceCenters_[t].y - y;
        const auto& bounds = surfaceBounds_[t];
        if (s == t || walkSurfaces_[t].stair || walkSurfaces_[t].terrain ||
            dy < -kMaxDrop - kEpsilon || dy > kMaxClimb + kEpsilon ||
            bounds.x > hi.x || bounds.y > hi.y || bounds.z < lo.x || bounds.w < lo.y) continue;
        targets.push_back(t);
      }

      // Every crossing from the lip at distance d along this edge. The
      // figure needs `support` of roof either side of its take-off.
      auto sample = [&](float d, float support) {
        std::vector<TraversalLink> out;
        const glm::vec2 edgePoint = f[i] + along * d;
        const glm::vec2 inside = edgePoint - n * kInset;
        const glm::vec2 outside = edgePoint + n * kInset;
        // A roof is often several convex pieces (around a hatch); the
        // take-off spot may sit in the neighbouring piece of a thin strip.
        if (levelAt(inside, y) < 0) return out;
        if (support > 0.0f && (levelAt(inside - along * support, y) < 0 ||
                               levelAt(inside + along * support, y) < 0)) return out;
        const glm::vec3 high = At(inside, y);
        if (!standable(high)) return out;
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
        if (seam) return out;
        if (flush >= 0) {
          const int landing = levelAt(outside, SurfaceHeightAt(walkSurfaces_[flush], probe.x, probe.y));
          if (landing < 0) return out;
          const glm::vec3 far = At(outside, SurfaceHeightAt(walkSurfaces_[landing], outside.x, outside.y));
          for (const TraversalLink& step : {TraversalLink{TraversalKind::Jump, high, far},
                                            TraversalLink{TraversalKind::Jump, far, high}}) {
            if (clear(local, step, nullptr, true)) out.push_back(step);
          }
          return out;
        }
        const float drop = y - below;
        if (drop > kLevel && drop <= kMaxDrop + kEpsilon) {
          const glm::vec3 low = At(outside, below);
          const TraversalLink down{TraversalKind::Drop, high, low};
          if (clear(local, down, nullptr)) {
            out.push_back(down);
            if (drop <= kMaxClimb + kEpsilon) out.push_back({TraversalKind::Climb, low, high});
          }
        }

        // Intersect the outward ray with the other polygon's boundary.
        // Measure the actual gap, excluding both standing insets. Keep
        // only the nearest landing: it is the facing edge across the gap.
        // The far roof may be lower (a drop) or a little higher (a climb).
        float nearest = std::numeric_limits<float>::infinity();
        TraversalLink jump;
        for (size_t t : targets) {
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
            if (!clear(local, candidate, nullptr, candidate.kind != TraversalKind::Jump)) continue;
            nearest = gap;
            jump = candidate;
          }
        }
        if (jump.kind == TraversalKind::Jump) {
          out.push_back(jump);
        } else if (jump.kind == TraversalKind::Drop) {
          bridge(local, jump.from, jump.to, &out);
        }
        return out;
      };

      // Spans with roof to spare first; a sliver of roof that offers no
      // such position still gets whatever its lip allows.
      if (!SpanEdge(length, constants::kUnitHalfWidth, sample, add))
        SpanEdge(length, 0.0f, sample, add);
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
      std::vector<TraversalLink> out;
      bridge(nearby, a, b, &out);
      for (const TraversalLink& link : out) {
        // A span already crossing right here makes the point link redundant.
        const bool covered = std::any_of(spans_.begin(), spans_.end(), [&](const TraversalSpan& v) {
          const TraversalLink on = v.At(v.Closest(link.from));
          return v.kind == link.kind && glm::distance(on.from, link.from) < 1.0f &&
                 glm::distance(on.to, link.to) < 1.0f;
        });
        if (!covered) addPoint(link);
      }
    }
  }

  // Wall ladders (issue #559): each intact one (SetLadderLinks) both ways,
  // as long as its foot and its roof landing are both there to stand on.
  for (const TraversalLink& up : ladderLinks_) {
    if (up.kind != TraversalKind::Ladder || !standable(up.from) || !standable(up.to) ||
        levelAt(XZ(up.to), up.to.y) < 0) {
      continue;
    }
    addPoint(up);
    addPoint({TraversalKind::Ladder, up.to, up.from, up.sill});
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
  if (spans_.empty() || speed <= 0.0f) return;
  // Dijkstra over directed spans, crossing each at its nearest point. This
  // picks which crossings chain together; FindMovePath then slides them.
  using Entry = std::pair<float, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> open;
  std::vector<LinkRoute> routes(spans_.size());
  std::vector<bool> closed(spans_.size(), false);
  for (auto& r : routes) r.cost = std::numeric_limits<float>::infinity();
  open.push({0.0f, -1});
  while (!open.empty()) {
    const auto [cost, index] = open.top();
    open.pop();
    if (index >= 0 && (closed[index] || routes[index].cost < cost)) continue;
    const glm::vec3 from = index < 0 ? start : routes[index].path.back();
    int done = -1;
    if (index >= 0) {
      closed[index] = true;
      done = static_cast<int>(linkRoutes_.size());
      linkRoutes_.push_back(routes[index]);
    }
    if (cost >= budget) continue;
    for (size_t i = 0; i < spans_.size(); ++i) {
      if (closed[i]) continue;
      const TraversalSpan& span = spans_[i];
      const float price = TraversalCost(span.At(0.0f), speed);
      // A ladder may outlast the turn (issue #559): it only has to be
      // reached within it. Nothing chains on past the budget (above).
      const bool ladder = span.kind == TraversalKind::Ladder;
      std::vector<glm::vec3> walk;
      // The nearest take-off; if no straight hop reaches it, try others.
      for (const float u : {span.Closest(from), 0.5f, 0.0f, 1.0f}) {
        const TraversalLink link = span.At(u);
        const float bound = cost + glm::distance(from, link.from);
        if (bound >= budget || bound + price >= routes[i].cost) break;
        if (!LinkApproach(from, link.from, &walk) || walk.empty()) {
          if (span.fromA == span.fromB) break;
          continue;
        }
        const float arrival = cost + MovePathCost(walk, {}, speed);
        if ((ladder ? arrival >= budget : arrival + price > budget) ||
            arrival + price >= routes[i].cost) {
          break;
        }
        auto& route = routes[i];
        route = index >= 0 ? linkRoutes_[done] : LinkRoute{};
        route.cost = arrival + price;
        route.path.insert(route.path.end(), walk.begin() + (index >= 0 ? 1 : 0), walk.end());
        route.rides.push_back({static_cast<int>(route.path.size()) - 1, -1, {link}});
        route.path.push_back(link.to);
        route.surface = FindWalkSurfaceContaining(link.to.x, link.to.z, link.to.y);
        route.span = static_cast<int>(i);
        route.u = u;
        route.prev = done;
        open.push({route.cost, static_cast<int>(i)});
        break;
      }
    }
  }
}

namespace {

// The u in [0, 1] minimising |a - take-off| + |landing - b|. Both ends move
// linearly with u, so the sum is convex.
float BestAlong(const TraversalSpan& span, glm::vec3 a, glm::vec3 b) {
  if (span.fromA == span.fromB && span.toA == span.toB) return 0.0f;
  const auto cost = [&](double u) {
    const glm::dvec3 from = glm::dvec3(span.fromA) + glm::dvec3(span.fromB - span.fromA) * u;
    const glm::dvec3 to = glm::dvec3(span.toA) + glm::dvec3(span.toB - span.toA) * u;
    return glm::distance(glm::dvec3(a), from) + glm::distance(to, glm::dvec3(b));
  };
  double lo = 0.0, hi = 1.0;
  for (int it = 0; it < 40; ++it) {
    const double third = (hi - lo) / 3.0;
    if (cost(lo + third) <= cost(hi - third)) {
      hi -= third;
    } else {
      lo += third;
    }
  }
  return static_cast<float>(0.5 * (lo + hi));
}

float ToSegment(glm::vec3 p, glm::vec3 a, glm::vec3 b) {
  const glm::vec3 d = b - a;
  const float length2 = glm::dot(d, d);
  const float t = length2 > 1e-8f ? std::clamp(glm::dot(p - a, d) / length2, 0.0f, 1.0f) : 0.0f;
  return glm::distance(p, a + d * t);
}

// The last bend of `walk` seen from its end (or from its start, reversed).
glm::vec3 NearestCorner(std::vector<glm::vec3> walk, bool fromEnd) {
  if (!fromEnd) std::reverse(walk.begin(), walk.end());
  const glm::vec2 end = XZ(walk.back());
  size_t k = walk.size() - 1;
  glm::vec2 heading(0.0f);
  while (k > 0) {
    const glm::vec2 step = XZ(walk[k]) - XZ(walk[k - 1]);
    if (glm::length(step) > 1e-3f) {
      const glm::vec2 dir = glm::normalize(step);
      if (glm::length(heading) == 0.0f) heading = glm::normalize(end - XZ(walk[k - 1]));
      if (glm::dot(dir, heading) < 0.9999f) break;
    }
    --k;
  }
  return walk[k];
}

}  // namespace

NavMesh::SlidRoute NavMesh::Slide(const LinkRoute& route, glm::vec3 goal) const {
  SlidRoute slid;
  for (const LinkRoute* r = &route;; r = &linkRoutes_[r->prev]) {
    slid.spans.push_back(&spans_[r->span]);
    slid.greedy.push_back(r->u);
    if (r->prev < 0) break;
  }
  std::reverse(slid.spans.begin(), slid.spans.end());
  std::reverse(slid.greedy.begin(), slid.greedy.end());
  slid.u = slid.greedy;
  const size_t n = slid.spans.size();
  auto before = [&](size_t i) {
    return i == 0 ? routeOrigin_ : slid.spans[i - 1]->At(slid.u[i - 1]).to;
  };
  auto after = [&](size_t i) {
    return i + 1 == n ? goal : slid.spans[i + 1]->At(slid.u[i + 1]).from;
  };
  for (int sweep = 0; sweep < (n == 1 ? 1 : 12); ++sweep) {
    float moved = 0.0f;
    for (size_t i = 0; i < n; ++i) {
      const float u = BestAlong(*slid.spans[i], before(i), after(i));
      moved = std::max(moved, std::abs(u - slid.u[i]));
      slid.u[i] = u;
    }
    if (moved < 1e-4f) break;
  }
  for (size_t i = 0; i < n; ++i) {
    const TraversalLink link = slid.spans[i]->At(slid.u[i]);
    slid.bound += glm::distance(before(i), link.from) + TraversalCost(link, routeSpeed_);
  }
  slid.bound += glm::distance(slid.spans.back()->At(slid.u.back()).to, goal);
  return slid;
}

bool NavMesh::WalkSlid(const SlidRoute& slid, glm::vec3 goal, float* cost,
                       std::vector<glm::vec3>* path, std::vector<PathRide>* rides) const {
  const size_t n = slid.spans.size();
  std::vector<std::vector<glm::vec3>> walks(n + 1);
  auto walkAll = [&](const std::vector<float>& u, std::vector<glm::vec3>* outPath,
                     std::vector<PathRide>* outRides) {
    outPath->clear();
    outRides->clear();
    glm::vec3 from = routeOrigin_;
    for (size_t i = 0; i <= n; ++i) {
      const TraversalLink link = i < n ? slid.spans[i]->At(u[i]) : TraversalLink{};
      if (!LinkApproach(from, i < n ? link.from : goal, &walks[i]) || walks[i].empty()) {
        // Crossings between themselves hop on straight visibility edges, but
        // the walk out of the last landing must match what ComputeReachField
        // priced from it -- around interior corners, onto a stair or floor
        // the goal sits on -- or the boundary covers spots a click then
        // refuses (seed 2929826991's west staircases).
        if (i < n || !FindPath(from, goal, &walks[i]) || walks[i].empty()) return false;
      }
      outPath->insert(outPath->end(), walks[i].begin() + (i > 0 ? 1 : 0), walks[i].end());
      if (i == n) break;
      outRides->push_back({static_cast<int>(outPath->size()) - 1, -1, {link}});
      outPath->push_back(link.to);
      from = link.to;
    }
    return true;
  };
  std::vector<float> u = slid.u;
  if (!walkAll(u, path, rides)) {
    // The straight-line optimum is not walkable: start from a take-off that
    // is, and slide towards the optimum as far as the walk allows.
    std::vector<float> feasible = slid.greedy;
    bool found = walkAll(feasible, path, rides);
    for (const float last : {slid.spans.back()->Closest(goal), 0.5f, 0.0f, 1.0f}) {
      if (found) break;
      feasible.back() = last;
      found = walkAll(feasible, path, rides);
    }
    if (!found) return false;
    float lo = 0.0f, hi = 1.0f;
    for (int it = 0; it < 8; ++it) {
      const float mid = 0.5f * (lo + hi);
      for (size_t i = 0; i < n; ++i) u[i] = glm::mix(feasible[i], slid.u[i], mid);
      (walkAll(u, path, rides) ? lo : hi) = mid;
    }
    for (size_t i = 0; i < n; ++i) u[i] = glm::mix(feasible[i], slid.u[i], lo);
    if (!walkAll(u, path, rides)) return false;
  }
  *cost = MovePathCost(*path, *rides, routeSpeed_);
  // Where a walk bends round something, pull each take-off against the
  // bends next to it, as the walk paths are string-pulled.
  for (int pass = 0; pass < 3; ++pass) {
    std::vector<float> next = u;
    for (size_t i = 0; i < n; ++i) {
      next[i] = BestAlong(*slid.spans[i], NearestCorner(walks[i], true),
                          NearestCorner(walks[i + 1], false));
    }
    std::vector<glm::vec3> trial;
    std::vector<PathRide> trialRides;
    if (next == u || !walkAll(next, &trial, &trialRides)) break;
    const float trialCost = MovePathCost(trial, trialRides, routeSpeed_);
    if (trialCost >= *cost - 1e-4f) break;
    *cost = trialCost;
    *path = std::move(trial);
    *rides = std::move(trialRides);
    u = std::move(next);
  }
  return true;
}

std::vector<NavMesh::Landing> NavMesh::LandingsWithin(float budget) const {
  std::vector<Landing> landings;
  for (const LinkRoute& route : linkRoutes_) {
    if (route.WalkOutBudget(budget) >= 0.0f)
      landings.push_back({route.path.back(), route.surface, route.cost});
    const TraversalSpan& span = spans_[route.span];
    const float length = glm::distance(span.fromA, span.fromB);
    if (length < 0.05f) continue;
    const glm::vec3 from = route.prev < 0 ? routeOrigin_ : linkRoutes_[route.prev].path.back();
    const float walked = route.prev < 0 ? 0.0f : linkRoutes_[route.prev].cost;
    const float price = TraversalCost(span.At(0.0f), routeSpeed_);
    const int steps = static_cast<int>(std::ceil(length));
    for (int k = 0; k <= steps; ++k) {
      const TraversalLink link = span.At(static_cast<float>(k) / steps);
      if (walked + glm::distance(from, link.from) + price > budget) continue;
      std::vector<glm::vec3> walk;
      if (!LinkApproach(from, link.from, &walk) || walk.empty()) continue;
      // Priced as the planner prices the same leg: the walk plus the ride.
      walk.push_back(link.to);
      const PathRide ride{static_cast<int>(walk.size()) - 2, -1, {link}};
      const float cost = walked + MovePathCost(walk, {ride}, routeSpeed_);
      if (cost > budget) continue;
      landings.push_back({link.to, FindWalkSurfaceContaining(link.to.x, link.to.z, link.to.y), cost});
    }
  }
  std::stable_sort(landings.begin(), landings.end(),
                   [](const Landing& a, const Landing& b) { return a.cost < b.cost; });
  return landings;
}

bool NavMesh::FindMovePath(glm::vec3 start, glm::vec3 goal, float budget,
                          std::vector<glm::vec3>* path, std::vector<PathRide>* rides,
                          bool ladderOverrun) const {
  rides->clear();
  float best = std::numeric_limits<float>::infinity();
  float walkAll = std::numeric_limits<float>::infinity();
  if (FindPath(start, goal, path)) {
    const float cost = MovePathCost(*path, {}, routeSpeed_);
    walkAll = cost;
    if (cost <= budget) best = cost;
  }
  if (TraversalsFrom(start)) {
    std::vector<SlidRoute> slid;
    for (const auto& route : linkRoutes_) {
      // Skip routes that cannot win wherever their crossings are taken: the
      // traversals plus the straight hops onto the first and off the last.
      const TraversalSpan& last = spans_[route.span];
      float least = ToSegment(goal, last.toA, last.toB);
      const LinkRoute* first = &route;
      for (;; first = &linkRoutes_[first->prev]) {
        least += TraversalCost(spans_[first->span].At(0.0f), routeSpeed_);
        if (first->prev < 0) break;
      }
      least += ToSegment(routeOrigin_, spans_[first->span].fromA, spans_[first->span].fromB);
      if (least > budget + 1e-3f || least >= best + 1e-3f) continue;
      SlidRoute candidate = Slide(route, goal);
      if (candidate.bound <= budget + 1e-3f && candidate.bound < best + 1e-3f)
        slid.push_back(std::move(candidate));
    }
    std::stable_sort(slid.begin(), slid.end(),
                     [](const SlidRoute& a, const SlidRoute& b) { return a.bound < b.bound; });
    for (const SlidRoute& candidate : slid) {
      if (candidate.bound >= best + 1e-3f) break;
      float cost = 0.0f;
      std::vector<glm::vec3> trial;
      std::vector<PathRide> trialRides;
      if (!WalkSlid(candidate, goal, &cost, &trial, &trialRides)) continue;
      if (cost >= best || cost > budget) continue;
      *path = std::move(trial);
      *rides = std::move(trialRides);
      best = cost;
    }
  }
  if (std::isfinite(best)) return true;
  if (ladderOverrun && TraversalsFrom(start) && LadderOverrun(goal, budget, walkAll, path, rides)) {
    return true;
  }
  path->clear();
  rides->clear();
  return false;
}

std::vector<NavMesh::LadderReach> NavMesh::LadderReaches(float budget) const {
  std::vector<LadderReach> out;
  for (const LinkRoute& route : linkRoutes_) {
    const TraversalSpan& span = spans_[route.span];
    if (span.kind != TraversalKind::Ladder || route.cost <= budget || route.rides.empty()) continue;
    const TraversalLink& link = route.rides.back().traversal.link;
    const float price = TraversalCost(link, routeSpeed_);
    const float arrival = route.cost - price;
    if (price <= 0.0f || arrival >= budget) continue;
    const bool known = std::any_of(out.begin(), out.end(),
                                   [&](const LadderReach& r) { return r.link == link; });
    if (!known) out.push_back({link, (budget - arrival) / price});
  }
  return out;
}

bool NavMesh::LadderOverrun(glm::vec3 goal, float budget, float walkAll,
                            std::vector<glm::vec3>* path, std::vector<PathRide>* rides) const {
  // Out of reach this turn, but a ladder mounted within it leads towards the
  // goal: the leg is the climb, ending where the ladder does. What is left
  // of it carries over into the next turns (the figure stays on the rungs).
  // Only for a goal level with that end that no walk reaches sooner.
  float bestScore = std::numeric_limits<float>::infinity();
  const LinkRoute* chosen = nullptr;
  for (const LinkRoute& route : linkRoutes_) {
    const TraversalSpan& span = spans_[route.span];
    if (span.kind != TraversalKind::Ladder || route.cost <= budget + 1e-3f) continue;
    const glm::vec3 end = route.path.back();
    if (std::abs(goal.y - end.y) > 1.0f) continue;
    float score = route.cost;
    if (glm::distance(XZ(goal), XZ(end)) > 0.05f) {
      std::vector<glm::vec3> out;
      if (!FindPath(end, goal, &out) || out.empty()) continue;
      score += MovePathCost(out, {}, routeSpeed_);
    }
    if (score >= walkAll || score >= bestScore) continue;
    bestScore = score;
    chosen = &route;
  }
  if (!chosen) return false;
  *path = chosen->path;
  *rides = chosen->rides;
  return true;
}

}  // namespace tactics
