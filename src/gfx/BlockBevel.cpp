#include "gfx/BlockBevel.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "game/DebrisPhysics.h"
#include "game/Scene.h"

namespace gfx {
namespace {

// How far outside a face (and how far in along it from the edge) the
// coverage probes sit: a neighbour within kProbeOut of the face counts as
// flush, so tiny generator gaps between blocks still read as one surface.
constexpr float kProbeOut = 0.03f;
constexpr float kProbeIn = 0.05f;
// Probes along a mesh-derived edge; it stays bevelled when most are open.
constexpr float kProbeAlong[] = {0.1f, 0.3f, 0.5f, 0.7f, 0.9f};

int8_t Snorm8(float v) {
  return static_cast<int8_t>(std::lround(std::clamp(v, -1.0f, 1.0f) * 127.0f));
}

std::vector<glm::vec2> Deduplicated(const std::vector<glm::vec2>& polygon) {
  std::vector<glm::vec2> out;
  out.reserve(polygon.size());
  for (const glm::vec2& p : polygon) {
    if (out.empty() || glm::distance(out.back(), p) > 1e-5f) out.push_back(p);
  }
  while (out.size() > 1 && glm::distance(out.front(), out.back()) <= 1e-5f) out.pop_back();
  return out;
}

void AddFace(BevelBlock* block, const glm::vec3& normal, std::vector<glm::vec3> loop) {
  if (loop.size() < 3) return;
  BevelFace face;
  face.normal = glm::normalize(normal);
  face.offset = glm::dot(face.normal, loop[0]);
  face.loop = std::move(loop);
  block->faces.push_back(std::move(face));
}

// Half the face's width measured from `edge` into the face.
float HalfWidth(const BevelFace& face, const BevelEdge& edge) {
  float width = 0.0f;
  for (const glm::vec3& v : face.loop) width = std::max(width, glm::dot(v - edge.a, edge.inward));
  return 0.5f * width;
}

// Edge frames, neighbours and radius caps once the faces are in.
void Finish(BevelBlock* block) {
  std::vector<BevelFace>& faces = block->faces;
  for (BevelFace& face : faces) {
    glm::vec3 centroid(0.0f);
    for (const glm::vec3& v : face.loop) centroid += v;
    centroid /= static_cast<float>(face.loop.size());
    face.edges.clear();
    for (size_t k = 0; k < face.loop.size(); ++k) {
      BevelEdge e;
      e.a = face.loop[k];
      e.b = face.loop[(k + 1) % face.loop.size()];
      const glm::vec3 along = e.b - e.a;
      glm::vec3 inward = glm::cross(face.normal, along);
      const float len = glm::length(inward);
      if (len > 1e-8f) {
        inward /= len;
        if (glm::dot(centroid - e.a, inward) < 0.0f) inward = -inward;
        e.inward = inward;
      }
      face.edges.push_back(e);
    }
  }
  constexpr float kTol = 1e-3f;
  for (size_t f = 0; f < faces.size(); ++f) {
    for (size_t k = 0; k < faces[f].edges.size(); ++k) {
      BevelEdge& e = faces[f].edges[k];
      for (size_t g = 0; g < faces.size() && e.adjacentFace < 0; ++g) {
        if (g == f) continue;
        for (size_t j = 0; j < faces[g].edges.size(); ++j) {
          const BevelEdge& o = faces[g].edges[j];
          const bool reversed = glm::distance(o.a, e.b) < kTol && glm::distance(o.b, e.a) < kTol;
          const bool same = glm::distance(o.a, e.a) < kTol && glm::distance(o.b, e.b) < kTol;
          if (reversed || same) {
            e.adjacentFace = static_cast<int>(g);
            e.adjacentEdge = static_cast<int>(j);
            e.adjacent = faces[g].normal;
            break;
          }
        }
      }
    }
  }
  for (BevelFace& face : faces) {
    for (BevelEdge& e : face.edges) e.halfWidth = HalfWidth(face, e);
  }
  for (BevelFace& face : faces) {
    for (BevelEdge& e : face.edges) {
      if (e.adjacentFace < 0 || glm::length(e.inward) < 0.5f) {
        e.exposed = false;
        continue;
      }
      const BevelFace& other = faces[e.adjacentFace];
      const BevelEdge& back = other.edges[e.adjacentEdge];
      // Thin faces cap the radius so the bevels of a face's two opposite
      // edges never meet (the #448 box capped at 0.95 * its smallest half
      // extent; per edge only the two faces it joins matter).
      e.cap = 0.95f * std::min(e.halfWidth, back.halfWidth);
      // A coplanar seam inside one face (never built here) or a reflex
      // edge has nothing to bevel.
      if (glm::dot(face.normal, other.normal) > 0.999f) e.exposed = false;
    }
  }
}

float SegmentDistance(const glm::vec3& p1, const glm::vec3& q1, const glm::vec3& p2,
                      const glm::vec3& q2) {
  const glm::vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
  const float a = glm::dot(d1, d1), e = glm::dot(d2, d2), f = glm::dot(d2, r);
  float s = 0.0f, t = 0.0f;
  if (a <= 1e-12f && e <= 1e-12f) return glm::length(r);
  if (a <= 1e-12f) {
    t = std::clamp(f / e, 0.0f, 1.0f);
  } else {
    const float c = glm::dot(d1, r);
    if (e <= 1e-12f) {
      s = std::clamp(-c / a, 0.0f, 1.0f);
    } else {
      const float b = glm::dot(d1, d2);
      const float denom = a * e - b * b;
      s = denom > 1e-12f ? std::clamp((b * f - c * e) / denom, 0.0f, 1.0f) : 0.0f;
      t = (b * s + f) / e;
      if (t < 0.0f) {
        t = 0.0f;
        s = std::clamp(-c / a, 0.0f, 1.0f);
      } else if (t > 1.0f) {
        t = 1.0f;
        s = std::clamp((b - c) / a, 0.0f, 1.0f);
      }
    }
  }
  return glm::distance(p1 + d1 * s, p2 + d2 * t);
}

bool InPolygon(const std::vector<glm::vec2>& poly, const glm::vec2& p) {
  bool inside = false;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    const glm::vec2 a = poly[i], b = poly[j];
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

}  // namespace

int BevelBlock::ExposedEdgeCount() const {
  int count = 0;
  for (const BevelFace& f : faces) {
    for (const BevelEdge& e : f.edges) count += e.exposed ? 1 : 0;
  }
  return count;
}

BevelBlock BevelBlockFor(const tactics::Obstacle& obstacle) {
  BevelBlock block;
  const float lo = obstacle.bounds.min.y, hi = obstacle.bounds.max.y;
  if (obstacle.profile.size() >= 3 && obstacle.footprint.size() == 4) {
    // As AppendProfilePiece: the (u, y) silhouette through the thickness.
    const std::vector<glm::vec2>& fp = obstacle.footprint;
    const std::vector<glm::vec2> profile = Deduplicated(obstacle.profile);
    const glm::vec2 a = fp[0];
    const float len = glm::length(fp[1] - a);
    if (len < 1e-5f || profile.size() < 3) return block;
    const glm::vec2 d = (fp[1] - a) / len;
    const glm::vec2 tv = fp[3] - fp[0];
    const auto at = [&](const glm::vec2& p, float side) {
      const glm::vec2 xz = a + d * p.x + tv * side;
      return glm::vec3(xz.x, p.y, xz.y);
    };
    const glm::vec3 outNormal(d.y, 0.0f, -d.x);
    std::vector<glm::vec3> front, back;
    for (const glm::vec2& p : profile) {
      front.push_back(at(p, 0.0f));
      back.push_back(at(p, 1.0f));
    }
    AddFace(&block, outNormal, front);
    AddFace(&block, -outNormal, back);
    for (size_t i = 0; i < profile.size(); ++i) {
      const glm::vec2 p = profile[i], q = profile[(i + 1) % profile.size()];
      const glm::vec2 edge = q - p;
      const float edgeLen = glm::length(edge);
      if (edgeLen < 1e-6f) continue;
      const glm::vec2 n2(edge.y / edgeLen, -edge.x / edgeLen);
      const glm::vec3 normal = glm::vec3(d.x, 0.0f, d.y) * n2.x + glm::vec3(0.0f, n2.y, 0.0f);
      AddFace(&block, normal, {at(p, 0.0f), at(q, 0.0f), at(q, 1.0f), at(p, 1.0f)});
    }
    Finish(&block);
    return block;
  }
  const std::vector<glm::vec2> polygon = Deduplicated(tactics::ObstacleFootprint(obstacle));
  if (polygon.size() < 3 || hi - lo < 1e-4f) return block;
  std::vector<glm::vec3> top, bottom;
  for (const glm::vec2& p : polygon) {
    top.emplace_back(p.x, hi, p.y);
    bottom.emplace_back(p.x, lo, p.y);
  }
  AddFace(&block, glm::vec3(0.0f, 1.0f, 0.0f), top);
  AddFace(&block, glm::vec3(0.0f, -1.0f, 0.0f), bottom);
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    const glm::vec2 edge = glm::normalize(b - a);
    AddFace(&block, glm::vec3(edge.y, 0.0f, -edge.x),
            {{a.x, lo, a.y}, {b.x, lo, b.y}, {b.x, hi, b.y}, {a.x, hi, a.y}});
  }
  Finish(&block);
  return block;
}

BevelBlock BevelBlockFor(const tactics::MassingDetail& detail) {
  if (detail.dead || detail.footprint.size() < 3 || detail.y1 <= detail.y0 ||
      (detail.top.size() == detail.footprint.size() && detail.top.size() >= 3 &&
       detail.depth > 0.0f)) {
    return BevelBlock();
  }
  tactics::Obstacle prism;
  prism.footprint = detail.footprint;
  prism.bounds.min.y = detail.y0;
  prism.bounds.max.y = detail.y1;
  return BevelBlockFor(prism);
}

BevelOccluders::BevelOccluders(const tactics::Scene& scene, const std::vector<BevelNiche>& niches)
    : ground_(scene.ground) {
  built_ = true;
  flatGround_ = ground_.Empty();
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const tactics::Obstacle& o = scene.obstacles[i];
    if (o.dead || o.navOnly || tactics::IsStreetFixture(o.kind) ||
        o.kind == tactics::ObstacleKind::Rubble) {
      continue;
    }
    Prism prism;
    prism.polygon = tactics::ObstacleFootprint(o);
    prism.y0 = o.bounds.min.y;
    prism.y1 = o.bounds.max.y;
    prism.id = static_cast<int>(i);
    prism.building = o.building;
    if (o.profile.size() >= 3 && o.footprint.size() == 4) {
      const float len = glm::length(o.footprint[1] - o.footprint[0]);
      if (len > 1e-5f) {
        prism.profile = o.profile;
        prism.origin = o.footprint[0];
        prism.dir = (o.footprint[1] - o.footprint[0]) / len;
      }
    }
    for (const BevelNiche& n : niches) {
      if (n.obstacle == static_cast<int>(i)) prism.niches.push_back(n);
    }
    const size_t before = prisms_.size();
    Add(std::move(prism), kObstacleSource | static_cast<uint32_t>(i));
    if (prisms_.size() > before) solidPrism_[prisms_.back().id] = prisms_.size() - 1;
  }
  for (size_t i = 0; i < scene.massing.size(); ++i) {
    const tactics::MassingDetail& d = scene.massing[i];
    if (d.dead || d.footprint.size() < 3 || d.y1 <= d.y0) continue;
    Prism prism;
    if (d.top.size() == d.footprint.size() && d.top.size() >= 3 && d.depth > 0.0f) {
      // A sloped deck rail covers exactly its drawn slab (the sight prism
      // is taller). It has no id: its edges come from its mesh.
      prism.polygon = d.footprint;
      prism.building = d.building;
      prism.y0 = std::numeric_limits<float>::max();
      prism.y1 = -prism.y0;
      for (const glm::vec3& v : d.top) {
        prism.y0 = std::min(prism.y0, v.y - d.depth);
        prism.y1 = std::max(prism.y1, v.y);
      }
      glm::vec3 n = glm::cross(d.top[1] - d.top[0], d.top[2] - d.top[0]);
      if (std::fabs(n.y) > 1e-6f) {
        prism.plane = glm::vec3(-n.x / n.y, -n.z / n.y,
                                glm::dot(n, d.top[0]) / n.y);
        prism.depth = d.depth;
      }
      Add(std::move(prism), kMassingSource | static_cast<uint32_t>(i));
      continue;
    }
    prism.polygon = d.footprint;
    prism.y0 = d.y0;
    prism.y1 = d.y1;
    prism.id = MassingId(i);
    prism.building = d.building;
    const size_t before = prisms_.size();
    Add(std::move(prism), kMassingSource | static_cast<uint32_t>(i));
    if (prisms_.size() > before) solidPrism_[prisms_.back().id] = prisms_.size() - 1;
  }
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const tactics::WalkSurface& s = scene.walkSurfaces[i];
    // A facade-drawn balcony slab isn't drawn: its Landing is the solid.
    if (s.dead || s.climbProxy || s.facadeDrawn || s.vertices.size() < 3) continue;
    float y0 = std::numeric_limits<float>::max(), y1 = -y0;
    Prism prism;
    for (const glm::vec3& v : s.vertices) {
      y0 = std::min(y0, v.y);
      y1 = std::max(y1, v.y);
      prism.polygon.emplace_back(v.x, v.z);
    }
    if (y1 - y0 > 0.01f) continue;  // Ramps and stairs: no flat slab to rest on.
    prism.y0 = y1 - tactics::kDeckThickness;
    prism.y1 = y1;
    prism.building = s.building;
    Add(std::move(prism), kSurfaceSource | static_cast<uint32_t>(i));
  }
  for (size_t i = 0; i < scene.sidewalks.size(); ++i) {
    const tactics::AABB& slab = scene.sidewalks[i];
    Prism prism;
    prism.polygon = {{slab.min.x, slab.min.z},
                     {slab.max.x, slab.min.z},
                     {slab.max.x, slab.max.z},
                     {slab.min.x, slab.max.z}};
    prism.y0 = slab.min.y;
    prism.y1 = slab.max.y;
    Add(std::move(prism), kSidewalkSource | static_cast<uint32_t>(i));
  }
  Index();
}

BevelOccluders BevelOccluders::Of(const std::vector<tactics::Obstacle>& solids) {
  BevelOccluders out;
  out.built_ = true;
  out.underground_ = false;
  for (size_t i = 0; i < solids.size(); ++i) {
    const tactics::Obstacle& o = solids[i];
    Prism prism;
    prism.polygon = tactics::ObstacleFootprint(o);
    prism.y0 = o.bounds.min.y;
    prism.y1 = o.bounds.max.y;
    if (o.profile.size() >= 3 && o.footprint.size() == 4) {
      const float len = glm::length(o.footprint[1] - o.footprint[0]);
      if (len > 1e-5f) {
        prism.profile = o.profile;
        prism.origin = o.footprint[0];
        prism.dir = (o.footprint[1] - o.footprint[0]) / len;
      }
    }
    out.Add(std::move(prism), kObstacleSource | static_cast<uint32_t>(i));
  }
  out.Index();
  return out;
}

void BevelOccluders::Index() {
  blocks_.resize(prisms_.size());
  blockBuilt_.assign(prisms_.size(), 0);
  // Uniform XZ grid over the prisms (at most ~1024 cells per axis).
  if (prisms_.empty()) return;
  glm::vec2 lo(std::numeric_limits<float>::max()), hi(-std::numeric_limits<float>::max());
  for (const Prism& p : prisms_) {
    lo = glm::min(lo, p.lo);
    hi = glm::max(hi, p.hi);
  }
  const glm::vec2 extent = hi - lo;
  cell_ = std::max({2.0f, extent.x / 1024.0f, extent.y / 1024.0f});
  gridMin_ = lo;
  gridX_ = std::max(1, static_cast<int>(std::ceil(extent.x / cell_)) + 1);
  gridZ_ = std::max(1, static_cast<int>(std::ceil(extent.y / cell_)) + 1);
  // Flat cell lists of compact broad-phase entries (counting sort): the
  // probe loop touches only these until a box test passes.
  const size_t cellCount = static_cast<size_t>(gridX_) * gridZ_;
  cellStart_.assign(cellCount + 1, 0);
  const auto range = [&](const Prism& p, int* x0, int* x1, int* z0, int* z1) {
    *x0 = std::max(0, static_cast<int>((p.lo.x - gridMin_.x) / cell_));
    *x1 = std::min(gridX_ - 1, static_cast<int>((p.hi.x - gridMin_.x) / cell_));
    *z0 = std::max(0, static_cast<int>((p.lo.y - gridMin_.y) / cell_));
    *z1 = std::min(gridZ_ - 1, static_cast<int>((p.hi.y - gridMin_.y) / cell_));
  };
  for (const Prism& p : prisms_) {
    int x0, x1, z0, z1;
    range(p, &x0, &x1, &z0, &z1);
    for (int z = z0; z <= z1; ++z) {
      for (int x = x0; x <= x1; ++x) ++cellStart_[static_cast<size_t>(z) * gridX_ + x + 1];
    }
  }
  for (size_t c = 0; c < cellCount; ++c) cellStart_[c + 1] += cellStart_[c];
  entries_.resize(cellStart_[cellCount]);
  std::vector<uint32_t> fill(cellStart_.begin(), cellStart_.end() - 1);
  for (size_t i = 0; i < prisms_.size(); ++i) {
    const Prism& p = prisms_[i];
    int x0, x1, z0, z1;
    range(p, &x0, &x1, &z0, &z1);
    const Entry entry{p.lo.x, p.lo.y, p.hi.x, p.hi.y, p.y0, p.y1, static_cast<int>(i),
                      p.id, p.building};
    for (int z = z0; z <= z1; ++z) {
      for (int x = x0; x <= x1; ++x) entries_[fill[static_cast<size_t>(z) * gridX_ + x]++] = entry;
    }
  }
}

void BevelOccluders::Add(Prism prism, uint32_t source) {
  if (prism.polygon.size() < 3 || prism.y1 <= prism.y0) return;
  prism.lo = glm::vec2(std::numeric_limits<float>::max());
  prism.hi = glm::vec2(-std::numeric_limits<float>::max());
  for (const glm::vec2& p : prism.polygon) {
    prism.lo = glm::min(prism.lo, p);
    prism.hi = glm::max(prism.hi, p);
  }
  // Content hash (FNV-1a) for BevelChanges::Between.
  uint64_t hash = 1469598103934665603ull;
  const auto mix = [&hash](const void* data, size_t size) {
    const unsigned char* bytes = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; ++i) {
      hash ^= bytes[i];
      hash *= 1099511628211ull;
    }
  };
  mix(prism.polygon.data(), prism.polygon.size() * sizeof(glm::vec2));
  mix(prism.profile.data(), prism.profile.size() * sizeof(glm::vec2));
  const float ys[2] = {prism.y0, prism.y1};
  mix(ys, sizeof(ys));
  mix(&prism.plane, sizeof(prism.plane));
  mix(&prism.depth, sizeof(prism.depth));
  for (const BevelNiche& n : prism.niches) {
    const float niche[5] = {n.u0, n.u1, n.y0, n.y1, n.depth};
    mix(niche, sizeof(niche));
    mix(&n.a, sizeof(n.a));
  }
  const int ids[2] = {prism.id, prism.building};
  mix(ids, sizeof(ids));
  sources_[source] = Source{hash, glm::vec3(prism.lo.x, prism.y0, prism.lo.y),
                            glm::vec3(prism.hi.x, prism.y1, prism.hi.y)};
  prisms_.push_back(std::move(prism));
}

BevelChanges BevelChanges::Between(const BevelOccluders& before, const BevelOccluders& after) {
  BevelChanges changes;
  if (!before.built_) return All();
  const tactics::HeightField& g0 = before.ground_;
  const tactics::HeightField& g1 = after.ground_;
  if (g0.nx != g1.nx || g0.nz != g1.nz || g0.minX != g1.minX || g0.minZ != g1.minZ ||
      g0.step != g1.step || g0.heights != g1.heights) {
    return All();
  }
  for (const auto& [key, now] : after.sources_) {
    const auto old = before.sources_.find(key);
    if (old != before.sources_.end() && old->second.hash == now.hash) continue;
    changes.boxes.emplace_back(now.lo, now.hi);
    if (old != before.sources_.end()) changes.boxes.emplace_back(old->second.lo, old->second.hi);
  }
  for (const auto& [key, old] : before.sources_) {
    if (!after.sources_.count(key)) changes.boxes.emplace_back(old.lo, old.hi);
  }
  if (changes.boxes.size() > 4096) return All();
  return changes;
}

void BevelChanges::Merge(const BevelChanges& other) {
  all = all || other.all;
  if (all) {
    boxes.clear();
    return;
  }
  boxes.insert(boxes.end(), other.boxes.begin(), other.boxes.end());
}

bool BevelChanges::Touches(const glm::vec3& lo, const glm::vec3& hi, float margin) const {
  if (all) return true;
  for (const auto& [blo, bhi] : boxes) {
    if (lo.x - margin <= bhi.x && hi.x + margin >= blo.x && lo.y - margin <= bhi.y &&
        hi.y + margin >= blo.y && lo.z - margin <= bhi.z && hi.z + margin >= blo.z) {
      return true;
    }
  }
  return false;
}

bool BevelOccluders::Inside(const Prism& prism, const glm::vec3& p) const {
  if (p.y <= prism.y0 || p.y >= prism.y1) return false;
  const glm::vec2 xz(p.x, p.z);
  if (xz.x <= prism.lo.x || xz.x >= prism.hi.x || xz.y <= prism.lo.y || xz.y >= prism.hi.y) {
    return false;
  }
  if (!InPolygon(prism.polygon, xz)) return false;
  if (!prism.profile.empty() &&
      !InPolygon(prism.profile, glm::vec2(glm::dot(xz - prism.origin, prism.dir), p.y))) {
    return false;
  }
  if (prism.depth > 0.0f) {
    const float top = prism.plane.x * p.x + prism.plane.y * p.z + prism.plane.z;
    if (p.y >= top || p.y <= top - prism.depth) return false;
  }
  for (const BevelNiche& n : prism.niches) {
    const float u = glm::dot(xz - n.a, n.dir);
    const float depth = -glm::dot(xz - n.a, glm::vec2(n.dir.y, -n.dir.x));
    if (u > n.u0 && u < n.u1 && p.y > n.y0 && p.y < n.y1 && depth < n.depth) return false;
  }
  return true;
}

std::pair<const BevelOccluders::Entry*, const BevelOccluders::Entry*> BevelOccluders::Cell(
    const glm::vec3& p) const {
  if (cellStart_.empty()) return {nullptr, nullptr};
  const int x = static_cast<int>(std::floor((p.x - gridMin_.x) / cell_));
  const int z = static_cast<int>(std::floor((p.z - gridMin_.y) / cell_));
  if (x < 0 || z < 0 || x >= gridX_ || z >= gridZ_) return {nullptr, nullptr};
  const size_t c = static_cast<size_t>(z) * gridX_ + x;
  return {entries_.data() + cellStart_[c], entries_.data() + cellStart_[c + 1]};
}

void BevelOccluders::Gather(const glm::vec3& lo, const glm::vec3& hi, int self,
                            int excludeBuilding, std::vector<int>* out) const {
  out->clear();
  if (cellStart_.empty()) return;
  const int x0 = std::max(0, static_cast<int>(std::floor((lo.x - gridMin_.x) / cell_)));
  const int x1 = std::min(gridX_ - 1, static_cast<int>(std::floor((hi.x - gridMin_.x) / cell_)));
  const int z0 = std::max(0, static_cast<int>(std::floor((lo.z - gridMin_.y) / cell_)));
  const int z1 = std::min(gridZ_ - 1, static_cast<int>(std::floor((hi.z - gridMin_.y) / cell_)));
  for (int z = z0; z <= z1; ++z) {
    for (int x = x0; x <= x1; ++x) {
      const size_t c = static_cast<size_t>(z) * gridX_ + x;
      for (uint32_t k = cellStart_[c]; k < cellStart_[c + 1]; ++k) {
        const Entry& e = entries_[k];
        if (hi.y <= e.y0 || lo.y >= e.y1 || hi.x <= e.x0 || lo.x >= e.x1 || hi.z <= e.z0 ||
            lo.z >= e.z1) {
          continue;
        }
        if (e.id != kNoSolid && e.id == self) continue;
        if (excludeBuilding >= 0 && e.building == excludeBuilding) continue;
        out->push_back(e.prism);
      }
    }
  }
  if (x1 > x0 || z1 > z0) {
    std::sort(out->begin(), out->end());
    out->erase(std::unique(out->begin(), out->end()), out->end());
  }
}

bool BevelOccluders::CoveredBy(const glm::vec3& p, const std::vector<int>& candidates) const {
  const float groundY = flatGround_ ? 0.0f : ground_.HeightAt(p.x, p.z);
  if (underground_ && p.y < groundY) return true;
  for (const int i : candidates) {
    if (Inside(prisms_[i], p)) return true;
  }
  return false;
}

bool BevelOccluders::Covered(const glm::vec3& p, int self, int excludeBuilding) const {
  const float groundY = flatGround_ ? 0.0f : ground_.HeightAt(p.x, p.z);
  if (underground_ && p.y < groundY) return true;
  const auto [begin, end] = Cell(p);
  for (const Entry* e = begin; e != end; ++e) {
    if (p.y <= e->y0 || p.y >= e->y1 || p.x <= e->x0 || p.x >= e->x1 || p.z <= e->z0 ||
        p.z >= e->z1) {
      continue;
    }
    if (e->id != kNoSolid && e->id == self) continue;
    if (excludeBuilding >= 0 && e->building == excludeBuilding) continue;
    if (Inside(prisms_[e->prism], p)) return true;
  }
  return false;
}

bool BevelOccluders::Continuation(const BevelFace& face, const BevelEdge& edge,
                                  const BevelFace& side, int self, int excludeBuilding,
                                  glm::vec3* normal, float* halfWidth) const {
  const glm::vec3 mid = 0.5f * (edge.a + edge.b);
  const glm::vec3 dir = glm::normalize(edge.b - edge.a);
  // Only neighbours whose box touches the edge itself can share it.
  std::vector<int> candidates;
  Gather(glm::min(edge.a, edge.b) - glm::vec3(0.01f), glm::max(edge.a, edge.b) + glm::vec3(0.01f),
         self, excludeBuilding, &candidates);
  for (const int i : candidates) {
    const Prism& prism = prisms_[i];
    if (prism.id == kNoSolid) continue;
    const BevelBlock& block = BlockOf(static_cast<size_t>(i));
    for (const BevelFace& h : block.faces) {
      // The neighbour's face pressed against `side`, back to back.
      if (glm::dot(h.normal, side.normal) > -0.99f ||
          std::fabs(glm::dot(h.normal, mid) - h.offset) > 0.01f) {
        continue;
      }
      for (const BevelEdge& o : h.edges) {
        if (o.adjacentFace < 0) continue;
        const glm::vec3 od = o.b - o.a;
        const float len = glm::length(od);
        if (len < 1e-5f || glm::length(glm::cross(dir, od / len)) > 2e-3f) continue;
        if (SegmentDistance(mid, mid, o.a, o.b) > 2e-3f) continue;
        const BevelFace& next = block.faces[o.adjacentFace];
        *normal = next.normal;
        *halfWidth = next.edges[o.adjacentEdge].halfWidth;
        (void)face;
        return true;
      }
    }
  }
  return false;
}

// Where along the probe line p0 -> p1 (t in [0, 1]) coverage by the
// `candidates` (or the ground) may change: every crossing of a candidate's
// boundary. Between two breaks a single point test stands for the stretch.
void BevelOccluders::Breaks(const glm::vec3& p0, const glm::vec3& p1,
                            const std::vector<int>& candidates, std::vector<float>* out) const {
  const glm::vec3 d = p1 - p0;
  // The t where the linear function f0 + t * (f1 - f0) crosses zero.
  const auto root = [out](float f0, float f1) {
    if ((f0 < 0.0f) != (f1 < 0.0f) && f0 != f1) out->push_back(f0 / (f0 - f1));
  };
  // Crossings of the 2D path q0 -> q1 with the closed polygon `poly`.
  const auto crossings = [&](const std::vector<glm::vec2>& poly, glm::vec2 q0, glm::vec2 q1) {
    const glm::vec2 r = q1 - q0;
    for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
      const glm::vec2 a = poly[j], s = poly[i] - poly[j];
      const float den = r.x * s.y - r.y * s.x;
      if (std::fabs(den) < 1e-9f) continue;
      const glm::vec2 w = a - q0;
      const float t = (w.x * s.y - w.y * s.x) / den;
      const float u = (w.x * r.y - w.y * r.x) / den;
      if (t > 0.0f && t < 1.0f && u >= -1e-4f && u <= 1.0f + 1e-4f) out->push_back(t);
    }
  };
  const glm::vec2 a(p0.x, p0.z), b(p1.x, p1.z);
  for (const int i : candidates) {
    const Prism& prism = prisms_[i];
    root(p0.y - prism.y0, p1.y - prism.y0);
    root(p0.y - prism.y1, p1.y - prism.y1);
    crossings(prism.polygon, a, b);
    if (!prism.profile.empty()) {
      crossings(prism.profile, glm::vec2(glm::dot(a - prism.origin, prism.dir), p0.y),
                glm::vec2(glm::dot(b - prism.origin, prism.dir), p1.y));
    }
    if (prism.depth > 0.0f) {
      const auto top = [&](const glm::vec3& p) {
        return prism.plane.x * p.x + prism.plane.y * p.z + prism.plane.z - p.y;
      };
      root(top(p0), top(p1));
      root(top(p0) - prism.depth, top(p1) - prism.depth);
    }
    for (const BevelNiche& n : prism.niches) {
      const glm::vec2 out2(n.dir.y, -n.dir.x);
      const float u0 = glm::dot(a - n.a, n.dir), u1 = glm::dot(b - n.a, n.dir);
      const float e0 = -glm::dot(a - n.a, out2), e1 = -glm::dot(b - n.a, out2);
      root(u0 - n.u0, u1 - n.u0);
      root(u0 - n.u1, u1 - n.u1);
      root(p0.y - n.y0, p1.y - n.y0);
      root(p0.y - n.y1, p1.y - n.y1);
      root(e0 - n.depth, e1 - n.depth);
    }
  }
  if (!underground_) return;
  if (flatGround_) {
    root(p0.y, p1.y);
    return;
  }
  // The heightfield bends between its samples: where the line crosses it
  // between two of them, the crossing is found on that chord.
  const float g0 = ground_.HeightAt(p0.x, p0.z), g1 = ground_.HeightAt(p1.x, p1.z);
  if (std::min(p0.y - g0, p1.y - g1) > 0.5f) return;
  const int n = std::clamp(static_cast<int>(glm::length(d) / std::max(ground_.step, 0.05f)) + 1,
                           1, 256);
  float before = p0.y - g0;
  for (int k = 1; k <= n; ++k) {
    const glm::vec3 p = p0 + d * (static_cast<float>(k) / n);
    const float here = p.y - ground_.HeightAt(p.x, p.z);
    if ((before < 0.0f) != (here < 0.0f)) {
      out->push_back((k - 1 + before / (before - here)) / n);
    }
    before = here;
  }
}

void BevelOccluders::Classify(BevelBlock* block, int self, int excludeBuilding) const {
  // A stretch of edge shorter than this is noise (a neighbour's corner
  // grazing the probes): it takes the state of the stretch beside it.
  constexpr float kMinRun = 0.05f;
  std::vector<BevelFace>& faces = block->faces;
  // Per face edge, its stretches along a -> b (t in [0, 1]) and whether the
  // space just outside the face itself (`own`) and outside the face across
  // (`across`) is covered there. The probes are symmetric, so each shared
  // edge is probed once and both of its sides read the result.
  struct Run {
    float t0, t1;
    bool own, across;
  };
  std::vector<size_t> first(faces.size());
  size_t total = 0;
  for (size_t f = 0; f < faces.size(); ++f) {
    first[f] = total;
    total += faces[f].edges.size();
  }
  std::vector<std::vector<Run>> runs(total);
  std::vector<char> probed(total, 0);
  std::vector<int> candidates;
  std::vector<float> breaks;
  // Segment edges for the open stretches of partly covered edges, added
  // once every edge is classified (the loops hold references).
  std::vector<std::pair<size_t, BevelEdge>> added;
  for (size_t f = 0; f < faces.size(); ++f) {
    for (size_t k = 0; k < faces[f].edges.size(); ++k) {
      BevelEdge& e = faces[f].edges[k];
      if (!e.exposed || e.adjacentFace < 0) continue;
      const BevelFace& face = faces[f];
      const BevelFace& other = faces[e.adjacentFace];
      const BevelEdge& back = other.edges[e.adjacentEdge];
      const size_t slot = first[f] + k;
      if (!probed[slot]) {
        const float inF = std::min(kProbeIn, e.halfWidth);
        const float inG = std::min(kProbeIn, back.halfWidth);
        const glm::vec3 offF = kProbeOut * face.normal + inF * e.inward;
        const glm::vec3 offG = kProbeOut * other.normal + inG * back.inward;
        // One broad-phase pass over the box of all the edge's probes.
        const glm::vec3 lo = glm::min(glm::min(e.a, e.b) + glm::min(offF, offG),
                                      glm::min(e.a, e.b) + glm::min(glm::min(offF, offG), 0.0f));
        const glm::vec3 hi = glm::max(glm::max(e.a, e.b) + glm::max(offF, offG),
                                      glm::max(e.a, e.b) + glm::max(glm::max(offF, offG), 0.0f));
        Gather(lo, hi, self, excludeBuilding, &candidates);
        breaks.assign({0.0f, 1.0f});
        Breaks(e.a + offF, e.b + offF, candidates, &breaks);
        Breaks(e.a + offG, e.b + offG, candidates, &breaks);
        std::sort(breaks.begin(), breaks.end());
        // Flush neighbours share their boundaries: probe each stretch once.
        breaks.erase(std::unique(breaks.begin(), breaks.end(),
                                 [](float x, float y) { return y - x < 1e-5f; }),
                     breaks.end());
        if (breaks.back() < 1.0f) breaks.back() = 1.0f;
        std::vector<Run> r;
        const float len = glm::distance(e.a, e.b);
        for (size_t i = 0; i + 1 < breaks.size(); ++i) {
          const float t0 = breaks[i], t1 = breaks[i + 1];
          if ((t1 - t0) * len < 1e-4f) continue;
          const glm::vec3 p = e.a + (e.b - e.a) * (0.5f * (t0 + t1));
          const Run run{t0, t1, CoveredBy(p + offF, candidates), CoveredBy(p + offG, candidates)};
          if (!r.empty() && r.back().own == run.own && r.back().across == run.across) {
            r.back().t1 = t1;
          } else {
            r.push_back(run);
          }
        }
        // Fold slivers into the stretch beside them, then merge again.
        for (size_t i = 0; r.size() > 1 && i < r.size();) {
          if ((r[i].t1 - r[i].t0) * len >= kMinRun) {
            ++i;
            continue;
          }
          const size_t into = i == 0 ? 1 : i - 1;
          r[into].t0 = std::min(r[into].t0, r[i].t0);
          r[into].t1 = std::max(r[into].t1, r[i].t1);
          r.erase(r.begin() + static_cast<long>(i));
          for (size_t j = 1; j < r.size();) {
            if (r[j].own == r[j - 1].own && r[j].across == r[j - 1].across) {
              r[j - 1].t1 = r[j].t1;
              r.erase(r.begin() + static_cast<long>(j));
            } else {
              ++j;
            }
          }
          i = 0;
        }
        const size_t backSlot = first[e.adjacentFace] + e.adjacentEdge;
        std::vector<Run> swapped = r;
        for (Run& run : swapped) std::swap(run.own, run.across);
        runs[slot] = std::move(r);
        runs[backSlot] = std::move(swapped);
        probed[slot] = probed[backSlot] = 1;
      }
      const std::vector<Run>& r = runs[slot];
      if (r.size() == 1 && !r[0].own && !r[0].across) continue;  // Open: a true edge.
      e.exposed = false;
      for (const Run& run : r) {
        BevelEdge piece = e;
        piece.a = e.a + (e.b - e.a) * run.t0;
        piece.b = e.a + (e.b - e.a) * run.t1;
        piece.adjacentFace = piece.adjacentEdge = -1;
        piece.segment = true;
        piece.exposed = true;
        if (run.own || run.across) {
          // This face is open but the one across is buried: does the
          // surface turn a convex corner onto a neighbour sharing the edge?
          glm::vec3 next;
          float nextHalf = 0.0f;
          if (run.own ||
              !Continuation(face, piece, other, self, excludeBuilding, &next, &nextHalf) ||
              glm::dot(next, face.normal) >= 0.999f || glm::dot(next, e.inward) >= -0.01f) {
            continue;
          }
          piece.adjacent = next;
          piece.cap = 0.95f * std::min(e.halfWidth, nextHalf);
        }
        if (r.size() == 1) {
          // All of it turns onto the neighbour: the edge itself, whole.
          e.exposed = true;
          e.adjacent = piece.adjacent;
          e.cap = piece.cap;
        } else {
          added.emplace_back(f, piece);
        }
      }
    }
  }
  for (const auto& [f, piece] : added) faces[f].edges.push_back(piece);
}

const BevelBlock* BevelOccluders::SolidBlock(int id) const {
  const auto found = solidPrism_.find(id);
  if (found == solidPrism_.end()) return nullptr;
  return &BlockOf(found->second);
}

const BevelBlock& BevelOccluders::BlockOf(size_t prism) const {
  if (!blockBuilt_[prism]) {
    // The prism carries everything BevelBlockFor reads.
    const Prism& p = prisms_[prism];
    tactics::Obstacle o;
    o.footprint = p.polygon;
    o.bounds.min.y = p.y0;
    o.bounds.max.y = p.y1;
    o.profile = p.profile;
    blocks_[prism] = BevelBlockFor(o);
    blockBuilt_[prism] = 1;
  }
  return blocks_[prism];
}

BevelSelection SelectBevelEdges(const BevelBlock& block, const glm::vec3& a, const glm::vec3& b,
                                const glm::vec3& c, const glm::vec3& normal) {
  BevelSelection sel;
  const glm::vec3 centroid = (a + b + c) / 3.0f;
  // The nearest plane facing the same way: trim stands proud of trim by as
  // little as a centimetre.
  float best = 0.02f;
  for (size_t f = 0; f < block.faces.size(); ++f) {
    const BevelFace& face = block.faces[f];
    const float off = std::fabs(glm::dot(face.normal, centroid) - face.offset);
    if (off < best && glm::dot(face.normal, normal) > 0.99f) {
      best = off;
      sel.face = static_cast<int>(f);
    }
  }
  if (sel.face < 0) return sel;
  const BevelFace& face = block.faces[sel.face];
  // The four nearest exposed edges, by insertion (no allocation).
  float bestD[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  int count = 0;
  for (size_t k = 0; k < face.edges.size(); ++k) {
    const BevelEdge& e = face.edges[k];
    if (!e.exposed || Snorm8(e.cap / kBevelMaxRadius) <= 0) continue;
    // Broad phase: a face can hold many short edges.
    const glm::vec3 lo = glm::min(glm::min(a, b), c) - glm::vec3(kBevelMaxRadius);
    const glm::vec3 hi = glm::max(glm::max(a, b), c) + glm::vec3(kBevelMaxRadius);
    if (glm::any(glm::greaterThan(glm::min(e.a, e.b), hi)) ||
        glm::any(glm::lessThan(glm::max(e.a, e.b), lo))) {
      continue;
    }
    if (e.segment) {
      // Only surface on the edge's own side: past the line the shader would
      // read a negative distance as the edge itself.
      if (std::min({glm::dot(a - e.a, e.inward), glm::dot(b - e.a, e.inward),
                    glm::dot(c - e.a, e.inward)}) < -3e-3f) {
        continue;
      }
      const glm::vec3 along = e.b - e.a;
      const float len = glm::length(along);
      const float ta = glm::dot(a - e.a, along) / len, tb = glm::dot(b - e.a, along) / len,
                  tc = glm::dot(c - e.a, along) / len;
      if (std::min(std::max({ta, tb, tc}), len) - std::max(std::min({ta, tb, tc}), 0.0f) < 2e-3f) {
        continue;
      }
    }
    const float d = std::min({SegmentDistance(a, b, e.a, e.b), SegmentDistance(b, c, e.a, e.b),
                              SegmentDistance(c, a, e.a, e.b)});
    if (d >= kBevelMaxRadius + 1e-3f) continue;
    int at = count < 4 ? count : 4;
    while (at > 0 && bestD[at - 1] > d) --at;
    if (at >= 4) continue;
    for (int j = std::min(count, 3); j > at; --j) {
      bestD[j] = bestD[j - 1];
      sel.edge[j] = sel.edge[j - 1];
    }
    bestD[at] = d;
    sel.edge[at] = static_cast<int>(k);
    count = std::min(count + 1, 4);
  }
  // Canonical order, so triangles of one face sharing vertices agree.
  std::sort(sel.edge, sel.edge + 4, [](int x, int y) {
    return (x < 0 ? std::numeric_limits<int>::max() : x) <
           (y < 0 ? std::numeric_limits<int>::max() : y);
  });
  return sel;
}

BevelVertex BevelVertexFor(const BevelBlock& block, const BevelSelection& selection,
                           const glm::vec3& pos) {
  BevelVertex v;
  if (selection.face < 0) return v;
  const BevelFace& face = block.faces[selection.face];
  for (int i = 0; i < 4; ++i) {
    if (selection.edge[i] < 0) continue;
    const BevelEdge& e = face.edges[selection.edge[i]];
    v.distance[i] = glm::dot(pos - e.a, e.inward);
    v.edge[i][0] = Snorm8(e.adjacent.x);
    v.edge[i][1] = Snorm8(e.adjacent.y);
    v.edge[i][2] = Snorm8(e.adjacent.z);
    v.edge[i][3] = Snorm8(e.cap / kBevelMaxRadius);
  }
  return v;
}

void AddNicheEdges(BevelBlock* block, const std::vector<BevelNiche>& niches, int obstacle) {
  for (const BevelNiche& n : niches) {
    if (n.obstacle != obstacle) continue;
    const glm::vec3 right(n.dir.x, 0.0f, n.dir.y), up(0.0f, 1.0f, 0.0f);
    const glm::vec3 out(n.dir.y, 0.0f, -n.dir.x);
    const glm::vec3 origin(n.a.x, 0.0f, n.a.y);
    const auto at = [&](float u, float y) { return origin + right * u + up * y; };
    for (BevelFace& face : block->faces) {
      if (glm::dot(face.normal, out) < 0.999f ||
          std::fabs(glm::dot(face.normal, at(n.u0, n.y0)) - face.offset) > 0.01f) {
        continue;
      }
      const auto add = [&](glm::vec3 a, glm::vec3 b, glm::vec3 inward, glm::vec3 reveal,
                           float room) {
        BevelEdge e;
        e.a = a;
        e.b = b;
        e.inward = inward;
        e.adjacent = reveal;
        e.halfWidth = std::min(0.5f * n.depth, room);
        e.cap = 0.95f * e.halfWidth;
        e.segment = true;
        face.edges.push_back(e);
      };
      const float w = 0.5f * (n.u1 - n.u0), h = 0.5f * (n.y1 - n.y0);
      add(at(n.u0, n.y0), at(n.u0, n.y1), -right, right, w);
      add(at(n.u1, n.y0), at(n.u1, n.y1), right, -right, w);
      add(at(n.u0, n.y1), at(n.u1, n.y1), up, -up, h);
      add(at(n.u0, n.y0), at(n.u1, n.y0), -up, up, h);
      break;
    }
  }
}

namespace {

// A triangle edge: the half plane of surface leaving a line.
struct Wing {
  glm::vec3 p, q;
  glm::vec3 normal, inward;
  float width = 0.0f;  // The triangle's reach from the line.
  bool context = false;
};

struct Span {
  float t0, t1;
  int wing;
};

struct Line {
  glm::vec3 origin, dir;
  std::vector<Span> spans;
};

uint64_t CellKey(int x, int y, int z) {
  return (static_cast<uint64_t>(x & 0x1fffff) << 42) | (static_cast<uint64_t>(y & 0x1fffff) << 21) |
         static_cast<uint64_t>(z & 0x1fffff);
}

// Every wing grouped by the line it lies on (within a few millimetres).
std::vector<Line> Lines(const std::vector<Wing>& wings) {
  constexpr float kCell = 2.0f, kOff = 3e-3f;
  std::vector<int> order(wings.size());
  std::vector<float> lengths(wings.size());
  for (size_t i = 0; i < wings.size(); ++i) {
    order[i] = static_cast<int>(i);
    lengths[i] = glm::distance(wings[i].p, wings[i].q);
  }
  // Longest first, so each line's direction comes from its best edge.
  std::stable_sort(order.begin(), order.end(),
                   [&](int a, int b) { return lengths[a] > lengths[b]; });
  std::vector<Line> lines;
  std::unordered_map<uint64_t, std::vector<int>> cells;
  std::vector<uint64_t> keys;
  std::vector<int> parent, member(wings.size());
  const auto find = [&](int l) {
    while (parent[l] != l) l = parent[l] = parent[parent[l]];
    return l;
  };
  for (const int i : order) {
    const Wing& w = wings[i];
    const float len = lengths[i];
    const glm::vec3 dir = (w.q - w.p) / len;
    keys.clear();
    const int steps = static_cast<int>(len / (0.5f * kCell)) + 1;
    for (int s = 0; s <= steps; ++s) {
      const glm::vec3 c = glm::floor((w.p + (w.q - w.p) * (static_cast<float>(s) / steps)) / kCell);
      const uint64_t key =
          CellKey(static_cast<int>(c.x), static_cast<int>(c.y), static_cast<int>(c.z));
      if (keys.empty() || keys.back() != key) keys.push_back(key);
    }
    const auto on = [&](const Line& l) {
      return glm::length(glm::cross(dir, l.dir)) < 0.02f &&
             glm::length(glm::cross(w.p - l.origin, l.dir)) < kOff &&
             glm::length(glm::cross(w.q - l.origin, l.dir)) < kOff;
    };
    // Every group this edge lies on is one line: join them (two edges met
    // before anything connected them start separate groups).
    int found = -1;
    for (const uint64_t key : keys) {
      const auto cell = cells.find(key);
      if (cell == cells.end()) continue;
      for (const int l : cell->second) {
        if (!on(lines[l])) continue;
        const int r = find(l);
        if (found < 0 || found == r) {
          found = r;
          continue;
        }
        // The older group keeps its line: it came from a longer edge.
        parent[std::max(found, r)] = std::min(found, r);
        found = std::min(found, r);
      }
    }
    if (found < 0) {
      found = static_cast<int>(lines.size());
      lines.push_back({w.p, dir, {}});
      parent.push_back(found);
    }
    member[i] = found;
    for (const uint64_t key : keys) {
      std::vector<int>& in = cells[key];
      if (std::find(in.begin(), in.end(), found) == in.end()) in.push_back(found);
    }
  }
  for (size_t i = 0; i < wings.size(); ++i) {
    const Wing& w = wings[i];
    Line& line = lines[find(member[i])];
    const float a = glm::dot(w.p - line.origin, line.dir), b = glm::dot(w.q - line.origin, line.dir);
    line.spans.push_back({std::min(a, b), std::max(a, b), static_cast<int>(i)});
  }
  lines.erase(std::remove_if(lines.begin(), lines.end(),
                             [](const Line& l) { return l.spans.empty(); }),
              lines.end());
  return lines;
}

}  // namespace

BevelBlock BevelBlockFromTriangles(const std::vector<BevelTriangle>& triangles,
                                   const BevelOccluders* world, const BevelOccluders* local,
                                   const std::vector<BevelTriangle>& context) {
  std::vector<Wing> wings;
  wings.reserve(3 * (triangles.size() + context.size()));
  const auto addWings = [&](const std::vector<BevelTriangle>& list, bool isContext) {
    for (const BevelTriangle& t : list) {
      if (glm::length(glm::cross(t.b - t.a, t.c - t.a)) < 1e-6f) continue;
      const glm::vec3 v[3] = {t.a, t.b, t.c};
      for (int k = 0; k < 3; ++k) {
        const glm::vec3 p = v[k], q = v[(k + 1) % 3], r = v[(k + 2) % 3];
        const float len = glm::distance(p, q);
        if (len < 2e-3f) continue;
        const glm::vec3 dir = (q - p) / len;
        const glm::vec3 off = (r - p) - dir * glm::dot(r - p, dir);
        const float width = glm::length(off);
        if (width < 1e-4f) continue;
        wings.push_back({p, q, t.normal, off / width, width, isContext});
      }
    }
  };
  addWings(triangles, false);
  addWings(context, true);

  BevelBlock block;
  const auto faceFor = [&](const glm::vec3& normal, const glm::vec3& point) -> int {
    const float offset = glm::dot(normal, point);
    for (size_t f = 0; f < block.faces.size(); ++f) {
      if (glm::dot(block.faces[f].normal, normal) > 0.9999f &&
          std::fabs(block.faces[f].offset - offset) < 0.005f) {
        return static_cast<int>(f);
      }
    }
    BevelFace face;
    face.normal = normal;
    face.offset = offset;
    block.faces.push_back(std::move(face));
    return static_cast<int>(block.faces.size() - 1);
  };
  const auto covered = [&](const glm::vec3& p) {
    return (world && world->Covered(p)) || (local && local->Covered(p));
  };

  struct Found {
    float t0, t1;
    BevelEdge edge;
    glm::vec3 normal;
  };
  std::vector<float> cuts;
  std::vector<Wing> here;
  std::vector<Found> found;
  for (const Line& line : Lines(wings)) {
    cuts.clear();
    for (const Span& s : line.spans) {
      cuts.push_back(s.t0);
      cuts.push_back(s.t1);
    }
    std::sort(cuts.begin(), cuts.end());
    found.clear();
    float previous = cuts.front();
    for (const float cut : cuts) {
      if (cut - previous < 2e-3f) continue;
      const float t0 = previous, t1 = cut, mid = 0.5f * (t0 + t1);
      previous = cut;
      here.clear();
      for (const Span& s : line.spans) {
        if (s.t0 > mid || s.t1 < mid) continue;
        const Wing& w = wings[s.wing];
        bool merged = false;
        for (Wing& h : here) {
          if (glm::dot(h.normal, w.normal) > 0.999f && glm::dot(h.inward, w.inward) > 0.999f) {
            h.width = std::max(h.width, w.width);
            h.context = h.context && w.context;
            merged = true;
            break;
          }
        }
        if (!merged) here.push_back(w);
      }
      if (here.size() < 2) continue;
      // Surface on both sides of the line in one plane: a flush joint.
      std::vector<char> flat(here.size(), 0);
      for (size_t i = 0; i < here.size(); ++i) {
        for (size_t j = i + 1; j < here.size(); ++j) {
          if (glm::dot(here[i].normal, here[j].normal) > 0.999f &&
              glm::dot(here[i].inward, here[j].inward) < -0.999f) {
            flat[i] = flat[j] = 1;
          }
        }
      }
      const glm::vec3 a = line.origin + line.dir * t0, b = line.origin + line.dir * t1;
      for (size_t i = 0; i < here.size(); ++i) {
        const Wing& w = here[i];
        if (flat[i] || w.context) continue;
        for (size_t j = 0; j < here.size(); ++j) {
          const Wing& v = here[j];
          // A convex corner: each face falls away behind the other.
          if (j == i || glm::dot(v.normal, w.inward) > -0.01f ||
              glm::dot(w.normal, v.inward) > -0.01f) {
            continue;
          }
          const float halfW = 0.5f * w.width, halfV = 0.5f * v.width;
          const glm::vec3 offW = kProbeOut * w.normal + std::min(kProbeIn, halfW) * w.inward;
          const glm::vec3 offV = kProbeOut * v.normal + std::min(kProbeIn, halfV) * v.inward;
          int buried = 0;
          constexpr int kProbes = static_cast<int>(sizeof(kProbeAlong) / sizeof(kProbeAlong[0]));
          for (const float t : kProbeAlong) {
            const glm::vec3 p = a + (b - a) * t;
            if (covered(p + offW) || covered(p + offV)) ++buried;
            if (2 * buried >= kProbes) break;
          }
          if (2 * buried >= kProbes) continue;
          BevelEdge e;
          e.a = a;
          e.b = b;
          e.inward = w.inward;
          e.adjacent = v.normal;
          e.halfWidth = halfW;
          e.cap = 0.95f * std::min(halfW, halfV);
          e.segment = true;
          found.push_back({t0, t1, e, w.normal});
          break;
        }
      }
    }
    // Rejoin the pieces other faces' corners split an edge into.
    for (size_t i = 0; i < found.size(); ++i) {
      Found& e = found[i];
      if (e.t1 < e.t0) continue;  // Merged already.
      for (size_t j = i + 1; j < found.size(); ++j) {
        Found& n = found[j];
        if (n.t1 < n.t0 || std::fabs(n.t0 - e.t1) > 3e-3f ||
            glm::dot(n.normal, e.normal) < 0.999f ||
            glm::dot(n.edge.inward, e.edge.inward) < 0.999f ||
            glm::dot(n.edge.adjacent, e.edge.adjacent) < 0.999f) {
          continue;
        }
        e.t1 = n.t1;
        e.edge.b = n.edge.b;
        e.edge.halfWidth = std::max(e.edge.halfWidth, n.edge.halfWidth);
        e.edge.cap = std::max(e.edge.cap, n.edge.cap);
        n.t1 = n.t0 - 1.0f;
      }
      const int f = faceFor(e.normal, e.edge.a);
      block.faces[f].edges.push_back(e.edge);
    }
  }
  return block;
}

}  // namespace gfx
