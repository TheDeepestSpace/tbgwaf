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
// Probes along each edge; the edge stays bevelled when most are uncovered.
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

BevelOccluders::BevelOccluders(const tactics::Scene& scene) : ground_(scene.ground) {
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
    const size_t before = prisms_.size();
    Add(std::move(prism), kObstacleSource | static_cast<uint32_t>(i));
    if (prisms_.size() > before) solidPrism_[prisms_.back().id] = prisms_.size() - 1;
  }
  for (size_t i = 0; i < scene.massing.size(); ++i) {
    const tactics::MassingDetail& d = scene.massing[i];
    if (d.dead || d.footprint.size() < 3 || d.y1 <= d.y0) continue;
    Prism prism;
    if (d.top.size() == d.footprint.size() && d.top.size() >= 3 && d.depth > 0.0f) {
      // A sloped deck rail: its sight prism is conservative, so it only
      // covers, never bevels.
      prism.polygon = d.footprint;
      prism.y0 = d.y0;
      prism.y1 = d.y1;
      prism.building = d.building;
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
    if (s.dead || s.climbProxy || s.vertices.size() < 3) continue;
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
  if (p.y < groundY) return true;
  for (const int i : candidates) {
    if (Inside(prisms_[i], p)) return true;
  }
  return false;
}

bool BevelOccluders::Covered(const glm::vec3& p, int self, int excludeBuilding) const {
  const float groundY = flatGround_ ? 0.0f : ground_.HeightAt(p.x, p.z);
  if (p.y < groundY) return true;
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

void BevelOccluders::Classify(BevelBlock* block, int self, int excludeBuilding) const {
  constexpr int kProbes = static_cast<int>(sizeof(kProbeAlong) / sizeof(kProbeAlong[0]));
  std::vector<BevelFace>& faces = block->faces;
  // Covered probe counts per face edge: outside the face itself, outside
  // the face across, and either. The probes are symmetric, so each shared
  // edge is probed once and both of its sides read the result.
  struct Counts {
    int own = -1, across = -1, any = -1;
  };
  // Flat, indexed by first[face] + edge.
  std::vector<size_t> first(faces.size());
  size_t total = 0;
  std::vector<int> candidates;
  for (size_t f = 0; f < faces.size(); ++f) {
    first[f] = total;
    total += faces[f].edges.size();
  }
  std::vector<Counts> counts(total);
  for (size_t f = 0; f < faces.size(); ++f) {
    for (size_t k = 0; k < faces[f].edges.size(); ++k) {
      BevelEdge& e = faces[f].edges[k];
      if (!e.exposed) continue;
      const BevelFace& face = faces[f];
      const BevelFace& other = faces[e.adjacentFace];
      const BevelEdge& back = other.edges[e.adjacentEdge];
      Counts c = counts[first[f] + k];
      if (c.any < 0) {
        const float inF = std::min(kProbeIn, e.halfWidth);
        const float inG = std::min(kProbeIn, back.halfWidth);
        c = Counts{0, 0, 0};
        const glm::vec3 offF = kProbeOut * face.normal + inF * e.inward;
        const glm::vec3 offG = kProbeOut * other.normal + inG * back.inward;
        // One broad-phase pass over the box of all the edge's probes.
        const glm::vec3 lo = glm::min(glm::min(e.a, e.b) + glm::min(offF, offG),
                                      glm::min(e.a, e.b) + glm::min(glm::min(offF, offG), 0.0f));
        const glm::vec3 hi = glm::max(glm::max(e.a, e.b) + glm::max(offF, offG),
                                      glm::max(e.a, e.b) + glm::max(glm::max(offF, offG), 0.0f));
        Gather(lo, hi, self, excludeBuilding, &candidates);
        int probed = 0;
        for (const float t : kProbeAlong) {
          const glm::vec3 p = e.a + (e.b - e.a) * t;
          const bool f0 = CoveredBy(p + offF, candidates);
          const bool g0 = CoveredBy(p + offG, candidates);
          c.own += f0 ? 1 : 0;
          c.across += g0 ? 1 : 0;
          c.any += f0 || g0 ? 1 : 0;
          // Most edges are plainly open: a majority of open probes decides.
          if (++probed * 2 > kProbes && c.any == 0) break;
        }
        counts[first[f] + k] = c;
        counts[first[e.adjacentFace] + e.adjacentEdge] = Counts{c.across, c.own, c.any};
      }
      if (2 * c.any < kProbes) continue;  // Mostly open: a true edge.
      e.exposed = false;
      if (2 * c.own >= kProbes || 2 * c.across < kProbes) continue;
      // This face is open but the one across is buried: does the surface
      // turn a convex corner onto a neighbour sharing the edge?
      glm::vec3 next;
      float nextHalf = 0.0f;
      if (Continuation(face, e, other, self, excludeBuilding, &next, &nextHalf) &&
          glm::dot(next, face.normal) < 0.999f && glm::dot(next, e.inward) < -0.01f) {
        e.exposed = true;
        e.adjacent = next;
        e.cap = 0.95f * std::min(e.halfWidth, nextHalf);
      }
    }
  }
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
  float best = 0.99f;
  for (size_t f = 0; f < block.faces.size(); ++f) {
    const BevelFace& face = block.faces[f];
    const float align = glm::dot(face.normal, normal);
    if (align > best && std::fabs(glm::dot(face.normal, centroid) - face.offset) < 0.02f) {
      best = align;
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

}  // namespace gfx
