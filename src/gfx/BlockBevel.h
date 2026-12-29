#pragma once

// Soft block-edge bevel, per true edge (issue #507, follow-up to #448).
//
// The lit shader turns a block's normal toward the adjacent face within the
// bevel radius of an edge, so corners catch light softly while the geometry
// stays a hard prism. #448 did this on each obstacle's own box, which
// chamfered every seam between flush blocks and skipped every piece whose
// footprint was not a rectangle. Here the edges are classified on the CPU
// at mesh build instead:
//
//  * BevelBlockFor lists the faces and edges of an obstacle's convex solid
//    exactly as the renderer draws it (bounds box, any convex footprint
//    prism, fractured wall pieces with a torn profile).
//  * BevelOccluders::Classify marks an edge covered when, just outside
//    either of its two faces next to the edge, there is another solid (or
//    the ground): a coplanar neighbour continuing the surface, a block
//    resting on the face, or a taller block forming an inside corner. Only
//    exposed (convex, visible) edges keep their bevel; concave edges are
//    left hard. Where the side face is buried against a neighbour that
//    shares the edge (mitered roof wraps and facade corners), the merged
//    surface turns onto the neighbour's face: the edge bevels toward that
//    face if the turn is convex, and stays hard if it is coplanar (a seam).
//  * StampBevel writes, per vertex, the signed in-face distance to (up to)
//    the four exposed edges nearest its triangle plus each edge's adjacent
//    face normal and radius cap. Distances are affine over a face, so they
//    interpolate exactly and the shader needs no per-block frame.
//
// GL-free so the classification is unit-testable headless.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

#include <glm/glm.hpp>

#include "game/Types.h"

namespace tactics {
struct Scene;
}

namespace gfx {

// The renderer clamps the bevel radius slider to this (SceneRenderer); edge
// caps are encoded relative to it.
constexpr float kBevelMaxRadius = 0.25f;

// Per-vertex bevel data (vertex attribute locations 5..9). `distance[i]` is
// the signed distance (world metres, positive inside the face) from the
// vertex to edge i's line; `edge[i]` = the face across the edge's outward
// normal (xyz, snorm8) and its radius cap (w, snorm8 of cap /
// kBevelMaxRadius). An all-zero edge slot is unused, so the default
// (all-zero) vertex keeps hard edges.
struct BevelVertex {
  glm::vec4 distance{0.0f};
  int8_t edge[4][4] = {};
};
static_assert(sizeof(BevelVertex) == 32, "BevelVertex is uploaded as-is");

struct BevelEdge {
  glm::vec3 a{0.0f}, b{0.0f};  // Endpoints (loop[k] -> loop[k + 1]).
  glm::vec3 inward{0.0f};      // Unit, in the face plane, perpendicular to a->b, into the face.
  glm::vec3 adjacent{0.0f};    // Outward normal of the face across the edge.
  int adjacentFace = -1;
  int adjacentEdge = -1;
  float halfWidth = 0.0f;  // Half the face's width measured from the edge.
  float cap = 0.0f;        // Largest radius the edge takes (thin faces cap it).
  bool exposed = true;
};

struct BevelFace {
  glm::vec3 normal{0.0f};  // Outward unit normal.
  float offset = 0.0f;     // Plane: dot(normal, p) == offset.
  std::vector<glm::vec3> loop;
  std::vector<BevelEdge> edges;  // edges[k] runs loop[k] -> loop[k + 1].
};

struct BevelBlock {
  std::vector<BevelFace> faces;
  bool Empty() const { return faces.empty(); }
  int ExposedEdgeCount() const;
};

// The convex solid of `obstacle` as drawn (AppendBox / AppendPolygonPrism /
// AppendProfilePiece), every edge exposed. Empty for degenerate input.
BevelBlock BevelBlockFor(const tactics::Obstacle& obstacle);
// The same for a massing detail's prism (AppendMassingDetail). Details with
// a sloped `top` (deck rails) get no block.
BevelBlock BevelBlockFor(const tactics::MassingDetail& detail);

class BevelOccluders;

// Where two occluder sets differ, for re-classifying only the blocks near a
// world change (a blast rebuilds the meshes; probing every edge of a dense
// city again would be a visible hitch).
struct BevelChanges {
  bool all = false;
  std::vector<std::pair<glm::vec3, glm::vec3>> boxes;  // World AABBs.
  static BevelChanges All() {
    BevelChanges c;
    c.all = true;
    return c;
  }
  // Everything when `before` was never built (or the ground changed).
  static BevelChanges Between(const BevelOccluders& before, const BevelOccluders& after);
  void Merge(const BevelChanges& other);
  // Whether a block in [lo, hi] may classify differently: its probes reach
  // `margin` past its box.
  bool Touches(const glm::vec3& lo, const glm::vec3& hi, float margin = 0.3f) const;
};

// Everything that can cover a block's face: the drawn static obstacles,
// massing details (parapets, roof furniture, pier caps), flat walk-surface
// slabs, sidewalk slabs and the ground heightfield.
class BevelOccluders {
 public:
  // Solid ids name the block being classified, so it never covers itself:
  // an obstacle's is its index in Scene::obstacles, a massing detail's
  // MassingId(index); kNoSolid for none.
  static constexpr int kNoSolid = -1;
  static int MassingId(size_t massingIndex) { return -2 - static_cast<int>(massingIndex); }

  BevelOccluders() = default;
  explicit BevelOccluders(const tactics::Scene& scene);
  // True when `p` lies inside an occluder other than solid `self` and the
  // pieces of building `excludeBuilding` (-1: none), or underground.
  bool Covered(const glm::vec3& p, int self = -1, int excludeBuilding = -1) const;
  // The (unclassified) block of solid `id` as the occluders built it, to
  // copy instead of rebuilding; nullptr when the solid is not an occluder.
  const BevelBlock* SolidBlock(int id) const;
  // Clears `exposed` on every edge of `block` a neighbour covers.
  void Classify(BevelBlock* block, int self = -1, int excludeBuilding = -1) const;

 private:
  struct Prism {
    std::vector<glm::vec2> polygon;  // XZ, any simple polygon.
    float y0 = 0.0f, y1 = 0.0f;
    glm::vec2 lo{0.0f}, hi{0.0f};  // XZ bounds.
    int id = kNoSolid;  // Solid id (see MassingId), kNoSolid for slabs.
    int building = -1;
    // Fractured wall piece: the (u, y) silhouette along `origin` + u * `dir`.
    std::vector<glm::vec2> profile;
    glm::vec2 origin{0.0f}, dir{0.0f};
  };
  friend struct BevelChanges;
  static constexpr uint32_t kObstacleSource = 0u << 28, kMassingSource = 1u << 28,
                            kSurfaceSource = 2u << 28, kSidewalkSource = 3u << 28;
  struct Source {
    uint64_t hash = 0;
    glm::vec3 lo{0.0f}, hi{0.0f};
  };
  void Add(Prism prism, uint32_t source);
  bool Inside(const Prism& prism, const glm::vec3& p) const;
  // Broad phase: a prism's boxes, copied into every grid cell it touches.
  struct Entry {
    float x0, z0, x1, z1, y0, y1;
    int prism, id, building;
  };
  std::pair<const Entry*, const Entry*> Cell(const glm::vec3& p) const;
  // Prisms (indices, deduplicated) whose box overlaps [lo, hi], minus the
  // excluded ones; then the point test against just those.
  void Gather(const glm::vec3& lo, const glm::vec3& hi, int self, int excludeBuilding,
              std::vector<int>* out) const;
  bool CoveredBy(const glm::vec3& p, const std::vector<int>& candidates) const;
  // The face of a neighbour sharing `edge` (of face `face`) that continues
  // the surface past it, when `side` (the face across) is buried against
  // that neighbour: its outward normal and half width from the edge.
  bool Continuation(const BevelFace& face, const BevelEdge& edge, const BevelFace& side,
                    int self, int excludeBuilding, glm::vec3* normal,
                    float* halfWidth) const;
  std::vector<Prism> prisms_;
  // Per prism, the solid's block, built on first use (Continuation and
  // SolidBlock); single-threaded by design.
  const BevelBlock& BlockOf(size_t prism) const;
  mutable std::vector<BevelBlock> blocks_;
  mutable std::vector<char> blockBuilt_;
  std::unordered_map<int, size_t> solidPrism_;  // Solid id -> prism index.
  std::vector<uint32_t> cellStart_;  // Per cell, into entries_ (+1 sentinel).
  std::vector<Entry> entries_;
  glm::vec2 gridMin_{0.0f};
  int gridX_ = 0, gridZ_ = 0;
  float cell_ = 4.0f;
  std::unordered_map<uint32_t, Source> sources_;  // By scene item, for BevelChanges.
  bool built_ = false;
  tactics::HeightField ground_;
  bool flatGround_ = true;  // No heightfield: ground is y = 0, but only under the map.
};

// Which face and edges a triangle's vertices carry (see StampBevel).
struct BevelSelection {
  int face = -1;
  int edge[4] = {-1, -1, -1, -1};
  bool operator==(const BevelSelection& o) const {
    return face == o.face && edge[0] == o.edge[0] && edge[1] == o.edge[1] &&
           edge[2] == o.edge[2] && edge[3] == o.edge[3];
  }
};

// The block face triangle (a, b, c) with flat normal `normal` lies on, and
// its up to four nearest exposed edges within kBevelMaxRadius.
BevelSelection SelectBevelEdges(const BevelBlock& block, const glm::vec3& a, const glm::vec3& b,
                                const glm::vec3& c, const glm::vec3& normal);
BevelVertex BevelVertexFor(const BevelBlock& block, const BevelSelection& selection,
                           const glm::vec3& pos);

// Fills `out` (grown, zero-filled, to the vertex count) for the triangles
// indices[firstIndex..] belonging to `block`. A vertex shared by triangles
// that need different edges is duplicated (appended to `vertices`, its
// indices rewritten), so call this before anything else derives per-vertex
// arrays from the new vertices. `Vertex` needs `pos` and `normal`.
template <class Vertex, class Index>
void StampBevel(const BevelBlock& block, size_t firstIndex, std::vector<Vertex>* vertices,
                std::vector<Index>* indices, std::vector<BevelVertex>* out) {
  out->resize(vertices->size());
  if (block.Empty() || firstIndex >= indices->size()) return;
  // The block's vertices are one contiguous run: track them by offset.
  Index base = (*indices)[firstIndex];
  for (size_t t = firstIndex; t < indices->size(); ++t) base = std::min(base, (*indices)[t]);
  std::vector<BevelSelection> assigned;
  std::vector<char> seen;
  const auto slot = [&](Index index) -> size_t {
    const size_t k = static_cast<size_t>(index - base);
    if (k >= seen.size()) {
      seen.resize(k + 1, 0);
      assigned.resize(k + 1);
    }
    return k;
  };
  for (size_t t = firstIndex; t + 2 < indices->size(); t += 3) {
    const Vertex& v0 = (*vertices)[(*indices)[t]];
    const Vertex& v1 = (*vertices)[(*indices)[t + 1]];
    const Vertex& v2 = (*vertices)[(*indices)[t + 2]];
    const BevelSelection sel = SelectBevelEdges(block, v0.pos, v1.pos, v2.pos, v0.normal);
    for (size_t k = 0; k < 3; ++k) {
      Index index = (*indices)[t + k];
      size_t s = slot(index);
      if (!seen[s]) {
        seen[s] = 1;
        assigned[s] = sel;
      } else if (!(assigned[s] == sel)) {
        const Vertex copy = (*vertices)[index];
        index = static_cast<Index>(vertices->size());
        vertices->push_back(copy);
        out->emplace_back();
        (*indices)[t + k] = index;
        s = slot(index);
        seen[s] = 1;
        assigned[s] = sel;
      } else {
        continue;
      }
      (*out)[index] = BevelVertexFor(block, sel, (*vertices)[index].pos);
    }
  }
}

}  // namespace gfx
