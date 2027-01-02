// Headless tests for the soft-bevel edge classification (issue #507):
// only true, visible block edges keep a bevel; seams between flush blocks,
// edges a neighbour covers and inside corners stay hard, for every
// footprint shape the buildings use. glm + game types only; no GL.

#include <cstring>
#include <cmath>
#include <cstdio>
#include <vector>

#include "game/Scene.h"
#include "gfx/BlockBevel.h"
#include "gfx/BlockGeometry.h"

namespace {

int g_failures = 0;

#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures; \
    } \
  } while (0)

tactics::Obstacle Box(glm::vec3 lo, glm::vec3 hi) {
  tactics::Obstacle o;
  o.bounds.min = lo;
  o.bounds.max = hi;
  return o;
}

tactics::Obstacle Prism(std::vector<glm::vec2> footprint, float y0, float y1) {
  tactics::Obstacle o;
  o.footprint = std::move(footprint);
  glm::vec2 lo(1e9f), hi(-1e9f);
  for (const glm::vec2& p : o.footprint) {
    lo = glm::min(lo, p);
    hi = glm::max(hi, p);
  }
  o.bounds.min = glm::vec3(lo.x, y0, lo.y);
  o.bounds.max = glm::vec3(hi.x, y1, hi.y);
  return o;
}

// The edge of `block` whose midpoint is nearest `p` (and its two faces'
// normals), to address edges by where they are.
// The edge of `block` with midpoint `p`, as seen from the face with
// normal `faceNormal` (any face when zero). With no face given, the edge
// counts as exposed when either of its two faces bevels it.
std::vector<const gfx::BevelEdge*> EdgesAt(const gfx::BevelBlock& block, glm::vec3 p,
                                           glm::vec3 faceNormal = glm::vec3(0.0f)) {
  std::vector<const gfx::BevelEdge*> found;
  for (const gfx::BevelFace& f : block.faces) {
    if (glm::length(faceNormal) > 0.5f && glm::dot(f.normal, faceNormal) < 0.999f) continue;
    for (const gfx::BevelEdge& e : f.edges) {
      if (glm::distance(0.5f * (e.a + e.b), p) < 1e-3f) found.push_back(&e);
    }
  }
  return found;
}

bool Exposed(const gfx::BevelBlock& block, glm::vec3 midpoint,
             glm::vec3 faceNormal = glm::vec3(0.0f)) {
  const auto edges = EdgesAt(block, midpoint, faceNormal);
  CHECK(!edges.empty());
  for (const gfx::BevelEdge* e : edges) {
    if (e->exposed) return true;
  }
  return false;
}

std::vector<gfx::BevelBlock> Classified(const tactics::Scene& scene) {
  const gfx::BevelOccluders occluders(scene);
  std::vector<gfx::BevelBlock> blocks;
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    blocks.push_back(gfx::BevelBlockFor(scene.obstacles[i]));
    occluders.Classify(&blocks.back(), static_cast<int>(i));
  }
  return blocks;
}

// Two flush blocks forming one 4 m wall (0.3 thick, 3 tall): the seam at
// x = 2 is not bevelled, the outer ends and the long top edges are.
void TestFlushWallSeam() {
  tactics::Scene scene;
  scene.obstacles.push_back(Box({0, 0, 0}, {2, 3, 0.3f}));
  scene.obstacles.push_back(Box({2, 0, 0}, {4, 3, 0.3f}));
  const auto blocks = Classified(scene);
  const gfx::BevelBlock& a = blocks[0];
  const gfx::BevelBlock& b = blocks[1];
  // Seam: the edges of the shared x = 2 faces.
  CHECK(!Exposed(a, {2, 3, 0.15f}));    // Top of the seam.
  CHECK(!Exposed(a, {2, 1.5f, 0}));     // Front vertical seam edge.
  CHECK(!Exposed(a, {2, 1.5f, 0.3f}));  // Back vertical seam edge.
  CHECK(!Exposed(b, {2, 3, 0.15f}));
  CHECK(!Exposed(b, {2, 1.5f, 0}));
  // True edges: the wall's outer ends and its long top edges.
  CHECK(Exposed(a, {0, 1.5f, 0}));
  CHECK(Exposed(a, {0, 3, 0.15f}));
  CHECK(Exposed(a, {1, 3, 0}));
  CHECK(Exposed(a, {1, 3, 0.3f}));
  CHECK(Exposed(b, {4, 1.5f, 0.3f}));
  CHECK(Exposed(b, {3, 3, 0}));
  // Standing on the ground: the base edges are buried, not bevelled.
  CHECK(!Exposed(a, {1, 0, 0}));
  CHECK(!Exposed(a, {0, 0, 0.15f}));
}

// A wraparound roof: walls under a 10x10 slab, with four mitered
// (trapezoid footprint) parapet pieces flush with the slab's outer faces.
void TestWraparoundRoofParapet() {
  tactics::Scene scene;
  const float t = 0.3f, h0 = 3.0f, h1 = 3.3f, h2 = 4.2f;
  // Walls (indices 0..3), overlapping at the corners like the generator's.
  scene.obstacles.push_back(Box({0, 0, 0}, {10, h0, t}));
  scene.obstacles.push_back(Box({0, 0, 10 - t}, {10, h0, 10}));
  scene.obstacles.push_back(Box({0, 0, 0}, {t, h0, 10}));
  scene.obstacles.push_back(Box({10 - t, 0, 0}, {10, h0, 10}));
  // Roof slab (4).
  scene.obstacles.push_back(Box({0, h0, 0}, {10, h1, 10}));
  // Parapet pieces (5..8), mitered at 45 degrees; footprints CCW as the
  // renderer's prisms expect (outward side normal = (e.y, 0, -e.x)).
  scene.obstacles.push_back(Prism({{0, 0}, {10, 0}, {10 - t, t}, {t, t}}, h1, h2));  // South.
  scene.obstacles.push_back(Prism({{10, 0}, {10, 10}, {10 - t, 10 - t}, {10 - t, t}}, h1, h2));
  scene.obstacles.push_back(Prism({{10, 10}, {0, 10}, {t, 10 - t}, {10 - t, 10 - t}}, h1, h2));
  scene.obstacles.push_back(Prism({{0, 10}, {0, 0}, {t, t}, {t, 10 - t}}, h1, h2));  // West.
  const auto blocks = Classified(scene);
  for (int i = 5; i <= 8; ++i) {
    CHECK(!blocks[i].Empty());  // Non-rectangular pieces get a solid too.
  }
  const gfx::BevelBlock& slab = blocks[4];
  const gfx::BevelBlock& south = blocks[5];
  // The parapet's outer top rim is the roof's true silhouette: bevelled,
  // as is its inner top edge (toward the roof).
  CHECK(Exposed(south, {5, h2, 0}));
  CHECK(Exposed(south, {5, h2, t}));
  // Its outer face continues the slab's face: no bevel at its base.
  CHECK(!Exposed(south, {5, h1, 0}));
  // The mitered joint to the next parapet piece is a seam.
  CHECK(!Exposed(south, {0.5f * t, h2, 0.5f * t}));
  CHECK(!Exposed(south, {10 - 0.5f * t, h2, 0.5f * t}));
  // The outer corner of the wrap is where the south and west pieces' outer
  // faces meet across the miter: each piece's outer face bevels toward the
  // other's (the miter faces themselves are buried).
  const glm::vec3 corner(0, 0.5f * (h1 + h2), 0);
  CHECK(Exposed(south, corner, {0, 0, -1}));
  const auto turn = EdgesAt(south, corner, {0, 0, -1});
  CHECK(!turn.empty() && glm::dot(turn[0]->adjacent, glm::vec3(-1, 0, 0)) > 0.99f);
  CHECK(!Exposed(south, corner, glm::normalize(glm::vec3(-1, 0, 1))));  // The miter face.
  CHECK(Exposed(blocks[8], corner, {-1, 0, 0}));
  // The inner corner of the wrap (on the roof side) is concave: hard.
  CHECK(!Exposed(south, {t, 0.5f * (h1 + h2), t}, {0, 0, 1}));
  // The parapet's inner base meets the roof top: an inside corner, hard.
  CHECK(!Exposed(south, {5, h1, t}));
  // Slab: its outer top rim is covered by the parapet, its outer base by
  // the walls (both faces continue), so neither is bevelled.
  CHECK(!Exposed(slab, {5, h1, 0}));
  CHECK(!Exposed(slab, {5, h0, 0}));
  // Wall tops under the slab are covered too.
  CHECK(!Exposed(blocks[0], {5, h0, 0}));
  // Without the parapet the slab's rim is the silhouette and bevels.
  tactics::Scene bare = scene;
  bare.obstacles.resize(5);
  const auto bareBlocks = Classified(bare);
  CHECK(Exposed(bareBlocks[4], {5, h1, 0}));
  CHECK(Exposed(bareBlocks[4], {10, h1, 5}));
  CHECK(Exposed(bareBlocks[4], {10, 0.5f * (h0 + h1), 0}));  // Slab corner.
  CHECK(!Exposed(bareBlocks[4], {5, h0, 0}));
  // Wall corners: the outer vertical corner edge of the overlapping walls.
  CHECK(Exposed(blocks[0], {0, 0.5f * h0, 0}));
}

// The generator's wraparound roof: the parapets are massing details
// (mitered trapezoids) standing on the roof slab obstacle.
void TestMassingParapetWrap() {
  tactics::Scene scene;
  const float t = 0.3f, h0 = 3.0f, h1 = 3.9f;
  scene.obstacles.push_back(Box({0, 0, 0}, {8, h0, 6}));  // Building body + roof slab.
  const auto parapet = [&](std::vector<glm::vec2> footprint) {
    tactics::MassingDetail d;
    d.kind = tactics::MassingDetail::Kind::Parapet;
    d.footprint = std::move(footprint);
    d.y0 = h0;
    d.y1 = h1;
    scene.massing.push_back(d);
  };
  parapet({{0, 0}, {8, 0}, {8 - t, t}, {t, t}});
  parapet({{8, 0}, {8, 6}, {8 - t, 6 - t}, {8 - t, t}});
  parapet({{8, 6}, {0, 6}, {t, 6 - t}, {8 - t, 6 - t}});
  parapet({{0, 6}, {0, 0}, {t, t}, {t, 6 - t}});
  const gfx::BevelOccluders occluders(scene);
  gfx::BevelBlock body = gfx::BevelBlockFor(scene.obstacles[0]);
  occluders.Classify(&body, 0);
  std::vector<gfx::BevelBlock> rim;
  for (size_t i = 0; i < scene.massing.size(); ++i) {
    rim.push_back(gfx::BevelBlockFor(scene.massing[i]));
    occluders.Classify(&rim.back(), gfx::BevelOccluders::MassingId(i));
  }
  // The body's roof rim is under the parapet: its face continues up.
  CHECK(!Exposed(body, {4, h0, 0}));
  CHECK(!Exposed(body, {8, h0, 3}));
  // The building's vertical corner stays a true edge.
  CHECK(Exposed(body, {8, 0.5f * h0, 0}));
  // Parapet: outer and inner top edges bevel, its base does not (outer:
  // continues the wall; inner: an inside corner with the roof).
  CHECK(Exposed(rim[0], {4, h1, 0}));
  CHECK(Exposed(rim[0], {4, h1, t}));
  CHECK(!Exposed(rim[0], {4, h0, 0}));
  CHECK(!Exposed(rim[0], {4, h0, t}));
  // The wrap's outer corner bevels across the miter onto the next piece.
  const glm::vec3 corner(8, 0.5f * (h0 + h1), 0);
  CHECK(Exposed(rim[0], corner, {0, 0, -1}));
  CHECK(Exposed(rim[1], corner, {1, 0, 0}));
  // The mitered joint's top edge is a seam.
  CHECK(!Exposed(rim[0], {8 - 0.5f * t, h1, 0.5f * t}));
}

// A lone pentagon prism (more than four cap edges) and a triangular wedge:
// every top and vertical edge is exposed, the stamped vertices carry the
// edges near them, and a cap triangle needing different edges than its
// neighbour gets its own vertices.
void TestNonRectangularFootprints() {
  tactics::Scene scene;
  std::vector<glm::vec2> pentagon;
  for (int i = 0; i < 5; ++i) {
    const float a = 6.2831853f * static_cast<float>(i) / 5.0f;  // Footprint order, as the boxes'.
    pentagon.emplace_back(10.0f + 2.0f * std::cos(a), 2.0f * std::sin(a));
  }
  scene.obstacles.push_back(Prism(pentagon, 0.0f, 2.0f));
  scene.obstacles.push_back(Prism({{0, 0}, {3, 0}, {0, 3}}, 0.0f, 1.0f));
  // Orientation sanity: the prism's side normals point outward.
  const auto blocks = Classified(scene);
  for (const gfx::BevelBlock& block : blocks) {
    CHECK(!block.Empty());
    for (const gfx::BevelFace& f : block.faces) {
      for (const gfx::BevelEdge& e : f.edges) {
        const bool bottom = std::fabs(e.a.y) < 1e-4f && std::fabs(e.b.y) < 1e-4f;
        CHECK(e.exposed == !bottom);
        CHECK(e.adjacentFace >= 0);
        if (!bottom) CHECK(e.cap > 0.2f);
      }
    }
  }
  // Stamp the pentagon's top cap as AppendPolygonPrism draws it (a fan
  // from the centroid), skipping the centre vertices below.
  struct V {
    glm::vec3 pos, normal;
  };
  std::vector<V> vertices;
  std::vector<unsigned> indices;
  for (size_t i = 0; i < pentagon.size(); ++i) {
    const unsigned base = static_cast<unsigned>(vertices.size());
    const glm::vec2 p = pentagon[i], q = pentagon[(i + 1) % pentagon.size()];
    vertices.push_back({{10.0f, 2.0f, 0.0f}, {0, 1, 0}});
    vertices.push_back({{p.x, 2.0f, p.y}, {0, 1, 0}});
    vertices.push_back({{q.x, 2.0f, q.y}, {0, 1, 0}});
    indices.insert(indices.end(), {base, base + 1, base + 2});
  }
  std::vector<gfx::BevelVertex> bevel;
  gfx::StampBevel(blocks[0], 0, &vertices, &indices, &bevel);
  CHECK(bevel.size() == vertices.size());
  int atEdge = 0;
  int corners = 0;
  for (size_t v = 0; v < vertices.size(); ++v) {
    if (v % 3 == 0) continue;  // The centre: 1.6 m from every edge, beyond any radius.
    ++corners;
    // Every cap corner vertex is a polygon corner: two edges pass through it at
    // distance 0, and their adjacent normals are horizontal (side faces).
    int zero = 0;
    for (int i = 0; i < 4; ++i) {
      if (bevel[v].edge[i][3] == 0) continue;
      CHECK(bevel[v].edge[i][1] == 0);
      if (std::fabs(bevel[v].distance[i]) < 1e-4f) ++zero;
    }
    CHECK(zero >= 2);
    atEdge += zero >= 2 ? 1 : 0;
  }
  CHECK(atEdge == corners);
}

// Inside corner: a 2 m block against the side of a 4 m block. The short
// block's top edge against the tall one is concave and stays hard; the tall
// block's face edges above the short block remain exposed.
void TestConcaveCornerStaysHard() {
  tactics::Scene scene;
  scene.obstacles.push_back(Box({0, 0, 0}, {2, 4, 2}));
  scene.obstacles.push_back(Box({2, 0, 0}, {4, 2, 2}));
  const auto blocks = Classified(scene);
  CHECK(!Exposed(blocks[1], {2, 2, 1}));  // Concave: low top meets the tall face.
  CHECK(Exposed(blocks[1], {4, 2, 1}));   // Its far top edge is a true edge.
  CHECK(Exposed(blocks[0], {2, 4, 1}));   // Tall block's top edge above it.
}

// Shared vertices between triangles of one face: a side quad drawn with
// four shared vertices stamps consistent data and needs no duplicates.
void TestStampSharedQuad() {
  tactics::Scene scene;
  scene.obstacles.push_back(Box({0, 0, 0}, {4, 3, 0.3f}));
  const auto blocks = Classified(scene);
  struct V {
    glm::vec3 pos, normal;
  };
  // Front face (z = 0, normal -Z) as AppendQuad-style shared vertices.
  std::vector<V> vertices = {{{0, 0, 0}, {0, 0, -1}},
                             {{4, 0, 0}, {0, 0, -1}},
                             {{4, 3, 0}, {0, 0, -1}},
                             {{0, 3, 0}, {0, 0, -1}}};
  std::vector<unsigned> indices = {0, 2, 1, 0, 3, 2};
  std::vector<gfx::BevelVertex> bevel;
  gfx::StampBevel(blocks[0], 0, &vertices, &indices, &bevel);
  CHECK(vertices.size() == 4);
  // Top-left corner vertex: distance 0 to the top and the left edge.
  int zero = 0, used = 0;
  for (int i = 0; i < 4; ++i) {
    if (bevel[3].edge[i][3] == 0) continue;
    ++used;
    if (std::fabs(bevel[3].distance[i]) < 1e-4f) ++zero;
  }
  CHECK(used == 3);  // Top, left and right; the bottom is buried.
  CHECK(zero == 2);
  // Geometry that is not on the block (a ground triangle) gets nothing.
  std::vector<V> ground = {{{0, 0, -1}, {0, 1, 0}}, {{1, 0, -1}, {0, 1, 0}},
                           {{0, 0, -2}, {0, 1, 0}}};
  std::vector<unsigned> groundIndices = {0, 1, 2};
  std::vector<gfx::BevelVertex> none;
  gfx::StampBevel(blocks[0], 0, &ground, &groundIndices, &none);
  for (const gfx::BevelVertex& v : none) {
    for (int i = 0; i < 4; ++i) CHECK(v.edge[i][3] == 0);
  }
}

// A fractured wall piece with a torn (u, y) profile keeps its bevel on the
// exposed edges instead of falling back to hard edges.
void TestProfilePiece() {
  tactics::Scene scene;
  tactics::Obstacle o = Prism({{0, 0}, {2, 0}, {2, 0.3f}, {0, 0.3f}}, 0.0f, 2.0f);
  // Footprint 0->1 runs +X; CCW from above means the wall's inside is +Z
  // here only if the outward normal of edge 0 is (e.y, 0, -e.x) = -Z. Good.
  o.profile = {{0, 0}, {2, 0}, {2, 1.2f}, {0.5f, 2.0f}, {0, 2.0f}};
  scene.obstacles.push_back(o);
  const auto blocks = Classified(scene);
  CHECK(!blocks[0].Empty());
  CHECK(blocks[0].ExposedEdgeCount() > 8);
  // The slanted torn edge on the front face is a true edge.
  CHECK(Exposed(blocks[0], {1.25f, 1.6f, 0.0f}));
}

// World changes re-classify only nearby blocks: removing one of two flush
// wall blocks marks the seam region changed (its neighbour's seam edges
// become true edges), while a far-away block keeps its classification.
void TestIncrementalChanges() {
  tactics::Scene scene;
  scene.obstacles.push_back(Box({0, 0, 0}, {2, 3, 0.3f}));
  scene.obstacles.push_back(Box({2, 0, 0}, {4, 3, 0.3f}));
  scene.obstacles.push_back(Box({40, 0, 40}, {42, 3, 42}));
  const gfx::BevelOccluders before(scene);
  CHECK(gfx::BevelChanges::Between(gfx::BevelOccluders(), before).all);
  CHECK(gfx::BevelChanges::Between(before, gfx::BevelOccluders(scene)).boxes.empty());
  tactics::Scene blasted = scene;
  blasted.obstacles[1].dead = true;
  const gfx::BevelOccluders after(blasted);
  const gfx::BevelChanges changes = gfx::BevelChanges::Between(before, after);
  CHECK(!changes.all);
  CHECK(changes.Touches(scene.obstacles[0].bounds.min, scene.obstacles[0].bounds.max));
  CHECK(!changes.Touches(scene.obstacles[2].bounds.min, scene.obstacles[2].bounds.max));
  gfx::BevelBlock a = gfx::BevelBlockFor(blasted.obstacles[0]);
  after.Classify(&a, 0);
  CHECK(Exposed(a, {2, 3, 0.15f}));  // The former seam is now the wall's end.
  CHECK(Exposed(a, {2, 1.5f, 0}));
}


// Whether the drawn geometry bevels at `p` on a face with normal `n`: some
// triangle there carries an edge toward `adjacent` (any face when zero)
// within 2 cm, as the shader would interpolate it. Checks that the face is
// drawn there at all.
bool Bevels(const gfx::LitVertices& vertices, const std::vector<GLuint>& indices,
            const std::vector<gfx::BevelVertex>& bevel, glm::vec3 p, glm::vec3 n,
            glm::vec3 adjacent = glm::vec3(0.0f)) {
  bool drawn = false, bevelled = false;
  for (size_t t = 0; t + 2 < indices.size(); t += 3) {
    const auto& a = vertices[indices[t]];
    const auto& b = vertices[indices[t + 1]];
    const auto& c = vertices[indices[t + 2]];
    if (glm::dot(a.normal, n) < 0.999f || std::fabs(glm::dot(p - a.pos, n)) > 1e-3f) continue;
    const glm::vec3 u = b.pos - a.pos, v = c.pos - a.pos, w = p - a.pos;
    const float uu = glm::dot(u, u), uv = glm::dot(u, v), vv = glm::dot(v, v);
    const float d = uu * vv - uv * uv;
    if (d < 1e-12f) continue;
    const float y = (vv * glm::dot(w, u) - uv * glm::dot(w, v)) / d;
    const float z = (uu * glm::dot(w, v) - uv * glm::dot(w, u)) / d;
    const float x = 1.0f - y - z;
    if (x < -1e-4f || y < -1e-4f || z < -1e-4f) continue;
    drawn = true;
    for (int i = 0; i < 4; ++i) {
      const gfx::BevelVertex& va = bevel[indices[t]];
      if (va.edge[i][3] <= 0) continue;
      const float dist = x * va.distance[i] + y * bevel[indices[t + 1]].distance[i] +
                         z * bevel[indices[t + 2]].distance[i];
      const glm::vec3 other =
          glm::vec3(va.edge[i][0], va.edge[i][1], va.edge[i][2]) / 127.0f;
      if (dist < 0.02f && dist > -0.02f &&
          (glm::length(adjacent) < 0.5f || glm::dot(other, adjacent) > 0.99f)) {
        bevelled = true;
      }
    }
  }
  if (!drawn) {
    std::fprintf(stderr, "nothing drawn at %g %g %g\n", p.x, p.y, p.z);
    ++g_failures;
  }
  return bevelled;
}

const glm::vec3 kUp(0, 1, 0), kDown(0, -1, 0), kFront(0, 0, -1), kEast(1, 0, 0), kWest(-1, 0, 0);

// A two-storey residential block, street front on z = 0 (facing -z): a door,
// a balcony window and a plain window with a sill, plus a window round the
// corner so the trim wraps it.
tactics::Scene Townhouse() {
  tactics::Scene scene;
  const std::vector<glm::vec2> footprint = {{0, 0}, {8, 0}, {8, 6}, {0, 6}};
  scene.obstacles.push_back(Prism(footprint, 0, 6));
  scene.obstacles[0].building = 0;
  tactics::Building b;
  b.kind = tactics::BuildingKind::Residential;
  b.obstacle = 0;
  b.frontageEdge = 0;
  b.exteriorSeed = 2;
  b.footprint = footprint;
  b.floorCount = 2;
  b.floors = {{0, 3}, {3, 6}};
  scene.buildings.push_back(b);
  const auto opening = [&](tactics::FacadeOpening::Kind kind, int edge, float u0, float u1,
                           float y0, float y1, int floor) {
    tactics::FacadeOpening o;
    o.kind = kind;
    o.building = 0;
    o.obstacle = 0;
    o.wallEdge = edge;
    o.u0 = u0;
    o.u1 = u1;
    o.y0 = y0;
    o.y1 = y1;
    o.floor = floor;
    scene.facadeOpenings.push_back(o);
  };
  using Kind = tactics::FacadeOpening::Kind;
  opening(Kind::Door, 0, 3.5f, 4.6f, 0.0f, 2.2f, 0);
  opening(Kind::Window, 0, 1.0f, 2.2f, 3.9f, 5.4f, 1);
  opening(Kind::Window, 0, 6.0f, 7.2f, 3.9f, 5.4f, 1);
  opening(Kind::Window, 1, 2.0f, 3.2f, 3.9f, 5.4f, 1);
  return scene;
}

gfx::FacadeGeometry Facade(const tactics::Scene& scene) {
  const gfx::BevelOccluders world(scene, gfx::RecessNiches(scene));
  gfx::FacadeGeometry out;
  gfx::BuildFacadeGeometry(scene, world, gfx::BevelChanges::All(), nullptr, &out);
  CHECK(out.bevel.size() == out.vertices.size());
  CHECK(out.materials.size() == out.vertices.size());
  return out;
}

#define BEVELS(g, ...) Bevels(g.vertices, g.indices, g.bevel, __VA_ARGS__)

// A rebuild that reuses cached buildings draws what a fresh one does.
void TestFacadeCache() {
  const tactics::Scene scene = Townhouse();
  const gfx::BevelOccluders world(scene, gfx::RecessNiches(scene));
  gfx::FacadeBevelCache cache;
  gfx::FacadeGeometry first, again;
  gfx::BuildFacadeGeometry(scene, world, gfx::BevelChanges::All(), &cache, &first);
  gfx::BuildFacadeGeometry(scene, world, gfx::BevelChanges(), &cache, &again);
  CHECK(!cache.empty());
  CHECK(again.indices == first.indices);
  CHECK(again.groups == first.groups);
  CHECK(again.firstDetail == first.firstDetail);
  CHECK(again.materials == first.materials);
  CHECK(again.vertices.size() == first.vertices.size());
  CHECK(again.bevel.size() == first.bevel.size());
  CHECK(std::memcmp(again.bevel.data(), first.bevel.data(),
                    first.bevel.size() * sizeof(gfx::BevelVertex)) == 0);
}

// Cornice and corner wrap.
void TestFacadeTrim() {
  const auto g = Facade(Townhouse());
  // The cornice (y 5.8 .. 6.01, 0.29 proud): both lips of its front.
  CHECK(BEVELS(g, {5, 6.009f, -0.29f}, kFront, kUp));
  CHECK(BEVELS(g, {5, 5.801f, -0.29f}, kFront, kDown));
  // Its mitred cap continues the front past the wall's end: a flush seam.
  CHECK(!BEVELS(g, {8, 5.9f, -0.29f}, kFront));
  // The wrap corner itself is the building's outer edge.
  CHECK(BEVELS(g, {8.289f, 5.9f, -0.29f}, kFront, kEast));
  // Where the cornice leaves the wall is an inside corner.
  CHECK(!BEVELS(g, {5, 6.01f, -0.005f}, kUp, kFront));
}

void TestBalcony() {
  const auto g = Facade(Townhouse());
  // Slab (top at 3, 0.95 proud), between two balusters.
  CHECK(BEVELS(g, {1.2f, 2.999f, -0.95f}, kFront, kUp));
  CHECK(BEVELS(g, {1.2f, 2.871f, -0.95f}, kFront, kDown));
  // Top rail: a bar with edges of its own.
  CHECK(BEVELS(g, {1.2f, 3.914f, -0.95f}, kFront, kUp));
  CHECK(BEVELS(g, {1.2f, 3.861f, -0.95f}, kFront, kDown));
  // The balusters stand just behind the lip: it runs on unbroken, and
  // their feet on the slab stay hard.
  CHECK(BEVELS(g, {1.0f, 2.999f, -0.95f}, kFront, kUp));
  CHECK(!BEVELS(g, {1.0f, 3.002f, -0.94f}, kFront, kDown));
  // Slab against the wall: inside corner.
  CHECK(!BEVELS(g, {1.6f, 3.0f, -0.005f}, kUp, kFront));
}

void TestWindowSillAndFrame() {
  const auto g = Facade(Townhouse());
  // Sill (top at 3.9, 0.14 proud).
  CHECK(BEVELS(g, {6.6f, 3.899f, -0.14f}, kFront, kUp));
  CHECK(BEVELS(g, {6.6f, 3.821f, -0.14f}, kFront, kDown));
  CHECK(!BEVELS(g, {6.6f, 3.82f, -0.005f}, kDown, kFront));
  // Frame (0.09 proud, 8 cm bars): outer and inner rims.
  CHECK(BEVELS(g, {6.001f, 4.6f, -0.09f}, kFront, kWest));
  // The stone lintel sits flush on the head of the frame.
  CHECK(!BEVELS(g, {6.6f, 5.399f, -0.09f}, kFront, kUp));
  CHECK(BEVELS(g, {6.6f, 5.321f, -0.09f}, kFront, kDown));
  // The mitred joint between two bars is one flat face.
  CHECK(!BEVELS(g, {6.04f, 5.36f, -0.09f}, kFront));
  // The frame standing on the wall: no bevel into the wall.
  CHECK(!BEVELS(g, {6.6f, 5.4f, -0.005f}, kUp, kFront));
}

// A recessed door: wall and reveal turn a true corner; the niche's inside
// corner stays hard.
void TestDoorReveal() {
  const tactics::Scene scene = Townhouse();
  const auto g = Facade(scene);
  CHECK(BEVELS(g, {3.5f, 1.1f, 0.005f}, kEast, kFront));
  CHECK(!BEVELS(g, {3.5f, 1.1f, 0.215f}, kEast));
  // The holed wall around it (as the renderer stamps the drawn walls).
  const auto niches = gfx::RecessNiches(scene);
  CHECK(niches.size() == 1);
  const auto holes = gfx::RecessHolesByObstacle(scene);
  gfx::LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<gfx::BevelVertex> bevel;
  gfx::AppendPolygonPrism(scene.obstacles[0], &vertices, &indices, &holes.at(0));
  const gfx::BevelOccluders world(scene, niches);
  gfx::BevelBlock wall = gfx::BevelBlockFor(scene.obstacles[0]);
  world.Classify(&wall, 0);
  gfx::AddNicheEdges(&wall, niches, 0);
  gfx::StampBevel(wall, 0, &vertices, &indices, &bevel);
  CHECK(Bevels(vertices, indices, bevel, {3.495f, 1.1f, 0}, kFront, kEast));
  CHECK(Bevels(vertices, indices, bevel, {4.605f, 1.1f, 0}, kFront, kWest));
  CHECK(Bevels(vertices, indices, bevel, {4.0f, 2.205f, 0}, kFront, kDown));
  // The pieces above and beside the hole meet flush.
  CHECK(!Bevels(vertices, indices, bevel, {3.5f, 4.0f, 0}, kFront));
  // The hole's edge does not run on past the hole.
  CHECK(!Bevels(vertices, indices, bevel, {3.495f, 4.0f, 0}, kFront, kEast));
}

tactics::WalkSurface Surface(std::vector<glm::vec3> vertices, std::vector<int> neighbors = {}) {
  tactics::WalkSurface s;
  s.vertices = std::move(vertices);
  s.neighbors = std::move(neighbors);
  return s;
}

// An overpass: two chained deck slabs, a ramp off the end and a pier.
void TestOverpassDeck() {
  tactics::Scene scene;
  scene.walkSurfaces.push_back(Surface({{0, 5, 0}, {0, 5, 3}, {4, 5, 3}, {4, 5, 0}}, {1}));
  scene.walkSurfaces.push_back(Surface({{4, 5, 0}, {4, 5, 3}, {8, 5, 3}, {8, 5, 0}}, {0, 2}));
  scene.walkSurfaces.push_back(Surface({{8, 5, 0}, {8, 5, 3}, {14, 3, 3}, {14, 3, 0}}, {1}));
  scene.obstacles.push_back(Box({1, 0, 1}, {2, 5 - tactics::kDeckThickness, 2}));  // Pier.
  const gfx::BevelOccluders world(scene);
  gfx::DeckGeometry g;
  gfx::BuildDeckGeometry(scene, world, &g);
  CHECK(g.bevel.size() == g.vertices.size());
  CHECK(g.blocks.size() == 3);
  // Outer edges of the deck, top and underside.
  CHECK(BEVELS(g, {2, 5, 0.005f}, kUp, kFront));
  CHECK(BEVELS(g, {2, 4.999f, 0}, kFront, kUp));
  CHECK(BEVELS(g, {6, 4.551f, 0}, kFront, kDown));
  // The joint between the two slabs is one surface.
  CHECK(!BEVELS(g, {4, 5, 1.5f}, kUp));
  CHECK(!BEVELS(g, {4, 4.8f, 0}, kFront));
  // The ramp's side edge bevels too.
  const glm::vec3 slope = glm::normalize(glm::vec3(2, 6, 0));
  CHECK(BEVELS(g, {11, 4, 0.005f}, slope, kFront));
  // The pier under the deck: corners yes, the joint with the deck no.
  const auto blocks = Classified(scene);
  CHECK(Exposed(blocks[0], {1, 0.5f * (5 - tactics::kDeckThickness), 1}));
  CHECK(!Exposed(blocks[0], {1.5f, 5 - tactics::kDeckThickness, 1}));
}

void TestStairSteps() {
  tactics::Scene scene;
  tactics::WalkSurface stair = Surface({{0, 0, 0}, {0, 0, 2}, {4, 3, 2}, {4, 3, 0}});
  stair.stair = true;
  scene.walkSurfaces.push_back(stair);
  const gfx::BevelOccluders world(scene);
  gfx::DeckGeometry g;
  gfx::BuildDeckGeometry(scene, world, &g);
  // 16 risers of 0.1875 over 4 m: the second tread is at y 0.375.
  CHECK(BEVELS(g, {0.255f, 0.375f, 1}, kUp, kWest));    // Nosing.
  CHECK(!BEVELS(g, {0.495f, 0.375f, 1}, kUp, kEast));   // Foot of the next riser.
}

// Sloped deck rails in two flush segments.
void TestSlopedRails() {
  tactics::Scene scene;
  for (const float x0 : {0.0f, 4.0f}) {
    tactics::MassingDetail rail;
    rail.kind = tactics::MassingDetail::Kind::DeckRail;
    const float y0 = 3 + 0.25f * x0, y1 = y0 + 1;
    rail.top = {{x0, y0, 0}, {x0, y0, 0.2f}, {x0 + 4, y1, 0.2f}, {x0 + 4, y1, 0}};
    rail.depth = 0.2f;
    for (const auto& v : rail.top) rail.footprint.emplace_back(v.x, v.z);
    rail.y0 = y0 - 0.2f;
    rail.y1 = y1;
    scene.massing.push_back(rail);
  }
  const gfx::BevelOccluders world(scene);
  gfx::LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<gfx::BevelVertex> bevel;
  for (const auto& d : scene.massing) gfx::AppendMassingDetail(d, &vertices, &indices);
  gfx::StampMeshBevel(&world, &vertices, &indices, 0, &bevel);
  CHECK(Bevels(vertices, indices, bevel, {2, 3.499f, 0}, kFront));
  CHECK(!Bevels(vertices, indices, bevel, {4, 3.9f, 0}, kFront));
}


// An enterable building's windowed wall (PR #510 review): full-height piers
// with flush spandrel slabs between them under, between and over the
// windows. The pier's jamb edge bevels beside each window only; where a
// spandrel continues the wall it is a seam and stays hard.
void TestWindowPierSeams() {
  tactics::Scene scene;
  scene.obstacles.push_back(Box({0, 0, 0}, {0.4f, 6.4f, 0.3f}));          // Pier.
  scene.obstacles.push_back(Box({0.4f, 0, 0}, {2.0f, 0.4f, 0.3f}));       // Under window 1.
  scene.obstacles.push_back(Box({0.4f, 2.8f, 0}, {2.0f, 3.6f, 0.3f}));    // Between.
  scene.obstacles.push_back(Box({0.4f, 6.0f, 0}, {2.0f, 6.4f, 0.3f}));    // Over window 2.
  scene.obstacles.push_back(Box({2.0f, 0, 0}, {2.4f, 6.4f, 0.3f}));       // Next pier.
  const auto blocks = Classified(scene);
  const gfx::BevelBlock& pier = blocks[0];
  // The open stretches of the pier's front jamb edge, as segments.
  const auto exposedAt = [&](float y) {
    for (const gfx::BevelFace& f : pier.faces) {
      if (glm::dot(f.normal, kFront) < 0.999f) continue;
      for (const gfx::BevelEdge& e : f.edges) {
        if (!e.exposed || std::fabs(e.a.x - 0.4f) > 1e-3f || std::fabs(e.b.x - 0.4f) > 1e-3f ||
            std::fabs(e.a.z) > 1e-3f) {
          continue;
        }
        if (y > std::min(e.a.y, e.b.y) && y < std::max(e.a.y, e.b.y)) return true;
      }
    }
    return false;
  };
  CHECK(exposedAt(1.6f));   // Beside window 1.
  CHECK(exposedAt(4.8f));   // Beside window 2.
  CHECK(!exposedAt(0.2f));  // Against the spandrels: seams.
  CHECK(!exposedAt(3.2f));
  CHECK(!exposedAt(6.2f));
  // Drawn: the bevel stops at the seams instead of running the full height.
  gfx::LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<gfx::BevelVertex> bevel;
  gfx::AppendPolygonPrism(scene.obstacles[0], &vertices, &indices);
  gfx::StampSolidBevel(pier, 0, &vertices, &indices, &bevel);
  CHECK(bevel.size() == vertices.size());
  CHECK(Bevels(vertices, indices, bevel, {0.395f, 1.6f, 0}, kFront, kEast));
  CHECK(Bevels(vertices, indices, bevel, {0.395f, 4.8f, 0}, kFront, kEast));
  CHECK(!Bevels(vertices, indices, bevel, {0.395f, 0.2f, 0}, kFront, kEast));
  CHECK(!Bevels(vertices, indices, bevel, {0.395f, 3.2f, 0}, kFront, kEast));
  CHECK(!Bevels(vertices, indices, bevel, {0.395f, 6.2f, 0}, kFront, kEast));
  // The spandrels' own ends are buried against the piers.
  CHECK(!Exposed(blocks[1], {0.4f, 0.2f, 0}));
  CHECK(!Exposed(blocks[2], {2.0f, 3.2f, 0}));
  // Their sill and lintel edges face the window: true edges.
  CHECK(Exposed(blocks[1], {1.2f, 0.4f, 0}));
  CHECK(Exposed(blocks[2], {1.2f, 2.8f, 0}));
}
}  // namespace

int main() {
  TestFlushWallSeam();
  TestWraparoundRoofParapet();
  TestMassingParapetWrap();
  TestNonRectangularFootprints();
  TestConcaveCornerStaysHard();
  TestStampSharedQuad();
  TestProfilePiece();
  TestIncrementalChanges();
  TestFacadeCache();
  TestFacadeTrim();
  TestBalcony();
  TestWindowSillAndFrame();
  TestDoorReveal();
  TestWindowPierSeams();
  TestOverpassDeck();
  TestStairSteps();
  TestSlopedRails();
  if (g_failures == 0) {
    std::printf("All block bevel tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
