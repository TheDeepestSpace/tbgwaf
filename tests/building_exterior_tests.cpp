// Geometry-level coverage independent of the GL driver and screenshot tolerance.
#include <algorithm>
#include <cmath>

#include "game/WorldChange.h"
#include "gfx/BuildingExterior.h"
#include "test_util.h"

namespace {

using namespace tactics;

struct Mesh {
  std::vector<gfx::LitTriangleMesh::Vertex> vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  std::vector<uint8_t> materials;

  explicit Mesh(const Scene& scene) {
    gfx::AppendBuildingExteriors(scene, &vertices, &indices, &groups, &materials);
    CHECK(indices.size() == groups.size() * 3);
    CHECK(materials.size() == vertices.size());
    for (int id : groups) CHECK(id == 1);  // Building zero in the detail range.
    for (auto i : indices) CHECK(i < vertices.size());
    for (const auto& v : vertices) {
      CHECK(std::isfinite(glm::length(v.pos)));
      CHECK(std::abs(glm::length(v.normal) - 1) < 0.001f);
    }
  }

  bool Beyond(float z) const {
    return std::any_of(vertices.begin(), vertices.end(),
                       [=](const auto& v) { return v.pos.z > z; });
  }
};

Scene Apartment() {
  Scene scene;
  Building b;
  b.frontageEdge = 0;
  b.courtyardEdge = 2;
  b.enterable = true;
  b.floorCount = 4;
  b.floors = {{0, 3}, {3, 6}, {6, 9}, {9, 12}};
  b.obstacle = 0;
  b.exteriorSeed = 42;
  scene.buildings.push_back(b);
  Obstacle roof;
  roof.building = 0;
  roof.bounds = {{0, 11.7f, 0}, {10, 12, 8}};
  roof.footprint = {{0, 0}, {10, 0}, {10, 8}, {0, 8}};
  scene.obstacles.push_back(roof);
  Obstacle rear;
  rear.building = 0;
  rear.kind = ObstacleKind::Wall;
  rear.bounds = {{0, 0, 7.7f}, {10, 12, 8}};
  rear.footprint = {{10, 8}, {0, 8}, {0, 7.7f}, {10, 7.7f}};
  scene.obstacles.push_back(rear);
  // The street wall in three pieces round its door, and the side wall.
  const auto front = [&](float u0, float u1, float y0) {
    Obstacle wall = rear;
    wall.bounds = {{u0, y0, 0}, {u1, 12, 0.3f}};
    wall.footprint = {{u0, 0}, {u1, 0}, {u1, 0.3f}, {u0, 0.3f}};
    scene.obstacles.push_back(wall);
  };
  front(0, 4, 0);
  front(6, 10, 0);
  front(4, 6, 2.2f);
  Obstacle side = rear;
  side.bounds = {{9.7f, 0, 0}, {10, 12, 8}};
  side.footprint = {{10, 0}, {10, 8}, {9.7f, 8}, {9.7f, 0}};
  scene.obstacles.push_back(side);
  scene.buildings[0].footprint = {{0, 0}, {10, 0}, {10, 8}, {0, 8}};
  scene.facadeOpenings = {
      {FacadeOpening::Kind::Door, 0, 0, 0, 4, 6, 0, 2.2f},
      {FacadeOpening::Kind::Window, 0, 0, 2, 3, 4, 3.75f, 4.95f, 1},
      {FacadeOpening::Kind::Window, 0, 0, 1, 3, 4, 3.75f, 4.95f, 1}};
  return scene;
}

// A wall cell as PlanExplosion throws it: (u, y) outline over the street
// face from u0 to u1.
Obstacle FrontChunk(float u0, float u1, float thickness) {
  Obstacle piece;
  piece.kind = ObstacleKind::Rubble;
  piece.footprint = {{u0, 0}, {u1, 0}, {u1, thickness}, {u0, thickness}};
  piece.bounds = {{u0, 0, 0}, {u1, 12, thickness}};
  piece.profile = {{0, 0}, {u1 - u0, 0}, {u1 - u0, 12}, {0, 12}};
  return piece;
}

void CheckExterior() {
  Scene scene = Apartment();
  Mesh intact(scene), again(scene);
  CHECK(intact.Beyond(8.7f));  // Rear fire escape.
  CHECK(intact.indices == again.indices && intact.materials == again.materials);
  CHECK(intact.vertices.size() == again.vertices.size());
  for (size_t i = 0; i < intact.vertices.size(); ++i) {
    CHECK(intact.vertices[i].pos == again.vertices[i].pos);
    // The street entrance stays open all the way to the lintel.
    auto p = intact.vertices[i].pos;
    CHECK(!(p.z < 0 && p.x > 4 && p.x < 6 && p.y < 2.2f));
  }
  scene.buildings[0].courtyardEdge = -1;
  CHECK(!Mesh(scene).Beyond(8.7f));
  scene.buildings[0].simplified = true;
  CHECK(Mesh(scene).vertices.empty());

  // An enterable building can lose a wall while its roof and opening
  // records survive. No stair or horizontal bands spanning the missing side.
  scene = Apartment();
  KillObstacle(&scene, 1);
  CHECK(!scene.facadeOpenings[1].dead);
  CHECK(!Mesh(scene).Beyond(8.7f));

  // Losing the roof removes the roof fixtures but not the walls' trim, and
  // neither does losing a window: the wall round it still stands.
  scene = Apartment();
  WorldChange change;
  change.kind = WorldChangeKind::ObstacleReplaced;
  change.target = 0;
  CHECK(ApplyWorldChange(&scene, change));
  CHECK(scene.facadeOpenings[1].detached);
  const Mesh detached(scene);
  CHECK(detached.Beyond(8.7f));
  for (const auto& v : detached.vertices) CHECK(v.pos.y < 12.2f);
  change.kind = WorldChangeKind::OpeningRemoved;
  change.target = 1;
  CHECK(ApplyWorldChange(&scene, change));
  CHECK(Mesh(scene).Beyond(8.7f));
  for (int i = 1; i <= 5; ++i) KillObstacle(&scene, i);
  CHECK(Mesh(scene).vertices.empty());
}

// The trim is part of the wall: where the wall is cut, so is the trim, and
// a chunk carries off the trim on its own face.
void CheckWallPieces() {
  // Any trim triangle centred proud of the street face between u0 and u1.
  const auto streetSide = [](const Mesh& mesh, float u0, float u1) {
    for (size_t i = 0; i + 2 < mesh.indices.size(); i += 3) {
      const glm::vec3 c = (mesh.vertices[mesh.indices[i]].pos + mesh.vertices[mesh.indices[i + 1]].pos +
                           mesh.vertices[mesh.indices[i + 2]].pos) / 3.0f;
      if (c.z < -0.01f && c.x > u0 && c.x < u1) return true;
    }
    return false;
  };
  Scene scene = Apartment();
  CHECK(streetSide(Mesh(scene), 1.05f, 2.95f));
  // Blast a gap through the street wall left of the door.
  WorldChange change;
  change.kind = WorldChangeKind::ObstacleReplaced;
  change.target = 2;
  for (const auto& [u0, u1] : {std::pair{0.0f, 1.0f}, std::pair{3.0f, 4.0f}}) {
    Obstacle piece = scene.obstacles[2];
    piece.bounds.min.x = u0;
    piece.bounds.max.x = u1;
    piece.footprint = {{u0, 0}, {u1, 0}, {u1, 0.3f}, {u0, 0.3f}};
    change.pieces.push_back(piece);
  }
  CHECK(ApplyWorldChange(&scene, change));
  const Mesh cut(scene);
  CHECK(!streetSide(cut, 1.05f, 2.95f));
  CHECK(streetSide(cut, 0.05f, 0.95f) && streetSide(cut, 3.05f, 3.95f));

  // What flew out of the gap took that stretch of courses with it.
  std::vector<gfx::LitTriangleMesh::Vertex> vertices;
  std::vector<GLuint> indices;
  std::vector<uint8_t> materials;
  CHECK(gfx::AppendChunkExterior(scene, FrontChunk(1, 3, 0.3f), &vertices, &indices, &materials));
  CHECK(materials.size() == vertices.size() && !indices.empty());
  bool proud = false;
  for (const auto& v : vertices) {
    CHECK(v.pos.x > 1 - 1e-3f && v.pos.x < 3 + 1e-3f);
    proud |= v.pos.z < -0.1f;
  }
  CHECK(proud);
  // A window bar is not wall.
  vertices.clear();
  CHECK(!gfx::AppendChunkExterior(scene, FrontChunk(1, 3, 0.08f), &vertices, &indices, &materials));
}

// Courses, cornice and quoins wrap round a corner instead of stopping
// short of it on either wall.
void CheckCorners() {
  Scene scene = Apartment();
  const auto wrapped = [](const Mesh& mesh) {
    return std::any_of(mesh.vertices.begin(), mesh.vertices.end(), [](const auto& v) {
      return v.pos.x > 10.2f && v.pos.z < -0.2f;
    });
  };
  CHECK(wrapped(Mesh(scene)));
  // No neighbour to meet when the side wall is bare.
  scene.facadeOpenings.pop_back();
  CHECK(!wrapped(Mesh(scene)));
}

void CheckRoofClearance() {
  Scene scene = Apartment();
  const auto hasRoofDetail = [](const Mesh& mesh) {
    return std::any_of(mesh.vertices.begin(), mesh.vertices.end(),
                       [](const auto& v) { return v.pos.y > 12.2f; });
  };
  for (uint32_t variant = 0; variant < 6; ++variant) {
    scene.buildings[0].exteriorSeed = variant << 8;
    CHECK(hasRoofDetail(Mesh(scene)));
  }
  // Both zipline directions reserve the entire roof for movement.
  scene.ziplines.push_back({{5, 12, 2}, {20, 7, 2}});
  CHECK(!hasRoofDetail(Mesh(scene)));
  std::swap(scene.ziplines[0].a, scene.ziplines[0].b);
  CHECK(!hasRoofDetail(Mesh(scene)));
}

void CheckMaterials() {
  Scene scene = Apartment();
  scene.buildings[0].style = 1;
  std::vector<gfx::LitTriangleMesh::Vertex> wall = {
      {{5, 3, 8}, {0, 0, 1}},       // Outside wall.
      {{5, 3, 7.7f}, {0, 0, -1}},   // Interior wall.
      {{5, 3, 8}, {0, 1, 0}}};      // Horizontal sill.
  std::vector<uint8_t> materials;
  gfx::AppendWallMaterials(scene, 1, wall, &materials);
  CHECK(materials.size() == wall.size());
  CHECK(materials[0] == static_cast<uint8_t>(gfx::Finish::Brick));
  CHECK(materials[1] == 0 && materials[2] == 0);
  const auto glazed = [](const Mesh& mesh) {
    return std::find(mesh.materials.begin(), mesh.materials.end(),
                     static_cast<uint8_t>(gfx::Finish::Glass)) != mesh.materials.end();
  };
  CHECK(!glazed(Mesh(scene)));  // Real window cutout.
  scene.buildings[0].enterable = false;
  CHECK(glazed(Mesh(scene)));
}

}  // namespace

int main() {
  CheckExterior();
  CheckWallPieces();
  CheckCorners();
  CheckRoofClearance();
  CheckMaterials();
  return g_failures ? 1 : 0;
}
