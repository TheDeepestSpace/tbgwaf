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
  rear.bounds = {{0, 0, 7.7f}, {10, 11.7f, 8}};
  rear.footprint = {{10, 8}, {0, 8}, {0, 7.7f}, {10, 7.7f}};
  scene.obstacles.push_back(rear);
  scene.facadeOpenings = {
      {FacadeOpening::Kind::Door, 0, 0, 0, 4, 6, 0, 2.2f},
      {FacadeOpening::Kind::Window, 0, 0, 2, 3, 4, 3.75f, 4.95f, 1}};
  return scene;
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

  // Losing the roof removes the new roof fixtures. A surviving opening
  // still has its own wall basis until OpeningRemoved takes the trim too.
  scene = Apartment();
  WorldChange change;
  change.kind = WorldChangeKind::ObstacleReplaced;
  change.target = 0;
  CHECK(ApplyWorldChange(&scene, change));
  CHECK(scene.facadeOpenings[1].detached);
  const Mesh detached(scene);
  CHECK(detached.Beyond(8.05f));
  for (const auto& v : detached.vertices) CHECK(v.pos.y < 12);
  change.kind = WorldChangeKind::OpeningRemoved;
  change.target = 1;
  CHECK(ApplyWorldChange(&scene, change));
  CHECK(!Mesh(scene).Beyond(8));
  KillObstacle(&scene, 1);
  CHECK(Mesh(scene).vertices.empty());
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
  CheckRoofClearance();
  CheckMaterials();
  return g_failures ? 1 : 0;
}
