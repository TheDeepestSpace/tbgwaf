#include <algorithm>
#include <cmath>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

#include "game/ActionChain.h"
#include "game/Destruction.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/Raycast.h"
#include "game/MapGenerator.h"
#include "game/Water.h"
#include "gfx/Ragdoll.h"
#include "test_util.h"

namespace {
using namespace tactics;
using glm::vec3;

void Basin() {
  HeightField bed;
  bed.step = 0.5f;
  bed.nx = 4;
  bed.nz = 2;
  bed.heights = {2, 0, -2, 1, 3, -1, -2, 2};
  CHECK(!std::isfinite(SettleWater(bed, 0)));
  CHECK(SettleWater(bed, 0.25) == -1.5f);
  for (double volume : {0.05, 0.5, 1.4, 4.0, 12.0}) {
    const float level = SettleWater(bed, volume);
    CHECK(level == SettleWater(bed, volume));
    double stored = 0;
    for (float y : bed.heights) stored += std::max(0.0f, level - y) * bed.step * bed.step;
    CHECK(std::abs(stored - volume) < 1e-5);
    CHECK(std::abs(level - SettleWater(bed, stored)) < 1e-6);
  }
}

NavMesh Mesh(const Scene& scene) {
  NavMesh mesh;
  mesh.Build(scene.obstacles, scene.mapHalfExtent, constants::kAgentRadius,
             &scene.ground, &scene.walkSurfaces);
  return mesh;
}

void Layout(const char* kind, bool river) {
  for (uint32_t seed : {7u, 83u, 2024u}) {
    Scene s = GenerateMapByKind(seed, kind);
    const auto& bed = s.ground;
    const auto again = GenerateMapByKind(seed, kind);
    CHECK(bed.HasWater() && bed.waterLevel == again.ground.waterLevel);
    CHECK(bed.heights == again.ground.heights);
    CHECK(bed.heights != GenerateMapByKind(seed + 1, kind).ground.heights);
    CHECK(!s.buildings.empty() && !s.roads.empty() && !s.props.empty());
    for (int j = 0; j < bed.nz; ++j) {
      const float z = bed.minZ + j * bed.step;
      CHECK(bed.Depth(river ? 0 : s.mapHalfExtent, z) > HeightField::kWadeDepth);
      CHECK(bed.Depth(-s.mapHalfExtent, z) == 0);
      if (river) CHECK(bed.Depth(s.mapHalfExtent, z) == 0);
    }
    for (const auto& o : s.obstacles)
      for (auto p : ObstacleFootprint(o)) CHECK(bed.Depth(p.x, p.y) == 0);
    for (const auto& road : s.roads)
      for (auto v : road.vertices) CHECK(bed.Depth(v.x, v.z) == 0);
    for (const auto& p : s.props) CHECK(bed.Depth(p.position.x, p.position.z) == 0);
    ApplySpawnHints(&s);
    for (const auto& u : s.units) CHECK(bed.Depth(u.position.x, u.position.z) == 0);
    const auto mesh = Mesh(s);
    CHECK(!mesh.IsWalkable(river ? 0 : 55, 8));
    CHECK(mesh.IsWalkable(river ? 5 : 47, 8));
    for (const auto& cell : mesh.Cells()) {
      const auto p = cell.Center();
      CHECK(!bed.TooDeep(mesh.SurfaceY(cell, p.x, p.z)));
    }
    int bridges = 0;
    for (const auto& deck : s.walkSurfaces) {
      if (!deck.overpass) continue;
      ++bridges;
      for (auto v : deck.vertices) CHECK(v.y == 0.0f);
      CHECK(mesh.IsWalkable(0, SurfaceCenter(deck).z));
    }
    CHECK((bridges > 0) == river);
  }
}

void Pass(GameLogic& game) {
  game.SetPlaybook(Team::Blue, SquadPlaybook::Passive());
  game.SetPlaybook(Team::Red, SquadPlaybook::Passive());
  for (const Unit& u : game.GetScene().units) {
    if (!u.alive || u.plan.type != PlannedActionType::None) continue;
    game.ClickUnit(u.id, u.team);
    game.ChoosePass();
  }
  CHECK(game.CanCommitRound());
  game.CommitRound();
}

void Wading() {
  Scene s = GenerateMapByKind(7, "shore");
  const vec3 start(47, -1.05f, -4), goal(47, -1.05f, 4);
  s.units[0].position = start;
  auto mesh = Mesh(s);
  mesh.PrepareTraversals(s.obstacles, start, 4, 16);
  auto field = mesh.ComputeReachField(start, 6);
  CHECK(field.CoversPoint(start + vec3(0, 0, 3), 0.1f));
  CHECK(!field.CoversPoint(start + vec3(0, 0, 3.5f), 0.1f));
  auto fractional = mesh.ComputeReachField(start, 6.35f);
  CHECK(fractional.Admits(start + vec3(0, 0, 3.15f), 0.1f));
  CHECK(!fractional.Admits(start + vec3(0, 0, 3.20f), 0.1f));
  std::vector<vec3> path;
  std::vector<PathRide> rides;
  CHECK(!mesh.FindMovePath(start, goal, 10, &path, &rides));
  CHECK(mesh.FindMovePath(start, goal, 16.01f, &path, &rides));
  CHECK(std::abs(MovePathCost(path, rides, 4) - 16) < 0.01f);
  CHECK(glm::distance(PathPositionAt(path, rides, 4, 2), vec3(47, -1.05f, 0)) < 0.01f);
  const vec3 farBank(47, -1.05f, 9);
  CHECK(mesh.ComputeReachField(start, 22).CoversPoint(farBank, 0.1f));
  CHECK(mesh.FindMovePath(start, farBank, 22, &path, &rides));
  CHECK(MovePathCost(path, rides, 4) <= 22);
  CHECK(std::any_of(path.begin(), path.end(), [&](vec3 p) { return p.y >= s.ground.waterLevel; }));
  GameLogic game(s);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround(goal, Team::Blue);
  game.FinishMovePlan();
  CHECK(std::abs(ChainSeconds(*game.FindUnit(0)) - 4) < 0.01f);
  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  if (!snap.units.empty()) CHECK(snap.units[0].planRides == game.FindUnit(0)->plan.moveRides);
  Pass(game);
  game.Update(2);
  CHECK(std::abs(game.FindUnit(0)->position.z) < 0.01f);
}

void Bridge() {
  Scene s = GenerateMapByKind(7, "river");
  s.units[0].position = {0, 0, 0};
  s.units[1].position = {5, 0, 0};
  GameLogic game(s);
  std::vector<vec3> path;
  auto intact = Mesh(s);
  CHECK(intact.FindPath({-10, 0, 0}, {10, 0, 0}, &path));
  const vec3 edge(5, 0, 0);
  intact.PrepareTraversals(s.obstacles, edge, 4, 20);
  std::vector<PathRide> rides;
  CHECK(intact.FindMovePath(edge, {5, -1.05f, 4}, 8, &path, &rides));
  CHECK(std::any_of(rides.begin(), rides.end(), [](const PathRide& r) {
    return r.traversal.link.kind == TraversalKind::Drop;
  }));
  CHECK(std::any_of(rides.begin(), rides.end(), [](const PathRide& r) { return r.Wading(); }));
  WorldChange cut;
  cut.kind = WorldChangeKind::FloorHole;
  cut.rect = {-4, -3, 6, 3};
  for (size_t i = 0; i < s.walkSurfaces.size(); ++i) {
    const auto& w = s.walkSurfaces[i];
    if (w.overpass && SurfaceContainsXZ(w, 0, 0)) cut.target = static_cast<int>(i);
  }
  CHECK(game.ApplyWorldChange(cut));
  CHECK(!game.FindUnit(0)->alive);
  CHECK(game.FindUnit(1)->alive && std::abs(game.FindUnit(1)->position.y + 1.05f) < 0.01f);
  auto mesh = Mesh(game.GetScene());
  CHECK(!mesh.IsWalkable(0, 0));
  CHECK(!mesh.FindMovePath({-9, 0, 0}, {9, 0, 0}, 20, &path, &rides));
  CHECK(game.GetScene().ground.heights == s.ground.heights);
  CHECK(game.GetScene().ground.waterLevel == s.ground.waterLevel);
  gfx::SetRagdollGround(game.GetScene().walkSurfaces, s.ground);
  const Unit& victim = *game.FindUnit(0);
  const auto pelvis = [&](int seconds) {
    return gfx::SampleRagdollStep(victim, seconds * 60)[gfx::kRagPelvis].y;
  };
  CHECK(pelvis(2) < s.ground.waterLevel && pelvis(7) < pelvis(2) - 0.5f);
  Pass(game);
  game.Update(6);
  CHECK(game.FindUnit(0)->knockdownElapsed == 5);
  game.Update(2);
  CHECK(game.FindUnit(0)->knockdownElapsed == 5);
  Pass(game);
  game.Update(1);
  CHECK(std::abs(game.FindUnit(0)->knockdownElapsed - 6) < 0.001f);
}

void Sinking() {
  Scene s = GenerateMapByKind(7, "river");
  DebrisWorldDesc world;
  world.ground = &s.ground;
  DebrisBodyDesc body;
  body.shape.outline = {{-0.2f, -0.2f}, {0.2f, -0.2f}, {0.2f, 0.2f}, {-0.2f, 0.2f}};
  body.shape.pose = glm::translate(glm::mat4(1), vec3(0, 1, 8));
  body.velocity.y = -2;
  body.light = true;
  auto track = SimulateDebris(world, {body}).front();
  CHECK(track.keys == SimulateDebris(world, {body}).front().keys);
  CHECK(track.settled && track.keys.size() > 160 && track.keys.size() <= 400);
  CHECK(track.keys.back().position.y < -2.7f && track.keys.back().position.y >= -3.12f);

  WorldChange debug;
  debug.round = 2;
  CHECK(DebrisRoundAge(debug, 2, false, 5, true) == 0);
  CHECK(DebrisRoundAge(debug, 3, false, 5, true) == 5);
  CHECK(DebrisRoundAge(debug, 3, true, 2, true) == 7);

  // Exercise actual blast tracks and their landing stamps across a
  // planning pause, snapshot restore and second execution.
  s.obstacles.push_back(Obstacle{AABB{{-8.52f, 0, 4.8f}, {-8.08f, 4.5f, 11.2f}}});
  GameLogic game(s);
  game.DebugPlaceBomb({-9.6f, 1.7f, 8}, 5);
  CHECK(game.DebugArmBomb(3.5f));
  Pass(game);
  game.Update(3.5f);
  game.Update(1.5f);
  CHECK(game.RoundNumber() == 2 && game.ExecutionClock() == 5);
  game.Update(30);
  CHECK(game.ExecutionClock() == 5);
  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
  GameLogic client(s);
  CHECK(client.ImportState(snap));
  CHECK(client.WorldLog() == game.WorldLog());
  Pass(client);
  client.Update(2);
  CHECK(client.ExecutionClock() == 7);
  int sinking = 0;
  for (const auto& change : client.WorldLog()) {
    if (change.kind != WorldChangeKind::Debris) continue;
    const float paused = DebrisRoundAge(change, 2, false, 30);
    CHECK(paused == DebrisRoundAge(change, 1, true, 5));
    const float resumed = DebrisRoundAge(change, 2, true, client.ExecutionElapsed());
    CHECK(resumed == paused + 2);
    for (const auto& flight : change.flights) {
      const auto y = [&](float age) {
        return (DebrisPose(flight, age) * glm::vec4(flight.keys[0].position, 1)).y;
      };
      if (y(paused) < s.ground.waterLevel && y(resumed) < y(paused) - 0.2f) ++sinking;
    }
  }
  CHECK(sinking > 0);
}

void Weapons() {
  Scene s = GenerateMapByKind(7, "river");
  CHECK(LineOfSightClear({0, 1, 8}, {0, -2, 8}, s.ground));
  CHECK(!LineOfSightClear({0, 1, 8}, {0, -4, 8}, s.ground));
  s.units[0].position = {-12, 0, 8};
  s.units[3].position = {-7.5f, 0, 8.5f};
  GameLogic game(s);
  game.ClickUnit(0, Team::Blue);
  game.ChooseThrow();
  const vec3 aim(-5.5f, -0.4f, 8);
  auto preview = game.PreviewThrow(aim);
  CHECK(preview && preview->landing.y < s.ground.waterLevel && preview->blastRadius == 0);
  if (preview) CHECK(glm::distance(s.units[3].position, preview->landing) < constants::kGrenadeBlastRadius);
  game.PlaceThrowPoint(aim, Team::Blue);
  game.ConfirmThrow(Team::Blue);
  Pass(game);
  game.Update(5);
  CHECK(game.FindUnit(3)->alive && game.WorldLog().empty());
  CHECK(game.ExportState().explosions.size() == 1);
}

}  // namespace

int main() {
  Basin();
  Layout("river", true);
  Layout("shore", false);
  Wading();
  Bridge();
  Sinking();
  Weapons();
  return g_failures ? 1 : 0;
}
