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

// Use the same local build as planning a move in a populated city.
NavMesh Mesh(const Scene& scene, glm::vec2 center = {38, 19}) {
  NavMesh mesh;
  const NavRegion region{center.x - 20, center.x + 20, center.y - 20, center.y + 20};
  mesh.Build(scene.obstacles, region, constants::kAgentRadius, &scene.ground, &scene.walkSurfaces);
  return mesh;
}

void Layout(uint32_t seed, bool river) {
  Scene s = GenerateMapByKind(seed, "urban");
  const auto& bed = s.ground;
  const auto again = GenerateMapByKind(seed, "urban");
  CHECK(bed.HasWater() && bed.waterLevel == again.ground.waterLevel);
  CHECK(bed.heights == again.ground.heights);
  CHECK(std::abs(bed.waterLevel + 0.3f) < 1e-5f);
  CHECK(!s.buildings.empty() && !s.roads.empty() && !s.props.empty());
  CHECK(s.mapRadius > 0 && s.mapRadius == s.mapHalfExtent);
  // Both seeds retain a raised level in addition to their sunken steps.
  const size_t steps = river ? 4 : 2;
  CHECK(s.terrainWalls.size() > steps);
  if (s.terrainWalls.size() <= steps) return;
  const auto& bank = s.terrainWalls.front();
  CHECK(bank.rise < 0 && s.terrainWalls[steps].rise > 0);
  CHECK(river ? bank.points.size() > 2 : bank.points.size() == 2);
  for (size_t i = 0; i < steps; ++i) CHECK(s.terrainWalls[i].accesses.empty());
  // Across a straight portion away from the bridge: two flat submerged
  // tiers with a vertical wall between each pair of adjacent levels.
  const float x = river ? 32.55f : 53.44f;
  const float z = river ? 31 : -14;
  const auto height = [&](float dx) { return bed.HeightAt(x + dx, z); };
  CHECK(std::abs(height(-0.4f)) < 1e-5f);
  for (float dx : {0.4f, 1.5f, 2.4f}) CHECK(std::abs(height(dx) + 0.85f) < 1e-5f);
  for (float dx : {3.3f, 5.5f, 7.8f}) CHECK(std::abs(height(dx) + 3.1f) < 1e-5f);
  CHECK(std::abs(height(9.5f) + (river ? 0.85f : 3.1f)) < 1e-5f);
  CHECK(std::abs(height(12) + (river ? 0.0f : 3.1f)) < 1e-5f);
  CHECK(!LineOfSightClear({x + 1, -0.5f, z}, {x - 1, -0.5f, z}, s.obstacles));
  CHECK(LineOfSightClear({x + 1, 0.5f, z}, {x - 1, 0.5f, z}, s.obstacles));
  for (const auto& o : s.obstacles) {
    if (o.navOnly) continue;
    for (auto p : ObstacleFootprint(o))
      if (InsidePlayableArea(s, p.x, p.y)) CHECK(bed.Depth(p.x, p.y) == 0);
  }
  for (const auto& road : s.roads) {
    glm::vec3 center(0);
    for (auto v : road.vertices) {
      CHECK(v.y >= 0);
      center += v;
    }
    center /= static_cast<float>(road.vertices.size());
    CHECK(bed.Depth(center.x, center.z) == 0);
  }
  for (const auto& p : s.props) CHECK(bed.Depth(p.position.x, p.position.z) == 0);
  ApplySpawnHints(&s);
  for (const auto& u : s.units) CHECK(bed.Depth(u.position.x, u.position.z) == 0);
  const auto mesh = Mesh(s, {x, z});
  CHECK(!mesh.IsWalkable(x + 5, z));
  CHECK(mesh.IsWalkable(x + 1, z));
  CHECK(!mesh.IsWalkable(x, z));
  for (const auto& cell : mesh.Cells()) {
    const auto p = cell.Center();
    CHECK(!bed.TooDeep(mesh.SurfaceY(cell, p.x, p.z)));
  }
  int bridges = 0;
  for (const auto& deck : s.walkSurfaces) {
    if (!deck.overpass) continue;
    ++bridges;
    for (auto v : deck.vertices) CHECK(v.y == 0.0f);
    auto p = SurfaceCenter(deck);
    CHECK(bed.TooDeep(bed.HeightAt(p.x, p.z)) && mesh.IsWalkable(p.x, p.z));
  }
  CHECK(bridges == (river ? 1 : 0));
  // The backdrop continues the negative tiers outside both ends of the
  // playable square. No new ground samples or playable space are needed.
  bool north = false, south = false;
  for (const auto& prism : BuildDistantCityByKind(seed, "urban", s.mapHalfExtent)) {
    if (prism.kind != DistantPrism::Kind::Ground) continue;
    for (size_t i = 0; i < prism.top.size(); ++i) {
      if (prism.top[i] >= bed.waterLevel) continue;
      north |= prism.footprint[i].y < -s.mapHalfExtent;
      south |= prism.footprint[i].y > s.mapHalfExtent;
    }
  }
  CHECK(north && south);
}

void RiverFollowsLevel() {
  MapGeneratorConfig c;
  c.blocksX = c.blocksZ = 4;
  c.features.water.mode = FeatureMode::Off;
  const Scene dry = GenerateUrbanMap(9, c);
  CHECK(!dry.ground.HasWater());
  const Scene wet = GenerateMapByKind(9, "urban");
  CHECK(!dry.terrainWalls.empty() && wet.terrainWalls.size() >= 4);
  if (dry.terrainWalls.empty() || wet.terrainWalls.size() < 4) return;
  // The mitered banks must straddle the original step, corner for corner.
  const auto& course = dry.terrainWalls.front().points;
  const auto& left = wet.terrainWalls[0].points;
  const auto& right = wet.terrainWalls[3].points;
  CHECK(course.size() == left.size() && course.size() == right.size());
  for (size_t i = 0; i < std::min({course.size(), left.size(), right.size()}); ++i) {
    CHECK(glm::distance(course[i], 0.5f * (left[i] + right[i])) < 0.002f);
  }
  c.terrainLevelCount = 0;
  c.features.water.mode = FeatureMode::On;
  CHECK(!GenerateUrbanMap(9, c).ground.HasWater());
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
  Scene s = GenerateMapByKind(49, "urban");
  if (s.terrainWalls.empty()) return;  // Already checked by Layout.
  const auto& bank = s.terrainWalls.front();
  const vec3 along(bank.dir.x, 0, bank.dir.y);
  const vec3 start(53.8f, -0.85f, -18), goal = start + 8.0f * along;
  s.units[0].position = start;
  auto mesh = Mesh(s, {54, -14});
  mesh.PrepareTraversals(s.obstacles, start, 4, 23);
  // Probe exact distances along a grid axis entirely inside the shelf.
  // Longer moves follow the angled quay.
  const vec3 acrossGrid(0, 0, -1);
  auto field = mesh.ComputeReachField(start, 6);
  CHECK(field.CoversPoint(start + 3.0f * acrossGrid, 0.1f));
  CHECK(!field.CoversPoint(start + 3.5f * acrossGrid, 0.1f));
  auto fractional = mesh.ComputeReachField(start, 6.35f);
  CHECK(fractional.Admits(start + 3.15f * acrossGrid, 0.1f));
  CHECK(!fractional.Admits(start + 3.20f * acrossGrid, 0.1f));
  std::vector<vec3> path;
  std::vector<PathRide> rides;
  CHECK(!mesh.FindMovePath(start, goal, 10, &path, &rides));
  CHECK(mesh.FindMovePath(start, goal, 16.01f, &path, &rides));
  CHECK(std::abs(MovePathCost(path, rides, 4) - 16) < 0.01f);
  CHECK(glm::distance(PathPositionAt(path, rides, 4, 2), start + 4.0f * along) < 0.01f);
  const vec3 farBank = start + 13.0f * along;
  CHECK(mesh.ComputeReachField(start, 23).CoversPoint(farBank, 0.1f));
  CHECK(mesh.FindMovePath(start, farBank, 23, &path, &rides));
  CHECK(MovePathCost(path, rides, 4) <= 23);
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
  CHECK(glm::distance(game.FindUnit(0)->position, start + 4.0f * along) < 0.01f);
}

void Bridge() {
  Scene s = GenerateMapByKind(9, "urban");
  s.units[0].position = {38, 0, 19};
  s.units[1].position = {42, 0, 19};
  GameLogic game(s);
  std::vector<vec3> path;
  auto intact = Mesh(s);
  CHECK(intact.FindPath({29, 0, 19}, {47, 0, 19}, &path));
  for (auto p : path) CHECK(std::abs(p.y) < 1e-4f);
  const vec3 edge(31, 0, 31);
  intact.PrepareTraversals(s.obstacles, edge, 4, 20);
  std::vector<PathRide> rides;
  CHECK(intact.FindMovePath(edge, {34, -0.85f, 31}, 8, &path, &rides));
  CHECK(std::any_of(rides.begin(), rides.end(), [](const PathRide& r) {
    return r.traversal.link.kind == TraversalKind::Drop;
  }));
  CHECK(std::any_of(rides.begin(), rides.end(), [](const PathRide& r) { return r.Wading(); }));
  WorldChange cut;
  cut.kind = WorldChangeKind::FloorHole;
  cut.rect = {34, 8, 43, 29};
  for (size_t i = 0; i < s.walkSurfaces.size(); ++i) {
    const auto& w = s.walkSurfaces[i];
    if (w.overpass && SurfaceContainsXZ(w, 38, 19)) cut.target = static_cast<int>(i);
  }
  CHECK(game.ApplyWorldChange(cut));
  CHECK(!game.FindUnit(0)->alive);
  CHECK(game.FindUnit(1)->alive && std::abs(game.FindUnit(1)->position.y + 0.85f) < 0.01f);
  auto mesh = Mesh(game.GetScene());
  CHECK(!mesh.IsWalkable(38, 19));
  CHECK(!mesh.FindMovePath({29, 0, 19}, {47, 0, 19}, 20, &path, &rides));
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
  Scene s = GenerateMapByKind(9, "urban");
  DebrisWorldDesc world;
  world.ground = &s.ground;
  DebrisBodyDesc body;
  body.shape.outline = {{-0.2f, -0.2f}, {0.2f, -0.2f}, {0.2f, 0.2f}, {-0.2f, 0.2f}};
  body.shape.pose = glm::translate(glm::mat4(1), vec3(38, 1, 31));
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
  s.obstacles.push_back(Obstacle{AABB{{31.08f, 0, 27.8f}, {31.52f, 4.5f, 34.2f}}});
  GameLogic game(s);
  game.DebugPlaceBomb({30, 1.7f, 31}, 5);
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
  Scene s = GenerateMapByKind(9, "urban");
  CHECK(LineOfSightClear({38, 1, 31}, {38, -2, 31}, s.ground));
  CHECK(!LineOfSightClear({38, 1, 31}, {38, -4, 31}, s.ground));
  s.units[0].position = {26, 0, 6};
  s.units[3].position = {31, 0, 6.5f};
  GameLogic game(s);
  game.ClickUnit(0, Team::Blue);
  game.ChooseThrow();
  const vec3 aim(33, -0.4f, 6);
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
  Layout(9, true);
  Layout(49, false);
  RiverFollowsLevel();
  Wading();
  Bridge();
  Sinking();
  Weapons();
  return g_failures ? 1 : 0;
}
