#include <algorithm>
#include <cmath>
#include <vector>

#include "ai/JevPlanner.h"
#include "game/Destruction.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "game/Raycast.h"
#include "game/Support.h"
#include "test_util.h"

namespace {
using namespace tactics;
using glm::vec3;

NavMesh Mesh(const Scene& scene) {
  NavMesh mesh;
  mesh.Build(scene.obstacles, scene.mapHalfExtent, constants::kAgentRadius,
             &scene.ground, &scene.walkSurfaces);
  return mesh;
}

void CheckLayout(uint32_t seed) {
  Scene s = GenerateMapByKind(seed, "oil-rig");
  CHECK(s.water);
  CHECK(BuildDistantCityByKind(seed, "oil-rig", s.mapHalfExtent).empty());
  CHECK(s.units.size() == 6);
  CHECK(s.buildings.size() >= 2);
  CHECK(SolveSupport(s).empty());
  // Partitions and furniture belong to a building so the see-through view can
  // hide or show them with it.
  int interior = 0;
  for (const Obstacle& o : s.obstacles) {
    if (o.kind != ObstacleKind::Interior) continue;
    ++interior;
    CHECK(o.building >= 0 && s.buildings[o.building].enterable);
  }
  CHECK(interior > 20);
  ApplySpawnHints(&s);
  s.flag.enabled = true;
  const GameLogic game(s);
  CHECK(game.FlagPosition() == vec3(0, 11, 0));
  auto mesh = Mesh(s);
  CHECK(!mesh.IsWalkable(0, 0));
  std::vector<vec3> path;
  for (const auto& u : s.units) {
    CHECK(u.position.y == 11);
    CHECK(!game.ComputeVisibility(OpposingTeam(u.team)).UnitVisible(u.id));
    CHECK(u.team == (u.id < 3 ? Team::Blue : Team::Red));
    CHECK(mesh.FindPath(u.position, game.FlagPosition(), &path));
    CHECK(mesh.FindPath(game.FlagPosition(), u.position, &path));
    CHECK(!mesh.FindPath(u.position, {37, 0, 0}, &path));
  }

  // Both directions, including the narrow landings, mess, cabin passage,
  // control room, helipad and the catwalk to the workshop roof.
  const vec3 start = s.units.front().position;
  for (vec3 goal : std::vector<vec3>{{0, 1, 24}, {0, 6, 5}, {-17, 11, -11}, {-17, 15, -9},
                                     {-17, 19, -11}, {-17, 23, -11}, {13, 11, 13},
                                     {15, 16, -5}, {13, 16, 13}}) {
    for (bool up : {false, true}) {
      CHECK(mesh.FindPath(up ? start : goal, up ? goal : start, &path));
      for (size_t i = 1; i < path.size(); ++i) {
        const vec3 d = path[i] - path[i - 1];
        CHECK(std::abs(d.y) <= glm::length(glm::vec2(d.x, d.z)) * constants::kMaxWalkSlope + 0.01f);
      }
    }
  }
  // Real windows: an eye sees through the front wall, feet and a path
  // cannot pass through the sill. The process deck screens the cellar.
  const auto clear = [&](vec3 a, vec3 b) {
    return LineOfSightClear(a, b, s.obstacles, s.walkSurfaces);
  };
  CHECK(clear({-17, 12.5f, -3}, {-17, 12.5f, -6}));
  CHECK(!clear({-17, 11.5f, -3}, {-17, 11.5f, -6}));
  CHECK(!clear({0, 7, 5}, {0, 13, 5}));
  CHECK(!mesh.FindPath(start, {-17, 11, -4}, &path));
  CHECK(!mesh.FindPath(start, {-24, 11, 15}, &path));  // Inside a tank.
}

void CheckDamage() {
  Scene s = GenerateOilRigMap(7);
  const vec3 p = s.units[1].position;
  GameLogic game(s);
  // A real explosion at the spawn cuts the upper plate and drops its
  // occupant onto the cellar, leaving the other figures standing.
  bool cut = false;
  for (const auto& change : PlanExplosion(s, {p, 1.6f, 7})) {
    cut |= change.kind == WorldChangeKind::FloorHole;
    CHECK(game.ApplyWorldChange(change));
  }
  CHECK(cut);
  CHECK(!game.FindUnit(1)->alive && game.FindUnit(1)->knockdownDrop == 5);
  CHECK(game.FindUnit(0)->alive);

  // Removing cover must remove its nav footprint on the next build.
  const vec3 goal(4, 11, -1);
  std::vector<vec3> path;
  CHECK(!Mesh(s).FindPath(p, goal, &path));
  WorldChange remove;
  remove.kind = WorldChangeKind::ObstacleRemoved;
  for (size_t i = 0; i < s.obstacles.size(); ++i) {
    if (s.obstacles[i].bounds.Center() == vec3(4, 11.6f, -1)) remove.target = static_cast<int>(i);
  }
  CHECK(ApplyWorldChange(&s, remove));
  CHECK(Mesh(s).FindPath(p, goal, &path));
}

void CheckFireLane() {
  // The low barricades let a figure see the enemy but catch the burst
  // at chest height. The fallback should move until the lane is clear.
  Scene s = GenerateOilRigMap(7);
  s.units = {s.units[0], s.units[3]};
  s.units[1].id = 1;
  for (float z : {-1.f, 2.f}) {
    s.units[0].position = {-8, 11, z};
    s.units[1].position = {8, 11, z};
    GameLogic game(s);
    CHECK(game.ComputeVisibility(Team::Blue).UnitVisible(1));
    auto request = ai::BuildJevRequest(game, Team::Blue, 1);
    CHECK(request.has_value());
    if (!request) continue;
    CHECK(ai::ApplyJevChoice(&game, *request, ai::DeterministicFallbackChoice(*request)));
    CHECK(game.FindUnit(0)->plan.type == (z < 0 ? PlannedActionType::Move : PlannedActionType::Shoot));
  }
}

void CheckPlanning() {
  Scene s = GenerateOilRigMap(7);
  const auto repeat = GenerateOilRigMap(7), other = GenerateOilRigMap(42);
  CHECK(s.obstacles.size() == repeat.obstacles.size());
  if (s.obstacles.size() != repeat.obstacles.size()) return;
  bool changed = s.obstacles.size() != other.obstacles.size();
  for (size_t i = 0; i < s.obstacles.size(); ++i) {
    CHECK(s.obstacles[i].footprint == repeat.obstacles[i].footprint);
    CHECK(s.obstacles[i].bounds.max == repeat.obstacles[i].bounds.max);
    if (!changed) changed = s.obstacles[i].bounds.max != other.obstacles[i].bounds.max;
  }
  CHECK(changed);
  const auto field = Mesh(s).ComputeReachField({-24, 11, -2.5f}, 20);
  CHECK(field.CoversPoint({-16, 15, -7}, 0.1f));
  CHECK(!field.CoversPoint({-16, 19, -7}, 0.1f));
  CHECK(!field.CoversPoint({-17, 11, -4}, 0.1f));
  for (bool ctf : {false, true}) {
    s.flag.enabled = ctf;
    GameLogic game(s);
    for (int round = 1; round <= 12 && game.Mode() != InputMode::GameOver; ++round) {
      for (Team team : {Team::Blue, Team::Red}) {
        const auto request = ai::BuildJevRequest(game, team, round);
        CHECK(request.has_value());
        if (!request) continue;
        if (round == 1) {
          CHECK(request->actorIds.size() == 3);
          CHECK(std::any_of(request->candidates.begin(), request->candidates.end(),
                            [ctf](const ai::JevCandidate& c) {
            return c.id.find(ctf ? "_flag" : "_advance") != std::string::npos;
          }));
        }
        CHECK(ai::ApplyJevChoice(&game, *request, ai::DeterministicFallbackChoice(*request)));
      }
      CHECK(game.CanCommitRound());
      game.CommitRound();
      game.Update(20.0f);
      CHECK(game.Mode() == InputMode::GameOver || game.RoundNumber() == round + 1);
    }
    CHECK(game.Mode() == InputMode::GameOver);
    CHECK(std::any_of(game.GetScene().units.begin(), game.GetScene().units.end(),
                      [](const Unit& u) { return std::abs(u.position.x) < 30; }));
  }
}
}  // namespace

int main() {
  for (uint32_t seed : {1u, 7u, 42u, 2024u}) CheckLayout(seed);
  CheckFireLane();
  CheckPlanning();
  CheckDamage();
  return g_failures ? 1 : 0;
}
