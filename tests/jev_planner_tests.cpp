#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "ai/JevPlanner.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "OldSizeConfig.h"
#include <vector>
#include "test_shard.h"

namespace {

int failures = 0;
#define CHECK(condition)                                                                     \
  do {                                                                                       \
    if (!(condition)) {                                                                      \
      std::fprintf(stderr, "%s:%d: check failed: %s\n", __FILE__, __LINE__, #condition); \
      ++failures;                                                                            \
    }                                                                                        \
  } while (false)

using tactics::GameLogic;
using tactics::InputMode;
using tactics::PlannedActionType;
using tactics::Scene;
using tactics::Team;
using tactics::Unit;
using tactics::ai::ApplyJevChoice;
using tactics::ai::BuildJevRequest;
using tactics::ai::DeterministicFallbackChoice;
using tactics::ai::JevActionKind;

// Plans a pass for every unplanned figure of `team` (the opponent's turn is
// not what these scenarios measure, and its planning is the slow part).
void PassTeam(GameLogic* game, Team team) {
  for (const Unit& unit : game->GetScene().units) {
    if (unit.team != team || !unit.alive || unit.plan.type != PlannedActionType::None) continue;
    game->ClickUnit(unit.id, team);
    game->ChoosePass();
  }
}

// Any legal option of `actorId` in `request` (wait is only offered with contact).
std::string AnyChoiceFor(const tactics::ai::JevRequest& request, int actorId) {
  for (const auto& candidate : request.candidates) {
    if (candidate.actorId == actorId) return candidate.id;
  }
  return "";
}

Scene TwoUnitScene(float distance, bool faceEachOther) {
  Scene scene;
  scene.mapHalfExtent = 30.0f;
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = {-distance * 0.5f, 0.0f, 0.0f};
  blue.facingYaw = faceEachOther ? 0.0f : 3.14159265f;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = {distance * 0.5f, 0.0f, 0.0f};
  red.facingYaw = faceEachOther ? 3.14159265f : 0.0f;
  scene.units.push_back(red);
  return scene;
}

void TestIncrementalBuilderMatchesBlockingBuild() {
  GameLogic game(TwoUnitScene(24.0f, false));
  const auto expected = BuildJevRequest(game, Team::Blue, 7);
  tactics::ai::JevRequestBuilder builder(game, Team::Blue, 7);
  int steps = 1;
  while (!builder.Step(0.0)) ++steps;  // zero budget: one candidate per step
  const auto actual = builder.Finish();
  CHECK(expected.has_value() && actual.has_value());
  CHECK(steps > 1);
  CHECK(actual->json == expected->json);
}

void TestBoundedCandidatesUseNormalLegalPath() {
  GameLogic game(TwoUnitScene(24.0f, false));
  const auto request = BuildJevRequest(game, Team::Blue, 1);
  CHECK(request.has_value());
  CHECK(request->candidates.size() <= 28);
  bool foundMove = false;
  bool foundWait = false;
  for (const auto& candidate : request->candidates) {
    foundMove |= candidate.kind == JevActionKind::Move;
    foundWait |= candidate.kind == JevActionKind::Wait;
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, {candidate.id}));
    CHECK(copy.FindUnit(0)->plan.type != PlannedActionType::None);
  }
  CHECK(foundMove);
  CHECK(!foundWait);  // No enemy known: a figure that can move must move (issue #246).
}

void TestShootCandidateIsFullBurstAndStateDescribesWeapons() {
  GameLogic game(TwoUnitScene(10.0f, true));
  const auto request = BuildJevRequest(game, Team::Blue, 3);
  CHECK(request.has_value());
  const auto shoot = std::find_if(request->candidates.begin(), request->candidates.end(),
                                  [](const auto& c) { return c.kind == JevActionKind::Shoot; });
  CHECK(shoot != request->candidates.end());
  if (shoot != request->candidates.end()) {
    CHECK(shoot->shots == tactics::MaxShotsPerAction(game.FindUnit(0)->weapon,
                                                     tactics::constants::kRoundDuration));
    CHECK(shoot->shots > 1);
    CHECK(shoot->description.find("hit chance") != std::string::npos);
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, {shoot->id}));
    CHECK(copy.FindUnit(0)->plan.shots == shoot->shots);
  }
  CHECK(request->json.find("scatter_half_angle_deg") != std::string::npos);
  CHECK(request->json.find("max_burst") != std::string::npos);
  CHECK(request->json.find("friendly fire") != std::string::npos);
}

void TestGrenadeThrowIsOfferedWithFuseAndSupplyInfo() {
  GameLogic game(TwoUnitScene(10.0f, true));
  const auto request = BuildJevRequest(game, Team::Blue, 5);
  CHECK(request.has_value());
  const auto throwOption =
      std::find_if(request->candidates.begin(), request->candidates.end(),
                   [](const auto& c) { return c.kind == JevActionKind::Throw; });
  CHECK(throwOption != request->candidates.end());
  if (throwOption != request->candidates.end()) {
    CHECK(throwOption->description.find("detonates") != std::string::npos);
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, {throwOption->id}));
    CHECK(copy.FindUnit(0)->plan.type == PlannedActionType::Throw);
  }
  CHECK(request->json.find("grenade_fuse_s") != std::string::npos);
  CHECK(request->json.find("\"grenades\":2") != std::string::npos);

  // Out of grenades: no throw is offered.
  Scene empty = TwoUnitScene(10.0f, true);
  empty.units[0].grenades = 0;
  GameLogic dry(empty);
  const auto dryRequest = BuildJevRequest(dry, Team::Blue, 6);
  CHECK(dryRequest.has_value());
  for (const auto& c : dryRequest->candidates) CHECK(c.kind != JevActionKind::Throw);

  // Enemy on top of our own figure: the blast would catch us, so no throw.
  Scene close = TwoUnitScene(2.0f, true);
  GameLogic near(close);
  near.SetFriendlyFireEnabled(true);
  const auto nearRequest = BuildJevRequest(near, Team::Blue, 7);
  CHECK(nearRequest.has_value());
  for (const auto& c : nearRequest->candidates) CHECK(c.kind != JevActionKind::Throw);
}

// Regression: a stale shoot choice (target gone) used to make the whole plan
// "no longer legal" and Retry/fallback could never recover.
void TestStaleShootChoiceFallsBackToHold() {
  GameLogic game(TwoUnitScene(10.0f, true));
  auto request = BuildJevRequest(game, Team::Blue, 3);
  CHECK(request.has_value());
  auto shoot = std::find_if(request->candidates.begin(), request->candidates.end(),
                            [](const auto& c) { return c.kind == JevActionKind::Shoot; });
  CHECK(shoot != request->candidates.end());
  if (shoot == request->candidates.end()) return;
  shoot->targetId = 999;
  GameLogic copy = game;
  CHECK(ApplyJevChoice(&copy, *request, {shoot->id}));
  CHECK(copy.FindUnit(0)->plan.type != PlannedActionType::None);
  GameLogic viaFallback = game;
  CHECK(ApplyJevChoice(&viaFallback, *request, DeterministicFallbackChoice(*request)));
  CHECK(viaFallback.FindUnit(0)->plan.type != PlannedActionType::None);
}

void TestMapGhostsAndTacticalMovesAreCommunicated() {
  Scene scene = TwoUnitScene(20.0f, true);
  tactics::Obstacle wall;
  wall.bounds.min = {-2.0f, 0.0f, 2.0f};
  wall.bounds.max = {2.0f, 3.0f, 4.0f};
  scene.obstacles.push_back(wall);
  GameLogic game(scene);
  game.UpdateSightingMemory(1.0f);  // Blue sights red.
  game.FindUnit(0)->facingYaw = 3.14159265f;  // Turn away: red leaves view.
  const auto request = BuildJevRequest(game, Team::Blue, 4);
  CHECK(request.has_value());
  CHECK(request->json.find("\"grid\":[") != std::string::npos);
  CHECK(request->json.find("\"obstacles\":[{\"id\":0") != std::string::npos);
  CHECK(request->json.find("\"ghosts\":[{\"id\":1") != std::string::npos);
  CHECK(request->json.find("\"playbook\"") != std::string::npos);
  CHECK(request->json.find("visible_enemies\":[]") != std::string::npos);
  bool hunt = false;
  for (const auto& c : request->candidates) hunt |= c.id == "f0_hunt_1";
  CHECK(hunt);
  bool cover = false;
  for (const auto& c : request->candidates) cover |= c.id == "f0_cover_0";
  CHECK(cover);
  CHECK(request->json.find("exposure") != std::string::npos ||
        request->json.find("no enemy is currently visible") != std::string::npos);
}

void TestGhostSurvivesLaterTurnsAndShotsRevealShooter() {
  Scene scene = TwoUnitScene(40.0f, true);
  GameLogic game(scene);
  game.UpdateSightingMemory(1.0f);  // Blue sights red covertly in round 1.
  CHECK(game.Sightings(Team::Blue, 1).size() > 0);
  game.FindUnit(0)->facingYaw = 3.14159265f;  // Blue turns away: red leaves view.
  for (int round = 0; round < 2; ++round) {
    game.ClickUnit(0, Team::Blue);
    game.ChoosePass();
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    CHECK(game.CanCommitRound());
    game.CommitRound();
    game.Update(10.0f);
    if (game.Mode() == InputMode::GameOver) return;
  }
  // Two turns later the turn-local sightings are gone, but Jev still knows.
  CHECK(game.Sightings(Team::Blue, 1).empty());
  const auto contact = game.LastKnownContact(Team::Blue, 1);
  CHECK(contact.has_value());
  const auto request = BuildJevRequest(game, Team::Blue, 5);
  CHECK(request.has_value());
  CHECK(request->json.find("\"ghosts\":[{\"id\":1") != std::string::npos);
  CHECK(request->json.find("\"rounds_ago\":") != std::string::npos);
}

void TestCaptureTheFlagIsExplained() {
  Scene scene = TwoUnitScene(24.0f, false);
  GameLogic plain(scene);
  const auto off = BuildJevRequest(plain, Team::Blue, 1);
  CHECK(off.has_value());
  CHECK(off->json.find("\"flag\":null") != std::string::npos);
  CHECK(off->json.find("Capture the flag") == std::string::npos);

  scene.flag.enabled = true;
  scene.flag.position = glm::vec3(-6.0f, 0.0f, 0.0f);
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Blue, 1);
  CHECK(request.has_value());
  CHECK(request->json.find("Capture the flag") != std::string::npos);
  CHECK(request->json.find("\"status\":\"at_rest\"") != std::string::npos);
  CHECK(request->json.find("\"win_on_grab\":true") != std::string::npos);
  const auto flag = std::find_if(request->candidates.begin(), request->candidates.end(),
                                 [](const auto& c) { return c.id == "f0_flag"; });
  CHECK(flag != request->candidates.end());
  if (flag != request->candidates.end()) {
    CHECK(flag->description.find("wins the match immediately") != std::string::npos);
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, {flag->id}));
  }
}

// Issue #367: in CTF the squad heads for the flag from different roles and
// does not stack on one spot or one corner.
void TestJevCtfSquadSpreadsAcrossRoles() {
  Scene scene = TwoUnitScene(24.0f, false);
  scene.mapHalfExtent = 40.0f;
  for (Unit& u : scene.units) {
    if (u.team == Team::Red) u.position = {38.0f, 0.0f, 38.0f};
  }
  scene.flag.enabled = true;
  scene.flag.position = glm::vec3(10.0f, 0.0f, 0.0f);
  for (int i = 0; i < 3; ++i) {
    Unit u;
    u.id = 2 + i;
    u.team = Team::Blue;
    u.position = {-20.0f, 0.0f, -6.0f + 6.0f * static_cast<float>(i)};
    scene.units.push_back(u);
  }
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Blue, 5);
  CHECK(request.has_value());
  if (!request) return;
  CHECK(request->json.find("\"role\":\"attacker\"") != std::string::npos);
  CHECK(request->json.find("\"role\":\"flanker_left\"") != std::string::npos);
  int flanks = 0;
  for (const auto& c : request->candidates) {
    if (c.id.size() > 6 && c.id.compare(c.id.size() - 6, 6, "_flank") == 0) ++flanks;
  }
  CHECK(flanks >= 2);

  // Ignore shots: this checks movement toward the objective.
  tactics::ai::JevRequest moveOnly = *request;
  moveOnly.candidates.erase(
      std::remove_if(moveOnly.candidates.begin(), moveOnly.candidates.end(),
                     [](const auto& c) { return c.kind == tactics::ai::JevActionKind::Shoot; }),
      moveOnly.candidates.end());
  const auto choice = DeterministicFallbackChoice(moveOnly);
  CHECK(choice.size() == request->actorIds.size());
  GameLogic copy = game;
  CHECK(ApplyJevChoice(&copy, *request, choice));
  // Chosen destinations are distinct and not all in one corner.
  std::vector<glm::vec3> dests;
  for (const auto& id : choice) {
    for (const auto& c : request->candidates) {
      if (c.id == id && c.kind == tactics::ai::JevActionKind::Move) {
        dests.push_back(c.routeGoal ? *c.routeGoal : c.destination);
      }
    }
  }
  float minZ = 1e9f, maxZ = -1e9f;
  for (size_t i = 0; i < dests.size(); ++i) {
    minZ = std::min(minZ, dests[i].z);
    maxZ = std::max(maxZ, dests[i].z);
    for (size_t j = i + 1; j < dests.size(); ++j) {
      CHECK(glm::distance(dests[i], dests[j]) > 1.0f);
    }
  }
  CHECK(maxZ - minZ > 4.0f);
}

void TestWholeSquadIsPlannedAtOnce() {
  Scene scene = TwoUnitScene(24.0f, false);
  Unit second;
  second.id = 2;
  second.team = Team::Blue;
  second.position = {-12.0f, 0.0f, 6.0f};
  scene.units.push_back(second);
  tactics::Obstacle wall;
  wall.bounds.min = {-1.0f, 0.0f, 2.0f};
  wall.bounds.max = {1.0f, 3.0f, 4.0f};
  scene.obstacles.push_back(wall);
  GameLogic game(scene);

  const auto request = BuildJevRequest(game, Team::Blue, 9);
  CHECK(request.has_value());
  CHECK(request->actorIds.size() == 2);
  CHECK(request->json.find("\"acting_figures\":[0,2]") != std::string::npos);
  CHECK(request->json.find("\"figure\":2") != std::string::npos);
  // Higher-res map: 0.75-unit cells (rounded to the map), with cell size given.
  CHECK(request->json.find("\"grid_cells\":80") != std::string::npos);
  CHECK(request->json.find("\"cell_size\":") != std::string::npos);

  const auto fallback = DeterministicFallbackChoice(*request);
  CHECK(fallback.size() == 2);
  GameLogic copy = game;
  CHECK(ApplyJevChoice(&copy, *request, fallback));
  CHECK(copy.FindUnit(0)->plan.type != PlannedActionType::None);
  CHECK(copy.FindUnit(2)->plan.type != PlannedActionType::None);
  CHECK(copy.CanCommitRound() == false);  // Red is not planned yet.

  // Incomplete, duplicate-figure and unknown plans change nothing.
  GameLogic untouched = game;
  CHECK(!ApplyJevChoice(&untouched, *request, {fallback[0]}));
  CHECK(!ApplyJevChoice(&untouched, *request, {fallback[0], fallback[0]}));
  CHECK(!ApplyJevChoice(&untouched, *request, {fallback[0], "f2_teleport"}));
  CHECK(untouched.FindUnit(0)->plan.type == PlannedActionType::None);
  CHECK(untouched.FindUnit(2)->plan.type == PlannedActionType::None);
}

void TestHiddenEnemyNeverSerialized() {
  GameLogic game(TwoUnitScene(17.25f, false));
  const auto request = BuildJevRequest(game, Team::Blue, 2);
  CHECK(request.has_value());
  CHECK(request->json.find("visible_enemies\":[]") != std::string::npos);
  CHECK(request->json.find("\"position\":[8.63") == std::string::npos);
  for (const auto& candidate : request->candidates) {
    CHECK(candidate.kind != JevActionKind::Shoot);
  }
}

void TestInvalidAndStaleResponsesDoNotMutate() {
  GameLogic game(TwoUnitScene(8.0f, true));
  const auto request = BuildJevRequest(game, Team::Blue, 3);
  CHECK(request.has_value());
  CHECK(!ApplyJevChoice(&game, *request, {"invented_action"}));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::None);

  GameLogic advanced = game;
  auto snapshot = advanced.ExportState();
  snapshot.roundNumber += 1;
  CHECK(advanced.ImportState(snapshot));
  CHECK(!ApplyJevChoice(&advanced, *request, DeterministicFallbackChoice(*request)));
  CHECK(advanced.FindUnit(0)->plan.type == PlannedActionType::None);
}

void TestPlayerVsAiTurnAutomaticallyBecomesCommittable() {
  GameLogic game(TwoUnitScene(8.0f, true));
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  const auto red = BuildJevRequest(game, Team::Red, 4);
  CHECK(red.has_value());
  CHECK(ApplyJevChoice(&game, *red, DeterministicFallbackChoice(*red)));
  CHECK(game.CanCommitRound());
  game.SetShotRollSource([] { return 0.0f; });
  game.CommitRound();
  game.Update(10.0f);  // Bursts are paced in real time; fast-forward the round.
  CHECK(game.Mode() == InputMode::GameOver);
  // Blue passed, but the default playbook lets an idle figure return fire, so
  // the duel may end in mutual elimination (no winner) -- never a Blue win.
  CHECK(game.Winner() != Team::Blue);
  CHECK(!game.FindUnit(0)->alive);
}

void TestCompleteAiVsAiMatchAndTerminalStop() {
  GameLogic game(TwoUnitScene(8.0f, true));
  game.SetShotRollSource([] { return 0.0f; });

  const auto blue = BuildJevRequest(game, Team::Blue, 5);
  CHECK(blue.has_value());
  bool blueHasShoot = false;
  for (const auto& candidate : blue->candidates) blueHasShoot |= candidate.kind == JevActionKind::Shoot;
  CHECK(blueHasShoot);
  CHECK(ApplyJevChoice(&game, *blue, DeterministicFallbackChoice(*blue)));

  const auto red = BuildJevRequest(game, Team::Red, 6);
  CHECK(red.has_value());
  CHECK(ApplyJevChoice(&game, *red, DeterministicFallbackChoice(*red)));
  CHECK(game.CanCommitRound());
  game.CommitRound();
  game.Update(10.0f);  // Bursts are paced in real time; fast-forward the round.

  CHECK(game.Mode() == InputMode::GameOver);
  CHECK(!game.Winner().has_value());  // Simultaneous mutual elimination is a complete draw.
  CHECK(!BuildJevRequest(game, Team::Blue, 7).has_value());
  CHECK(!BuildJevRequest(game, Team::Red, 8).has_value());
}

}  // namespace

// Issue #209: Jev figures at the foot of the raised highway ramp used to be
// sent to ground-level goals beneath the rising slab, walking "through" it.
// Every move must now stay on a walkable surface (never at grade under a deck
// without headroom), and the ramp-ward bearing must climb the ramp.
void TestJevMovesNeverCrossRampSlab() {
  tactics::MapGeneratorConfig config = tactics::OldSizeConfig();
  config.arteryCount = 2;
  config.elevatedHighway = tactics::OverpassMode::On;
  config.overpassLayout = tactics::OverpassLayout::RampUpRampDown;
  Scene scene = tactics::GenerateUrbanMap(7, config);
  const tactics::WalkSurface& foot = scene.walkSurfaces[0];
  glm::vec3 center(0.0f);
  for (const glm::vec3& v : foot.vertices) center += v;
  center /= static_cast<float>(foot.vertices.size());
  scene.units.clear();
  for (int i = 0; i < 3; ++i) {
    Unit red;
    red.id = i;
    red.team = Team::Red;
    red.position = {center.x + 3.0f * static_cast<float>(i), 0.0f, center.z};
    red.position.y = tactics::SurfaceHeightAt(foot, red.position.x, red.position.z);
    scene.units.push_back(red);
  }
  Unit blue;
  blue.id = 10;
  blue.team = Team::Blue;
  blue.position = {60.0f, 0.0f, -18.0f};
  scene.units.push_back(blue);
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Red, 1);
  CHECK(request.has_value());
  bool climbed = false;
  for (const auto& candidate : request->candidates) {
    if (candidate.kind != JevActionKind::Move) continue;
    std::vector<std::string> choices;
    for (int id : request->actorIds) {
      choices.push_back(id == candidate.actorId ? candidate.id : AnyChoiceFor(*request, id));
    }
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, choices));
    const auto& path = copy.FindUnit(candidate.actorId)->plan.movePath;
    if (path.empty()) continue;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      for (int k = 0; k <= 4; ++k) {
        const glm::vec3 q = path[i] + (path[i + 1] - path[i]) * (static_cast<float>(k) / 4.0f);
        // Standing on a surface, or on ground with real headroom above.
        CHECK(!copy.GetNavMesh().GroundUnderLowDeck(q.x, q.z) ||
              q.y > scene.ground.HeightAt(q.x, q.z) + 0.3f);
      }
    }
    climbed |= path.back().y > 1.0f;
  }
  CHECK(climbed);
}

// Issue #245: figures pressed against a wall of a lower or higher terrain
// level used to be offered moves that clamp to ~zero movement. Sweep figures
// across a leveled urban map: every offered move must make real progress, and
// a figure with any legal move must be offered one.
void TestJevMovesMakeProgressAcrossTerrainLevels() {
  tactics::MapGeneratorConfig config;
  config.terrainLevelCount = 2;
  Scene base = tactics::GenerateUrbanMap(11, config);
  int sampled = 0;
  for (float x = -40.0f; x <= 40.0f; x += 16.0f) {
    for (float z = -40.0f; z <= 40.0f; z += 16.0f) {
      Scene scene = base;
      scene.units.clear();
      Unit red;
      red.id = 0;
      red.team = Team::Red;
      red.position = {x, scene.ground.HeightAt(x, z), z};
      scene.units.push_back(red);
      Unit blue;
      blue.id = 1;
      blue.team = Team::Blue;
      blue.position = {-x * 0.5f + 3.0f, 0.0f, -z * 0.5f + 3.0f};
      blue.position.y = scene.ground.HeightAt(blue.position.x, blue.position.z);
      scene.units.push_back(blue);
      GameLogic game(scene);
      const auto request = BuildJevRequest(game, Team::Red, 1);
      if (!request) continue;
      ++sampled;
      for (const auto& candidate : request->candidates) {
        if (candidate.kind != JevActionKind::Move) continue;
        const float dx = candidate.destination.x - x;
        const float dz = candidate.destination.z - z;
        CHECK(std::hypot(dx, dz) >= 1.0f);
      }
    }
  }
  CHECK(sampled > 0);
}

// The plateau layout these tests rely on belongs to the pre-#224 4x4 city.
tactics::MapGeneratorConfig Seed7Config() {
  tactics::MapGeneratorConfig config = tactics::OldSizeConfig();
  config.extraArteries = 0;
  return config;
}

// Seed 7 with Blue on its western high plateau. The issue #245 spawn corner
// (and the graded road beside it) lies past the round map's playable circle
// (issue #398), so Blue starts further in on the same plateau, beside the
// terrain stairs whose head is at (-40.0, -39.0) (the level edges bend
// since #517; the plateau is now two levels up).
Scene Seed7PlateauScene() {
  Scene scene = tactics::GenerateUrbanMap(7, Seed7Config());
  scene.spawnHints.blue = glm::vec2(-38.0f, -32.0f);
  tactics::ApplySpawnHints(&scene);
  return scene;
}

// Seed 7 starts Blue on a high plateau (issue #245). Its exits -- a road
// graded through the cliff, which is part of the heightfield/road rendering
// rather than Scene::walkSurfaces, or the terrain stairs -- are offered as
// connectors. The complete route is longer than one move: first reach the
// connector, then descend it.
// Any connector off the level (graded road or terrain stairs).
constexpr const char* kOffLevelConnector = "connector_";
void TestJevFindsGradedRoadOffTerrainIsland() {
  Scene scene = Seed7PlateauScene();
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Blue, 1);
  CHECK(request.has_value());
  Scene atRamp = scene;
  for (int actorId : request->actorIds) {
    const auto connector = std::find_if(
        request->candidates.begin(), request->candidates.end(), [&](const auto& candidate) {
          return candidate.actorId == actorId && candidate.kind == JevActionKind::Move &&
                 candidate.id.find(kOffLevelConnector) != std::string::npos;
        });
    CHECK(connector != request->candidates.end());
    if (connector != request->candidates.end()) {
      auto unit = std::find_if(atRamp.units.begin(), atRamp.units.end(),
                              [&](const Unit& u) { return u.id == actorId; });
      unit->position = connector->destination;
    }
  }

  GameLogic rampGame(atRamp);
  const auto rampRequest = BuildJevRequest(rampGame, Team::Blue, 2);
  CHECK(rampRequest.has_value());
  for (int actorId : rampRequest->actorIds) {
    const Unit* actor = rampGame.FindUnit(actorId);
    bool foundDescent = false;
    for (const auto& candidate : rampRequest->candidates) {
      if (candidate.actorId != actorId || candidate.kind != JevActionKind::Move ||
          candidate.id.find(kOffLevelConnector) == std::string::npos) {
        continue;
      }
      foundDescent |= candidate.destination.y < actor->position.y - 3.0f;
    }
    CHECK(foundDescent);
  }
}

// Issue #246: Blue spawns on seed 7's high plateau in Jev vs Jev (CTF). Its
// "flag" option used to be a straight line that ended at the cliff (dropped
// as no-progress), leaving same-level bearings and "wait" -- and a stateless
// Jev that answered wait every round never left. The flag option now follows
// the navmesh route down the graded road and the next rounds continue it, so
// a planner that keeps favouring the flag walks the squad off the plateau and
// steadily closer to the flag. Wait is not offered while no enemy is known.
void TestJevRoutesOffTerrainIslandTowardFlag() {
  Scene scene = Seed7PlateauScene();
  scene.flag.enabled = true;
  // The map centre lies on the plateau itself since #517: the flag waits on
  // the level below instead, past the stairs.
  scene.flag.position = glm::vec3(-42.92f, 0.0f, -58.04f);
  float plateauY = 0.0f;
  for (const Unit& unit : scene.units) {
    if (unit.team == Team::Blue) plateauY = std::max(plateauY, unit.position.y);
  }
  GameLogic game(scene);
  const glm::vec3 flag = game.FlagPosition();
  std::vector<float> lastDistance(32, 1e9f);
  std::vector<float> firstDistance(32, 1e9f);
  std::vector<int> blueIds;
  for (int round = 1; round <= 3; ++round) {
    const auto blue = BuildJevRequest(game, Team::Blue, static_cast<unsigned>(round));
    CHECK(blue.has_value());
    if (!blue) return;
    blueIds = blue->actorIds;
    std::vector<std::string> choices;
    for (int actorId : blue->actorIds) {
      const Unit* actor = game.FindUnit(actorId);
      const std::string flagId = "f" + std::to_string(actorId) + "_flag";
      const auto flagMove = std::find_if(blue->candidates.begin(), blue->candidates.end(),
                                         [&](const auto& c) { return c.id == flagId; });
      CHECK(flagMove != blue->candidates.end());
      if (flagMove == blue->candidates.end()) return;
      bool waitOffered = false;
      for (const auto& c : blue->candidates) {
        waitOffered |= c.actorId == actorId && c.kind == JevActionKind::Wait;
      }
      CHECK(!waitOffered);
      CHECK(flagMove->description.find("route") != std::string::npos);
      // (Off the plateau by the stairs: a squad-mate queued behind another at
      // the stair head may only descend next round, so the descent is
      // checked after the walk, below.)
      (void)actor;
      const float distance =
          std::hypot(flagMove->destination.x - flag.x, flagMove->destination.z - flag.z);
      // A squad-mate held up behind another in the corridor (#267) may stop
      // short for a round, so allow slack per round and require real progress
      // over the whole walk (checked below).
      CHECK(distance < lastDistance[actorId] + 5.0f);
      if (round == 1) firstDistance[actorId] = distance;
      lastDistance[actorId] = distance;
      choices.push_back(flagMove->id);
    }
    CHECK(ApplyJevChoice(&game, *blue, choices));
    PassTeam(&game, Team::Red);
    CHECK(game.CanCommitRound());
    game.CommitRound();
    game.Update(10.0f);
    if (game.Mode() == InputMode::GameOver) break;
  }
  for (int actorId : blueIds) CHECK(lastDistance[actorId] < firstDistance[actorId] - 10.0f);
  for (const Unit& unit : game.GetScene().units) {
    // Down off the plateau, onto the level below it.
    if (unit.team == Team::Blue) CHECK(unit.position.y < plateauY - 3.0f);
  }
}

// Without a flag, the routed "advance" option plays the same role. The
// diagonal route down the road hugs the retaining walls, so its first leg
// ends at the road entrance on the plateau; the next leg descends it.
void TestJevAdvanceRoutesOffTerrainIsland() {
  Scene scene = Seed7PlateauScene();
  GameLogic game(scene);
  std::vector<glm::vec3> spawn(32);
  for (const Unit& unit : scene.units) spawn[unit.id] = unit.position;
  // Squad-mates sharing a road entrance stop a little short of each other (issue #267), so allow extra legs.
  for (int round = 1; round <= 4; ++round) {
    const auto request = BuildJevRequest(game, Team::Blue, static_cast<unsigned>(round));
    CHECK(request.has_value());
    if (!request) return;
    std::vector<std::string> choices;
    for (int actorId : request->actorIds) {
      const std::string id = "f" + std::to_string(actorId) + "_advance";
      const auto advance = std::find_if(request->candidates.begin(), request->candidates.end(),
                                        [&](const auto& c) { return c.id == id; });
      // A squad-mate held up behind another in the corridor (#267) can lose
      // its advance option for a round; it simply stays put that round.
      if (advance == request->candidates.end()) {
        const auto any = std::find_if(request->candidates.begin(), request->candidates.end(),
                                      [&](const auto& c) { return c.actorId == actorId; });
        CHECK(any != request->candidates.end());
        if (any == request->candidates.end()) return;
        choices.push_back(any->id);
        continue;
      }
      CHECK(advance->description.find("route") != std::string::npos);
      choices.push_back(advance->id);
    }
    CHECK(ApplyJevChoice(&game, *request, choices));
    PassTeam(&game, Team::Red);
    CHECK(game.CanCommitRound());
    game.CommitRound();
    game.Update(10.0f);
  }
  int descended = 0;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team != Team::Blue) continue;
    // Off the spawn plateau (the tiers east of it moved with the spilling
    // block relayout, issue #398, so "ground" is relative to the spawn).
    // A crossing (#434) can instead carry a figure on to high ground further
    // east, so only two of the three have to come down.
    if (unit.position.y < spawn[unit.id].y - 1.0f) ++descended;
    CHECK(unit.position.x > spawn[unit.id].x + 10.0f);  // East of the plateau.
  }
  CHECK(descended >= 2);
}

// Wait is withheld only while no enemy is seen or remembered.
void TestJevOffersWaitOnlyWithContact() {
  const auto offers = [](const GameLogic& game, JevActionKind kind) {
    const auto request = BuildJevRequest(game, Team::Blue, 1);
    CHECK(request.has_value());
    if (!request) return false;
    for (const auto& candidate : request->candidates) {
      if (candidate.kind == kind) return true;
    }
    return false;
  };
  GameLogic quiet(TwoUnitScene(24.0f, false));
  CHECK(offers(quiet, JevActionKind::Move));
  CHECK(!offers(quiet, JevActionKind::Wait));
  GameLogic contact(TwoUnitScene(8.0f, true));
  CHECK(offers(contact, JevActionKind::Shoot));
  CHECK(offers(contact, JevActionKind::Wait));
}

// Seed 7111 spawned Red on the ground under a low ramp/deck wedged between
// two buildings; the navmesh blocks that ground, so Red had no move at all
// and sat at the start. Spawn placement must keep figures out of it.
void TestSpawnHintsAvoidGroundUnderLowDecks() {
 for (unsigned seed : {7111u, 8000u}) {
  Scene scene = tactics::GenerateUrbanMap(seed);
  tactics::ApplySpawnHints(&scene);
  scene.flag.enabled = true;
  GameLogic game(scene);
  for (Team team : {Team::Blue, Team::Red}) {
    const auto request = BuildJevRequest(game, team, 1);
    CHECK(request.has_value());
    if (!request) continue;
    for (const Unit& unit : game.GetScene().units) {
      if (unit.team != team) continue;
      bool canMove = false;
      for (const auto& c : request->candidates) {
        canMove |= c.actorId == unit.id && c.kind == JevActionKind::Move;
      }
      CHECK(canMove);
    }
  }
 }
}

// Issue #267: whatever moves the squad picks, the applied plan has no
// figures overlapping while walking (movers fall back to a shorter move,
// another move, or waiting).
void TestJevSquadPlanNeverOverlaps() {
  Scene scene = TwoUnitScene(40.0f, false);
  for (int i = 1; i <= 2; ++i) {
    Unit mate;
    mate.id = 10 + i;
    mate.team = Team::Blue;
    mate.position = {-20.0f + 1.0f * static_cast<float>(i), 0.0f, 0.0f};
    scene.units.push_back(mate);
  }
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Blue, 5);
  CHECK(request.has_value());
  if (!request) return;
  for (const auto& first : request->candidates) {
    if (first.kind != JevActionKind::Move) continue;
    std::vector<std::string> choices;
    for (int id : request->actorIds) {
      choices.push_back(id == first.actorId ? first.id : AnyChoiceFor(*request, id));
    }
    GameLogic copy = game;
    CHECK(ApplyJevChoice(&copy, *request, choices));
    CHECK(!copy.HasPlanOverlap());
  }
}

// Issue #306: Jev vs Jev rounds must never stall on "Planned paths make
// figures overlap" -- every round both squads plan and the round is
// committable, including after queued multi-round legs re-arm.
void TestJevVsJevRoundsNeverStallOnOverlap() {
  for (const int seed : {1, 2, 3, 4}) {
    GameLogic game(tactics::GenerateUrbanMap(seed, tactics::OldSizeConfig()));
    game.SetShotRollSource([] { return 0.5f; });
    for (int round = 0; round < 4 && game.Mode() == InputMode::AwaitingSelection; ++round) {
      for (const Team team : {Team::Blue, Team::Red}) {
        const auto request = BuildJevRequest(game, team, 100 * seed + round);
        if (!request) continue;
        CHECK(ApplyJevChoice(&game, *request, DeterministicFallbackChoice(*request)));
      }
      CHECK(!game.HasPlanOverlap());
      CHECK(game.CanCommitRound());
      if (!game.CanCommitRound()) break;
      game.CommitRound();
      game.Update(20.0f);
    }
  }
}

// Issue #306: a queued multi-round leg that re-arms onto a figure standing in
// its way is dropped (so the owner re-plans it) instead of stalling the round.
void TestQueuedLegIntoFigureIsDroppedNotStalled() {
  Scene scene;
  scene.mapHalfExtent = 30.0f;
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = {-10.0f, 0.0f, 0.0f};
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = {0.0f, 0.0f, 14.0f};
  scene.units.push_back(red);
  GameLogic game(scene);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround({-6.0f, 0.0f, 6.0f}, Team::Blue);
  game.ClickGround({6.0f, 0.0f, 6.0f}, Team::Blue);  // Queued leg; red is clear of it for now.
  game.FinishMovePlan();
  CHECK(!game.FindUnit(0)->plan.queuedLegs.empty());
  // Red then walks onto the queued leg's line, so the leg runs into it later.
  game.ClickUnit(1, Team::Red);
  game.ChooseMove();
  game.ClickGround({0.0f, 0.0f, 6.0f}, Team::Red);
  game.FinishMovePlan();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  game.Update(20.0f);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  CHECK(!game.HasPlanOverlap());
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::None);
}

const tactics::ai::JevCandidate* ArtifactOption(const tactics::ai::JevRequest& request, int actorId) {
  for (const auto& candidate : request.candidates) {
    if (candidate.actorId == actorId &&
        candidate.id == "f" + std::to_string(actorId) + "_artifact") {
      return &candidate;
    }
  }
  return nullptr;
}

// Each figure goes for its own artifact, even one only a step away, and the
// fallback takes that option.
void TestJevSplitsArtifactsAcrossSquad() {
  Scene scene = TwoUnitScene(40.0f, false);
  Unit mate = scene.units[0];
  mate.id = 2;
  mate.position.z = 3.0f;
  scene.units.push_back(mate);
  scene.artifacts.count = 0;
  // Behind blue (which faces -X): figure 0 sees both; one is a step away.
  scene.artifacts.positions = {{-21.0f, 0.0f, 0.0f}, {-28.0f, 0.0f, 3.0f}};
  GameLogic game(scene);
  const auto request = BuildJevRequest(game, Team::Blue, 1);
  CHECK(request.has_value());
  if (!request) return;
  const auto* first = ArtifactOption(*request, 0);
  const auto* second = ArtifactOption(*request, 2);
  CHECK(first && second);
  if (!first || !second) return;
  CHECK(std::fabs(first->destination.x + 21.0f) < 0.2f);
  CHECK(second->destination.x < -24.0f);
  const auto choices = DeterministicFallbackChoice(*request);
  CHECK(choices == std::vector<std::string>({"f0_artifact", "f2_artifact"}));
  CHECK(request->json.find("your score is the artifacts") != std::string::npos);
}

// An artifact seen earlier and now out of view has no marker, but is still
// offered at the remembered spot.
void TestJevReturnsForRememberedArtifact() {
  Scene scene = TwoUnitScene(40.0f, false);
  scene.artifacts.count = 0;
  scene.artifacts.positions = {{-25.0f, 0.0f, 0.0f}};
  GameLogic game(scene);
  game.UpdateSightingMemory(0.0f);  // Records what is in view.
  CHECK(game.ArtifactGhost(Team::Blue, 0, nullptr));
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround({-17.0f, 0.0f, 0.0f}, Team::Blue);  // Walks off, facing away.
  game.FinishMovePlan();
  PassTeam(&game, Team::Red);
  game.CommitRound();
  game.Update(20.0f);
  CHECK(!game.ArtifactVisibleTo(Team::Blue, 0));
  const auto request = BuildJevRequest(game, Team::Blue, 2);
  CHECK(request.has_value());
  if (!request) return;
  CHECK(ArtifactOption(*request, 0) != nullptr);
  CHECK(request->json.find("\"source\":\"remembered\"") != std::string::npos);
}

int main(int argc, char** argv) {
  const std::vector<TestCase> cases = {
      TBG_TEST(TestIncrementalBuilderMatchesBlockingBuild),
      TBG_TEST(TestBoundedCandidatesUseNormalLegalPath),
      TBG_TEST(TestShootCandidateIsFullBurstAndStateDescribesWeapons),
      TBG_TEST(TestGrenadeThrowIsOfferedWithFuseAndSupplyInfo),
      TBG_TEST(TestStaleShootChoiceFallsBackToHold),
      TBG_TEST(TestMapGhostsAndTacticalMovesAreCommunicated),
      TBG_TEST(TestGhostSurvivesLaterTurnsAndShotsRevealShooter),
      TBG_TEST(TestCaptureTheFlagIsExplained),
      TBG_TEST(TestJevCtfSquadSpreadsAcrossRoles),
      TBG_TEST(TestWholeSquadIsPlannedAtOnce),
      TBG_TEST(TestHiddenEnemyNeverSerialized),
      TBG_TEST(TestInvalidAndStaleResponsesDoNotMutate),
      TBG_TEST(TestPlayerVsAiTurnAutomaticallyBecomesCommittable),
      TBG_TEST(TestCompleteAiVsAiMatchAndTerminalStop),
      TBG_TEST(TestJevMovesNeverCrossRampSlab),
      TBG_TEST(TestJevMovesMakeProgressAcrossTerrainLevels),
      TBG_TEST(TestJevFindsGradedRoadOffTerrainIsland),
      TBG_TEST(TestJevRoutesOffTerrainIslandTowardFlag),
      TBG_TEST(TestJevAdvanceRoutesOffTerrainIsland),
      TBG_TEST(TestJevOffersWaitOnlyWithContact),
      TBG_TEST(TestSpawnHintsAvoidGroundUnderLowDecks),
      TBG_TEST(TestJevSquadPlanNeverOverlaps),
      TBG_TEST(TestJevVsJevRoundsNeverStallOnOverlap),
      TBG_TEST(TestQueuedLegIntoFigureIsDroppedNotStalled),
      TBG_TEST(TestJevSplitsArtifactsAcrossSquad),
      TBG_TEST(TestJevReturnsForRememberedArtifact),
  };
  if (!RunSelectedTests(argc, argv, cases)) return 2;
  if (failures == 0) {
    std::puts("All Jev planner scenarios passed.");
    return 0;
  }
  std::fprintf(stderr, "%d Jev planner check(s) failed.\n", failures);
  return 1;
}
