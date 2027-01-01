// Exterior wall ladders (issue #559): generator placement, the climb as a
// traversal the planner, the move boundary and the server price alike,
// climbs that outlast a turn (the figure stays on the rungs), no shooting
// while climbing, being shot off, and sections coming off with their wall.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "game/ActionChain.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/Ladder.h"
#include "game/MapGenerator.h"
#include "game/NavMesh.h"
#include "game/WorldChange.h"
#include "net/ActionApply.h"
#include "net/RemoteClient.h"
#include "server/GameSession.h"
#include "test_util.h"

namespace {
using namespace tactics;

constexpr float kStorey = 3.0f;
constexpr int kStoreys = 6;
constexpr float kRoof = kStorey * kStoreys;

// A six-storey block east of x = 0 (one solid prism per storey, so a blast
// can take one storey's wall), its roof walkable, and a caged ladder on
// its west wall. Blue starts on the street west of it.
Scene Tower(glm::vec3 start = {-3, 0, 0}, bool caged = true) {
  Scene scene;
  scene.mapHalfExtent = 40.0f;
  scene.units.resize(2);
  scene.units[0].id = 0;
  scene.units[0].position = start;
  scene.units[1].id = 1;
  scene.units[1].team = Team::Red;
  scene.units[1].position = {-25, 0, 25};
  for (int k = 0; k < kStoreys; ++k) {
    scene.obstacles.push_back(
        Obstacle{AABB{{0, kStorey * k, -4}, {6, kStorey * (k + 1), 4}}});
  }
  WalkSurface roof;
  roof.vertices = {{0, kRoof, -4}, {6, kRoof, -4}, {6, kRoof, 4}, {0, kRoof, 4}};
  scene.walkSurfaces.push_back(roof);
  std::vector<float> breaks;
  for (int k = 1; k < kStoreys; ++k) breaks.push_back(kStorey * k);
  scene.ladders.push_back(
      MakeWallLadder({0, 0}, {-1, 0}, 0.0f, kRoof, kRoof, 0.0f, breaks, caged, -1));
  return scene;
}

bool Plan(GameLogic& game, glm::vec3 dest, std::string* why = nullptr) {
  net::Action action;
  action.kind = net::ActionKind::Move;
  action.unit = 0;
  action.waypoints = {dest};
  std::string reason;
  const bool ok = net::ApplyPlanAction(game, Team::Blue, action, &reason);
  if (why) *why = reason;
  return ok;
}

void PlayRound(GameLogic& game) {
  game.SetPlaybook(Team::Blue, SquadPlaybook::Passive());
  game.SetPlaybook(Team::Red, SquadPlaybook::Passive());
  game.FindUnit(1)->plan.type = PlannedActionType::Pass;
  // A climber whose carry no longer fills the turn just holds after it.
  Unit& blue = *game.FindUnit(0);
  if (NeedsPlan(blue) && blue.plan.type == PlannedActionType::None) {
    blue.plan.type = PlannedActionType::Pass;
  }
  CHECK(game.CanCommitRound());
  game.CommitRound();
  for (int i = 0; i < 400 && game.Mode() == InputMode::Executing; ++i) {
    game.Update(constants::kSimStepSeconds);
  }
  CHECK(game.Mode() != InputMode::Executing);
}

bool Near(float a, float b, float eps = 0.02f) { return std::abs(a - b) <= eps; }

// What climbing costs: walk to the foot, then the crossing (mount, rise,
// over the lip), in run units at 4 per second.
constexpr float kWalkIn = 3.0f - (constants::kAgentRadius + 0.15f);
constexpr float kLadderSeconds =
    constants::kLadderMountSeconds + kRoof * constants::kLadderSecondsPerMetre +
    constants::kLadderOverSeconds;

void TestClimbUpAcrossTurns() {
  GameLogic game(Tower());
  const WallLadder ladder = game.GetScene().ladders[0];
  CHECK(ladder.sections.size() == static_cast<size_t>(kStoreys));
  // A click on the roof: the leg ends at the ladder's landing, the climb
  // running past this turn.
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround({3, kRoof, 0}, Team::Blue);
  game.FinishMovePlan();
  const Unit& blue = *game.FindUnit(0);
  CHECK(blue.plan.type == PlannedActionType::Move);
  CHECK(!blue.plan.movePath.empty() &&
        glm::distance(blue.plan.movePath.back(), ladder.landing) < 0.01f);
  CHECK(blue.plan.moveRides.size() == 1);
  if (blue.plan.moveRides.size() != 1) return;
  CHECK(blue.plan.moveRides[0].traversal.link.kind == TraversalKind::Ladder);
  const float cost = MovePathCost(blue.plan.movePath, blue.plan.moveRides, blue.runSpeed);
  CHECK(Near(cost, kWalkIn + 4.0f * kLadderSeconds, 0.01f));
  // The turn is spent: nothing chains after it, no later-round legs.
  CHECK(!CanAppendAction(blue));
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround({3, kRoof, 0}, Team::Blue);
  game.ClickGround({4, kRoof, 2}, Team::Blue);
  CHECK(blue.plan.queuedLegs.empty());
  game.FinishMovePlan();

  // What the client sends (the leg's end) the server re-plans identically.
  GameLogic replanned(Tower());
  CHECK(Plan(replanned, ladder.landing));
  CHECK(replanned.FindUnit(0)->plan.movePath.size() == blue.plan.movePath.size());

  PlayRound(replanned);
  const Unit& climber = *replanned.FindUnit(0);
  CHECK(climber.alive);
  CHECK(GameLogic::OnLadder(climber));
  CHECK(climber.traversal.link.kind == TraversalKind::Ladder);
  // 0.6 s walking in, 0.5 s mounting, then a metre a second.
  const float rise1 = 5.0f - kWalkIn / 4.0f - constants::kLadderMountSeconds;
  CHECK(Near(climber.position.y, rise1, 0.05f));
  CHECK(Near(climber.position.x, ladder.foot.x, 0.01f));
  CHECK(!climber.carry.empty());
  CHECK(!NeedsPlan(climber));
  // Facing the wall.
  CHECK(climber.FacingDirection().x > 0.99f);

  // Save and resume mid-ladder: the restored game carries on the same.
  GameSnapshot snap;
  CHECK(DeserializeSnapshot(SerializeSnapshot(replanned.ExportState()), &snap));
  GameLogic restored(Tower());
  CHECK(restored.ImportState(snap));
  CHECK(restored.FindUnit(0)->traversal.link == climber.traversal.link);
  CHECK(Near(restored.FindUnit(0)->traversal.phase, climber.traversal.phase, 1e-5f));

  for (GameLogic* g : {&replanned, &restored}) {
    PlayRound(*g);
    CHECK(Near(g->FindUnit(0)->position.y, rise1 + 5.0f, 0.05f));
    CHECK(GameLogic::OnLadder(*g->FindUnit(0)));
  }
  // Rounds 3-5: the climb finishes on the roof.
  for (int r = 0; r < 3; ++r) {
    PlayRound(replanned);
    PlayRound(restored);
  }
  for (GameLogic* g : {&replanned, &restored}) {
    const Unit& u = *g->FindUnit(0);
    CHECK(!u.traversal.Active());
    CHECK(glm::distance(u.position, ladder.landing) < 0.01f);
    CHECK(u.carry.empty());
  }
}

void TestClimbDown() {
  const WallLadder ladder = Tower().ladders[0];
  GameLogic game(Tower(ladder.landing));
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  game.ClickGround({-3, 0, 0}, Team::Blue);
  game.FinishMovePlan();
  const Unit& blue = *game.FindUnit(0);
  CHECK(!blue.plan.movePath.empty() &&
        glm::distance(blue.plan.movePath.back(), ladder.foot) < 0.01f);
  CHECK(blue.plan.moveRides.size() == 1 &&
        blue.plan.moveRides[0].traversal.link.Descending());
  PlayRound(game);
  // Over the lip (1 s), then 4 s down the rungs.
  CHECK(GameLogic::OnLadder(blue));
  CHECK(Near(blue.position.y, kRoof - (5.0f - constants::kLadderOverSeconds), 0.05f));
  CHECK(blue.FacingDirection().x > 0.99f);  // Still facing the wall.
  for (int r = 0; r < 4; ++r) PlayRound(game);
  CHECK(!blue.traversal.Active());
  CHECK(glm::distance(blue.position, ladder.foot) < 0.01f);
}

void TestMoveBoundaryMark() {
  for (const bool down : {false, true}) {
    const WallLadder ladder = Tower().ladders[0];
    GameLogic game(Tower(down ? ladder.landing : glm::vec3(-3, 0, 0)));
    game.SetMoveFrontierEnabled(true);
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    const auto marks = game.LadderMarks();
    CHECK(marks.size() == 1);
    if (marks.size() != 1) continue;
    // Where this turn's 20 units of budget run out on the ladder.
    const float y = down ? kRoof - (5.0f - constants::kLadderOverSeconds)
                         : 5.0f - kWalkIn / 4.0f - constants::kLadderMountSeconds;
    CHECK(Near(marks[0].point.y, y, 0.05f));
    CHECK(marks[0].ladder == 0);
    CHECK(marks[0].normal.x < -0.99f);
    // The roof (or street) past it is not inside the boundary...
    const ReachField* field = game.MoveFrontier();
    CHECK(field && !field->CoversPoint(down ? ladder.foot : ladder.landing, 0.1f));
    // ...yet clicking it plans the climb.
    game.ClickGround(down ? glm::vec3(-3, 0, 0) : glm::vec3(3, kRoof, 0), Team::Blue);
    CHECK(game.FindUnit(0)->plan.moveRides.size() == 1);
  }
  // A figure parked on the ladder: the mark shows where this turn gets it.
  GameLogic game(Tower());
  CHECK(Plan(game, Tower().ladders[0].landing));
  PlayRound(game);
  game.ClickUnit(0, Team::Blue);
  const auto marks = game.LadderMarks();
  CHECK(marks.size() == 1);
  if (!marks.empty()) CHECK(Near(marks[0].point.y, game.FindUnit(0)->position.y + 5.0f, 0.05f));
}

void TestServerAgrees() {
  const Scene scene = Tower();
  server::GameSession session(scene);
  net::Action move;
  move.kind = net::ActionKind::Move;
  move.unit = 0;
  move.waypoints = {scene.ladders[0].landing};
  CHECK(session.Apply(Team::Blue, move).ok);
  net::Action pass;
  pass.kind = net::ActionKind::Pass;
  pass.unit = 1;
  CHECK(session.Apply(Team::Red, pass).ok);
  const auto reports = session.RunRound();
  GameLogic mirror(scene);
  net::RemoteClient client(&mirror, "test", "", true);
  client.OnMessage(R"({"t":"start","seed":1,"team":"spectator","map":"hills"})");
  mirror.Reset(scene);
  client.OnMessage(reports[2].Dump());
  for (int i = 0; i < 80; ++i) client.Update(0.1f);
  const Unit& there = *session.game().FindUnit(0);
  const Unit& here = *mirror.FindUnit(0);
  CHECK(GameLogic::OnLadder(there));
  CHECK(here.traversal.link.kind == TraversalKind::Ladder);
  CHECK(glm::distance(here.position, there.position) < 0.001f);
  // Local play lands on the same rung.
  GameLogic local(scene);
  CHECK(Plan(local, scene.ladders[0].landing));
  PlayRound(local);
  CHECK(glm::distance(local.FindUnit(0)->position, there.position) < 0.001f);
  // The next round the server needs no plan for the climber.
  CHECK(session.Apply(Team::Red, pass).ok);
  session.RunRound();
  CHECK(Near(session.game().FindUnit(0)->position.y, there.position.y, 1e-4f));
  CHECK(Near(there.position.y, local.FindUnit(0)->position.y + 5.0f, 0.05f));
}

void TestNoShootingOnLadder() {
  GameLogic game(Tower());
  CHECK(Plan(game, Tower().ladders[0].landing));
  PlayRound(game);
  Unit& blue = *game.FindUnit(0);
  Unit& red = *game.FindUnit(1);
  red.position = {-8, 0, 0};
  red.facingYaw = 0.0f;
  blue.SetFacingYaw(3.14159265f);  // Even turned towards the enemy.
  CHECK(blue.HandsOnLedge());
  CHECK(game.ShotHitChance(blue, red) == 0.0f);
  game.ClickUnit(0, Team::Blue);
  game.ChooseShoot();
  CHECK(game.Mode() != InputMode::AwaitingShootTarget);
  game.ChooseThrow();
  CHECK(game.Mode() != InputMode::AwaitingThrowTarget);
  game.CancelAction();
  net::Action shot;
  shot.kind = net::ActionKind::Shoot;
  shot.unit = 0;
  shot.aimPoint = red.position + glm::vec3(0, 1, 0);
  std::string reason;
  CHECK(!net::ApplyPlanAction(game, Team::Blue, shot, &reason));
}

void TestShotOffLadder() {
  GameLogic game(Tower());
  CHECK(Plan(game, Tower().ladders[0].landing));
  PlayRound(game);
  Unit& blue = *game.FindUnit(0);
  Unit& red = *game.FindUnit(1);
  const glm::vec3 at = blue.position;
  red.position = {-9, 0, 0};
  red.facingYaw = 0.0f;
  // Exposed: full height, no cover pose on the rungs.
  CHECK(blue.CrouchAmount() == 0.0f);
  CHECK(blue.coverKind == 0);
  CHECK(game.ShotHitChance(red, blue) > 0.0f);
  game.SetShotRollSource([] { return 0.0f; });
  CHECK(game.ResolveShot(red, blue));
  CHECK(!blue.alive);
  CHECK(blue.position == at);
  // Falls the whole way to the street, tipping away from the wall.
  CHECK(Near(blue.knockdownDrop, at.y, 0.01f));
  CHECK(blue.knockdownVelocity.x < -0.5f);
  CHECK(blue.plan.type == PlannedActionType::None);
}

void TestSectionFallsWithItsWall() {
  GameLogic game(Tower());
  CHECK(Plan(game, Tower().ladders[0].landing));
  PlayRound(game);
  Unit& blue = *game.FindUnit(0);
  CHECK(blue.position.y > kStorey && blue.position.y < 2.0f * kStorey);
  // The blast takes the second storey's wall.
  WorldChange remove;
  remove.kind = WorldChangeKind::ObstacleRemoved;
  remove.target = 1;
  CHECK(game.ApplyWorldChange(remove));
  const WallLadder& ladder = game.GetScene().ladders[0];
  for (size_t i = 0; i < ladder.sections.size(); ++i) {
    CHECK(ladder.sections[i].detached == (i == 1));
  }
  CHECK(!ladder.Intact());
  // It falls whole, as one rigid piece: a track that ends lower, upright
  // pieces untouched.
  const LadderSection& fallen = ladder.sections[1];
  CHECK(fallen.fallPosition.size() >= 2);
  CHECK(!fallen.fallPosition.empty() &&
        fallen.fallPosition.back().y < fallen.fallPosition.front().y - 1.0f);
  CHECK(LadderSectionTransform(ladder.sections[0], game.RoundNumber(), false, 0.0f) ==
        glm::mat4(1.0f));
  const glm::mat4 rest = LadderSectionTransform(fallen, game.RoundNumber(), false, 0.0f);
  CHECK(rest != glm::mat4(1.0f));
  // Rigid: the transform keeps lengths.
  const glm::vec3 a(rest * glm::vec4(0, 3, 0, 1)), b(rest * glm::vec4(0, 6, 0, 1));
  CHECK(Near(glm::distance(a, b), 3.0f, 1e-3f));
  // The figure on it comes down with it.
  CHECK(!blue.alive);
  CHECK(blue.knockdownDrop > kStorey);
  // The gap breaks the climb: no way up for anyone now.
  GameLogic after(Tower());
  CHECK(after.ApplyWorldChange(remove));
  after.ClickUnit(0, Team::Blue);
  after.ChooseMove();
  after.ClickGround({3, kRoof, 0}, Team::Blue);
  CHECK(after.FindUnit(0)->plan.type != PlannedActionType::Move ||
        after.FindUnit(0)->plan.moveRides.empty());
}

// Generated maps: only low buildings, never beside a window or door, a
// random subset, and the same every time for a seed.
void TestGeneratorPlacement() {
  int total = 0, caged = 0, open = 0;
  for (uint32_t seed : {1u, 7u, 42u, 1234u}) {
    const Scene scene = GenerateUrbanMap(seed);
    int eligible = 0;
    for (const Building& b : scene.buildings) {
      eligible += !b.simplified && b.floorCount <= kMaxLadderFloors && b.upperObstacle < 0;
    }
    CHECK(static_cast<int>(scene.ladders.size()) < std::max(1, eligible));
    for (const WallLadder& ladder : scene.ladders) {
      ++total;
      (ladder.caged ? caged : open) += 1;
      CHECK(ladder.building >= 0 && ladder.building < static_cast<int>(scene.buildings.size()));
      if (ladder.building < 0) continue;
      const Building& b = scene.buildings[ladder.building];
      CHECK(b.floorCount <= kMaxLadderFloors);
      CHECK(!b.simplified);
      CHECK(Near(ladder.groundY, b.baseY, 0.3f));
      CHECK(ladder.roofY > ladder.groundY + 2.5f);
      CHECK(ladder.Intact());
      for (const LadderSection& s : ladder.sections) {
        CHECK(LadderSectionAnchored(scene, ladder, s));
      }
      // No opening of its building within reach of the run, on its wall.
      const glm::vec2 along(-ladder.normal.y, ladder.normal.x);
      for (const FacadeOpening& op : scene.facadeOpenings) {
        glm::vec2 s0, s1;
        if (op.dead || !FacadeOpeningSpan(scene, op, &s0, &s1)) continue;
        const glm::vec2 mid = 0.5f * (s0 + s1);
        if (std::abs(glm::dot(mid - ladder.base, ladder.normal)) > 0.6f) continue;
        const float t0 = glm::dot(s0 - ladder.base, along);
        const float t1 = glm::dot(s1 - ladder.base, along);
        const bool clear = std::max(t0, t1) <= -constants::kLadderCageRadius ||
                           std::min(t0, t1) >= constants::kLadderCageRadius;
        if (!clear) {
          std::printf("opening kind %d bld %d (ladder bld %d) floor %d t %.2f..%.2f off %.2f det %d\n",
                      static_cast<int>(op.kind), op.building, ladder.building, op.floor, t0, t1,
                      glm::dot(mid - ladder.base, ladder.normal), op.detached ? 1 : 0);
        }
        CHECK(clear);
      }
    }
    // Deterministic.
    const Scene again = GenerateUrbanMap(seed);
    CHECK(again.ladders.size() == scene.ladders.size());
    for (size_t i = 0; i < std::min(again.ladders.size(), scene.ladders.size()); ++i) {
      CHECK(again.ladders[i].base == scene.ladders[i].base);
      CHECK(again.ladders[i].caged == scene.ladders[i].caged);
    }
  }
  std::printf("generated ladders: %d (%d caged, %d open)\n", total, caged, open);
  CHECK(total > 0);
  CHECK(caged > 0 && open > 0);
  MapGeneratorConfig off;
  off.features.ladders.mode = FeatureMode::Off;
  CHECK(GenerateUrbanMap(7, off).ladders.empty());
}

// On a generated map every ladder really climbs: the planner takes a figure
// at its foot up it.
void TestGeneratedLaddersClimb() {
  Scene scene = GenerateUrbanMap(7);
  CHECK(!scene.ladders.empty());
  int tried = 0, climbed = 0;
  for (const WallLadder& ladder : scene.ladders) {
    if (tried >= 12) break;
    ++tried;
    Scene s = scene;
    s.units[0].position = ladder.foot;
    GameLogic game(s);
    game.ClickUnit(s.units[0].id, s.units[0].team);
    game.ChooseMove();
    game.ClickGround(ladder.landing, s.units[0].team);
    const Unit& u = *game.FindUnit(s.units[0].id);
    const bool up = u.plan.type == PlannedActionType::Move && !u.plan.moveRides.empty() &&
                    u.plan.moveRides.back().traversal.link.kind == TraversalKind::Ladder;
    if (!up) {
      NavRegion region{ladder.foot.x - 30, ladder.foot.x + 30, ladder.foot.z - 30, ladder.foot.z + 30};
      NavMesh mesh;
      mesh.Build(s.obstacles, region, constants::kAgentRadius, &s.ground, &s.walkSurfaces,
                 &s.terrainTunnels);
      std::vector<glm::vec3> walk;
      const bool walks = mesh.FindPath(ladder.foot, ladder.landing, &walk);
      // Fine only when the stairs inside are the quicker way up (over
      // several turns, a leg at a time).
      const bool stairs =
          walks && MovePathCost(walk, {}, 4) < TraversalCost(LadderClimbLink(ladder), 4);
      if (!stairs) {
        std::printf("ladder at (%.2f, %.2f) not climbable\n", ladder.base.x, ladder.base.y);
      }
      climbed += stairs;
    }
    climbed += up;
  }
  CHECK(climbed == tried);
}

}  // namespace

int main() {
  TestClimbUpAcrossTurns();
  TestClimbDown();
  TestMoveBoundaryMark();
  TestServerAgrees();
  TestNoShootingOnLadder();
  TestShotOffLadder();
  TestSectionFallsWithItsWall();
  TestGeneratorPlacement();
  TestGeneratedLaddersClimb();
  if (g_failures) std::fprintf(stderr, "%d check(s) failed\n", g_failures);
  return g_failures ? 1 : 0;
}
