#include <cmath>
#include <cstdio>

#include "ai/JevPlanner.h"
#include "game/GameLogic.h"
#include "net/ActionApply.h"
#include "net/RemoteClient.h"
#include "server/GameSession.h"
#include "test_util.h"

namespace {
using namespace tactics;

Scene Arena(glm::vec3 start) {
  Scene scene;
  scene.mapHalfExtent = 40.0f;
  scene.units.resize(2);
  scene.units[0].id = 0;
  scene.units[0].position = start;
  scene.units[1].id = 1;
  scene.units[1].team = Team::Red;
  scene.units[1].position = {-25, 0, 25};
  return scene;
}

void Slab(Scene& scene, float x0, float x1, float y) {
  WalkSurface surface;
  surface.vertices = {{x0, y, -1.5f}, {x1, y, -1.5f}, {x1, y, 1.5f}, {x0, y, 1.5f}};
  scene.walkSurfaces.push_back(surface);
  scene.obstacles.push_back(Obstacle{AABB{{x0, 0, -1.5f}, {x1, y, 1.5f}}});
}

Scene Roofs(float gap, float run = 1.0f) {
  Scene scene = Arena({-0.52f - run, 4, 0});
  Slab(scene, -22, 0, 4);
  Slab(scene, gap, gap + 5, 4);
  return scene;
}

bool Plan(GameLogic& game, glm::vec3 dest) {
  net::Action action;
  action.kind = net::ActionKind::Move;
  action.unit = 0;
  action.waypoints = {dest};
  std::string reason;
  return net::ApplyPlanAction(game, Team::Blue, action, &reason);
}

void Commit(GameLogic& game) {
  game.SetPlaybook(Team::Blue, SquadPlaybook::Passive());
  game.SetPlaybook(Team::Red, SquadPlaybook::Passive());
  game.FindUnit(1)->plan.type = PlannedActionType::Pass;
  CHECK(game.CanCommitRound());
  game.CommitRound();
}

void TestLimits() {
  for (float h : {kMaxClimb, kMaxClimb + 0.01f, kMaxDrop, kMaxDrop + 0.01f}) {
    Scene scene = Arena({-2, 0, 0});
    Slab(scene, 0, 3, h);
    GameLogic up(scene);
    CHECK(Plan(up, {1, h, 0}) == (h <= kMaxClimb));
    scene.units[0].position = {1, h, 0};
    GameLogic down(scene);
    CHECK(Plan(down, {-2, 0, 0}) == (h <= kMaxDrop));
    if (h <= kMaxDrop) {
      const auto& plan = down.FindUnit(0)->plan;
      CHECK(plan.moveRides.size() == 1);
      CHECK(std::abs(MovePathCost(plan.movePath, plan.moveRides, 4) - 3.96f) < 0.001f);
    }
  }
  GameLogic atLimit(Roofs(kMaxJumpGap));
  CHECK(Plan(atLimit, {3, 4, 0}));
  GameLogic tooWide(Roofs(kMaxJumpGap + 0.01f));
  CHECK(!Plan(tooWide, {3, 4, 0}));
  auto blocked = Roofs(1.0f);
  blocked.obstacles.push_back(Obstacle{AABB{{0.4f, 0, -4}, {0.6f, 7, 4}}});
  GameLogic wall(blocked);
  CHECK(!Plan(wall, {3, 4, 0}));
}

void TestPiecedRoofs() {
  // Walkable roofs come in convex pieces around a hatch. Here the strip
  // facing the next roof is thinner than a standing inset, so the take-off
  // spot lies in the neighbouring piece; the jump must still be found.
  Scene scene = Arena({-3, 4, 0});
  Slab(scene, -22, -0.3f, 4);
  scene.obstacles.back().bounds.max.x = 0.0f;
  WalkSurface strip;
  strip.vertices = {{-0.3f, 4, -1.5f}, {0, 4, -1.5f}, {0, 4, 1.5f}, {-0.3f, 4, 1.5f}};
  scene.walkSurfaces.push_back(strip);
  scene.walkSurfaces[0].neighbors = {1};
  scene.walkSurfaces[1].neighbors = {0};
  Slab(scene, 1.1f, 6, 4);
  GameLogic there(scene);
  CHECK(Plan(there, {3, 4, 0}));
  scene.units[0].position = {3, 4, 0};
  GameLogic back(scene);
  CHECK(Plan(back, {-3, 4, 0}));

  // Only a corner of each roof faces the other: link them where they come
  // closest rather than along an edge normal.
  Scene corner = Arena({-3, 4, 0});
  Slab(corner, -22, 0, 4);
  WalkSurface far;
  far.vertices = {{1.0f, 4, 2.0f}, {6, 4, 2.0f}, {6, 4, 6}, {1.0f, 4, 6}};
  corner.walkSurfaces.push_back(far);
  corner.obstacles.push_back(Obstacle{AABB{{1.0f, 0, 2.0f}, {6, 4, 6}}});
  GameLogic diagonal(corner);
  CHECK(Plan(diagonal, {3, 4, 4}));
}

void TestSteppedRoofs() {
  // Neighbouring roofs at different heights, parapet insets apart. The
  // upper building's facade stands between them up to its roof.
  auto stepped = [](float low) {
    Scene scene = Arena({-3, 4, 0});
    Slab(scene, -22, -0.6f, 4);
    scene.obstacles.push_back(Obstacle{AABB{{-0.3f, 0, -1.5f}, {0, 4, 1.5f}}});
    Slab(scene, 0.6f, 6, low);
    return scene;
  };
  for (float low : {3.2f, 1.3f}) {
    Scene scene = stepped(low);
    GameLogic down(scene);
    CHECK(Plan(down, {3, low, 0}));
    scene.units[0].position = {3, low, 0};
    GameLogic up(scene);
    CHECK(Plan(up, {-3, 4, 0}) == (low > 3.0f));
  }
  // A neighbour's top floor under its roof slab is not a landing.
  Scene covered = stepped(1.3f);
  covered.obstacles.push_back(Obstacle{AABB{{0.0f, 3.7f, -4}, {7, 4, 4}}});
  GameLogic roofed(covered);
  CHECK(!Plan(roofed, {3, 1.3f, 0}));
}

void TestFlushRoofs() {
  // Two buildings' roofs flush against each other over a party wall that
  // tops out just under the walk: step over it, both ways.
  Scene scene = Arena({-3, 4, 0});
  Slab(scene, -22, 0, 4);
  Slab(scene, 0, 6, 4);
  scene.walkSurfaces[0].building = 0;
  scene.walkSurfaces[1].building = 1;
  for (Obstacle& o : scene.obstacles) o.bounds.max.y = 3.95f;
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -1.5f}, {0.15f, 3.95f, 1.5f}}});
  GameLogic there(scene);
  CHECK(Plan(there, {3, 4, 0}));
  CHECK(there.FindUnit(0)->plan.moveRides.size() == 1);
  scene.units[0].position = {3, 4, 0};
  GameLogic back(scene);
  CHECK(Plan(back, {-3, 4, 0}));
  // Pieces of one roof meeting at a seam are not stepped across.
  scene.walkSurfaces[1].building = 0;
  GameLogic seam(scene);
  CHECK(!Plan(seam, {-3, 4, 0}));
}

void TestWindow() {
  auto scene = Arena({-2, 0, 0});
  // Full wall with a single sill and clear opening in the middle.
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -0.6f}, {0.15f, 0.75f, 0.6f}}});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 1.95f, -0.6f}, {0.15f, 3, 0.6f}}});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -40}, {0.15f, 3, -0.6f}}});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, 0.6f}, {0.15f, 3, 40}}});
  GameLogic unmarked(scene);
  CHECK(!Plan(unmarked, {2, 0, 0}));
  scene.obstacles[0].leanable = true;
  GameLogic game(scene);
  CHECK(Plan(game, {2, 0, 0}));
  CHECK(game.FindUnit(0)->plan.moveRides.size() == 1);
  Commit(game);
  game.Update(1.33f / 4 + 0.5f);
  const Unit& blue = *game.FindUnit(0);
  CHECK(blue.traversal.link.kind == TraversalKind::Window);
  CHECK(glm::distance(blue.position, glm::vec3(0, 0.75f, 0)) < 0.01f);
  CHECK(blue.Bounds().max.y < 1.95f);
  game.Update(5);
  CHECK(Plan(game, {-2, 0, 0}));
  CHECK(game.DebugRemoveObstacle(0));
  CHECK(blue.plan.type == PlannedActionType::None);
  CHECK(Plan(game, {-2, 0, 0}));
  CHECK(blue.plan.moveRides.empty());

  scene.obstacles[1].bounds.min.y = 1.65f;
  GameLogic narrow(scene);
  CHECK(!Plan(narrow, {2, 0, 0}));
}

void TestMultipleLinks() {
  auto scene = Arena({-2, 0, 0});
  Slab(scene, 0, 3, 0.8f);
  Slab(scene, 4.5f, 7.5f, 0.8f);
  GameLogic game(scene);
  CHECK(Plan(game, {6, 0.8f, 0}));
  const auto& plan = game.FindUnit(0)->plan;
  CHECK(plan.moveRides.size() == 2);
  if (plan.moveRides.size() != 2) return;
  CHECK(plan.moveRides[0].traversal.link.kind == TraversalKind::Climb);
  CHECK(plan.moveRides[1].traversal.link.kind == TraversalKind::Jump);
  const auto path = plan.movePath;
  const auto rides = plan.moveRides;
  GameSnapshot copy;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &copy));
  CHECK(copy.units.front().planRides == rides);
  Commit(game);
  for (int i = 1; i <= 40; ++i) {
    game.Update(0.1f);
    CHECK(glm::distance(game.FindUnit(0)->position, PathPositionAt(path, rides, 4, i * 0.1f)) < 0.001f);
  }
}

void TestWindowOnlyWhenFaster() {
  // The planner, not the player, decides on the window: a nearby door wins
  // when walking through it is quicker, a distant one does not.
  for (float door : {1.8f, 6.0f}) {
    auto scene = Arena({-2, 0, 0});
    scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -0.6f}, {0.15f, 0.75f, 0.6f}}});
    scene.obstacles.back().leanable = true;
    scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 1.95f, -0.6f}, {0.15f, 3, 0.6f}}});
    scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -40}, {0.15f, 3, -0.6f}}});
    scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, 0.6f}, {0.15f, 3, door - 0.6f}}});
    scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, door + 0.6f}, {0.15f, 3, 40}}});
    GameLogic game(scene);
    CHECK(Plan(game, {2, 0, 0}));
    CHECK(game.FindUnit(0)->plan.moveRides.empty() == (door < 3.0f));
  }
}

void TestTurnBoundary() {
  // The move range is the five-second boundary. A landing that would only
  // be reached next turn is outside it and cannot be picked.
  GameLogic jump(Roofs(1.5f, 18));
  jump.SetMoveFrontierEnabled(true);
  jump.ClickUnit(0, Team::Blue);
  jump.ChooseMove();
  const auto* field = jump.MoveFrontier();
  CHECK(field && field->CoversPoint({-1, 4, 0}, 0.1f));
  CHECK(field && !field->CoversPoint({3, 4, 0}, 0.1f));
  CHECK(!Plan(jump, {3, 4, 0}));
  GameLogic near(Roofs(1.5f, 4));
  near.SetMoveFrontierEnabled(true);
  near.ClickUnit(0, Team::Blue);
  near.ChooseMove();
  field = near.MoveFrontier();
  CHECK(field && field->CoversPoint({3, 4, 0}, 0.1f));

  // Landing exactly on the cut must not cost any of the following turn.
  GameLogic onTime(Roofs(1.5f, 16));
  CHECK(Plan(onTime, {2.02f, 4, 0}));
  Commit(onTime);
  for (int i = 0; i < 151; ++i) onTime.Update(constants::kSimStepSeconds);
  CHECK(!onTime.FindUnit(0)->traversal.Active());
  CHECK(glm::distance(onTime.FindUnit(0)->position, glm::vec3(2.02f, 4, 0)) < 0.001f);

  auto scene = Arena({-18.52f, 0, 0});
  Slab(scene, 0, 3, 0.8f);
  GameLogic climb(scene);
  CHECK(!Plan(climb, {1, 0.8f, 0}));
}

// A crossing still under way (e.g. restored from a saved state) finishes
// before anything else the figure does.
Scene MidJump(float speed = 4.0f) {
  GameLogic probe(Roofs(1.5f));
  CHECK(Plan(probe, {3, 4, 0}));
  Scene scene = Roofs(1.5f);
  scene.units[0].runSpeed = speed;
  const auto& rides = probe.FindUnit(0)->plan.moveRides;
  CHECK(rides.size() == 1);
  if (rides.size() != 1) return scene;
  scene.units[0].traversal = {rides[0].traversal.link, 0.5f};
  scene.units[0].position = rides[0].traversal.link.Position(0.5f);
  return scene;
}

void TestRemovedLanding() {
  WorldChange remove;
  remove.kind = WorldChangeKind::SurfaceRemoved;
  remove.target = 1;
  GameLogic planning(Roofs(1.5f));
  CHECK(Plan(planning, {3, 4, 0}));
  CHECK(planning.ApplyWorldChange(remove));
  CHECK(planning.FindUnit(0)->plan.type == PlannedActionType::None);
  CHECK(!Plan(planning, {3, 4, 0}));

  GameLogic executing(Roofs(1.5f));
  CHECK(Plan(executing, {3, 4, 0}));
  Commit(executing);
  executing.Update(0.75f);
  CHECK(executing.FindUnit(0)->traversal.Active());
  CHECK(executing.ApplyWorldChange(remove));
  executing.Update(1.0f);
  CHECK(!executing.FindUnit(0)->alive);
}

void TestCombatMidCrossing() {
  GameLogic game(Roofs(1.5f, 4));
  CHECK(Plan(game, {3, 4, 0}));
  Commit(game);
  game.Update(1.5f);
  Unit& blue = *game.FindUnit(0);
  CHECK(blue.traversal.link.kind == TraversalKind::Jump);
  Unit& enemy = *game.FindUnit(1);
  enemy.position = {4, 4, 0};
  enemy.facingYaw = 3.14159265f;
  CHECK(game.ShotHitChance(blue, enemy) == 0.0f);
  game.SetShotRollSource([] { return 0.0f; });
  CHECK(game.ResolveShot(enemy, blue));
  CHECK(!blue.alive);
}

void TestCarry() {
  for (float speed : {3.0f, 4.0f}) {
    const Scene scene = MidJump(speed);
    GameLogic game(scene);
    const Unit& blue = *game.FindUnit(0);
    CHECK(blue.traversal.link.kind == TraversalKind::Jump);
    CHECK(std::abs(blue.MoveBudget() - speed * 4.5f) < 0.001f);
    GameSnapshot snap;
    CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
    GameLogic restored(scene);
    CHECK(restored.ImportState(snap));
    CHECK(restored.FindUnit(0)->traversal.link == blue.traversal.link);
    CHECK(Plan(restored, {3, 4, 0}));
    Commit(restored);
    restored.Update(0.25f);
    CHECK(std::abs(restored.FindUnit(0)->traversal.phase - 0.75f) < 0.001f);
    restored.Update(0.8f);
    CHECK(glm::distance(restored.FindUnit(0)->position, glm::vec3(3, 4, 0)) < 0.001f);
  }
}

void TestActionAfterLanding() {
  GameLogic game(MidJump());
  // A planned shot cannot erase the crossing or fire early.
  net::Action shot;
  shot.kind = net::ActionKind::Shoot;
  shot.unit = 0;
  shot.aimPoint = glm::vec3(7, 5, 0);
  std::string reason;
  CHECK(net::ApplyPlanAction(game, Team::Blue, shot, &reason));
  Commit(game);
  game.Update(0.25f);
  CHECK(game.FindUnit(0)->traversal.Active());
  CHECK(game.Tracers().empty());
  game.Update(0.5f);
  CHECK(!game.Tracers().empty());
  CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(2.02f, 4, 0)) < 0.001f);
}

void TestServerAndJev() {
  Scene scene = Roofs(1.5f, 4);
  server::GameSession session(scene);
  net::Action move;
  move.kind = net::ActionKind::Move;
  move.unit = 0;
  move.waypoints = {{3, 4, 0}};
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
  client.Update(1.5f);
  CHECK(mirror.FindUnit(0)->traversal.Active());
  CHECK(std::abs(mirror.FindUnit(0)->traversal.phase - 0.5f) < 0.01f);
  client.Update(4);
  CHECK(!mirror.FindUnit(0)->traversal.Active());
  CHECK(glm::distance(mirror.FindUnit(0)->position, glm::vec3(3, 4, 0)) < 0.001f);
  CHECK(glm::distance(mirror.FindUnit(0)->position, session.game().FindUnit(0)->position) < 0.001f);

  scene = Roofs(1.5f);
  scene.flag.enabled = true;
  scene.flag.position = glm::vec3(4, 4, 0);
  GameLogic game(scene);
  const auto request = ai::BuildJevRequest(game, Team::Blue, 123);
  CHECK(request.has_value());
  if (!request) return;
  bool jumped = false;
  for (const auto& c : request->candidates) {
    if (c.kind != ai::JevActionKind::Move || c.destination.x <= 1.5f) continue;
    if (!ai::ApplyJevChoice(&game, *request, {c.id})) continue;
    jumped = !game.FindUnit(0)->plan.moveRides.empty();
    break;
  }
  CHECK(jumped);
}
}  // namespace

int main() {
  TestLimits();
  TestPiecedRoofs();
  TestSteppedRoofs();
  TestFlushRoofs();
  TestWindow();
  TestMultipleLinks();
  TestWindowOnlyWhenFaster();
  TestTurnBoundary();
  TestRemovedLanding();
  TestCombatMidCrossing();
  TestCarry();
  TestActionAfterLanding();
  TestServerAndJev();
  return g_failures ? 1 : 0;
}
