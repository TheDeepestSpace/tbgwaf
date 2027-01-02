#include <algorithm>
#include <cmath>
#include <cstdio>
#include <utility>
#include <vector>

#include "ai/JevPlanner.h"
#include "game/ActionChain.h"
#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/NavMesh.h"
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
  // As the 5 s cut leaves it (issue #399): the rest of the move is carried.
  PlannedAction rest;
  rest.type = PlannedActionType::Move;
  rest.movePath = {scene.units[0].position, rides[0].traversal.link.to};
  rest.moveRides = {PathRide{0, -1, scene.units[0].traversal}};
  scene.units[0].carry = {rest};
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
  // Airborne and facing along the jump: the gun is free.
  CHECK(game.ShotHitChance(blue, enemy) > 0.0f);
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
    CHECK(std::abs(RemainingBudgetSeconds(blue) - 4.5f) < 0.001f);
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

// The take-off and landing of the only crossing in `game`'s plan for Blue.
TraversalLink PlannedLink(GameLogic& game) {
  const auto& rides = game.FindUnit(0)->plan.moveRides;
  CHECK(rides.size() == 1);
  return rides.size() == 1 ? rides[0].traversal.link : TraversalLink{};
}

// A wide roof of height `h` west of x = 0, and another beyond `gap` if > 0.
Scene WideRoofs(glm::vec3 start, float h, float gap = 0.0f) {
  Scene scene = Arena(start);
  auto slab = [&](float x0, float x1) {
    WalkSurface surface;
    surface.vertices = {{x0, h, -8}, {x1, h, -8}, {x1, h, 8}, {x0, h, 8}};
    scene.walkSurfaces.push_back(surface);
    scene.obstacles.push_back(Obstacle{AABB{{x0, 0, -8}, {x1, h, 8}}});
  };
  slab(-12, 0);
  if (gap > 0.0f) slab(gap, gap + 6);
  return scene;
}

void TestStraightCrossings() {
  struct Case {
    TraversalKind kind;
    glm::vec3 start, goal;
    float h, gap;
  };
  // None of these z values is a multiple of any sampling step.
  for (const Case& c : {Case{TraversalKind::Drop, {-3, 3, 0.37f}, {4, 0, 0.37f}, 3, 0},
                        Case{TraversalKind::Climb, {4, 0, -2.21f}, {-3, 0.8f, -2.21f}, 0.8f, 0},
                        Case{TraversalKind::Jump, {-3, 4, 3.13f}, {4, 4, 3.13f}, 4, 1.5f}}) {
    GameLogic game(WideRoofs(c.start, c.h, c.gap));
    CHECK(Plan(game, c.goal));
    const TraversalLink link = PlannedLink(game);
    CHECK(link.kind == c.kind);
    CHECK(std::abs(link.from.z - c.start.z) < 0.02f);
    CHECK(std::abs(link.to.z - c.start.z) < 0.02f);
    for (const glm::vec3& p : game.FindUnit(0)->plan.movePath)
      CHECK(std::abs(p.z - c.start.z) < 0.02f);
  }
}

void TestObliqueCrossing() {
  // The best take-off is where the straight line (less the two standing
  // insets across the edge) meets the take-off line: mid-span, off-sample.
  const glm::vec3 start(-6, 3, -5), goal(5, 0, 4);
  GameLogic game(WideRoofs(start, 3));
  CHECK(Plan(game, goal));
  const TraversalLink link = PlannedLink(game);
  const float across = link.to.x - link.from.x;
  const float z = glm::mix(start.z, goal.z, (link.from.x - start.x) / (goal.x - across - start.x));
  CHECK(std::abs(link.from.z - z) < 0.02f);
  CHECK(std::abs(link.to.z - z) < 0.02f);
  CHECK(link.from.z > -5.0f && link.from.z < 4.0f);
  // Resolved identically by a second game, and survives serialisation.
  GameLogic twin(WideRoofs(start, 3));
  CHECK(Plan(twin, goal));
  CHECK(twin.FindUnit(0)->plan.moveRides == game.FindUnit(0)->plan.moveRides);
  CHECK(twin.FindUnit(0)->plan.movePath == game.FindUnit(0)->plan.movePath);
  GameSnapshot copy;
  CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &copy));
  CHECK(copy.units.front().planRides == game.FindUnit(0)->plan.moveRides);
  CHECK(copy.units.front().planPath == game.FindUnit(0)->plan.movePath);
  // A change elsewhere must not invalidate a slid crossing.
  GameLogic changed(WideRoofs(start, 3));
  CHECK(Plan(changed, goal));
  Commit(changed);
  changed.Update(5.5f);
  CHECK(glm::distance(changed.FindUnit(0)->position, goal) < 0.01f);
}

// Blue 4 units short of a 1.5 gap between two roofs; Red on the far one.
Scene Ambush() {
  Scene scene = Roofs(1.5f, 4);
  scene.units[1].position = {5.5f, 4, 0};
  scene.units[1].facingYaw = 3.14159265f;
  return scene;
}

// Red in the alley below, seeing into the gap through a slot in a screen.
Scene AlleyAmbush() {
  Scene scene = Roofs(1.5f, 4);
  scene.units[1].position = {0.75f, 0, 4};
  scene.units[1].facingYaw = -1.57079633f;
  scene.obstacles.push_back(Obstacle{AABB{{-10, 0, 1.98f}, {0.45f, 8, 2.02f}}});
  scene.obstacles.push_back(Obstacle{AABB{{1.05f, 0, 1.98f}, {11.55f, 8, 2.02f}}});
  return scene;
}

void TestKilledMidCrossing() {
  for (const bool drop : {false, true}) {
    Scene scene = drop ? WideRoofs({-3, 3, 0}, 3) : Ambush();
    GameLogic game(scene);
    CHECK(Plan(game, drop ? glm::vec3(4, 0, 0) : glm::vec3(3, 4, 0)));
    const auto path = game.FindUnit(0)->plan.movePath;
    const auto rides = game.FindUnit(0)->plan.moveRides;
    Commit(game);
    Unit& blue = *game.FindUnit(0);
    while (!(blue.traversal.Active() && blue.traversal.phase > 0.55f))
      game.Update(constants::kSimStepSeconds);
    const glm::vec3 at = blue.position;
    game.SetShotRollSource([] { return 0.0f; });
    Unit& red = *game.FindUnit(1);
    red.position = {5.5f, drop ? 0.0f : 4.0f, 0};
    red.facingYaw = 3.14159265f;
    CHECK(game.ResolveShot(red, blue));
    CHECK(!blue.alive);
    CHECK(blue.position == at);
    CHECK(blue.knockdownVelocity.x > 0.5f);
    CHECK(!drop || blue.knockdownVelocity.y < -1.0f);
    // The street, four units down in the gap or below the lip.
    CHECK(std::abs(blue.knockdownDrop - at.y) < 0.01f);
    CHECK(blue.plan.type == PlannedActionType::None);
    GameSnapshot snap;
    CHECK(DeserializeSnapshot(SerializeSnapshot(game.ExportState()), &snap));
    CHECK(snap.units.front().position == at);
    CHECK(snap.units.front().knockdownVelocity == blue.knockdownVelocity);
    CHECK(snap.units.front().traversal.phase == blue.traversal.phase);
    for (int i = 0; i < 200; ++i) game.Update(constants::kSimStepSeconds);
    CHECK(blue.position == at);
  }
}

// Plays one round with Blue jumping on a server and mirrors it on a client
// tick by tick: both must show the same figure, alive or falling.
void TestServerAgreesMidAir() {
  SquadPlaybook overwatch = SquadPlaybook::Passive();
  overwatch.table[0][0] = overwatch.table[0][1] = ReactionAction::Shoot;
  const Scene scene = AlleyAmbush();
  server::GameSession session(scene);
  net::Action playbook;
  playbook.kind = net::ActionKind::Reaction;
  playbook.playbook = SquadPlaybook::Passive();
  CHECK(session.Apply(Team::Blue, playbook).ok);
  playbook.playbook = overwatch;
  CHECK(session.Apply(Team::Red, playbook).ok);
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
  const Unit& there = *session.game().FindUnit(0);
  const Unit& here = *mirror.FindUnit(0);
  CHECK(!there.alive);
  CHECK(there.position.y > 4.05f);
  for (int i = 0; i < 60; ++i) client.Update(0.1f);
  CHECK(!here.alive);
  CHECK(glm::distance(here.position, there.position) < 0.001f);
  CHECK(glm::distance(here.knockdownVelocity, there.knockdownVelocity) < 0.001f);
  CHECK(std::abs(here.knockdownDrop - there.knockdownDrop) < 0.001f);
  CHECK(std::abs(here.traversal.phase - there.traversal.phase) < 0.001f);
}

void TestFiresMidAir() {
  // A wall on the far roof hides Red from the take-off side; only the top of
  // the arc sees over it.
  Scene scene = Ambush();
  GameLogic clean(scene);
  CHECK(Plan(clean, {3, 4, 0}));
  GameLogic game(scene);
  CHECK(Plan(game, {3, 4, 0}));
  clean.SetPlaybook(Team::Blue, SquadPlaybook::Passive());
  SquadPlaybook fire = SquadPlaybook::Passive();
  fire.table[1][0] = fire.table[1][1] = ReactionAction::ShootStop;
  for (GameLogic* g : {&clean, &game}) {
    g->SetPlaybook(Team::Red, SquadPlaybook::Passive());
    g->FindUnit(1)->plan.type = PlannedActionType::Pass;
  }
  game.SetShotRollSource([] { return 0.999f; });
  clean.CommitRound();
  game.SetPlaybook(Team::Blue, SquadPlaybook::Passive());
  game.CommitRound();
  const Unit& blue = *game.FindUnit(0);
  // Walk up unarmed, then let the playbook loose once airborne.
  while (!blue.traversal.Active()) {
    clean.Update(constants::kSimStepSeconds);
    game.Update(constants::kSimStepSeconds);
  }
  CHECK(game.Tracers().empty());
  game.SetPlaybook(Team::Blue, fire);
  clean.Update(constants::kSimStepSeconds);
  game.Update(constants::kSimStepSeconds);
  CHECK(!game.Tracers().empty());
  if (game.Tracers().empty()) return;
  const Tracer& shot = game.Tracers().front();
  CHECK(blue.traversal.Active());
  // Traced from the muzzle of the figure where it is, up on the arc.
  Unit aimed = blue;
  aimed.facingYaw = blue.shootAimYaw;
  CHECK(glm::distance(shot.from, aimed.MuzzlePosition()) < 0.001f);
  CHECK(shot.from.y > 4.05f + constants::kMuzzleHeight);
  // The jump itself is untouched, and "stop" waits for the ground.
  while (blue.traversal.Active()) {
    CHECK(blue.position == clean.FindUnit(0)->position);
    CHECK(blue.traversal.phase == clean.FindUnit(0)->traversal.phase);
    clean.Update(constants::kSimStepSeconds);
    game.Update(constants::kSimStepSeconds);
  }
  CHECK(blue.position == clean.FindUnit(0)->position);
}

void TestNoFireWhileClimbing() {
  Scene scene = WideRoofs({2, 0, 0}, 0.8f);
  scene.units[1].position = {-6, 0.8f, 0};
  GameLogic game(scene);
  CHECK(Plan(game, {-3, 0.8f, 0}));
  Commit(game);
  const Unit& blue = *game.FindUnit(0);
  while (!blue.traversal.Active()) game.Update(constants::kSimStepSeconds);
  CHECK(blue.traversal.link.kind == TraversalKind::Climb);
  CHECK(game.ShotHitChance(blue, *game.FindUnit(1)) == 0.0f);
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

void TestWalkOutBends() {
  // Through the window and on to a goal the landing's straight visibility
  // hop cannot serve: up a stair flight (a ground-to-surface leg), or on
  // the ground behind an interior wall of a polygon-footprint scene. The
  // reach field prices both walk-outs, so the click must route them too
  // (issue behind PR #435's report: seed 2929826991's west staircases).
  auto scene = Arena({-2, 0, 0});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -0.6f}, {0.15f, 0.75f, 0.6f}}});
  scene.obstacles.back().leanable = true;
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 1.95f, -0.6f}, {0.15f, 3, 0.6f}}});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, -40}, {0.15f, 3, -0.6f}}});
  scene.obstacles.push_back(Obstacle{AABB{{-0.15f, 0, 0.6f}, {0.15f, 3, 40}}});
  WalkSurface stair;
  stair.vertices = {{3, 0, -1.5f}, {3, 0, 1.5f}, {5, 1.2f, 1.5f}, {5, 1.2f, -1.5f}};
  stair.connectsToGround = true;
  stair.stair = true;
  scene.walkSurfaces.push_back(stair);
  GameLogic game(scene);
  game.SetMoveFrontierEnabled(true);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  const ReachField* field = game.MoveFrontier();
  const glm::vec3 onStair(4.5f, 0.9f, 0);
  CHECK(field && field->CoversPoint(onStair, 0.5f));
  CHECK(Plan(game, onStair));
  CHECK(game.FindUnit(0)->plan.moveRides.size() == 1);

  scene.walkSurfaces.clear();
  Obstacle wall{AABB{{2.0f, 0, -4.0f}, {2.3f, 3, 1.0f}}};
  wall.footprint = {{2.0f, -4.0f}, {2.3f, -4.0f}, {2.3f, 1.0f}, {2.0f, 1.0f}};
  scene.obstacles.push_back(wall);
  GameLogic bend(scene);
  bend.SetMoveFrontierEnabled(true);
  bend.ClickUnit(0, Team::Blue);
  bend.ChooseMove();
  field = bend.MoveFrontier();
  const glm::vec3 behind(3.2f, 0, 0);
  CHECK(field && field->CoversPoint(behind, 0.5f));
  CHECK(Plan(bend, behind));
  CHECK(bend.FindUnit(0)->plan.moveRides.size() == 1);
}

void TestUrbanStairClicks() {
  // Seed 2929826991, west-side staircases (reported on PR #435): the move
  // boundary covered stair feet while the click's route came back
  // over budget. The window walk-outs bend, and overlapping padded wall
  // pieces swallow the visibility graph's corners, so its routes detoured
  // around corridors the reach field walks straight through. The clicks
  // below were re-picked after #517 reshaped this seed's terrain.
  const Scene scene = GenerateUrbanMap(2929826991u);
  const float speed = constants::kMoveSpeed;
  const float budget = speed * constants::kRoundDuration;
  const struct {
    glm::vec3 start, goal;
  } cases[] = {
      {{-113.16f, 0, 94.58f}, {-100.39f, 5.58f, 97.19f}},
      {{-121.02f, 0, 59.58f}, {-117.73f, 6.23f, 52.98f}},
      {{-121.10f, 0, 8.68f}, {-109.79f, 13.97f, -0.64f}},
      {{-129.46f, 0, 69.94f}, {-133.01f, 5.83f, 69.01f}},
  };
  for (const auto& test : cases) {
    glm::vec3 start = test.start;
    start.y = scene.ground.HeightAt(start.x, start.z);
    const float reach = budget + kMaxJumpGap + 3.0f * constants::kAgentRadius;
    const float half = scene.mapHalfExtent;
    NavRegion region;
    region.xMin = std::max(-half, start.x - reach);
    region.xMax = std::min(half, start.x + reach);
    region.zMin = std::max(-half, start.z - reach);
    region.zMax = std::min(half, start.z + reach);
    NavMesh mesh;
    mesh.Build(scene.obstacles, region, constants::kAgentRadius, &scene.ground,
               &scene.walkSurfaces, &scene.terrainTunnels);
    mesh.PrepareTraversals(scene.obstacles, start, speed, budget);
    const ReachField field = mesh.ComputeReachField(start, budget, 0.25f);
    CHECK(field.CoversPoint(test.goal, 1.0f));
    std::vector<glm::vec3> path;
    std::vector<PathRide> rides;
    CHECK(mesh.FindMovePath(start, test.goal, budget, &path, &rides));
    CHECK(!path.empty() && MovePathCost(path, rides, speed) <= budget + 1e-3f);
  }
}

// Issue #585: planning inside a multi-storey building lagged after timed
// traversals landed. Every landing's route to every stacked floor was
// pathfound per frontier node (and swept against the other figures' plans
// even when it could not win), and GenerateLinks' standability probes
// scanned every padded wall. Opening the frontier on an upper floor,
// refreshing it (as a peer's plan change does) and planning a leg with its
// chained frontier are held to a work budget (deterministic, unlike wall
// time) that the old code overran many times over.
struct InteriorPlanningWork {
  size_t surfacePaths = 0, polygonTests = 0, spans = 0;
  bool planned = false, refreshed = false;
};

InteriorPlanningWork MeasureInteriorPlanning() {
  MapGeneratorConfig config;  // The app's default urban-elevated map.
  config.arteryCount = 2;
  config.elevatedHighway = OverpassMode::On;
  Scene scene = GenerateUrbanMap(2024u, config);
  // A storey well above the street: the sixth-highest building floor.
  std::vector<std::pair<float, size_t>> floors;
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const WalkSurface& w = scene.walkSurfaces[i];
    if (w.building < 0 || w.stair || w.dead || w.vertices.size() < 3) continue;
    const float y = w.vertices.front().y;
    if (y < 3.0f || std::any_of(w.vertices.begin(), w.vertices.end(),
                                [&](const glm::vec3& v) { return std::abs(v.y - y) > 0.01f; }))
      continue;
    floors.emplace_back(-y, i);
  }
  std::sort(floors.begin(), floors.end());
  InteriorPlanningWork work;
  if (floors.size() < 6) return work;
  glm::vec3 start(0.0f);
  const WalkSurface& floor = scene.walkSurfaces[floors[5].second];
  for (const glm::vec3& v : floor.vertices) start += v / static_cast<float>(floor.vertices.size());
  int mover = -1;
  for (Unit& unit : scene.units) {
    if (unit.team == Team::Blue && unit.alive) {
      unit.position = start;
      mover = unit.id;
      break;
    }
  }
  GameLogic game(scene);
  const NavMesh& mesh = game.GetNavMesh();
  game.ClickUnit(mover, Team::Blue);
  game.ChooseMove();
  work.spans = mesh.TraversalSpans().size();
  const ReachField* field = game.MoveFrontier();
  if (!field) return work;
  // A peer's plan change re-prices the same frontier (issue #267).
  game.CancelAction();  // Back to the action menu, then Move again.
  if (game.Mode() != InputMode::ActionMenu) return work;
  game.ChooseMove();
  field = game.MoveFrontier();
  if (!field || field->nx == 0) return work;
  work.refreshed = true;
  glm::vec3 goal = start;
  float farthest = -1.0f;
  for (int iz = 0; iz < field->nz; iz += 4) {
    for (int ix = 0; ix < field->nx; ix += 4) {
      if (!field->Reached(ix, iz)) continue;
      const glm::vec3 node = field->Node(ix, iz);
      if (const float d = glm::distance(node, start); d > farthest) {
        farthest = d;
        goal = node;
      }
    }
  }
  game.ClickGround(goal, Team::Blue);  // Plans the leg, opens the chained frontier.
  const Unit* unit = game.FindUnit(mover);
  work.planned = unit && unit->plan.movePath.size() > 1;
  // EnsureNavMeshFor rebuilds the mesh in place: its counters run on.
  work.surfacePaths = mesh.SurfacePathSearches();
  work.polygonTests = mesh.WalkablePolygonTests();
  return work;
}

void TestInteriorPlanningWork() {
  const InteriorPlanningWork work = MeasureInteriorPlanning();
  std::printf("interior planning: %zu spans, %zu surface pathfinds, %zu wall tests\n", work.spans,
              work.surfacePaths, work.polygonTests);
  CHECK(work.spans > 0);  // Still a scene with traversals to price.
  CHECK(work.refreshed && work.planned);
  // Before #585: ~432k pathfinds and ~3.6M wall tests; after: ~23k / ~4k.
  CHECK(work.surfacePaths < 80000);
  CHECK(work.polygonTests < 100000);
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
  TestStraightCrossings();
  TestObliqueCrossing();
  TestKilledMidCrossing();
  TestServerAgreesMidAir();
  TestFiresMidAir();
  TestNoFireWhileClimbing();
  TestWalkOutBends();
  TestUrbanStairClicks();
  TestInteriorPlanningWork();
  return g_failures ? 1 : 0;
}
