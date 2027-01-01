// Multi-action turns (issue #399): the 5 s budget, overrun freeze and
// carry-over, exercised below the YAML scenarios (tests/scenarios/turn_*)
// where they need direct state: snapshot/replay determinism across tick
// sizes, peer-plan clamping, the carry floor, the wire protocol's "then"
// chains and server-side validation, and Jev's budget.

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

#include "ai/JevPlanner.h"
#include "game/ActionChain.h"
#include "game/GameLogic.h"
#include "game/ReproLog.h"
#include "net/ActionApply.h"
#include "net/Protocol.h"
#include "test_util.h"

using tactics::GameLogic;
using tactics::GameSnapshot;
using tactics::InputMode;
using tactics::PlannedAction;
using tactics::PlannedActionType;
using tactics::Team;
using tactics::Unit;

namespace {

// Open field: Blue 0 (assault rifle) and 1 (sniper) face Red 2 (Deagle) and
// 3 (assault rifle) across 20 units. Passive playbooks: nobody reacts.
tactics::Scene OpenScene() {
  tactics::Scene scene;
  scene.mapHalfExtent = 25.0f;
  const glm::vec3 spots[4] = {{-10, 0, 0}, {-10, 0, 6}, {10, 0, 0}, {10, 0, 6}};
  for (int i = 0; i < 4; ++i) {
    Unit u;
    u.id = i;
    u.team = i < 2 ? Team::Blue : Team::Red;
    u.position = spots[i];
    u.facingYaw = i < 2 ? 0.0f : 3.14159265f;
    u.weapon = tactics::DefaultWeaponForUnit(i);
    scene.units.push_back(u);
  }
  return scene;
}

GameLogic MakeGame() {
  GameLogic game(OpenScene());
  game.SetPlaybook(Team::Blue, tactics::SquadPlaybook::Passive());
  game.SetPlaybook(Team::Red, tactics::SquadPlaybook::Passive());
  game.SetShotRollSource([] { return 0.99f; });  // Every bullet misses.
  game.SetMoveFrontierEnabled(false);
  return game;
}

Team TeamOf(const GameLogic& game, int id) { return game.FindUnit(id)->team; }

bool Then(GameLogic& game, int id, bool append) {
  game.ClickUnit(id, TeamOf(game, id));
  if (append) game.ChooseThen();
  return !append || game.AppendPending();
}

bool PlanMove(GameLogic& game, int id, glm::vec3 dest, bool append = false) {
  if (!Then(game, id, append)) return false;
  game.ChooseMove();
  game.ClickGround(dest, TeamOf(game, id));
  game.FinishMovePlan();
  return game.Mode() == InputMode::AwaitingSelection;
}

bool PlanShoot(GameLogic& game, int id, int target, int shots, bool append = false) {
  if (!Then(game, id, append)) return false;
  game.ChooseShoot();
  game.SetPlannedShotCount(shots, TeamOf(game, id));
  game.ClickUnit(target, TeamOf(game, id));
  return game.Mode() == InputMode::AwaitingSelection;
}

void PlanPass(GameLogic& game, int id) {
  game.ClickUnit(id, TeamOf(game, id));
  game.ChoosePass();
}

void RunRound(GameLogic& game, float dt) {
  game.CommitRound();
  for (int i = 0; i < 100000 && game.Mode() == InputMode::Executing; ++i) game.Update(dt);
}

bool Near(float a, float b, float eps = 2e-3f) { return std::fabs(a - b) <= eps; }

// Unit 0: run 2 s, 10-shot burst (1.6 s), run 1 s = 4.6 s, fits.
// Unit 1: run 4 s, 3-shot sniper burst (3 s) = 7 s: 2 s overrun, frozen
// mid-burst. Red passes.
void PlanTestChains(GameLogic& game) {
  CHECK(PlanMove(game, 0, {-2, 0, 0}));
  CHECK(PlanShoot(game, 0, 2, 10, true));
  CHECK(PlanMove(game, 0, {-2, 0, -4}, true));
  CHECK(PlanMove(game, 1, {6, 0, 6}));
  CHECK(PlanShoot(game, 1, 3, 3, true));
  PlanPass(game, 2);
  PlanPass(game, 3);
}

void TestChainPricingAndAppendRules() {
  GameLogic game = MakeGame();
  PlanTestChains(game);
  const Unit& u0 = *game.FindUnit(0);
  const Unit& u1 = *game.FindUnit(1);
  CHECK(u0.planPrefix.size() == 2);
  CHECK(Near(tactics::ChainSeconds(u0), 4.6f));
  CHECK(Near(tactics::RemainingBudgetSeconds(u0), 0.4f));
  CHECK(Near(tactics::ChainSeconds(u1), 7.0f));
  CHECK(Near(tactics::OverrunSeconds(u1), 2.0f));
  CHECK(!tactics::CanAppendAction(u1));
  // No further "then" past the budget; a move cannot exceed the remainder.
  game.ClickUnit(1, Team::Blue);
  CHECK(!game.CanChooseThen());
  game.CancelAction();
  game.ClickUnit(0, Team::Blue);
  game.ChooseThen();
  CHECK(game.AppendPending());
  CHECK(Near(game.SlotMoveBudget(u0), 1.6f));
  game.ChooseMove();
  game.ClickGround({-2, 0, -8}, Team::Blue);  // 4 units: over the 1.6 left.
  CHECK(game.FindUnit(0)->planPrefix.size() == 2);
  game.CancelAction();
  game.CancelAction();
  CHECK(game.FindUnit(0)->planPrefix.size() == 2);  // Backed out cleanly.
  CHECK(game.CanCommitRound());
}

void TestSnapshotRoundTripAndLegacyText() {
  {
    GameLogic game = MakeGame();
    PlanPass(game, 0);
    const std::string text = tactics::SerializeSnapshot(game.ExportState());
    CHECK(text.find("chains") == std::string::npos);  // Historical text kept.
  }
  GameLogic game = MakeGame();
  PlanTestChains(game);
  const std::string text = tactics::SerializeSnapshot(game.ExportState());
  CHECK(text.find("chains") != std::string::npos);
  GameSnapshot snap;
  CHECK(tactics::DeserializeSnapshot(text, &snap));
  CHECK(tactics::SerializeSnapshot(snap) == text);
  GameLogic mirror = MakeGame();
  CHECK(mirror.ImportState(snap));
  CHECK(mirror.FindUnit(0)->planPrefix.size() == 2);
  CHECK(Near(tactics::ChainSeconds(*mirror.FindUnit(0)), 4.6f));
  CHECK(mirror.StateHash() == game.StateHash());
  // Truncated trailer is rejected, not half-applied.
  GameSnapshot bad;
  CHECK(!tactics::DeserializeSnapshot(text.substr(0, text.size() - 4), &bad));
}

void TestTimingIndependentOfTickSize() {
  struct Outcome {
    glm::vec3 p0, p1;
    float carry1;
    int shotsDone;
    uint64_t hash;
  };
  auto Run = [](float dt) {
    GameLogic game = MakeGame();
    PlanTestChains(game);
    RunRound(game, dt);
    const Unit& u1 = *game.FindUnit(1);
    Outcome o{game.FindUnit(0)->position, u1.position, tactics::CarrySeconds(u1),
              u1.carry.empty() ? -1 : u1.carry.front().shotsDone, game.StateHash()};
    return o;
  };
  const Outcome a = Run(tactics::constants::kSimStepSeconds);
  const Outcome b = Run(tactics::constants::kSimStepSeconds);
  CHECK(a.hash == b.hash);  // Replays are bit-identical.
  CHECK(glm::distance(a.p0, glm::vec3(-2, 0, -4)) < 1e-3f);
  CHECK(glm::distance(a.p1, glm::vec3(6, 0, 6)) < 1e-3f);
  CHECK(Near(a.carry1, 2.0f));  // Burst started at 4.0: shots at 4 fired, 5 and 6 carry.
  CHECK(a.shotsDone == 1);
  for (const float dt : {1.0f / 60.0f, 0.1f, 0.25f, 10.0f}) {
    const Outcome c = Run(dt);
    CHECK(glm::distance(c.p0, a.p0) < 1e-3f);
    CHECK(glm::distance(c.p1, a.p1) < 1e-3f);
    CHECK(Near(c.carry1, a.carry1, 0.02f));
    CHECK(c.shotsDone == a.shotsDone);
  }
}

void TestCarryResumesAndMirrors() {
  GameLogic game = MakeGame();
  PlanTestChains(game);
  RunRound(game, tactics::constants::kSimStepSeconds);
  CHECK(game.RoundNumber() == 2);
  const Unit& u1 = *game.FindUnit(1);
  CHECK(u1.carry.size() == 1 && u1.carry.front().type == PlannedActionType::Shoot);
  CHECK(Near(tactics::RemainingBudgetSeconds(u1), 3.0f));
  CHECK(tactics::NeedsPlan(u1));
  // A follower mirrors the frozen remainder exactly (same budget to plan in).
  GameLogic follower = MakeGame();
  CHECK(follower.ImportState(game.ExportState()));
  CHECK(Near(tactics::CarrySeconds(*follower.FindUnit(1)), tactics::CarrySeconds(u1), 1e-6f));
  // Next round: the carried two shots play out first, then a 12-unit run.
  CHECK(!PlanMove(game, 1, {6, 0, -8}));  // 14 units: more than the 3 s left.
  game.CancelAction();
  game.CancelAction();
  CHECK(PlanMove(game, 1, {6, 0, -5.5f}));  // 11.5 units: fits.
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);
  CHECK(Near(tactics::ChainSeconds(*game.FindUnit(1)), 2.0f + 11.5f / 4.0f));
  PlanPass(game, 0);
  PlanPass(game, 2);
  PlanPass(game, 3);
  const size_t tracersBefore = game.Tracers().size();
  (void)tracersBefore;
  RunRound(game, tactics::constants::kSimStepSeconds);
  CHECK(game.FindUnit(1)->carry.empty());
  CHECK(glm::distance(game.FindUnit(1)->position, glm::vec3(6, 0, -5.5f)) < 1e-3f);
  CHECK(game.Tracers().size() == 2);  // The two carried sniper shots.
}

void TestPeerPlansClampedToBudget() {
  GameLogic game = MakeGame();
  GameSnapshot snap = game.ExportState();
  auto Move = [](glm::vec3 a, glm::vec3 b) {
    PlannedAction m;
    m.type = PlannedActionType::Move;
    m.movePath = {a, b};
    return m;
  };
  PlannedAction peek;
  peek.type = PlannedActionType::Peek;
  for (auto& u : snap.units) {
    if (u.id == 0) {
      // 4 s run, then a 4 s run that cannot fit: cut, with what follows.
      u.planPrefix = {Move({-10, 0, 0}, {6, 0, 0}), Move({6, 0, 0}, {6, 0, 16})};
      u.planType = PlannedActionType::Shoot;
      u.planShootTargetId = 2;
    }
    if (u.id == 1) {
      // 4 s run + 3 s peek (an overrun, allowed), then a shot starting at
      // 7 s: dropped.
      u.planPrefix = {Move({-10, 0, 6}, {6, 0, 6}), peek};
      u.planType = PlannedActionType::Shoot;
      u.planShootTargetId = 3;
    }
  }
  CHECK(game.ImportTeamPlans(snap, Team::Blue));
  const Unit& u0 = *game.FindUnit(0);
  CHECK(u0.planPrefix.empty() && u0.plan.type == PlannedActionType::Move);
  CHECK(Near(tactics::ChainSeconds(u0), 4.0f));
  const Unit& u1 = *game.FindUnit(1);
  CHECK(u1.planPrefix.size() == 1 && u1.plan.type == PlannedActionType::Peek);
  CHECK(Near(tactics::ChainSeconds(u1), 7.0f));
}

void TestCarryFloor() {
  // A remainder that fills the whole turn: nothing to plan, the commit is
  // not held up, and the budget floors at zero.
  GameLogic game = MakeGame();
  GameSnapshot snap = game.ExportState();
  for (auto& u : snap.units) {
    if (u.id != 3) continue;
    PlannedAction run;
    run.type = PlannedActionType::Move;
    run.movePath = {{10, 0, 6}, {22, 0, 22}};  // 20 units: 5.0 s.
    u.carry = {run};
  }
  CHECK(game.ImportState(snap));
  const Unit& u3 = *game.FindUnit(3);
  CHECK(Near(tactics::CarrySeconds(u3), 5.0f));
  CHECK(tactics::RemainingBudgetSeconds(u3) == 0.0f);
  CHECK(!tactics::NeedsPlan(u3));
  game.ClickUnit(3, Team::Red);
  game.ChooseMove();
  game.ClickGround({12, 0, 6}, Team::Red);
  CHECK(game.FindUnit(3)->plan.type == PlannedActionType::None);  // No range left.
  game.CancelAction();
  game.CancelAction();
  PlanPass(game, 0);
  PlanPass(game, 1);
  PlanPass(game, 2);
  CHECK(game.CanCommitRound());
  RunRound(game, tactics::constants::kSimStepSeconds);
  CHECK(glm::distance(game.FindUnit(3)->position, glm::vec3(22, 0, 22)) < 1e-3f);
  CHECK(game.FindUnit(3)->carry.empty());
}

void TestProtocolChains() {
  namespace net = tactics::net;
  net::Action head;
  head.kind = net::ActionKind::Move;
  head.unit = 0;
  head.waypoints = {{-2, 0, 0}};
  net::Action shot;
  shot.kind = net::ActionKind::Shoot;
  shot.unit = 0;
  shot.target = 2;
  shot.shots = 10;
  head.then = {shot};
  net::Action parsed;
  std::string error;
  CHECK(net::ParseAction(net::EncodeAction(head), &parsed, &error));
  CHECK(parsed.then.size() == 1 && parsed.then[0].kind == net::ActionKind::Shoot &&
        parsed.then[0].unit == 0 && parsed.then[0].shots == 10);
  // Pass / nested chains are refused by the parser.
  net::Json bad = net::EncodeAction(head);
  net::Json passStep;
  passStep.Set("t", "pass");
  net::Json steps{net::Json::Array{}};
  steps.Push(passStep);
  bad.Set("then", steps);
  CHECK(!net::ParseAction(bad, &parsed, &error));
  // A throw heads a chain too, and echoes back as one.
  {
    net::Action toss;
    toss.kind = net::ActionKind::Throw;
    toss.unit = 0;
    toss.aimPoint = glm::vec3(6, 0, 0);
    net::Action walk;
    walk.kind = net::ActionKind::Move;
    walk.unit = 0;
    walk.waypoints = {{-12, 0, 0}};
    toss.then = {walk};
    net::Action tossParsed;
    CHECK(net::ParseAction(net::EncodeAction(toss), &tossParsed, &error));
    CHECK(tossParsed.kind == net::ActionKind::Throw && tossParsed.then.size() == 1);
    GameLogic g2 = MakeGame();
    CHECK(net::ApplyPlanAction(g2, Team::Blue, tossParsed, &error));
    const net::Action echo = net::PlanToAction(*g2.FindUnit(0));
    CHECK(echo.kind == net::ActionKind::Throw && echo.then.size() == 1 &&
          echo.then[0].kind == net::ActionKind::Move);
  }

  GameLogic game = MakeGame();
  CHECK(net::ApplyPlanAction(game, Team::Blue, head, &error));
  CHECK(game.FindUnit(0)->planPrefix.size() == 1);
  CHECK(Near(tactics::ChainSeconds(*game.FindUnit(0)), 3.6f));
  // The echo reproduces the same chain.
  const net::Action echo = net::PlanToAction(*game.FindUnit(0));
  CHECK(echo.kind == net::ActionKind::Move && echo.then.size() == 1 &&
        echo.then[0].kind == net::ActionKind::Shoot && echo.then[0].target == 2 &&
        echo.then[0].shots == 10);

  // Over budget: a chained move past the remaining range is rejected whole
  // and the previous chain restored.
  net::Action tooFar = head;
  net::Action run;
  run.kind = net::ActionKind::Move;
  run.unit = 0;
  run.waypoints = {{-2, 0, 12}};  // 12 units, 1.4 s left.
  tooFar.then.push_back(run);
  CHECK(!net::ApplyPlanAction(game, Team::Blue, tooFar, &error));
  CHECK(game.FindUnit(0)->planPrefix.size() == 1);
  CHECK(Near(tactics::ChainSeconds(*game.FindUnit(0)), 3.6f));
  // Nothing may start at/after 5 s.
  net::Action overrun;
  overrun.kind = net::ActionKind::Shoot;
  overrun.unit = 1;
  overrun.target = 3;
  overrun.shots = 5;  // Sniper: 5.0 s.
  net::Action more = overrun;
  more.shots = 1;
  overrun.then = {more};
  CHECK(!net::ApplyPlanAction(game, Team::Blue, overrun, &error));
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
}

void TestJevRespectsCarry() {
  GameLogic game = MakeGame();
  GameSnapshot snap = game.ExportState();
  for (auto& u : snap.units) {
    if (u.id == 2) {
      PlannedAction burst;  // Deagle, 6 shots: 3.0 s carried.
      burst.type = PlannedActionType::Shoot;
      burst.shootTargetId = 0;
      burst.shots = 6;
      u.carry = {burst};
    }
    if (u.id == 3) {
      PlannedAction run;  // A whole turn carried: not an actor.
      run.type = PlannedActionType::Move;
      run.movePath = {{10, 0, 6}, {22, 0, 22}};
      u.carry = {run};
    }
  }
  CHECK(game.ImportState(snap));
  const auto request = tactics::ai::BuildJevRequest(game, Team::Red, 7);
  CHECK(request.has_value());
  if (!request) return;
  CHECK(request->actorIds.size() == 1 && request->actorIds[0] == 2);
  bool sawMove = false, sawShot = false;
  for (const auto& c : request->candidates) {
    if (c.actorId != 2) continue;
    if (c.kind == tactics::ai::JevActionKind::Move) {
      sawMove = true;
      const glm::vec3 d = c.destination - glm::vec3(10, 0, 0);
      CHECK(glm::length(glm::vec2(d.x, d.z)) <= 8.0f + 0.25f);  // 2 s left.
    }
    if (c.kind == tactics::ai::JevActionKind::Shoot) {
      sawShot = true;
      CHECK(c.shots == 4);  // 2 s / 0.5 s.
    }
  }
  CHECK(sawMove);
  CHECK(sawShot);
  CHECK(tactics::ai::ApplyJevChoice(&game, *request,
                                    tactics::ai::DeterministicFallbackChoice(*request)));
  CHECK(tactics::OverrunSeconds(*game.FindUnit(2)) <= tactics::kChainEpsilon);
  CHECK(!tactics::NeedsPlan(*game.FindUnit(3)));
}

void TestReproLogKnowsThen() {
  tactics::InputEvent::Op op{};
  CHECK(tactics::ParseInputOp("choose_then", &op));
  CHECK(op == tactics::InputEvent::Op::ChooseThen);
  CHECK(std::string(tactics::InputOpName(tactics::InputEvent::Op::ChooseThen)) == "choose_then");
  CHECK(tactics::ParseInputOp("set_throw_fuse", &op));
  CHECK(op == tactics::InputEvent::Op::SetThrowFuse);
}

}  // namespace

// A throw is a short chain action (issue #399): move 2 s, throw (flies from
// where the move ended), then a second throw once the first beat is over.
void TestThrowChains() {
  GameLogic game = MakeGame();
  game.ClickUnit(0, Team::Blue);
  CHECK(PlanMove(game, 0, {-8, 0, 0}));  // 2 units: 0.? s at run speed.
  const float moveEnd = tactics::ChainSeconds(*game.FindUnit(0));
  auto PlanThrowAt = [&](glm::vec3 at, bool append) {
    if (!Then(game, 0, append)) return false;
    game.ChooseThrow();
    game.PlaceThrowPoint(at, Team::Blue);
    game.ConfirmThrow(Team::Blue);
    return game.Mode() == InputMode::AwaitingSelection;
  };
  CHECK(PlanThrowAt({6, 0, 0}, true));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Throw);
  CHECK(game.FindUnit(0)->planPrefix.size() == 1);
  CHECK(Near(tactics::ChainSeconds(*game.FindUnit(0)),
             moveEnd + tactics::constants::kThrowAnimDuration));
  // Range is judged from where the move ends: -8 -> 17 is out of reach from
  // the start (-10) but not from the chain end.
  CHECK(PlanThrowAt({16, 0, 0}, true));
  CHECK(game.FindUnit(0)->planPrefix.size() == 2);
  // Only two grenades: a third is refused.
  CHECK(!PlanThrowAt({6, 0, 0}, true));
  game.CancelAction();
  game.CancelAction();
  CHECK(game.FindUnit(0)->planPrefix.size() == 2);
  PlanPass(game, 1);
  PlanPass(game, 2);
  PlanPass(game, 3);
  CHECK(game.CanCommitRound());
  game.CommitRound();
  CHECK(game.Mode() == InputMode::Executing);
  CHECK(game.FindUnit(0)->grenades == tactics::constants::kStartingGrenades);  // Move first.
  for (int i = 0; i < 100000 && game.Mode() == InputMode::Executing; ++i) {
    game.Update(tactics::constants::kSimStepSeconds);
  }
  CHECK(game.FindUnit(0)->grenades == 0);
  CHECK(glm::distance(game.FindUnit(0)->position, glm::vec3(-8, 0, 0)) < 1e-3f);
  CHECK(game.Grenades().empty());
}

int main() {
  TestChainPricingAndAppendRules();
  TestSnapshotRoundTripAndLegacyText();
  TestTimingIndependentOfTickSize();
  TestCarryResumesAndMirrors();
  TestPeerPlansClampedToBudget();
  TestCarryFloor();
  TestProtocolChains();
  TestJevRespectsCarry();
  TestReproLogKnowsThen();
  TestThrowChains();
  if (g_failures == 0) {
    std::printf("All action chain tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
