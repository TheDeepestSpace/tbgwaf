// Server-side move-apply profiler (PR #394 preview hang). Times what one
// relayed move action costs the single-threaded server -- ApplyPlanAction
// replays the whole click flow -- and what each facing-only re-send of the
// same move costs (a facing drag used to queue dozens of those per second).
// Headless (links the logic/net libraries only) and manual-run, like the
// performance suite:
//
//   ./build/tactics_move_apply_profile [seed] [rounds] [map] [lazy|eager]
//
// `rounds` full rounds are played out first (everyone walks, so positions and
// plans resemble a mid-match state), the measured unit's move is applied, and
// the same action is re-applied five times with only the facing changed.
// `lazy` (default; what GameSession configures) defers the move-frontier
// rebuild to where validation needs it; `eager` is the interactive client's
// mode, and what the server ran before the fix.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <utility>
#include <vector>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "net/ActionApply.h"
#include "net/Protocol.h"

namespace {

using Clock = std::chrono::steady_clock;

double MsSince(Clock::time_point t0) {
  return std::chrono::duration<double, std::milli>(Clock::now() - t0).count();
}

void BackToSelection(tactics::GameLogic& game) {
  for (int i = 0; i < 4 && game.Mode() != tactics::InputMode::AwaitingSelection; ++i) {
    game.CancelAction();
  }
}

// Farthest reached frontier node (needs eager mode so the frontier exists).
bool PlanFarthestMove(tactics::GameLogic& game, const tactics::Unit& snapshot) {
  BackToSelection(game);
  game.ClickUnit(snapshot.id, snapshot.team);
  if (game.Mode() != tactics::InputMode::ActionMenu) return false;
  game.ChooseMove();
  const tactics::ReachField* f = game.MoveFrontier();
  if (f && f->nx > 0) {
    std::vector<std::pair<float, glm::vec3>> candidates;
    for (int iz = 0; iz < f->nz; ++iz) {
      for (int ix = 0; ix < f->nx; ++ix) {
        if (!f->Reached(ix, iz)) continue;
        const glm::vec3 node = f->Node(ix, iz);
        candidates.emplace_back(
            glm::distance(glm::vec2(node.x, node.z),
                          glm::vec2(snapshot.position.x, snapshot.position.z)),
            node);
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t c = 0; c < candidates.size() && c < 80; ++c) {
      game.ClickGround(candidates[c].second, snapshot.team);
      const tactics::Unit* after = game.FindUnit(snapshot.id);
      if (after && after->plan.type == tactics::PlannedActionType::Move) break;
    }
    game.FinishMovePlan();
  }
  BackToSelection(game);
  const tactics::Unit* after = game.FindUnit(snapshot.id);
  if (after && after->plan.type == tactics::PlannedActionType::Move) return true;
  // Could not move: pass so the round can still commit.
  game.ClickUnit(snapshot.id, snapshot.team);
  if (game.Mode() == tactics::InputMode::ActionMenu) game.ChoosePass();
  BackToSelection(game);
  return false;
}

}  // namespace

int main(int argc, char** argv) {
  uint32_t seed = 2108177068u;  // The match the hang was reported on.
  int rounds = 4;               // Measure in round 5.
  std::string kind = "urban";
  bool lazy = true;
  if (argc > 1) seed = static_cast<uint32_t>(std::strtoul(argv[1], nullptr, 10));
  if (argc > 2) rounds = std::atoi(argv[2]);
  if (argc > 3) kind = argv[3];
  if (argc > 4) lazy = std::string(argv[4]) != "eager";

  tactics::Scene scene = tactics::GenerateMapByKind(seed, kind);
  tactics::ApplySpawnHints(&scene);
  tactics::GameLogic game(scene);
  game.SetMatchSeed(seed);
  game.SetMoveRangeGate(false);  // As the server configures it.

  // Play out the warm-up rounds (eager: the planner here picks destinations
  // off the frontier).
  for (int r = 0; r < rounds; ++r) {
    for (const tactics::Unit& u : game.GetScene().units) {
      if (u.alive) PlanFarthestMove(game, u);
    }
    for (int attempt = 0; !game.CanCommitRound() && attempt < 8; ++attempt) {
      // Overlapping planned ends block the commit: demote one mover at a
      // time to a pass until the round can run.
      for (const tactics::Unit& u : game.GetScene().units) {
        if (!u.alive || u.plan.type != tactics::PlannedActionType::Move) continue;
        BackToSelection(game);
        game.ClickUnit(u.id, u.team);
        if (game.Mode() == tactics::InputMode::ActionMenu) game.ChoosePass();
        BackToSelection(game);
        break;
      }
    }
    if (!game.CanCommitRound()) {
      std::printf("round %d: cannot commit\n", r + 1);
      return 1;
    }
    game.CommitRound();
    int guard = 100000;
    while (game.Mode() == tactics::InputMode::Executing && guard-- > 0) {
      game.Update(tactics::constants::kSimStepSeconds);
    }
    if (game.Mode() == tactics::InputMode::GameOver) {
      std::printf("game over after round %d\n", r + 1);
      break;
    }
  }
  std::printf("measuring at round %d (%s frontier)\n", game.RoundNumber(),
              lazy ? "lazy" : "eager");

  // Everyone else gets a plan, so the measured move prices against their
  // trajectories (moving blockers), as mid-match moves do.
  const auto& units = game.GetScene().units;
  int measuredId = -1;
  for (const tactics::Unit& u : units) {
    if (u.alive && u.team == tactics::Team::Blue) {
      measuredId = u.id;
      break;
    }
  }
  if (measuredId < 0) {
    std::printf("no blue unit alive\n");
    return 1;
  }
  for (const tactics::Unit& u : units) {
    if (u.alive && u.id != measuredId) PlanFarthestMove(game, u);
  }
  BackToSelection(game);
  if (!PlanFarthestMove(game, *game.FindUnit(measuredId))) {
    std::printf("measured unit could not plan a move\n");
    return 1;
  }

  game.SetMoveFrontierLazy(lazy);
  tactics::net::Action action = tactics::net::PlanToAction(*game.FindUnit(measuredId));
  if (action.kind != tactics::net::ActionKind::Move) {
    std::printf("measured plan did not survive as a move\n");
    return 1;
  }
  // First apply on a cold interaction state (what the move click costs the
  // server), then facing-only re-sends (what each frame of a facing drag
  // used to cost it).
  {
    std::string error;
    const auto t0 = Clock::now();
    const bool ok = tactics::net::ApplyPlanAction(game, game.FindUnit(measuredId)->team, action,
                                                  &error);
    std::printf("move apply: %.1f ms%s%s\n", MsSince(t0), ok ? "" : " FAILED: ",
                ok ? "" : error.c_str());
  }
  double total = 0.0;
  const int kResends = 5;
  for (int i = 0; i < kResends; ++i) {
    action.facing = 0.1f * static_cast<float>(i + 1);
    std::string error;
    const auto t0 = Clock::now();
    const bool ok = tactics::net::ApplyPlanAction(game, game.FindUnit(measuredId)->team, action,
                                                  &error);
    const double ms = MsSince(t0);
    total += ms;
    std::printf("facing re-send %d: %.1f ms%s%s\n", i + 1, ms, ok ? "" : " FAILED: ",
                ok ? "" : error.c_str());
  }
  std::printf("mean facing re-send: %.1f ms\n", total / kResends);
  return 0;
}
