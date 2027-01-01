#include "net/ActionApply.h"

#include <cmath>

namespace tactics::net {

using tactics::GameLogic;
using tactics::InputMode;
using tactics::PlannedAction;
using tactics::PlannedActionType;
using tactics::Team;
using tactics::Unit;

namespace {

// Leaves the click-flow state machine idle (no selection, no pending target).
void ResetInteraction(GameLogic& game) {
  for (int i = 0; i < 3 && game.Mode() != InputMode::AwaitingSelection &&
                  game.Mode() != InputMode::Executing && game.Mode() != InputMode::GameOver;
       ++i) {
    game.CancelAction();
  }
}

constexpr float kWaypointTolerance = 0.05f;  // Wire rounding slack.

}  // namespace

bool ApplyPlanAction(GameLogic& game, Team team, const Action& action, std::string* error) {
  auto Fail = [&](const char* why) {
    *error = why;
    return false;
  };
  if (action.kind == ActionKind::Commit || action.kind == ActionKind::NewMatch) {
    return Fail("not a planning action");
  }
  if (game.Mode() == InputMode::Executing || game.Mode() == InputMode::GameOver) {
    return Fail("planning is closed");
  }
  Unit* unit = game.FindUnit(action.unit);
  if (!unit) return Fail("no such unit");
  if (unit->team != team) return Fail("not your unit");
  if (!unit->alive) return Fail("unit is dead");

  if (action.kind == ActionKind::Focus) return true;
  if (action.kind == ActionKind::Reaction) {
    game.SetReactions(unit->id, action.reactions);
    return true;
  }
  if (action.kind == ActionKind::Cancel) {
    unit->plan = PlannedAction{};
    unit->planPrefix.clear();
    return true;
  }

  ResetInteraction(game);
  const PlannedAction saved = unit->plan;
  const std::vector<PlannedAction> savedPrefix = unit->planPrefix;
  auto Rollback = [&](const char* why) {
    ResetInteraction(game);
    unit->plan = saved;
    unit->planPrefix = savedPrefix;
    return Fail(why);
  };

  // One step of the turn: the head replaces the figure's plan; each "then"
  // step (issue #399) is appended through the action menu's Then...
  auto ApplyStep = [&](const Action& step, bool append) -> const char* {
    game.ClickUnit(unit->id, team);
    if (game.SelectedUnitId() != unit->id || game.Mode() != InputMode::ActionMenu) {
      return "could not select unit";
    }
    if (append) {
      game.ChooseThen();
      if (!game.AppendPending()) {
        return "no room to chain another action (the turn's 5 s budget is spent)";
      }
    }
    switch (step.kind) {
      case ActionKind::Pass:
        game.ChoosePass();
        return nullptr;
      case ActionKind::Throw:
        if (!step.aimPoint) return "throw needs an aim point";
        game.ChooseThrow();
        if (game.Mode() != InputMode::AwaitingThrowTarget) return "no grenades to throw";
        game.PlaceThrowPoint(*step.aimPoint, team);
        if (step.fuse) game.SetThrowFuse(*step.fuse, team);
        game.ConfirmThrow(team);
        if (game.Mode() != InputMode::AwaitingSelection) {
          return "throw target not throwable (or no grenades)";
        }
        return nullptr;
      case ActionKind::Peek:
        game.ChoosePeek(step.side);
        if (game.Mode() != InputMode::AwaitingSelection) {
          return "cannot peek there (not a tactical cover tile with that corner open, nor low cover)";
        }
        return nullptr;
      case ActionKind::Shoot: {
        game.ChooseShoot();
        game.SetPlannedShotCount(step.shots, team);
        if (step.aimPoint) {
          game.PlaceAimPoint(*step.aimPoint, team);
          game.ConfirmAim(team);
        } else {
          game.ClickUnit(step.target, team);
        }
        if (game.Mode() != InputMode::AwaitingSelection) {
          return "invalid shot target (not an enemy in your team's view)";
        }
        return nullptr;
      }
      case ActionKind::Move: {
        game.ChooseMove();
        for (const glm::vec3& waypoint : step.waypoints) {
          game.ClickGround(waypoint, team);
          if (glm::distance(game.MoveChainEnd(), waypoint) > kWaypointTolerance) {
            return "waypoint unreachable (no path, or beyond what is left of the turn's move budget)";
          }
        }
        game.FinishMovePlan();
        if (game.Mode() != InputMode::AwaitingSelection) return "move was not accepted";
        if (step.facing) game.SetPlannedMoveFacing(unit->id, *step.facing, team);
        if (step.pitch) game.SetPlannedMovePitch(unit->id, *step.pitch, team);
        return nullptr;
      }
      default:
        return "unsupported action";
    }
  };

  if (const char* why = ApplyStep(action, false)) return Rollback(why);
  for (const Action& step : action.then) {
    // A routed move (later-round legs) can only end the chain.
    if (const char* why = ApplyStep(step, true)) return Rollback(why);
  }
  return true;
}

namespace {

Action ActionFromPlanned(int unitId, const PlannedAction& plan) {
  Action a;
  a.unit = unitId;
  switch (plan.type) {
    case PlannedActionType::Move:
      a.kind = ActionKind::Move;
      if (!plan.movePath.empty()) a.waypoints.push_back(plan.movePath.back());
      for (const auto& leg : plan.queuedLegs) {
        if (!leg.empty()) a.waypoints.push_back(leg.back());
      }
      a.facing = plan.endFacingYaw;
      a.pitch = plan.endFacingPitch;
      if (a.waypoints.empty()) a.kind = ActionKind::Cancel;
      break;
    case PlannedActionType::Shoot:
      a.kind = ActionKind::Shoot;
      a.target = plan.shootTargetId;
      if (plan.hasAimPoint) a.aimPoint = plan.aimPoint;
      a.shots = plan.shots;
      break;
    case PlannedActionType::Pass: a.kind = ActionKind::Pass; break;
    case PlannedActionType::Throw:
      a.kind = ActionKind::Throw;
      if (plan.hasAimPoint) a.aimPoint = plan.aimPoint;
      if (plan.throwFuse > 0.0f) a.fuse = plan.throwFuse;
      break;
    case PlannedActionType::Peek:
      a.kind = ActionKind::Peek;
      a.side = plan.peekSide;
      break;
    case PlannedActionType::None: a.kind = ActionKind::Cancel; break;
  }
  return a;
}

}  // namespace

Action PlanToAction(const Unit& unit) {
  // The turn's chain (issue #399): its first action, then the rest as "then".
  std::vector<const PlannedAction*> chain;
  for (const PlannedAction& a : unit.planPrefix) chain.push_back(&a);
  if (unit.plan.type != PlannedActionType::None || chain.empty()) chain.push_back(&unit.plan);
  Action head = ActionFromPlanned(unit.id, *chain.front());
  if (head.kind == ActionKind::Move || head.kind == ActionKind::Shoot ||
      head.kind == ActionKind::Peek ||
      head.kind == ActionKind::Throw) {
    for (size_t i = 1; i < chain.size(); ++i) {
      Action step = ActionFromPlanned(unit.id, *chain[i]);
      if (step.kind == ActionKind::Cancel || step.kind == ActionKind::Pass) continue;
      head.then.push_back(std::move(step));
    }
  }
  return head;
}

}  // namespace tactics::net
