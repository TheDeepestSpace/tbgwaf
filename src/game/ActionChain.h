#pragma once

// Multi-action turns (issue #399): the timing rules every planner (human
// HUD, Jev, the server's validation) and the simulator share.
//
// A figure's turn is an ordered chain of actions -- Unit::carry (the
// remainder of whatever froze mid-playout last round), Unit::planPrefix,
// then Unit::plan -- that play back to back from t = 0 of the round. Each
// action has a duration, priced the same way everywhere:
//   - Move: its path's move cost (rides at kZiplineCostFactor) / run speed.
//   - Peek: the fixed out/hold/return beat, kPeekTotalSeconds.
//   - Shoot: one weapon interval per shot (ShootActionSeconds), so a burst
//     at the weapon's round-window cap exactly fills an empty turn.
//   - Throw: the throw beat, kThrowAnimDuration; the grenade leaves at the
//     action's start and flies on its own clock. One that has not gone off
//     by the 5 s mark hangs frozen in flight through planning and detonates
//     in the next round (issue #513), so a throw may be chained anywhere.
//   - Pass: zero (the figure just stands for whatever is left).
// The turn budget is kTurnBudgetSeconds (5 s). An action may be added while
// the chain so far ends strictly before the budget -- so the chain's last
// action may run past it. A move is clamped to what is left (its range
// shrinks with the budget); a peek or burst is not, and overruns. At the
// 5 s mark the simulator freezes whatever is still playing mid-action (the
// figure holds that pose -- leaned out, mid-stride, gun up -- through the
// planning phase, seen and shootable like any other pose) and carries the
// remainder over: it resumes first thing next round and eats that much of
// the new turn's budget. A remainder longer than a whole turn carries on
// into the round after (the budget floors at zero, never negative).

#include <iosfwd>
#include <vector>

#include <glm/glm.hpp>

#include "game/Types.h"
#include "game/Unit.h"
#include "game/Weapon.h"

namespace tactics {

constexpr float kTurnBudgetSeconds = constants::kRoundDuration;
// Slack for comparing chain times priced from float paths: a remainder this
// short is "done", a chain ending this close to the budget "fits".
constexpr float kChainEpsilon = 0.05f;

const PathRide* RideAtSegment(const std::vector<PathRide>& rides, size_t segment);
// Move-budget cost of a path: walked segments cost their length, ride
// segments the zipline's length-proportional ride cost.
float MovePathCost(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides);
// Where a figure following `path` (rides priced like MovePathCost) is `t`
// seconds after it set off; it stands at the path's end afterwards.
glm::vec3 PathPositionAt(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                         float runSpeed, float t);

// Seconds one shooting action of `shots` bullets takes: bullet k leaves at
// k intervals in, and the action ends one interval after the last.
float ShootActionSeconds(WeaponType weapon, int shots);

// True for the action kinds that take part in a chain (Move/Shoot/Peek/Throw).
bool IsChainAction(const PlannedAction& action);
// Full duration of `action` for `unit`, ignoring any progress already made.
float ActionTotalSeconds(const Unit& unit, const PlannedAction& action);
// What is left of it: the full duration minus PlannedAction::progress.
float ActionSeconds(const Unit& unit, const PlannedAction& action);

// Seconds of last round's frozen remainder this turn starts with.
float CarrySeconds(const Unit& unit);
// Carry plus every planPrefix action: when `plan` starts.
float PlanStartSeconds(const Unit& unit);
// The whole chain: carry + planPrefix + plan.
float ChainSeconds(const Unit& unit);
// Budget the chain leaves unspent (0 once it reaches or overruns 5 s).
float RemainingBudgetSeconds(const Unit& unit);
// How far the chain runs past the 5 s mark (0 if it fits).
float OverrunSeconds(const Unit& unit);
// True when another action can still be appended: the chain ends before 5 s.
bool CanAppendAction(const Unit& unit);
// A living figure that still has to be given an action this turn. A figure
// whose carried-over remainder already fills the whole turn has nothing to
// plan (it just keeps playing), so it does not hold up the commit.
bool NeedsPlan(const Unit& unit);
// Folds an empty `plan` behind a non-empty prefix back into place (the last
// prefix action becomes the editable plan again).
void NormalizeChain(Unit* unit);

// The figure's whole chain for this turn, in playback order (Pass/None
// entries skipped). `extra`, when given, is appended after `plan` (a
// candidate action being priced before it is recorded); with
// `replacePlan`, it stands in for `plan` instead.
std::vector<const PlannedAction*> ChainActions(const Unit& unit, const PlannedAction* extra = nullptr,
                                               bool replacePlan = false);
// Where the figure stands once the given actions (starting at its current
// position) have all played out.
glm::vec3 ChainEndPosition(const Unit& unit, const std::vector<const PlannedAction*>& actions);
// Copy of `unit` standing where it will when `actions` have played out: at
// their end position, turned to the last move's final facing. What a shot
// planned right after them leaves from (its cone preview, its aim).
Unit ChainStandIn(const Unit& unit, const std::vector<const PlannedAction*>& actions);
// Where the figure is `t` seconds into the round while playing `actions`.
glm::vec3 ChainPositionAt(const Unit& unit, const std::vector<const PlannedAction*>& actions,
                          float t);

// Text form of an action list (snapshots, server state): count, then per
// action its type, shot/aim/peek fields, progress, end facing and path.
void WriteActionList(std::ostream& out, const std::vector<PlannedAction>& actions);
bool ReadActionList(std::istream& in, std::vector<PlannedAction>* actions);

}  // namespace tactics
