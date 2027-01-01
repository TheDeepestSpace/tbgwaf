#pragma once

#include <vector>
#include <array>
#include <cstdint>
#include <optional>
#include <string>

#include "ai/JevPlanner.h"
#include "game/GameLogic.h"
#include "game/Squad.h"
#include "net/Json.h"
#include "net/Protocol.h"

namespace tactics::server {

// One authoritative match: a GameLogic instance plus the per-team "ready to
// commit" handshake. Transport-agnostic (no sockets), so it is unit-testable
// and the WebSocket layer stays a thin pipe.
class GameSession {
 public:
  // `roundLimit` > 0 ends the match as a draw after that many rounds.
  // `squads` (Blue's, Red's) arm each team's figures; the default is the
  // standard loadout.
  explicit GameSession(uint32_t seed, std::string mapKind = "", bool ctf = false,
                       int roundLimit = 0,
                       std::array<Squad, 2> squads = {DefaultSquad(), DefaultSquad()});
  // A match on a fixed, explicitly built scene (test control tap); `new_match`
  // restarts on the same scene.
  explicit GameSession(const Scene& scene);

  // Test knobs (control tap): the friendly-fire flag and pinned shot rolls
  // (consumed in resolution order, repeating when exhausted; empty = seeded RNG).
  void ConfigureForTest(bool friendlyFire, bool figureOverlapCheck, std::vector<float> shotRolls);

  uint32_t seed() const { return seed_; }
  const std::string& mapKind() const { return mapKind_; }
  bool ctf() const { return ctf_; }
  int roundLimit() const { return roundLimit_; }
  const std::array<Squad, 2>& squads() const { return squads_; }
  // Marks the teams Jev plays: after `new_match` their squad is picked again
  // from the new seed (a human seat keeps its squad).
  void SetJevSeats(bool blue, bool red) { jev_ = {blue, red}; }
  const GameLogic& game() const { return game_; }

  struct Result {
    bool ok = true;
    std::string error;
  };
  // Validates and applies one client action on behalf of `team`. Plan edits
  // clear that team's ready flag; Commit marks it ready (all of the team's
  // living figures must have a plan); NewMatch restarts after game over with
  // `newSeed`.
  Result Apply(Team team, const net::Action& action, uint32_t newSeed = 0);

  // True while plans can still change (not simulating, not over).
  bool PlanningOpen() const {
    return game_.Mode() != InputMode::Executing && game_.Mode() != InputMode::GameOver;
  }
  // A bot-controlled team's plan: `choices` (one option id per acting figure)
  // is rechecked against the live game and replayed through the normal
  // click/plan path, whole or not at all; on success the team is committed.
  // `request == nullptr` just commits (nothing was left to plan).
  Result ApplyBotPlan(Team team, const ai::JevRequest* request,
                      const std::vector<std::string>& choices);

  // The team's plans and playbook as stored when it commits (persistence), and
  // the inverse: replays such orders through Apply() and commits the team.
  net::Json OrdersFor(Team team) const;
  Result ApplyOrders(Team team, const net::Json& orders);
  // Hash of the rule state (compared after replaying a stored match).
  std::string StateChecksum() const { return std::to_string(game_.StateHash()); }

  bool Ready(Team team) const { return ready_[static_cast<int>(team)]; }
  bool BothReady() const { return Ready(Team::Blue) && Ready(Team::Red); }

  // Commits and fully simulates the round (call when BothReady()). Returns
  // one "round" message per team, indexed by Team: a fog-filtered timeline
  // (only what that team could see) plus the resulting rule state. Index 2 is
  // the spectator's: the same round, unfiltered.
  std::array<net::Json, 3> RunRound();

  // After game over: every round's unfiltered timeline, so each player can
  // replay the whole match with both teams visible (issue #284). Only send
  // once the match is over; mid-match it would leak the fog.
  net::Json RevealMessage() const;

  // Debug command: removes obstacle `index` from the world now (between
  // rounds or mid-match). The change joins the world log; clients get it in
  // the next round message, or immediately via WorldDeltaMessage.
  bool DebugRemoveObstacle(int index) { return game_.DebugRemoveObstacle(index); }
  // Debug bomb (issue #350): place/move it, then either detonate immediately
  // (between rounds; broadcast the delta via TakeWorldDelta) or arm it for a
  // time into the next round -- the detonation then happens inside RunRound
  // and its changes ship with the round message at that timestamp.
  void DebugPlaceBomb(const glm::vec3& position, float radius,
                      float impulse = kDefaultBombImpulse) {
    game_.DebugPlaceBomb(position, radius, impulse);
  }
  // Debug menu: radius / debris impulse of thrown grenades' blasts.
  void SetGrenadeBlast(float radius, float impulse) { game_.SetGrenadeBlast(radius, impulse); }
  // Debug menu: queue a grenade from the camera; it launches with the next
  // commit (the physics freeze applies) and explodes on first contact.
  bool DebugQueueGrenade(const glm::vec3& origin, const glm::vec3& direction) {
    return game_.DebugQueueGrenade(origin, direction);
  }
  bool DebugArmBomb(float atSeconds) { return game_.DebugArmBomb(atSeconds); }
  bool DebugDetonateBomb() { return game_.DebugDetonateBomb(); }
  // Unsent world changes (empty array when none); marks them sent.
  net::Json TakeWorldDelta();

  // Rule-state views for one team (fog-filtered; own plans included).
  net::Json StateMessage(Team team) const;
  net::Json PlansMessage(Team team) const;
  // Read-only spectator views: every unit, and both teams' plans.
  net::Json SpectatorStateMessage() const;
  net::Json SpectatorPlansMessage() const;

  // Unfiltered ground truth for tests: round/winner, every unit, and which
  // units each team currently sees (so tests can check the fog the clients
  // were given against what the server computed).
  net::Json DumpState() const;

  // Debug bundles (issue #532): the rule state as `viewer` sees it (nullopt =
  // unfiltered) and the whole world-change log.
  net::Json DebugState(std::optional<Team> viewer) const { return StateBody(viewer); }
  net::Json FullWorldLog() const { return WorldLog(0); }

 private:
  net::Json StateBody(std::optional<Team> viewer) const;  // nullopt: unfiltered.
  net::Json WorldLog(size_t from) const;

  uint32_t seed_;
  std::string mapKind_;  // See GenerateMapByKind; "" = default city.
  bool ctf_ = false;     // Capture the Flag objective on generated maps.
  int roundLimit_ = 0;
  std::array<Squad, 2> squads_{DefaultSquad(), DefaultSquad()};
  std::array<bool, 2> jev_{false, false};
  std::optional<Scene> fixedScene_;
  static net::Json OrdersOf(const GameLogic& game, Team team);
  GameLogic game_;
  std::array<bool, 2> ready_{false, false};
  size_t worldSent_ = 0;  // World-log entries already shipped in a round message.
  std::vector<net::Json> history_;  // Unfiltered round messages of this match.
};

constexpr float kSimStep = constants::kSimStepSeconds;
constexpr int kFrameEvery = 3;  // Timeline sampled at 10 Hz.

}  // namespace tactics::server
