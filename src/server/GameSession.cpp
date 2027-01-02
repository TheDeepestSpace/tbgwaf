#include "server/GameSession.h"

#include <algorithm>
#include <sstream>

#include "game/ActionChain.h"

#include <cmath>

#include "game/MapGenerator.h"
#include "net/ActionApply.h"

namespace tactics::server {

using net::Json;

namespace {

Json Num(double v) { return Json(v); }

bool Visible(const GameLogic& game, Team viewer, const Unit& unit, const TeamVisibility& vis) {
  (void)game;
  return unit.team == viewer || vis.UnitVisible(unit.id);
}

// Report slot 2 is the spectator's: unfiltered, so it never needs a TeamVisibility.
constexpr int kSpectatorSlot = 2;

}  // namespace

namespace {
// Seed-generated matches spawn at the map-suggested opposite corners (#226).
Scene GenerateMatchScene(uint32_t seed, const std::string& kind, bool ctf, int roundLimit) {
  Scene scene = GenerateMapByKind(seed, kind);
  ApplySpawnHints(&scene);
  scene.flag.enabled = ctf;
  scene.roundLimit = roundLimit;
  return scene;
}
}  // namespace

GameSession::GameSession(uint32_t seed, std::string mapKind, bool ctf, int roundLimit)
    : seed_(seed),
      mapKind_(std::move(mapKind)),
      ctf_(ctf),
      roundLimit_(roundLimit),
      game_(GenerateMatchScene(seed, mapKind_, ctf_, roundLimit_)) {
  game_.SetMatchSeed(seed_);  // Explosion seeds hash it (issue #350).
  game_.SetMoveRangeGate(false);  // Orders are held to the exact budget.
}

GameSession::GameSession(const Scene& scene) : seed_(0), fixedScene_(scene), game_(scene) {
  game_.SetMoveRangeGate(false);
}

void GameSession::ConfigureForTest(bool friendlyFire, bool figureOverlapCheck,
                                   std::vector<float> shotRolls) {
  game_.SetFriendlyFireEnabled(friendlyFire);
  game_.SetFigureOverlapCheckEnabled(figureOverlapCheck);
  if (shotRolls.empty()) return;
  game_.SetShotRollSource([rolls = std::move(shotRolls), next = size_t{0}]() mutable {
    return rolls[next++ % rolls.size()];
  });
}

GameSession::Result GameSession::Apply(Team team, const net::Action& action, uint32_t newSeed) {
  Result result;
  if (action.kind == net::ActionKind::Commit) {
    if (game_.Mode() == InputMode::Executing || game_.Mode() == InputMode::GameOver) {
      return {false, "planning is closed"};
    }
    for (const Unit& unit : game_.GetScene().units) {
      if (unit.team == team && tactics::NeedsPlan(unit)) {
        return {false, "every living figure needs a plan before committing"};
      }
    }
    ready_[static_cast<int>(team)] = true;
    return result;
  }
  if (action.kind == net::ActionKind::NewMatch) {
    if (game_.Mode() != InputMode::GameOver) return {false, "match is still running"};
    seed_ = newSeed;
    game_.Reset(fixedScene_ ? *fixedScene_ : GenerateMatchScene(seed_, mapKind_, ctf_, roundLimit_));
    ready_ = {false, false};
    history_.clear();
    worldSent_ = 0;
    return result;
  }
  // A commit locks the team's plans until the round runs: accepting later
  // edits would silently un-ready the team (a "did my commit do anything?"
  // trap for the client). Focus stays allowed as a validated no-op.
  if (ready_[static_cast<int>(team)] && action.kind != net::ActionKind::Focus) {
    return {false, "plans are locked in; waiting for the opponent to commit"};
  }
  if (!net::ApplyPlanAction(game_, team, action, &result.error)) {
    result.ok = false;
    return result;
  }
  return result;
}

GameSession::Result GameSession::ApplyBotPlan(Team team, const ai::JevRequest* request,
                                               const std::vector<std::string>& choices) {
  if (!PlanningOpen()) return {false, "planning is closed"};
  if (ready_[static_cast<int>(team)]) return {false, "team is already committed"};
  // Jev plans on a scratch copy and its orders are then applied to the match
  // like a human's (the click flow's side effects stay on the copy), so the
  // live match is exactly what a restart replays from the stored orders.
  Json orders = OrdersOf(game_, team);
  if (request) {
    GameLogic scratch = game_;
    if (!ai::ApplyJevChoice(&scratch, *request, choices)) {
      // Master's recovery: a failed attempt may leave the scratch half-applied.
      scratch = game_;
      if (!ai::ApplyJevChoice(&scratch, *request, ai::DeterministicFallbackChoice(*request))) {
        return {false, "Jev's plan is no longer legal"};
      }
    }
    orders = OrdersOf(scratch, team);
  }
  for (const Unit& u : game_.GetScene().units) {
    if (u.team == team) game_.FindUnit(u.id)->plan = PlannedAction{};
  }
  return ApplyOrders(team, orders);
}

Json GameSession::OrdersFor(Team team) const { return OrdersOf(game_, team); }

Json GameSession::OrdersOf(const GameLogic& game, Team team) {
  Json plans{Json::Array{}};
  Json reactions{Json::Array{}};
  for (const Unit& u : game.GetScene().units) {
    if (u.team != team || !u.alive) continue;
    plans.Push(net::EncodeAction(net::PlanToAction(u)));
    net::Action reaction;
    reaction.kind = net::ActionKind::Reaction;
    reaction.unit = u.id;
    reaction.reactions = game.ReactionsOf(u.id);
    reactions.Push(net::EncodeAction(reaction));
  }
  Json orders;
  orders.Set("plans", std::move(plans));
  orders.Set("reactions", std::move(reactions));
  return orders;
}

GameSession::Result GameSession::ApplyOrders(Team team, const Json& orders) {
  std::vector<net::Action> actions;
  for (const Json& plan : orders["plans"].AsArray()) {
    net::Action action;
    std::string error;
    if (!net::ParseAction(plan, &action, &error)) return {false, "stored order: " + error};
    actions.push_back(std::move(action));
  }
  for (const Json& entry : orders["reactions"].AsArray()) {
    net::Action action;
    std::string error;
    if (!net::ParseAction(entry, &action, &error)) return {false, "stored reaction: " + error};
    actions.push_back(std::move(action));
  }
  net::Action commit;
  commit.kind = net::ActionKind::Commit;
  actions.push_back(std::move(commit));
  for (const net::Action& action : actions) {
    const Result result = Apply(team, action);
    if (!result.ok) return result;
  }
  return {};
}

std::array<Json, 3> GameSession::RunRound() {
  std::array<Json, 3> out;
  const Json empty{Json::Array{}};
  std::array<Json, 3> frames{empty, empty, empty};
  std::array<Json, 3> shots{empty, empty, empty};
  std::array<Json, 3> tracers{empty, empty, empty};
  std::array<Json, 3> explosions{empty, empty, empty};
  ready_ = {false, false};
  game_.CommitRound();

  const auto& units = game_.GetScene().units;
  std::vector<float> lastShoot(units.size(), -1.0f);
  float t = 0.0f;
  int step = 0;
  // Tracers / explosions already forwarded this round.
  size_t tracersSent = 0;
  size_t explosionsSent = 0;

  auto sampleFrame = [&]() {
    for (int ti = 0; ti < 3; ++ti) {
      const bool spectator = ti == kSpectatorSlot;
      const Team viewer = spectator ? Team::Blue : static_cast<Team>(ti);
      const TeamVisibility vis = game_.ComputeVisibility(viewer);
      Json list{Json::Array{}};
      Json spooked{Json::Array{}};
      for (const Unit& u : units) {
        if (!spectator && !Visible(game_, viewer, u, vis)) continue;
        // [id,x,y,z,yaw,alive,moving,coverKind,coverBlend,coverYaw,
        //  peekElapsed,peekYaw,peekLean,peekLegYaw,peekWallYaw,pitch,knockAxisX,knockAxisZ]: the cover
        //  pose ships
        // with each frame (issue #292) because a client never simulates a
        // round -- without it the crouch/lean would only appear once
        // planning reopens, not when the figure takes it. The peek beat
        // ships the same way (PR #371): a peek leans in place, so without
        // it a client would draw the peeker idle and its local sighting
        // memory would never see the exposure.
        // pitch is the attack position's up/down look (issue #370). knockAxis is the
        // knockdown axis (up x dir, length 1 + blast push), so a client throws a blast victim
        // away from the blast like the server does.
        Json row(Json::Array{Num(u.id), Num(u.position.x), Num(u.position.y), Num(u.position.z),
                                   Num(u.facingYaw), Num(u.alive ? 1 : 0),
                                   Num(game_.IsUnitMoving(u.id) ? 1 : 0), Num(u.coverKind),
                                   Num(std::round(u.coverBlend * 1000.0) / 1000.0),
                                   Num(std::round(u.coverYaw * 1000.0) / 1000.0),
                                   Num(std::round(u.peekElapsed * 1000.0) / 1000.0),
                                   Num(std::round(u.peekYaw * 1000.0) / 1000.0),
                                   Num(std::round(u.peekLean * 1000.0) / 1000.0),
                                   Num(std::round(u.peekLegYaw * 1000.0) / 1000.0),
                                   Num(std::round(u.peekWallYaw * 1000.0) / 1000.0),
                                   Num(std::round(u.facingPitch * 1000.0) / 1000.0),
                                   Num(std::round(u.knockdownAxis.x * 1000.0) / 1000.0),
                                   Num(std::round(u.knockdownAxis.z * 1000.0) / 1000.0)});
        if (u.traversal.Active()) {
          row.Push(Num(static_cast<int>(u.traversal.link.kind)));
          row.Push(Num(u.traversal.phase));
          if (!u.alive) {
            row.Push(Num(u.knockdownVelocity.x));
            row.Push(Num(u.knockdownVelocity.y));
            row.Push(Num(u.knockdownVelocity.z));
          }
        }
        list.Push(std::move(row));
        // Spooked indicator (reactions), [id,kinds,alpha], only while shown.
        if (u.spookedKinds != 0) {
          spooked.Push(Json(Json::Array{Num(u.id), Num(u.spookedKinds),
                                        Num(std::round(u.spookedAlpha * 100.0) / 100.0)}));
        }
      }
      Json frame;
      frame.Set("t", Num(std::round(t * 100.0) / 100.0));
      frame.Set("u", std::move(list));
      if (!spooked.AsArray().empty()) frame.Set("sp", std::move(spooked));
      // In-flight grenades, each [thrower,x,y,z] (issue #349). Fog: an enemy
      // grenade is sent to a team only while inside that team's FOV.
      size_t grenadeCount = 0;
      Json grenadeList{Json::Array{}};
      for (const auto& g : game_.Grenades()) {
        if (!spectator && g.team != viewer &&
            !game_.GrenadePointVisibleTo(viewer, g.position)) {
          continue;
        }
        grenadeList.Push(Json(Json::Array{Num(g.thrower), Num(g.position.x), Num(g.position.y),
                                          Num(g.position.z)}));
        ++grenadeCount;
      }
      if (grenadeCount > 0) frame.Set("g", std::move(grenadeList));
      frames[ti].Push(std::move(frame));
    }
  };

  sampleFrame();
  // Safety cap far above a round's kRoundDuration so a logic bug can't hang the server.
  const int maxSteps = static_cast<int>(constants::kRoundDuration / kSimStep) * 8;
  while (game_.Mode() == InputMode::Executing && step < maxSteps) {
    game_.Update(kSimStep);
    t += kSimStep;
    ++step;
    for (size_t i = 0; i < units.size(); ++i) {
      const float s = units[i].shootElapsed;
      const bool fired = s >= 0.0f && (lastShoot[i] < 0.0f || s < lastShoot[i]);
      lastShoot[i] = s;
      if (!fired) continue;
      for (int ti = 0; ti < 3; ++ti) {
        const Team viewer = static_cast<Team>(ti == kSpectatorSlot ? 0 : ti);
        if (ti != kSpectatorSlot &&
            !Visible(game_, viewer, units[i], game_.ComputeVisibility(viewer))) {
          continue;
        }
        Json shot;
        shot.Set("t", Num(std::round(t * 100.0) / 100.0));
        shot.Set("unit", Num(units[i].id));
        shot.Set("yaw", Num(units[i].shootAimYaw));
        shots[ti].Push(std::move(shot));
      }
    }
    {
      const auto& all = game_.Tracers();
      // The game clears its tracers when a turn starts, so all of them are this round's.
      for (; tracersSent < all.size(); ++tracersSent) {
        const Tracer& tr = all[tracersSent];
        for (int ti = 0; ti < 3; ++ti) {
          const Team viewer = static_cast<Team>(ti == kSpectatorSlot ? 0 : ti);
          if (ti != kSpectatorSlot && tr.team != viewer) {
            // Fog: an enemy's lines show only while some figure of theirs is in view.
            const TeamVisibility vis = game_.ComputeVisibility(viewer);
            bool seen = false;
            for (const Unit& u : units) seen = seen || (u.team == tr.team && vis.UnitVisible(u.id));
            if (!seen) continue;
          }
          Json j;
          j.Set("t", Num(std::round((t - tr.age) * 100.0) / 100.0));
          j.Set("team", net::TeamName(tr.team));
          j.Set("from", net::EncodeVec3(tr.from));
          j.Set("to", net::EncodeVec3(tr.to));
          // Figures it near-missed (the reactions trigger; debug sphere),
          // minus enemies this viewer can't see.
          Json nearMiss{Json::Array{}};
          const TeamVisibility vis = game_.ComputeVisibility(viewer);
          for (int id : tr.nearMissIds) {
            const Unit* u = game_.FindUnit(id);
            if (!u) continue;
            if (ti == kSpectatorSlot || u->team == viewer || vis.UnitVisible(id)) {
              nearMiss.Push(Num(id));
            }
          }
          if (!nearMiss.AsArray().empty()) j.Set("nm", std::move(nearMiss));
          tracers[ti].Push(std::move(j));
        }
      }
    }
    {
      // Explosions (issue #349) go to every slot unfiltered: a blast is
      // seen/heard map-wide; only the grenade's flight is fogged.
      const auto& all = game_.Explosions();
      for (; explosionsSent < all.size(); ++explosionsSent) {
        const Explosion& x = all[explosionsSent];
        for (int ti = 0; ti < 3; ++ti) {
          Json j;
          j.Set("t", Num(std::round(x.at * 100.0) / 100.0));
          j.Set("pos", net::EncodeVec3(x.position));
          j.Set("radius", Num(x.radius));
          j.Set("seed", Num(x.seed));
          j.Set("team", net::TeamName(x.team));
          explosions[ti].Push(std::move(j));
        }
      }
    }
    if (step % kFrameEvery == 0 || game_.Mode() != InputMode::Executing) sampleFrame();
  }

  for (int ti = 0; ti < 3; ++ti) {
    Json msg;
    msg.Set("t", "round");
    msg.Set("round", Num(game_.RoundNumber()));
    msg.Set("duration", Num(std::round(t * 100.0) / 100.0));
    msg.Set("frames", std::move(frames[ti]));
    msg.Set("shots", std::move(shots[ti]));
    msg.Set("tracers", std::move(tracers[ti]));
    msg.Set("explosions", std::move(explosions[ti]));
    msg.Set("world", WorldLog(worldSent_));
    msg.Set("state", ti == kSpectatorSlot ? StateBody(std::nullopt)
                                          : StateBody(static_cast<Team>(ti)));
    out[ti] = std::move(msg);
  }
  worldSent_ = game_.WorldLog().size();
  history_.push_back(out[kSpectatorSlot]);
  return out;
}

Json GameSession::WorldLog(size_t from) const {
  Json list{Json::Array{}};
  const auto& log = game_.WorldLog();
  for (size_t i = from; i < log.size(); ++i) list.Push(net::EncodeWorldChange(log[i]));
  return list;
}

Json GameSession::TakeWorldDelta() {
  Json list = WorldLog(worldSent_);
  worldSent_ = game_.WorldLog().size();
  return list;
}

Json GameSession::StateBody(std::optional<Team> viewer) const {
  const Team team = viewer.value_or(Team::Blue);
  const TeamVisibility vis = game_.ComputeVisibility(team);
  Json body;
  body.Set("round", Num(game_.RoundNumber()));
  body.Set("over", Json(game_.Mode() == InputMode::GameOver));
  if (game_.Mode() == InputMode::GameOver) {
    body.Set("winner", game_.Winner() ? net::TeamName(*game_.Winner()) : "none");
  }
  Json list{Json::Array{}};
  for (const Unit& u : game_.GetScene().units) {
    const bool own = u.team == team;
    if (viewer && !own && !vis.UnitVisible(u.id)) continue;  // Fog: hidden enemies aren't reported at all.
    Json j;
    j.Set("id", Num(u.id));
    j.Set("pos", net::EncodeVec3(u.position));
    j.Set("yaw", Num(u.facingYaw));
    j.Set("alive", Json(u.alive));
    // Multi-action turns (issue #399): an own figure frozen mid-action
    // carries the rest into this turn; the client needs it to price its
    // plans against the same budget (WriteActionList text, floats exact).
    if (own && u.alive && !u.carry.empty()) {
      std::ostringstream carry;
      carry.precision(9);
      tactics::WriteActionList(carry, u.carry);
      j.Set("carry", carry.str());
    }
    // Grenade supply is own-team (or spectator) info only: an enemy's
    // remaining grenades stay hidden even while the figure is visible.
    if (own || !viewer) j.Set("grenades", Num(u.grenades));
    if (u.traversal.Active()) {
      const auto& l = u.traversal.link;
      Json beat(Json::Array{Num(static_cast<int>(l.kind)), Num(u.traversal.phase)});
      if (own || !viewer) {
        beat.Push(net::EncodeVec3(l.from));
        beat.Push(net::EncodeVec3(l.to));
        beat.Push(Num(l.sill));
      }
      j.Set("traversal", std::move(beat));
      if (!u.alive) j.Set("fall", net::EncodeVec3(u.knockdownVelocity));
    }
    list.Push(std::move(j));
  }
  body.Set("units", std::move(list));
  if (viewer) body.Set("reactions", net::EncodeTeamReactions(game_, team));
  return body;
}

Json GameSession::DumpState() const {
  Json dump;
  dump.Set("t", "state_dump");
  dump.Set("round", Num(game_.RoundNumber()));
  dump.Set("world_changes", Num(static_cast<double>(game_.WorldLog().size())));
  dump.Set("world", WorldLog(0));  // Full log, so a test oracle can replay it.
  dump.Set("checksum", Json(std::to_string(game_.StateHash())));
  dump.Set("over", Json(game_.Mode() == InputMode::GameOver));
  dump.Set("winner", game_.Winner() ? Json(net::TeamName(*game_.Winner())) : Json());
  Json units{Json::Array{}};
  for (const Unit& u : game_.GetScene().units) {
    Json j;
    j.Set("id", Num(u.id));
    j.Set("team", net::TeamName(u.team));
    j.Set("pos", net::EncodeVec3(u.position));
    j.Set("yaw", Num(u.facingYaw));
    j.Set("alive", Json(u.alive));
    j.Set("grenades", Num(u.grenades));
    // Cover pose, so a test oracle sights a crouched figure at its crouched
    // height rather than standing.
    j.Set("cover_kind", Num(u.coverKind));
    j.Set("cover_tile_kind", Num(u.coverTileKind));
    j.Set("cover_yaw", Num(u.coverYaw));
    j.Set("cover_blend", Num(u.coverBlend));
    // Multi-action turns (issue #399): the planned chain (planPrefix then
    // plan), the frozen carry-over and the peek lean, so an oracle can check
    // budgets and frozen poses against ground truth.
    std::vector<tactics::PlannedAction> chain = u.planPrefix;
    if (u.plan.type != PlannedActionType::None) chain.push_back(u.plan);
    std::ostringstream chainText, carryText;
    chainText.precision(9);
    carryText.precision(9);
    tactics::WriteActionList(chainText, chain);
    tactics::WriteActionList(carryText, u.carry);
    j.Set("chain", chainText.str());
    j.Set("carry", carryText.str());
    j.Set("peek", Json(Json::Array{Num(u.peekElapsed), Num(u.peekYaw), Num(u.peekLean)}));
    // The plan as the clients are told it (leg ends), so a test can compare
    // a client's mirrored plan with the authoritative one (issue #470).
    j.Set("plan", net::EncodeAction(net::PlanToAction(u)));
    // Whether it fired this (or the last) round, from its tracers -- so a
    // test oracle can check scenario `fired` assertions (issue #492).
    j.Set("fired", Json(std::any_of(game_.Tracers().begin(), game_.Tracers().end(),
                                    [&](const Tracer& t) { return t.shooterId == u.id; })));
    // Reactions trigger/indicator of this round, for `near_missed` / `spooked`.
    j.Set("near_missed",
          Json(std::any_of(game_.Tracers().begin(), game_.Tracers().end(), [&](const Tracer& t) {
            return std::find(t.nearMissIds.begin(), t.nearMissIds.end(), u.id) !=
                   t.nearMissIds.end();
          })));
    j.Set("spooked", Num(game_.SpookedThisRound(u.id)));
    j.Set("fired_while_diving", Json(game_.FiredWhileDivingThisRound(u.id)));
    units.Push(std::move(j));
  }
  dump.Set("units", std::move(units));
  // Grenades in flight, unfogged [thrower,x,y,z] (issue #513: one still in
  // the air at the 5 s mark hangs there through planning).
  Json grenades{Json::Array{}};
  for (const auto& g : game_.Grenades()) {
    grenades.Push(Json(Json::Array{Num(g.thrower), Num(g.position.x), Num(g.position.y),
                                   Num(g.position.z)}));
  }
  dump.Set("grenades", std::move(grenades));
  const FlagState& flag = game_.Flag();
  if (flag.enabled) {
    Json f;
    f.Set("carrier", Num(flag.carrierId));
    f.Set("dropped", Json(flag.carrierId < 0 && flag.dropElapsed >= 0.0f));
    f.Set("pos", net::EncodeVec3(game_.FlagPosition()));
    dump.Set("flag", std::move(f));
  }
  for (Team team : {Team::Blue, Team::Red}) {
    const TeamVisibility vis = game_.ComputeVisibility(team);
    Json seen{Json::Array{}};
    for (const Unit& u : game_.GetScene().units) {
      if (vis.UnitVisible(u.id)) seen.Push(Num(u.id));
    }
    dump.Set(std::string("visible_") + net::TeamName(team), std::move(seen));
  }
  return dump;
}

Json GameSession::RevealMessage() const {
  Json rounds{Json::Array{}};
  for (const Json& round : history_) rounds.Push(round);
  Json msg;
  msg.Set("t", "reveal");
  msg.Set("rounds", std::move(rounds));
  msg.Set("world", WorldLog(0));  // Full log: includes blasts outside a round.
  return msg;
}

Json GameSession::StateMessage(Team team) const {
  Json msg = StateBody(team);
  msg.Set("t", "state");
  msg.Set("world", WorldLog(0));
  return msg;
}

Json GameSession::SpectatorStateMessage() const {
  Json msg = StateBody(std::nullopt);
  msg.Set("t", "state");
  msg.Set("world", WorldLog(0));
  return msg;
}

Json GameSession::SpectatorPlansMessage() const {
  Json msg;
  msg.Set("t", "plans");
  msg.Set("round", Num(game_.RoundNumber()));
  msg.Set("ready", Json(false));
  Json list{Json::Array{}};
  for (const Unit& u : game_.GetScene().units) {
    if (!u.alive) continue;
    list.Push(net::EncodeAction(net::PlanToAction(u)));
  }
  msg.Set("plans", std::move(list));
  return msg;
}

Json GameSession::PlansMessage(Team team) const {
  Json msg;
  msg.Set("t", "plans");
  msg.Set("round", Num(game_.RoundNumber()));
  msg.Set("ready", Json(Ready(team)));
  Json list{Json::Array{}};
  for (const Unit& u : game_.GetScene().units) {
    if (u.team != team || !u.alive) continue;
    list.Push(net::EncodeAction(net::PlanToAction(u)));
  }
  msg.Set("plans", std::move(list));
  msg.Set("reactions", net::EncodeTeamReactions(game_, team));
  return msg;
}

}  // namespace tactics::server
