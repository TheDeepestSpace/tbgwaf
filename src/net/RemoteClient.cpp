#include "net/RemoteClient.h"

#include <sstream>

#include "game/ActionChain.h"

#include <limits>

#include <algorithm>
#include <cmath>
#include <cstdio>

#include "game/MapGenerator.h"
#include "game/ReproLog.h"
#include "net/ActionApply.h"
#include "net/SceneSpec.h"
#include "net/SquadCodec.h"

namespace tactics::net {

using tactics::GameSnapshot;
using tactics::InputMode;
using tactics::Team;
using tactics::Unit;
namespace constants = tactics::constants;

namespace {

constexpr float kPi = 3.14159265358979f;

glm::vec3 HiddenPosition() { return glm::vec3(kHiddenCoord, 0.0f, kHiddenCoord); }
bool IsHidden(const glm::vec3& p) { return p.x >= kHiddenCoord * 0.5f; }

TraversalState TraversalPose(const Json& kind, const Json& phase) {
  TraversalState pose;
  const int k = static_cast<int>(kind.AsNumber());
  if (k > 0 && k <= static_cast<int>(TraversalKind::Drop)) {
    pose.link.kind = static_cast<TraversalKind>(k);
    pose.phase = std::clamp(static_cast<float>(phase.AsNumber()), 0.0f, 1.0f);
  }
  return pose;
}

float LerpAngle(float a, float b, float s) {
  const float d = std::remainder(b - a, 2.0f * kPi);
  return a + d * s;
}

std::string Signature(const Action& a) {
  Action copy = a;
  copy.seq = 0;
  return EncodeAction(copy).Dump();
}

}  // namespace

RemoteClient::RemoteClient(tactics::GameLogic* game, std::string room, std::string intent,
                           bool spectate)
    : game_(game), room_(std::move(room)), intent_(std::move(intent)), spectate_(spectate) {
  previousRecorder_ = game_->GetInputRecorder();
  game_->SetInputRecorder(&debug_);
}

RemoteClient::~RemoteClient() {
  if (game_->GetInputRecorder() == &debug_) game_->SetInputRecorder(previousRecorder_);
}

Json RemoteClient::DebugJson() const {
  static const char* kStatus[] = {"connecting", "waiting", "playing",
                                  "opponent_left", "disconnected", "rejected"};
  Json out = debug_.ToJson();
  Json status;
  status.Set("status", kStatus[static_cast<int>(status_)]);
  status.Set("text", StatusText());
  status.Set("room", room_);
  status.Set("game", gameId_);
  status.Set("spectator", Json(spectate_));
  if (team_ && !spectate_) status.Set("team", TeamName(*team_));
  status.Set("round", game_->RoundNumber());
  status.Set("synced", Json(synced_));
  status.Set("world_out_of_sync", Json(worldOutOfSync_));
  status.Set("world_count", static_cast<double>(game_->WorldLog().size()));
  status.Set("state_hash", tactics::HashToHex(game_->StateHash()));
  status.Set("self_ready", Json(selfReady_));
  status.Set("peer_ready", Json(peerReady_));
  status.Set("peer_away", Json(peerAway_));
  status.Set("playing_back", Json(playback_.has_value()));
  status.Set("last_error", lastError_);
  if (!botMode_.empty()) status.Set("bot_mode", botMode_);
  if (!botError_.empty()) status.Set("bot_error", botError_);
  out.Set("status", std::move(status));
  return out;
}

std::vector<std::string> RemoteClient::TakeOutgoing() {
  std::vector<std::string> out;
  out.swap(outgoing_);
  return out;
}

void RemoteClient::OnOpen() {
  Json join;
  join.Set("t", "join");
  if (!room_.empty()) join.Set("room", room_);
  if (!intent_.empty()) join.Set("intent", intent_);
  if (spectate_) join.Set("spectate", Json(true));
  if (!botMode_.empty()) {
    join.Set("mode", botMode_);
  }
  if (!mapKind_.empty()) join.Set("map", mapKind_);
  if (ctf_) join.Set("ctf", Json(true));
  if (mapSeed_) join.Set("seed", static_cast<double>(*mapSeed_));
  if (!token_.empty()) join.Set("token", token_);
  if (!resumeGame_.empty()) join.Set("game", resumeGame_);
  Queue(join);
  socketOpen_ = true;
  if (memWatch_) {
    memWatch_ = false;
    SetMemoryWatch(true);
  }
}

void RemoteClient::SetMemoryWatch(bool on) {
  if (on == memWatch_) return;
  memWatch_ = on;
  if (!socketOpen_) return;  // OnOpen() sends it after the join.
  Json m;
  m.Set("t", "mem_watch");
  m.Set("on", Json(on));
  Queue(m);
}

void RemoteClient::OnClose() {
  socketOpen_ = false;
  debug_.NoteLine("INFO", "socket closed");
  if (status_ != Status::OpponentLeft && status_ != Status::Rejected) status_ = Status::Disconnected;
  playback_.reset();
}

std::string RemoteClient::StatusText() const {
  switch (status_) {
    case Status::Connecting: return "Connecting to server...";
    case Status::Waiting:
      if (spectate_) return "Watching room " + room_ + " -- waiting for the players...";
      return room_.empty() ? "Waiting for an opponent to join..."
                           : "Room code " + room_ + " -- waiting for an opponent to join...";
    case Status::Rejected: return lastError_;
    case Status::OpponentLeft: return "Opponent left the match. Reload to play again.";
    case Status::Disconnected:
      return gameId_.empty() ? "Disconnected from server. Reload to reconnect."
                             : "Disconnected from server. Reload and open My games, then Resume.";
    case Status::Playing: break;
  }
  if (worldOutOfSync_) return "Map out of sync with the server: destruction is not shown.";
  if (playback_) return "Round in progress...";
  if (!lastError_.empty()) return lastError_;
  if (!botError_.empty() && !peerReady_) return "Jev problem: " + botError_;
  if (CommitLocked()) return peerReady_ ? "Both ready..." : "Committed; waiting for opponent...";
  if (peerAway_) return "Opponent disconnected; the match resumes when they return.";
  if (peerReady_) return "Opponent is ready.";
  return "";
}

void RemoteClient::OnMessage(const std::string& text) {
  debug_.NoteMessage(false, text);
  Json m;
  if (!Json::Parse(text, &m) || !m["t"].IsString()) {
    debug_.NoteLine("WARN", "unparsable frame from the server (" + std::to_string(text.size()) +
                                " bytes)");
    return;
  }
  const std::string& type = m["t"].AsString();
  if (type == "waiting") {
    status_ = Status::Waiting;
    if (m["room"].IsString()) room_ = m["room"].AsString();
  } else if (type == "start") {
    HandleStart(m);
  } else if (type == "plans") {
    HandlePlans(m);
  } else if (type == "state") {
    if (!playback_) ApplyState(m);
    if (status_ == Status::Playing) synced_ = true;
  } else if (type == "round") {
    HandleRound(m);
  } else if (type == "world") {
    ApplyWorldList(m["world"]);
  } else if (type == "reveal") {
    HandleReveal(m);
  } else if (type == "peer") {
    peerReady_ = m["ready"].AsBool();
  } else if (type == "bots") {
    // Human-v-Jev only: surface why Jev hasn't committed instead of a silent wait.
    botError_ = m["error"].IsString() ? m["error"].AsString() : "";
  } else if (type == "ack") {
    const int seq = static_cast<int>(m["seq"].AsNumber(0));
    // Only acks for seqs this client issued advance the in-flight window
    // (test rigs inject barrier actions with out-of-band seqs).
    if (seq > lastAckedSeq_ && seq <= lastSentSeq_) lastAckedSeq_ = seq;
    const bool ok = m["ok"].AsBool(true);
    lastError_ = ok ? "" : m["error"].AsString();
    if (!ok) debug_.NoteLine("WARN", "action " + std::to_string(seq) + " refused: " + lastError_);
    if (!ok && seq == commitSeq_) commitPending_ = false;  // Commit refused: unlock planning.
  } else if (type == "opponent_away") {
    peerAway_ = true;
  } else if (type == "opponent_back") {
    peerAway_ = false;
  } else if (type == "mem") {
    serverMemory_.push_back({static_cast<float>(m["uptime_s"].AsNumber(0)),
                             static_cast<float>(m["rss_kb"].AsNumber(0) / 1024.0)});
    while (serverMemory_.size() > kMaxMemorySamples) serverMemory_.pop_front();
  } else if (type == "opponent_left") {
    status_ = Status::OpponentLeft;
    playback_.reset();
  } else if (type == "error") {
    lastError_ = m["error"].AsString();
    debug_.NoteLine("ERROR", "server error: " + lastError_);
    // Errors carry no seq; don't let an unacked action wedge the plans window.
    lastAckedSeq_ = lastSentSeq_;
    if (status_ == Status::Connecting) status_ = Status::Rejected;  // The join was refused.
  }
}

void RemoteClient::HandleStart(const Json& m) {
  // A spectator is told "spectator"; it views from Blue's side but is no team.
  const auto team = spectate_ ? std::optional<Team>(Team::Blue) : ParseTeamName(m["team"].AsString());
  if (!team || !m["seed"].IsNumber()) return;
  team_ = team;
  gameId_ = m["game"].IsString() ? m["game"].AsString() : "";
  gameFinished_ = m["finished"].AsBool();
  peerAway_ = false;
  worldOutOfSync_ = false;
  // Rooms loaded through the server's test control tap carry an explicit
  // scene; ordinary matches are rebuilt from the shared deterministic seed.
  tactics::Scene scene;
  std::string sceneError;
  if (m.Has("scene") && tactics::net::SceneFromSpec(m["scene"], &scene, &sceneError)) {
    game_->Reset(scene);
  } else {
    const uint32_t seed = static_cast<uint32_t>(m["seed"].AsNumber());
    const std::string kind = m["map"].IsString() ? m["map"].AsString() : "";
    scene = tactics::GenerateMapByKind(seed, kind);
    // Render-only skyline past the edge (#397/#398); the server never needs it.
    scene.distantCity = tactics::BuildDistantCityByKind(seed, kind, scene.mapHalfExtent);
    tactics::ApplySpawnHints(&scene);  // Same corner spawns as the server (#226).
    scene.flag.enabled = m["ctf"].IsBool() && m["ctf"].AsBool();
    ApplySquadsFrom(m["squads"], &scene);  // Each team's chosen guns (default if absent).
    game_->Reset(scene);
  }
  {
    Json match;
    match.Set("game", gameId_);
    match.Set("room", room_);
    match.Set("team", spectate_ ? "spectator" : TeamName(*team));
    match.Set("seed", m["seed"]);
    if (m["map"].IsString()) match.Set("map", m["map"]);
    match.Set("ctf", Json(m["ctf"].IsBool() && m["ctf"].AsBool()));
    if (m.Has("scene")) match.Set("scene", m["scene"]);
    match.Set("server_protocol", m["protocol"]);
    match.Set("resumed", Json(m["resumed"].AsBool()));
    match.Set("finished", Json(gameFinished_));
    match.Set("map_fingerprint", MapFingerprint(game_->GetScene()));
    match.Set("started_ms", static_cast<double>(debug_.NowMs()));
    debug_.SetMatch(std::move(match));
  }
  synced_ = false;
  finishedStart_.reset();
  if (gameFinished_) finishedStart_ = game_->ExportState();
  playback_.reset();
  pendingPlans_.reset();
  syncedPlan_.clear();
  syncedPlaybook_.reset();
  selfReady_ = peerReady_ = false;
  commitPending_ = false;
  lastAckedSeq_ = lastSentSeq_;  // Anything still in flight is void now.
  lastError_.clear();
  status_ = Status::Playing;
  matchStarted_ = true;
  NormalizeEnemyPlans();
}

void RemoteClient::HandlePlans(const Json& m) {
  // A "plans" echo that arrives mid-playback, or while our own actions are
  // still in flight (queued/sent but not yet acked), describes a server state
  // older than the local mirror -- applying it would revert fresh local plans
  // and yank the player out of an in-progress edit. Hold the latest echo
  // instead: the server answers every action with a fresh one, so the echo
  // following the final ack supersedes it.
  if (playback_ || lastAckedSeq_ < lastSentSeq_) {
    pendingPlans_ = m;
    return;
  }
  pendingPlans_.reset();
  ApplyPlans(m);
}

void RemoteClient::ApplyPlans(const Json& m) {
  if (!team_) return;
  selfReady_ = m["ready"].AsBool();
  if (selfReady_) commitPending_ = false;  // The lock is carried by selfReady_ now.
  const auto selected = game_->SelectedUnitId();
  const bool editing = game_->Mode() == InputMode::ActionMenu ||
                       game_->Mode() == InputMode::AwaitingMoveDestination ||
                       game_->Mode() == InputMode::AwaitingShootTarget ||
                       game_->Mode() == InputMode::AwaitingThrowTarget;
  for (const Json& entry : m["plans"].AsArray()) {
    Action action;
    std::string error;
    if (!ParseAction(entry, &action, &error)) continue;
    Unit* unit = game_->FindUnit(action.unit);
    if (!unit || !unit->alive || (!spectate_ && unit->team != *team_)) continue;
    const std::string wanted = Signature(action);
    if (editing && selected && *selected == unit->id) {
      // The player is editing this unit right now: don't stomp the edit (or
      // the selection). Recording the server's plan lets SyncPlans() diff the
      // finished edit against it.
      syncedPlan_[unit->id] = wanted;
      continue;
    }
    if (Signature(PlanToAction(*unit)) != wanted) {
      // Re-applying another unit's plan replays it through the click flow,
      // which resets the shared selection/mode and would close the action
      // menu of the unit being edited (it re-fired on every plans message
      // for a plan that never round-trips identically, e.g. multi-turn
      // moves). Leave it unrecorded; it's applied once the edit is done.
      if (editing && selected) continue;
      ApplyPlanAction(*game_, unit->team, action, &error);
    }
    syncedPlan_[unit->id] = wanted;
  }
  SquadPlaybook playbook;
  if (DecodePlaybook(m["playbook"], &playbook)) {
    game_->SetPlaybook(*team_, playbook);
    syncedPlaybook_ = playbook;
  }
}

void RemoteClient::ApplyWorldList(const Json& list) {
  for (const Json& entry : list.AsArray()) {
    tactics::WorldChange change;
    const bool decoded = DecodeWorldChange(entry, &change);
    if (!decoded) {
      change.id = entry["id"].IsNumber() ? static_cast<int>(entry["id"].AsNumber()) : -1;
      change.kind = static_cast<tactics::WorldChangeKind>(static_cast<int>(entry["kind"].AsNumber(-1)));
    }
    AcceptChange(change, decoded, &entry);
  }
}

bool RemoteClient::AcceptChange(const tactics::WorldChange& change, bool decoded, const Json* raw) {
  // A state message repeats the whole log: only changes new to this mirror count.
  const bool fresh = change.id >= static_cast<int>(game_->WorldLog().size());
  if (decoded && game_->AcceptWorldChange(change)) {
    if (fresh) debug_.NoteWorld(change, true, "");
    return true;
  }
  const std::string reason = WorldRejectionReason(*game_, change, decoded);
  std::string data;
  if (raw && (*raw)["data"].IsString()) {
    data = (*raw)["data"].AsString();
  } else if (decoded) {
    data = EncodeWorldChange(change)["data"].AsString();
  }
  debug_.NoteWorld(change, false, reason, data);
  NoteWorldRejected(change.id, reason);
  return false;
}

// A change this mirror cannot apply means its map is not the server's (the
// log is gapless, so every later change is refused too). Say so instead of
// quietly showing a world that stopped changing.
void RemoteClient::NoteWorldRejected(int id, const std::string& reason) {
  if (!worldOutOfSync_) {
    const std::string line = "world change " + std::to_string(id) +
                             " does not apply to this client's map (" + reason +
                             "); later world changes are not shown";
    ClientLogLine("WARN", line);
    debug_.NoteLine("WARN", line);
  }
  worldOutOfSync_ = true;
}

void RemoteClient::ApplyWorldUpTo(Playback* pb, float clock) {
  while (pb->worldApplied < pb->world.size() && pb->world[pb->worldApplied].at <= clock) {
    AcceptChange(pb->world[pb->worldApplied], true, nullptr);
    ++pb->worldApplied;
  }
}

void RemoteClient::ApplyState(const Json& state, bool roundEnded) {
  if (state.Has("world")) ApplyWorldList(state["world"]);  // Full log: join/reconnect/spectate.
  GameSnapshot snap = game_->ExportState();
  for (auto& u : snap.units) {
    const Unit* unit = game_->FindUnit(u.id);
    const bool own = spectate_ || (team_ && unit->team == *team_);
    const Json* entry = nullptr;
    for (const Json& e : state["units"].AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) == u.id) entry = &e;
    }
    u.moving = false;
    u.traversal = {};
    if (!entry) {
      u.walkBlend = 0.0f;
      u.climbBlend = 0.0f;
      u.shootElapsed = -1.0f;
      if (!own) {
        u.position = HiddenPosition();
        u.alive = true;
      }
      continue;
    }
    glm::vec3 pos;
    if (DecodeVec3((*entry)["pos"], &pos)) u.position = pos;
    // Frozen mid-action remainder (issue #399); absent = nothing carried.
    u.carry.clear();
    if ((*entry)["carry"].IsString()) {
      std::istringstream carry((*entry)["carry"].AsString());
      std::vector<tactics::PlannedAction> list;
      if (tactics::ReadActionList(carry, &list)) u.carry = std::move(list);
    }
    const auto& beat = (*entry)["traversal"].AsArray();
    if (beat.size() >= 2) {
      u.traversal = TraversalPose(beat[0], beat[1]);
      if (own && beat.size() == 5) {
        DecodeVec3(beat[2], &u.traversal.link.from);
        DecodeVec3(beat[3], &u.traversal.link.to);
        u.traversal.link.sill = static_cast<float>(beat[4].AsNumber());
      } else {
        // A visible opponent supplies only the pose, never its destination.
        u.traversal.link.from = u.traversal.link.to = u.position;
        u.traversal.link.sill = u.position.y;
      }
    }
    u.knockdownVelocity = glm::vec3(0.0f);
    if (entry->Has("fall")) DecodeVec3((*entry)["fall"], &u.knockdownVelocity);
    u.facingYaw = static_cast<float>((*entry)["yaw"].AsNumber(u.facingYaw));
    // Own units only (the server keeps enemy supply fogged): a committed
    // throw's spent grenade shows up here after the round.
    u.grenades = static_cast<int>((*entry)["grenades"].AsNumber(u.grenades));
    const bool alive = (*entry)["alive"].AsBool(true);
    if (alive) {
      u.walkBlend = 0.0f;
      u.climbBlend = 0.0f;
      u.shootElapsed = -1.0f;
      u.knockdownElapsed = -1.0f;
    } else if (u.alive) {
      // First seen already down (it fell while hidden): render it settled on
      // the ground, not mid-fall.
      u.knockdownElapsed = constants::kKnockdownMaxSeconds;
      u.knockdownDrop = std::max(
          0.0f, u.position.y - (u.traversal.Active()
                                    ? tactics::SupportBelow(game_->GetScene(), u.position)
                                    : game_->GetScene().ground.HeightAt(u.position.x, u.position.z)));
      u.rideTravel = -1.0f;
    }
    // A corpse keeps its frozen animation fields: the ragdoll replays from
    // the pose the figure died in, so stomping them re-seeds its trajectory.
    u.alive = alive;
  }
  snap.roundNumber = static_cast<int>(state["round"].AsNumber(snap.roundNumber));
  if (state["over"].AsBool()) {
    snap.mode = InputMode::GameOver;
    const auto winner = ParseTeamName(state["winner"].AsString());
    snap.winner = winner ? static_cast<int>(*winner) : -1;
  } else {
    snap.mode = InputMode::AwaitingSelection;
    snap.winner = -1;
  }
  // The round consumed the plans it ran. The mirror never simulates it, so
  // without this it would keep every chain's already-walked leg, anchored at
  // the pre-round position (issue #470): the server's post-round plans were
  // then re-planned one figure at a time against the teammates' stale legs,
  // and a refused one rolled back to the stale chain, which SyncPlans()
  // shipped to the server as a fresh plan.
  if (roundEnded) game_->AdvancePlansPastRound(&snap);
  game_->ImportState(snap);
  NormalizeEnemyPlans();
  if (roundEnded) debug_.NoteRound(game_->RoundNumber(), game_->StateHash(), game_->WorldLog().size());
  if (roundEnded && team_ && !spectate_) {
    // That is what the server holds now too (its "plans" echo follows and
    // corrects any difference); there is nothing to send for it.
    for (const Unit& u : game_->GetScene().units) {
      if (u.team == *team_) syncedPlan_[u.id] = Signature(PlanToAction(u));
    }
  }
}

RemoteClient::Playback RemoteClient::ParseRound(const Json& m) const {
  Playback pb;
  pb.duration = static_cast<float>(m["duration"].AsNumber());
  pb.finalState = m["state"];
  for (const Json& f : m["frames"].AsArray()) {
    Frame frame;
    frame.t = static_cast<float>(f["t"].AsNumber());
    for (const Json& row : f["u"].AsArray()) {
      const auto& a = row.AsArray();
      if (a.size() < 7) continue;
      Sample s;
      s.id = static_cast<int>(a[0].AsNumber());
      s.pos = glm::vec3(a[1].AsNumber(), a[2].AsNumber(), a[3].AsNumber());
      s.yaw = static_cast<float>(a[4].AsNumber());
      s.alive = a[5].AsNumber() != 0;
      s.moving = a[6].AsNumber() != 0;
      if (a.size() >= 10) {
        const int kind = static_cast<int>(a[7].AsNumber());
        s.coverKind = kind >= 0 && kind <= 3 ? static_cast<uint8_t>(kind) : 0;
        s.coverBlend = glm::clamp(static_cast<float>(a[8].AsNumber()), 0.0f, 1.0f);
        s.coverYaw = static_cast<float>(a[9].AsNumber());
      }
      if (a.size() >= 14) {
        s.peekElapsed = static_cast<float>(a[10].AsNumber());
        s.peekYaw = static_cast<float>(a[11].AsNumber());
        s.peekLean = glm::clamp(static_cast<float>(a[12].AsNumber()), 0.0f, 4.0f);
        s.peekLegYaw = static_cast<float>(a[13].AsNumber());
      }
      if (a.size() >= 15) {
        s.peekWallYaw = static_cast<float>(a[14].AsNumber());
      }
      if (a.size() >= 16) s.facingPitch = static_cast<float>(a[15].AsNumber());
      if (a.size() >= 18) {
        s.knockdownAxis = glm::vec3(a[16].AsNumber(), 0.0, a[17].AsNumber());
        if (glm::length(s.knockdownAxis) > 4.0f) s.knockdownAxis = glm::vec3(0.0f);
      }
      if (a.size() >= 20) s.traversal = TraversalPose(a[18], a[19]);
      if (a.size() >= 23) s.momentum = glm::vec3(a[20].AsNumber(), a[21].AsNumber(), a[22].AsNumber());
      frame.units.push_back(s);
    }
    for (const Json& row : f["g"].AsArray()) {
      const auto& a = row.AsArray();
      if (a.size() != 4) continue;
      GameSnapshot::Grenade g;
      g.thrower = static_cast<int>(a[0].AsNumber());
      g.position = glm::vec3(a[1].AsNumber(), a[2].AsNumber(), a[3].AsNumber());
      if (const Unit* thrower = game_->FindUnit(g.thrower)) g.team = thrower->team;
      frame.grenades.push_back(g);
    }
    pb.frames.push_back(std::move(frame));
  }
  for (const Json& w : m["world"].AsArray()) {
    tactics::WorldChange change;
    if (DecodeWorldChange(w, &change)) pb.world.push_back(std::move(change));
  }
  for (const Json& s : m["shots"].AsArray()) {
    pb.shots.push_back(Shot{static_cast<float>(s["t"].AsNumber()),
                            static_cast<int>(s["unit"].AsNumber(-1)),
                            static_cast<float>(s["yaw"].AsNumber())});
  }
  for (const Json& tj : m["tracers"].AsArray()) {
    TracerEvent ev;
    ev.t = static_cast<float>(tj["t"].AsNumber());
    const auto team = ParseTeamName(tj["team"].AsString());
    if (!team || !DecodeVec3(tj["from"], &ev.from) || !DecodeVec3(tj["to"], &ev.to)) continue;
    ev.team = *team;
    pb.tracers.push_back(ev);
  }
  for (const Json& xj : m["explosions"].AsArray()) {
    tactics::Explosion x;
    x.at = static_cast<float>(xj["t"].AsNumber());
    if (!DecodeVec3(xj["pos"], &x.position)) continue;
    x.radius = static_cast<float>(xj["radius"].AsNumber(x.radius));
    x.seed = static_cast<uint32_t>(xj["seed"].AsNumber());
    if (const auto team = ParseTeamName(xj["team"].AsString())) x.team = *team;
    pb.explosions.push_back(x);
  }
  // A grenade already away from its thrower's hand in the very first frame
  // left in an earlier round (issue #513); a fresh t = 0 throw starts there.
  if (!pb.frames.empty()) {
    const Frame& first = pb.frames.front();
    for (const GameSnapshot::Grenade& g : first.grenades) {
      bool fresh = false;
      for (const Sample& u : first.units) {
        if (u.id != g.thrower) continue;
        const glm::vec3 hand = u.pos + glm::vec3(0.0f, constants::kThrowReleaseHeight, 0.0f);
        fresh = glm::distance(hand, g.position) < 0.5f;
      }
      if (!fresh) pb.carriedThrowers.push_back(g.thrower);
    }
  }
  return pb;
}

void RemoteClient::HandleRound(const Json& m) {
  Playback pb = ParseRound(m);
  selfReady_ = peerReady_ = false;
  commitPending_ = false;  // The round ran; planning reopens afterwards.
  if (pb.frames.empty()) {
    ApplyWorldUpTo(&pb, std::numeric_limits<float>::infinity());
    ApplyState(pb.finalState, /*roundEnded=*/true);
    return;
  }
  playback_ = std::move(pb);
  ApplyWorldUpTo(&*playback_, 0.0f);  // Changes made between rounds.
  GameSnapshot snap = game_->ExportState();
  snap.mode = InputMode::Executing;
  snap.executionElapsed = 0.0f;
  game_->ImportState(snap);
}

void RemoteClient::AdvancePlayback(float dt) {
  Playback& pb = *playback_;
  pb.clock += dt;
  ApplyWorldUpTo(&pb, pb.clock);
  if (pb.clock >= pb.frames.back().t) {
    ApplyWorldUpTo(&pb, std::numeric_limits<float>::infinity());
    // Grenades still in flight at the 5 s mark hang there through planning
    // and fly on next round (issue #513): hold them at the last frame.
    {
      GameSnapshot held = game_->ExportState();
      held.grenades = pb.frames.back().grenades;
      game_->ImportState(held);
    }
    const Json finalState = pb.finalState;
    playback_.reset();
    ApplyState(finalState, /*roundEnded=*/true);
    if (pendingPlans_) {
      const Json plans = *pendingPlans_;
      pendingPlans_.reset();
      ApplyPlans(plans);
    }
    return;
  }
  GameSnapshot snap = game_->ExportState();
  PosePlayback(&snap, pb, dt);
  game_->ImportState(snap);
  NormalizeEnemyPlans();
}

void RemoteClient::PosePlayback(GameSnapshot* snapOut, const Playback& pb, float dt) {
  GameSnapshot& snap = *snapOut;
  size_t i = 0;
  while (i + 2 < pb.frames.size() && pb.frames[i + 1].t <= pb.clock) ++i;
  const Frame& a = pb.frames[i];
  const Frame& b = pb.frames[std::min(i + 1, pb.frames.size() - 1)];
  const float span = b.t - a.t;
  const float s = span > 1e-4f ? std::clamp((pb.clock - a.t) / span, 0.0f, 1.0f) : 1.0f;

  snap.mode = InputMode::Executing;
  // The round clock: the renderer times in-round effects (debris flights)
  // against it, exactly as on the simulating side.
  snap.executionElapsed = pb.clock;
  for (auto& u : snap.units) {
    const Sample* sa = nullptr;
    const Sample* sb = nullptr;
    for (const Sample& x : a.units) if (x.id == u.id) sa = &x;
    for (const Sample& x : b.units) if (x.id == u.id) sb = &x;
    const glm::vec3 before = u.position;
    if (!sa) {  // Not visible to us at this instant.
      u.position = HiddenPosition();
      u.moving = false;
      u.walkBlend = 0.0f;
      u.climbBlend = 0.0f;
      u.shootElapsed = -1.0f;
      u.coverKind = 0;
      u.coverTileKind = 0;
      u.coverBlend = 0.0f;
      u.facingPitch = 0.0f;
      u.peekElapsed = -1.0f;
      u.peekLean = 0.0f;
      continue;
    }
    glm::vec3 pos = sa->pos;
    float yaw = sa->yaw;
    if (sb) {
      pos = glm::mix(sa->pos, sb->pos, s);
      yaw = LerpAngle(sa->yaw, sb->yaw, s);
    }
    u.position = pos;
    u.facingYaw = yaw;
    u.moving = sa->moving;
    u.traversal = sa->traversal;
    if (u.traversal.Active() && sb && sb->traversal.link.kind == u.traversal.link.kind) {
      u.traversal.phase = glm::mix(sa->traversal.phase, sb->traversal.phase, s);
    }
    // Cover pose straight from the server's frames (issue #292): the blend
    // interpolates between samples like the position, so the crouch eases
    // in exactly when the simulated figure's did, mid-round.
    u.coverKind = sa->coverKind;
    u.coverTileKind = sa->coverKind;
    u.coverYaw = sa->coverYaw;
    u.coverBlend = sb ? glm::mix(sa->coverBlend, sb->coverBlend, s) : sa->coverBlend;
    u.facingPitch = sb ? glm::mix(sa->facingPitch, sb->facingPitch, s) : sa->facingPitch;
    if (u.alive && !sa->alive && IsHidden(before)) {
      // Died while out of our view and only now re-entered it: nobody saw the
      // fall, so show the settled pose instead of replaying the ragdoll.
      u.alive = false;
      u.knockdownElapsed = constants::kKnockdownMaxSeconds;
      u.knockdownAxis = glm::length(sa->knockdownAxis) > 1e-3f
                            ? sa->knockdownAxis
                            : glm::vec3(std::sin(yaw), 0.0f, -std::cos(yaw));
      u.knockdownVelocity = sa->momentum;
      u.knockdownDrop = std::max(
          0.0f, pos.y - (u.traversal.Active()
                             ? tactics::SupportBelow(game_->GetScene(), pos)
                             : game_->GetScene().ground.HeightAt(pos.x, pos.z)));
      u.rideTravel = -1.0f;
      continue;
    }
    // Peek beat straight from the server's frames (PR #371): the lean is
    // the exposure, so mirroring it here is what lets this client's own
    // sighting memory and drawn pose match the simulating side. The clock
    // interpolates between samples while both are mid-beat.
    u.peekElapsed = sb && sa->peekElapsed >= 0.0f && sb->peekElapsed >= 0.0f
                        ? glm::mix(sa->peekElapsed, sb->peekElapsed, s)
                        : sa->peekElapsed;
    u.peekYaw = sa->peekYaw;
    u.peekLean = sa->peekLean;
    u.peekLegYaw = sa->peekLegYaw;
    u.peekWallYaw = sa->peekWallYaw;
    if (u.alive && !sa->alive) {  // Fell this segment: start the knockdown beat.
      u.alive = false;
      u.knockdownElapsed = 0.0f;
      u.knockdownAxis = glm::length(sa->knockdownAxis) > 1e-3f
                            ? sa->knockdownAxis
                            : glm::vec3(std::sin(yaw), 0.0f, -std::cos(yaw));
      // Killed above the ground (a zipline rider): the ragdoll falls the
      // whole way down, as GameLogic::KnockDown computes server-side.
      u.knockdownVelocity = sa->momentum;
      u.knockdownDrop = std::max(
          0.0f, pos.y - (u.traversal.Active()
                             ? tactics::SupportBelow(game_->GetScene(), pos)
                             : game_->GetScene().ground.HeightAt(pos.x, pos.z)));
      u.rideTravel = -1.0f;
    }
    if (!u.alive) {
      // Same clock as GameLogic::Update: the whole ragdoll window, not just
      // the rigid tip-over (a long fall froze mid-air at kKnockdownDuration).
      // The other animation clocks freeze: the ragdoll replays from the pose
      // the figure was hit in, so mutating them re-seeds its trajectory.
      if (u.knockdownElapsed >= 0.0f) {
        u.knockdownElapsed =
            std::min(u.knockdownElapsed + dt, constants::kKnockdownMaxSeconds);
      }
      continue;
    }
    // Presentation derived locally: stride follows distance travelled.
    if (!IsHidden(before)) {
      const float moved = glm::length(glm::vec2(pos.x - before.x, pos.z - before.z));
      u.walkPhase += moved / constants::kWalkStrideLength * 2.0f * kPi;
    }
    const float target = (u.alive && sa->moving && !u.traversal.Active()) ? 1.0f : 0.0f;
    u.walkBlend += (target - u.walkBlend) * (1.0f - std::exp(-constants::kWalkBlendRate * dt));
    // Climb gait (issue #160), derived locally like the stride: the figure is
    // climbing while it moves on a stair-flight surface.
    const float climbTarget =
        target > 0.0f && OnStairSurface(game_->GetScene(), u.position) ? 1.0f : 0.0f;
    u.climbBlend += (climbTarget - u.climbBlend) * (1.0f - std::exp(-constants::kWalkBlendRate * dt));
    u.idleElapsed = std::fmod(u.idleElapsed + dt, constants::kIdleAnimDuration);
    u.shootElapsed = -1.0f;
    // Throw beat: a visible grenade of ours early in the round means a throw.
    u.throwElapsed = -1.0f;
    if (pb.clock < constants::kThrowAnimDuration) {
      const bool carried = std::find(pb.carriedThrowers.begin(), pb.carriedThrowers.end(),
                                     u.id) != pb.carriedThrowers.end();
      for (const GameSnapshot::Grenade& g : a.grenades) {
        if (g.thrower == u.id && !carried) u.throwElapsed = pb.clock;
      }
    }
    for (const Shot& shot : pb.shots) {
      const float age = pb.clock - shot.t;
      if (shot.unit == u.id && age >= 0.0f && age < constants::kShootAnimDuration) {
        u.shootElapsed = age;
        u.shootAimYaw = shot.yaw;
      }
    }
  }
  // Bullet lines, as the single-process game draws them: every tracer fired
  // so far this turn (last turn's are gone), aged by how long ago it left the barrel.
  snap.tracers.clear();
  for (const TracerEvent& ev : pb.tracers) {
    if (ev.t > pb.clock) continue;
    snap.tracers.push_back(Tracer{ev.team, ev.from, ev.to, ev.t, pb.clock - ev.t});
  }
  // Grenades fly along the server's fog-filtered samples (issue #349),
  // interpolated between frames when both show the same grenade.
  snap.grenades.clear();
  for (const GameSnapshot::Grenade& ga : a.grenades) {
    GameSnapshot::Grenade g = ga;
    for (const GameSnapshot::Grenade& gb : b.grenades) {
      if (gb.thrower == ga.thrower) g.position = glm::mix(ga.position, gb.position, s);
    }
    snap.grenades.push_back(g);
  }
  // Explosions pop as the clock passes them, aged like live blasts.
  snap.explosions.clear();
  for (const tactics::Explosion& ev : pb.explosions) {
    if (ev.at > pb.clock) continue;
    tactics::Explosion x = ev;
    x.age = pb.clock - ev.at;
    snap.explosions.push_back(x);
  }
}

void RemoteClient::HandleReveal(const Json& m) {
  if (!m["rounds"].IsArray()) return;
  reveal_ = m;
}

std::optional<RemoteClient::RevealedHistory> RemoteClient::TakeRevealedHistory(
    const GameSnapshot& start) {
  if (!reveal_) return std::nullopt;
  const Json reveal = *reveal_;
  reveal_.reset();
  RevealedHistory history;
  // A finished match opened from "My games" was never watched here: the
  // timeline's first frame is the final state (dead figures and all), which
  // would show every casualty already down on the Start tick.
  GameSnapshot snap = finishedStart_ ? *finishedStart_ : start;
  // `start` is this player's fogged view, so enemies are still hidden in it.
  // Place them where the first unfogged round frame has them, otherwise the
  // Start tick shows no opponents until playback moves off it.
  for (const Json& round : reveal["rounds"].AsArray()) {
    const Playback first = ParseRound(round);
    if (first.frames.empty()) continue;
    for (auto& u : snap.units) {
      if (!IsHidden(u.position)) continue;
      for (const Sample& x : first.frames.front().units) {
        if (x.id != u.id) continue;
        u.position = x.pos;
        u.facingYaw = x.yaw;
        u.alive = x.alive;
        u.moving = false;
      }
    }
    break;
  }
  history.frames.push_back({0.0f, snap});
  history.ticks.push_back({"Start", 0});
  // The whole match's world-change log (building collapses, holes, debris),
  // so the replay re-creates them: each frame carries the changes that had
  // gone off by then. Includes blasts outside a round, which no round message
  // carries.
  std::vector<tactics::WorldChange> worldLog;
  for (const Json& w : reveal["world"].AsArray()) {
    tactics::WorldChange change;
    if (DecodeWorldChange(w, &change)) worldLog.push_back(std::move(change));
  }
  const bool haveWorld = reveal.Has("world");
  float time = 0.0f;
  constexpr float kStep = TurnTimeline::kCaptureInterval;
  for (const Json& round : reveal["rounds"].AsArray()) {
    Playback pb = ParseRound(round);
    if (pb.frames.empty()) continue;
    const float end = pb.frames.back().t;
    snap.tracers.clear();
    const int roundNumber = snap.roundNumber;
    // Appends the log entries that have gone off by `clock` into this round.
    const auto syncWorld = [&](float clock) {
      if (!haveWorld) return;
      while (snap.world.size() < worldLog.size()) {
        const tactics::WorldChange& next = worldLog[snap.world.size()];
        if (next.round > roundNumber || (next.round == roundNumber && next.at > clock)) break;
        snap.world.push_back(next);
      }
    };
    for (pb.clock = kStep; pb.clock < end; pb.clock += kStep) {
      PosePlayback(&snap, pb, kStep);
      snap.roundNumber = roundNumber;  // Debris flights age against it.
      syncWorld(pb.clock);
      history.frames.push_back({time + pb.clock, snap});
    }
    // Round end: the unfogged rule state, as the live game lands on it.
    pb.clock = end;
    PosePlayback(&snap, pb, kStep);
    snap.roundNumber = roundNumber;
    syncWorld(std::numeric_limits<float>::infinity());
    time += end;
    const Json& state = pb.finalState;
    for (auto& u : snap.units) {
      for (const Json& e : state["units"].AsArray()) {
        if (static_cast<int>(e["id"].AsNumber(-1)) != u.id) continue;
        glm::vec3 pos;
        if (DecodeVec3(e["pos"], &pos)) u.position = pos;
        u.facingYaw = static_cast<float>(e["yaw"].AsNumber(u.facingYaw));
        u.alive = e["alive"].AsBool(true);
        u.moving = false;
      }
    }
    snap.roundNumber = static_cast<int>(state["round"].AsNumber(snap.roundNumber));
    snap.executionElapsed = 0.0f;
    if (state["over"].AsBool()) {
      snap.mode = InputMode::GameOver;
      const auto winner = ParseTeamName(state["winner"].AsString());
      snap.winner = winner ? static_cast<int>(*winner) : -1;
    } else {
      snap.mode = InputMode::AwaitingSelection;
      snap.roundNumber = std::max(snap.roundNumber, 1);
    }
    history.frames.push_back({time, snap});
    const int finished = state["over"].AsBool() ? snap.roundNumber : snap.roundNumber - 1;
    history.ticks.push_back({"T" + std::to_string(finished), history.frames.size() - 1});
  }
  if (history.ticks.size() < 2) return std::nullopt;
  return history;
}

void RemoteClient::NormalizeEnemyPlans() {
  if (!team_ || spectate_) return;
  // Enemy plans are secret; the local mirror only needs them "non-empty" so
  // CanCommitRound() (which drives the HUD's Commit button) reflects whether
  // *our* figures are all planned.
  for (const Unit& u : game_->GetScene().units) {
    if (u.team == *team_ || !tactics::NeedsPlan(u)) continue;
    game_->FindUnit(u.id)->plan.type = PlannedActionType::Pass;
  }
}

void RemoteClient::SendPlaceBomb(const glm::vec3& pos, float radius, float impulse) {
  Json m(Json::Object{{"t", Json("place_bomb")},
                      {"pos", Json(Json::Array{Json(double(pos.x)), Json(double(pos.y)), Json(double(pos.z))})},
                      {"radius", Json(double(radius))},
                      {"impulse", Json(double(impulse))}});
  Queue(m);
}

void RemoteClient::SendGrenadeBlast(float radius, float impulse) {
  Queue(Json(Json::Object{{"t", Json("grenade_blast")},
                          {"radius", Json(double(radius))},
                          {"impulse", Json(double(impulse))}}));
}

void RemoteClient::SendDebugGrenade(const glm::vec3& pos, const glm::vec3& dir) {
  auto vec = [](const glm::vec3& v) {
    return Json(Json::Array{Json(double(v.x)), Json(double(v.y)), Json(double(v.z))});
  };
  Queue(Json(Json::Object{{"t", Json("debug_grenade")}, {"pos", vec(pos)}, {"dir", vec(dir)}}));
}

void RemoteClient::SendDetonateBomb(float at) {
  Json m(Json::Object{{"t", Json("detonate_bomb")}});
  if (at >= 0.0f) m.Set("at", Json(double(at)));
  Queue(m);
}

int RemoteClient::QueueAction(Action action) {
  action.seq = nextSeq_++;
  lastSentSeq_ = action.seq;
  // Exact numbers: the server re-plans these waypoints, and a click at the
  // edge of the move range must price the same there as it did here.
  outgoing_.push_back(EncodeAction(action).Dump(/*exact=*/true));
  return action.seq;
}

void RemoteClient::SyncPlans() {
  if (!team_ || spectate_) return;
  const auto selected = game_->SelectedUnitId();
  const bool midPlan = game_->Mode() == InputMode::AwaitingMoveDestination ||
                       game_->Mode() == InputMode::AwaitingShootTarget ||
                       game_->Mode() == InputMode::AwaitingThrowTarget;
  for (const Unit& u : game_->GetScene().units) {
    if (u.team != *team_ || !u.alive) continue;
    if (midPlan && selected && *selected == u.id) continue;  // Still being planned.
    const Action action = PlanToAction(u);
    const std::string sig = Signature(action);
    auto it = syncedPlan_.find(u.id);
    Action none;
    none.kind = ActionKind::Cancel;
    none.unit = u.id;
    const std::string known = it == syncedPlan_.end() ? Signature(none) : it->second;
    if (sig != known) {
      QueueAction(action);
      syncedPlan_[u.id] = sig;
    }
  }
  const SquadPlaybook& playbook = game_->Playbook(*team_);
  if (playbook != syncedPlaybook_.value_or(SquadPlaybook{})) {
    Action reaction;
    reaction.kind = ActionKind::Reaction;
    reaction.playbook = playbook;
    QueueAction(reaction);
    syncedPlaybook_ = playbook;
  }
}

void RemoteClient::Update(float dt) {
  if (status_ != Status::Playing) return;
  if (playback_) {
    AdvancePlayback(dt);
  } else if (game_->Mode() != InputMode::GameOver && game_->Mode() != InputMode::Executing &&
             !CommitLocked()) {
    // Once committed, the plans are locked in on the server; local mirror
    // noise must not be shipped (a plan edit would be refused anyway).
    SyncPlans();
  }
}

void RemoteClient::RequestCommit() {
  if (spectate_ || status_ != Status::Playing || playback_ || CommitLocked()) return;
  SyncPlans();  // The server must hold our latest plans before it counts the commit.
  Action commit;
  commit.kind = ActionKind::Commit;
  commitSeq_ = QueueAction(commit);
  commitPending_ = true;  // Lock planning (and grey the button) immediately.
}

void RemoteClient::RequestNewMatch() {
  if (spectate_ || status_ != Status::Playing || game_->Mode() != InputMode::GameOver) return;
  Action a;
  a.kind = ActionKind::NewMatch;
  QueueAction(a);
}

Json DebugClientHalf(const RemoteClient* remote, Json context) {
  Json half = remote ? remote->DebugJson() : Json();
  if (!remote && context["row"].IsObject()) {
    const Json& row = context["row"];
    Json match;
    match.Set("game", row["id"]);
    match.Set("room", row["room"]);
    match.Set("team", row["team"]);
    match.Set("seed", row["seed"]);
    match.Set("map", row["map"]);
    match.Set("ctf", Json(row["ctf"].AsBool()));
    match.Set("from", "my games row (no match open)");
    half.Set("match", std::move(match));
  }
  half.Set("context", std::move(context));
  return ClientContext(std::move(half));
}

DebugBundleStart StartDebugBundle(const DebugBundlePress& press, int64_t nowMs) {
  Json context;
  context.Set("screen", press.screen);
  context.Set("in_match", Json(press.inMatch));
  context.Set("online_menu", Json(press.onlineMenu));
  context.Set("round", press.round);
  std::string gameId;
  const RemoteClient* match = press.row ? nullptr : press.match;
  if (const GamesClient::Entry* e = press.row) {
    gameId = e->id;
    context.Set("row", Json(Json::Object{{"id", Json(e->id)},
                                         {"room", Json(e->room)},
                                         {"team", Json(e->team)},
                                         {"seed", Json(static_cast<double>(e->seed))},
                                         {"map", Json(e->map)},
                                         {"ctf", Json(e->ctf)},
                                         {"finished", Json(e->finished)},
                                         {"round", Json(e->round)}}));
  } else if (match) {
    gameId = match->game_id();
  }
  if (!press.gameIdOverride.empty()) gameId = press.gameIdOverride;
  DebugBundleStart out;
  out.request = std::make_unique<DebugBundleRequest>(DebugClientHalf(match, std::move(context)),
                                                     gameId, nowMs);
  using Status = RemoteClient::Status;
  const bool matchLive = match && press.matchSocket &&
                         (match->status() == Status::Playing ||
                          match->status() == Status::Waiting ||
                          match->status() == Status::OpponentLeft);
  if (!press.noServer.empty()) {
    out.request->ServerUnavailable(press.noServer);
  } else if (matchLive) {
    out.socket = DebugBundleSocket::Match;
  } else if (!gameId.empty() && press.gamesSocket) {
    out.socket = DebugBundleSocket::Games;
  } else if (gameId.empty() && !match) {
    out.request->ServerUnavailable("no game selected (a menu)");
  } else {
    out.request->ServerUnavailable("not connected to the server");
  }
  return out;
}

std::string DebugBundleSavedStatus(const DebugBundleRequest& request, const std::string& where) {
  if (where.empty()) return "Download failed";
  return "Saved " + where + (request.hasServer() ? "" : " (client only)");
}

bool MatchLogTrouble(const RemoteClient& remote) {
  using Status = RemoteClient::Status;
  return remote.worldOutOfSync() || !remote.lastError().empty() ||
         remote.status() == Status::Disconnected || remote.status() == Status::Rejected;
}

}  // namespace tactics::net
