#include "server/RoomRouter.h"

#include <chrono>

#include "server/HttpClient.h"
#include "server/Log.h"
#include "server/RoomTicket.h"

namespace tactics::server {

using net::Json;

namespace {

bool ValidName(const std::string& s) {
  if (s.empty() || s.size() > 32) return false;
  for (char c : s) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '-' || c == '_';
    if (!ok) return false;
  }
  return true;
}

// Same rules as Lobby's TokenOf (16-64 of [A-Za-z0-9_-]).
std::string TokenOf(const Json& message) {
  if (!message["token"].IsString()) return "";
  const std::string& t = message["token"].AsString();
  if (t.size() < 16 || t.size() > 64) return "";
  for (char c : t) {
    const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
                    c == '-' || c == '_';
    if (!ok) return "";
  }
  return t;
}

constexpr char kCodeAlphabet[] = "ABCDEFGHJKMNPQRSTUVWXYZ23456789";

int64_t SteadyMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

}  // namespace

RoomRouter::RoomRouter(RouterConfig config, std::unique_ptr<RoomLauncher> launcher, GameStore* store,
                       SendFn send, SeedFn seed, bool botsEnabled)
    : config_(std::move(config)),
      launcher_(std::move(launcher)),
      store_(store),
      send_(std::move(send)),
      seed_(std::move(seed)),
      botsEnabled_(botsEnabled) {
  worker_ = std::thread([this] { RunWorker(); });
}

RoomRouter::~RoomRouter() {
  {
    std::lock_guard<std::mutex> lock(mu_);
    stop_ = true;
  }
  cv_.notify_all();
  worker_.join();
}

void RoomRouter::SendError(int conn, const std::string& why, const std::string& code) {
  Json j;
  j.Set("t", "error");
  j.Set("error", why);
  if (!code.empty()) j.Set("code", code);
  send_(conn, j.Dump());
}

std::string RoomRouter::NewRoomCode() {
  if (!rng_) rng_.emplace(seed_());
  std::uniform_int_distribution<int> pick(0, sizeof(kCodeAlphabet) - 2);
  for (;;) {
    std::string code;
    for (int i = 0; i < 5; ++i) code += kCodeAlphabet[pick(*rng_)];
    if (!rooms_.count(code)) return code;
  }
}

size_t RoomRouter::RunningRooms() const {
  size_t n = 0;
  for (const auto& [name, e] : rooms_) n += !e.machine.id.empty();
  return n;
}

bool RoomRouter::Busy() const {
  std::lock_guard<std::mutex> lock(mu_);
  return jobsInFlight_ > 0 || !jobs_.empty() || !done_.empty();
}

bool RoomRouter::OnMessage(int conn, const Json& message) {
  if (!message["t"].IsString() || message["t"].AsString() != "join") return false;
  if (pending_.count(conn)) {
    SendError(conn, "join already in progress");
    return true;
  }
  const std::string token = TokenOf(message);
  if (message["game"].IsString()) {
    // Resume: an active stored game goes back to its room (a machine is
    // started for it if none is running). Unknown / finished games are the
    // local Lobby's (error or replay straight from the database).
    const std::string gameId = message["game"].AsString();
    const auto team = store_ && !token.empty() ? store_->TeamOf(gameId, token) : std::nullopt;
    const auto game = team ? store_->Find(gameId) : std::nullopt;
    if (!game || game->finished) return false;
    Route(conn, game->room, gameId,
          store_->TeamOf(gameId, GameStore::kJevToken) ? "player-v-ai" : "");
    return true;
  }
  const std::string mode = message["mode"].IsString() ? message["mode"].AsString() : "";
  // Errors the local Lobby already words (unknown mode, Jev not configured, ...).
  if (!mode.empty() && ((mode != "player-v-ai" && mode != "ai-v-ai") || !botsEnabled_)) return false;
  const bool spectate = message["spectate"].AsBool();
  if (mode == "ai-v-ai" && !spectate) return false;
  if (spectate) {
    if (!message["room"].IsString() || !ValidName(message["room"].AsString())) return false;
    const std::string name = message["room"].AsString();
    if (rooms_.count(name)) {
      Route(conn, name, "", "");
    } else if (mode == "ai-v-ai") {
      Route(conn, name, "", mode);  // Jev vs Jev: the first spectator opens the room.
    } else {
      SendError(conn, "no such room");
    }
    return true;
  }
  const std::string intent = message["intent"].IsString() ? message["intent"].AsString() : "";
  if (!intent.empty() && intent != "create" && intent != "join") return false;
  std::string name = "default";
  if (intent == "create" && !message.Has("room")) {
    name = NewRoomCode();
  } else if (message.Has("room")) {
    if (!message["room"].IsString() || !ValidName(message["room"].AsString())) return false;
    name = message["room"].AsString();
  }
  const bool exists = rooms_.count(name) > 0;
  if (intent == "create" && exists) {
    SendError(conn, "room code already in use");
  } else if (intent == "join" && !exists) {
    SendError(conn, "no such room");
  } else if (mode == "player-v-ai" && exists) {
    SendError(conn, "room code already in use");
  } else {
    Route(conn, name, "", mode);
  }
  return true;
}

void RoomRouter::OnDisconnect(int conn) { pending_.erase(conn); }

void RoomRouter::Route(int conn, const std::string& name, const std::string& gameId,
                       const std::string& botMode) {
  auto it = rooms_.find(name);
  if (it == rooms_.end()) {
    // Seam for later (accounts / infra currency, out of scope here): this is
    // where a player with a balance would be let past the free-room cap
    // into a paid overflow room instead of being refused.
    if (static_cast<int>(rooms_.size()) >= config_.roomCap) {
      log::Warn("rooms: join for %s refused: all %d rooms in use", name.c_str(), config_.roomCap);
      SendError(conn,
                "no free rooms: all " + std::to_string(config_.roomCap) +
                    " rooms are in use, try again shortly",
                "no_free_rooms");
      return;
    }
    if (!botMode.empty()) {
      int bots = 0;
      for (const auto& [n, e] : rooms_) bots += !e.botMode.empty();
      if (bots >= config_.maxBotRooms) {
        SendError(conn, "too many Jev matches are running; try again shortly");
        return;
      }
    }
    Entry& entry = rooms_[name];
    entry.name = name;
    entry.botMode = botMode;
    entry.generation = nextGeneration_++;
    pending_[conn] = Pending{name, gameId};
    entry.waiters.push_back(conn);
    StartRoom(entry, gameId);
    return;
  }
  Entry& entry = it->second;
  pending_[conn] = Pending{name, gameId};
  entry.waiters.push_back(conn);
  if (entry.starting) return;  // Redirected once the machine is up.
  // Running: make sure the machine is still there (a crashed room is
  // replaced and its game restored) and holds the game, then redirect.
  entry.starting = true;
  const RoomMachine machine = entry.machine;
  const int64_t generation = entry.generation;
  const std::string bundle = !gameId.empty() && !entry.games.count(gameId) ? Bundle(gameId) : "";
  Enqueue([this, machine, bundle, name, gameId, generation]() -> std::function<void()> {
    const bool alive = launcher_->Alive(machine);
    std::string error;
    const bool loaded = alive && (bundle.empty() || PushBundle(machine, bundle, &error));
    return [this, alive, loaded, error, name, gameId, generation, machine] {
      auto found = rooms_.find(name);
      if (found == rooms_.end() || found->second.generation != generation) return;
      Entry& e = found->second;
      e.starting = false;
      if (alive && loaded) {
        if (!gameId.empty()) e.games.insert(gameId);
        Redirect(e);
        return;
      }
      if (alive) {
        FailWaiters(e, "cannot load the game into its room: " + error);
        return;
      }
      log::Warn("rooms: machine %s of room %s is gone; starting a replacement", machine.id.c_str(),
                name.c_str());
      Enqueue([this, machine]() -> std::function<void()> {
        launcher_->Stop(machine);
        return [] {};
      });
      e.machine = RoomMachine{};
      e.games.clear();
      e.generation = nextGeneration_++;
      StartRoom(e, gameId);
    };
  });
}

void RoomRouter::StartRoom(Entry& entry, const std::string& gameId) {
  entry.starting = true;
  const std::string name = entry.name;
  const int64_t generation = entry.generation;
  const std::string bundle = gameId.empty() ? "" : Bundle(gameId);
  log::Info("rooms: starting a machine for room %s%s%s (%zu room(s) in use)", name.c_str(),
            gameId.empty() ? "" : ", game ", gameId.c_str(), rooms_.size());
  Enqueue([this, name, bundle, gameId, generation]() -> std::function<void()> {
    RoomMachine machine;
    std::string error;
    const bool started = launcher_->Start(name, &machine, &error);
    const bool loaded = started && (bundle.empty() || PushBundle(machine, bundle, &error));
    if (started && !loaded) launcher_->Stop(machine);
    return [this, name, gameId, generation, machine, error, ok = started && loaded] {
      auto found = rooms_.find(name);
      if (found == rooms_.end() || found->second.generation != generation) {
        if (ok) {
          Enqueue([this, machine]() -> std::function<void()> {
            launcher_->Stop(machine);
            return [] {};
          });
        }
        return;
      }
      Entry& e = found->second;
      e.starting = false;
      if (!ok) {
        log::Error("rooms: cannot start a machine for room %s: %s", name.c_str(), error.c_str());
        FailWaiters(e, "could not start a room, try again shortly (" + error + ")", "room_start_failed");
        rooms_.erase(found);
        return;
      }
      e.machine = machine;
      if (!gameId.empty()) e.games.insert(gameId);
      log::Info("rooms: room %s is on machine %s", name.c_str(), machine.id.c_str());
      Redirect(e);
    };
  });
}

void RoomRouter::Redirect(const Entry& entry) {
  if (!rng_) rng_.emplace(seed_());
  for (int conn : entry.waiters) {
    auto p = pending_.find(conn);
    if (p == pending_.end() || p->second.room != entry.name) continue;
    pending_.erase(p);
    RoomTicket t;
    t.room = entry.name;
    t.machine = entry.machine.id;
    t.expiresMs = WallClockMs() + config_.ticketTtlMs;
    t.nonce = std::to_string((*rng_)());
    const std::string ticket = IssueRoomTicket(config_.secret, t);
    Json j;
    j.Set("t", "redirect");
    j.Set("room", entry.name);
    j.Set("ticket", ticket);
    j.Set("path", "/room?ticket=" + ticket);
    if (!entry.machine.clientUrl.empty()) j.Set("url", entry.machine.clientUrl + "/room?ticket=" + ticket);
    send_(conn, j.Dump());
  }
  const_cast<Entry&>(entry).waiters.clear();
}

void RoomRouter::FailWaiters(Entry& entry, const std::string& why, const std::string& code) {
  for (int conn : entry.waiters) {
    auto p = pending_.find(conn);
    if (p == pending_.end() || p->second.room != entry.name) continue;
    pending_.erase(p);
    SendError(conn, why, code);
  }
  entry.waiters.clear();
}

bool RoomRouter::ReplayFor(const std::string& ticket, std::string* header, std::string* why) const {
  RoomTicket t;
  if (!VerifyRoomTicket(config_.secret, ticket, WallClockMs(), &t, why)) return false;
  *header = "app=" + config_.roomsApp + ";instance=" + t.machine;
  return true;
}

std::string RoomRouter::Bundle(const std::string& gameId) const {
  const auto game = store_ ? store_->Find(gameId) : std::nullopt;
  const auto seats = store_ ? store_->Seats(gameId) : std::nullopt;
  if (!game || !seats) return "";
  Json events{Json::Array{}};
  Json create;
  create.Set("op", "create");
  create.Set("id", game->id);
  create.Set("room", game->room);
  create.Set("seed", static_cast<double>(game->seed));
  create.Set("map", game->mapKind);
  create.Set("ctf", Json(game->ctf));
  create.Set("round_limit", game->roundLimit);
  create.Set("blue", (*seats)[0]);
  create.Set("red", (*seats)[1]);
  events.Push(create);
  for (const GameStore::Order& o : store_->Orders(gameId)) {
    Json e;
    e.Set("op", "orders");
    e.Set("id", gameId);
    e.Set("round", o.round);
    e.Set("team", o.team);
    e.Set("json", o.json);
    events.Push(e);
  }
  // Replay needs every turn's state hash; only the latest turn's messages
  // are needed in the room (the resume playback). The lobby keeps the rest.
  const std::vector<GameStore::Turn> turns = store_->Turns(gameId);
  for (size_t i = 0; i < turns.size(); ++i) {
    const bool last = i + 1 == turns.size();
    Json e;
    e.Set("op", "turn");
    e.Set("id", gameId);
    e.Set("round", turns[i].round);
    e.Set("blue", last ? turns[i].messages[0] : "");
    e.Set("red", last ? turns[i].messages[1] : "");
    e.Set("spectator", last ? turns[i].messages[2] : "");
    e.Set("hash", turns[i].stateHash);
    e.Set("finished", Json(false));
    e.Set("winner", "");
    events.Push(e);
  }
  Json body;
  body.Set("events", events);
  return body.Dump(/*exact=*/true);
}

bool RoomRouter::PushBundle(const RoomMachine& machine, const std::string& bundle, std::string* error) {
  HttpUrl url;
  if (!ParseHttpUrl(machine.url, &url)) {
    *error = "bad room URL " + machine.url;
    return false;
  }
  HttpOptions options;
  options.peer = "room machine";
  options.headers.push_back({"X-Tbgwaf-Secret", config_.secret});
  HttpResponse response;
  if (!HttpRequestJson("POST", url, "/internal/load", bundle, 30000, &response, error, options)) return false;
  if (response.status != 200) {
    *error = "room refused the game (HTTP " + std::to_string(response.status) + "): " + response.body;
    return false;
  }
  return true;
}

int RoomRouter::OnRoomEvents(const std::string& secretHeader, const std::string& body,
                             std::string* reply) {
  if (config_.secret.empty() || !ConstantTimeEqual(secretHeader, config_.secret)) {
    *reply = "forbidden";
    return 403;
  }
  Json message;
  if (!Json::Parse(body, &message) || !message.IsObject() || !message["events"].IsArray()) {
    *reply = "malformed";
    return 400;
  }
  const std::string room = message["room"].IsString() ? message["room"].AsString() : "";
  const std::string machine = message["machine"].IsString() ? message["machine"].AsString() : "";
  auto entry = rooms_.find(room);
  const bool ours = entry != rooms_.end() && entry->second.machine.id == machine;
  for (const Json& event : message["events"].AsArray()) {
    const std::string op = event["op"].IsString() ? event["op"].AsString() : "";
    if (op == "closed") {
      log::Info("rooms: room %s (machine %s) closed", room.c_str(), machine.c_str());
      if (ours && !entry->second.starting) {
        const RoomMachine m = entry->second.machine;
        FailWaiters(entry->second, "the room closed; join again");
        rooms_.erase(entry);
        entry = rooms_.end();
        Enqueue([this, m]() -> std::function<void()> {
          launcher_->Stop(m);
          return [] {};
        });
      }
      continue;
    }
    if (!store_) continue;
    // A write that cannot apply (e.g. orders for a game deleted meanwhile)
    // is logged and dropped: a retry would never succeed.
    if (!store_->ApplyWriteEvent(event.Dump(/*exact=*/true))) {
      log::Error("rooms: room %s: cannot store %s event: %s", room.c_str(), op.c_str(),
                 store_->error().c_str());
    } else if (op == "create" && ours && event["id"].IsString()) {
      entry->second.games.insert(event["id"].AsString());
    }
  }
  *reply = "ok";
  return 200;
}

void RoomRouter::Sweep() {
  if (sweeping_) return;
  sweeping_ = true;
  Enqueue([this]() -> std::function<void()> {
    std::vector<RoomMachine> machines;
    std::string error;
    const bool listed = launcher_->List(&machines, &error);
    return [this, listed, machines, error] {
      sweeping_ = false;
      if (!listed) {
        log::Warn("rooms: cannot list room machines: %s", error.c_str());
        return;
      }
      std::set<std::string> started;
      for (const RoomMachine& m : machines) {
        if (m.state == "started") started.insert(m.id);
        auto entry = m.room.empty() ? rooms_.end() : rooms_.find(m.room);
        const bool known = entry != rooms_.end() && entry->second.machine.id == m.id;
        if (known) continue;
        if (m.state == "started" && !m.room.empty() && entry == rooms_.end()) {
          // Left running by an earlier lobby process: adopt it (players of
          // its match keep playing; its writes keep arriving here).
          Entry& e = rooms_[m.room];
          e.name = m.room;
          e.machine = m;
          e.generation = nextGeneration_++;
          log::Info("rooms: adopted machine %s (room %s)", m.id.c_str(), m.room.c_str());
        } else if (m.state == "stopped" || m.state == "failed" ||
                   (m.state == "started" && entry != rooms_.end() && !entry->second.starting)) {
          // Finished, crashed, or a duplicate of a room that runs elsewhere.
          log::Info("rooms: destroying leftover machine %s (room %s, %s)", m.id.c_str(),
                    m.room.empty() ? "-" : m.room.c_str(), m.state.c_str());
          Enqueue([this, m]() -> std::function<void()> {
            launcher_->Stop(m);
            return [] {};
          });
        }
      }
      for (auto it = rooms_.begin(); it != rooms_.end();) {
        const Entry& e = it->second;
        if (!e.starting && !e.machine.id.empty() && !started.count(e.machine.id)) {
          log::Info("rooms: machine %s of room %s is gone", e.machine.id.c_str(), it->first.c_str());
          it = rooms_.erase(it);
        } else {
          ++it;
        }
      }
    };
  });
}

void RoomRouter::Enqueue(Job job) {
  {
    std::lock_guard<std::mutex> lock(mu_);
    jobs_.push_back(std::move(job));
  }
  cv_.notify_all();
}

void RoomRouter::RunWorker() {
  for (;;) {
    Job job;
    {
      std::unique_lock<std::mutex> lock(mu_);
      cv_.wait(lock, [this] { return stop_ || !jobs_.empty(); });
      if (stop_) return;
      job = std::move(jobs_.front());
      jobs_.pop_front();
      ++jobsInFlight_;
    }
    std::function<void()> result = job();
    std::lock_guard<std::mutex> lock(mu_);
    done_.push_back(std::move(result));
    --jobsInFlight_;
  }
}

void RoomRouter::Tick() {
  std::deque<std::function<void()>> done;
  {
    std::lock_guard<std::mutex> lock(mu_);
    done.swap(done_);
  }
  for (auto& fn : done) fn();
  const int64_t now = SteadyMs();
  if (lastSweepMs_ == 0 || now - lastSweepMs_ >= config_.sweepMs) {
    lastSweepMs_ = now;
    Sweep();
  }
}

}  // namespace tactics::server
