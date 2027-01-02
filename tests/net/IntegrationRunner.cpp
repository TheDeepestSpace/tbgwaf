#include "IntegrationRunner.h"

#include "game/MapGenerator.h"

#include <signal.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <optional>

namespace tactics::testing::integration {

namespace fs = std::filesystem;

Runner::~Runner() {
  apps_.clear();
  server_.Stop();
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((dbPath_ + suffix).c_str());
}

App* Runner::Get(const YAML::Node& node, const char* key) {
  const std::string name = node[key] ? node[key].as<std::string>() : "";
  auto it = apps_.find(name);
  if (it == apps_.end()) {
    Fail("unknown app '" + name + "' (declare it with `app:`)");
    return nullptr;
  }
  return it->second.get();
}

bool Runner::StartServer() {
  std::string error;
  std::vector<std::string> args = {"--db", dbPath_};
  if (roundLimit_ > 0) args.insert(args.end(), {"--round-limit", std::to_string(roundLimit_)});
  if (!server_.Start(serverBinary_, &error, args, kIntegrationWaitMs)) return Fail("server: " + error);
  return true;
}

namespace {

// Enough of the generated map to tell two apart.
std::string MapFingerprint(const Scene& scene) {
  std::string out = std::to_string(scene.mapHalfExtent) + "/" + std::to_string(scene.obstacles.size());
  for (size_t i = 0; i < scene.obstacles.size() && i < 8; ++i) {
    const glm::vec3 p = scene.obstacles[i].bounds.Center();
    out += "/" + std::to_string(p.x) + "," + std::to_string(p.z);
  }
  return out;
}

}  // namespace

// Whenever the app would draw the scene of a resumed game, it must be that
// game's map. (Scenario matches destroy nothing, so the geometry is pristine.)
void Runner::CheckResumedMap(App& a) {
  if (a.resumeMap.empty() || !a.remote || a.remote->resumeLoading()) return;
  if (MapFingerprint(a.game.GetScene()) != a.resumeMap) {
    Fail(a.name + ": a different map was shown after Resume");
  }
  a.resumeMap.clear();
}

void Runner::Send(App& a, const std::string& text) {
  a.bytesOut += text.size();
  a.ws.Send(text);
}

void Runner::SendOutgoing(App& a) {
  if (!a.wsOpen) return;
  if (a.wsIsGames) {
    for (const std::string& f : a.games.TakeOutgoing()) Send(a, f);
  } else if (a.wsIsSquad) {
    for (const std::string& f : a.squad.TakeOutgoing()) Send(a, f);
  } else if (a.remote) {
    for (const std::string& f : a.remote->TakeOutgoing()) Send(a, f);
  }
}

void Runner::Dispatch(App& a, const std::string& text) {
  a.bytesIn += text.size();
  if (std::getenv("NETDBG")) std::fprintf(stderr, "[%s] %.200s\n", a.name.c_str(), text.c_str());
  // A debug bundle answer is the download's, not the menu's or the match's.
  if (a.bundleRequest && a.bundleRequest->OnMessage(text)) return;
  if (a.wsIsGames) {
    if (a.games.OnMessage(text)) {
      a.thumbnails.Prune(a.games, [](unsigned) {});
      a.thumbnails.Update(a.games.entries(), 0, static_cast<int>(a.games.entries().size()),
                          [](const net::GamesClient::Entry&, unsigned* texture) { *texture = 1; });
    }
    return;
  }
  if (a.wsIsSquad) {
    a.squad.OnMessage(text);
    return;
  }
  Json m;
  if (Json::Parse(text, &m)) {
    const std::string& type = m["t"].AsString();
    const int seq = static_cast<int>(m["seq"].AsNumber(0));
    const bool isBarrier = type == "ack" && seq == 1000000 + a.barrierSeq;
    if (type == "ack" && !m["ok"].AsBool(true) && !isBarrier) {
      Fail(a.name + ": server rejected an action: " + m["error"].AsString());
    }
    if (type == "error") a.error = m["error"].AsString();
    if (type == "reveal") a.reveal = text;
    if (isBarrier) a.barrierAcked = true;
    else if (type == "plans" && a.barrierAcked) a.barrierDone = true;
  }
  if (a.remote) a.remote->OnMessage(text);
  CheckResumedMap(a);
}

// Receives what is pending on every open socket (waits up to `ms` on the
// first). True if any message arrived.
bool Runner::Pump(int ms) {
  for (auto& [name, a] : apps_) CheckResumedMap(*a);  // Frames between messages too.
  bool any = false;
  for (auto& [name, a] : apps_) {
    if (!a->wsOpen) continue;
    std::vector<std::string> messages;
    const bool open = a->ws.Poll(ms, &messages);
    for (const std::string& text : messages) Dispatch(*a, text);
    if (!open) {
      a->wsOpen = false;
      if (a->bundleRequest) a->bundleRequest->OnClose();
      if (a->wsIsGames) a->games.OnClose();
      else if (a->wsIsSquad) a->squad.OnClose();
      else if (a->remote) a->remote->OnClose();
    }
    // The app remembers the match it is in (localStorage) as soon as it knows it.
    if (a->remote && !a->remote->game_id().empty()) a->lastGameId = a->remote->game_id();
    any = any || !messages.empty();
    ms = 0;
  }
  return any;
}

// Pumps until the wire has been quiet for a moment, then lets any round
// playback run out (as the frame loop would).
bool Runner::Settle() {
  int quiet = 0;
  const int64_t deadline = NowMs() + kIntegrationWaitMs;
  while (quiet < 4 && NowMs() < deadline) {
    quiet = Pump(10) ? 0 : quiet + 1;
    for (auto& [name, a] : apps_) {
      if (a->remote) SendOutgoing(*a);
    }
  }
  return PlayOut();
}

bool Runner::PlayOut() {
  const float tick = hooks_->PlaybackTick();
  const int maxTicks = static_cast<int>(4000.0f / tick);  // 4000 s of game time.
  for (int i = 0; i < maxTicks; ++i) {
    bool playing = false;
    for (auto& [name, a] : apps_) {
      if (!a->remote || !a->remote->playingBack()) continue;
      playing = true;
      a->remote->Update(tick);
      a->game.UpdateSightingMemory(tick);
    }
    if (!playing) return true;
    hooks_->OnPlaybackTick();
  }
  return Fail("round playback never finished");
}

bool Runner::Connect(App& a, bool games, bool squad) {
  std::string error;
  if (!a.ws.Connect(server_.gamePort, &error)) return Fail(a.name + ": connect: " + error);
  a.wsOpen = true;
  a.wsIsGames = games;
  a.wsIsSquad = squad;
  if (games) a.games.OnOpen();
  else if (squad) a.squad.OnOpen();
  else a.remote->OnOpen();
  SendOutgoing(a);
  return true;
}

void Runner::Disconnect(App& a) {
  a.ws.Close();
  a.wsOpen = false;
  if (a.wsIsGames) a.games.OnClose();
  if (a.wsIsSquad) a.squad.OnClose();
  a.wsIsGames = a.wsIsSquad = false;
}

bool Runner::Barrier(App& a) {
  net::Action ping;
  ping.kind = net::ActionKind::Reaction;
  ping.playbook = a.game.Playbook(*a.remote->team());
  ping.seq = 1000000 + (++a.barrierSeq);
  a.barrierAcked = a.barrierDone = false;
  Send(a, net::EncodeAction(ping).Dump());
  if (!PumpUntil([&] { return a.barrierDone; })) {
    return Fail(a.name + ": barrier timed out (server stopped answering?)");
  }
  return true;
}

bool Runner::Sync(App& a) {
  a.remote->Update(0.0f);
  SendOutgoing(a);
  return Barrier(a);
}

bool Runner::CommitApp(App& a) {
  if (!a.game.CanCommitRound()) return Fail(a.name + ": cannot commit: a living figure has no plan");
  hooks_->OnHudClick(a, "Commit Round");
  a.remote->RequestCommit();
  SendOutgoing(a);
  return Barrier(a);
}

void Runner::PlanAllLocally(App& a) {
  const Team team = *a.remote->team();
  for (const Unit& u : a.game.GetScene().units) {
    if (u.team != team || !u.alive || u.plan.type != PlannedActionType::None) continue;
    // Try destinations 5 m out around the figure until one is accepted. Each
    // is tried on a scratch copy, so a.game (and a filmed run's video) only
    // sees the clicks that take (figure, Move, ground point).
    bool done = false;
    glm::vec3 dest{0.0f};
    for (int i = 0; i < 16 && !done; ++i) {
      const float ang = static_cast<float>(i) * 0.3927f;
      dest = u.position + glm::vec3(std::cos(ang) * 5.0f, 0.0f, std::sin(ang) * 5.0f);
      GameLogic g = a.game;
      g.ClickUnit(u.id, team);
      g.ChooseMove();
      g.ClickGround(dest, team);
      g.FinishMovePlan();
      if (g.Mode() != InputMode::AwaitingSelection) continue;
      // The overlap check skips teammates with no plan yet, but one that ends
      // up passing stands there and blocks the commit: check with them passed.
      for (const Unit& mate : a.game.GetScene().units) {
        if (mate.id == u.id || mate.team != team || !mate.alive ||
            mate.plan.type != PlannedActionType::None) {
          continue;
        }
        g.ClickUnit(mate.id, team);
        g.ChoosePass();
      }
      done = !g.HasPlanOverlap();
    }
    hooks_->OnUnitClick(a, u.id);
    a.game.ClickUnit(u.id, team);
    if (done) {
      hooks_->OnHudClick(a, "Move");
      a.game.ChooseMove();
      hooks_->OnGroundClick(a, dest);
      a.game.ClickGround(dest, team);
      a.game.FinishMovePlan();
    } else {
      hooks_->OnHudClick(a, "Pass");
      a.game.ChoosePass();
    }
  }
  // A figure with no free destination passes, and may then stand in a path a
  // teammate planned before it (unplanned teammates are ignored), which would
  // block the commit. Stand movers down until nothing overlaps.
  for (const Unit& u : a.game.GetScene().units) {
    if (!a.game.HasPlanOverlap()) break;
    if (u.team != team || !u.alive || u.plan.type != PlannedActionType::Move) continue;
    std::fprintf(stderr, "%s: planned paths overlap, figure %d passes instead\n", a.name.c_str(), u.id);
    hooks_->OnUnitClick(a, u.id);
    a.game.ClickUnit(u.id, team);
    hooks_->OnHudClick(a, "Pass");
    a.game.ChoosePass();
  }
}

bool Runner::PlayRound(const std::vector<App*>& who) {
  for (App* a : who) {
    PlanAllLocally(*a);
    if (!Sync(*a)) return false;
  }
  for (App* a : who) {
    if (!CommitApp(*a)) return false;
  }
  return Settle();
}

bool Runner::StartMatchClient(App& a, std::unique_ptr<net::RemoteClient> client, bool waitForMatch) {
  a.remote = std::move(client);
  a.remote->SetToken(a.token);
  a.error.clear();
  a.reveal.clear();
  if (!Connect(a, false)) return false;
  using Status = net::RemoteClient::Status;
  if (!PumpUntil([&] { return a.remote->status() != Status::Connecting; })) {
    return Fail(a.name + ": the server never answered the join");
  }
  if (a.remote->status() == Status::Rejected) return true;  // The caller reverts the screen.
  if (waitForMatch &&
      !PumpUntil([&] { return a.remote->status() == Status::Playing; })) {
    return Fail(a.name + ": match never started (" + a.remote->StatusText() + ")");
  }
  return Settle();
}

bool Runner::Click(App& a, const std::string& button, int row) {
  flow::Event event;
  if (a.screen == flow::State::MyGames && button == "Delete") {
    // Delete + Confirm delete on that card; the server answers with the new list.
    if (row < 0 || row >= static_cast<int>(a.games.entries().size())) {
      return Fail(a.name + ": no row " + std::to_string(row) + " on My games");
    }
    hooks_->OnMenuClick(a, button, row);
    const size_t before = a.games.entries().size();
    const int renders = a.thumbnails.renders();
    const std::string id = a.games.entries()[row].id;
    a.games.Delete(id);
    // The card goes on confirm, not when the server gets around to answering.
    if (a.games.entries().size() + 1 != before) {
      return Fail(a.name + ": row " + std::to_string(row) + " still listed after Confirm delete");
    }
    SendOutgoing(a);
    if (!PumpUntil([&] { return !a.games.DeletePending(id); })) {
      return Fail(a.name + ": the server never answered deleting row " + std::to_string(row));
    }
    if (a.games.entries().size() + 1 != before) {
      return Fail(a.name + ": deleting row " + std::to_string(row) + " was refused");
    }
    if (a.thumbnails.renders() != renders) {
      return Fail(a.name + ": deleting row " + std::to_string(row) + " redrew other cards");
    }
    return true;
  }
  if (a.screen == flow::State::MyGames && (button == "Resume" || button == "Replay")) {
    if (row < 0 || row >= static_cast<int>(a.games.entries().size())) {
      return Fail(a.name + ": no row " + std::to_string(row) + " on My games");
    }
    const bool finished = a.games.entries()[row].finished;
    if (finished != (button == "Replay")) {
      return Fail(a.name + ": row " + std::to_string(row) + " offers " +
                  (finished ? "Replay" : "Resume") + ", not " + button);
    }
    event = flow::Event::OpenGame;
  } else {
    const auto found = ui::FindMenuButton(a.screen, button.c_str());
    if (!found) {
      return Fail(a.name + ": no button '" + button + "' on the " + ScreenName(a.screen) + " screen");
    }
    event = *found;
  }
  hooks_->OnMenuClick(a, button, row);
  using Status = net::RemoteClient::Status;
  switch (event) {
    case flow::Event::SelectMyGames:
      a.games = net::GamesClient(a.token);
      if (!Connect(a, true)) return false;
      if (!PumpUntil([&] { return a.games.loaded(); })) {
        return Fail(a.name + ": My games never loaded");
      }
      break;
    case flow::Event::SelectSquad:
      if (!Connect(a, false, true)) return false;
      if (!PumpUntil([&] { return a.squad.loaded(); })) {
        return Fail(a.name + ": the squad never loaded");
      }
      break;
    case flow::Event::Back:
      if (a.screen == flow::State::Squad) {
        // As the app does: the socket stays up until the last change is acknowledged.
        if (!PumpUntil([&] { return a.squad.saved(); })) return Fail(a.name + ": squad not saved");
      }
      if (a.screen == flow::State::MyGames || a.screen == flow::State::Squad) Disconnect(a);
      break;
    case flow::Event::CreateRoom:
    case flow::Event::CreateAiRoom:
    case flow::Event::JoinRoom: {
      const bool ai = event == flow::Event::CreateAiRoom;
      const bool create = ai || event == flow::Event::CreateRoom;
      if (!create && a.typedCode.empty()) return Fail(a.name + ": Join needs a typed room code");
      a.fromResume = false;
      auto client = std::make_unique<net::RemoteClient>(
          &a.game, create ? "" : a.typedCode, create ? "create" : "join", false);
      if (ai) client->SetBotMode("player-v-ai");  // The match starts at once.
      if (!StartMatchClient(a, std::move(client), /*waitForMatch=*/!create || ai)) return false;
      if (create && !ai && a.remote->status() != Status::Waiting) {
        return Fail(a.name + ": new room did not reach 'waiting': " + a.remote->StatusText());
      }
      if (a.remote->status() == Status::Rejected) {
        a.remote.reset();
        Disconnect(a);
        return true;  // Stays on the Room screen (the error is in a.error).
      }
      break;
    }
    case flow::Event::OpenGame: {
      const net::GamesClient::Entry entry = a.games.entries()[row];
      const std::string id = entry.id;
      Disconnect(a);
      a.fromResume = true;
      a.remote.reset();
      // The page still holds some other map at this point (a fresh load: a random one).
      a.game.Reset(GenerateMapByKind(entry.seed + 1, entry.map));
      a.resumeMap = MapFingerprint(GameLogic(GenerateMapByKind(entry.seed, entry.map)).GetScene());
      auto client = std::make_unique<net::RemoteClient>(&a.game, "", "", false);
      client->SetResume(id);
      if (!StartMatchClient(a, std::move(client), /*waitForMatch=*/true)) return false;
      if (a.remote->status() == Status::Rejected) {
        a.screen = flow::State::MyGames;
        a.remote.reset();
        Disconnect(a);
        return true;
      }
      break;
    }
    default: break;
  }
  a.screen = flow::Next(a.screen, event);
  if (a.remote && !a.remote->game_id().empty()) a.lastGameId = a.remote->game_id();
  return true;
}

// Closing the tab / killing the app: the socket goes away without a word and
// the page starts over at the splash. The device token (localStorage)
// stays.
bool Runner::Reload(App& a) {
  Disconnect(a);
  a.remote.reset();
  a.thumbnails = ui::ThumbnailCache();
  a.resumeMap.clear();
  a.screen = flow::kInitialState;
  a.typedCode.clear();
  a.error.clear();
  a.logStatus.clear();
  a.reveal.clear();
  a.games = net::GamesClient(a.token);
  a.squad = net::SquadClient(a.token);
  a.game.Reset(Scene{});
  return true;
}

bool Runner::DownloadLog(App& a, int row, App* gameOf) {
  // The press, as the app sees it (src/main.cpp startDebugBundle): the same
  // net::StartDebugBundle call, with the sockets this app has open.
  net::DebugBundlePress press;
  press.screen = static_cast<int>(a.screen);
  press.inMatch = a.screen == flow::State::Gameplay;
  press.onlineMenu = true;
  press.round = a.game.RoundNumber();
  press.match = a.remote.get();
  if (row >= 0) {
    if (a.screen != flow::State::MyGames || row >= static_cast<int>(a.games.entries().size())) {
      return Fail(a.name + ": no My games row " + std::to_string(row) + " to download a log for");
    }
    press.row = &a.games.entries()[row];
  }
  press.matchSocket = a.wsOpen && !a.wsIsGames;
  press.gamesSocket = a.wsOpen && a.wsIsGames && a.games.loaded();
  if (gameOf) press.gameIdOverride = gameOf->lastGameId;
  // Which button the app offers for it: the match's Download log window
  // (ui::DrawPaneHud), a My games card's "Log", or the menus' Download log.
  if (row >= 0) {
    hooks_->OnMenuClick(a, "Log", row);
  } else if (press.inMatch) {
    if (!a.remote) return Fail(a.name + ": no match to download a log for");
    hooks_->OnHudClick(a, "Download log");
  } else {
    hooks_->OnMenuClick(a, "Download log", row);
  }
  net::DebugBundleStart start = net::StartDebugBundle(press, NowMs());
  a.bundleRequest = std::move(start.request);
  if (start.socket != net::DebugBundleSocket::None) {
    Send(a, a.bundleRequest->RequestFrame(a.token));
    // Bounded by the request's own timeout: the download never waits longer.
    while (!a.bundleRequest->Poll(NowMs())) Pump(5);
  }
  a.logStatus = net::DebugBundleSavedStatus(
      *a.bundleRequest, net::DebugBundleFilename(a.bundleRequest->gameId(), "integration"));
  std::string error;
  const std::string text = a.bundleRequest->Text("integration");
  a.bundleRequest.reset();
  if (!net::ParseDebugBundle(text, &a.bundle, &error)) return Fail(a.name + ": bad bundle: " + error);
  if (text.find(a.token) != std::string::npos) return Fail(a.name + ": the bundle holds the device token");
  for (const auto& [name, other] : apps_) {
    if (text.find(other->token) != std::string::npos) {
      return Fail(a.name + ": the bundle holds " + name + "'s device token");
    }
  }
  return true;
}

Snapshot Runner::Take(App& a) {
  Snapshot s;
  s.screen = ScreenName(a.screen);
  s.round = a.game.RoundNumber();
  s.over = a.game.Mode() == InputMode::GameOver;
  if (a.remote) {
    s.selfReady = a.remote->selfReady();
    s.peerReady = a.remote->peerReady();
    s.gameId = a.remote->game_id();
  }
  char buf[96];
  for (const Unit& u : a.game.GetScene().units) {
    if (u.position.x >= net::kHiddenCoord * 0.5f) continue;  // Unseen enemy.
    std::snprintf(buf, sizeof buf, "%d:%d:%.2f:%.2f;", u.id, u.alive ? 1 : 0, u.position.x,
                  u.position.z);
    s.units += buf;
  }
  s.reveal = a.reveal;
  return s;
}

// The Squad screen must show the squad (its guns), not "Loading...".
bool Runner::SquadShown(App& a) {
  if (!a.squad.loaded()) return Fail(a.name + ": the Squad screen still shows \"Loading...\"");
  std::string why;
  if (!hooks_->CheckSquadShown(a, &why)) return Fail(a.name + ": " + why);
  return true;
}

bool Runner::Assert(const YAML::Node& node) {
  App* a = Get(node);
  if (!a) return false;
  Settle();
  if (a->screen == flow::State::Squad && !SquadShown(*a)) return false;
  bool ok = true;
  auto check = [&](bool cond, const std::string& what) {
    if (!cond) ok = Fail(a->name + ": expected " + what);
  };
  const Snapshot now = Take(*a);
  if (node["screen"]) {
    check(now.screen == node["screen"].as<std::string>(),
          "screen " + node["screen"].as<std::string>() + ", got " + now.screen);
  }
  if (node["status"]) {
    const std::string got = a->remote ? StatusName(a->remote->status()) : "none";
    check(got == node["status"].as<std::string>(),
          "status " + node["status"].as<std::string>() + ", got " + got);
  }
  if (node["round"]) {
    check(now.round == node["round"].as<int>(),
          "round " + node["round"].as<std::string>() + ", got " + std::to_string(now.round));
  }
  if (node["self_ready"]) check(now.selfReady == node["self_ready"].as<bool>(), "self_ready mismatch");
  if (node["peer_ready"]) check(now.peerReady == node["peer_ready"].as<bool>(), "peer_ready mismatch");
  if (node["peer_away"]) {
    check((a->remote && a->remote->peerAway()) == node["peer_away"].as<bool>(), "peer_away mismatch");
  }
  if (node["game_over"]) check(now.over == node["game_over"].as<bool>(), "game_over mismatch");
  if (node["has_reveal"]) {
    check(!a->reveal.empty() == node["has_reveal"].as<bool>(), "has_reveal mismatch");
  }
  if (node["error"]) {
    check(a->error.find(node["error"].as<std::string>()) != std::string::npos,
          "error containing '" + node["error"].as<std::string>() + "', got '" + a->error + "'");
  }
  if (node["games_total"]) {
    check(static_cast<int>(a->games.entries().size()) == node["games_total"].as<int>(),
          "games_total " + node["games_total"].as<std::string>() + ", got " +
              std::to_string(a->games.entries().size()));
  }
  if (node["thumbnails_rendered"]) {
    check(a->thumbnails.renders() == node["thumbnails_rendered"].as<int>(),
          "thumbnails_rendered " + node["thumbnails_rendered"].as<std::string>() + ", got " +
              std::to_string(a->thumbnails.renders()));
  }
  auto countStatus = [&](bool finished) {
    int n = 0;
    for (const auto& e : a->games.entries()) n += e.finished == finished ? 1 : 0;
    return n;
  };
  if (node["games_active"]) check(countStatus(false) == node["games_active"].as<int>(), "games_active mismatch");
  if (node["games_finished"]) check(countStatus(true) == node["games_finished"].as<int>(), "games_finished mismatch");
  if (node["same_as"]) {
    const std::string name = node["same_as"].as<std::string>();
    auto it = snapshots_.find(name);
    if (it == snapshots_.end()) return Fail("no snapshot named '" + name + "'");
    const Snapshot& then = it->second;
    const bool compareReveal = !node["ignore_reveal"] || !node["ignore_reveal"].as<bool>();
    check(now.round == then.round, "same round as snapshot " + name);
    check(now.units == then.units, "same units as snapshot " + name + "\n    then: " + then.units +
                                       "\n    now:  " + now.units);
    check(now.selfReady == then.selfReady && now.peerReady == then.peerReady && now.over == then.over,
          "same ready/over flags as snapshot " + name);
    check(now.gameId == then.gameId, "same game id as snapshot " + name);
    if (compareReveal) check(now.reveal == then.reveal, "same reveal as snapshot " + name);
  }
  auto gunsOf = [&](Team team) {
    std::vector<std::string> out;
    for (const Unit& u : a->game.GetScene().units) {
      if (u.team == team) out.push_back(WeaponId(u.weapon));
    }
    return out;
  };
  auto expectGuns = [&](const char* key, Team team) {
    if (!node[key]) return;
    const std::vector<std::string> want = node[key].as<std::vector<std::string>>();
    const std::vector<std::string> got = gunsOf(team);
    check(got == want, std::string(key) + " mismatch (" + std::to_string(got.size()) + " figures)");
  };
  // squad: the Squad screen's current guns; blue_guns / red_guns: what the
  // match's figures carry.
  if (node["squad"]) {
    std::vector<std::string> got;
    for (const FigureLoadout& f : a->squad.squad().figures) got.push_back(WeaponId(f.weapon));
    check(got == node["squad"].as<std::vector<std::string>>(), "squad guns mismatch");
  }
  expectGuns("blue_guns", Team::Blue);
  expectGuns("red_guns", Team::Red);
  if (node["bundle_server"]) {
    const bool want = node["bundle_server"].as<bool>();
    check(a->bundle["server"].IsObject() == want,
          std::string("a bundle ") + (want ? "with" : "without") + " the server half (missing: '" +
              a->bundle["server_missing"].AsString() + "')");
  }
  if (node["bundle_server_missing"]) {
    const std::string want = node["bundle_server_missing"].as<std::string>();
    check(a->bundle["server_missing"].AsString().find(want) != std::string::npos,
          "server_missing containing '" + want + "', got '" + a->bundle["server_missing"].AsString() + "'");
  }
  if (node["bundle_game"]) {
    // The bundle is about that app's game: client and (if present) server half agree.
    App* other = Get(node, "bundle_game");
    if (!other) return false;
    const std::string id = other->lastGameId;
    check(!id.empty() && a->bundle["client"]["match"]["game"].AsString() == id,
          "a bundle for " + other->name + "'s game " + id + ", got '" +
              a->bundle["client"]["match"]["game"].AsString() + "'");
    if (a->bundle["server"].IsObject()) {
      check(a->bundle["server"]["game"].AsString() == id, "the server half for game " + id);
    }
  }
  if (node["bundle_rounds"]) {
    // Resolved rounds recorded by the client (and the server, if present).
    const int want = node["bundle_rounds"].as<int>();
    const int got = static_cast<int>(a->bundle["client"]["rounds"].AsArray().size());
    check(got == want, "the client half to record " + std::to_string(want) + " rounds, got " +
                           std::to_string(got));
    if (a->bundle["server"].IsObject()) {
      const int srv = static_cast<int>(a->bundle["server"]["rounds"].AsArray().size());
      check(srv == want, "the server half to record " + std::to_string(want) + " rounds, got " +
                             std::to_string(srv));
    }
  }
  if (node["bundle_replays"]) {
    const net::DebugReplayReport report = net::ReplayDebugBundle(a->bundle);
    check(report.ok == node["bundle_replays"].as<bool>(), "bundle replay: " + report.Summary());
  }
  if (node["game_id_differs_from"]) {
    App* other = Get(node, "game_id_differs_from");
    if (!other) return false;
    check(!other->lastGameId.empty() && a->lastGameId != other->lastGameId,
          "a different game than " + other->name + "'s");
    for (const auto& e : a->games.entries()) {
      check(e.id != other->lastGameId, "my games not to list " + other->name + "'s game");
    }
  }
  return ok;
}

bool Runner::Step(const YAML::Node& step) {
  if (!step.IsMap() || step.size() != 1) return Fail("a step is a one-key map");
  const std::string verb = step.begin()->first.as<std::string>();
  const YAML::Node arg = step.begin()->second;
  auto appsOf = [&](const YAML::Node& list, std::vector<App*>* out) {
    for (const YAML::Node& n : list) {
      auto it = apps_.find(n.as<std::string>());
      if (it == apps_.end()) return Fail("unknown app '" + n.as<std::string>() + "'");
      out->push_back(it->second.get());
    }
    return true;
  };
  if (verb == "server") {
    const std::string what = arg.as<std::string>();
    if (what == "start") return StartServer();
    if (what == "stop") {
      server_.Stop();
      return Settle();
    }
    if (what == "restart" || what == "crash") {
      if (what == "crash") server_.Crash();
      else server_.Stop();
      Pump(50);  // Clients notice the closed sockets.
      return StartServer();
    }
    return Fail("unknown server action " + what);
  }
  if (verb == "app") {
    for (const YAML::Node& n : arg) {
      const std::string name = n.as<std::string>();
      // A fixed per-app device token (what localStorage would hold).
      const std::string token = "device-token-" + name + "-0123456789";
      apps_[name] = std::make_unique<App>(name, token);
      hooks_->OnAppAdded(*apps_[name]);
    }
    return true;
  }
  if (verb == "click") {
    App* a = Get(arg);
    return a && Click(*a, arg["button"].as<std::string>(), arg["row"] ? arg["row"].as<int>() : -1);
  }
  if (verb == "type_room_code") {
    App* a = Get(arg);
    App* from = Get(arg, "from");
    if (!a || !from) return false;
    if (!from->remote || from->remote->room_code().empty()) {
      return Fail(from->name + " has no room code to type");
    }
    hooks_->OnTypeRoomCode(*a, from->remote->room_code());
    a->typedCode = from->remote->room_code();
    return true;
  }
  if (verb == "squad") {
    // squad: {app, figure: 1..3, weapon: <id>} -- pick a gun on the Squad screen.
    App* a = Get(arg);
    if (!a) return false;
    if (a->screen != flow::State::Squad) return Fail(a->name + ": not on the Squad screen");
    if (!SquadShown(*a)) return false;
    const auto weapon = ParseWeaponId(arg["weapon"].as<std::string>());
    if (!weapon) return Fail("unknown weapon '" + arg["weapon"].as<std::string>() + "'");
    const int figure = arg["figure"].as<int>() - 1;
    if (figure < 0 || figure >= kSquadSize) return Fail("no such figure");
    hooks_->OnSquadPick(*a, figure, *weapon);
    if (!a->squad.SetWeapon(figure, *weapon)) return Fail("no such figure");
    SendOutgoing(*a);  // Autosave on every change.
    hooks_->OnSquadChanged(*a);
    if (!PumpUntil([&] { return a->squad.saved(); })) return Fail(a->name + ": squad never saved");
    return true;
  }
  if (verb == "round") {
    std::vector<App*> who;
    if (!appsOf(arg["apps"], &who)) return false;
    const int count = arg["count"] ? arg["count"].as<int>() : 1;
    for (int i = 0; i < count; ++i) {
      if (!PlayRound(who)) return false;
    }
    return true;
  }
  if (verb == "plan" || verb == "commit") {
    // plan: plans (and ships) one app's figures; commit: plans and commits it.
    auto it = apps_.find(arg.as<std::string>());
    if (it == apps_.end()) return Fail("unknown app '" + arg.as<std::string>() + "'");
    App* a = it->second.get();
    if (!a->remote) return Fail(a->name + " is not in a match");
    PlanAllLocally(*a);
    if (!Sync(*a)) return false;
    if (verb == "commit" && !CommitApp(*a)) return false;
    return Settle();
  }
  if (verb == "reload") {
    auto it = apps_.find(arg.as<std::string>());
    if (it == apps_.end()) return Fail("unknown app");
    return Reload(*it->second);
  }
  if (verb == "download_log") {
    App* a = Get(arg);
    App* gameOf = arg["game_of"] ? Get(arg, "game_of") : nullptr;
    if (arg["game_of"] && !gameOf) return false;
    return a && DownloadLog(*a, arg["row"] ? arg["row"].as<int>() : -1, gameOf);
  }
  if (verb == "settle") return Settle();
  if (verb == "snapshot") {
    App* a = Get(arg);
    if (!a) return false;
    Settle();
    snapshots_[arg["name"].as<std::string>()] = Take(*a);
    return true;
  }
  if (verb == "screenshot") {
    App* a = Get(arg);
    if (!a) return false;
    if (!arg["name"]) return Fail("screenshot needs a name");
    Settle();
    if (a->screen == flow::State::Squad && !SquadShown(*a)) return false;
    std::string why;
    if (!hooks_->OnScreenshot(*a, arg["name"].as<std::string>(), &why)) return Fail(why);
    return true;
  }
  if (verb == "assert") return Assert(arg);
  return Fail("unknown step '" + verb + "'");
}

bool Runner::Run(std::vector<std::string>* failures) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path_);
  } catch (const YAML::Exception& e) {
    failures->push_back("cannot parse " + path_ + ": " + e.what());
    return false;
  }
  dbPath_ = (fs::temp_directory_path() / ("tbgwaf_integ_" + std::to_string(::getpid()) + "_" +
                                           fs::path(path_).stem().string() + ".db")).string();
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((dbPath_ + suffix).c_str());
  if (root["round_limit"]) roundLimit_ = root["round_limit"].as<int>();
  try {
    for (const YAML::Node& step : root["steps"]) {
      const int64_t began = NowMs();
      hooks_->OnStepBegin(step_, step);
      const bool ok = Step(step) && failures_.empty();
      hooks_->OnStepEnd(step_, step, ok);
      if (std::getenv("INTEG_TRACE")) {
        std::fprintf(stderr, "step %d (%lld ms): %s\n", step_ + 1,
                     static_cast<long long>(NowMs() - began), YAML::Dump(step).c_str());
      }
      if (!ok || !failures_.empty()) break;
      ++step_;
    }
  } catch (const YAML::Exception& e) {
    Fail(std::string("bad step: ") + e.what());
  }
  *failures = failures_;
  return failures_.empty();
}


std::vector<std::string> ListScenarios(const std::string& dir) {
  std::vector<std::string> files;
  if (fs::is_directory(dir)) {
    for (const auto& entry : fs::directory_iterator(dir)) {
      if (entry.is_regular_file() && entry.path().extension() == ".yaml") {
        files.push_back(entry.path().string());
      }
    }
  }
  std::sort(files.begin(), files.end());
  return files;
}

namespace {

std::string Join(const std::vector<std::string>& v, const char* sep = ", ") {
  std::string out;
  for (size_t i = 0; i < v.size(); ++i) out += (i ? sep : "") + v[i];
  return out;
}

std::string Scalar(const YAML::Node& n) {
  if (n.IsScalar()) return n.as<std::string>();
  return YAML::Dump(n);
}

}  // namespace

StepText DescribeStep(const YAML::Node& step) {
  StepText t;
  if (!step.IsMap() || step.size() != 1) {
    t.kind = "when";
    t.text = YAML::Dump(step);
    return t;
  }
  const std::string verb = step.begin()->first.as<std::string>();
  const YAML::Node arg = step.begin()->second;
  auto appOf = [&](const char* key = "app") {
    if (arg.IsMap() && arg[key]) t.apps.push_back(arg[key].as<std::string>());
  };
  if (verb == "server") {
    const std::string what = Scalar(arg);
    t.kind = what == "start" ? "given" : "when";
    if (what == "start") t.text = "The server starts";
    else if (what == "stop") t.text = "The server stops";
    else if (what == "restart") t.text = "The server restarts (SIGTERM, then start)";
    else if (what == "crash") t.text = "The server is killed (SIGKILL) and started again";
    else t.text = "Server: " + what;
  } else if (verb == "app") {
    t.kind = "given";
    for (const YAML::Node& n : arg) t.apps.push_back(n.as<std::string>());
    t.text = t.apps.size() == 1 ? "Opens the app" : "Open the app";
  } else if (verb == "click") {
    t.kind = "when";
    appOf();
    t.text = "Click \"" + arg["button"].as<std::string>() + "\"";
    if (arg["row"]) t.text += " on row " + std::to_string(arg["row"].as<int>() + 1);
  } else if (verb == "type_room_code") {
    t.kind = "when";
    appOf();
    t.text = "Type " + arg["from"].as<std::string>() + "'s room code";
  } else if (verb == "round") {
    t.kind = "when";
    for (const YAML::Node& n : arg["apps"]) t.apps.push_back(n.as<std::string>());
    const int count = arg["count"] ? arg["count"].as<int>() : 1;
    t.text = count == 1 ? "Make a move, commit, watch the round"
                        : "Play " + std::to_string(count) + " rounds (make a move, commit, watch)";
  } else if (verb == "plan" || verb == "commit") {
    t.kind = "when";
    t.apps.push_back(Scalar(arg));
    t.text = verb == "plan" ? "Make a move" : "Make a move and commit";
  } else if (verb == "reload") {
    t.kind = "when";
    t.apps.push_back(Scalar(arg));
    t.text = "Reload the page (the socket drops, back to the splash)";
  } else if (verb == "download_log") {
    t.kind = "when";
    appOf();
    t.text = "Click \"Download log\"";
    if (arg["row"]) t.text += " on row " + std::to_string(arg["row"].as<int>() + 1);
    if (arg["game_of"]) t.text += " for " + arg["game_of"].as<std::string>() + "'s game";
  } else if (verb == "settle") {
    t.kind = "when";
    t.text = "Wait for the network to settle";
  } else if (verb == "squad") {
    t.kind = "when";
    appOf();
    const std::string id = arg["weapon"] ? arg["weapon"].as<std::string>() : "";
    const auto weapon = ParseWeaponId(id);
    t.text = "Pick " + std::string(weapon ? WeaponLabel(*weapon) : id.c_str()) + " for figure " +
             (arg["figure"] ? arg["figure"].as<std::string>() : "?") + " (autosaved)";
  } else if (verb == "snapshot") {
    t.kind = "then";
    appOf();
    t.text = "Remember the visible state as \"" + arg["name"].as<std::string>() + "\"";
  } else if (verb == "screenshot") {
    t.kind = "then";
    appOf();
    t.text = "Screenshot \"" + arg["name"].as<std::string>() + "\" matches its golden";
  } else if (verb == "assert") {
    t.kind = "then";
    appOf();
    std::vector<std::string> checks;
    for (const auto& kv : arg) {
      const std::string key = kv.first.as<std::string>();
      const std::string value = Scalar(kv.second);
      if (key == "app") continue;
      const bool yes = value == "true";
      if (key == "self_ready") checks.push_back(yes ? "committed" : "not committed");
      else if (key == "peer_ready") checks.push_back(yes ? "opponent committed" : "opponent not committed");
      else if (key == "peer_away") checks.push_back(yes ? "opponent away" : "opponent present");
      else if (key == "game_over") checks.push_back(yes ? "game over" : "game not over");
      else if (key == "has_reveal") checks.push_back(yes ? "full reveal received" : "no reveal");
      else if (key == "same_as") checks.push_back("same as \"" + value + "\"");
      else if (key == "game_id_differs_from") checks.push_back("a different game than " + value + "'s");
      else if (key == "games_total") checks.push_back("My games lists " + value);
      else if (key == "thumbnails_rendered") checks.push_back(value + " thumbnails drawn so far");
      else if (key == "bundle_server") checks.push_back(yes ? "the log has the server's half" : "the log is client-only");
      else if (key == "bundle_server_missing") checks.push_back("the log says why: " + value);
      else if (key == "bundle_game") checks.push_back("the log is for " + value + "'s game");
      else if (key == "bundle_rounds") checks.push_back("the log records " + value + " rounds");
      else if (key == "bundle_replays") checks.push_back(yes ? "the log replays cleanly" : "the log replay flags a desync");
      else if (key.rfind("games_", 0) == 0) checks.push_back(value + " " + key.substr(6));
      else checks.push_back(key + " is " + value);
    }
    t.text = Join(checks);
    if (!t.text.empty()) t.text[0] = static_cast<char>(std::toupper(static_cast<unsigned char>(t.text[0])));
  } else {
    t.kind = "when";
    t.text = verb + ": " + Scalar(arg);
  }
  return t;
}

}  // namespace tactics::testing::integration
