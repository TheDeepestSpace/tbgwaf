#pragma once

// Test rig shared by the networked scenario tests and the visual runner's
// --server mode: spawns the test-control tbgwaf server, and drives one
// headless client per team (GameLogic mirror + net::RemoteClient over a
// native WebSocket) through it.

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include <poll.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "WsClient.h"
#include "game/GameLogic.h"
#include "net/Json.h"
#include "net/Protocol.h"
#include "net/RemoteClient.h"
#include "scenario/Scenario.h"

namespace tactics::testing {

using net::Json;
using scenario::Scenario;

inline constexpr int kWaitMs = 10000;

inline int64_t NowMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

// ---- Server process ----

struct ServerProcess {
  pid_t pid = -1;
  uint16_t gamePort = 0;
  uint16_t controlPort = 0;
  // Server stdout/stderr go to this file (not a pipe nobody reads after the
  // banner), so a failure can quote the server's own log (Server.cpp logs
  // every connection close with its reason, e.g. idle-timeout).
  std::string logPath;
  // Set once the process is known to have exited (see Liveness()).
  int exitStatus = -1;

  // `extraArgs` are appended to the command line (e.g. {"--db", path}).
  bool Start(const std::string& binary, std::string* error,
             const std::vector<std::string>& extraArgs = {}, int waitMs = kWaitMs) {
    gamePort = controlPort = 0;
    exitStatus = -1;
    RemoveLog();  // A restart: drop the previous run's log.
    char tmpl[] = "/tmp/tbgwaf_server_testctl.XXXXXX";
    const int logFd = mkstemp(tmpl);
    if (logFd < 0) {
      *error = "could not create the server log file";
      return false;
    }
    logPath = tmpl;
    pid = fork();
    if (pid == 0) {
      dup2(logFd, STDOUT_FILENO);
      dup2(logFd, STDERR_FILENO);
      close(logFd);
      // Scenario scripts are bursty; lift the per-connection message cap.
      std::vector<std::string> args = {binary, "--port", "0", "--control-port", "0",
                                       "--rate-limit", "100000"};
      args.insert(args.end(), extraArgs.begin(), extraArgs.end());
      std::vector<char*> argv;
      for (std::string& a : args) argv.push_back(a.data());
      argv.push_back(nullptr);
      execv(binary.c_str(), argv.data());
      _exit(127);
    }
    close(logFd);
    // Wait for the startup banner: "...listening on A:PORT" then "...control tap on A:PORT".
    const int64_t deadline = NowMs() + waitMs;
    while ((gamePort == 0 || controlPort == 0) && NowMs() < deadline) {
      const std::string text = ReadLog();
      auto portAfter = [&](const char* marker) -> uint16_t {
        const size_t at = text.find(marker);
        if (at == std::string::npos) return 0;
        const size_t colon = text.find(':', at);
        const size_t eol = text.find('\n', at);
        if (colon == std::string::npos || eol == std::string::npos) return 0;
        return static_cast<uint16_t>(std::atoi(text.c_str() + colon + 1));
      };
      gamePort = portAfter("listening on");
      controlPort = portAfter("control tap on");
      if ((gamePort == 0 || controlPort == 0) && !Alive()) break;
      if (gamePort == 0 || controlPort == 0) usleep(20000);
    }
    if (gamePort == 0 || controlPort == 0) {
      *error = "server did not report its ports (is it the test-control build?)" + LogTail();
      Stop();
      return false;
    }
    return true;
  }

  // SIGKILL: no shutdown path runs (a crash).
  void Crash() {
    if (pid <= 0) return;
    kill(pid, SIGKILL);
    int status = 0;
    waitpid(pid, &status, 0);
    exitStatus = status;
    pid = -1;
  }

  std::string ReadLog() const {
    std::string text;
    if (FILE* f = std::fopen(logPath.c_str(), "rb")) {
      char buf[4096];
      size_t n;
      while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) text.append(buf, n);
      std::fclose(f);
    }
    return text;
  }

  // Last `lines` lines of the server log, formatted for a failure message.
  std::string LogTail(int lines = 12) const {
    const std::string text = ReadLog();
    if (text.empty()) return "";
    size_t at = text.size();
    if (at > 0 && text[at - 1] == '\n') --at;
    for (int i = 0; i < lines && at != std::string::npos && at > 0; ++i) at = text.rfind('\n', at - 1);
    const size_t from = at == std::string::npos ? 0 : at + 1;
    std::string tail = text.substr(from);
    while (!tail.empty() && tail.back() == '\n') tail.pop_back();
    std::string out = "\n    server log tail:";
    size_t pos = 0;
    while (pos <= tail.size()) {
      const size_t eol = tail.find('\n', pos);
      out += "\n      | " + tail.substr(pos, eol == std::string::npos ? std::string::npos : eol - pos);
      if (eol == std::string::npos) break;
      pos = eol + 1;
    }
    return out;
  }

  bool Alive() {
    if (pid <= 0) return false;
    int status = 0;
    const pid_t r = waitpid(pid, &status, WNOHANG);
    if (r == pid) {
      exitStatus = status;
      pid = -1;
      return false;
    }
    return r == 0;
  }

  // "alive (pid N)" / "exited with status S" / "killed by signal S".
  std::string Liveness() {
    const pid_t was = pid;
    if (Alive()) return "alive (pid " + std::to_string(was) + ")";
    if (exitStatus < 0) return "not running";
    if (WIFSIGNALED(exitStatus)) return "killed by signal " + std::to_string(WTERMSIG(exitStatus));
    return "exited with status " + std::to_string(WEXITSTATUS(exitStatus));
  }

  void Stop() {
    if (pid > 0) {
      kill(pid, SIGTERM);
      int status = 0;
      waitpid(pid, &status, 0);
      pid = -1;
    }
    RemoveLog();
  }

  void RemoveLog() {
    if (!logPath.empty() && !std::getenv("TBGWAF_KEEP_SERVER_LOG")) unlink(logPath.c_str());
  }
};

// One control-tap request expecting an {"ok": true} reply.
inline bool ControlOk(WsClient& control, const Json& request, std::string* error) {
  control.Send(request.Dump());
  std::vector<std::string> reply;
  const int64_t deadline = NowMs() + kWaitMs;
  while (reply.empty() && NowMs() < deadline) control.Poll(20, &reply);
  Json parsed;
  if (reply.empty() || !Json::Parse(reply.front(), &parsed) || !parsed["ok"].AsBool()) {
    *error = request["t"].AsString() + " failed: " +
             (reply.empty() ? std::string("no reply") : reply.front());
    return false;
  }
  return true;
}

// Debug-bomb scenario step over the control tap (issue #350): place, then
// detonate now or arm for `bombAt` seconds into the next round.
inline bool ControlBomb(WsClient& control, const std::string& room,
                        const scenario::ScenarioAction& action, std::string* error) {
  Json place;
  place.Set("t", "place_bomb");
  place.Set("room", room);
  Json pos{Json::Array{}};
  pos.Push(Json(static_cast<double>(action.destination.x)));
  pos.Push(Json(static_cast<double>(action.destination.y)));
  pos.Push(Json(static_cast<double>(action.destination.z)));
  place.Set("pos", std::move(pos));
  place.Set("radius", Json(static_cast<double>(action.bombRadius)));
  place.Set("impulse", Json(static_cast<double>(action.bombImpulse)));
  if (!ControlOk(control, place, error)) return false;
  Json detonate;
  detonate.Set("t", "detonate_bomb");
  detonate.Set("room", room);
  if (action.bombAt) detonate.Set("at", Json(static_cast<double>(*action.bombAt)));
  return ControlOk(control, detonate, error);
}

// Loads `scenario`'s scene into a fresh `room` over the control tap.
inline bool LoadRoom(WsClient& control, const Scenario& scenario, const std::string& room,
                     std::string* error) {
  Json load;
  load.Set("t", "load_scenario");
  load.Set("room", room);
  load.Set("scene", scenario.sceneSpec);
  load.Set("friendly_fire", Json(scenario.friendlyFire));
  load.Set("figure_overlap", Json(scenario.rejectFigureOverlap));
  if (!scenario.shotRolls.empty()) {
    Json rolls{Json::Array{}};
    for (float r : scenario.shotRolls) rolls.Push(Json(static_cast<double>(r)));
    load.Set("shot_rolls", std::move(rolls));
  }
  control.Send(load.Dump());
  std::vector<std::string> reply;
  const int64_t deadline = NowMs() + kWaitMs;
  while (reply.empty() && NowMs() < deadline) control.Poll(20, &reply);
  Json parsed;
  if (reply.empty() || !Json::Parse(reply.front(), &parsed) || !parsed["ok"].AsBool()) {
    *error = "load_scenario failed: " + (reply.empty() ? std::string("no reply") : reply.front());
    return false;
  }
  return true;
}

// ---- One headless team client ----

struct Player {
  Team team;
  GameLogic game;
  net::RemoteClient client;
  WsClient ws;
  int barrierSeq = 0;
  bool barrierAcked = false, barrierDone = false;

  Player(Team t, const Scene& scene, const std::string& room)
      : team(t), game(scene), client(&game, room) {}
};

class Rig {
 public:
  Rig(uint16_t gamePort, WsClient* control, ServerProcess* server = nullptr)
      : gamePort_(gamePort), control_(control), server_(server) {}

  std::vector<std::string> failures;

  bool Join(const Scenario& scenario, const std::string& room) {
    for (Team team : {Team::Blue, Team::Red}) {
      players_[static_cast<int>(team)] = std::make_unique<Player>(team, scenario.scene, room);
      Player& p = *players_[static_cast<int>(team)];
      std::string error;
      if (!p.ws.Connect(gamePort_, &error)) return Fail("connect: " + error);
      p.client.OnOpen();
      SendOutgoing(p);
      const auto want = team == Team::Blue ? net::RemoteClient::Status::Waiting
                                           : net::RemoteClient::Status::Playing;
      if (!PumpUntil([&] { return p.client.status() == want; })) {
        return Fail(std::string(net::TeamName(team)) + " client never reached expected status: " +
                    p.client.StatusText());
      }
    }
    return PumpUntil([&] { return Blue().client.status() == net::RemoteClient::Status::Playing; }) &&
           Barrier(Blue()) && Barrier(Red());
  }

  Player& Blue() { return *players_[0]; }
  Player& Red() { return *players_[1]; }
  Player& For(Team t) { return *players_[static_cast<int>(t)]; }

  bool Fail(const std::string& why) {
    failures.push_back(why);
    return false;
  }

  // Receives everything pending on both clients (waits up to `ms` for any).
  void Pump(int ms) {
    for (auto& p : players_) {
      if (!p) continue;
      std::vector<std::string> messages;
      if (!p->ws.Poll(ms, &messages) && p->client.status() != net::RemoteClient::Status::Disconnected) {
        p->client.OnClose();
      }
      for (const std::string& text : messages) Dispatch(*p, text);
      ms = 0;  // Only block on the first socket.
    }
  }

  template <typename Pred>
  bool PumpUntil(Pred done) {
    const int64_t deadline = NowMs() + kWaitMs;
    while (!done()) {
      if (NowMs() > deadline) return false;
      Pump(5);
    }
    return true;
  }

  // Keeps every connection serviced (pings answered, messages held for the
  // next Pump) while the caller is busy without pumping, e.g. rendering a
  // video frame. Call it at least every few seconds of such work: the server
  // pings an idle connection at idleTimeoutMs/2 and drops it at idleTimeoutMs
  // (60 s by default), which used to cut long rendered rounds short with
  // "blue barrier timed out" (issue #449).
  void KeepAlive() {
    for (auto& p : players_) {
      if (p) p->ws.KeepAlive();
    }
    if (control_) control_->KeepAlive();
  }

  void SendOutgoing(Player& p) {
    for (const std::string& frame : p.client.TakeOutgoing()) p.ws.Send(frame);
  }

  // Ships any plan changes the client's mirror holds, then waits until the
  // server has processed them: a no-op `reaction` (one own figure's current
  // reactions) is acked, and answered with the authoritative `plans`, strictly
  // after everything sent before it on the same connection.
  bool Sync(Player& p) {
    p.client.Update(0.0f);
    SendOutgoing(p);
    return Barrier(p);
  }

  bool Barrier(Player& p) {
    net::Action ping;
    ping.kind = net::ActionKind::Reaction;
    // Any own figure will do (a dead one is nacked, which still answers
    // with `plans`); prefer a living one so the no-op is applied.
    for (const tactics::Unit& u : p.game.GetScene().units) {
      if (u.team != p.team || (ping.unit >= 0 && !u.alive)) continue;
      ping.unit = u.id;
      if (u.alive) break;
    }
    ping.reactions = p.game.ReactionsOf(ping.unit);
    ping.seq = 1000000 + (++p.barrierSeq);
    p.barrierAcked = p.barrierDone = false;
    const int64_t sentMs = NowMs();
    p.ws.Send(net::EncodeAction(ping).Dump());
    // A closed connection can never complete the barrier: report it at once
    // instead of after the full wait.
    if (!PumpUntil([&] { return p.barrierDone || !p.ws.open(); }) || !p.barrierDone) {
      return Fail(std::string(net::TeamName(p.team)) + " barrier timed out (server stopped answering?)" +
                  Diagnostics(sentMs));
    }
    const int64_t took = NowMs() - sentMs;
    ++barrierCount;
    barrierTotalMs += took;
    barrierMaxMs = std::max(barrierMaxMs, took);
    return true;
  }

  // Successful barrier round trips of this rig (for the timeout diagnostics).
  int barrierCount = 0;
  int64_t barrierTotalMs = 0, barrierMaxMs = 0;

  // Why a barrier may have timed out: connection state per client, time since
  // its last byte, last message, server liveness and log tail, and how long
  // the successful barriers took.
  std::string Diagnostics(int64_t barrierSentMs) {
    const int64_t now = NowMs();
    std::string out;
    for (auto& p : players_) {
      if (!p) continue;
      const WsClient& ws = p->ws;
      out += "\n    " + std::string(net::TeamName(p->team)) + ": connection " +
             (ws.open() ? "open" : "closed" + (ws.closeInfo().empty() ? "" : " (" + ws.closeInfo() + ")")) +
             ", last byte " + std::to_string(now - ws.lastRecvMs()) + " ms ago, status " +
             p->client.StatusText() + ", acked=" + (p->barrierAcked ? "yes" : "no") +
             ", last message: " + ws.lastMessage().substr(0, 120);
    }
    out += "\n    barrier waited " + std::to_string(now - barrierSentMs) + " ms; " +
           std::to_string(barrierCount) + " earlier barrier(s) took avg " +
           std::to_string(barrierCount ? barrierTotalMs / barrierCount : 0) + " ms, max " +
           std::to_string(barrierMaxMs) + " ms";
    if (server_) out += "\n    server: " + server_->Liveness() + server_->LogTail();
    return out;
  }

  bool Commit() {
    for (Player* p : {&Blue(), &Red()}) {
      if (!p->game.CanCommitRound()) {
        return Fail("cannot commit: not every living figure (on both teams) has a plan yet");
      }
    }
    Blue().client.RequestCommit();
    SendOutgoing(Blue());
    if (!Barrier(Blue())) return false;
    Red().client.RequestCommit();
    SendOutgoing(Red());
    // Red's commit runs the round; its barrier is acked after the round
    // messages, then blue's (a separate connection) after the same.
    return Barrier(Red()) && Barrier(Blue()) && PlayOut();
  }

  // Advances both mirrors' round playback to the end, as the frame loop would.
  // `playDt` is the step (seconds); `onFrame`, if set, fires after each step
  // (the visual runner renders a video frame there).
  float playDt = 0.1f;
  std::function<void()> onFrame;
  // Optional tap on every server message a client receives (before the
  // client handles it); the beta-tester tool turns these into events.
  std::function<void(Team, const std::string&)> onMessage;
  // Iteration cap on a round's playback. The visual runner lowers it: with
  // onFrame rendering each iteration under software GL, a playback that never
  // finishes (e.g. after a dropped connection) would otherwise grind through
  // 40000 rendered frames -- the 35-40 minute hangs of issue #474.
  int maxPlayoutFrames = 40000;
  bool PlayOut() {
    for (int i = 0; i < maxPlayoutFrames; ++i) {
      if (!Blue().client.playingBack() && !Red().client.playingBack()) return true;
      // Service both sockets every frame, as the live app's loop does: pings
      // get answered (the server drops connections silent for 60 s, issue
      // #474) and a mid-playback disconnect is noticed here instead of after
      // thousands of rendered frames.
      Pump(0);
      for (Player* p : {&Blue(), &Red()}) {
        if (!p->ws.open()) {
          return Fail(std::string(net::TeamName(p->team)) +
                      " connection closed during round playback");
        }
        p->client.Update(playDt);
        p->game.UpdateSightingMemory(playDt);
      }
      if (onFrame) onFrame();
      KeepAlive();
    }
    return Fail("round playback never finished");
  }

  bool NewMatch() {
    if (Blue().game.Mode() != InputMode::GameOver) {
      return Fail("new_game is only valid after game over in the networked runner");
    }
    Blue().client.RequestNewMatch();
    SendOutgoing(Blue());
    if (!Barrier(Blue()) || !Barrier(Red())) return false;
    for (Player* p : {&Blue(), &Red()}) {
      p->client.ConsumeMatchStarted();
      p->game.UpdateSightingMemory(0.0f);
    }
    return true;
  }

  // Server-side ground truth for the room (control tap).
  bool DumpState(const std::string& room, Json* dump) {
    Json request;
    request.Set("t", "dump_state");
    request.Set("room", room);
    control_->Send(request.Dump());
    const int64_t deadline = NowMs() + kWaitMs;
    std::vector<std::string> messages;
    while (NowMs() < deadline) {
      if (!control_->Poll(20, &messages)) return Fail("control tap closed");
      if (!messages.empty()) {
        if (!Json::Parse(messages.front(), dump) || (*dump)["t"].AsString() != "state_dump") {
          return Fail("dump_state failed: " + messages.front());
        }
        return true;
      }
    }
    return Fail("dump_state timed out");
  }

 private:
  void Dispatch(Player& p, const std::string& text) {
    // NETDBG=1 traces every server message a client receives.
    if (std::getenv("NETDBG")) std::fprintf(stderr, "[%s] %.300s\n", net::TeamName(p.team), text.c_str());
    if (onMessage) onMessage(p.team, text);
    Json m;
    if (Json::Parse(text, &m)) {
      const std::string& type = m["t"].AsString();
      const int seq = static_cast<int>(m["seq"].AsNumber(0));
      const bool isBarrier = type == "ack" && seq == 1000000 + p.barrierSeq;
      if (type == "ack" && !m["ok"].AsBool(true) && !isBarrier) {
        Fail(std::string("server rejected ") + net::TeamName(p.team) + "'s action: " + m["error"].AsString());
      }
      if (type == "error") Fail(std::string("server error to ") + net::TeamName(p.team) + ": " + m["error"].AsString());
      if (isBarrier) p.barrierAcked = true;
      else if (type == "plans" && p.barrierAcked) p.barrierDone = true;
    }
    p.client.OnMessage(text);
  }

  uint16_t gamePort_;
  WsClient* control_;
  ServerProcess* server_;
  std::unique_ptr<Player> players_[2];
};


}  // namespace tactics::testing
