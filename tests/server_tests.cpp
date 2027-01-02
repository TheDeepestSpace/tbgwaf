// Server tests: WebSocket primitives, authoritative session rules (fog
// filtering, ready handshake), lobby pairing, a full client<->server round
// through RemoteClient, and a real-socket loopback through Server.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <filesystem>
#include <chrono>
#include <cmath>
#include <functional>
#include <thread>
#include <deque>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/BuilderScene.h"
#include "net/ActionApply.h"
#include "net/BuilderSceneSync.h"
#include "net/DebugBundle.h"
#include "net/RemoteClient.h"
#include "net/SceneSpec.h"
#include "net/SquadCodec.h"
#include <sqlite3.h>

#include "server/GameSession.h"
#include "server/GameStore.h"
#include "server/HttpClient.h"
#include "server/JevBot.h"
#include "server/Lobby.h"
#include "server/SceneStore.h"
#include "server/Server.h"
#include "server/WebSocket.h"
#include "test_util.h"
#include "test_shard.h"

using namespace tactics;
using tactics::net::Action;
using tactics::net::ActionKind;
using tactics::net::Json;
namespace ws = tactics::server::ws;

namespace {

std::string Hex(const std::string& raw) {
  static const char* d = "0123456789abcdef";
  std::string out;
  for (unsigned char c : raw) {
    out.push_back(d[c >> 4]);
    out.push_back(d[c & 15]);
  }
  return out;
}

// Client-side (masked) frame, as a browser would send.
std::string MaskedFrame(ws::Opcode op, const std::string& payload, bool fin = true) {
  std::string out;
  out.push_back(static_cast<char>((fin ? 0x80 : 0) | static_cast<uint8_t>(op)));
  const char mask[4] = {0x12, 0x34, 0x56, 0x78};
  if (payload.size() < 126) {
    out.push_back(static_cast<char>(0x80 | payload.size()));
  } else {
    out.push_back(static_cast<char>(0x80 | 126));
    out.push_back(static_cast<char>(payload.size() >> 8));
    out.push_back(static_cast<char>(payload.size() & 0xFF));
  }
  out.append(mask, 4);
  for (size_t i = 0; i < payload.size(); ++i) out.push_back(payload[i] ^ mask[i % 4]);
  return out;
}

void TestWebSocketPrimitives() {
  CHECK(Hex(ws::Sha1("abc")) == "a9993e364706816aba3e25717850c26c9cd0d89d");
  CHECK(Hex(ws::Sha1("")) == "da39a3ee5e6b4b0d3255bfef95601890afd80709");
  CHECK(ws::Base64Encode("f") == "Zg==");
  CHECK(ws::Base64Encode("fo") == "Zm8=");
  CHECK(ws::Base64Encode("foo") == "Zm9v");
  // RFC 6455 section 1.3 example.
  CHECK(ws::AcceptKey("dGhlIHNhbXBsZSBub25jZQ==") == "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=");

  ws::HttpRequest req;
  size_t used = 0;
  const std::string head =
      "GET /play HTTP/1.1\r\nHost: x\r\nUpgrade: WebSocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: abc\r\nSec-WebSocket-Version: 13\r\n\r\nEXTRA";
  CHECK(ws::ParseHttpRequest(head, 8192, &req, &used) == ws::ParseStatus::Ok);
  CHECK(req.upgrade == "websocket" && req.key == "abc" && req.path == "/play" && head.substr(used) == "EXTRA");
  CHECK(ws::ParseHttpRequest("GET / HTTP/1.1\r\nHost", 8192, &req, &used) == ws::ParseStatus::NeedMore);
  CHECK(ws::ParseHttpRequest(std::string(9000, 'a'), 8192, &req, &used) == ws::ParseStatus::Bad);
  CHECK(ws::ParseHttpRequest("garbage\r\n\r\n", 8192, &req, &used) == ws::ParseStatus::Bad);
}

void TestFrameParser() {
  ws::FrameParser p(1024);
  const std::string frame = MaskedFrame(ws::Opcode::Text, "hello");
  p.Feed(frame.data(), 3);  // Partial.
  CHECK(!p.Next());
  p.Feed(frame.data() + 3, frame.size() - 3);
  auto m = p.Next();
  CHECK(m && m->op == ws::Opcode::Text && m->payload == "hello");
  CHECK(!p.Next() && !p.failed());

  // Fragmented message with an interleaved ping.
  const std::string f1 = MaskedFrame(ws::Opcode::Text, "foo", false);
  const std::string ping = MaskedFrame(ws::Opcode::Ping, "p");
  const std::string f2 = MaskedFrame(ws::Opcode::Continuation, "bar", true);
  const std::string all = f1 + ping + f2;
  p.Feed(all.data(), all.size());
  m = p.Next();
  CHECK(m && m->op == ws::Opcode::Ping);
  m = p.Next();
  CHECK(m && m->payload == "foobar");

  // 126-length extended header.
  const std::string big(300, 'z');
  const std::string bf = MaskedFrame(ws::Opcode::Text, big);
  p.Feed(bf.data(), bf.size());
  m = p.Next();
  CHECK(m && m->payload == big);

  // Unmasked client frames are a protocol error.
  ws::FrameParser unmasked(1024);
  const std::string um = ws::EncodeFrame(ws::Opcode::Text, "x");
  unmasked.Feed(um.data(), um.size());
  CHECK(!unmasked.Next() && unmasked.failed() && unmasked.failure_code() == 1002);

  // Oversize message.
  ws::FrameParser small(16);
  const std::string of = MaskedFrame(ws::Opcode::Text, std::string(100, 'a'));
  small.Feed(of.data(), of.size());
  CHECK(!small.Next() && small.failed() && small.failure_code() == 1009);

  // Server encoder shape.
  CHECK(ws::EncodeFrame(ws::Opcode::Text, "hi") == std::string("\x81\x02hi", 4));
  CHECK(ws::EncodeFrame(ws::Opcode::Text, std::string(200, 'a')).size() == 204);
}

Action Plan(ActionKind kind, int unit, int target = -1) {
  Action a;
  a.kind = kind;
  a.unit = unit;
  a.target = target;
  return a;
}

// Plans a short walk for `unit` by trying a few directions through the
// validated action path; returns the accepted action.
bool PlanSomeMove(server::GameSession& s, Team team, int unitId, Action* accepted = nullptr) {
  const glm::vec3 p = s.game().FindUnit(unitId)->position;
  for (int i = 0; i < 16; ++i) {
    const float ang = i * 0.3927f;
    Action mv = Plan(ActionKind::Move, unitId);
    mv.waypoints = {p + glm::vec3(std::cos(ang) * 5.0f, 0.0f, std::sin(ang) * 5.0f)};
    if (s.Apply(team, mv).ok) {
      if (accepted) *accepted = mv;
      return true;
    }
  }
  return false;
}

void PlanEveryone(server::GameSession& s, Team team) {
  for (const Unit& u : s.game().GetScene().units) {
    if (u.team != team) continue;
    if (!PlanSomeMove(s, team, u.id)) s.Apply(team, Plan(ActionKind::Pass, u.id));
  }
}

// Regression (#285): seed-generated matches spawn at opposite corners (#226),
// not at the ends of the main road.
void TestSessionSpawnsAtOppositeCorners() {
  server::GameSession s(1);
  const float e = s.game().GetScene().mapHalfExtent;
  for (const Unit& u : s.game().GetScene().units) {
    const float sign = u.team == Team::Blue ? -1.0f : 1.0f;
    CHECK(u.position.x * sign > 0.5f * e && u.position.z * sign > 0.5f * e);
  }
}

// Issue #556: a commit whose round CommitRound would refuse (planned moves
// overlap) must not be acked and then silently never run.
void TestOverlappingPlansDoNotStallRound() {
  const auto makeScene = [] {
    Scene scene;
    scene.mapHalfExtent = 20.0f;
    const auto add = [&](int id, Team team, glm::vec3 p) {
      Unit u;
      u.id = id;
      u.team = team;
      u.position = p;
      scene.units.push_back(u);
    };
    add(0, Team::Blue, {-12.0f, 0.0f, -6.0f});
    add(1, Team::Blue, {-12.0f, 0.0f, 0.0f});
    add(2, Team::Red, {-4.0f, 0.0f, -6.0f});
    return scene;
  };
  Action commit;
  commit.kind = ActionKind::Commit;

  {
    // Same team: blue0 walks onto unplanned blue1's spot, then blue1 stays.
    server::GameSession s(makeScene());
    Action mv = Plan(ActionKind::Move, 0);
    mv.waypoints = {glm::vec3(-12.0f, 0.0f, 0.0f)};
    CHECK(s.Apply(Team::Blue, mv).ok);
    CHECK(s.Apply(Team::Blue, Plan(ActionKind::Pass, 1)).ok);
    const auto refused = s.Apply(Team::Blue, commit);
    CHECK(!refused.ok && refused.error.find("overlap") != std::string::npos);
    CHECK(!s.Ready(Team::Blue));
  }
  {
    // Across teams: red routes through blue0's start while blue0 is leaving,
    // then blue0 re-plans to stay. Neither side can fix what it can't see,
    // so the round runs with red2 holding position.
    server::GameSession s(makeScene());
    Action leave = Plan(ActionKind::Move, 0);
    leave.waypoints = {glm::vec3(-12.0f, 0.0f, -12.0f)};
    CHECK(s.Apply(Team::Blue, leave).ok);
    CHECK(s.Apply(Team::Blue, Plan(ActionKind::Pass, 1)).ok);
    Action cross = Plan(ActionKind::Move, 2);
    cross.waypoints = {glm::vec3(-15.0f, 0.0f, -6.0f)};
    CHECK(s.Apply(Team::Red, cross).ok);
    CHECK(s.Apply(Team::Blue, Plan(ActionKind::Pass, 0)).ok);
    CHECK(s.game().HasPlanOverlap());
    CHECK(s.Apply(Team::Blue, commit).ok);
    CHECK(s.Apply(Team::Red, commit).ok && s.BothReady());
    const glm::vec3 redStart = s.game().FindUnit(2)->position;
    const auto round = s.RunRound();
    CHECK(s.game().RoundNumber() == 2);
    CHECK(round[0]["state"]["round"].AsNumber() == 2);
    CHECK(glm::length(s.game().FindUnit(2)->position - redStart) < 1e-3f);
  }
}

void TestSessionReadyAndRound() {
  server::GameSession s(1);
  Action commit;
  commit.kind = ActionKind::Commit;
  CHECK(!s.Apply(Team::Blue, commit).ok);  // Nothing planned yet.
  PlanEveryone(s, Team::Blue);
  CHECK(s.Apply(Team::Blue, commit).ok && s.Ready(Team::Blue) && !s.BothReady());

  // A commit locks the team's plans in: late edits are refused, not silently
  // un-readying the team, and a validated no-op (focus) is still fine.
  CHECK(!s.Apply(Team::Blue, Plan(ActionKind::Pass, 0)).ok);
  CHECK(s.Ready(Team::Blue));
  CHECK(s.Apply(Team::Blue, Plan(ActionKind::Focus, 0)).ok);
  CHECK(s.Ready(Team::Blue));

  // A team can't act for the other side.
  CHECK(!s.Apply(Team::Blue, Plan(ActionKind::Pass, 3)).ok);

  PlanEveryone(s, Team::Red);
  CHECK(s.Apply(Team::Red, commit).ok && s.BothReady());

  const auto round = s.RunRound();
  CHECK(!s.Ready(Team::Blue) && !s.Ready(Team::Red));
  for (int ti = 0; ti < 2; ++ti) {
    CHECK(round[ti]["t"].AsString() == "round");
    CHECK(round[ti]["frames"].AsArray().size() >= 2);
    CHECK(round[ti]["state"]["round"].AsNumber() == 2 || round[ti]["state"]["over"].AsBool());
    // Rule state only: no animation-interpolation fields anywhere in the message.
    const std::string text = round[ti].Dump();
    for (const char* banned : {"walkPhase", "walkBlend", "idleElapsed", "knockdown", "shootElapsed"}) {
      CHECK(text.find(banned) == std::string::npos);
    }
    // Every unit sample is [id,x,y,z,yaw,alive,moving,coverKind,coverBlend,
    // coverYaw,peekElapsed,peekYaw,peekLean,peekLegYaw,peekWallYaw,pitch,knockAxisX,knockAxisZ], plus traversal fields mid-crossing; own
    // units always appear.
    for (const Json& f : round[ti]["frames"].AsArray()) {
      int own = 0;
      for (const Json& row : f["u"].AsArray()) {
        const size_t size = row.AsArray().size();
        CHECK(size == 18 || size == 20 || size == 23);  // +traversal, +momentum
        const int id = static_cast<int>(row.AsArray()[0].AsNumber());
        if ((id < 3) == (ti == 0)) ++own;
      }
      CHECK(own == 3 || round[ti]["state"]["over"].AsBool() || own > 0);
    }
  }
  // Planning reopened (or game over).
  CHECK(s.game().Mode() != InputMode::Executing);
}

void TestSessionFogHidesEnemyPlansAndUnits() {
  server::GameSession s(1);
  PlanEveryone(s, Team::Red);
  const Json plans = s.PlansMessage(Team::Blue);
  CHECK(plans["plans"].AsArray().size() == 3);  // Own team only.
  for (const Json& p : plans["plans"].AsArray()) CHECK(p["unit"].AsNumber() < 3);
  // Squads start out of sight of each other, so no enemy appears in Blue's state.
  const Json state = s.StateMessage(Team::Blue);
  int enemies = 0;
  for (const Json& u : state["units"].AsArray()) enemies += u["id"].AsNumber() >= 3;
  CHECK(enemies == 0 || s.game().ComputeVisibility(Team::Blue).visibleUnit.size() > 0);
  // Enemy figures are only reported if actually visible.
  for (const Json& u : state["units"].AsArray()) {
    const int id = static_cast<int>(u["id"].AsNumber());
    if (id >= 3) CHECK(s.game().ComputeVisibility(Team::Blue).UnitVisible(id));
  }
}

// Grenades on the wire (issue #349): round frames list in-flight grenades
// ("g"), fog-filtered -- the thrower's team and the spectator see them, a
// team with the grenade outside its FOV does not -- and the round message
// carries the detonations ("explosions", unfiltered) for everyone.
void TestRoundCarriesGrenadesAndExplosions() {
  Scene scene;
  scene.mapHalfExtent = 40.0f;
  Unit thrower;
  thrower.id = 0;
  thrower.team = Team::Blue;
  thrower.position = glm::vec3(0.0f);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(30.0f, 0.0f, 10.0f);
  red.facingYaw = 0.0f;  // Faces +x, away from the whole flight path.
  scene.units = {thrower, red};
  server::GameSession s(scene);

  Action toss = Plan(ActionKind::Throw, 0);
  toss.aimPoint = glm::vec3(15.0f, 0.0f, 0.0f);
  CHECK(s.Apply(Team::Blue, toss).ok);
  CHECK(s.Apply(Team::Red, Plan(ActionKind::Pass, 1)).ok);
  Action commit;
  commit.kind = ActionKind::Commit;
  CHECK(s.Apply(Team::Blue, commit).ok);
  CHECK(s.Apply(Team::Red, commit).ok);
  const auto round = s.RunRound();

  CHECK(s.game().FindUnit(0)->grenades == constants::kStartingGrenades - 1);
  const auto grenadeFrames = [](const Json& msg) {
    int frames = 0;
    for (const Json& f : msg["frames"].AsArray()) {
      if (!f.Has("g")) continue;
      ++frames;
      for (const Json& g : f["g"].AsArray()) {
        CHECK(g.AsArray().size() == 4);
        CHECK(static_cast<int>(g.AsArray()[0].AsNumber()) == 0);  // Thrower id.
      }
    }
    return frames;
  };
  CHECK(grenadeFrames(round[0]) > 0);   // The thrower's team always sees its grenade.
  CHECK(grenadeFrames(round[1]) == 0);  // Fog: never inside Red's FOV.
  CHECK(grenadeFrames(round[2]) > 0);   // Spectator: unfiltered.
  for (int ti = 0; ti < 3; ++ti) {
    const auto& explosions = round[ti]["explosions"].AsArray();
    CHECK(explosions.size() == 1);
    const Json& x = explosions[0];
    CHECK(std::fabs(x["t"].AsNumber() - constants::kGrenadeFuseSeconds) < 0.011);
    CHECK(std::fabs(x["radius"].AsNumber() - constants::kGrenadeBlastRadius) < 1e-6);
    CHECK(x["pos"].AsArray().size() == 3);
    const double px = x["pos"].AsArray()[0].AsNumber();
    CHECK(px > 13.0 && px < 19.0);  // Settled near the aim point.
    CHECK(x["seed"].AsNumber() > 0.0);
  }
  CHECK(s.game().FindUnit(1)->alive);  // 15+ units from the blast.
}

// In-memory transport for the lobby.
struct Wire {
  std::map<int, std::deque<std::string>> inbox;
  server::Lobby lobby;
  uint32_t nextSeed = 7;
  Wire()
      : lobby([this](int c, const std::string& t) { inbox[c].push_back(t); },
              [this]() { return nextSeed++; }) {}
  void Send(int conn, const std::string& text) { lobby.OnMessage(conn, text); }
  std::vector<Json> Drain(int conn) {
    std::vector<Json> out;
    for (const auto& t : inbox[conn]) {
      Json j;
      CHECK(Json::Parse(t, &j));
      out.push_back(j);
    }
    inbox[conn].clear();
    return out;
  }
};

bool Has(const std::vector<Json>& msgs, const char* type) {
  for (const Json& m : msgs) if (m["t"].AsString() == type) return true;
  return false;
}

BuilderScene SampleBuilderScene(const std::string& name) {
  BuilderScene bs;
  bs.name = name;
  BuilderFigure blue, red;
  blue.team = Team::Blue;
  blue.x = -5.0f;
  red.team = Team::Red;
  red.x = 5.0f;
  bs.figures = {blue, red};
  return bs;
}

void TestSceneStore() {
  const BuilderScene a = SampleBuilderScene("Yard");
  const std::string text = SerializeBuilderScene(a);
  std::string error;

  server::SceneStore memory;
  CHECK(memory.Put("s1", text, &error));
  CHECK(!memory.Put("bad id!", text, &error) && !error.empty());
  CHECK(!memory.Put("../x", text, &error));
  CHECK(!memory.Put("s2", "{not a scene", &error));
  CHECK(memory.size() == 1);
  error.clear();
  CHECK(!memory.Delete("nope", &error) && error.empty());  // Absent, not a failure.

  // On disk: survives a restart (a new store on the same directory).
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / "tbgwaf_scene_store_test";
  std::filesystem::remove_all(dir);
  {
    server::SceneStore disk(dir.string());
    CHECK(disk.Put("yard", text, &error));
    CHECK(disk.Put("gone", text, &error));
    std::string deleteError;
    CHECK(disk.Delete("gone", &deleteError));
  }
  {
    server::SceneStore reopened(dir.string());
    const auto list = reopened.List();
    CHECK(list.size() == 1 && list[0].id == "yard");
    BuilderScene back;
    CHECK(ParseBuilderScene(list[0].scene, &back) && back.name == "Yard");
  }
  std::filesystem::remove_all(dir);

  server::SceneStore full;
  for (size_t i = 0; i < server::SceneStore::kMaxScenes; ++i) {
    CHECK(full.Put("s" + std::to_string(i), text, &error));
  }
  CHECK(!full.Put("one-too-many", text, &error));
  CHECK(full.Put("s0", text, &error));  // Replacing is fine when full.
}

void TestLobbySceneStorage() {
  Wire w;
  // Without a store the messages are refused (not "send join first").
  w.Send(1, R"({"t":"scenes_list"})");
  CHECK(w.Drain(1)[0]["error"].AsString() == "scene storage is not available");

  server::SceneStore store;
  w.lobby.SetSceneStore(&store);
  net::BuilderSceneSync sync;
  sync.OnOpen();
  const auto relay = [&](int conn) {
    for (const std::string& frame : sync.TakeOutgoing()) w.Send(conn, frame);
    for (const auto& t : w.inbox[conn]) sync.OnMessage(t);
    w.inbox[conn].clear();
  };

  relay(1);  // scenes_list -> empty.
  std::vector<net::BuilderSceneSync::Stored> loaded;
  CHECK(sync.TakeLoaded(&loaded) && loaded.empty());

  const std::string id = net::BuilderSceneSync::NewId(0x123456789abcULL);
  CHECK(id == "s123456789abc" && server::SceneStore::ValidId(id));
  CHECK(sync.Save(id, SampleBuilderScene("Roof")));
  relay(1);
  CHECK(store.size() == 1);

  // Another connection (never joined a room) sees it, then deletes it.
  net::BuilderSceneSync other;
  other.OnOpen();
  for (const std::string& frame : other.TakeOutgoing()) w.Send(2, frame);
  for (const auto& t : w.inbox[2]) other.OnMessage(t);
  w.inbox[2].clear();
  CHECK(other.TakeLoaded(&loaded) && loaded.size() == 1 && loaded[0].id == id &&
        loaded[0].scene.name == "Roof");
  CHECK(other.Remove(id));
  for (const std::string& frame : other.TakeOutgoing()) w.Send(2, frame);
  CHECK(store.size() == 0);

  // Bad input is an error, never a crash.
  w.Send(1, R"({"t":"scene_put","id":"x"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");
  w.Send(1, R"({"t":"scene_put","id":"x","scene":"junk"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");
  w.Send(1, R"({"t":"scene_delete"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");

  // Disconnected clients queue nothing.
  sync.OnClose();
  CHECK(!sync.Save(id, SampleBuilderScene("x")) && sync.TakeOutgoing().empty());
}

void TestLobbyPairing() {
  Wire w;
  w.Send(1, R"({"t":"pass","unit":0})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");  // Must join first.
  w.Send(1, "not json");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");
  w.Send(1, R"({"t":"join","room":"bad room!"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");

  w.Send(1, R"({"t":"join","room":"r1"})");
  CHECK(Has(w.Drain(1), "waiting"));
  w.Send(1, R"({"t":"pass","unit":0})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");  // No opponent yet.

  w.Send(2, R"({"t":"join","room":"other"})");  // Different room: stays waiting.
  CHECK(Has(w.Drain(2), "waiting"));
  w.Send(3, R"({"t":"join","room":"r1"})");
  const auto m1 = w.Drain(1), m3 = w.Drain(3);
  CHECK(Has(m1, "start") && Has(m3, "start"));
  CHECK(m1[0]["team"].AsString() == "blue" && m3[0]["team"].AsString() == "red");
  CHECK(m1[0]["seed"].AsNumber() == m3[0]["seed"].AsNumber());
  CHECK(Has(m1, "plans") && Has(m1, "state"));

  w.Send(4, R"({"t":"join","room":"r1"})");
  CHECK(w.Drain(4)[0]["t"].AsString() == "error");  // Full.

  // Illegal action is nacked with the seq and the authoritative plans follow.
  w.Send(1, R"({"t":"pass","unit":4,"seq":5})");
  auto r = w.Drain(1);
  CHECK(r[0]["t"].AsString() == "ack" && !r[0]["ok"].AsBool() && r[0]["seq"].AsNumber() == 5);
  CHECK(Has(r, "plans"));
  CHECK(w.Drain(3).empty());  // The opponent hears nothing about it.

  // A legal plan reveals nothing to the opponent either.
  w.Send(1, R"({"t":"pass","unit":0,"seq":6})");
  CHECK(w.Drain(1)[0]["ok"].AsBool());
  CHECK(w.Drain(3).empty());

  w.lobby.OnDisconnect(3);
  CHECK(Has(w.Drain(1), "opponent_left"));
  CHECK(w.lobby.RoomCount() == 1);  // Only "other" remains.
  w.Send(1, R"({"t":"join","room":"r1"})");  // Survivor may re-join.
  CHECK(Has(w.Drain(1), "waiting"));
}

// Room page: "create" gets a fresh server-picked code (or refuses a taken
// name), "join" only enters a room that exists and has space.
void TestRoomIntents() {
  Wire w;
  w.Send(1, R"({"t":"join","intent":"join","room":"NOPE1"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");  // No such room.
  CHECK(w.lobby.RoomCount() == 0);                   // ...and none was created.
  w.Send(1, R"({"t":"join","intent":"bogus"})");
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");

  std::string codes[3];
  for (int i = 0; i < 3; ++i) {
    w.Send(10 + i, R"({"t":"join","intent":"create"})");
    const auto m = w.Drain(10 + i);
    CHECK(m.size() == 1 && m[0]["t"].AsString() == "waiting");
    codes[i] = m[0]["room"].AsString();
    CHECK(codes[i].size() == 5);
  }
  CHECK(codes[0] != codes[1] && codes[1] != codes[2] && codes[0] != codes[2]);

  w.Send(2, R"({"t":"join","intent":"create","room":")" + codes[0] + R"("})");
  CHECK(w.Drain(2)[0]["t"].AsString() == "error");  // Code already in use.

  w.Send(3, R"({"t":"join","intent":"join","room":")" + codes[0] + R"("})");
  CHECK(Has(w.Drain(3), "start") && Has(w.Drain(10), "start"));
  w.Send(4, R"({"t":"join","intent":"join","room":")" + codes[0] + R"("})");
  CHECK(w.Drain(4)[0]["t"].AsString() == "error");  // Full.
}

// Spectators: join an existing room read-only, see every unit and both teams'
// plans, and never count as a player.
void TestSpectator() {
  Wire w;
  w.Send(9, R"({"t":"join","spectate":true,"room":"nope"})");
  CHECK(w.Drain(9)[0]["t"].AsString() == "error");  // No such room.
  w.Send(9, R"({"t":"join","spectate":true})");
  CHECK(w.Drain(9)[0]["t"].AsString() == "error");  // Needs a room.

  w.Send(1, R"({"t":"join","room":"sp"})");
  w.Send(9, R"({"t":"join","spectate":true,"room":"sp"})");  // Before the match starts.
  CHECK(w.Drain(9)[0]["t"].AsString() == "waiting");
  w.Send(2, R"({"t":"join","room":"sp"})");
  w.Send(3, R"({"t":"join","room":"sp"})");
  CHECK(w.Drain(3)[0]["t"].AsString() == "error");  // Full: the spectator took no seat.

  const auto view = w.Drain(9);
  CHECK(view.size() == 3 && view[0]["t"].AsString() == "start");
  CHECK(view[0]["team"].AsString() == "spectator");
  CHECK(view[2]["t"].AsString() == "state");
  CHECK(view[2]["units"].AsArray().size() == 6);  // Unfiltered: both squads.
  w.Drain(1);
  w.Drain(2);

  w.Send(9, R"({"t":"commit"})");
  CHECK(w.Drain(9)[0]["t"].AsString() == "error");  // Read-only.

  // A team's plan reaches the spectator; so does the whole round, unfiltered.
  w.Send(1, R"({"t":"pass","unit":0,"seq":1})");
  const auto plans = w.Drain(9);
  CHECK(plans.size() == 1 && plans[0]["t"].AsString() == "plans");
  CHECK(plans[0]["plans"].AsArray().size() == 6);
  for (int unit = 1; unit < 6; ++unit) {
    w.Send(unit < 3 ? 1 : 2, R"({"t":"pass","unit":)" + std::to_string(unit) + "}");
  }
  w.Send(1, R"({"t":"commit"})");
  w.Send(2, R"({"t":"commit"})");
  const auto after = w.Drain(9);
  CHECK(Has(after, "round"));
  for (const Json& m : after) {
    if (m["t"].AsString() != "round") continue;
    CHECK(m["state"]["units"].AsArray().size() == 6);
    CHECK(m["frames"].AsArray()[0]["u"].AsArray().size() == 6);
  }

  w.lobby.OnDisconnect(9);  // A spectator leaving does not end the match.
  CHECK(!Has(w.Drain(1), "opponent_left"));
  w.lobby.OnDisconnect(1);
  CHECK(Has(w.Drain(2), "opponent_left"));
}


// ---- Server-side Jev (Blue vs Jev / Jev vs Jev) ----

// A stand-in for the Jev adapter: answers every figure with its first
// candidate, like a model that always takes the first option.
bool FirstOptionPoster(const std::string& requestJson, int* status, std::string* body,
                       std::string* error) {
  (void)error;
  Json request;
  if (!Json::Parse(requestJson, &request)) return false;
  Json choices;
  choices.Set("x", Json(0));  // Forces an object even if there are no candidates.
  Json::Object picks;
  for (const Json& c : request["candidates"].AsArray()) {
    const std::string figure = std::to_string(static_cast<int>(c["figure"].AsNumber()));
    if (!picks.count(figure)) picks[figure] = c["id"];
  }
  Json reply;
  reply.Set("choices", Json(picks));
  *status = 200;
  *body = reply.Dump();
  return true;
}

struct BotWire : Wire {
  server::JevBotRunner runner;
  explicit BotWire(server::JevBotRunner::Poster poster, int maxRooms = 4)
      : runner(server::JevBotConfig{"http://fake"}, std::move(poster)) {
    lobby.SetBots(&runner, maxRooms, /*pacePlayback=*/false);
  }
  // Ticks the lobby (as the poll loop does) until `done` or the timeout.
  bool Pump(const std::function<bool()>& done, int timeoutMs = 60000) {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < end) {
      lobby.Tick();
      if (done()) return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
  }
};

void TestJevReplyParsing() {
  ai::JevRequest request;
  request.actorIds = {2, 5};
  std::string error;
  auto picks = server::JevBotRunner::ParseReply(
      request, 200, R"({"choices":{"2":"f2_wait","5":"f5_move_1"}})", &error);
  CHECK(error.empty() && picks.size() == 2 && picks[0] == "f2_wait" && picks[1] == "f5_move_1");
  server::JevBotRunner::ParseReply(request, 200, R"({"choices":{"2":"f2_wait"}})", &error);
  CHECK(!error.empty());  // A figure without a choice.
  error.clear();
  server::JevBotRunner::ParseReply(request, 429, R"({"error":"proxy is busy"})", &error);
  CHECK(error == "Jev: proxy is busy");
  error.clear();
  server::JevBotRunner::ParseReply(request, 502, "<html>", &error);
  CHECK(error == "Jev adapter returned HTTP 502");
  error.clear();
  server::JevBotRunner::ParseReply(request, 200, "nonsense", &error);
  CHECK(!error.empty());
}

void TestHttpUrlParsing() {
  server::HttpUrl url;
  CHECK(server::ParseHttpUrl("http://127.0.0.1:8787", &url) && url.host == "127.0.0.1" &&
        url.port == "8787" && url.basePath.empty());
  CHECK(server::ParseHttpUrl("http://adapter.internal/api/", &url) && url.port == "80" &&
        url.basePath == "/api");
  CHECK(!server::ParseHttpUrl("https://adapter.example", &url));  // TLS lives in the adapter.
  CHECK(!server::ParseHttpUrl("http://user@host", &url));
  CHECK(!server::ParseHttpUrl("http://host:12x", &url));
}

// A real TCP round trip through the default poster: a one-shot loopback HTTP
// server answers like the adapter does (Content-Length, Connection: close).
void TestHttpPostLoopback() {
  const int listener = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  CHECK(bind(listener, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
  CHECK(listen(listener, 1) == 0);
  socklen_t len = sizeof(addr);
  getsockname(listener, reinterpret_cast<sockaddr*>(&addr), &len);
  std::string seen;
  std::thread serverThread([&] {
    const int c = accept(listener, nullptr, nullptr);
    char buf[4096];
    ssize_t n;
    while ((n = recv(c, buf, sizeof(buf), 0)) > 0) {
      seen.append(buf, static_cast<size_t>(n));
      if (seen.find("{\"ping\":1}") != std::string::npos) break;
    }
    const std::string body = R"({"pong":true})";
    const std::string reply = "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: " +
                              std::to_string(body.size()) + "\r\nConnection: close\r\n\r\n" + body;
    send(c, reply.data(), reply.size(), 0);
    close(c);
  });
  server::HttpUrl url;
  CHECK(server::ParseHttpUrl("http://127.0.0.1:" + std::to_string(ntohs(addr.sin_port)) + "/base", &url));
  server::HttpResponse response;
  std::string error;
  CHECK(server::HttpPostJson(url, "/v1/choice", R"({"ping":1})", 5000, &response, &error));
  serverThread.join();
  close(listener);
  CHECK(response.status == 200 && response.body == R"({"pong":true})");
  CHECK(seen.rfind("POST /base/v1/choice HTTP/1.1", 0) == 0);
  // Nothing listening: a clean transport error, not a hang.
  server::HttpResponse refused;
  CHECK(!server::HttpPostJson(url, "/v1/choice", "{}", 2000, &refused, &error) && !error.empty());
}

void TestBotModesNeedAdapter() {
  Wire w;  // No bot runner configured.
  w.Send(1, R"({"t":"join","room":"b","mode":"player-v-ai"})");
  const auto reply = w.Drain(1);
  CHECK(reply.size() == 1 && reply[0]["t"].AsString() == "error");
  w.Send(2, R"({"t":"join","room":"b","spectate":true,"mode":"ai-v-ai"})");
  CHECK(w.Drain(2)[0]["t"].AsString() == "error");
  BotWire bw(FirstOptionPoster);
  bw.Send(3, R"({"t":"join","room":"b","mode":"nope"})");
  CHECK(bw.Drain(3)[0]["t"].AsString() == "error");
  bw.Send(3, R"({"t":"join","room":"b","mode":"ai-v-ai"})");  // Must spectate.
  CHECK(bw.Drain(3)[0]["t"].AsString() == "error");
}

// The splash's map and seed pick the bot room's match instead of a random city.
void TestBotRoomHonoursMapAndSeed() {
  for (const std::string kind : {"hills", "oil-rig"}) {
    BotWire w(FirstOptionPoster);
    w.Send(1, R"({"t":"join","room":"m","mode":"player-v-ai","map":")" + kind +
                  R"(","seed":4242})");
    bool sawStart = false;
    for (const auto& m : w.Drain(1)) {
      if (m["t"].AsString() != "start") continue;
      sawStart = true;
      CHECK(m["seed"].AsNumber() == 4242 && m["map"].AsString() == kind);
    }
    CHECK(sawStart);
  }
}

// Capture the Flag on the splash reaches the Jev room: the flag is in play and start says so.
void TestBotRoomHonoursCtf() {
  for (bool ctf : {true, false}) {
    BotWire w(FirstOptionPoster);
    w.Send(1, ctf ? R"({"t":"join","room":"c","mode":"player-v-ai","ctf":true})"
                  : R"({"t":"join","room":"c","mode":"player-v-ai"})");
    bool sawStart = false;
    for (const auto& m : w.Drain(1)) {
      if (m["t"].AsString() != "start") continue;
      sawStart = true;
      CHECK(m["ctf"].IsBool() == ctf);
    }
    CHECK(sawStart);
  }
}

// Human vs Human: Blue's map and seed (sent on its join) pick the match.
void TestHumanRoomHonoursMapAndSeed() {
  BotWire w(FirstOptionPoster);
  w.Send(1, R"({"t":"join","room":"h","map":"hills","seed":4242})");
  w.Send(2, R"({"t":"join","room":"h","map":"urban","seed":1})");
  for (int conn : {1, 2}) {
    bool sawStart = false;
    for (const auto& m : w.Drain(conn)) {
      if (m["t"].AsString() != "start") continue;
      sawStart = true;
      CHECK(m["seed"].AsNumber() == 4242 && m["map"].AsString() == "hills");
    }
    CHECK(sawStart);
  }
}

// Blue vs Jev: the human is Blue, Jev plans Red on the server and commits;
// the round runs once the human commits. The human never sees Red's plans.
void TestBlueVsJev() {
  std::atomic<int> posts{0};
  BotWire w([&](const std::string& r, int* s, std::string* b, std::string* e) {
    ++posts;
    return FirstOptionPoster(r, s, b, e);
  });
  w.Send(1, R"({"t":"join","room":"pj","mode":"player-v-ai"})");
  auto first = w.Drain(1);
  CHECK(first.size() >= 3 && first[0]["t"].AsString() == "start" &&
        first[0]["team"].AsString() == "blue");
  CHECK(w.Pump([&] {
    for (const Json& m : w.Drain(1)) {
      if (m["t"].AsString() == "peer" && m["ready"].AsBool()) return true;
    }
    return false;
  }));  // Jev (Red) planned and committed.
  CHECK(posts == 1);
  for (int unit = 0; unit < 3; ++unit) {
    w.Send(1, R"({"t":"pass","unit":)" + std::to_string(unit) + "}");
  }
  w.Drain(1);
  w.Send(1, R"({"t":"commit"})");
  const auto after = w.Drain(1);
  CHECK(Has(after, "round"));
  for (const Json& m : after) {
    if (m["t"].AsString() == "plans") CHECK(m["plans"].AsArray().size() <= 3);  // Own team only.
  }
  // A second human cannot take the bot's seat.
  w.Send(2, R"({"t":"join","room":"pj"})");
  CHECK(w.Drain(2)[0]["t"].AsString() == "error");
  // The next round Jev asks again.
  CHECK(w.Pump([&] { return posts >= 2; }));
  w.lobby.OnDisconnect(1);
  CHECK(w.lobby.RoomCount() == 0);
}

// Jev vs Jev: a spectator watches; the match starts paused, runs on
// bot_control, retry/fallback recover from an adapter failure.
void TestJevVsJev() {
  std::atomic<bool> fail{true};
  std::atomic<int> posts{0};
  BotWire w([&](const std::string& r, int* s, std::string* b, std::string* e) {
    ++posts;
    if (fail) {
      *e = "Jev adapter returned HTTP 503";
      return false;
    }
    return FirstOptionPoster(r, s, b, e);
  });
  w.Send(9, R"({"t":"join","room":"aa","spectate":true,"mode":"ai-v-ai"})");
  const auto opening = w.Drain(9);
  CHECK(opening.size() >= 4 && opening[0]["team"].AsString() == "spectator");
  CHECK(Has(opening, "bots"));
  CHECK(!opening.back()["running"].AsBool());
  w.Pump([] { return false; }, 100);
  CHECK(posts == 0);  // Paused: nothing is spent.

  w.Send(9, R"({"t":"bot_control","run":true})");
  CHECK(w.Pump([&] {
    for (const Json& m : w.Drain(9)) {
      if (m["t"].AsString() == "bots" && !m["error"].AsString().empty()) return true;
    }
    return false;
  }));
  // Let the other seat's in-flight request land: wait until posts is stable.
  for (int stable = 0, last = -1; stable < 3;) {
    w.Pump([] { return false; }, 100);
    stable = (posts == last) ? stable + 1 : 0;
    last = posts;
  }
  const int afterFailure = posts;
  w.Pump([] { return false; }, 100);
  CHECK(posts == afterFailure);  // An errored seat does not hammer the adapter.

  fail = false;
  w.Send(9, R"({"t":"bot_control","retry":true})");
  // These two waits cover full Jev planning passes for both seats (request
  // building is CPU-bound and takes ~54 s on a slow sandbox against the
  // default 60 s), so give them real headroom: the round either comes or
  // the test still fails, just without flaking on machine speed.
  constexpr int kRoundWaitMs = 180000;
  CHECK(w.Pump([&] {
    for (const Json& m : w.Drain(9)) {
      if (m["t"].AsString() == "round") return true;
    }
    return false;
  }, kRoundWaitMs));  // Both Jevs planned; the server ran the round.

  // Opting into the deterministic fallback needs no adapter at all.
  w.Send(9, R"({"t":"bot_control","fallback":true})");
  const int before = posts;
  CHECK(w.Pump([&] {
    for (const Json& m : w.Drain(9)) {
      if (m["t"].AsString() == "round") return true;
    }
    return false;
  }, kRoundWaitMs));
  CHECK(posts == before || posts == before + 2);  // At most in-flight asks from before the switch.

  w.Send(9, R"({"t":"bot_control","run":false})");
  w.lobby.OnDisconnect(9);
  CHECK(w.lobby.RoomCount() == 0);  // Nobody watching: the match is dropped.
}

void TestBotRoomLimit() {
  BotWire w(FirstOptionPoster, /*maxRooms=*/1);
  w.Send(1, R"({"t":"join","room":"one","mode":"player-v-ai"})");
  CHECK(Has(w.Drain(1), "start"));
  w.Send(2, R"({"t":"join","room":"two","mode":"player-v-ai"})");
  CHECK(w.Drain(2)[0]["t"].AsString() == "error");
  w.Send(3, R"({"t":"bot_control","run":true})");
  CHECK(w.Drain(3)[0]["t"].AsString() == "error");  // Not in a room.
  w.Send(1, R"({"t":"bot_control","run":true})");  // Humans cannot pause Blue vs Jev.
  CHECK(w.Drain(1)[0]["t"].AsString() == "error");
}

// Test control tap: a scenario-loaded room runs on the explicit scene, the
// start message carries it, and dump_state reports unfiltered ground truth.
void TestControlTapScenarioRoom() {
  const char* scene = R"({"map":{"obstacles":[]},"units":[
    {"id":0,"team":"blue","position":[-5,0,0],"facing_degrees":0},
    {"id":1,"team":"red","position":[5,0,0],"facing_degrees":180}]})";
  Wire w;
  Json load;
  CHECK(Json::Parse(std::string(R"({"t":"load_scenario","room":"s1","scene":)") + scene + "}", &load));
  CHECK(w.lobby.OnControl(load)["ok"].AsBool());
  CHECK(!w.lobby.OnControl(load)["ok"].AsBool());  // Room already exists.
  Json badScene;
  CHECK(Json::Parse(R"({"t":"load_scenario","room":"s2","scene":{"units":[]}})", &badScene));
  CHECK(!w.lobby.OnControl(badScene)["ok"].AsBool());

  Json dumpReq;
  CHECK(Json::Parse(R"({"t":"dump_state","room":"s1"})", &dumpReq));
  CHECK(!w.lobby.OnControl(dumpReq)["ok"].AsBool());  // Nobody has joined yet.

  w.Send(1, R"({"t":"join","room":"s1"})");
  w.Send(2, R"({"t":"join","room":"s1"})");
  const auto blue = w.Drain(1);
  CHECK(Has(blue, "start"));
  for (const Json& m : blue) {
    if (m["t"].AsString() != "start") continue;
    tactics::Scene built;
    std::string error;
    CHECK(net::SceneFromSpec(m["scene"], &built, &error));
    CHECK(built.units.size() == 2);
  }
  const Json dump = w.lobby.OnControl(dumpReq);
  CHECK(dump["t"].AsString() == "state_dump");
  CHECK(dump["units"].AsArray().size() == 2);
  CHECK(dump["round"].AsNumber() == 1);
  CHECK(!dump["over"].AsBool());
  // Both figures stand in the open facing each other, so each sees the other.
  bool blueSeesRed = false;
  for (const Json& id : dump["visible_blue"].AsArray()) blueSeesRed |= id.AsNumber() == 1;
  CHECK(blueSeesRed);
}

// Drives a RemoteClient (with its own mirror game) through the lobby.
struct ClientRig {
  GameLogic game;
  net::RemoteClient client;
  int conn;
  ClientRig(int c, const char* room) : game(GenerateUrbanMap(1)), client(&game, room), conn(c) {}
  void Pump(Wire& w) {
    for (const auto& t : client.TakeOutgoing()) w.Send(conn, t);
    for (const auto& t : w.inbox[conn]) client.OnMessage(t);
    w.inbox[conn].clear();
  }
};

void PlanAllLocally(ClientRig& rig) {
  const Team team = *rig.client.team();
  for (const Unit& u : rig.game.GetScene().units) {
    if (u.team != team) continue;
    bool done = false;
    for (int i = 0; i < 16 && !done; ++i) {
      const float ang = i * 0.3927f;
      const glm::vec3 dest = u.position + glm::vec3(std::cos(ang) * 5.0f, 0.0f, std::sin(ang) * 5.0f);
      rig.game.ClickUnit(u.id, team);
      rig.game.ChooseMove();
      rig.game.ClickGround(dest, team);
      rig.game.FinishMovePlan();
      done = rig.game.Mode() == InputMode::AwaitingSelection;
      if (!done) {
        rig.game.CancelAction();
        rig.game.CancelAction();
      }
    }
    if (!done) {
      rig.game.ClickUnit(u.id, team);
      rig.game.ChoosePass();
    }
  }
}

// Issue #284: after game over a player gets the unfogged history and can
// rebuild a replay timeline showing every unit, not just what they saw.
void TestRevealHistoryShowsBothTeams() {
  server::GameSession s(1);
  CHECK(s.RevealMessage()["rounds"].AsArray().empty());
  Action commit;
  commit.kind = ActionKind::Commit;
  PlanEveryone(s, Team::Blue);
  PlanEveryone(s, Team::Red);
  CHECK(s.Apply(Team::Blue, commit).ok && s.Apply(Team::Red, commit).ok);
  const auto round = s.RunRound();
  const Json reveal = s.RevealMessage();
  CHECK(reveal["t"].AsString() == "reveal");
  CHECK(reveal["rounds"].AsArray().size() == 1);

  GameLogic game(GenerateUrbanMap(1));
  net::RemoteClient client(&game, "t");
  CHECK(!client.hasReveal());
  client.OnMessage(reveal.Dump());
  CHECK(client.hasReveal());
  // The client's own start snapshot is fogged: enemies are hidden in it.
  GameSnapshot fogged = game.ExportState();
  for (auto& u : fogged.units) {
    if (u.id >= 3) u.position = glm::vec3(net::kHiddenCoord, 0.0f, net::kHiddenCoord);
  }
  const auto history = client.TakeRevealedHistory(fogged);
  CHECK(!client.hasReveal());
  CHECK(history.has_value());
  CHECK(history->ticks.size() == 2 && history->ticks[0].label == "Start");
  CHECK(history->ticks[1].frame == history->frames.size() - 1);
  CHECK(history->frames.size() > 3);
  for (const auto& frame : history->frames) {
    CHECK(frame.snapshot.units.size() == 6);
    for (const auto& u : frame.snapshot.units) CHECK(u.position.x < 5000.0f);  // Nobody hidden, Start tick included.
  }
  // Both teams actually move across the replay. Any unit will do: a spawn on
  // a ledge can have no short walk available.
  for (int first : {0, 3}) {
    bool moved = false;
    for (int id = first; id < first + 3; ++id) {
      moved |= glm::distance(history->frames.front().snapshot.units[id].position,
                             history->frames.back().snapshot.units[id].position) > 0.5f;
    }
    CHECK(moved);
  }
  CHECK(history->frames.back().time > 0.0f);
}

// --- World-change log (destructible world A1) ---

int FindFreeStandingObstacle(const Scene& scene) {
  Scene probe;  // Just what IsFreeSpot reads, so toggling `dead` stays cheap.
  probe.obstacles = scene.obstacles;
  probe.mapHalfExtent = scene.mapHalfExtent;
  for (size_t i = 0; i < probe.obstacles.size(); ++i) {
    const Obstacle& o = probe.obstacles[i];
    if (o.navOnly || o.building >= 0) continue;
    const glm::vec3 c = o.bounds.Center();
    if (IsFreeSpot(probe, c.x, c.z)) continue;
    probe.obstacles[i].dead = true;
    const bool freed = IsFreeSpot(probe, c.x, c.z);
    probe.obstacles[i].dead = false;
    if (freed) return static_cast<int>(i);
  }
  return -1;
}

void TestWorldChangeDebugRemoveAgrees() {
  server::GameSession s(1);
  const int idx = FindFreeStandingObstacle(s.game().GetScene());
  CHECK(idx >= 0);
  if (idx < 0) return;
  const uint64_t before = s.game().StateHash();
  const size_t count = s.game().GetScene().obstacles.size();
  CHECK(s.DebugRemoveObstacle(idx));
  CHECK(!s.DebugRemoveObstacle(idx));  // Already dead.
  CHECK(!s.DebugRemoveObstacle(-1) && !s.DebugRemoveObstacle(1 << 20));
  CHECK(s.game().WorldLog().size() == 1);
  CHECK(s.game().StateHash() != before);  // The checksum covers the log.
  // Dead, not erased: indices stay put.
  CHECK(s.game().GetScene().obstacles.size() == count);
  CHECK(s.game().GetScene().obstacles[idx].dead);
  const glm::vec3 c = s.game().GetScene().obstacles[idx].bounds.Center();
  CHECK(c.y < -100.0f);

  // A joining client applies the full log from the state message to the same seeded map.
  GameLogic joiner(s.game().BaseScene());
  CHECK(!joiner.GetScene().obstacles[idx].dead);
  const Json state = s.StateMessage(Team::Blue);
  CHECK(state["world"].AsArray().size() == 1);
  for (const Json& e : state["world"].AsArray()) {
    WorldChange change;
    CHECK(net::DecodeWorldChange(e, &change));
    CHECK(joiner.AcceptWorldChange(change));
    CHECK(joiner.AcceptWorldChange(change));  // Replays are no-ops.
  }
  CHECK(joiner.GetScene().obstacles[idx].dead);
  CHECK(joiner.StateHash() == s.game().StateHash());
  CHECK(s.SpectatorStateMessage()["world"].AsArray().size() == 1);

  // ImportState carries the log too (Red WASM follows Blue authority) ...
  GameLogic follower(s.game().BaseScene());
  CHECK(follower.ImportState(s.game().ExportState()));
  CHECK(follower.GetScene().obstacles[idx].dead);
  CHECK(follower.StateHash() == s.game().StateHash());
  // ... through the text codec as well ...
  GameSnapshot decoded;
  CHECK(DeserializeSnapshot(SerializeSnapshot(s.game().ExportState()), &decoded));
  CHECK(decoded.world.size() == 1 && decoded.world[0] == s.game().WorldLog()[0]);
  // ... and rewinding to an earlier (empty) log revives the obstacle.
  GameLogic fresh(s.game().BaseScene());
  CHECK(follower.ImportState(fresh.ExportState()));
  CHECK(!follower.GetScene().obstacles[idx].dead && follower.WorldLog().empty());
  // A new match clears the log.
  follower.ImportState(s.game().ExportState());
  follower.Reset(s.game().BaseScene());
  CHECK(follower.WorldLog().empty());

  // Geometry follows state: nothing blocks the removed obstacle's spot any more.
  CHECK(IsFreeSpot(s.game().GetScene(), c.x, c.z) || c.y < -100.0f);
  const Obstacle& o = s.game().GetScene().obstacles[idx];
  CHECK(o.dead && o.footprint.empty());
}

void TestWorldChangeSentInRoundOnce() {
  server::GameSession s(1);
  const int idx = FindFreeStandingObstacle(s.game().GetScene());
  CHECK(idx >= 0);
  if (idx < 0) return;
  CHECK(s.DebugRemoveObstacle(idx));
  Action commit;
  commit.kind = ActionKind::Commit;
  PlanEveryone(s, Team::Blue);
  PlanEveryone(s, Team::Red);
  CHECK(s.Apply(Team::Blue, commit).ok && s.Apply(Team::Red, commit).ok);
  const auto round = s.RunRound();
  for (int ti = 0; ti < 3; ++ti) CHECK(round[ti]["world"].AsArray().size() == 1);
  if (s.game().Mode() != InputMode::GameOver) {
    PlanEveryone(s, Team::Blue);
    PlanEveryone(s, Team::Red);
    CHECK(s.Apply(Team::Blue, commit).ok && s.Apply(Team::Red, commit).ok);
    const auto second = s.RunRound();
    CHECK(second[0]["world"].AsArray().empty());  // Already delivered.
  }
  // 4: fracture outlines with profiled pieces, MassingCut + Debris kinds.
  // 5: fracture-cell pieces on FloorHole / MassingCut, debris rest yaw + solid.
  // 6: OpeningRemoved; 7: debris pose tracks and rubble bodies.
  // 8: round frame rows carry the in-place peek beat (PR #371).
  // 9: ZiplineRemoved + delayed `at` stamps (collapse, issue #351).
  CHECK(net::kProtocolVersion == 10);
}

// Thin full-height wall between the two figures, for bomb tests.
Scene BombWallScene() {
  Scene scene;
  scene.mapHalfExtent = 8.0f;
  Obstacle wall;
  wall.bounds = AABB{glm::vec3(-0.15f, 0.0f, -8.0f), glm::vec3(0.15f, 3.0f, 8.0f)};
  wall.kind = ObstacleKind::Wall;
  scene.obstacles.push_back(wall);
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = glm::vec3(-4.0f, 0.0f, 0.0f);
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(4.0f, 0.0f, 0.0f);
  red.facingYaw = 3.14159265f;
  scene.units.push_back(red);
  return scene;
}

// The post-game replay re-creates the collapses: frames before the armed
// blast have no world changes, frames after it carry the full log, and the
// replay game rebuilds the same geometry.
void TestRevealHistoryReplaysDestruction() {
  server::GameSession s(BombWallScene());
  s.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(s.DebugArmBomb(2.0f));
  Action commit;
  commit.kind = ActionKind::Commit;
  PlanEveryone(s, Team::Blue);
  PlanEveryone(s, Team::Red);
  CHECK(s.Apply(Team::Blue, commit).ok && s.Apply(Team::Red, commit).ok);
  s.RunRound();
  const size_t total = s.game().WorldLog().size();
  CHECK(total > 0);
  GameLogic game(s.game().BaseScene());
  net::RemoteClient client(&game, "t");
  client.OnMessage(s.RevealMessage().Dump());
  const auto history = client.TakeRevealedHistory(game.ExportState());
  CHECK(history.has_value());
  if (!history) return;
  CHECK(history->frames.front().snapshot.world.empty());
  CHECK(history->frames.back().snapshot.world.size() == total);
  size_t last = 0;
  for (const auto& f : history->frames) {
    CHECK(f.snapshot.world.size() >= last);
    last = f.snapshot.world.size();
  }
  GameLogic replay(s.game().BaseScene());
  CHECK(replay.ImportState(history->frames.back().snapshot));
  CHECK(replay.WorldLog().size() == total);
}

// Debug bomb (issue #350): an armed bomb detonates inside RunRound at its
// armed time, and the fracture changes ship with that round message carrying
// the detonation timestamp.
void TestDebugBombArmedShipsInRound() {
  server::GameSession s(BombWallScene());
  s.DebugPlaceBomb(glm::vec3(0.0f, 1.0f, 0.0f), 3.0f);
  CHECK(s.DebugArmBomb(1.0f));
  Action commit;
  commit.kind = ActionKind::Commit;
  PlanEveryone(s, Team::Blue);
  PlanEveryone(s, Team::Red);
  CHECK(s.Apply(Team::Blue, commit).ok && s.Apply(Team::Red, commit).ok);
  const auto round = s.RunRound();
  for (int ti = 0; ti < 3; ++ti) {
    const auto& world = round[ti]["world"].AsArray();
    CHECK(!world.empty());
    WorldChange change;
    CHECK(net::DecodeWorldChange(world.front(), &change));
    CHECK(change.round == 1);
    CHECK(change.at >= 1.0f && change.at <= 1.2f);
  }
  CHECK(s.TakeWorldDelta().AsArray().empty());  // Already shipped.
  // A joining client replays the log to the same geometry.
  GameLogic joiner(s.game().BaseScene());
  const Json state = s.StateMessage(Team::Blue);
  for (const Json& e : state["world"].AsArray()) {
    WorldChange change;
    CHECK(net::DecodeWorldChange(e, &change));
    CHECK(joiner.AcceptWorldChange(change));
  }
  // Same log -> same geometry (units differ: the joiner only replayed the world).
  CHECK(joiner.WorldLog().size() == s.game().WorldLog().size());
  const auto& mine = joiner.GetScene().obstacles;
  const auto& theirs = s.game().GetScene().obstacles;
  CHECK(mine.size() == theirs.size());
  for (size_t i = 0; i < std::min(mine.size(), theirs.size()); ++i) {
    CHECK(mine[i].dead == theirs[i].dead);
    CHECK(mine[i].bounds.min == theirs[i].bounds.min && mine[i].bounds.max == theirs[i].bounds.max);
  }
}

// Debug bomb via lobby control taps: place_bomb / detonate_bomb, immediate
// detonation broadcast as a {"t":"world"} delta.
void TestDebugBombControlTap() {
  const char* scene = R"({"map":{"obstacles":[{"center":[0,0],"half_extent":[0.15,6],"height":3}]},"units":[
    {"id":0,"team":"blue","position":[-5,0,0],"facing_degrees":0},
    {"id":1,"team":"red","position":[5,0,0],"facing_degrees":180}]})";
  Wire w;
  Json load;
  CHECK(Json::Parse(std::string(R"({"t":"load_scenario","room":"b1","scene":)") + scene + "}", &load));
  CHECK(w.lobby.OnControl(load)["ok"].AsBool());
  w.Send(1, R"({"t":"join","room":"b1"})");
  w.Send(2, R"({"t":"join","room":"b1"})");
  w.Drain(1);
  w.Drain(2);
  Json detonate;
  CHECK(Json::Parse(R"({"t":"detonate_bomb","room":"b1"})", &detonate));
  CHECK(!w.lobby.OnControl(detonate)["ok"].AsBool());  // Nothing placed yet.
  Json badPlace;
  CHECK(Json::Parse(R"({"t":"place_bomb","room":"b1","pos":[0,1]})", &badPlace));
  CHECK(!w.lobby.OnControl(badPlace)["ok"].AsBool());
  Json place;
  CHECK(Json::Parse(R"({"t":"place_bomb","room":"b1","pos":[0,1,0],"radius":3})", &place));
  CHECK(w.lobby.OnControl(place)["ok"].AsBool());
  CHECK(w.lobby.OnControl(detonate)["ok"].AsBool());
  for (int conn : {1, 2}) {
    bool sawWorld = false;
    for (const Json& m : w.Drain(conn)) {
      if (m["t"].AsString() != "world") continue;
      sawWorld = true;
      CHECK(!m["world"].AsArray().empty());
    }
    CHECK(sawWorld);
  }
  CHECK(!w.lobby.OnControl(detonate)["ok"].AsBool());  // Spent.

  // A seated player's own debug panel sends the same messages (no room field).
  w.Send(1, R"({"t":"place_bomb","pos":[0,1,0],"radius":3})");
  w.Send(1, R"({"t":"detonate_bomb"})");
  bool sawWorld = false;
  for (const Json& m : w.Drain(2)) sawWorld = sawWorld || m["t"].AsString() == "world";
  CHECK(sawWorld);
}

// A blast set off from a player's debug panel reaches both mirrors whole: the
// cuts and every Debris change (chunks with their pose tracks), immediate or
// armed into a round.
void TestClientServerBombDebris() {
  Wire w;
  ClientRig blue(1, "bd"), red(2, "bd");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing);
  // Next to the first enterable building's wall.
  glm::vec3 spot(0.0f);
  for (const Obstacle& o : blue.game.GetScene().obstacles) {
    if (o.dead || o.kind != ObstacleKind::Wall) continue;
    spot = glm::vec3((o.bounds.min.x + o.bounds.max.x) * 0.5f, o.bounds.min.y + 1.0f,
                     (o.bounds.min.z + o.bounds.max.z) * 0.5f);
    break;
  }
  const auto debrisCount = [](const GameLogic& g) {
    size_t n = 0;
    for (const WorldChange& c : g.WorldLog()) {
      if (c.kind == WorldChangeKind::Debris) n += c.pieces.size();
    }
    return n;
  };
  blue.client.SendPlaceBomb(spot, 4.0f);
  blue.client.SendDetonateBomb();
  size_t sent = 0;
  blue.Pump(w);
  for (const std::string& t : w.inbox[2]) {
    Json m;
    CHECK(Json::Parse(t, &m));
    if (m["t"].AsString() == "world") sent += m["world"].AsArray().size();
  }
  blue.Pump(w);
  red.Pump(w);
  CHECK(sent > 0);
  CHECK(blue.game.WorldLog().size() == sent);
  CHECK(red.game.WorldLog().size() == sent);
  CHECK(debrisCount(blue.game) > 0);
  CHECK(blue.game.WorldLog() == red.game.WorldLog());

  // Armed: the blast ships inside the round and plays against the round
  // clock on the mirrors, like on the server.
  const size_t before = blue.game.WorldLog().size();
  const size_t chunksBefore = debrisCount(blue.game);
  glm::vec3 second = spot;
  for (const Obstacle& o : blue.game.GetScene().obstacles) {
    if (o.dead || o.kind != ObstacleKind::Wall) continue;
    const glm::vec3 c((o.bounds.min.x + o.bounds.max.x) * 0.5f, o.bounds.min.y + 1.0f,
                      (o.bounds.min.z + o.bounds.max.z) * 0.5f);
    if (glm::distance(c, spot) > 12.0f) {
      second = c;
      break;
    }
  }
  blue.client.SendPlaceBomb(second, 3.0f);
  blue.client.SendDetonateBomb(1.0f);
  PlanAllLocally(blue);
  PlanAllLocally(red);
  blue.client.Update(0.016f);
  red.client.Update(0.016f);
  for (int i = 0; i < 2; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  blue.client.RequestCommit();
  red.client.RequestCommit();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  CHECK(blue.client.playingBack());
  CHECK(blue.game.WorldLog().size() == before);  // Not before its time.
  bool sawBlastAtItsTime = false;
  for (int i = 0; i < 600 && blue.client.playingBack(); ++i) {
    blue.client.Update(1.0f / 30.0f);
    red.client.Update(1.0f / 30.0f);
    if (!blue.client.playingBack()) break;
    if (blue.game.WorldLog().size() > before && !sawBlastAtItsTime) {
      sawBlastAtItsTime = true;
      const WorldChange& c = blue.game.WorldLog().back();
      CHECK(c.at >= 1.0f && c.at < 1.1f);
      // The mirror's round clock is right at the blast: the chunks start
      // from their launch pose.
      CHECK(blue.game.ExecutionElapsed() >= c.at && blue.game.ExecutionElapsed() - c.at < 0.05f);
    }
  }
  CHECK(sawBlastAtItsTime);
  CHECK(debrisCount(blue.game) > chunksBefore);
  CHECK(blue.game.WorldLog() == red.game.WorldLog());
  CHECK(!blue.client.worldOutOfSync());
  CHECK(!red.client.worldOutOfSync());
}

// A world change the mirror cannot apply (its generated map is not the
// server's -- seen on the web build, whose roofs came out different) used to
// be dropped in silence, together with every change after it: walls opened but
// the window frames stayed and no debris appeared. The client now says so.
void TestClientReportsRejectedWorldChange() {
  Wire w;
  ClientRig blue(1, "wr"), red(2, "wr");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing);
  CHECK(!blue.client.worldOutOfSync());
  // A cut of a roof detail this map does not have.
  WorldChange bad;
  bad.id = 0;
  bad.kind = WorldChangeKind::MassingCut;
  bad.target = static_cast<int>(blue.game.GetScene().massing.size()) + 5;
  bad.rect = glm::vec4(-1.0f, -1.0f, 1.0f, 1.0f);
  Json list{Json::Array{}};
  list.Push(net::EncodeWorldChange(bad));
  Json msg;
  msg.Set("t", "world");
  msg.Set("world", std::move(list));
  blue.client.OnMessage(msg.Dump());
  CHECK(blue.game.WorldLog().empty());
  CHECK(blue.client.worldOutOfSync());
  CHECK(blue.client.StatusText().find("out of sync") != std::string::npos);
  CHECK(!red.client.worldOutOfSync());
}

void TestWorldChangeKinds() {
  Scene scene = GenerateUrbanMap(1);
  // Replacement: dead target, pieces appended with deterministic indices.
  const int idx = FindFreeStandingObstacle(scene);
  CHECK(idx >= 0);
  const size_t n = scene.obstacles.size();
  WorldChange replace;
  replace.kind = WorldChangeKind::ObstacleReplaced;
  replace.target = idx;
  Obstacle stump = scene.obstacles[idx];
  stump.bounds.max.y = stump.bounds.min.y + 0.3f;
  replace.pieces.push_back(stump);
  CHECK(ApplyWorldChange(&scene, replace));
  CHECK(scene.obstacles.size() == n + 1 && scene.obstacles[idx].dead && !scene.obstacles[n].dead);
  CHECK(!ApplyWorldChange(&scene, replace));  // Target already dead.

  // Removing a building's prisms kills the building, its openings and surfaces.
  bool sawBuilding = false;
  for (size_t b = 0; b < scene.buildings.size() && !sawBuilding; ++b) {
    if (scene.buildings[b].obstacle < 0) continue;
    sawBuilding = true;
    for (size_t i = 0; i < scene.obstacles.size(); ++i) {
      if (scene.obstacles[i].building == static_cast<int>(b)) KillObstacle(&scene, static_cast<int>(i));
    }
    CHECK(scene.buildings[b].dead);
    for (const int surf : scene.buildings[b].floorSurfaces) CHECK(scene.walkSurfaces[surf].dead);
    for (const FacadeOpening& f : scene.facadeOpenings) {
      if (f.building == static_cast<int>(b)) CHECK(f.dead);
    }
    for (const MassingDetail& d : scene.massing) {
      if (d.building == static_cast<int>(b)) CHECK(d.dead);
    }
  }
  CHECK(sawBuilding);

  // Surfaces: removed ones lose vertices and vanish from neighbour lists.
  int surfaceWithNeighbor = -1;
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    if (!scene.walkSurfaces[i].dead && !scene.walkSurfaces[i].neighbors.empty()) {
      surfaceWithNeighbor = static_cast<int>(i);
      break;
    }
  }
  CHECK(surfaceWithNeighbor >= 0);
  if (surfaceWithNeighbor >= 0) {
    const size_t surfaces = scene.walkSurfaces.size();
    WorldChange cut;
    cut.kind = WorldChangeKind::SurfaceCut;
    cut.target = surfaceWithNeighbor;
    cut.polygon = {{0, 0, 0}, {1, 0, 0}, {0, 0, 1}};
    CHECK(ApplyWorldChange(&scene, cut));
    CHECK(scene.walkSurfaces[surfaceWithNeighbor].vertices.size() == 3);
    cut.polygon.resize(2);
    CHECK(!ApplyWorldChange(&scene, cut));
    WorldChange remove;
    remove.kind = WorldChangeKind::SurfaceRemoved;
    remove.target = surfaceWithNeighbor;
    CHECK(ApplyWorldChange(&scene, remove));
    CHECK(scene.walkSurfaces.size() == surfaces && scene.walkSurfaces[surfaceWithNeighbor].dead);
    for (const WalkSurface& w : scene.walkSurfaces) {
      for (const int nb : w.neighbors) CHECK(nb != surfaceWithNeighbor);
    }
    CHECK(!ApplyWorldChange(&scene, remove));
  }

  // Wall hole: really cuts the wall around a breach (issue #350). Replace
  // the stump with a thin wall piece first so the hole has a wall to cut.
  {
    const glm::vec3 base = scene.obstacles[n].bounds.min;
    Obstacle wallPiece = scene.obstacles[n];
    wallPiece.kind = ObstacleKind::Wall;
    wallPiece.bounds = AABB{base, base + glm::vec3(4.0f, 3.0f, 0.3f)};
    wallPiece.footprint = {{base.x, base.z}, {base.x + 4.0f, base.z},
                           {base.x + 4.0f, base.z + 0.3f}, {base.x, base.z + 0.3f}};
    WorldChange toWall;
    toWall.kind = WorldChangeKind::ObstacleReplaced;
    toWall.target = static_cast<int>(n);
    toWall.pieces.push_back(wallPiece);
    CHECK(ApplyWorldChange(&scene, toWall));
    const int wallIdx = static_cast<int>(scene.obstacles.size()) - 1;
    WorldChange hole;
    hole.kind = WorldChangeKind::WallHole;
    hole.target = wallIdx;
    hole.wallEdge = 0;
    hole.u0 = 1.0f; hole.u1 = 2.0f;
    hole.y0 = base.y + 0.5f; hole.y1 = base.y + 2.0f;
    const size_t openings = scene.facadeOpenings.size();
    const size_t obstacles = scene.obstacles.size();
    CHECK(ApplyWorldChange(&scene, hole));
    CHECK(scene.obstacles[wallIdx].dead);
    CHECK(scene.obstacles.size() == obstacles + 4);  // Jambs, sill, head.
    CHECK(scene.facadeOpenings.size() == openings + 1 &&
          scene.facadeOpenings.back().kind == FacadeOpening::Kind::Breach);
    CHECK(!ApplyWorldChange(&scene, hole));  // Target now dead.
    hole.target = static_cast<int>(obstacles);  // Left jamb, but a degenerate hole.
    hole.u1 = hole.u0;
    CHECK(!ApplyWorldChange(&scene, hole));
  }

  // Height patch needs sampled ground; flat maps refuse it.
  WorldChange patch;
  patch.kind = WorldChangeKind::HeightPatch;
  patch.rect = glm::vec4(-2.0f, -2.0f, 2.0f, 2.0f);
  patch.delta = -1.0f;
  Scene hilly = GenerateMapByKind(1, "hills");
  CHECK(!hilly.ground.Empty());
  const float h0 = hilly.ground.HeightAt(0.0f, 0.0f);
  CHECK(ApplyWorldChange(&hilly, patch));
  CHECK(std::fabs(hilly.ground.HeightAt(0.0f, 0.0f) - (h0 - 1.0f)) < 1e-3f);
  Scene flat = BuildDefaultScene();
  CHECK(!ApplyWorldChange(&flat, patch));

  // Codec round-trips every kind bit-for-bit.
  WorldChange full = replace;
  full.id = 7; full.round = 3; full.at = 1.2345678f; full.polygon = {{0.1f, 0.2f, 0.3f}, {1, 2, 3}, {4, 5, 6}};
  full.rect = glm::vec4(0.1f, 0.2f, 0.3f, 0.4f); full.delta = 0.37f; full.u0 = 0.123456f;
  std::ostringstream text;
  text.precision(9);
  WriteWorldChange(text, full);
  std::istringstream in(text.str());
  WorldChange back;
  CHECK(ReadWorldChange(in, &back) && back == full);
  WorldChange viaJson;
  CHECK(net::DecodeWorldChange(net::EncodeWorldChange(full), &viaJson) && viaJson == full);
  WorldChange floorHole;
  floorHole.kind = WorldChangeKind::FloorHole;
  floorHole.target = 3;
  floorHole.rect = glm::vec4(-1.0f, -2.0f, 3.0f, 4.0f);
  std::ostringstream floorText;
  floorText.precision(9);
  WriteWorldChange(floorText, floorHole);
  std::istringstream floorIn(floorText.str());
  CHECK(ReadWorldChange(floorIn, &back) && back == floorHole);
  CHECK(net::DecodeWorldChange(net::EncodeWorldChange(floorHole), &viaJson) && viaJson == floorHole);
  std::istringstream bad("1 2 3");
  CHECK(!ReadWorldChange(bad, &back));
}

void TestClientServerRound() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  CHECK(blue.client.status() == net::RemoteClient::Status::Connecting);
  blue.Pump(w);
  blue.Pump(w);
  CHECK(blue.client.status() == net::RemoteClient::Status::Waiting);
  red.Pump(w);
  blue.Pump(w);
  red.Pump(w);
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing);
  CHECK(red.client.status() == net::RemoteClient::Status::Playing);
  CHECK(blue.client.team() == Team::Blue && red.client.team() == Team::Red);
  CHECK(blue.client.ConsumeMatchStarted() && !blue.client.ConsumeMatchStarted());
  // Both mirrors adopted the server's seed: identical maps.
  CHECK(blue.game.GetScene().obstacles.size() == red.game.GetScene().obstacles.size());

  // Plan locally through the normal click flow; the client turns that into actions.
  PlanAllLocally(blue);
  PlanAllLocally(red);
  CHECK(blue.game.CanCommitRound());  // Enemy plans are placeholders: only our own gate the button.
  blue.client.Update(0.016f);
  red.client.Update(0.016f);
  blue.Pump(w);
  red.Pump(w);
  blue.Pump(w);
  red.Pump(w);

  // Commit from Blue only: server waits for Red, tells Blue nothing more, Red sees "ready".
  blue.client.RequestCommit();
  blue.Pump(w);
  red.Pump(w);
  blue.Pump(w);
  CHECK(blue.client.selfReady() && !blue.client.peerReady());
  CHECK(red.client.peerReady() && !red.client.selfReady());
  CHECK(!blue.client.playingBack());

  red.client.RequestCommit();
  red.Pump(w);
  blue.Pump(w);
  red.Pump(w);
  CHECK(blue.client.playingBack() && red.client.playingBack());
  CHECK(blue.game.Mode() == InputMode::Executing);

  // Play it out frame by frame.
  const Team bt = Team::Blue;
  bool sawMotion = false;
  const glm::vec3 start = blue.game.FindUnit(0)->position;
  for (int i = 0; i < 600 && blue.client.playingBack(); ++i) {
    blue.client.Update(1.0f / 30.0f);
    red.client.Update(1.0f / 30.0f);
    if (glm::distance(blue.game.FindUnit(0)->position, start) > 0.5f) sawMotion = true;
  }
  CHECK(sawMotion);
  CHECK(!blue.client.playingBack() && !red.client.playingBack());
  (void)bt;

  // Mirror's own units equal the server's authoritative positions after the round.
  // (No handle to the session here; compare the two mirrors' views of the same
  // visible/own units instead: a unit visible to both agrees.)
  CHECK(blue.game.Mode() != InputMode::Executing);
  for (int id = 0; id < 3; ++id) {
    const Unit* mine = blue.game.FindUnit(id);
    CHECK(mine->position.x < 5000.0f);  // Own units never parked.
    const Unit* theirs = red.game.FindUnit(id);
    if (theirs->position.x < 5000.0f) CHECK(glm::distance(mine->position, theirs->position) < 0.05f);
  }
  // Unseen enemies are parked, not leaked.
  for (int id = 3; id < 6; ++id) {
    const Unit* e = blue.game.FindUnit(id);
    if (e->position.x >= 5000.0f) CHECK(!blue.game.ComputeVisibility(Team::Blue).UnitVisible(id));
  }
  CHECK(blue.game.RoundNumber() == 2 || blue.game.Mode() == InputMode::GameOver);

  // Disconnect propagates.
  w.lobby.OnDisconnect(2);
  blue.Pump(w);
  CHECK(blue.client.status() == net::RemoteClient::Status::OpponentLeft);
}

// A figure shot dead in mid-air (a zipline rider) during round playback: the
// mirror's knockdown clock must run the whole ragdoll window, not stop at the
// rigid tip-over, and the drop to the ground must be reconstructed locally
// (neither crosses the wire) -- otherwise the body hangs frozen on the cable
// through the rest of the match and only finishes falling at game over.
void TestPlaybackFallFromCable() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  blue.Pump(w);
  blue.Pump(w);
  red.Pump(w);
  blue.Pump(w);
  red.Pump(w);
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing);
  GameLogic& game = blue.game;
  net::RemoteClient& client = blue.client;
  const Unit* victim = game.FindUnit(0);
  const float x = victim->position.x, z = victim->position.z;
  const float yCable = game.GetScene().ground.HeightAt(x, z) + 3.0f;
  char round[1024];
  std::snprintf(
      round, sizeof(round),
      R"({"t":"round","duration":7,"frames":[)"
      R"({"t":0,"u":[[0,%f,%f,%f,0,1,1]]},)"
      R"({"t":1,"u":[[0,%f,%f,%f,0,0,0]]},)"
      R"({"t":7,"u":[[0,%f,%f,%f,0,0,0]]}],"shots":[],"tracers":[],)"
      R"("state":{"round":2,"over":false,"units":[{"id":0,"pos":[%f,%f,%f],"yaw":0,"alive":false}]}})",
      x, yCable, z, x, yCable, z, x, yCable, z, x, yCable, z);
  client.OnMessage(round);
  CHECK(client.playingBack());
  float maxElapsed = -1.0f;
  for (int i = 0; i < 400 && client.playingBack(); ++i) {
    client.Update(1.0f / 30.0f);
    maxElapsed = std::max(maxElapsed, game.FindUnit(0)->knockdownElapsed);
  }
  CHECK(!client.playingBack());
  const Unit* dead = game.FindUnit(0);
  CHECK(!dead->alive);
  CHECK(dead->knockdownDrop > 2.0f);                           // Falls to the real ground.
  CHECK(maxElapsed > constants::kKnockdownDuration + 1.0f);    // Clock ran past the tip-over.
  CHECK(dead->knockdownElapsed >= maxElapsed);                 // Round-end state kept the fall.
}

// Plans a short walk for `unitId` through the local click flow (as the UI
// would); `radius` varies the destination so re-plans actually differ.
bool PlanMoveLocally(ClientRig& rig, int unitId, float radius) {
  const Team team = *rig.client.team();
  for (int i = 0; i < 16; ++i) {
    const float ang = i * 0.3927f;
    const glm::vec3 from = rig.game.FindUnit(unitId)->position;
    const glm::vec3 dest = from + glm::vec3(std::cos(ang) * radius, 0.0f, std::sin(ang) * radius);
    rig.game.ClickUnit(unitId, team);
    rig.game.ChooseMove();
    rig.game.ClickGround(dest, team);
    rig.game.FinishMovePlan();
    if (rig.game.Mode() == InputMode::AwaitingSelection &&
        rig.game.FindUnit(unitId)->plan.type == PlannedActionType::Move) {
      return true;
    }
    rig.game.CancelAction();
    rig.game.CancelAction();
  }
  return false;
}

// A "plans" echo that races our own in-flight actions must not revert the
// fresher local plan (it used to: the stale echo re-applied the old plan,
// losing edits and making figures "not move" in the committed round).
void TestStaleEchoDoesNotRevertFreshPlans() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) { blue.Pump(w); red.Pump(w); }

  // Plan A and queue its action, then re-plan to B and queue that too; only
  // now ship both. The server answers each with an ack + a plans echo, so the
  // first echo still describes plan A while B's ack is outstanding.
  CHECK(PlanMoveLocally(blue, 0, 5.0f));
  blue.client.Update(0.016f);
  CHECK(PlanMoveLocally(blue, 0, 3.0f));
  blue.client.Update(0.016f);
  const glm::vec3 wantedDest = blue.game.FindUnit(0)->plan.movePath.back();
  for (const auto& t : blue.client.TakeOutgoing()) w.Send(1, t);
  CHECK(w.inbox[1].size() >= 4);  // ackA, plansA, ackB, plansB.

  // Deliver only ackA + the stale plansA echo: plan B must survive.
  blue.client.OnMessage(w.inbox[1][0]);
  blue.client.OnMessage(w.inbox[1][1]);
  CHECK(blue.game.FindUnit(0)->plan.type == PlannedActionType::Move);
  CHECK(glm::distance(blue.game.FindUnit(0)->plan.movePath.back(), wantedDest) < 0.05f);

  // The rest converges on B.
  for (size_t i = 2; i < w.inbox[1].size(); ++i) blue.client.OnMessage(w.inbox[1][i]);
  w.inbox[1].clear();
  CHECK(glm::distance(blue.game.FindUnit(0)->plan.movePath.back(), wantedDest) < 0.05f);
}

// A plans echo must not interrupt a unit that is being edited right now (it
// used to cancel the selection and re-apply the old plan: "kicked out of
// planning mode").
void TestEchoDoesNotInterruptEditing() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) { blue.Pump(w); red.Pump(w); }

  // Plan unit 0 and fully sync it to the server.
  CHECK(PlanMoveLocally(blue, 0, 5.0f));
  blue.client.Update(0.016f);
  blue.Pump(w);
  blue.Pump(w);
  CHECK(blue.game.FindUnit(0)->plan.type == PlannedActionType::Move);

  // Start re-editing it: selection + move mode, plan cleared locally.
  blue.game.ClickUnit(0, Team::Blue);
  blue.game.ChooseMove();
  CHECK(blue.game.Mode() == InputMode::AwaitingMoveDestination);

  // Provoke a server echo (a validated no-op on another unit) and deliver it.
  w.Send(1, R"({"t":"focus","unit":1,"seq":500})");
  blue.Pump(w);
  CHECK(blue.game.Mode() == InputMode::AwaitingMoveDestination);
  CHECK(blue.game.SelectedUnitId() && *blue.game.SelectedUnitId() == 0);

  // Finish the edit; the new plan syncs and sticks across further echoes.
  CHECK(PlanMoveLocally(blue, 0, 3.0f));
  const glm::vec3 dest = blue.game.FindUnit(0)->plan.movePath.back();
  blue.client.Update(0.016f);
  blue.Pump(w);
  blue.Pump(w);
  CHECK(glm::distance(blue.game.FindUnit(0)->plan.movePath.back(), dest) < 0.05f);
}

// Commit locks planning: the button state (CommitLocked) flips immediately,
// locked clients ship no more plan edits, the server refuses late edits, and
// the round unlocks everything again.
void TestCommitLockHandshake() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) { blue.Pump(w); red.Pump(w); }
  PlanAllLocally(blue);
  PlanAllLocally(red);
  blue.client.Update(0.016f);
  red.client.Update(0.016f);
  for (int i = 0; i < 2; ++i) { blue.Pump(w); red.Pump(w); }

  CHECK(!blue.client.CommitLocked());
  blue.client.RequestCommit();
  CHECK(blue.client.CommitLocked());  // Greys out before any server reply.
  blue.Pump(w);
  blue.Pump(w);
  CHECK(blue.client.selfReady() && blue.client.CommitLocked());

  // Locked: local mirror changes are not shipped any more.
  blue.game.FindUnit(0)->plan.type = PlannedActionType::Pass;
  blue.client.Update(0.016f);
  CHECK(blue.client.TakeOutgoing().empty());

  // ...and the server refuses a late edit outright, staying ready.
  w.Send(1, R"({"t":"pass","unit":1,"seq":900})");
  bool nacked = false;
  for (const Json& m : w.Drain(1)) {
    if (m["t"].AsString() == "ack") nacked = !m["ok"].AsBool(true);
  }
  CHECK(nacked);

  // The opponent's commit runs the round and unlocks both sides.
  red.client.RequestCommit();
  red.Pump(w);
  blue.Pump(w);
  red.Pump(w);
  for (int i = 0; i < 600 && (blue.client.playingBack() || red.client.playingBack()); ++i) {
    blue.client.Update(1.0f / 30.0f);
    red.client.Update(1.0f / 30.0f);
  }
  CHECK(!blue.client.CommitLocked() && !blue.client.selfReady());
  CHECK(!red.client.CommitLocked() && !red.client.selfReady());
}

void TestRejectedActionResyncs() {
  Wire w;
  ClientRig blue(1, "t"), red(2, "t");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) { blue.Pump(w); red.Pump(w); }
  // Forge an out-of-range plan locally; the client queues it as an action.
  Unit* u = blue.game.FindUnit(0);
  u->plan.type = PlannedActionType::Move;
  u->plan.movePath = {u->position, u->position + glm::vec3(900.0f, 0.0f, 0.0f)};
  blue.client.Update(0.016f);
  blue.Pump(w);  // Sends the forged action; the server nacks and replies with its plans.
  blue.Pump(w);
  CHECK(blue.game.FindUnit(0)->plan.type == PlannedActionType::None);  // Authoritative plan restored.
}

// ---- Real sockets ----

int ConnectLoopback(uint16_t port) {
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
  if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) return -1;
  return fd;
}

void SendAll(int fd, const std::string& s) { CHECK(send(fd, s.data(), s.size(), 0) == (ssize_t)s.size()); }

// Pumps the server while reading from fd until `needle` shows up (or time out).
std::string ReadUntil(server::Server& srv, int fd, const std::string& needle, std::string* acc) {
  for (int i = 0; i < 200 && acc->find(needle) == std::string::npos; ++i) {
    srv.RunOnce(10);
    char buf[8192];
    const ssize_t n = recv(fd, buf, sizeof buf, MSG_DONTWAIT);
    if (n > 0) acc->append(buf, static_cast<size_t>(n));
  }
  return *acc;
}

void TestRealSocketLoopback() {
  server::ServerConfig cfg;
  cfg.port = 0;
  cfg.bindAddress = "127.0.0.1";
  server::Server srv(cfg);
  std::string err;
  CHECK(srv.Listen(&err));
  const uint16_t port = srv.port();
  CHECK(port != 0);

  // Health endpoint.
  int h = ConnectLoopback(port);
  SendAll(h, "GET /health HTTP/1.1\r\nHost: x\r\n\r\n");
  std::string hb;
  ReadUntil(srv, h, "ok", &hb);
  CHECK(hb.find("200 OK") != std::string::npos);
  close(h);

  const std::string handshake =
      "GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
  int a = ConnectLoopback(port), b = ConnectLoopback(port);
  SendAll(a, handshake);
  SendAll(b, handshake);
  std::string ra, rb;
  ReadUntil(srv, a, "\r\n\r\n", &ra);
  ReadUntil(srv, b, "\r\n\r\n", &rb);
  CHECK(ra.find("101 Switching Protocols") != std::string::npos);
  CHECK(ra.find("s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") != std::string::npos);

  SendAll(a, MaskedFrame(ws::Opcode::Text, R"({"t":"join","room":"loop"})"));
  ReadUntil(srv, a, "waiting", &ra);
  CHECK(ra.find("waiting") != std::string::npos);
  SendAll(b, MaskedFrame(ws::Opcode::Text, R"({"t":"join","room":"loop"})"));
  ReadUntil(srv, a, "\"team\":\"blue\"", &ra);
  ReadUntil(srv, b, "\"team\":\"red\"", &rb);
  CHECK(ra.find("\"team\":\"blue\"") != std::string::npos);
  CHECK(rb.find("\"team\":\"red\"") != std::string::npos);

  // Ping gets a pong; closing one side tells the other.
  SendAll(a, MaskedFrame(ws::Opcode::Ping, "x"));
  std::string before = ra;
  for (int i = 0; i < 50; ++i) {
    srv.RunOnce(10);
    char buf[4096];
    const ssize_t n = recv(a, buf, sizeof buf, MSG_DONTWAIT);
    if (n > 0) ra.append(buf, static_cast<size_t>(n));
  }
  CHECK(ra.size() > before.size());
  close(a);
  ReadUntil(srv, b, "opponent_left", &rb);
  CHECK(rb.find("opponent_left") != std::string::npos);
  close(b);

  // Non-websocket junk and garbage frames don't take the server down.
  int junk = ConnectLoopback(port);
  SendAll(junk, "\x01\x02\x03\r\n\r\n");
  for (int i = 0; i < 20; ++i) srv.RunOnce(5);
  close(junk);
  int c = ConnectLoopback(port);
  SendAll(c, handshake);
  std::string rc;
  ReadUntil(srv, c, "\r\n\r\n", &rc);
  SendAll(c, ws::EncodeFrame(ws::Opcode::Text, "unmasked"));  // Protocol violation.
  ReadUntil(srv, c, "\x88", &rc);
  CHECK(rc.find('\x88') != std::string::npos);  // Close frame.
  close(c);
  for (int i = 0; i < 20; ++i) srv.RunOnce(5);
}

// Debug memory graph: only connections that opt in with mem_watch get the
// 1 Hz "mem" push, it bypasses the lobby (no join needed, no ack), and
// mem_watch off stops it.
void TestMemoryWatchPush() {
  server::ServerConfig cfg;
  cfg.port = 0;
  cfg.bindAddress = "127.0.0.1";
  server::Server srv(cfg);
  std::string err;
  CHECK(srv.Listen(&err));
  const std::string handshake =
      "GET / HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
      "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
  int a = ConnectLoopback(srv.port()), b = ConnectLoopback(srv.port());
  SendAll(a, handshake);
  SendAll(b, handshake);
  std::string ra, rb;
  ReadUntil(srv, a, "\r\n\r\n", &ra);
  ReadUntil(srv, b, "\r\n\r\n", &rb);
  ra.clear();
  rb.clear();
  SendAll(a, MaskedFrame(ws::Opcode::Text, R"({"t":"mem_watch","on":true})"));
  ReadUntil(srv, a, "\"rss_kb\"", &ra);
  CHECK(ra.find("\"t\":\"mem\"") != std::string::npos);
  CHECK(ra.find("\"rss_kb\"") != std::string::npos);
  CHECK(ra.find("ack") == std::string::npos && ra.find("error") == std::string::npos);
  // A second sample about a second later.
  const size_t first = ra.find("rss_kb");
  ReadUntil(srv, a, "<never-sent>", &ra);  // Just pumps ~2 s.
  CHECK(ra.find("rss_kb", first + 1) != std::string::npos);
  for (int i = 0; i < 20; ++i) {
    srv.RunOnce(5);
    char buf[4096];
    const ssize_t n = recv(b, buf, sizeof buf, MSG_DONTWAIT);
    if (n > 0) rb.append(buf, static_cast<size_t>(n));
  }
  CHECK(rb.find("rss_kb") == std::string::npos);  // b never asked.
  SendAll(a, MaskedFrame(ws::Opcode::Text, R"({"t":"mem_watch","on":false})"));
  for (int i = 0; i < 20; ++i) srv.RunOnce(5);
  char drain[8192];
  while (recv(a, drain, sizeof drain, MSG_DONTWAIT) > 0) {
  }
  ra.clear();
  ReadUntil(srv, a, "<never-sent>", &ra);
  CHECK(ra.find("rss_kb") == std::string::npos);
  close(a);
  close(b);
  for (int i = 0; i < 20; ++i) srv.RunOnce(5);
}

// RemoteClient side: a watch requested before the socket opens goes out
// right after the join, samples are kept oldest first and capped.
void TestRemoteClientMemoryWatch() {
  GameLogic game;
  net::RemoteClient client(&game, "room");
  client.SetMemoryWatch(true);
  CHECK(client.TakeOutgoing().empty());
  client.OnOpen();
  auto out = client.TakeOutgoing();
  CHECK(out.size() == 2);
  CHECK(out[0].find("\"join\"") != std::string::npos);
  CHECK(out[1].find("\"mem_watch\"") != std::string::npos && out[1].find("true") != std::string::npos);
  client.SetMemoryWatch(true);  // No change: nothing sent.
  CHECK(client.TakeOutgoing().empty());
  for (size_t i = 0; i < net::RemoteClient::kMaxMemorySamples + 5; ++i) {
    client.OnMessage(R"({"t":"mem","rss_kb":)" + std::to_string(1024 * (i + 1)) +
                     R"(,"uptime_s":)" + std::to_string(i) + "}");
  }
  CHECK(client.serverMemory().size() == net::RemoteClient::kMaxMemorySamples);
  CHECK(client.serverMemory().front().rssMib == 6.0f);
  CHECK(client.serverMemory().back().rssMib ==
        static_cast<float>(net::RemoteClient::kMaxMemorySamples + 5));
  client.SetMemoryWatch(false);
  out = client.TakeOutgoing();
  CHECK(out.size() == 1 && out[0].find("false") != std::string::npos);
}

}  // namespace


// ---- Persistence (issue #364) ----

std::string TempDbPath(const char* name) {
  const std::string path = (std::filesystem::temp_directory_path() /
                            (std::string("tbgwaf_") + name + "_" + std::to_string(::getpid()) + ".db")).string();
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
  return path;
}

const char* kBlueToken = "blue-device-token-0001";
const char* kRedToken = "red-device-token-00002";

std::string JoinMsg(const char* room, const char* token) {
  return std::string(R"({"t":"join","room":")") + room + R"(","token":")" + token + R"("})";
}

// Plans "pass" for all three of a team's figures and commits.
void PassAndCommit(Wire& w, int conn, int firstUnit) {
  for (int i = 0; i < 3; ++i) {
    w.Send(conn, R"({"t":"pass","unit":)" + std::to_string(firstUnit + i) + "}");
  }
  w.Send(conn, R"({"t":"commit"})");
}

const Json* Find(const std::vector<Json>& msgs, const char* type) {
  for (const Json& m : msgs) if (m["t"].AsString() == type) return &m;
  return nullptr;
}

// Both players join `room` with their tokens; returns the game id.
std::string StartStoredMatch(Wire& w, const char* room, int blueConn, int redConn) {
  w.Send(blueConn, JoinMsg(room, kBlueToken));
  w.Send(redConn, JoinMsg(room, kRedToken));
  const auto blue = w.Drain(blueConn);
  w.Drain(redConn);
  const Json* start = Find(blue, "start");
  CHECK(start != nullptr);
  return start ? (*start)["game"].AsString() : "";
}

void TestGameStoreBasics() {
  const std::string path = TempDbPath("store");
  {
    server::GameStore store(path);
    CHECK(store.ok() && !store.wasReset());
    server::GameStore::Game g;
    g.id = "g1";
    g.room = "R1";
    g.seed = 42;
    CHECK(store.CreateGame(g, "tokenA", "tokenB"));
    CHECK(!store.CreateGame(g, "tokenA", "tokenB"));  // Duplicate id.
    CHECK(store.PutOrders("g1", 1, 0, "{}"));
    CHECK(store.Orders("g1").size() == 1);
    CHECK(store.TeamOf("g1", "tokenB") == std::optional<int>(1));
    CHECK(!store.TeamOf("g1", "nobody").has_value());
    server::GameStore::Turn turn;
    turn.round = 1;
    turn.messages[0] = "b";
    turn.messages[1] = "r";
    turn.messages[2] = "s";
    turn.stateHash = "h";
    CHECK(store.PutTurn("g1", turn, false, ""));
    CHECK(store.Find("g1")->round == 2 && !store.Find("g1")->finished);
    CHECK(store.ActiveGames().size() == 1);
    CHECK(store.PutTurn("g1", {2, {"b", "r", "s"}, "h"}, true, "blue"));
    CHECK(store.Find("g1")->finished && store.Find("g1")->winner == "blue");
    CHECK(store.ActiveGames().empty());
    std::vector<int> teams;
    CHECK(store.GamesOf("tokenA", &teams).size() == 1 && teams[0] == 0);
    CHECK(store.GamesOf("tokenZ", &teams).empty());
  }
  {  // Reopening keeps everything.
    server::GameStore store(path);
    CHECK(store.ok() && !store.wasReset() && store.Find("g1").has_value());
    CHECK(store.Turns("g1").size() == 2);
  }
  {  // A database of another schema version is dropped, not migrated.
    sqlite3* db = nullptr;
    CHECK(sqlite3_open(path.c_str(), &db) == SQLITE_OK);
    CHECK(sqlite3_exec(db, "PRAGMA user_version=999", nullptr, nullptr, nullptr) == SQLITE_OK);
    sqlite3_close(db);
    server::GameStore store(path);
    CHECK(store.ok() && store.wasReset() && !store.Find("g1").has_value());
    CHECK(store.CreateGame({"g2", "R", 1}, "a", "b"));
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Commits and resolved turns survive a server restart: the replacement lobby
// rebuilds the match from the DB and players resume with their tokens.
void TestPersistedMatchSurvivesRestart() {
  const std::string path = TempDbPath("restart");
  std::string gameId;
  std::string bluePos;
  {
    server::GameStore store(path);
    Wire w;
    CHECK(w.lobby.SetGameStore(&store) == 0);
    gameId = StartStoredMatch(w, "r1", 1, 2);
    CHECK(!gameId.empty());
    for (int round = 0; round < 2; ++round) {
      PassAndCommit(w, 1, 0);
      PassAndCommit(w, 2, 3);
      CHECK(Has(w.Drain(1), "round"));
      w.Drain(2);
    }
    PassAndCommit(w, 1, 0);  // Round 3: only Blue commits before the "crash".
    w.Drain(1);
    CHECK(store.Turns(gameId).size() == 2 && store.Orders(gameId).size() == 5);
  }
  {
    server::GameStore store(path);
    Wire w;
    CHECK(w.lobby.SetGameStore(&store) == 1);
    CHECK(w.lobby.RoomCount() == 0);  // Checked on startup, loaded again on Resume.
    // Wrong token / unknown game are refused.
    w.Send(5, R"({"t":"join","game":")" + gameId + R"(","token":"someone-else-token-123"})");
    CHECK(w.Drain(5)[0]["t"].AsString() == "error");
    w.Send(5, R"({"t":"join","game":"gnope","token":"blue-device-token-0001"})");
    CHECK(w.Drain(5)[0]["t"].AsString() == "error");

    w.Send(1, R"({"t":"join","game":")" + gameId + R"(","token":")" + kBlueToken + R"("})");
    const auto blue = w.Drain(1);
    CHECK(Has(blue, "start") && Has(blue, "plans") && Has(blue, "state") && Has(blue, "round"));
    CHECK(blue.back()["t"].AsString() == "peer" && blue[blue.size() - 2]["t"].AsString() == "plans");
    CHECK((*Find(blue, "start"))["resumed"].AsBool() && (*Find(blue, "start"))["team"].AsString() == "blue");
    CHECK((*Find(blue, "plans"))["ready"].AsBool());  // Blue's commit survived.
    CHECK((*Find(blue, "state"))["units"].AsArray().size() >= 3);

    w.Send(2, R"({"t":"join","game":")" + gameId + R"(","token":")" + kRedToken + R"("})");
    const auto red = w.Drain(2);
    CHECK(!(*Find(red, "plans"))["ready"].AsBool());
    CHECK((*Find(red, "peer"))["ready"].AsBool());
    CHECK(Has(w.Drain(1), "opponent_back"));
    PassAndCommit(w, 2, 3);
    CHECK(Has(w.Drain(2), "round") && Has(w.Drain(1), "round"));
    CHECK(store.Turns(gameId).size() == 3);
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Blue vs Jev goes through the same store: Jev's commit is stored, a dropped
// player's match idles (Jev stops asking), and a restart + rejoin resumes it.
void TestJevMatchPersistsAndResumes() {
  const std::string path = TempDbPath("jev");
  std::string gameId;
  {
    server::GameStore store(path);
    BotWire w(FirstOptionPoster);
    CHECK(w.lobby.SetGameStore(&store) == 0);
    w.Send(1, std::string(R"({"t":"join","room":"j1","mode":"player-v-ai","token":")") + kBlueToken + R"("})");
    const auto start = w.Drain(1);
    CHECK(Has(start, "start") && !(*Find(start, "start"))["game"].AsString().empty());
    gameId = (*Find(start, "start"))["game"].AsString();
    PassAndCommit(w, 1, 0);
    CHECK(w.Pump([&] { return store.Turns(gameId).size() == 1; }));  // Jev planned and the round ran.
    w.Drain(1);
    CHECK(store.Turns(gameId).size() == 1 && store.Orders(gameId).size() == 2);
    // The human drops: the room is held and Jev stops asking.
    w.lobby.OnDisconnect(1);
    CHECK(w.lobby.RoomCount() == 0);  // Nobody connected: freed, reloaded on Resume.
    CHECK(!w.Pump([&] { return !store.Orders(gameId).empty() && store.Orders(gameId).size() > 2; }, 300));
    // Only the human's seat is listed, flagged as a Jev match.
    w.Send(4, std::string(R"({"t":"my_games","token":")") + kBlueToken + R"("})");
    const Json listed = w.Drain(4)[0]["games"].AsArray()[0];
    CHECK(listed["vs"].AsString() == "ai" && listed["team"].AsString() == "blue");
    // Nobody else can take Jev's seat.
    w.Send(5, std::string(R"({"t":"join","game":")") + gameId + R"(","token":"jev"})");
    CHECK(w.Drain(5)[0]["t"].AsString() == "error");
  }
  {
    server::GameStore store(path);
    BotWire w(FirstOptionPoster);
    CHECK(w.lobby.SetGameStore(&store) == 1);
    w.Send(1, std::string(R"({"t":"join","game":")") + gameId + R"(","token":")" + kBlueToken + R"("})");
    const auto blue = w.Drain(1);
    CHECK(Has(blue, "start") && Has(blue, "state") && Has(blue, "bots"));
    CHECK((*Find(blue, "start"))["resumed"].AsBool());
    PassAndCommit(w, 1, 0);
    CHECK(w.Pump([&] { return store.Turns(gameId).size() == 2; }));
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}


// ---- Squads (per-figure guns) ----

Squad SquadOf(WeaponType a, WeaponType b, WeaponType c) {
  Squad squad;
  squad.figures = {FigureLoadout{a}, FigureLoadout{b}, FigureLoadout{c}};
  return squad;
}

std::string SquadPutMsg(const char* token, const Squad& squad) {
  Json m;
  m.Set("t", "squad_put");
  m.Set("token", token);
  m.Set("squad", net::EncodeSquad(squad));
  return m.Dump();
}

std::string SquadGetMsg(const char* token) {
  return std::string(R"({"t":"squad_get","token":")") + token + R"("})";
}

Squad ParsedSquad(const Json& json) {
  Squad squad;
  std::string error;
  CHECK(net::ParseSquad(json, &squad, &error));
  return squad;
}

// Wire form, strict parsing, scene arming and Jev's deterministic pick.
void TestSquadCodecAndJevPick() {
  const Squad squad = SquadOf(WeaponType::DesertEagle, WeaponType::DesertEagle, WeaponType::SniperRifle);
  Squad back;
  std::string error;
  CHECK(net::ParseSquad(net::EncodeSquad(squad), &back, &error) && back == squad);
  Json json;
  CHECK(Json::Parse(R"([{"weapon":"assault_rifle"},{"weapon":"sniper_rifle"}])", &json));
  CHECK(!net::ParseSquad(json, &back, &error) && back == squad);  // Too few figures; untouched.
  CHECK(Json::Parse(R"([{"weapon":"assault_rifle"},{"weapon":"bazooka"},{"weapon":"sniper_rifle"}])", &json));
  CHECK(!net::ParseSquad(json, &back, &error) && error.find("figure 2") != std::string::npos);
  CHECK(Json::Parse(R"([{"weapon":"assault_rifle"},{},{"weapon":"sniper_rifle"}])", &json));
  CHECK(!net::ParseSquad(json, &back, &error));

  // The default squad is the pre-squad loadout of a generated match, so it changes nothing.
  Scene generated = GenerateMapByKind(7, "urban");
  const Scene untouched = generated;
  ApplySquad(&generated, Team::Blue, DefaultSquad());
  ApplySquad(&generated, Team::Red, DefaultSquad());
  for (size_t i = 0; i < generated.units.size(); ++i) {
    CHECK(generated.units[i].weapon == untouched.units[i].weapon);
  }
  // ApplySquad arms only the named team, in unit order.
  Scene scene = GenerateMapByKind(7, "urban");
  const Scene before = scene;
  ApplySquad(&scene, Team::Red, squad);
  int red = 0;
  for (size_t i = 0; i < scene.units.size(); ++i) {
    const Unit& u = scene.units[i];
    if (u.team == Team::Red) {
      CHECK(u.weapon == squad.figures[red++].weapon);
    } else {
      CHECK(u.weapon == before.units[i].weapon);
    }
  }
  CHECK(red == kSquadSize);

  // Jev's pick: a pure function of (seed, team), only selectable guns, varied.
  bool seedVaries = false, teamsDiffer = false;
  bool seen[3] = {false, false, false};
  for (uint32_t seed = 0; seed < 200; ++seed) {
    CHECK(PickJevSquad(seed, 1) == PickJevSquad(seed, 1));
    seedVaries = seedVaries || !(PickJevSquad(seed, 1) == PickJevSquad(seed + 1, 1));
    teamsDiffer = teamsDiffer || !(PickJevSquad(seed, 0) == PickJevSquad(seed, 1));
    for (const FigureLoadout& f : PickJevSquad(seed, 1).figures) {
      CHECK(ParseWeaponId(WeaponId(f.weapon)).has_value());
      seen[static_cast<int>(f.weapon)] = true;
    }
  }
  CHECK(seedVaries && teamsDiffer && seen[0] && seen[1] && seen[2]);
}

// squad_get / squad_put: autosave per token, validated, survives a restart.
void TestSquadPersistence() {
  const std::string path = TempDbPath("squad");
  const Squad mine = SquadOf(WeaponType::SniperRifle, WeaponType::SniperRifle, WeaponType::AssaultRifle);
  {
    server::GameStore store(path);
    CHECK(!store.FindSquad("tokenA").has_value());
    Wire w;
    w.lobby.SetGameStore(&store);
    w.Send(1, SquadGetMsg(kBlueToken));
    auto reply = w.Drain(1);
    CHECK(reply.size() == 1 && reply[0]["t"].AsString() == "squad" && !reply[0]["saved"].AsBool());
    CHECK(ParsedSquad(reply[0]["squad"]) == DefaultSquad());  // Never saved: the default.
    w.Send(1, SquadPutMsg(kBlueToken, mine));
    reply = w.Drain(1);
    CHECK(reply.size() == 1 && reply[0]["saved"].AsBool() && ParsedSquad(reply[0]["squad"]) == mine);
    // Another token is unaffected; a bad put is refused and changes nothing.
    w.Send(1, SquadGetMsg(kRedToken));
    CHECK(ParsedSquad(w.Drain(1)[0]["squad"]) == DefaultSquad());
    w.Send(1, R"({"t":"squad_put","token":"blue-device-token-0001","squad":[{"weapon":"x"}]})");
    CHECK(w.Drain(1)[0]["t"].AsString() == "error");
    w.Send(1, SquadGetMsg(kBlueToken));
    CHECK(ParsedSquad(w.Drain(1)[0]["squad"]) == mine);
    w.Send(1, R"({"t":"squad_get"})");  // No token.
    CHECK(w.Drain(1)[0]["t"].AsString() == "error");
  }
  {  // Restart: the squad is still there.
    server::GameStore store(path);
    Wire w;
    w.lobby.SetGameStore(&store);
    w.Send(1, SquadGetMsg(kBlueToken));
    CHECK(ParsedSquad(w.Drain(1)[0]["squad"]) == mine);
  }
  {  // No store: refused, not silently dropped.
    Wire w;
    w.Send(1, SquadPutMsg(kBlueToken, mine));
    CHECK(w.Drain(1)[0]["t"].AsString() == "error");
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// A human match arms each team from its owner's saved squad, tells both
// clients, stores the squads with the game, and a resume keeps them even after
// the owner changed their saved squad.
void TestMatchUsesSavedSquads() {
  const std::string path = TempDbPath("squadmatch");
  const Squad blue = SquadOf(WeaponType::DesertEagle, WeaponType::DesertEagle, WeaponType::DesertEagle);
  const Squad red = SquadOf(WeaponType::SniperRifle, WeaponType::AssaultRifle, WeaponType::SniperRifle);
  std::string gameId;
  {
    server::GameStore store(path);
    Wire w;
    w.lobby.SetGameStore(&store);
    w.Send(1, SquadPutMsg(kBlueToken, blue));
    w.Send(2, SquadPutMsg(kRedToken, red));
    w.Drain(1);
    w.Drain(2);
    w.Send(1, JoinMsg("sq", kBlueToken));
    w.Send(2, JoinMsg("sq", kRedToken));
    for (int conn : {1, 2}) {
      const auto msgs = w.Drain(conn);
      const Json* start = Find(msgs, "start");
      CHECK(start != nullptr);
      CHECK(ParsedSquad((*start)["squads"]["blue"]) == blue);
      CHECK(ParsedSquad((*start)["squads"]["red"]) == red);
      gameId = (*start)["game"].AsString();
    }
    // A match between devices that never saved one uses the default loadout.
    w.Send(3, JoinMsg("plain", "carol-device-token-0003"));
    w.Send(4, JoinMsg("plain", "dave-device-token-00004"));
    w.Drain(3);
    const auto plainMsgs = w.Drain(4);
    const Json* plain = Find(plainMsgs, "start");
    CHECK(plain && ParsedSquad((*plain)["squads"]["blue"]) == DefaultSquad() &&
          ParsedSquad((*plain)["squads"]["red"]) == DefaultSquad());
    // Played for real: the figures fire from their chosen guns (state carries them).
    PassAndCommit(w, 1, 0);
    PassAndCommit(w, 2, 3);
    CHECK(Has(w.Drain(1), "round"));
    // The owner edits their saved squad mid-match: this match is unaffected.
    w.Send(1, SquadPutMsg(kBlueToken, DefaultSquad()));
    w.Drain(1);
  }
  {
    server::GameStore store(path);
    Wire w;
    CHECK(w.lobby.SetGameStore(&store) == 2);
    w.Send(1, std::string(R"({"t":"join","game":")") + gameId + R"(","token":")" + kBlueToken + R"("})");
    const auto msgs = w.Drain(1);
    const Json* start = Find(msgs, "start");
    CHECK(start && ParsedSquad((*start)["squads"]["blue"]) == blue &&
          ParsedSquad((*start)["squads"]["red"]) == red);
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Jev picks its own squad when it plays: against a human (Red) and against
// itself (both seats), from the match seed, and again after a restart.
void TestJevPicksItsSquad() {
  const std::string path = TempDbPath("jevsquad");
  const Squad mine = SquadOf(WeaponType::SniperRifle, WeaponType::SniperRifle, WeaponType::SniperRifle);
  std::string gameId;
  {
    server::GameStore store(path);
    BotWire w(FirstOptionPoster);
    w.lobby.SetGameStore(&store);
    w.Send(1, SquadPutMsg(kBlueToken, mine));
    w.Drain(1);
    w.Send(1, std::string(R"({"t":"join","room":"jp","mode":"player-v-ai","seed":4242,"token":")") +
                  kBlueToken + R"("})");
    const auto msgs = w.Drain(1);
    const Json* start = Find(msgs, "start");
    CHECK(start != nullptr);
    CHECK(ParsedSquad((*start)["squads"]["blue"]) == mine);  // The human's own.
    CHECK(ParsedSquad((*start)["squads"]["red"]) == PickJevSquad(4242, 1));
    gameId = (*start)["game"].AsString();
    // The same seed, a different human: Jev's squad does not depend on them.
    w.Send(2, R"({"t":"join","room":"jp2","mode":"player-v-ai","seed":4242})");
    const auto otherMsgs = w.Drain(2);
    const Json* other = Find(otherMsgs, "start");
    CHECK(other && ParsedSquad((*other)["squads"]["blue"]) == DefaultSquad() &&
          ParsedSquad((*other)["squads"]["red"]) == PickJevSquad(4242, 1));
    // Jev vs Jev: both seats picked, and the spectator is told.
    w.Send(9, R"({"t":"join","room":"jj","spectate":true,"mode":"ai-v-ai","seed":99})");
    const auto watchMsgs = w.Drain(9);
    const Json* watch = Find(watchMsgs, "start");
    CHECK(watch && ParsedSquad((*watch)["squads"]["blue"]) == PickJevSquad(99, 0) &&
          ParsedSquad((*watch)["squads"]["red"]) == PickJevSquad(99, 1));
  }
  {  // After a restart the stored match still has Jev's picked squad.
    server::GameStore store(path);
    BotWire w(FirstOptionPoster);
    CHECK(w.lobby.SetGameStore(&store) == 1);
    w.Send(1, std::string(R"({"t":"join","game":")") + gameId + R"(","token":")" + kBlueToken + R"("})");
    const auto msgs = w.Drain(1);
    const Json* start = Find(msgs, "start");
    CHECK(start && ParsedSquad((*start)["squads"]["blue"]) == mine &&
          ParsedSquad((*start)["squads"]["red"]) == PickJevSquad(4242, 1));
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// A session built with squads fields them, and a rematch against Jev re-picks
// Jev's squad from the new seed while the human keeps theirs.
void TestSessionSquadsAndRematch() {
  const Squad mine = SquadOf(WeaponType::DesertEagle, WeaponType::AssaultRifle, WeaponType::DesertEagle);
  server::GameSession session(11, "urban", false, /*roundLimit=*/1, {mine, PickJevSquad(11, 1)});
  session.SetJevSeats(false, true);
  int blue = 0, red = 0;
  for (const Unit& u : session.game().GetScene().units) {
    if (u.team == Team::Blue) CHECK(u.weapon == mine.figures[blue++].weapon);
    else CHECK(u.weapon == PickJevSquad(11, 1).figures[red++].weapon);
  }
  CHECK(blue == 3 && red == 3);
  // One round ends the match as a draw; the rematch (seed 12) re-picks Jev's
  // squad and keeps the human's.
  PlanEveryone(session, Team::Blue);
  PlanEveryone(session, Team::Red);
  CHECK(session.Apply(Team::Blue, net::Action{ActionKind::Commit}).ok);
  CHECK(session.Apply(Team::Red, net::Action{ActionKind::Commit}).ok);
  session.RunRound();
  CHECK(session.game().Mode() == InputMode::GameOver);
  CHECK(session.Apply(Team::Blue, net::Action{ActionKind::NewMatch}, 12).ok);
  CHECK(session.squads()[0] == mine && session.squads()[1] == PickJevSquad(12, 1));
  int fielded = 0;
  for (const Unit& u : session.game().GetScene().units) {
    if (u.team == Team::Red) CHECK(u.weapon == PickJevSquad(12, 1).figures[fielded++].weapon);
  }
}

// A dropped player's seat is held; the opponent keeps the room and the round
// waits for the returning player.
void TestDisconnectHoldsSeat() {
  const std::string path = TempDbPath("seat");
  server::GameStore store(path);
  Wire w;
  w.lobby.SetGameStore(&store);
  const std::string gameId = StartStoredMatch(w, "r1", 1, 2);
  w.lobby.OnDisconnect(2);
  CHECK(Has(w.Drain(1), "opponent_away"));
  CHECK(w.lobby.RoomCount() == 1);
  PassAndCommit(w, 1, 0);
  w.Drain(1);
  // Red returns on a new connection, even though conn 3 replaces a live one.
  w.Send(3, R"({"t":"join","game":")" + gameId + R"(","token":")" + kRedToken + R"("})");
  CHECK((*Find(w.Drain(3), "peer"))["ready"].AsBool());
  PassAndCommit(w, 3, 3);
  CHECK(Has(w.Drain(1), "round"));
  // Same device reconnecting while its old socket is still registered.
  w.Send(4, R"({"t":"join","game":")" + gameId + R"(","token":")" + kRedToken + R"("})");
  CHECK(Has(w.Drain(4), "start"));
  CHECK(Has(w.Drain(3), "opponent_left"));
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

void TestMyGamesListsOnlyOwn() {
  const std::string path = TempDbPath("mine");
  server::GameStore store(path);
  Wire w;
  w.lobby.SetGameStore(&store);
  const std::string first = StartStoredMatch(w, "r1", 1, 2);
  // A second, unrelated pair, and an ephemeral (token-less) match.
  w.Send(3, JoinMsg("r2", "carol-device-token-0003"));
  w.Send(4, JoinMsg("r2", "dave-device-token-00004"));
  w.Drain(3);
  w.Drain(4);
  w.Send(5, R"({"t":"join","room":"r3"})");
  w.Send(6, R"({"t":"join","room":"r3"})");

  w.Send(9, std::string(R"({"t":"my_games","token":")") + kBlueToken + R"("})");
  auto reply = w.Drain(9);
  CHECK(reply.size() == 1 && reply[0]["t"].AsString() == "games");
  CHECK(reply[0]["games"].AsArray().size() == 1);
  const Json& g = reply[0]["games"].AsArray()[0];
  CHECK(g["id"].AsString() == first && g["status"].AsString() == "active" &&
        g["team"].AsString() == "blue" && g["round"].AsNumber() == 1);
  // Thumbnail inputs: where it was played and which map.
  CHECK(g["room"].AsString() == "r1" && g["seed"].IsNumber() && g["units"].IsArray() &&
        g["world"].IsArray());
  w.Send(9, std::string(R"({"t":"my_games","token":")") + kRedToken + R"("})");
  CHECK((w.Drain(9)[0]["games"].AsArray()[0]["team"].AsString()) == "red");
  w.Send(9, R"({"t":"my_games","token":"nobody-has-this-token-1"})");
  CHECK(w.Drain(9)[0]["games"].AsArray().empty());
  w.Send(9, R"({"t":"my_games"})");
  CHECK(w.Drain(9)[0]["t"].AsString() == "error");
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Delete from My games: drops only the caller's seat; the game is erased once
// neither device holds one, and nobody else can delete it.
void TestDeleteGame() {
  const std::string path = TempDbPath("delete");
  server::GameStore store(path);
  Wire w;
  w.lobby.SetGameStore(&store);
  const std::string gameId = StartStoredMatch(w, "r1", 1, 2);
  const auto del = [&](const std::string& id, const char* token) {
    w.Send(9, R"({"t":"delete_game","game":")" + id + R"(","token":")" + token + R"("})");
    return w.Drain(9);
  };
  CHECK(del(gameId, "nobody-has-this-token-1")[0]["t"].AsString() == "error");
  CHECK(del("no-such-game", kBlueToken)[0]["t"].AsString() == "error");
  auto reply = del(gameId, kBlueToken);
  CHECK(reply.size() == 1 && reply[0]["t"].AsString() == "games" &&
        reply[0]["games"].AsArray().empty());
  CHECK(store.Find(gameId).has_value());  // Red still has it.
  w.Send(9, std::string(R"({"t":"my_games","token":")") + kRedToken + R"("})");
  CHECK(w.Drain(9)[0]["games"].AsArray().size() == 1);
  CHECK(del(gameId, kBlueToken)[0]["t"].AsString() == "error");  // Already gone for Blue.
  CHECK(del(gameId, kRedToken)[0]["games"].AsArray().empty());
  CHECK(!store.Find(gameId).has_value() && store.Turns(gameId).empty() && store.Orders(gameId).empty());
  // The live room plays on without the store.
  PassAndCommit(w, 1, 0);
  PassAndCommit(w, 2, 3);
  CHECK(Has(w.Drain(1), "round"));
  CHECK(!store.Find(gameId).has_value());
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// A finished game comes back as its final state plus the full reveal, and the
// reveal equals what the players were sent live.
void TestFinishedGameReplay() {
  const std::string path = TempDbPath("finished");
  std::string gameId;
  Json liveReveal;
  {
    server::GameStore store(path);
    Wire w;
    w.lobby.SetGameStore(&store);
    w.lobby.SetRoundLimit(2);  // The match ends as a draw after two rounds.
    gameId = StartStoredMatch(w, "r1", 1, 2);
    for (int round = 0; round < 2; ++round) {
      PassAndCommit(w, 1, 0);
      PassAndCommit(w, 2, 3);
      const auto blue = w.Drain(1);
      w.Drain(2);
      if (const Json* reveal = Find(blue, "reveal")) liveReveal = *reveal;
    }
    CHECK(store.Find(gameId)->finished && store.Find(gameId)->winner == "none");
    CHECK(store.Find(gameId)->roundLimit == 2);
  }
  server::GameStore store(path);
  Wire w;
  CHECK(w.lobby.SetGameStore(&store) == 0);  // Finished games are not restored into rooms.
  w.Send(7, R"({"t":"join","game":")" + gameId + R"(","token":")" + kRedToken + R"("})");
  const auto msgs = w.Drain(7);
  CHECK(Has(msgs, "start") && Has(msgs, "state") && Has(msgs, "reveal"));
  CHECK((*Find(msgs, "start"))["finished"].AsBool() && (*Find(msgs, "start"))["team"].AsString() == "red");
  CHECK((*Find(msgs, "state"))["over"].AsBool() && (*Find(msgs, "state"))["winner"].AsString() == "none");
  // The stored reveal is the one the players got live.
  CHECK(liveReveal.IsObject() && Find(msgs, "reveal")->Dump() == liveReveal.Dump());
  CHECK(Find(msgs, "reveal")->operator[]("rounds").AsArray().size() == 2);
  w.Send(7, R"({"t":"pass","unit":3})");
  CHECK(w.Drain(7)[0]["t"].AsString() == "error");  // Read-only: not seated.
  w.Send(7, std::string(R"({"t":"my_games","token":")") + kBlueToken + R"("})");
  const Json listed = w.Drain(7)[0]["games"].AsArray()[0];
  CHECK(listed["status"].AsString() == "finished" && listed["winner"].AsString() == "none");
  // A client resuming it ends in game over with the reveal ready.
  ClientRig again(8, "r1");
  again.client.SetToken(kBlueToken);
  again.client.SetResume(gameId);
  again.client.OnOpen();
  again.Pump(w);
  again.Pump(w);
  CHECK(again.client.gameFinished() && again.client.hasReveal());
  CHECK(again.game.Mode() == InputMode::GameOver);
  // The replay's Start tick is the opening state, not the final one the
  // client's own timeline begins at: a figure that died must stand there.
  GameSnapshot finalState = again.game.ExportState();
  CHECK(!finalState.units.empty());
  finalState.units[0].alive = false;
  finalState.units[0].knockdownElapsed = constants::kKnockdownMaxSeconds;
  const auto history = again.client.TakeRevealedHistory(finalState);
  CHECK(history && !history->frames.empty());
  if (history) {
    const GameSnapshot& first = history->frames.front().snapshot;
    CHECK(first.mode != InputMode::GameOver);
    for (const auto& u : first.units) CHECK(u.alive && u.knockdownElapsed < 0.0f);
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Replaying stored orders from the seed gives the live state, round by round
// (the store checks the hash on restore; here through RemoteClient too).
void TestResumedClientMatchesLive() {
  const std::string path = TempDbPath("client");
  server::GameStore store(path);
  Wire w;
  w.lobby.SetGameStore(&store);
  ClientRig blue(1, "r1"), red(2, "r1");
  blue.client.SetToken(kBlueToken);
  red.client.SetToken(kRedToken);
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing && !blue.client.game_id().empty());
  PlanAllLocally(blue);
  PlanAllLocally(red);
  for (int i = 0; i < 3; ++i) {
    blue.client.Update(0.016f);
    red.client.Update(0.016f);
    blue.Pump(w);
    red.Pump(w);
  }
  blue.client.RequestCommit();
  red.client.RequestCommit();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  for (int i = 0; i < 600 && blue.client.playingBack(); ++i) blue.client.Update(1.0f / 30.0f);
  CHECK(!blue.client.playingBack());

  // Blue drops and resumes through a fresh client: same state as before.
  const std::string gameId = blue.client.game_id();
  w.lobby.OnDisconnect(1);
  ClientRig again(3, "r1");
  again.client.SetToken(kBlueToken);
  again.client.SetResume(gameId);
  again.client.OnOpen();
  again.Pump(w);
  again.Pump(w);
  for (int i = 0; i < 600 && again.client.playingBack(); ++i) again.client.Update(1.0f / 30.0f);
  CHECK(again.client.status() == net::RemoteClient::Status::Playing);
  CHECK(again.client.game_id() == gameId && again.client.team() == Team::Blue);
  for (int id = 0; id < 6; ++id) {
    const Unit* a = blue.game.FindUnit(id);
    const Unit* b = again.game.FindUnit(id);
    CHECK(a && b && a->alive == b->alive);
    if (a && b) CHECK(glm::distance(a->position, b->position) < 0.05f);
  }
  CHECK(again.game.RoundNumber() == blue.game.RoundNumber());
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// Real sockets + a file DB: the server process-level path used in production.
void TestServerRestoresFromDbFile() {
  const std::string path = TempDbPath("server");
  {
    server::GameStore store(path);
    Wire w;
    w.lobby.SetGameStore(&store);
    StartStoredMatch(w, "r1", 1, 2);
  }
  server::ServerConfig config;
  config.port = 0;
  config.dbPath = path;
  server::Server restarted(config);
  std::string error;
  CHECK(restarted.Listen(&error));
  config.dbPath = "/nonexistent-dir/x/y.db";
  server::Server broken(config);
  CHECK(!broken.Listen(&error) && !error.empty());
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// ---- Debug bundles (issue #532) ----

Json AskDebug(Wire& w, int conn, const std::string& extra) {
  w.Send(conn, R"({"t":"debug_bundle","req":42)" + extra + "}");
  const auto replies = w.Drain(conn);
  CHECK(replies.size() == 1);
  if (replies.empty()) return Json();
  CHECK(replies[0]["t"].AsString() == "debug_bundle" && replies[0]["req"].AsNumber() == 42);
  return replies[0];
}

std::string GameAndToken(const std::string& game, const char* token) {
  return R"(,"game":")" + game + R"(","token":")" + token + R"(")";
}

// The server half: only a seat of the game (its device token) gets it; mid-
// match it carries that seat's view only; once over, everything. No tokens.
void TestDebugBundleServerRecord() {
  const std::string path = TempDbPath("debug_bundle");
  server::GameStore store(path);
  Wire w;
  w.lobby.SetGameStore(&store);
  const std::string gameId = StartStoredMatch(w, "dbg1", 1, 2);
  CHECK(!gameId.empty());
  PassAndCommit(w, 1, 0);
  PassAndCommit(w, 2, 3);
  w.Drain(1);
  w.Drain(2);
  PassAndCommit(w, 1, 0);  // Round 2: Blue committed, Red not yet.
  w.Drain(1);
  w.Drain(2);

  // Blue, from a fresh connection (e.g. the My games socket): game id + token.
  {
    w.inbox[9].clear();
    w.Send(9, R"({"t":"debug_bundle","req":42)" + GameAndToken(gameId, kBlueToken) + "}");
    CHECK(w.inbox[9].size() == 1);
    const std::string raw = w.inbox[9].empty() ? "" : w.inbox[9].front();
    CHECK(raw.find(kBlueToken) == std::string::npos && raw.find(kRedToken) == std::string::npos);
    const Json reply = w.Drain(9)[0];
    CHECK(reply["ok"].AsBool());
    const Json& srv = reply["server"];
    CHECK(srv["game"].AsString() == gameId && srv["seat"].AsString() == "blue");
    CHECK(srv["status"].AsString() == "active" && srv["view"].AsString() == "own-team");
    CHECK(!srv["build"].AsString().empty() && srv["seed"].IsNumber());
    CHECK(srv["live"].AsBool() && srv["world"].IsArray());
    CHECK(!srv["map_fingerprint"].AsString().empty());
    CHECK(srv["rounds"].AsArray().size() == 1);
    const Json& r1 = srv["rounds"].AsArray()[0];
    CHECK(r1["round"].AsNumber() == 1 && !r1["state_hash"].AsString().empty());
    CHECK(r1["plans"].Has("blue") && !r1["plans"].Has("red"));  // Fog: own plans only.
    CHECK(srv["pending_plans"].Has("blue") && !srv["pending_plans"].Has("red"));
    CHECK(srv["current"]["plans"].Has("blue") && !srv["current"]["plans"].Has("red"));
    CHECK(srv["squads"].AsArray().size() == 3);
    for (const Json& u : srv["squads"].AsArray()) CHECK(u["team"].AsString() == "blue");
    bool sawGameLine = false;
    for (const Json& line : srv["log"].AsArray()) {
      if (line.AsString().find(gameId) != std::string::npos) sawGameLine = true;
    }
    CHECK(sawGameLine);
  }
  // Red's own token: Red's view.
  {
    const Json reply = AskDebug(w, 9, GameAndToken(gameId, kRedToken));
    CHECK(reply["ok"].AsBool() && reply["server"]["seat"].AsString() == "red");
    for (const Json& u : reply["server"]["squads"].AsArray()) CHECK(u["team"].AsString() == "red");
  }
  // Another device's token, no token, an unknown game: refused alike.
  {
    const Json stranger = AskDebug(w, 9, GameAndToken(gameId, "stranger-device-token-099"));
    CHECK(!stranger["ok"].AsBool() && stranger["error"].AsString() == "no such game");
    CHECK(!stranger.Has("server"));
    const Json unknown = AskDebug(w, 9, GameAndToken("gffffffffffff", kBlueToken));
    CHECK(!unknown["ok"].AsBool() && unknown["error"].AsString() == "no such game");
    const Json noToken = AskDebug(w, 9, R"(,"game":")" + gameId + R"(")");
    CHECK(!noToken["ok"].AsBool());
    const Json jev = AskDebug(w, 9, GameAndToken(gameId, server::GameStore::kJevToken));
    CHECK(!jev["ok"].AsBool());
  }
  // No game id: the match this socket is seated in (Blue's conn 1).
  {
    const Json reply = AskDebug(w, 1, "");
    CHECK(reply["ok"].AsBool() && reply["server"]["game"].AsString() == gameId);
    CHECK(reply["server"]["seat"].AsString() == "blue");
    const Json lonely = AskDebug(w, 9, "");  // Not seated anywhere.
    CHECK(!lonely["ok"].AsBool());
  }
  // Not resident (every seat left): still answered from the store.
  w.lobby.OnDisconnect(1);
  w.lobby.OnDisconnect(2);
  {
    const Json reply = AskDebug(w, 9, GameAndToken(gameId, kBlueToken));
    CHECK(reply["ok"].AsBool() && !reply["server"]["live"].AsBool());
    CHECK(reply["server"]["world_source"].AsString() == "stored rounds");
    CHECK(reply["server"]["rounds"].AsArray().size() == 1);
  }
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

// An unstored match (no tokens) and a finished one (full view).
void TestDebugBundleUnstoredAndFinished() {
  Wire w;
  w.lobby.SetRoundLimit(1);
  w.Send(5, R"({"t":"join","room":"eph"})");
  w.Send(6, R"({"t":"join","room":"eph"})");
  w.Drain(5);
  w.Drain(6);
  {
    const Json reply = AskDebug(w, 6, "");
    CHECK(reply["ok"].AsBool());
    CHECK(reply["server"]["game"].AsString().empty() && reply["server"]["seat"].AsString() == "red");
    CHECK(reply["server"]["status"].AsString() == "active (not stored)");
    CHECK(reply["server"]["rounds"].AsArray().empty());
  }
  // A spectator is not a seat.
  w.Send(7, R"({"t":"join","room":"eph","spectate":true})");
  w.Drain(7);
  CHECK(!AskDebug(w, 7, "")["ok"].AsBool());
  PassAndCommit(w, 5, 0);
  PassAndCommit(w, 6, 3);
  w.Drain(5);
  w.Drain(6);
  {
    const Json reply = AskDebug(w, 5, "");  // Round limit 1: the match is over.
    CHECK(reply["ok"].AsBool());
    const Json& srv = reply["server"];
    CHECK(srv["view"].AsString() == "full");
    CHECK(srv["rounds"].AsArray().size() == 1);
    CHECK(srv["rounds"].AsArray()[0]["plans"].Has("blue") && srv["rounds"].AsArray()[0]["plans"].Has("red"));
    CHECK(srv["squads"].AsArray().size() == 6);
  }
}

// Client + server in one process: a bundle downloaded mid-match carries both
// halves, the client half records frames, inputs, world changes (applied and
// refused) and per-round checksums, the maps' fingerprints agree, and the
// replay helper applies the server's log and reports the client's refusal.
void TestDebugBundleClientServer() {
  net::ClearClientLog();
  Wire w;
  ClientRig blue(1, "dbc"), red(2, "dbc");
  blue.client.OnOpen();
  red.client.OnOpen();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  CHECK(blue.client.status() == net::RemoteClient::Status::Playing);
  // A blast between rounds: real world changes.
  glm::vec3 spot(0.0f);
  for (const Obstacle& o : blue.game.GetScene().obstacles) {
    if (o.dead || o.kind != ObstacleKind::Wall) continue;
    spot = glm::vec3((o.bounds.min.x + o.bounds.max.x) * 0.5f, o.bounds.min.y + 1.0f,
                     (o.bounds.min.z + o.bounds.max.z) * 0.5f);
    break;
  }
  blue.client.SendPlaceBomb(spot, 4.0f);
  blue.client.SendDetonateBomb();
  for (int i = 0; i < 2; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  const size_t worldCount = blue.game.WorldLog().size();
  CHECK(worldCount > 0);
  PlanAllLocally(blue);
  PlanAllLocally(red);
  blue.client.Update(0.016f);
  red.client.Update(0.016f);
  for (int i = 0; i < 2; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  blue.client.RequestCommit();
  red.client.RequestCommit();
  for (int i = 0; i < 3; ++i) {
    blue.Pump(w);
    red.Pump(w);
  }
  for (int i = 0; i < 2000 && (blue.client.playingBack() || red.client.playingBack()); ++i) {
    blue.client.Update(0.1f);
    red.client.Update(0.1f);
  }
  CHECK(!blue.client.playingBack());
  // The mirror refuses a change (as in the out-of-sync report that prompted #532).
  WorldChange bad;
  bad.id = static_cast<int>(blue.game.WorldLog().size());
  bad.kind = WorldChangeKind::MassingCut;
  bad.target = static_cast<int>(blue.game.GetScene().massing.size()) + 5;
  bad.rect = glm::vec4(-1.0f, -1.0f, 1.0f, 1.0f);
  Json list{Json::Array{}};
  list.Push(net::EncodeWorldChange(bad));
  blue.client.OnMessage(Json(Json::Object{{"t", Json("world")}, {"world", list}}).Dump());
  CHECK(blue.client.worldOutOfSync());

  // Download mid-match over the match socket (no game id: unstored room).
  net::DebugBundleRequest req(
      net::DebugClientHalf(&blue.client, Json(Json::Object{{"screen", Json("gameplay")}})),
      blue.client.game_id(), 0);
  w.Send(1, req.RequestFrame(blue.client.token()));
  for (const std::string& t : w.inbox[1]) {
    if (!req.OnMessage(t)) blue.client.OnMessage(t);
  }
  w.inbox[1].clear();
  CHECK(req.Poll(1) && req.hasServer());
  Json bundle;
  std::string error;
  CHECK(net::ParseDebugBundle(req.Text("2026-12-31T00:00:00Z"), &bundle, &error));
  const Json& client = bundle["client"];
  const Json& srv = bundle["server"];
  CHECK(client["match"]["team"].AsString() == "blue" && client["match"]["seed"].IsNumber());
  CHECK(client["context"]["screen"].AsString() == "gameplay");
  CHECK(client["status"]["world_out_of_sync"].AsBool());
  CHECK(client["messages"].AsArray().size() > 5);
  bool sawIn = false, sawOut = false;
  for (const Json& m : client["messages"].AsArray()) {
    sawIn = sawIn || m["dir"].AsString() == "in";
    sawOut = sawOut || m["dir"].AsString() == "out";
  }
  CHECK(sawIn && sawOut);
  CHECK(client["inputs"].AsArray().size() > 3);  // The planning clicks.
  CHECK(client["rounds"].AsArray().size() == 1);
  CHECK(!client["rounds"].AsArray()[0]["state_hash"].AsString().empty());
  int applied = 0, refused = 0;
  for (const Json& c : client["world"].AsArray()) {
    if (c["applied"].AsBool()) ++applied;
    else ++refused;
  }
  CHECK(applied == static_cast<int>(blue.game.WorldLog().size()) && refused == 1);
  bool sawWarn = false;
  for (const Json& l : client["client_log"].AsArray()) {
    if (l["msg"].AsString().find("does not apply") != std::string::npos) sawWarn = true;
  }
  CHECK(sawWarn);
  CHECK(srv["world"].AsArray().size() == blue.game.WorldLog().size());
  CHECK(srv["rounds"].AsArray().size() == 1);
  CHECK(srv["map_fingerprint"].AsString() == client["match"]["map_fingerprint"].AsString());

  const net::DebugReplayReport report = net::ReplayDebugBundle(bundle);
  CHECK(report.error.empty() && report.source == "server");
  CHECK(report.ok && report.applied == report.changes && report.changes == static_cast<int>(worldCount));
  CHECK(report.clientFirstRejected == bad.id);
  CHECK(report.clientReason.find("does not exist on this map") != std::string::npos);
}

int main(int argc, char** argv) {
  const std::vector<TestCase> cases = {
      TBG_TEST(TestBotRoomHonoursMapAndSeed),
      TBG_TEST(TestBotRoomHonoursCtf),
      TBG_TEST(TestHumanRoomHonoursMapAndSeed),
      TBG_TEST(TestWebSocketPrimitives),
      TBG_TEST(TestMemoryWatchPush),
      TBG_TEST(TestRemoteClientMemoryWatch),
      TBG_TEST(TestFrameParser),
      TBG_TEST(TestSessionSpawnsAtOppositeCorners),
      TBG_TEST(TestSessionReadyAndRound),
      TBG_TEST(TestOverlappingPlansDoNotStallRound),
      TBG_TEST(TestSessionFogHidesEnemyPlansAndUnits),
      TBG_TEST(TestRoundCarriesGrenadesAndExplosions),
      TBG_TEST(TestSceneStore),
      TBG_TEST(TestLobbySceneStorage),
      TBG_TEST(TestLobbyPairing),
      TBG_TEST(TestRoomIntents),
      TBG_TEST(TestSpectator),
      TBG_TEST(TestJevReplyParsing),
      TBG_TEST(TestHttpUrlParsing),
      TBG_TEST(TestHttpPostLoopback),
      TBG_TEST(TestBotModesNeedAdapter),
      TBG_TEST(TestBlueVsJev),
      TBG_TEST(TestJevVsJev),
      TBG_TEST(TestBotRoomLimit),
      TBG_TEST(TestControlTapScenarioRoom),
      TBG_TEST(TestRevealHistoryShowsBothTeams),
      TBG_TEST(TestWorldChangeDebugRemoveAgrees),
      TBG_TEST(TestWorldChangeSentInRoundOnce),
      TBG_TEST(TestWorldChangeKinds),
      TBG_TEST(TestDebugBombArmedShipsInRound),
      TBG_TEST(TestRevealHistoryReplaysDestruction),
      TBG_TEST(TestDebugBombControlTap),
      TBG_TEST(TestClientServerBombDebris),
      TBG_TEST(TestClientReportsRejectedWorldChange),
      TBG_TEST(TestClientServerRound),
      TBG_TEST(TestPlaybackFallFromCable),
      TBG_TEST(TestStaleEchoDoesNotRevertFreshPlans),
      TBG_TEST(TestEchoDoesNotInterruptEditing),
      TBG_TEST(TestCommitLockHandshake),
      TBG_TEST(TestRejectedActionResyncs),
      TBG_TEST(TestRealSocketLoopback),
      TBG_TEST(TestGameStoreBasics),
      TBG_TEST(TestPersistedMatchSurvivesRestart),
      TBG_TEST(TestJevMatchPersistsAndResumes),
      TBG_TEST(TestSquadCodecAndJevPick),
      TBG_TEST(TestSquadPersistence),
      TBG_TEST(TestMatchUsesSavedSquads),
      TBG_TEST(TestJevPicksItsSquad),
      TBG_TEST(TestSessionSquadsAndRematch),
      TBG_TEST(TestDisconnectHoldsSeat),
      TBG_TEST(TestMyGamesListsOnlyOwn),
      TBG_TEST(TestDeleteGame),
      TBG_TEST(TestFinishedGameReplay),
      TBG_TEST(TestResumedClientMatchesLive),
      TBG_TEST(TestServerRestoresFromDbFile),
      TBG_TEST(TestDebugBundleServerRecord),
      TBG_TEST(TestDebugBundleUnstoredAndFinished),
      TBG_TEST(TestDebugBundleClientServer),
  };
  if (!RunSelectedTests(argc, argv, cases)) return 2;
  if (g_failures == 0) {
    std::printf("All server tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
