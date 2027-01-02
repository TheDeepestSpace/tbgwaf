// Lobby + room machines (docs/persistence.md, "Rooms"): tickets, store write
// mirroring, and whole matches through both room launchers over real sockets
// -- "inprocess" (one server plays everything) and "machines" against a fake
// Fly Machines API whose "machines" are real room-mode servers on 127.0.0.N.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <filesystem>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "net/Json.h"
#include "server/GameStore.h"
#include "server/RoomTicket.h"
#include "server/Server.h"
#include "test_shard.h"
#include "test_util.h"

using namespace tactics;
using tactics::net::Json;

namespace {

const char* kBlueToken = "blue-device-token-0001";
const char* kRedToken = "red-device-token-00002";
const char* kSecret = "test-room-secret";

std::string TempDbPath(const char* name) {
  const std::string path = (std::filesystem::temp_directory_path() /
                            (std::string("tbgwaf_rooms_") + name + "_" + std::to_string(::getpid()) + ".db"))
                               .string();
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
  return path;
}

void RemoveDb(const std::string& path) {
  for (const char* suffix : {"", "-wal", "-shm"}) std::remove((path + suffix).c_str());
}

uint16_t FreePort() {
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  bind(fd, reinterpret_cast<sockaddr*>(&a), sizeof a);
  socklen_t len = sizeof a;
  getsockname(fd, reinterpret_cast<sockaddr*>(&a), &len);
  close(fd);
  return ntohs(a.sin_port);
}

int Connect(const std::string& ip, uint16_t port) {
  const int fd = socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in a{};
  a.sin_family = AF_INET;
  a.sin_port = htons(port);
  inet_pton(AF_INET, ip.c_str(), &a.sin_addr);
  if (connect(fd, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0) {
    close(fd);
    return -1;
  }
  return fd;
}

bool SendAll(int fd, const std::string& s) {
  size_t sent = 0;
  while (sent < s.size()) {
    const ssize_t n = send(fd, s.data() + sent, s.size() - sent, MSG_NOSIGNAL);
    if (n <= 0) return false;
    sent += static_cast<size_t>(n);
  }
  return true;
}

// One whole HTTP exchange (the server closes after answering).
std::string HttpRaw(const std::string& ip, uint16_t port, const std::string& request) {
  const int fd = Connect(ip, port);
  if (fd < 0) return "";
  SendAll(fd, request);
  std::string out;
  for (;;) {
    pollfd p{fd, POLLIN, 0};
    if (poll(&p, 1, 5000) <= 0) break;
    char buf[4096];
    const ssize_t n = recv(fd, buf, sizeof buf, 0);
    if (n <= 0) break;
    out.append(buf, static_cast<size_t>(n));
  }
  close(fd);
  return out;
}

std::string UpgradeRequest(const std::string& path) {
  return "GET " + path +
         " HTTP/1.1\r\nHost: x\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
         "Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==\r\nSec-WebSocket-Version: 13\r\n\r\n";
}

// Minimal blocking browser-like WebSocket client.
struct WsClient {
  int fd = -1;
  std::string buf;
  ~WsClient() { Close(); }
  void Close() {
    if (fd >= 0) close(fd);
    fd = -1;
    buf.clear();
  }
  // True on "101 Switching Protocols"; *head gets the response head either way.
  bool Open(const std::string& ip, uint16_t port, const std::string& path, std::string* head = nullptr) {
    Close();
    fd = Connect(ip, port);
    if (fd < 0) return false;
    SendAll(fd, UpgradeRequest(path));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
    while (buf.find("\r\n\r\n") == std::string::npos && std::chrono::steady_clock::now() < deadline) {
      if (!Read(200)) break;
    }
    const size_t end = buf.find("\r\n\r\n");
    if (end == std::string::npos) return false;
    const std::string h = buf.substr(0, end);
    if (head) *head = buf;
    buf.erase(0, end + 4);
    return h.find("101 Switching Protocols") != std::string::npos;
  }
  bool Read(int timeoutMs) {
    pollfd p{fd, POLLIN, 0};
    if (poll(&p, 1, timeoutMs) <= 0) return false;
    char tmp[65536];
    const ssize_t n = recv(fd, tmp, sizeof tmp, 0);
    if (n <= 0) return false;
    buf.append(tmp, static_cast<size_t>(n));
    return true;
  }
  void Send(const std::string& text) {
    std::string out;
    out.push_back(static_cast<char>(0x81));
    const char mask[4] = {0x11, 0x22, 0x33, 0x44};
    if (text.size() < 126) {
      out.push_back(static_cast<char>(0x80 | text.size()));
    } else {
      out.push_back(static_cast<char>(0x80 | 126));
      out.push_back(static_cast<char>(text.size() >> 8));
      out.push_back(static_cast<char>(text.size() & 0xFF));
    }
    out.append(mask, 4);
    for (size_t i = 0; i < text.size(); ++i) out.push_back(text[i] ^ mask[i % 4]);
    SendAll(fd, out);
  }
  // Next text message (pings are answered, other frames skipped).
  std::optional<Json> Next(int timeoutMs = 10000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    for (;;) {
      if (buf.size() >= 2) {
        const uint8_t op = static_cast<uint8_t>(buf[0]) & 0x0F;
        uint64_t len = static_cast<uint8_t>(buf[1]) & 0x7F;
        size_t at = 2;
        if (len == 126 && buf.size() >= 4) {
          len = (uint64_t(uint8_t(buf[2])) << 8) | uint8_t(buf[3]);
          at = 4;
        } else if (len == 127 && buf.size() >= 10) {
          len = 0;
          for (int i = 0; i < 8; ++i) len = (len << 8) | uint8_t(buf[2 + i]);
          at = 10;
        } else if (len >= 126) {
          at = 0;
        }
        if (at && buf.size() >= at + len) {
          const std::string payload = buf.substr(at, len);
          buf.erase(0, at + len);
          if (op == 0x8) return std::nullopt;  // Closed.
          if (op == 0x1) {
            Json j;
            if (Json::Parse(payload, &j)) return j;
          }
          continue;
        }
      }
      const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - std::chrono::steady_clock::now());
      if (left.count() <= 0 || !Read(static_cast<int>(left.count()))) return std::nullopt;
    }
  }
  std::optional<Json> WaitFor(const std::string& type, int timeoutMs = 15000) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs);
    while (std::chrono::steady_clock::now() < deadline) {
      auto m = Next(static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(
                                          deadline - std::chrono::steady_clock::now())
                                          .count()));
      if (!m) return std::nullopt;
      if ((*m)["t"].AsString() == type) return m;
    }
    return std::nullopt;
  }
};

// What the page's tbgwaf_ws_open does: join at the lobby, follow a redirect
// to the room with the same join. Returns the first reply that is not a
// redirect; *redirected says whether one happened.
std::optional<Json> JoinViaLobby(WsClient& c, uint16_t lobbyPort, const std::string& join,
                                 bool* redirected = nullptr) {
  if (redirected) *redirected = false;
  if (!c.Open("127.0.0.1", lobbyPort, "/")) return std::nullopt;
  c.Send(join);
  auto reply = c.Next(20000);
  if (!reply || (*reply)["t"].AsString() != "redirect") return reply;
  if (redirected) *redirected = true;
  const std::string url = (*reply)["url"].AsString();  // ws://ip:port/room?ticket=...
  const size_t hostAt = url.find("//") + 2;
  const size_t colon = url.find(':', hostAt), slash = url.find('/', hostAt);
  const std::string ip = url.substr(hostAt, colon - hostAt);
  const uint16_t port = static_cast<uint16_t>(std::stoi(url.substr(colon + 1, slash - colon - 1)));
  if (!c.Open(ip, port, url.substr(slash))) return std::nullopt;
  c.Send(join);
  return c.Next(20000);
}

std::string Join(const std::string& fields, const char* token) {
  return R"({"t":"join",)" + fields + R"(,"token":")" + token + R"("})";
}

void PassAndCommit(WsClient& c, int firstUnit) {
  for (int i = 0; i < 3; ++i) c.Send(R"({"t":"pass","unit":)" + std::to_string(firstUnit + i) + "}");
  c.Send(R"({"t":"commit"})");
}

// Polls the lobby's database (writes from a room arrive asynchronously).
bool WaitForTurns(const std::string& db, const std::string& gameId, size_t turns) {
  for (int i = 0; i < 100; ++i) {
    server::GameStore store(db);
    if (store.Turns(gameId).size() >= turns) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  }
  return false;
}

const char* kStats = "test-stats-token";

// GET /internal/stats as the dashboard does; `token` "" sends no credential.
std::string Stats(const std::string& ip, uint16_t port, const std::string& token) {
  return HttpRaw(ip, port,
                 "GET /internal/stats HTTP/1.1\r\nHost: x\r\n" +
                     (token.empty() ? "" : "X-Tbgwaf-Secret: " + token + "\r\n") + "\r\n");
}

Json StatsBody(const std::string& response) {
  Json body;
  const size_t at = response.find("\r\n\r\n");
  if (at != std::string::npos) Json::Parse(response.substr(at + 4), &body);
  return body;
}

// A server running its own loop on a thread.
struct Running {
  std::unique_ptr<server::Server> srv;
  std::thread thread;
  bool Start(server::ServerConfig config) {
    srv = std::make_unique<server::Server>(std::move(config));
    std::string error;
    if (!srv->Listen(&error)) {
      std::fprintf(stderr, "listen failed: %s\n", error.c_str());
      return false;
    }
    server::Server* s = srv.get();
    thread = std::thread([s] { s->Run(); });
    return true;
  }
  void Stop() {
    if (!srv) return;
    srv->Stop();
    thread.join();
    srv.reset();
  }
  ~Running() { Stop(); }
};

// Fake Fly Machines API: creating a machine boots a real room-mode server on
// its own loopback address (127.0.0.2, .3, ...), all on one port.
class FakeMachinesApi {
 public:
  uint16_t port = 0;
  uint16_t roomPort = 0;
  int roomIdleMs = 600000;
  std::atomic<bool> failNextStart{false};
  std::atomic<int> created{0};

  bool Start() {
    port = FreePort();
    roomPort = FreePort();
    listenFd_ = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(listenFd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (bind(listenFd_, reinterpret_cast<sockaddr*>(&a), sizeof a) != 0 || listen(listenFd_, 16) != 0) return false;
    thread_ = std::thread([this] { Loop(); });
    return true;
  }
  void Shutdown() {
    stop_ = true;
    if (thread_.joinable()) thread_.join();
    close(listenFd_);
    std::lock_guard<std::mutex> lock(mu_);
    for (auto& [id, m] : machines_) m.server.Stop();
  }
  ~FakeMachinesApi() { Shutdown(); }
  // The machine dies as far as the platform is concerned (its server keeps
  // running until destroyed, like a wedged VM).
  void Crash(const std::string& id) {
    std::lock_guard<std::mutex> lock(mu_);
    machines_[id].state = "stopped";
  }
  int Live() {
    std::lock_guard<std::mutex> lock(mu_);
    int n = 0;
    for (auto& [id, m] : machines_) n += m.state == "started";
    return n;
  }
  std::string Ip(const std::string& id) {
    std::lock_guard<std::mutex> lock(mu_);
    return machines_[id].ip;
  }

 private:
  struct Machine {
    std::string id, ip, room, state;
    Running server;
  };

  void Loop() {
    while (!stop_) {
      pollfd p{listenFd_, POLLIN, 0};
      if (poll(&p, 1, 100) <= 0) continue;
      const int c = accept(listenFd_, nullptr, nullptr);
      if (c < 0) continue;
      std::string in;
      size_t need = std::string::npos;
      for (;;) {
        pollfd q{c, POLLIN, 0};
        if (poll(&q, 1, 5000) <= 0) break;
        char buf[8192];
        const ssize_t n = recv(c, buf, sizeof buf, 0);
        if (n <= 0) break;
        in.append(buf, static_cast<size_t>(n));
        const size_t end = in.find("\r\n\r\n");
        if (end != std::string::npos && need == std::string::npos) {
          const size_t cl = in.find("Content-Length: ");
          const size_t len = cl == std::string::npos || cl > end ? 0 : std::stoul(in.substr(cl + 16));
          need = end + 4 + len;
        }
        if (need != std::string::npos && in.size() >= need) break;
      }
      const size_t sp1 = in.find(' '), sp2 = in.find(' ', sp1 + 1);
      const std::string method = in.substr(0, sp1);
      std::string path = in.substr(sp1 + 1, sp2 - sp1 - 1);
      const std::string query = path.find('?') == std::string::npos ? "" : path.substr(path.find('?') + 1);
      path = path.substr(0, path.find('?'));
      const size_t end = in.find("\r\n\r\n");
      const std::string body = end == std::string::npos ? "" : in.substr(end + 4);
      int status = 200;
      const std::string reply = Handle(method, path, query, body, &status);
      const std::string response = "HTTP/1.1 " + std::to_string(status) +
                                   " X\r\nContent-Type: application/json\r\nConnection: close\r\nContent-Length: " +
                                   std::to_string(reply.size()) + "\r\n\r\n" + reply;
      SendAll(c, response);
      close(c);
    }
  }

  Json Describe(const Machine& m) {
    Json j;
    j.Set("id", m.id);
    j.Set("state", m.state);
    j.Set("private_ip", m.ip);
    Json meta;
    meta.Set("tbgwaf_room", m.room);
    Json config;
    config.Set("metadata", meta);
    j.Set("config", config);
    return j;
  }

  std::string Handle(const std::string& method, const std::string& path, const std::string& query,
                     const std::string& body, int* status) {
    (void)query;
    const std::string base = "/v1/apps/rooms/machines";
    if (path.rfind(base, 0) != 0) {
      *status = 404;
      return "{}";
    }
    const std::string rest = path.substr(base.size());  // "", "/<id>", "/<id>/wait"
    std::lock_guard<std::mutex> lock(mu_);
    if (method == "POST" && rest.empty()) {
      if (failNextStart.exchange(false)) {
        *status = 500;
        return R"({"error":"no capacity"})";
      }
      Json request;
      Json::Parse(body, &request);
      const Json& env = request["config"]["env"];
      const int n = created++;
      Machine& m = machines_["m" + std::to_string(n)];
      m.id = "m" + std::to_string(n);
      m.ip = "127.0.0." + std::to_string(n + 2);
      m.room = env["TBGWAF_ROOM_NAME"].AsString();
      m.state = "started";
      server::ServerConfig rc;
      rc.port = roomPort;
      rc.bindAddress = m.ip;
      rc.mode = env["TBGWAF_MODE"].AsString();
      rc.roomSecret = env["TBGWAF_ROOM_SECRET"].AsString();
      rc.lobbyUrl = env["TBGWAF_LOBBY_URL"].AsString();
      rc.machineId = m.id;
      rc.roomName = m.room;
      rc.statsToken = env["TBGWAF_STATS_TOKEN"].IsString() ? env["TBGWAF_STATS_TOKEN"].AsString() : "";
      rc.roomIdleMs = roomIdleMs;
      if (!m.server.Start(rc)) {
        *status = 500;
        return "{}";
      }
      return Describe(m).Dump();
    }
    if (method == "GET" && rest.empty()) {
      Json list{Json::Array{}};
      for (auto& [mid, machine] : machines_) {
        if (machine.state != "destroyed") list.Push(Describe(machine));
      }
      return list.Dump();
    }
    const size_t slash = rest.find('/', 1);
    const std::string id = rest.substr(1, slash == std::string::npos ? std::string::npos : slash - 1);
    if (!machines_.count(id)) {
      *status = 404;
      return "{}";
    }
    Machine& m = machines_[id];
    if (method == "GET" && slash != std::string::npos) return R"({"ok":true})";  // /wait
    if (method == "GET") return Describe(m).Dump();
    if (method == "DELETE") {
      m.server.Stop();
      m.state = "destroyed";
      return R"({"ok":true})";
    }
    *status = 405;
    return "{}";
  }

 private:
  int listenFd_ = -1;
  std::atomic<bool> stop_{false};
  std::thread thread_;
  std::mutex mu_;
  std::map<std::string, Machine> machines_;
};

server::ServerConfig MachinesLobbyConfig(const FakeMachinesApi& api, uint16_t lobbyPort,
                                         const std::string& db, int cap) {
  server::ServerConfig cfg;
  cfg.port = lobbyPort;
  cfg.bindAddress = "127.0.0.1";
  cfg.dbPath = db;
  cfg.roomLauncher = "machines";
  cfg.roomSecret = kSecret;
  cfg.router.roomCap = cap;
  cfg.router.sweepMs = 3600 * 1000;
  cfg.machines.apiUrl = "http://127.0.0.1:" + std::to_string(api.port);
  cfg.machines.app = "rooms";
  cfg.machines.token = "test-token";
  cfg.machines.image = "registry.fly.io/test:img";
  cfg.machines.roomUrlTemplate = "http://{private_ip}:" + std::to_string(api.roomPort);
  cfg.machines.clientUrlTemplate = "ws://{private_ip}:" + std::to_string(api.roomPort);
  cfg.machines.startTimeoutS = 10;
  cfg.machines.env = {{"TBGWAF_LOBBY_URL", "http://127.0.0.1:" + std::to_string(lobbyPort)},
                      {"TBGWAF_ROOM_SECRET", kSecret},
                      {"TBGWAF_STATS_TOKEN", kStats}};
  cfg.statsToken = kStats;
  return cfg;
}

// ---- Tests ----

void TestSha256AndHmac() {
  CHECK(server::HexEncode(server::Sha256("abc")) ==
        "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  CHECK(server::HexEncode(server::Sha256("")) ==
        "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
  CHECK(server::HexEncode(server::Sha256(std::string(1000, 'a'))) ==
        "41edece42d63e8d9bf515a9ba6932e1c20cbc9f5a5d134645adb5db1b9737ea3");
  // RFC 4231 test case 2.
  CHECK(server::HexEncode(server::HmacSha256("Jefe", "what do ya want for nothing?")) ==
        "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843");
}

void TestTickets() {
  server::RoomTicket t;
  t.room = "ABCDE";
  t.machine = "m0";
  t.expiresMs = 2000;
  t.nonce = "42";
  const std::string ticket = server::IssueRoomTicket(kSecret, t);
  server::RoomTicket out;
  std::string why;
  CHECK(server::VerifyRoomTicket(kSecret, ticket, 1000, &out, &why));
  CHECK(out.room == "ABCDE" && out.machine == "m0" && out.expiresMs == 2000);
  CHECK(!server::VerifyRoomTicket(kSecret, ticket, 2001, &out, &why) && why == "ticket expired");
  CHECK(!server::VerifyRoomTicket("other-secret", ticket, 1000, &out, &why));
  CHECK(!server::VerifyRoomTicket("", ticket, 1000, &out, &why));
  std::string tampered = ticket;
  tampered.replace(0, 5, "ZZZZZ");  // Someone else's room, same signature.
  CHECK(!server::VerifyRoomTicket(kSecret, tampered, 1000, &out, &why) && why == "bad ticket signature");
  CHECK(!server::VerifyRoomTicket(kSecret, "garbage", 1000, &out, &why));
  CHECK(!server::VerifyRoomTicket(kSecret, "", 1000, &out, &why));
}

// A room's in-memory store mirrors every write; replaying the events into
// the lobby's store gives the same rows.
void TestStoreWriteEventsMirror() {
  server::GameStore room(":memory:"), lobby(":memory:");
  std::vector<std::string> events;
  room.SetWriteHook([&](const std::string& e) { events.push_back(e); });
  server::GameStore::Game g;
  g.id = "g0123456789ab";
  g.room = "ROOMX";
  g.seed = 4242;
  g.mapKind = "hills";
  g.ctf = true;
  g.roundLimit = 7;
  CHECK(room.CreateGame(g, kBlueToken, kRedToken));
  CHECK(room.PutOrders(g.id, 1, 0, R"({"plans":[],"x":"\"q\""})"));
  CHECK(room.PutOrders(g.id, 1, 1, R"({"plans":[1.5]})"));
  server::GameStore::Turn turn;
  turn.round = 1;
  turn.messages[0] = "blue\nmsg";
  turn.messages[1] = "red";
  turn.messages[2] = "spec";
  turn.stateHash = "12345678901234567890";
  CHECK(room.PutTurn(g.id, turn, false, ""));
  CHECK(events.size() == 4);
  for (const std::string& e : events) CHECK(lobby.ApplyWriteEvent(e));
  CHECK(lobby.ApplyWriteEvent(events[0]));  // A re-sent create is fine.
  const auto found = lobby.Find(g.id);
  CHECK(found && found->room == "ROOMX" && found->seed == 4242 && found->mapKind == "hills" &&
        found->ctf && found->roundLimit == 7 && found->round == 2);
  CHECK(lobby.Orders(g.id).size() == 2 && lobby.Orders(g.id)[0].json == R"({"plans":[],"x":"\"q\""})");
  const auto turns = lobby.Turns(g.id);
  CHECK(turns.size() == 1 && turns[0].messages[0] == "blue\nmsg" && turns[0].stateHash == turn.stateHash);
  const auto seats = lobby.Seats(g.id);
  CHECK(seats && (*seats)[0] == kBlueToken && (*seats)[1] == kRedToken);
  CHECK(room.Forget(g.id, kBlueToken));
  CHECK(events.size() == 5 && lobby.ApplyWriteEvent(events[4]));
  CHECK(!lobby.TeamOf(g.id, kBlueToken) && lobby.TeamOf(g.id, kRedToken));
  CHECK(lobby.ApplyWriteEvent(events[4]));  // Already forgotten: fine.
  CHECK(!lobby.ApplyWriteEvent(R"({"op":"nope","id":"x"})"));
  CHECK(!lobby.ApplyWriteEvent("not json"));
}

// The same match through either launcher: create + join by code, one
// resolved round, and the round stored in the lobby's database.
struct Match {
  std::string code, gameId;
  WsClient blue, red;
  bool redirected = false;
};

bool PlayFirstRound(uint16_t lobbyPort, const std::string& db, Match* m) {
  auto waiting = JoinViaLobby(m->blue, lobbyPort, Join(R"("intent":"create")", kBlueToken), &m->redirected);
  CHECK(waiting && (*waiting)["t"].AsString() == "waiting");
  if (!waiting || (*waiting)["t"].AsString() != "waiting") return false;
  m->code = (*waiting)["room"].AsString();
  auto redStart = JoinViaLobby(m->red, lobbyPort,
                               Join(R"("intent":"join","room":")" + m->code + "\"", kRedToken));
  CHECK(redStart && (*redStart)["t"].AsString() == "start" && (*redStart)["team"].AsString() == "red");
  auto blueStart = m->blue.WaitFor("start");
  CHECK(blueStart && (*blueStart)["team"].AsString() == "blue");
  if (!blueStart) return false;
  m->gameId = (*blueStart)["game"].AsString();
  CHECK(!m->gameId.empty());
  PassAndCommit(m->blue, 0);
  PassAndCommit(m->red, 3);
  CHECK(m->blue.WaitFor("round").has_value());
  CHECK(m->red.WaitFor("round").has_value());
  CHECK(WaitForTurns(db, m->gameId, 1));
  server::GameStore store(db);
  CHECK(store.Orders(m->gameId).size() == 2);
  return true;
}

void TestInProcessLauncherMatch() {
  const std::string db = TempDbPath("inprocess");
  const uint16_t port = FreePort();
  server::ServerConfig cfg;
  cfg.port = port;
  cfg.bindAddress = "127.0.0.1";
  cfg.dbPath = db;
  {
    Running lobby;
    CHECK(lobby.Start(cfg));
    Match m;
    CHECK(PlayFirstRound(port, db, &m));
    CHECK(!m.redirected);  // Today's behaviour: no room machines.
    // No room machines here: /room is not a thing.
    CHECK(HttpRaw("127.0.0.1", port, UpgradeRequest("/room?ticket=x")).find("404") != std::string::npos);
    // No stats token configured: the endpoint does not exist.
    CHECK(Stats("127.0.0.1", port, kStats).find("404") != std::string::npos);
  }
  cfg.statsToken = kStats;
  {
    Running lobby;
    CHECK(lobby.Start(cfg));
    CHECK(Stats("127.0.0.1", port, "").find("403") != std::string::npos);
    CHECK(Stats("127.0.0.1", port, "guess").find("403") != std::string::npos);
    CHECK(StatsBody(Stats("127.0.0.1", port, kStats))["players"].AsNumber() == 0);
    WsClient player;
    auto waiting = JoinViaLobby(player, port, Join(R"("intent":"create","room":"stats")", kBlueToken));
    CHECK(waiting && (*waiting)["t"].AsString() == "waiting");
    const Json body = StatsBody(Stats("127.0.0.1", port, kStats));
    CHECK(body["players"].AsNumber() == 1 && body["rooms"].IsArray() && body["rooms"].AsArray().size() == 1);
    if (body["rooms"].IsArray() && !body["rooms"].AsArray().empty()) {
      const Json& room = body["rooms"].AsArray()[0];
      CHECK(room["room"].AsString() == "stats" && room["players"].AsNumber() == 1);
    }
  }
  RemoveDb(db);
}

void TestMachinesLauncher() {
  const std::string db = TempDbPath("machines");
  FakeMachinesApi api;
  CHECK(api.Start());
  api.roomIdleMs = 1500;
  const uint16_t lobbyPort = FreePort();
  Running lobby;
  CHECK(lobby.Start(MachinesLobbyConfig(api, lobbyPort, db, /*cap=*/2)));

  // 1. A whole round on a room machine; the lobby has the writes.
  Match m;
  CHECK(PlayFirstRound(lobbyPort, db, &m));
  CHECK(m.redirected);
  CHECK(api.Live() == 1 && api.created == 1);

  // 2. Tickets: the lobby answers /room with fly-replay for a good ticket
  // only; the room machine itself refuses players without a valid one.
  server::RoomTicket t;
  t.room = m.code;
  t.machine = "m0";
  t.expiresMs = server::WallClockMs() + 60000;
  t.nonce = "1";
  const std::string good = server::IssueRoomTicket(kSecret, t);
  const std::string replay = HttpRaw("127.0.0.1", lobbyPort, UpgradeRequest("/room?ticket=" + good));
  CHECK(replay.find("fly-replay: app=rooms;instance=m0") != std::string::npos);
  CHECK(HttpRaw("127.0.0.1", lobbyPort, UpgradeRequest("/room?ticket=bad")).find("403") != std::string::npos);
  const std::string roomIp = api.Ip("m0");
  // Dashboard counts: the room machine has the two players; the lobby knows
  // which machine hosts which room.
  {
    const Json room = StatsBody(Stats(roomIp, api.roomPort, kStats));
    CHECK(room["role"].AsString() == "room" && room["players"].AsNumber() == 2);
    const Json atLobby = StatsBody(Stats("127.0.0.1", lobbyPort, kStats));
    CHECK(atLobby["players"].AsNumber() == 0 && atLobby["rooms"].AsArray().size() == 1);
    if (atLobby["rooms"].IsArray() && !atLobby["rooms"].AsArray().empty()) {
      CHECK(atLobby["rooms"].AsArray()[0]["room"].AsString() == m.code);
      CHECK(atLobby["rooms"].AsArray()[0]["machine"].AsString() == "m0");
    }
    CHECK(Stats(roomIp, api.roomPort, kSecret).find("403") != std::string::npos);
  }
  {
    WsClient probe;
    std::string head;
    CHECK(!probe.Open(roomIp, api.roomPort, "/", &head) && head.find("403") != std::string::npos);
    CHECK(!probe.Open(roomIp, api.roomPort, "/room?ticket=bad", &head) && head.find("403") != std::string::npos);
    server::RoomTicket expired = t;
    expired.expiresMs = server::WallClockMs() - 1;
    CHECK(!probe.Open(roomIp, api.roomPort, "/room?ticket=" + server::IssueRoomTicket(kSecret, expired), &head) &&
          head.find("ticket expired") != std::string::npos);
    server::RoomTicket elsewhere = t;
    elsewhere.machine = "m9";
    CHECK(!probe.Open(roomIp, api.roomPort, "/room?ticket=" + server::IssueRoomTicket(kSecret, elsewhere), &head) &&
          head.find("403") != std::string::npos);
    server::RoomTicket forged = t;
    CHECK(!probe.Open(roomIp, api.roomPort, "/room?ticket=" + server::IssueRoomTicket("guess", forged), &head));
    // Internal endpoints need the shared secret.
    CHECK(HttpRaw("127.0.0.1", lobbyPort,
                  "POST /internal/room-events HTTP/1.1\r\nHost: x\r\nContent-Length: 13\r\n\r\n{\"events\":[]}")
              .find("403") != std::string::npos);
    CHECK(HttpRaw(roomIp, api.roomPort,
                  "POST /internal/load HTTP/1.1\r\nHost: x\r\nX-Tbgwaf-Secret: nope\r\nContent-Length: 2\r\n\r\n{}")
              .find("403") != std::string::npos);
  }

  // 3. The room machine dies mid-match: resuming starts a new machine and
  // restores the match from the lobby's database (seed + stored orders).
  api.Crash("m0");
  WsClient blue2, red2;
  bool redirected = false;
  auto resumed = JoinViaLobby(
      blue2, lobbyPort, R"({"t":"join","game":")" + m.gameId + R"(","token":")" + kBlueToken + "\"}", &redirected);
  CHECK(redirected && resumed && (*resumed)["t"].AsString() == "start" && (*resumed)["resumed"].AsBool());
  CHECK(api.created == 2 && api.Live() == 1);  // m0 destroyed, m1 up.
  auto redResumed =
      JoinViaLobby(red2, lobbyPort, R"({"t":"join","game":")" + m.gameId + R"(","token":")" + kRedToken + "\"}");
  CHECK(redResumed && (*redResumed)["t"].AsString() == "start");
  CHECK(api.created == 2);  // Same (new) machine for the second player.
  m.blue.Close();
  m.red.Close();
  PassAndCommit(blue2, 0);
  PassAndCommit(red2, 3);
  auto round2 = blue2.WaitFor("round");
  CHECK(round2.has_value());
  CHECK(red2.WaitFor("round").has_value());
  CHECK(WaitForTurns(db, m.gameId, 2));

  // 4. Start failure: a clear error, and nothing counted against the cap.
  api.failNextStart = true;
  WsClient failed;
  auto refused = JoinViaLobby(failed, lobbyPort, Join(R"("intent":"create")", kBlueToken));
  CHECK(refused && (*refused)["t"].AsString() == "error" &&
        (*refused)["code"].AsString() == "room_start_failed");

  // 5. Cap: the second room fits, the third gets "no free rooms".
  WsClient second, third;
  auto waiting2 = JoinViaLobby(second, lobbyPort, Join(R"("intent":"create")", kBlueToken));
  CHECK(waiting2 && (*waiting2)["t"].AsString() == "waiting");
  auto full = JoinViaLobby(third, lobbyPort, Join(R"("intent":"create")", kRedToken));
  CHECK(full && (*full)["t"].AsString() == "error" && (*full)["code"].AsString() == "no_free_rooms");
  CHECK(api.Live() == 2);

  // 6. Everyone leaves: empty rooms shut down, tell the lobby, and their
  // machines are destroyed; the stored game is intact in the lobby.
  blue2.Close();
  red2.Close();
  second.Close();
  third.Close();
  failed.Close();
  for (int i = 0; i < 100 && api.Live() > 0; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(100));
  CHECK(api.Live() == 0);
  {
    server::GameStore store(db);
    const auto game = store.Find(m.gameId);
    CHECK(game && !game->finished && game->round == 3 && store.Turns(m.gameId).size() == 2);
  }
  // A free slot again: a new room starts.
  WsClient again;
  auto waiting3 = JoinViaLobby(again, lobbyPort, Join(R"("intent":"create")", kBlueToken));
  CHECK(waiting3 && (*waiting3)["t"].AsString() == "waiting");
  again.Close();

  api.Shutdown();  // Rooms first: their last writes still find the lobby.
  lobby.Stop();
  RemoveDb(db);
}

}  // namespace

int main(int argc, char** argv) {
  const std::vector<TestCase> cases = {
      TBG_TEST(TestSha256AndHmac),
      TBG_TEST(TestTickets),
      TBG_TEST(TestStoreWriteEventsMirror),
      TBG_TEST(TestInProcessLauncherMatch),
      TBG_TEST(TestMachinesLauncher),
  };
  if (!RunSelectedTests(argc, argv, cases)) return 2;
  if (g_failures == 0) {
    std::printf("All room tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
