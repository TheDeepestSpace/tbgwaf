#pragma once

#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "net/Json.h"
#include "server/GameStore.h"
#include "server/RoomLauncher.h"

namespace tactics::server {

struct RouterConfig {
  std::string secret;        // Signs join tickets; authenticates room events.
  int roomCap = 10;          // Free rooms (machines) at once; join beyond -> "no free rooms".
  int maxBotRooms = 4;       // Of those, Jev matches (each spends the Jev budget).
  int ticketTtlMs = 60000;
  std::string roomsApp;      // fly-replay target app for /room?ticket=...
  int sweepMs = 60000;       // How often machines are reconciled with the Machines API.
};

// The lobby's front door when rooms run on their own machines
// (TBGWAF_ROOM_LAUNCHER=machines; docs/persistence.md, "Rooms"). It owns the
// room -> machine map and the free-room cap, starts machines through the
// launcher (on a worker thread: the poll loop never blocks on Fly), and
// answers a `join` with a `redirect` carrying a signed ticket; the player
// reconnects to /room?ticket=... and the room machine plays the match with
// the ordinary Lobby. Rooms stream every store write back (OnRoomEvents), so
// the database stays here. Messages that are not room joins (my_games,
// delete_game, scenes, finished-game replays, debug bundles) are left to the
// lobby's local Lobby.
class RoomRouter {
 public:
  using SendFn = std::function<void(int conn, const std::string& text)>;
  using SeedFn = std::function<uint32_t()>;
  RoomRouter(RouterConfig config, std::unique_ptr<RoomLauncher> launcher, GameStore* store,
             SendFn send, SeedFn seed, bool botsEnabled);
  ~RoomRouter();

  // True if the message was a join this router took over.
  bool OnMessage(int conn, const net::Json& message);
  void OnDisconnect(int conn);
  // Main thread, every loop pass: applies finished launcher work.
  void Tick();
  bool Busy() const;

  // POST /internal/room-events from a room (body: {"room","machine","events":[...]}).
  // Returns the HTTP status; *reply is the response body.
  int OnRoomEvents(const std::string& secretHeader, const std::string& body, std::string* reply);
  // GET /room?ticket=...: the fly-replay header value that pins the request
  // to the ticket's machine, or false (*why) for a bad ticket.
  bool ReplayFor(const std::string& ticket, std::string* header, std::string* why) const;

  size_t RoomCount() const { return rooms_.size(); }
  size_t RunningRooms() const;
  // (room code, machine id or "" while it starts) of every room.
  std::vector<std::pair<std::string, std::string>> Rooms() const {
    std::vector<std::pair<std::string, std::string>> out;
    for (const auto& [name, e] : rooms_) out.emplace_back(name, e.machine.id);
    return out;
  }

 private:
  struct Entry {
    std::string name;
    bool starting = false;
    RoomMachine machine;
    std::string botMode;            // "" or the Jev mode it was opened with.
    std::set<std::string> games;    // Stored games this room's machine has (loaded or created).
    std::vector<int> waiters;       // Joins waiting for the machine.
    int64_t generation = 0;
  };
  struct Pending {
    std::string room;
    std::string gameId;  // Resume: the stored game the room must hold.
  };

  void Route(int conn, const std::string& room, const std::string& gameId, const std::string& botMode);
  void StartRoom(Entry& entry, const std::string& gameId);
  void Redirect(const Entry& entry);
  void FailWaiters(Entry& entry, const std::string& why, const std::string& code = "");
  void SendError(int conn, const std::string& why, const std::string& code = "");
  std::string NewRoomCode();
  std::string Bundle(const std::string& gameId) const;  // Stored game -> room /internal/load body.
  bool PushBundle(const RoomMachine& machine, const std::string& bundle, std::string* error);
  void Sweep();

  // Worker: blocking launcher work in order; each job returns the closure the
  // main thread runs with its outcome.
  using Job = std::function<std::function<void()>()>;
  void Enqueue(Job job);
  void RunWorker();

  RouterConfig config_;
  std::unique_ptr<RoomLauncher> launcher_;
  GameStore* store_;
  SendFn send_;
  SeedFn seed_;
  bool botsEnabled_;
  std::map<std::string, Entry> rooms_;
  std::map<int, Pending> pending_;
  std::optional<std::mt19937> rng_;
  int64_t nextGeneration_ = 1;
  int64_t lastSweepMs_ = 0;
  bool sweeping_ = false;

  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::deque<Job> jobs_;
  std::deque<std::function<void()>> done_;
  int jobsInFlight_ = 0;
  bool stop_ = false;
  std::thread worker_;
};

}  // namespace tactics::server
