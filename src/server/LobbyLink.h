#pragma once

#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>

#include "server/HttpClient.h"

namespace tactics::server {

// Room side of the lobby<->room link: store writes (GameStore::WriteHook
// events) and lifecycle notices go to the lobby's /internal/room-events, in
// order, from a worker thread (the room's poll loop never blocks on it). A
// failed post is retried with backoff and never reordered: the lobby is the
// only database writer, so a lost write would be a lost commit.
class LobbyLink {
 public:
  // `lobbyUrl`: http base of the lobby (e.g. http://tbgwaf-server.internal:8080);
  // `secret`: TBGWAF_ROOM_SECRET; `room`/`machine`: this room, for the lobby's books.
  LobbyLink(std::string lobbyUrl, std::string secret, std::string room, std::string machine);
  ~LobbyLink();
  LobbyLink(const LobbyLink&) = delete;
  LobbyLink& operator=(const LobbyLink&) = delete;

  bool ok() const { return urlOk_; }
  // Queues one event (a JSON object text).
  void Post(std::string eventJson);
  // Blocks until everything queued is delivered or `timeoutMs` passes;
  // true if the queue drained. Call before the room exits.
  bool Flush(int timeoutMs);
  size_t Pending() const;

 private:
  void Run();

  HttpUrl url_;
  bool urlOk_ = false;
  std::string secret_, room_, machine_;
  mutable std::mutex mu_;
  std::condition_variable cv_, drained_;
  std::deque<std::string> queue_;
  bool inFlight_ = false;
  bool stop_ = false;
  std::thread worker_;
};

}  // namespace tactics::server
