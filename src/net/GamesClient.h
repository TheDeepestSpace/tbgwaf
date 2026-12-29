#pragma once

#include <deque>
#include <string>
#include <vector>

#include "net/Json.h"

namespace tactics::net {

// Client side of "My games": asks the server for this device's stored
// two-player matches (own token only) and keeps the list. Transport-agnostic
// like BuilderSceneSync: the host moves frames between TakeOutgoing()/
// OnMessage() and a short-lived WebSocket.
class GamesClient {
 public:
  struct Entry {
    std::string id;
    bool finished = false;
    std::string team;    // "blue" | "red"
    int round = 1;       // Next round to play (active) / rounds played + 1.
    std::string winner;  // Finished games: "blue" | "red" | "none".
    double updatedMs = 0;
    std::string room;
    unsigned seed = 0;
    std::string map;
    bool ctf = false;
    // Last committed state for the thumbnail: unit poses and the world log.
    Json units, world;
    // Hash of everything the thumbnail shows: same key, same picture.
    std::size_t stateKey = 0;
  };

  explicit GamesClient(std::string token) : token_(std::move(token)) {}

  void OnOpen();   // Asks for the list.
  // Asks the server to drop this device's seat in game `id`; the answer is
  // the refreshed list (OnMessage). Queued until the next TakeOutgoing().
  // The entry leaves entries() at once, without waiting for that answer.
  void Delete(const std::string& id);
  // Puts back every delete the server never answered. True if entries() changed.
  bool OnClose();
  // A delete of `id` is still waiting for the server's answer.
  bool DeletePending(const std::string& id) const;
  bool AnyDeletePending() const { return !pending_.empty(); }
  // True if `text` changed entries(): the games list (then loaded()), or a
  // refused delete, whose entry is put back (lastError() says why).
  bool OnMessage(const std::string& text);
  std::vector<std::string> TakeOutgoing();

  bool loaded() const { return loaded_; }
  const std::vector<Entry>& entries() const { return entries_; }
  const std::string& lastError() const { return error_; }
  // "Room ABCD - seed 1234 - Blue - round 4 - active" (finished: "... - finished, Blue won").
  static std::string Title(const Entry& entry);

  // A fresh device token: 32 hex digits from `a` and `b`.
  static std::string NewToken(unsigned long long a, unsigned long long b);

 private:
  std::string token_;
  bool open_ = false, loaded_ = false;
  std::vector<Entry> entries_;
  std::vector<std::string> outgoing_;
  std::string error_;
  // Deletes in flight, oldest first: the server answers each one in order.
  struct Pending {
    std::size_t index;  // Where the entry was, to restore it.
    Entry entry;
  };
  std::deque<Pending> pending_;
  void Restore(const Pending& pending);
};

}  // namespace tactics::net
