#pragma once

#include <string>
#include <vector>

#include "game/Squad.h"
#include "net/Json.h"

namespace tactics::net {

// Wire/storage form of a squad: [{"weapon":"<id>"}, x3] (one object per
// figure, so more loadout fields can be added without changing the shape).
Json EncodeSquad(const Squad& squad);
// Strict: exactly kSquadSize figures, every weapon a known id. On failure
// `*out` is untouched and `*error` says why.
bool ParseSquad(const Json& json, Squad* out, std::string* error);

// "squads":{"blue":[..],"red":[..]} as carried by the server's "start".
Json EncodeSquads(const Squad& blue, const Squad& red);
// Lenient (a missing/bad entry keeps the default): arms the scene's teams.
void ApplySquadsFrom(const Json& squads, Scene* scene);

// Client side of the squad menu: fetches this device's saved squad and
// autosaves every change. Transport-agnostic like GamesClient (the host moves
// frames between TakeOutgoing()/OnMessage() and a short-lived WebSocket).
class SquadClient {
 public:
  explicit SquadClient(std::string token) : token_(std::move(token)) {}

  // Socket opened: asks for the saved squad -- or, if edits are still
  // unsaved (the socket dropped), re-sends them.
  void OnOpen();
  void OnClose() { open_ = false; }
  // True if `text` was a squad reply (squad() may have changed).
  bool OnMessage(const std::string& text);
  std::vector<std::string> TakeOutgoing();

  // Sets figure `index`'s gun and queues the autosave. False if out of range.
  bool SetWeapon(int index, WeaponType weapon);

  const Squad& squad() const { return squad_; }
  bool loaded() const { return loaded_; }
  // Every change has been acknowledged by the server.
  bool saved() const { return !dirty_ && inflightPuts_ == 0; }
  const std::string& lastError() const { return error_; }

 private:
  void QueuePut();

  std::string token_;
  Squad squad_ = DefaultSquad();
  bool open_ = false, loaded_ = false, dirty_ = false;
  int inflightPuts_ = 0;
  std::vector<std::string> outgoing_;
  std::string error_;
};

}  // namespace tactics::net
