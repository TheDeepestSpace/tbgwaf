#include "net/GamesClient.h"

#include <algorithm>
#include <cstdio>
#include <functional>

#include "net/Json.h"

namespace tactics::net {

void GamesClient::OnOpen() {
  open_ = true;
  loaded_ = false;
  Json ask;
  ask.Set("t", "my_games");
  ask.Set("token", token_);
  outgoing_.push_back(ask.Dump());
}

void GamesClient::Delete(const std::string& id) {
  Json ask;
  ask.Set("t", "delete_game");
  ask.Set("game", id);
  ask.Set("token", token_);
  outgoing_.push_back(ask.Dump());
  for (std::size_t i = 0; i < entries_.size(); ++i) {
    if (entries_[i].id != id) continue;
    pending_.push_back({i, entries_[i]});
    entries_.erase(entries_.begin() + static_cast<std::ptrdiff_t>(i));
    break;
  }
}

void GamesClient::Restore(const Pending& pending) {
  const std::size_t at = std::min(pending.index, entries_.size());
  entries_.insert(entries_.begin() + static_cast<std::ptrdiff_t>(at), pending.entry);
}

bool GamesClient::OnClose() {
  open_ = false;
  const bool changed = !pending_.empty();
  for (; !pending_.empty(); pending_.pop_back()) Restore(pending_.back());
  return changed;
}

bool GamesClient::DeletePending(const std::string& id) const {
  return std::any_of(pending_.begin(), pending_.end(),
                     [&](const Pending& p) { return p.entry.id == id; });
}

std::vector<std::string> GamesClient::TakeOutgoing() {
  std::vector<std::string> out;
  out.swap(outgoing_);
  return out;
}

bool GamesClient::OnMessage(const std::string& text) {
  Json m;
  if (!Json::Parse(text, &m) || !m["t"].IsString()) return false;
  if (m["t"].AsString() == "error") {
    error_ = m["error"].AsString();
    if (pending_.empty()) return false;
    Restore(pending_.front());
    pending_.pop_front();
    return true;
  }
  if (m["t"].AsString() != "games") return false;
  if (!pending_.empty()) pending_.pop_front();  // This list answers the oldest delete.
  entries_.clear();
  for (const Json& g : m["games"].AsArray()) {
    Entry e;
    e.id = g["id"].AsString();
    e.finished = g["status"].AsString() == "finished";
    e.team = g["team"].AsString();
    e.round = static_cast<int>(g["round"].AsNumber(1));
    e.winner = g["winner"].AsString();
    e.updatedMs = g["updated"].AsNumber();
    e.room = g["room"].AsString();
    e.seed = static_cast<unsigned>(g["seed"].AsNumber(0));
    e.map = g["map"].AsString();
    e.ctf = g["ctf"].AsBool();
    e.units = g["units"];
    e.world = g["world"];
    e.stateKey = std::hash<std::string>{}(
        g["status"].AsString() + '|' + e.team + '|' + std::to_string(e.round) + '|' +
        std::to_string(e.seed) + '|' + e.map + '|' + (e.ctf ? "ctf" : "") + '|' + e.units.Dump() +
        e.world.Dump());
    // Later deletes the server hasn't reached yet stay hidden.
    if (!e.id.empty() && !DeletePending(e.id)) entries_.push_back(std::move(e));
  }
  loaded_ = true;
  error_.clear();
  return true;
}

std::string GamesClient::Title(const Entry& e) {
  auto cap = [](std::string s) {
    if (!s.empty()) s[0] = static_cast<char>(s[0] - 'a' + 'A');
    return s;
  };
  const std::string where = "Room " + (e.room.empty() ? std::string("?") : e.room) +
                            " - seed " + std::to_string(e.seed) + " - ";
  if (e.finished) {
    return where + cap(e.team) + " - finished, " +
           (e.winner == "none" || e.winner.empty() ? std::string("draw") : cap(e.winner) + " won");
  }
  return where + cap(e.team) + " - round " + std::to_string(e.round) + " - active";
}

std::string GamesClient::NewToken(unsigned long long a, unsigned long long b) {
  char buf[40];
  std::snprintf(buf, sizeof buf, "%016llx%016llx", a, b);
  return buf;
}

}  // namespace tactics::net
