#include "net/SquadCodec.h"

namespace tactics::net {

Json EncodeSquad(const Squad& squad) {
  Json list{Json::Array{}};
  for (const FigureLoadout& figure : squad.figures) {
    Json item;
    item.Set("weapon", WeaponId(figure.weapon));
    list.Push(std::move(item));
  }
  return list;
}

bool ParseSquad(const Json& json, Squad* out, std::string* error) {
  if (!json.IsArray() || json.AsArray().size() != static_cast<size_t>(kSquadSize)) {
    *error = "squad must list exactly " + std::to_string(kSquadSize) + " figures";
    return false;
  }
  Squad squad;
  for (int i = 0; i < kSquadSize; ++i) {
    const Json& weapon = json.AsArray()[i]["weapon"];
    const auto type = weapon.IsString() ? ParseWeaponId(weapon.AsString()) : std::nullopt;
    if (!type) {
      *error = "figure " + std::to_string(i + 1) + ": unknown weapon";
      return false;
    }
    squad.figures[i].weapon = *type;
  }
  *out = squad;
  return true;
}

Json EncodeSquads(const Squad& blue, const Squad& red) {
  Json squads;
  squads.Set("blue", EncodeSquad(blue));
  squads.Set("red", EncodeSquad(red));
  return squads;
}

void ApplySquadsFrom(const Json& squads, Scene* scene) {
  const struct {
    const char* key;
    Team team;
  } teams[] = {{"blue", Team::Blue}, {"red", Team::Red}};
  for (const auto& t : teams) {
    Squad squad;
    std::string error;
    if (ParseSquad(squads[t.key], &squad, &error)) ApplySquad(scene, t.team, squad);
  }
}

void SquadClient::OnOpen() {
  open_ = true;
  inflightPuts_ = 0;
  if (dirty_) {
    QueuePut();
    return;
  }
  Json ask;
  ask.Set("t", "squad_get");
  ask.Set("token", token_);
  outgoing_.push_back(ask.Dump());
}

std::vector<std::string> SquadClient::TakeOutgoing() {
  std::vector<std::string> out;
  out.swap(outgoing_);
  return out;
}

void SquadClient::QueuePut() {
  Json put;
  put.Set("t", "squad_put");
  put.Set("token", token_);
  put.Set("squad", EncodeSquad(squad_));
  outgoing_.push_back(put.Dump());
  ++inflightPuts_;
  dirty_ = false;
}

bool SquadClient::SetWeapon(int index, WeaponType weapon) {
  if (index < 0 || index >= kSquadSize) return false;
  if (squad_.figures[index].weapon == weapon) return true;
  squad_.figures[index].weapon = weapon;
  loaded_ = true;  // The local edit is now the truth, whatever the server had.
  dirty_ = true;
  if (open_) QueuePut();  // Else sent by the next OnOpen().
  return true;
}

bool SquadClient::OnMessage(const std::string& text) {
  Json m;
  if (!Json::Parse(text, &m) || !m["t"].IsString()) return false;
  if (m["t"].AsString() == "error") {
    error_ = m["error"].AsString();
    if (inflightPuts_ > 0) --inflightPuts_;
    return false;
  }
  if (m["t"].AsString() != "squad") return false;
  error_.clear();
  if (m["saved"].AsBool()) {
    if (inflightPuts_ > 0) --inflightPuts_;
    return true;  // Our own edit is already shown.
  }
  Squad fetched;
  std::string error;
  // A reply to the load: unsaved local edits win over it.
  if (!dirty_ && inflightPuts_ == 0 && ParseSquad(m["squad"], &fetched, &error)) {
    squad_ = fetched;
    loaded_ = true;
  }
  return true;
}

}  // namespace tactics::net
