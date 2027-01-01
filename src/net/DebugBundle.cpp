#include "net/DebugBundle.h"

#include <cctype>
#include <chrono>
#include <cstdio>
#include <map>
#include <sstream>

#include "game/MapGenerator.h"
#include "game/ReproLog.h"
#include "net/Protocol.h"
#include "net/SceneSpec.h"

namespace tactics::net {

namespace {

int64_t SteadyMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::steady_clock::now().time_since_epoch())
      .count();
}

uint64_t Fnv(uint64_t h, const void* data, size_t n) {
  const unsigned char* p = static_cast<const unsigned char*>(data);
  for (size_t i = 0; i < n; ++i) {
    h ^= p[i];
    h *= 1099511628211ULL;
  }
  return h;
}

template <typename T>
uint64_t FnvValue(uint64_t h, const T& v) {
  return Fnv(h, &v, sizeof v);
}

std::string Hex(uint64_t h) {
  char buf[20];
  std::snprintf(buf, sizeof buf, "%016llx", static_cast<unsigned long long>(h));
  return buf;
}

Json Num(double v) { return Json(v); }

std::deque<Json>& ClientLines() {
  static std::deque<Json> lines;
  return lines;
}

int64_t WallMs() {
  return std::chrono::duration_cast<std::chrono::milliseconds>(
             std::chrono::system_clock::now().time_since_epoch())
      .count();
}

template <typename T>
void Cap(std::deque<T>* q, size_t max, size_t* dropped) {
  while (q->size() > max) {
    q->pop_front();
    ++*dropped;
  }
}

Json ArrayOf(const std::deque<Json>& q) {
  Json out{Json::Array{}};
  for (const Json& j : q) out.Push(j);
  return out;
}

const char* InputTeam(tactics::Team t) { return t == tactics::Team::Blue ? "blue" : "red"; }

// Device tokens never go into a bundle: every "token" string value in a
// frame (join, my_games, delete_game, debug_bundle) is replaced.
std::string RedactTokens(std::string text) {
  static const std::string kKey = "\"token\":\"";
  for (size_t at = text.find(kKey); at != std::string::npos; at = text.find(kKey, at)) {
    const size_t begin = at + kKey.size();
    size_t end = begin;
    while (end < text.size() && text[end] != '"') end += text[end] == '\\' ? 2 : 1;
    if (end > text.size()) end = text.size();
    text.replace(begin, end - begin, "<redacted>");
    at = begin;
  }
  return text;
}

}  // namespace

std::string WorldChangeKindName(int kind) {
  static const char* kNames[] = {"ObstacleRemoved", "ObstacleReplaced", "SurfaceRemoved",
                                 "SurfaceCut",      "HeightPatch",      "WallHole",
                                 "FloorHole",       "MassingCut",       "Debris",
                                 "OpeningRemoved",  "ZiplineRemoved",   "LitterRemoved"};
  if (kind >= 0 && kind < static_cast<int>(sizeof kNames / sizeof kNames[0])) return kNames[kind];
  return "Kind" + std::to_string(kind);
}

std::string MapFingerprint(const tactics::Scene& scene) {
  uint64_t h = 1469598103934665603ULL;
  h = FnvValue(h, scene.mapHalfExtent);
  const uint64_t counts[] = {scene.obstacles.size(),  scene.buildings.size(),
                             scene.massing.size(),    scene.walkSurfaces.size(),
                             scene.facadeOpenings.size(), scene.ziplines.size(),
                             scene.units.size()};
  h = Fnv(h, counts, sizeof counts);
  for (const tactics::Obstacle& o : scene.obstacles) {
    h = FnvValue(h, o.bounds.min);
    h = FnvValue(h, o.bounds.max);
    const uint64_t fp = o.footprint.size();
    h = FnvValue(h, fp);
    h = FnvValue(h, o.building);
    const uint8_t dead = o.dead ? 1 : 0;
    h = FnvValue(h, dead);
  }
  for (const tactics::Unit& u : scene.units) h = FnvValue(h, u.position);
  return Hex(h);
}

std::string WorldRejectionReason(const tactics::GameLogic& game, const tactics::WorldChange& c,
                                 bool decoded) {
  if (!decoded) return "malformed change: its data does not parse on this client";
  const int have = static_cast<int>(game.WorldLog().size());
  if (c.id > have) {
    return "id gap: this client has changes 0.." + std::to_string(have - 1) + ", got id " +
           std::to_string(c.id) + " (an earlier change was refused or never arrived)";
  }
  const tactics::Scene& s = game.GetScene();
  const std::string what = WorldChangeKindName(static_cast<int>(c.kind)) + " target " +
                           std::to_string(c.target) + ": ";
  auto range = [&](const char* name, size_t size, bool dead) -> std::string {
    if (c.target < 0 || c.target >= static_cast<int>(size)) {
      return what + name + " " + std::to_string(c.target) + " does not exist on this map (it has " +
             std::to_string(size) + ")";
    }
    if (dead) return what + name + " " + std::to_string(c.target) + " is already destroyed here";
    return "";
  };
  std::string r;
  switch (c.kind) {
    case tactics::WorldChangeKind::ObstacleRemoved:
    case tactics::WorldChangeKind::ObstacleReplaced:
    case tactics::WorldChangeKind::WallHole:
      r = range("obstacle", s.obstacles.size(),
                c.target >= 0 && c.target < static_cast<int>(s.obstacles.size()) &&
                    s.obstacles[c.target].dead);
      break;
    case tactics::WorldChangeKind::SurfaceRemoved:
    case tactics::WorldChangeKind::SurfaceCut:
    case tactics::WorldChangeKind::FloorHole:
      r = range("walk surface", s.walkSurfaces.size(),
                c.target >= 0 && c.target < static_cast<int>(s.walkSurfaces.size()) &&
                    s.walkSurfaces[c.target].dead);
      break;
    case tactics::WorldChangeKind::MassingCut:
      r = range("roof detail", s.massing.size(),
                c.target >= 0 && c.target < static_cast<int>(s.massing.size()) &&
                    s.massing[c.target].dead);
      break;
    case tactics::WorldChangeKind::OpeningRemoved:
      r = range("facade opening", s.facadeOpenings.size(), false);
      break;
    case tactics::WorldChangeKind::ZiplineRemoved:
      r = range("zipline", s.ziplines.size(), false);
      break;
    case tactics::WorldChangeKind::LitterRemoved:
      r = range("litter piece", s.litter.size(), false);
      break;
    default: break;
  }
  if (!r.empty()) return r;
  return what + "the geometry check refused it (this map's piece differs from the server's)";
}

void ClientLogLine(const char* level, const std::string& text) {
  std::fprintf(stderr, "%s %s\n", level, text.c_str());
  Json j;
  j.Set("wall_ms", Num(static_cast<double>(WallMs())));
  j.Set("level", level);
  j.Set("msg", text);
  ClientLines().push_back(std::move(j));
  while (ClientLines().size() > kMaxClientLogLines) ClientLines().pop_front();
}

Json ClientLogLines() { return ArrayOf(ClientLines()); }
void ClearClientLog() { ClientLines().clear(); }

// ---- ClientDebugLog ----

ClientDebugLog::ClientDebugLog() : startMs_(SteadyMs()) {}

int64_t ClientDebugLog::NowMs() const { return nowMs_ ? nowMs_() : SteadyMs() - startMs_; }

void ClientDebugLog::NoteMessage(bool sent, const std::string& raw) {
  const std::string text = raw.find("\"token\"") == std::string::npos ? raw : RedactTokens(raw);
  Json entry;
  entry.Set("ms", Num(static_cast<double>(NowMs())));
  entry.Set("dir", sent ? "out" : "in");
  entry.Set("bytes", Num(static_cast<double>(text.size())));
  // The type without parsing the whole frame (a round can be megabytes).
  const size_t at = text.find("\"t\":\"");
  std::string type;
  if (at != std::string::npos) {
    const size_t end = text.find('"', at + 5);
    if (end != std::string::npos && end - at < 48) type = text.substr(at + 5, end - at - 5);
  }
  entry.Set("t", type);
  size_t kept = 0;
  if (type == "debug_bundle" && !sent) {
    entry.Set("body_omitted", "the server's debug record (it is in the bundle's server half)");
  } else if (text.size() <= kMaxMessageBodyBytes) {
    entry.Set("body", text);
    kept = text.size();
  } else {
    entry.Set("body_truncated", text.substr(0, kTruncatedBodyBytes));
    kept = kTruncatedBodyBytes;
  }
  messages_.push_back(std::move(entry));
  bodySizes_.push_back(kept);
  bodyBytes_ += kept;
  while (messages_.size() > kMaxMessages) {
    bodyBytes_ -= bodySizes_.front();
    messages_.pop_front();
    bodySizes_.pop_front();
    ++droppedMessages_;
  }
  // Over the byte budget: strip the oldest bodies (the entry, type and size stay).
  for (size_t i = 0; bodyBytes_ > kMaxTotalBodyBytes && i < messages_.size(); ++i) {
    if (bodySizes_[i] == 0) continue;
    Json& m = messages_[i];
    Json stripped;
    for (const auto& [k, v] : m.AsObject()) {
      if (k != "body" && k != "body_truncated") stripped.Set(k, v);
    }
    stripped.Set("body_dropped", Json(true));
    m = std::move(stripped);
    bodyBytes_ -= bodySizes_[i];
    bodySizes_[i] = 0;
    ++droppedBodies_;
  }
}

void ClientDebugLog::NoteWorld(const tactics::WorldChange& change, bool applied,
                               const std::string& reason, const std::string& data) {
  Json entry;
  entry.Set("ms", Num(static_cast<double>(NowMs())));
  entry.Set("id", change.id);
  entry.Set("round", change.round);
  entry.Set("at", static_cast<double>(change.at));
  entry.Set("kind", WorldChangeKindName(static_cast<int>(change.kind)));
  entry.Set("target", change.target);
  entry.Set("applied", Json(applied));
  if (!applied) {
    entry.Set("reason", reason);
    ++worldRejected_;
    // The refused change itself, so it can be inspected (capped like a body).
    if (!data.empty()) {
      entry.Set("data", data.size() <= kMaxMessageBodyBytes ? data : data.substr(0, kTruncatedBodyBytes));
    }
  }
  world_.push_back(std::move(entry));
  Cap(&world_, kMaxWorldEntries, &droppedWorld_);
}

void ClientDebugLog::NoteRound(int round, uint64_t stateHash, size_t worldCount) {
  Json entry;
  entry.Set("ms", Num(static_cast<double>(NowMs())));
  entry.Set("round", round);
  entry.Set("state_hash", tactics::HashToHex(stateHash));
  entry.Set("world_count", Num(static_cast<double>(worldCount)));
  rounds_.push_back(std::move(entry));
  Cap(&rounds_, kMaxRounds, &droppedRounds_);
}

void ClientDebugLog::NoteLine(const char* level, const std::string& text) {
  Json j;
  j.Set("ms", Num(static_cast<double>(NowMs())));
  j.Set("level", level);
  j.Set("msg", text);
  lines_.push_back(std::move(j));
  Cap(&lines_, kMaxLines, &droppedLines_);
}

void ClientDebugLog::OnInput(const tactics::GameLogic& game, const tactics::InputEvent& e) {
  using Op = tactics::InputEvent::Op;
  if (e.op == Op::Update || e.op == Op::ImportState || e.op == Op::ImportTeamPlans) return;
  Json j;
  j.Set("seq", nextInput_++);
  j.Set("ms", Num(static_cast<double>(NowMs())));
  j.Set("round", game.RoundNumber());
  j.Set("op", tactics::InputOpName(e.op));
  auto vec = [](const glm::vec3& v) {
    return Json(Json::Array{Json(double(v.x)), Json(double(v.y)), Json(double(v.z))});
  };
  switch (e.op) {
    case Op::ClickUnit: j.Set("unit", e.unit).Set("team", InputTeam(e.team)); break;
    case Op::ClickGround:
    case Op::PlaceAimPoint:
    case Op::PlaceThrowPoint: j.Set("point", vec(e.point)).Set("team", InputTeam(e.team)); break;
    case Op::ClickAimRay:
    case Op::ClickThrowRay:
      j.Set("origin", vec(e.point)).Set("dir", vec(e.direction)).Set("team", InputTeam(e.team));
      break;
    case Op::SetMoveFacing: j.Set("unit", e.unit).Set("yaw", double(e.value)); break;
    case Op::SetMovePitch: j.Set("unit", e.unit).Set("pitch", double(e.value)); break;
    case Op::SetShotCount: j.Set("count", e.count); break;
    case Op::ChoosePeek: j.Set("side", e.count); break;
    case Op::SetReactions:
      j.Set("unit", e.unit).Set("team", InputTeam(e.team)).Set("reactions", EncodeReactions(e.reactions));
      break;
    case Op::SetFriendlyFire: j.Set("enabled", Json(e.flag)); break;
    default: break;
  }
  inputs_.push_back(std::move(j));
  Cap(&inputs_, kMaxInputs, &droppedInputs_);
}

Json ClientDebugLog::ToJson() const {
  Json out;
  out.Set("match", match_);
  out.Set("messages", ArrayOf(messages_));
  out.Set("world", ArrayOf(world_));
  out.Set("rounds", ArrayOf(rounds_));
  out.Set("inputs", ArrayOf(inputs_));
  out.Set("log", ArrayOf(lines_));
  Json dropped;
  dropped.Set("messages", Num(static_cast<double>(droppedMessages_)));
  dropped.Set("message_bodies", Num(static_cast<double>(droppedBodies_)));
  dropped.Set("world", Num(static_cast<double>(droppedWorld_)));
  dropped.Set("inputs", Num(static_cast<double>(droppedInputs_)));
  dropped.Set("rounds", Num(static_cast<double>(droppedRounds_)));
  dropped.Set("log", Num(static_cast<double>(droppedLines_)));
  out.Set("dropped", std::move(dropped));
  return out;
}

// ---- Bundle ----

Json ClientContext(Json context) {
  Json c = context.IsObject() ? std::move(context) : Json();
  c.Set("build", tactics::ReproBuildId());
  c.Set("protocol", kProtocolVersion);
  c.Set("generator_version", tactics::kMapGeneratorVersion);
  if (!c.Has("client_log")) c.Set("client_log", ClientLogLines());
  return c;
}

Json MakeDebugBundle(const Json& client, const Json& server, const std::string& serverMissing,
                     const std::string& created) {
  Json b;
  b.Set("format", kDebugBundleFormat);
  b.Set("version", kDebugBundleVersion);
  b.Set("created", created);
  b.Set("client", client);
  if (!server.IsNull()) {
    b.Set("server", server);
  } else {
    b.Set("server", Json());
    b.Set("server_missing", serverMissing.empty() ? std::string("not requested") : serverMissing);
  }
  return b;
}

std::string DebugBundleFilename(const std::string& gameId, const std::string& stamp) {
  std::string id = gameId.empty() ? "nogame" : gameId;
  for (char& c : id) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '_') c = '-';
  }
  std::string s = stamp;
  for (char& c : s) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-') c = '-';
  }
  return "debug-" + id + "-" + s + ".json";
}

bool ParseDebugBundle(const std::string& text, Json* out, std::string* error) {
  Json j;
  if (!Json::Parse(text, &j) || !j.IsObject()) {
    *error = "not a JSON object";
    return false;
  }
  if (j["format"].AsString() != kDebugBundleFormat) {
    *error = "not a debug bundle (format '" + j["format"].AsString() + "')";
    return false;
  }
  const int version = static_cast<int>(j["version"].AsNumber(-1));
  if (version != kDebugBundleVersion) {
    *error = "unknown debug bundle version " + std::to_string(version);
    return false;
  }
  if (!j["client"].IsObject()) {
    *error = "bundle has no client half";
    return false;
  }
  *out = std::move(j);
  return true;
}

// ---- DebugBundleRequest ----

DebugBundleRequest::DebugBundleRequest(Json client, std::string gameId, int64_t nowMs, int timeoutMs)
    : client_(std::move(client)), gameId_(std::move(gameId)), deadlineMs_(nowMs + timeoutMs),
      sentMs_(nowMs) {
  static int nextReq = 1;
  req_ = nextReq++;
}

std::string DebugBundleRequest::RequestFrame(const std::string& token) {
  Json m;
  m.Set("t", "debug_bundle");
  m.Set("req", req_);
  if (!gameId_.empty()) m.Set("game", gameId_);
  if (!token.empty()) m.Set("token", token);
  sent_ = true;
  return m.Dump();
}

void DebugBundleRequest::ServerUnavailable(const std::string& why) {
  if (done_) return;
  missing_ = why;
  done_ = true;
}

bool DebugBundleRequest::OnMessage(const std::string& text) {
  if (done_ || !sent_) return false;
  // Cheap pre-check: every other frame passes straight through.
  if (text.find("\"debug_bundle\"") == std::string::npos) return false;
  Json m;
  if (!Json::Parse(text, &m) || m["t"].AsString() != "debug_bundle") return false;
  if (static_cast<int>(m["req"].AsNumber(-1)) != req_) return false;
  done_ = true;
  if (m["ok"].AsBool() && m["server"].IsObject()) {
    server_ = m["server"];
  } else {
    missing_ = "server refused: " + (m["error"].IsString() ? m["error"].AsString() : "no reason given");
  }
  return true;
}

void DebugBundleRequest::OnClose() {
  if (sent_) ServerUnavailable("server connection closed before it answered");
}

bool DebugBundleRequest::Poll(int64_t nowMs) {
  if (!done_ && nowMs >= deadlineMs_) {
    missing_ = sent_ ? "server did not answer within " + std::to_string(deadlineMs_ - sentMs_) + " ms"
                     : "not requested";
    done_ = true;
  }
  return done_;
}

Json DebugBundleRequest::Bundle(const std::string& created) const {
  return MakeDebugBundle(client_, server_, missing_, created);
}

// ---- Replay ----

std::string DebugReplayReport::Summary() const {
  if (!error.empty()) return "cannot replay: " + error;
  std::string s = "replayed " + std::to_string(applied) + "/" + std::to_string(changes) +
                  " world changes from the " + source + " log";
  if (firstRejected >= 0) {
    s += "; first rejected: id " + std::to_string(firstRejected) + " (" + kind + "): " + reason;
  }
  if (clientFirstRejected >= 0) {
    s += "; the client recorded id " + std::to_string(clientFirstRejected) + " as rejected: " +
         clientReason;
  }
  if (!serverFingerprint.empty() && serverFingerprint != mapFingerprint) {
    s += "; map fingerprint " + mapFingerprint + " differs from the server's " + serverFingerprint;
  }
  if (!clientFingerprint.empty() && clientFingerprint != mapFingerprint) {
    s += "; map fingerprint " + mapFingerprint + " differs from the client's " + clientFingerprint;
  }
  return s;
}

namespace {

// The world changes carried by the kept bodies of received frames, by id.
std::map<int, Json> WorldFromMessages(const Json& client) {
  std::map<int, Json> out;
  for (const Json& m : client["messages"].AsArray()) {
    if (m["dir"].AsString() != "in" || !m["body"].IsString()) continue;
    const std::string& t = m["t"].AsString();
    if (t != "round" && t != "state" && t != "world") continue;
    Json body;
    if (!Json::Parse(m["body"].AsString(), &body)) continue;
    for (const Json& w : body["world"].AsArray()) {
      if (w["id"].IsNumber()) out.emplace(static_cast<int>(w["id"].AsNumber()), w);
    }
  }
  return out;
}

}  // namespace

DebugReplayReport ReplayDebugBundle(const Json& bundle) {
  DebugReplayReport r;
  const Json& client = bundle["client"];
  const Json& match = client["match"];
  const Json& server = bundle["server"];
  if (!match.IsObject() || !match["seed"].IsNumber()) {
    r.error = "the client half has no match (seed / map)";
    return r;
  }
  // The client's map, built exactly as RemoteClient::HandleStart builds it.
  tactics::Scene scene;
  std::string sceneError;
  if (match.Has("scene")) {
    if (!SceneFromSpec(match["scene"], &scene, &sceneError)) {
      r.error = "bad scene spec: " + sceneError;
      return r;
    }
  } else {
    const uint32_t seed = static_cast<uint32_t>(match["seed"].AsNumber());
    scene = tactics::GenerateMapByKind(seed, match["map"].AsString());
    tactics::ApplySpawnHints(&scene);
    scene.flag.enabled = match["ctf"].AsBool();
  }
  tactics::GameLogic game(scene);
  r.mapFingerprint = MapFingerprint(game.GetScene());
  r.clientFingerprint = match["map_fingerprint"].AsString();
  if (server.IsObject()) r.serverFingerprint = server["map_fingerprint"].AsString();

  for (const Json& w : client["world"].AsArray()) {
    if (!w["applied"].AsBool(true)) {
      r.clientFirstRejected = static_cast<int>(w["id"].AsNumber(-1));
      r.clientReason = w["reason"].AsString();
      break;
    }
  }

  std::vector<Json> log;
  if (server.IsObject() && server["world"].IsArray()) {
    r.source = "server";
    for (const Json& w : server["world"].AsArray()) log.push_back(w);
  } else {
    r.source = "client-messages";
    for (auto& [id, w] : WorldFromMessages(client)) log.push_back(w);
  }
  r.changes = static_cast<int>(log.size());
  for (const Json& w : log) {
    tactics::WorldChange change;
    const bool decoded = DecodeWorldChange(w, &change);
    if (!decoded) change.id = static_cast<int>(w["id"].AsNumber(-1));
    if (decoded && game.AcceptWorldChange(change)) {
      ++r.applied;
      continue;
    }
    r.firstRejected = change.id;
    r.kind = decoded ? WorldChangeKindName(static_cast<int>(change.kind))
                     : WorldChangeKindName(static_cast<int>(w["kind"].AsNumber(-1)));
    r.reason = WorldRejectionReason(game, change, decoded);
    break;
  }
  r.ok = r.firstRejected < 0;
  return r;
}

}  // namespace tactics::net
