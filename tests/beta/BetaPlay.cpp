#include "BetaPlay.h"

#include <fcntl.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstring>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <random>
#include <sstream>

#include "NetRig.h"
#include "WsClient.h"
#include "ai/JevPlanner.h"
#include "game/ReproLog.h"
#include "game/Scene.h"
#include "net/Protocol.h"
#include "net/SceneSpec.h"
#include "scenario/Scenario.h"

namespace fs = std::filesystem;

namespace tactics::beta {

namespace {

constexpr float kPiF = 3.14159265358979f;
constexpr float kPositionTolerance = 0.3f;
constexpr int kBarrierSeqBase = 1000000;  // NetRig's barrier pings.

Json Error(const std::string& message) {
  Json j;
  j.Set("ok", Json(false));
  j.Set("error", message);
  return j;
}

Json Ok() {
  Json j;
  j.Set("ok", Json(true));
  return j;
}

double Round2(double v) { return std::round(v * 100.0) / 100.0; }

Json Point(const glm::vec3& p) {
  Json a{Json::Array{}};
  a.Push(Json(Round2(p.x)));
  a.Push(Json(Round2(p.y)));
  a.Push(Json(Round2(p.z)));
  return a;
}

bool Hidden(const glm::vec3& p) { return p.x >= net::kHiddenCoord * 0.5f; }

std::string NowStamp(const char* format) {
  const std::time_t t = std::time(nullptr);
  char buf[64];
  std::strftime(buf, sizeof buf, format, std::gmtime(&t));
  return buf;
}

uint64_t Fnv1a(const std::string& text) {
  uint64_t h = 1469598103934665603ull;
  for (unsigned char c : text) {
    h ^= c;
    h *= 1099511628211ull;
  }
  return h;
}

// Stable signature: kind + the title with numbers and hex stripped, so the
// same defect seen at another position/round/address dedups.
std::string Signature(const std::string& kind, const std::string& key) {
  std::string norm;
  for (size_t i = 0; i < key.size(); ++i) {
    const char c = key[i];
    if (c == '0' && i + 1 < key.size() && key[i + 1] == 'x') {  // Hex address.
      i += 2;
      while (i < key.size() && std::isxdigit(static_cast<unsigned char>(key[i]))) ++i;
      --i;
      if (norm.empty() || norm.back() != '#') norm += '#';
      continue;
    }
    if (std::isdigit(static_cast<unsigned char>(c))) {
      if (norm.empty() || norm.back() != '#') norm += '#';
      continue;
    }
    norm += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
  }
  char buf[32];
  std::snprintf(buf, sizeof buf, "%012llx",
                static_cast<unsigned long long>(Fnv1a(kind + "|" + norm) & 0xffffffffffffull));
  return kind + "-" + buf;
}

const char* PlanName(PlannedActionType t) {
  switch (t) {
    case PlannedActionType::None: return "none";
    case PlannedActionType::Move: return "move";
    case PlannedActionType::Shoot: return "shoot";
    case PlannedActionType::Pass: return "pass";
    case PlannedActionType::Throw: return "throw";
    case PlannedActionType::Peek: return "peek";
  }
  return "?";
}

const char* ReactionYamlName(ReactionAction a) {
  switch (a) {
    case ReactionAction::DoNothing: return "do_nothing";
    case ReactionAction::Shoot: return "shoot";
    case ReactionAction::Stop: return "stop";
    case ReactionAction::Continue: return "continue";
    case ReactionAction::ShootStop: return "shoot_stop";
    case ReactionAction::ShootContinue: return "shoot_continue";
  }
  return "do_nothing";
}

std::string PlaybookYaml(const SquadPlaybook& pb) {
  std::string out = "{stationary_unseen: ";
  out += ReactionYamlName(pb.At(false, false));
  out += ", stationary_seen: ";
  out += ReactionYamlName(pb.At(false, true));
  out += ", moving_unseen: ";
  out += ReactionYamlName(pb.At(true, false));
  out += ", moving_seen: ";
  out += ReactionYamlName(pb.At(true, true));
  out += std::string(", ignore_idle: ") + (pb.ignoreIdle ? "true" : "false");
  out += std::string(", take_cover_on_fire: ") + (pb.takeCoverOnFire ? "true" : "false") + "}";
  return out;
}

bool WriteFile(const fs::path& path, const std::string& text) {
  std::error_code ec;
  fs::create_directories(path.parent_path(), ec);
  std::ofstream out(path, std::ios::binary);
  out << text;
  return static_cast<bool>(out);
}

std::string ReadFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

// The script step (YAML scenario shape, as JSON) -> ScenarioAction.
bool StepToAction(const Json& step, scenario::ScenarioAction* out, std::string* error) {
  using Kind = scenario::ScenarioAction::Kind;
  scenario::ScenarioAction a;
  const std::string kind = step["action"].AsString();
  if (!step["actor"].IsNumber()) {
    *error = "step requires a numeric 'actor'";
    return false;
  }
  a.actor = static_cast<int>(step["actor"].AsNumber());
  auto vec = [&](const char* key, glm::vec3* v) {
    if (!net::DecodeVec3(step[key], v)) {
      *error = std::string("step '") + kind + "' requires '" + key + "' as [x, y, z]";
      return false;
    }
    return true;
  };
  if (kind == "move") {
    a.kind = Kind::Move;
    if (!vec("destination", &a.destination)) return false;
    for (const Json& w : step["waypoints"].AsArray()) {
      glm::vec3 p;
      if (!net::DecodeVec3(w, &p)) {
        *error = "move waypoints must be [x, y, z] points";
        return false;
      }
      a.waypoints.push_back(p);
    }
    if (step["final_facing_degrees"].IsNumber()) {
      a.finalFacingDegrees = static_cast<float>(step["final_facing_degrees"].AsNumber());
    }
    if (step["final_pitch_degrees"].IsNumber()) {
      a.finalPitchDegrees = static_cast<float>(step["final_pitch_degrees"].AsNumber());
    }
  } else if (kind == "shoot") {
    a.kind = Kind::Shoot;
    if (step["target"].IsNumber()) {
      a.target = static_cast<int>(step["target"].AsNumber());
    } else {
      glm::vec3 at;
      if (!vec("at", &at)) {
        *error = "shoot requires 'target' (unit id) or 'at' ([x, y, z] free aim)";
        return false;
      }
      a.shootAt = at;
    }
    if (step["shots"].IsNumber()) a.shots = static_cast<int>(step["shots"].AsNumber());
  } else if (kind == "throw") {
    a.kind = Kind::Throw;
    glm::vec3 at;
    if (!vec("at", &at)) return false;
    a.shootAt = at;
  } else if (kind == "pass") {
    a.kind = Kind::Pass;
  } else if (kind == "cancel") {
    a.kind = Kind::Cancel;
  } else if (kind == "peek") {
    a.kind = Kind::Peek;
    const std::string side = step["side"].AsString();
    if (side == "left") a.peekSide = 0;
    else if (side == "right") a.peekSide = 1;
    else if (side == "over") a.peekSide = kPeekOver;
    else {
      *error = "peek requires side: left|right|over";
      return false;
    }
  } else {
    *error = "unknown step action '" + kind + "' (move/shoot/throw/pass/peek/cancel)";
    return false;
  }
  *out = a;
  return true;
}

const char* CandidateKind(ai::JevActionKind k) {
  switch (k) {
    case ai::JevActionKind::Move: return "move";
    case ai::JevActionKind::Shoot: return "shoot";
    case ai::JevActionKind::Throw: return "throw";
    case ai::JevActionKind::Wait: return "pass";
  }
  return "pass";
}

// A planner candidate as the equivalent script step.
Json CandidateStep(const ai::JevCandidate& c) {
  Json step;
  step.Set("action", CandidateKind(c.kind));
  step.Set("actor", c.actorId);
  if (c.kind == ai::JevActionKind::Move) step.Set("destination", net::EncodeVec3(c.destination));
  if (c.kind == ai::JevActionKind::Shoot) {
    step.Set("target", c.targetId);
    step.Set("shots", c.shots);
  }
  if (c.kind == ai::JevActionKind::Throw) step.Set("at", net::EncodeVec3(c.aimPoint));
  // Through text once, so the YAML replays the exact numbers that were played.
  Json parsed;
  Json::Parse(step.Dump(), &parsed);
  return parsed;
}

std::function<float()> RollSource(std::vector<float> rolls) {
  return [rolls = std::move(rolls), next = size_t{0}]() mutable { return rolls[next++ % rolls.size()]; };
}

bool ParseBetaSceneId(const std::string& id, std::string* map, uint32_t* seed) {
  // "beta:<map>:<seed>"
  if (id.rfind("beta:", 0) != 0) return false;
  const size_t colon = id.find(':', 5);
  if (colon == std::string::npos) return false;
  *map = id.substr(5, colon - 5);
  *seed = static_cast<uint32_t>(std::strtoul(id.c_str() + colon + 1, nullptr, 10));
  return true;
}

}  // namespace

std::vector<float> BetaShotRolls(uint32_t seed) {
  std::mt19937 rng(seed ^ 0xbe7a5eedu);
  std::vector<float> rolls;
  for (int i = 0; i < 64; ++i) rolls.push_back(static_cast<float>(rng() % 1000u) / 1000.0f);
  return rolls;
}

bool BetaSceneSpec(const std::string& map, uint32_t seed, Json* spec, std::string* error) {
  if (map == "arena") {
    // Small hand-authored yard (seeded walls, squads 20 apart): contact in
    // a round or two, for line-of-sight / cover probes and quick games.
    std::mt19937 rng(seed);
    auto uniform = [&](float lo, float hi) {
      return lo + (hi - lo) * static_cast<float>(rng() % 1000u) / 1000.0f;
    };
    std::ostringstream text;
    text << "{\"map\": {\"half_extent\": 16, \"obstacles\": [";
    for (int i = 0; i < 6; ++i) {
      const float x = uniform(-6.0f, 6.0f), z = uniform(-12.0f, 12.0f);
      const bool wide = rng() % 2;
      text << (i ? ", " : "") << "{\"center\": [" << Round2(x) << ", " << Round2(z) << "], \"half_extent\": ["
           << (wide ? 2.0 : 0.5) << ", " << (wide ? 0.5 : 2.0) << "], \"height\": " << (i % 3 == 0 ? 1.0 : 2.5)
           << "}";
    }
    text << "]}, \"units\": [";
    for (int i = 0; i < 6; ++i) {
      const bool blue = i < 3;
      const float z = -6.0f + 6.0f * static_cast<float>(i % 3);
      text << (i ? ", " : "") << "{\"id\": " << i << ", \"team\": \"" << (blue ? "blue" : "red")
           << "\", \"position\": [" << (blue ? -12 : 12) << ", 0, " << z
           << "], \"facing_degrees\": " << (blue ? 0 : 180) << "}";
    }
    text << "]}";
    if (!Json::Parse(text.str(), spec)) {
      *error = "arena spec did not parse";
      return false;
    }
    return true;
  }
  std::string type;
  if (map == "urban") type = "urban";
  else if (map == "hilly" || map == "hills") type = "hilly";
  else {
    *error = "map must be 'urban', 'hilly' or 'arena'";
    return false;
  }
  Json generate;
  generate.Set("type", type);
  generate.Set("seed", Json(static_cast<double>(seed)));
  Json mapSpec;
  mapSpec.Set("generate", std::move(generate));
  Json base;
  base.Set("map", mapSpec);
  Scene scene;
  if (!net::SceneFromSpec(base, &scene, error)) return false;
  // The live match setup (GameSession's GenerateMatchScene): spawn corners.
  ApplySpawnHints(&scene);
  Json units{Json::Array{}};
  for (const Unit& u : scene.units) {
    Json j;
    j.Set("id", u.id);
    j.Set("team", net::TeamName(u.team));
    j.Set("position", net::EncodeVec3(u.position));
    j.Set("facing_degrees", Json(static_cast<double>(u.facingYaw * 180.0f / kPiF)));
    units.Push(std::move(j));
  }
  Json full;
  full.Set("map", std::move(mapSpec));
  full.Set("units", std::move(units));
  // Once through text: everyone (server, mirrors, shadow, YAML) then builds
  // from the same decimal numbers.
  if (!Json::Parse(full.Dump(), spec)) {
    *error = "scene spec did not round-trip";
    return false;
  }
  return true;
}

bool ReplayBetaLog(const std::string& text, int* mismatches, int* inputs, std::string* error) {
  ReproLog log;
  if (!ParseReproLog(text, &log, error)) return false;
  std::string map;
  uint32_t seed = 0;
  if (!ParseBetaSceneId(log.header.scene, &map, &seed)) {
    *error = "not a beta-tester log (scene '" + log.header.scene + "')";
    return false;
  }
  Json spec;
  if (!BetaSceneSpec(map, seed, &spec, error)) return false;
  Scene scene;
  if (!net::SceneFromSpec(spec, &scene, error)) return false;
  GameLogic game(scene);
  game.SetShotRollSource(RollSource(BetaShotRolls(seed)));
  const ReplayReport report = ReplayReproLog(log, scene, &game);
  if (!report.error.empty()) {
    *error = report.error;
    return false;
  }
  *mismatches = static_cast<int>(report.mismatches.size());
  *inputs = report.inputsApplied;
  return true;
}

// ---- Server process (stdout/stderr kept in a log for crash reports) ----

struct BetaSession::Server {
  pid_t pid = -1;
  uint16_t gamePort = 0, controlPort = 0;
  std::string logPath;
  std::streamoff logStart = 0;
  testing::WsClient control;
  bool exited = false;
  int status = 0;

  bool Start(const std::string& binary, const std::string& log, std::string* error) {
    std::error_code ec;
    fs::create_directories(fs::path(log).parent_path(), ec);
    logPath = log;
    logStart = fs::exists(log) ? static_cast<std::streamoff>(fs::file_size(log)) : 0;
    const int fd = open(log.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
    if (fd < 0) {
      *error = "cannot open " + log;
      return false;
    }
    pid = fork();
    if (pid == 0) {
      dup2(fd, STDOUT_FILENO);
      dup2(fd, STDERR_FILENO);
      close(fd);
      execl(binary.c_str(), binary.c_str(), "--port", "0", "--control-port", "0", "--rate-limit",
            "100000", static_cast<char*>(nullptr));
      _exit(127);
    }
    close(fd);
    const int64_t deadline = testing::NowMs() + testing::kWaitMs;
    while ((gamePort == 0 || controlPort == 0) && testing::NowMs() < deadline) {
      if (!Alive()) break;
      const std::string text = Tail(1 << 16);
      auto portAfter = [&](const char* marker) -> uint16_t {
        const size_t at = text.find(marker);
        if (at == std::string::npos) return 0;
        const size_t eol = text.find('\n', at);
        const size_t colon = text.rfind(':', eol);
        if (colon == std::string::npos || eol == std::string::npos || colon < at) return 0;
        return static_cast<uint16_t>(std::atoi(text.c_str() + colon + 1));
      };
      gamePort = portAfter("listening on");
      controlPort = portAfter("control tap on");
      if (gamePort == 0 || controlPort == 0) usleep(20000);
    }
    if (gamePort == 0 || controlPort == 0) {
      *error = "server did not report its ports (is it the test-control build?)";
      Stop();
      return false;
    }
    if (!control.Connect(controlPort, error)) {
      Stop();
      return false;
    }
    return true;
  }

  bool Alive() {
    if (exited || pid <= 0) return false;
    int st = 0;
    if (waitpid(pid, &st, WNOHANG) == pid) {
      exited = true;
      status = st;
      return false;
    }
    return true;
  }

  std::string ExitText() const {
    if (WIFSIGNALED(status)) return std::string("killed by signal ") + strsignal(WTERMSIG(status));
    if (WIFEXITED(status)) return "exited with status " + std::to_string(WEXITSTATUS(status));
    return "stopped";
  }

  // This server's own log output (last `maxBytes`).
  std::string Tail(size_t maxBytes) const {
    std::ifstream in(logPath, std::ios::binary);
    in.seekg(0, std::ios::end);
    const std::streamoff end = in.tellg();
    std::streamoff from = std::max(logStart, end - static_cast<std::streamoff>(maxBytes));
    if (end <= from) return "";
    in.seekg(from);
    std::string text(static_cast<size_t>(end - from), '\0');
    in.read(&text[0], static_cast<std::streamsize>(text.size()));
    return text;
  }

  void Stop() {
    control.Close();
    if (pid > 0 && Alive()) {
      kill(pid, SIGTERM);
      int st = 0;
      waitpid(pid, &st, 0);
    }
    pid = -1;
  }
  ~Server() { Stop(); }
};

// ---- One game ----

struct BetaSession::Game {
  int index = 0;
  std::string id;
  std::string map;
  uint32_t seed = 0;
  std::string room;
  scenario::Scenario scenario;
  std::unique_ptr<testing::Rig> rig;
  GameLogic shadow;
  ReproRecorder recorder;
  std::string yamlHeader;
  std::vector<std::string> script;  // YAML lines under `script:`.
  int steps = 0;
  int rounds = 0;
  unsigned nonce = 1;
  std::optional<ai::JevRequest> candidates[2];
  Json events{Json::Array{}};
  size_t eventsRead = 0;
  size_t logScanned = 0;
  bool rawAccepted = false;  // A raw action changed server state: shadow checks off.
  bool dead = false;         // Server crashed/hung: no further play.
  // Raw-action capture window.
  bool capturing = false;
  std::vector<std::pair<Team, std::string>> captured;

  Game()
      : recorder([start = testing::NowMs()] { return static_cast<uint64_t>(testing::NowMs() - start); }) {}

  std::string Yaml() const {
    std::string text = yamlHeader;
    for (const std::string& line : script) text += line + "\n";
    if (script.empty()) text += "  []\n";
    return text;
  }
};

BetaSession::BetaSession(BetaConfig config) : config_(std::move(config)) {
  if (config_.runId.empty()) config_.runId = NowStamp("%Y%m%d-%H%M%S");
  std::error_code ec;
  fs::create_directories(config_.outDir, ec);
}

BetaSession::~BetaSession() { EndSession(); }

pid_t BetaSession::ServerPid() const { return server_ ? server_->pid : -1; }

std::optional<Team> BetaSession::TeamArg(const Json& args, std::string* error) const {
  const auto team = net::ParseTeamName(args["team"].AsString());
  if (!team) *error = "team must be 'blue' or 'red'";
  return team;
}

void BetaSession::Event(const std::string& source, Json event) {
  if (!game_) return;
  event.Set("src", source);
  event.Set("round", game_->shadow.RoundNumber());
  game_->events.Push(std::move(event));
}

bool BetaSession::EnsureServer(std::string* error) {
  if (server_ && server_->Alive()) return true;
  server_ = std::make_unique<Server>();
  if (!server_->Start(config_.serverBinary, (fs::path(config_.outDir) / "server.log").string(), error)) {
    server_.reset();
    return false;
  }
  return true;
}

Json BetaSession::Call(const std::string& tool, const Json& args) {
  ++calls_;
  bytesIn_ += tool.size() + args.Dump().size();
  Json result;
  try {
    if (tool == "end_session") {
      result = EndSession();
    } else if (ended_) {
      result = Error("session ended");
    } else if (calls_ > config_.maxCalls) {
      result = Error("call budget exhausted (" + std::to_string(config_.maxCalls) +
                     " calls): call end_session");
    } else if (tool == "new_game") {
      result = NewGame(args);
    } else if (tool == "get_state") {
      result = GetState(args);
    } else if (tool == "list_candidates") {
      result = ListCandidates(args);
    } else if (tool == "act") {
      result = Act(args);
    } else if (tool == "commit_turn") {
      result = CommitTurn(args);
    } else if (tool == "get_events") {
      result = GetEvents(args);
    } else if (tool == "report_finding") {
      result = ReportFinding(args);
    } else {
      result = Error("unknown tool '" + tool + "'");
    }
  } catch (const std::exception& e) {
    result = Error(std::string("tool error: ") + e.what());
  }
  bytesOut_ += result.Dump().size();
  return result;
}

Json BetaSession::NewGame(const Json& args) {
  if (gamesPlayed_ >= config_.maxGames) {
    return Error("game budget exhausted (" + std::to_string(config_.maxGames) + " games)");
  }
  if (roundsPlayed_ >= config_.maxRounds) return Error("round budget exhausted");
  FinalizeGame();
  std::string error;
  if (!EnsureServer(&error)) return Error(error);

  const std::string map = args["map"].IsString() ? args["map"].AsString() : "urban";
  const uint32_t seed = args["seed"].IsNumber()
                            ? static_cast<uint32_t>(args["seed"].AsNumber())
                            : static_cast<uint32_t>(std::random_device{}() % 100000u);
  Json spec;
  if (!BetaSceneSpec(map, seed, &spec, &error)) return Error(error);

  auto game = std::make_unique<Game>();
  game->index = ++gamesPlayed_;
  game->id = "g" + std::to_string(game->index);
  game->map = map == "hills" ? "hilly" : map;
  game->seed = seed;
  game->room = "beta" + std::to_string(getpid() % 10000) + "x" + std::to_string(game->index);
  scenario::Scenario& s = game->scenario;
  s.name = "beta_l1_" + config_.runId + "_" + game->id;
  s.sceneSpec = spec;
  s.shotRolls = BetaShotRolls(seed);
  if (!net::SceneFromSpec(spec, &s.scene, &error)) return Error(error);

  Json load;
  load.Set("t", "load_scenario");
  load.Set("room", game->room);
  load.Set("scene", spec);
  Json rolls{Json::Array{}};
  for (float r : s.shotRolls) rolls.Push(Json(static_cast<double>(r)));
  load.Set("shot_rolls", rolls);
  if (!testing::ControlOk(server_->control, load, &error)) return Error(error);

  game->rig = std::make_unique<testing::Rig>(server_->gamePort, &server_->control);
  Game* g = game.get();
  game->rig->onMessage = [g](Team team, const std::string& text) {
    if (g->capturing) g->captured.emplace_back(team, text);
    Json m;
    if (!Json::Parse(text, &m)) return;
    const std::string& type = m["t"].AsString();
    const int seq = static_cast<int>(m["seq"].AsNumber(0));
    if (type == "plans" || type == "state" || type == "world" || type == "start" || type == "peer" ||
        type == "waiting") {
      return;
    }
    if (type == "ack" && (m["ok"].AsBool(true) || seq >= kBarrierSeqBase)) return;
    Json e;
    e.Set("src", "server");
    e.Set("to", net::TeamName(team));
    e.Set("t", type);
    if (m["error"].IsString()) e.Set("error", m["error"].AsString());
    if (m["round"].IsNumber()) e.Set("round", m["round"]);
    if (m["winner"].IsString()) e.Set("winner", m["winner"].AsString());
    g->events.Push(std::move(e));
  };
  game_ = std::move(game);
  if (!game_->rig->Join(s, game_->room)) {
    HealthCheck("join");
    const std::string why = game_->rig->failures.empty() ? "join failed" : game_->rig->failures.front();
    return Error(why);
  }

  // Shadow: same scene, rolls and playbooks, recorded.
  game_->shadow = GameLogic(s.scene);
  game_->shadow.SetShotRollSource(RollSource(s.shotRolls));
  game_->recorder.Start(game_->shadow, "beta:" + game_->map + ":" + std::to_string(seed), seed,
                        NowStamp("%Y-%m-%dT%H:%M:%SZ"));
  game_->shadow.SetInputRecorder(&game_->recorder);
  for (Team team : {Team::Blue, Team::Red}) {
    const SquadPlaybook pb = game_->rig->For(team).game.Playbook(team);
    s.playbooks[static_cast<int>(team)] = pb;
    game_->shadow.SetPlaybook(team, pb);
  }

  std::ostringstream y;
  y << "# Beta tester L1 (issue #459) game " << game_->id << " of run " << config_.runId << ": "
    << game_->map << " seed " << seed << ", recorded by tactics_beta_play.\n"
    << "# Replays through scenario_tests / net_scenario_tests / tactics_visual_tests --video.\n"
    << "name: " << s.name << "\n"
    << "tags: [beta-l1]\n"
    << "map: " << spec["map"].Dump() << "\n"
    << "units:\n";
  for (const Json& u : spec["units"].AsArray()) y << "  - " << u.Dump() << "\n";
  y << "playbook:\n"
    << "  blue: " << PlaybookYaml(s.playbooks[0]) << "\n"
    << "  red: " << PlaybookYaml(s.playbooks[1]) << "\n"
    << "shot_rolls: " << rolls.Dump() << "\n"
    << "script:\n";
  game_->yamlHeader = y.str();

  Json out = Ok();
  out.Set("game", game_->id);
  out.Set("map", game_->map);
  out.Set("seed", Json(static_cast<double>(seed)));
  Json teams;
  for (Team team : {Team::Blue, Team::Red}) {
    Json ids{Json::Array{}};
    for (const Unit& u : s.scene.units) if (u.team == team) ids.Push(u.id);
    teams.Set(net::TeamName(team), std::move(ids));
  }
  out.Set("units", std::move(teams));
  out.Set("map_half_extent", Json(Round2(s.scene.mapHalfExtent)));
  out.Set("hint", "You play both teams. get_state(team) -> plan with act -> commit_turn.");
  return out;
}

Json BetaSession::GetState(const Json& args) {
  if (!game_) return Error("no game: call new_game first");
  std::string error;
  const auto team = TeamArg(args, &error);
  if (!team) return Error(error);
  testing::Player& p = game_->rig->For(*team);
  const GameLogic& g = p.game;
  Json out = Ok();
  out.Set("game", game_->id);
  out.Set("team", net::TeamName(*team));
  out.Set("round", g.RoundNumber());
  const char* phase = g.Mode() == InputMode::GameOver ? "game_over"
                      : g.Mode() == InputMode::Executing ? "executing" : "planning";
  out.Set("phase", phase);
  if (g.Winner()) out.Set("winner", net::TeamName(*g.Winner()));
  Json own{Json::Array{}}, enemies{Json::Array{}}, hidden{Json::Array{}};
  for (const Unit& u : g.GetScene().units) {
    if (u.team == *team) {
      Json j;
      j.Set("id", u.id);
      j.Set("p", Point(u.position));
      j.Set("yaw", Json(std::round(u.facingYaw * 180.0f / kPiF)));
      j.Set("alive", Json(u.alive));
      j.Set("gren", u.grenades);
      j.Set("plan", PlanName(u.plan.type));
      own.Push(std::move(j));
    } else if (Hidden(u.position)) {
      hidden.Push(u.id);
    } else {
      Json j;
      j.Set("id", u.id);
      j.Set("p", Point(u.position));
      j.Set("alive", Json(u.alive));
      enemies.Push(std::move(j));
    }
  }
  out.Set("own", std::move(own));
  out.Set("enemies", std::move(enemies));
  out.Set("hidden_enemies", std::move(hidden));
  Json unplanned;
  for (Team t : {Team::Blue, Team::Red}) {
    Json ids{Json::Array{}};
    for (const Unit& u : game_->rig->For(t).game.GetScene().units) {
      if (u.team == t && u.alive && u.plan.type == PlannedActionType::None) ids.Push(u.id);
    }
    unplanned.Set(net::TeamName(t), std::move(ids));
  }
  out.Set("unplanned", std::move(unplanned));
  Json budget;
  budget.Set("calls_left", config_.maxCalls - calls_);
  budget.Set("rounds_left", config_.maxRounds - roundsPlayed_);
  out.Set("budget", std::move(budget));
  return out;
}

Json BetaSession::ListCandidates(const Json& args) {
  if (!game_) return Error("no game: call new_game first");
  if (game_->dead) return Error("game is dead (server crashed or hung): start a new_game");
  std::string error;
  const auto team = TeamArg(args, &error);
  if (!team) return Error(error);
  auto request = ai::BuildJevRequest(game_->rig->For(*team).game, *team, game_->nonce++);
  Json list{Json::Array{}};
  const bool verbose = args["verbose"].AsBool(false);
  if (request) {
    for (const ai::JevCandidate& c : request->candidates) {
      Json j;
      j.Set("id", c.id);
      j.Set("fig", c.actorId);
      j.Set("kind", CandidateKind(c.kind));
      if (c.kind == ai::JevActionKind::Move) j.Set("to", Point(c.destination));
      if (c.kind == ai::JevActionKind::Shoot) {
        j.Set("target", c.targetId);
        j.Set("shots", c.shots);
      }
      if (c.kind == ai::JevActionKind::Throw) j.Set("at", Point(c.aimPoint));
      if (verbose) j.Set("desc", c.description);
      list.Push(std::move(j));
    }
  }
  game_->candidates[static_cast<int>(*team)] = std::move(request);
  Json out = Ok();
  out.Set("team", net::TeamName(*team));
  out.Set("candidates", std::move(list));
  return out;
}

Json BetaSession::ApplyStep(Team team, const Json& step, bool fromCandidate) {
  scenario::ScenarioAction action;
  std::string error;
  if (!StepToAction(step, &action, &error)) return Error(error);
  Game& g = *game_;
  testing::Rig& rig = *g.rig;
  testing::Player& p = rig.For(team);
  const int index = g.steps;

  // 1. Trial on a copy of the acting team's own (fog-filtered) mirror: what
  //    the player's client would allow.
  {
    GameLogic trial = p.game;
    scenario::ScenarioResult r;
    const bool ok = scenario::ExecuteAction(trial, g.scenario.scene, action, index, &r);
    if (!ok || !r.failures.empty() || trial.Mode() != InputMode::AwaitingSelection) {
      Json out = Error("rejected by the client rules");
      out.Set("rejected_by", "client");
      Json reasons{Json::Array{}};
      for (const auto& f : r.failures) reasons.Push(f);
      if (r.failures.empty()) reasons.Push("the click sequence did not complete a plan");
      out.Set("reasons", std::move(reasons));
      g.script.push_back("  # rejected by client: " + step.Dump());
      return out;
    }
  }

  // 2. The real mirror, shipped to the server.
  rig.failures.clear();
  scenario::ScenarioResult local;
  scenario::ExecuteAction(p.game, g.scenario.scene, action, index, &local);
  rig.Sync(p);
  std::vector<std::string> serverErrors = rig.failures;
  rig.failures.clear();
  if (!HealthCheck("act")) {
    Json out = Error("server crashed or hung while applying the action (finding filed)");
    out.Set("findings", findingsCount_);
    return out;
  }
  ++g.steps;
  g.candidates[0].reset();
  g.candidates[1].reset();

  // 3. The shadow (full-information oracle; also what the ReproLog records).
  scenario::ScenarioResult shadowResult;
  const bool shadowOk =
      scenario::ExecuteAction(g.shadow, g.scenario.scene, action, index, &shadowResult) &&
      shadowResult.failures.empty();

  Json out = Ok();
  out.Set("step", step);
  if (!serverErrors.empty()) {
    out.Set("ok", Json(false));
    out.Set("rejected_by", "server");
    Json reasons{Json::Array{}};
    for (const auto& f : serverErrors) reasons.Push(f);
    out.Set("reasons", reasons);
    g.script.push_back("  # rejected by server: " + step.Dump());
    if (shadowOk && !g.rawAccepted) {
      AddFinding("desync", "Server rejected a plan the client and the oracle accepted",
                 "step " + step.Dump() + "\nserver: " + serverErrors.front(), true);
    }
    return out;
  }
  g.script.push_back(std::string("  - ") + step.Dump() + (fromCandidate ? "  # candidate" : ""));
  if (!shadowOk && !g.rawAccepted) {
    std::string why = shadowResult.failures.empty() ? "no plan" : shadowResult.failures.front();
    AddFinding("desync", "Server accepted a plan the full-information oracle rejects",
               "step " + step.Dump() + "\noracle: " + why, true);
  }
  return out;
}

Json BetaSession::Act(const Json& args) {
  if (!game_) return Error("no game: call new_game first");
  if (game_->dead) return Error("game is dead (server crashed or hung): start a new_game");
  Game& g = *game_;
  if (args["candidate"].IsString()) {
    const std::string& id = args["candidate"].AsString();
    for (Team team : {Team::Blue, Team::Red}) {
      const auto& req = g.candidates[static_cast<int>(team)];
      if (!req) continue;
      for (const ai::JevCandidate& c : req->candidates) {
        if (c.id == id) return ApplyStep(team, CandidateStep(c), true);
      }
    }
    return Error("unknown or stale candidate id (list_candidates again after any act/commit)");
  }
  if (args["step"].IsObject()) {
    const Json& step = args["step"];
    const int actor = static_cast<int>(step["actor"].AsNumber(-1));
    for (const Unit& u : g.scenario.scene.units) {
      if (u.id == actor) return ApplyStep(u.team, step, false);
    }
    return Error("unknown actor " + std::to_string(actor));
  }
  if (args.Has("raw") || args["raw_text"].IsString()) {
    // Free-form protocol message straight onto the team's socket: no client
    // validation, so the server's own checks are what is probed.
    std::string error;
    const auto team = TeamArg(args, &error);
    if (!team) return Error("raw actions need team: " + error);
    const std::string text = args["raw_text"].IsString() ? args["raw_text"].AsString() : args["raw"].Dump();
    testing::Player& p = g.rig->For(*team);
    g.rig->failures.clear();
    g.captured.clear();
    g.capturing = true;
    p.ws.Send(text);
    g.rig->Barrier(p);
    g.capturing = false;
    if (p.client.playingBack()) g.rig->PlayOut();
    g.rig->failures.erase(std::remove_if(g.rig->failures.begin(), g.rig->failures.end(),
                                         [](const std::string& f) {
                                           return f.find("timed out") == std::string::npos;
                                         }),
                          g.rig->failures.end());
    if (!HealthCheck("raw action")) {
      Json out = Error("server crashed or hung on the raw message (finding filed)");
      out.Set("sent", text);
      return out;
    }
    Json replies{Json::Array{}};
    bool accepted = false, rejected = false;
    for (const auto& [to, reply] : g.captured) {
      Json m;
      if (!Json::Parse(reply, &m)) continue;
      const std::string& type = m["t"].AsString();
      const int seq = static_cast<int>(m["seq"].AsNumber(0));
      if (type == "plans" || type == "state" || (type == "ack" && seq >= kBarrierSeqBase)) continue;
      if (type == "ack" && to == *team) (m["ok"].AsBool() ? accepted : rejected) = true;
      if (type == "error" && to == *team) rejected = true;
      Json r;
      r.Set("to", net::TeamName(to));
      r.Set("t", type);
      if (m["error"].IsString()) r.Set("error", m["error"].AsString());
      if (m["seq"].IsNumber()) r.Set("seq", m["seq"]);
      replies.Push(std::move(r));
      if (replies.AsArray().size() >= 12) break;
    }
    Json parsed;
    const std::string type = Json::Parse(text, &parsed) ? parsed["t"].AsString() : "";
    if (accepted && type != "reaction" && type != "focus") g.rawAccepted = true;
    g.script.push_back("  # raw (" + std::string(net::TeamName(*team)) + ", " +
                       (accepted ? "accepted" : rejected ? "rejected" : "no reply") + "): " + text);
    g.candidates[0].reset();
    g.candidates[1].reset();
    Json out = Ok();
    out.Set("sent", text);
    out.Set("accepted", Json(accepted));
    out.Set("server_replies", std::move(replies));
    if (g.rawAccepted) {
      out.Set("note", "server state changed outside the scripted path: oracle checks are off for this game");
    }
    return out;
  }
  return Error("act needs one of: candidate (id), step (script step object), raw/raw_text (+team)");
}

Json BetaSession::CommitTurn(const Json& args) {
  if (!game_) return Error("no game: call new_game first");
  if (game_->dead) return Error("game is dead (server crashed or hung): start a new_game");
  if (roundsPlayed_ >= config_.maxRounds) return Error("round budget exhausted: call end_session");
  Game& g = *game_;
  if (g.rounds >= config_.maxRoundsPerGame) {
    return Error("per-game round cap reached: start a new_game or end_session");
  }
  if (g.rig->Blue().game.Mode() == InputMode::GameOver) {
    return Error("game over: start a new_game (or end_session)");
  }
  const std::string fill = args["fill"].IsString() ? args["fill"].AsString() : "none";
  if (fill != "none" && fill != "pass" && fill != "jev") return Error("fill must be none|pass|jev");
  int filled = 0;
  if (fill != "none") {
    for (Team team : {Team::Blue, Team::Red}) {
      std::vector<std::string> choices;
      std::optional<ai::JevRequest> request;
      if (fill == "jev") {
        request = ai::BuildJevRequest(g.rig->For(team).game, team, g.nonce++);
        if (request) choices = ai::DeterministicFallbackChoice(*request);
      }
      std::vector<int> pending;
      for (const Unit& u : g.rig->For(team).game.GetScene().units) {
        if (u.team == team && u.alive && u.plan.type == PlannedActionType::None) pending.push_back(u.id);
      }
      for (int id : pending) {
        bool done = false;
        if (request) {
          for (const std::string& choice : choices) {
            for (const ai::JevCandidate& c : request->candidates) {
              if (c.id != choice || c.actorId != id) continue;
              done = ApplyStep(team, CandidateStep(c), true)["ok"].AsBool();
            }
          }
        }
        if (!done) {
          Json pass;
          pass.Set("action", "pass");
          pass.Set("actor", id);
          done = ApplyStep(team, pass, false)["ok"].AsBool();
        }
        if (game_->dead) return Error("server died while filling plans (finding filed)");
        filled += done ? 1 : 0;
      }
    }
  }
  for (Team team : {Team::Blue, Team::Red}) {
    if (!g.rig->For(team).game.CanCommitRound()) {
      Json out = Error("cannot commit: every living figure on both teams needs a plan (or use fill)");
      out.Set("filled", filled);
      return out;
    }
  }
  const int roundBefore = g.shadow.RoundNumber();
  g.script.push_back("  - {\"action\": \"commit\"}");
  scenario::ScenarioAction commit;
  commit.kind = scenario::ScenarioAction::Kind::Commit;
  scenario::ScenarioResult shadowResult;
  scenario::ExecuteAction(g.shadow, g.scenario.scene, commit, g.steps, &shadowResult);
  g.rig->failures.clear();
  g.rig->Commit();
  ++g.steps;
  ++g.rounds;
  ++roundsPlayed_;
  g.candidates[0].reset();
  g.candidates[1].reset();
  const std::vector<std::string> rigErrors = g.rig->failures;
  g.rig->failures.clear();
  if (!HealthCheck("commit")) return Error("server crashed or hung during the round (finding filed)");
  for (const std::string& e : rigErrors) {
    Json ev;
    ev.Set("t", "rig_error");
    ev.Set("error", e);
    Event("tool", ev);
  }
  const int findingsBefore = findingsCount_;
  CheckRoundConsistency();

  const GameLogic& blue = g.rig->Blue().game;
  Json out = Ok();
  out.Set("round_played", roundBefore);
  out.Set("round", blue.RoundNumber());
  out.Set("over", Json(blue.Mode() == InputMode::GameOver));
  if (blue.Winner()) out.Set("winner", net::TeamName(*blue.Winner()));
  out.Set("filled", filled);
  out.Set("new_events", static_cast<int>(g.events.AsArray().size() - g.eventsRead));
  out.Set("new_findings", findingsCount_ - findingsBefore);
  out.Set("rounds_left", config_.maxRounds - roundsPlayed_);
  return out;
}

void BetaSession::CheckRoundConsistency() {
  Game& g = *game_;
  Json dump;
  if (!g.rig->DumpState(g.room, &dump)) {
    g.rig->failures.clear();
    HealthCheck("dump_state");
    return;
  }
  std::vector<std::string> oracle, fog;
  if (!g.rawAccepted) {
    if (static_cast<int>(dump["round"].AsNumber(-1)) != g.shadow.RoundNumber()) {
      oracle.push_back("round: server " + std::to_string(static_cast<int>(dump["round"].AsNumber(-1))) +
                       ", oracle " + std::to_string(g.shadow.RoundNumber()));
    }
    for (const Json& e : dump["units"].AsArray()) {
      const int id = static_cast<int>(e["id"].AsNumber(-1));
      const Unit* truth = g.shadow.FindUnit(id);
      if (!truth) continue;
      glm::vec3 pos;
      net::DecodeVec3(e["pos"], &pos);
      const bool alive = e["alive"].AsBool(true);
      if (alive != truth->alive) {
        oracle.push_back("unit " + std::to_string(id) + " alive: server " + (alive ? "yes" : "no") +
                         ", oracle " + (truth->alive ? "yes" : "no"));
      } else if (alive && glm::distance(pos, truth->position) > kPositionTolerance) {
        std::ostringstream m;
        m << "unit " << id << " position: server " << Point(pos).Dump() << ", oracle "
          << Point(truth->position).Dump();
        oracle.push_back(m.str());
      }
    }
  }
  for (Team viewer : {Team::Blue, Team::Red}) {
    const GameLogic& mirror = g.rig->For(viewer).game;
    std::vector<int> visible;
    for (const Json& id : dump[std::string("visible_") + net::TeamName(viewer)].AsArray()) {
      visible.push_back(static_cast<int>(id.AsNumber(-1)));
    }
    for (const Json& e : dump["units"].AsArray()) {
      const int id = static_cast<int>(e["id"].AsNumber(-1));
      const Unit* seen = mirror.FindUnit(id);
      if (!seen || !e["alive"].AsBool(true)) continue;
      glm::vec3 pos;
      net::DecodeVec3(e["pos"], &pos);
      const bool own = seen->team == viewer;
      const bool shown = own || std::find(visible.begin(), visible.end(), id) != visible.end();
      const std::string who = std::string(net::TeamName(viewer)) + " client";
      if (shown && (Hidden(seen->position) || glm::distance(seen->position, pos) > kPositionTolerance)) {
        fog.push_back(who + " mirror of unit " + std::to_string(id) + " disagrees with the server");
      } else if (!shown && !Hidden(seen->position)) {
        fog.push_back(who + " shows unit " + std::to_string(id) + " that the server's fog hides");
      }
    }
  }
  auto join = [](const std::vector<std::string>& v) {
    std::string s;
    for (size_t i = 0; i < v.size() && i < 6; ++i) s += (i ? "\n" : "") + v[i];
    return s;
  };
  if (!oracle.empty()) {
    AddFinding("desync", "Server state diverged from the in-process oracle after a round", join(oracle), true);
  }
  if (!fog.empty()) {
    AddFinding("desync", "Client mirror disagrees with the server's fog-filtered state", join(fog), true);
  }
}

bool BetaSession::HealthCheck(const std::string& during) {
  if (!game_) return true;
  if (!server_ || !server_->Alive()) {
    const std::string tail = server_ ? server_->Tail(6000) : "";
    const std::string exit = server_ ? server_->ExitText() : "no server";
    // Signature from the first FATAL line and the first frames (addresses stripped).
    std::string key = exit;
    std::istringstream lines(tail);
    std::string line;
    int frames = 0;
    bool fatal = false;
    while (std::getline(lines, line)) {
      if (line.find("FATAL") != std::string::npos && !fatal) {
        key += "|" + line;
        fatal = true;
      } else if (fatal && frames < 4 && line.find('(') != std::string::npos) {
        std::string frame = line.substr(0, line.find('['));
        const size_t slash = frame.rfind('/', frame.find('('));
        if (slash != std::string::npos) frame = frame.substr(slash + 1);  // Machine-independent.
        key += "|" + frame;
        ++frames;
      }
    }
    const bool assertion = tail.find("Assertion") != std::string::npos ||
                           tail.find("uncaught exception") != std::string::npos;
    game_->dead = true;
    AddFinding(assertion ? "assert" : "crash", "tbgwaf_server " + exit + " during " + during,
               "signature key: " + key + "\n--- server log tail ---\n" + tail, true);
    server_.reset();
    return false;
  }
  for (const std::string& f : game_->rig->failures) {
    if (f.find("timed out") != std::string::npos) {
      game_->dead = true;
      AddFinding("hang", "tbgwaf_server stopped answering during " + during,
                 f + "\n--- server log tail ---\n" + server_->Tail(4000), true);
      server_->Stop();
      server_.reset();
      return false;
    }
  }
  return true;
}

Json BetaSession::AddFinding(const std::string& kind, const std::string& title,
                             const std::string& details, bool automatic) {
  const bool crashClass = kind == "crash" || kind == "assert" || kind == "hang" || kind == "desync";
  // Crashes dedup on the log-derived key in `details`' first line.
  std::string key = title;
  if (kind == "crash" || kind == "assert") key = details.substr(0, details.find('\n'));
  const std::string signature = Signature(kind, key);
  if (std::find(signatures_.begin(), signatures_.end(), signature) != signatures_.end()) {
    Json out = Ok();
    out.Set("duplicate", Json(true));
    out.Set("signature", signature);
    return out;
  }
  signatures_.push_back(signature);
  const std::string id = "f" + std::to_string(++findingsCount_);
  const fs::path dir = fs::path(config_.outDir) / "findings" / id;
  Json f;
  f.Set("id", id);
  f.Set("run", config_.runId);
  f.Set("kind", kind);
  f.Set("class", crashClass ? "crash" : "triage");
  f.Set("title", title);
  f.Set("details", details);
  f.Set("signature", signature);
  f.Set("automatic", Json(automatic));
  f.Set("date", NowStamp("%Y-%m-%d"));
  if (game_) {
    f.Set("game", game_->id);
    f.Set("map", game_->map);
    f.Set("seed", Json(static_cast<double>(game_->seed)));
    f.Set("round", game_->shadow.RoundNumber());
    f.Set("step", game_->steps);
    std::string yaml = game_->Yaml();
    yaml += "# finding " + id + " (" + kind + "): " + title + " -- at step " +
            std::to_string(game_->steps) + ", round " + std::to_string(game_->shadow.RoundNumber()) + "\n";
    WriteFile(dir / "scenario.yaml", yaml);
    WriteFile(dir / "repro.jsonl", game_->recorder.Text());
    Json files{Json::Array{}};
    files.Push("scenario.yaml");
    files.Push("repro.jsonl");
    f.Set("files", std::move(files));
    Json ev;
    ev.Set("t", "finding");
    ev.Set("id", id);
    ev.Set("kind", kind);
    ev.Set("title", title);
    Event("tool", ev);
  }
  WriteFile(dir / "finding.json", f.Dump() + "\n");
  findings_.Push(f);
  Json out = Ok();
  out.Set("finding", id);
  out.Set("signature", signature);
  out.Set("class", crashClass ? "crash" : "triage");
  return out;
}

Json BetaSession::ReportFinding(const Json& args) {
  const std::string kind = args["kind"].AsString();
  if (kind != "gameplay" && kind != "rule" && kind != "exploit" && kind != "desync") {
    return Error("kind must be gameplay|rule|exploit|desync (crashes and hangs are filed automatically)");
  }
  if (!args["title"].IsString() || args["title"].AsString().size() < 8) {
    return Error("title (one line, >= 8 chars) required");
  }
  std::string details = args["details"].AsString();
  if (args["rules_ref"].IsString()) details += "\nRules reference: " + args["rules_ref"].AsString();
  return AddFinding(kind, args["title"].AsString(), details, false);
}

Json BetaSession::GetEvents(const Json& args) {
  if (!game_) return Error("no game: call new_game first");
  Game& g = *game_;
  // Simulation log lines from the oracle (shots, knockdowns, round ends).
  const ReproLog& log = g.recorder.Log();
  for (; g.logScanned < log.entries.size(); ++g.logScanned) {
    const ReproEntry& e = log.entries[g.logScanned];
    if (e.kind != ReproEntry::Kind::Log) continue;
    Json ev;
    ev.Set("src", "sim");
    ev.Set("round", e.round);
    ev.Set("msg", e.message);
    g.events.Push(std::move(ev));
  }
  const int limit = static_cast<int>(args["limit"].AsNumber(40));
  Json list{Json::Array{}};
  const auto& all = g.events.AsArray();
  while (g.eventsRead < all.size() && static_cast<int>(list.AsArray().size()) < limit) {
    list.Push(all[g.eventsRead++]);
  }
  Json out = Ok();
  out.Set("events", std::move(list));
  out.Set("more", Json(g.eventsRead < all.size()));
  return out;
}

void BetaSession::FinalizeGame() {
  if (!game_) return;
  Game& g = *game_;
  const fs::path dir = fs::path(config_.outDir) / "games" / g.id;
  WriteFile(dir / "scenario.yaml", g.Yaml());
  WriteFile(dir / "repro.jsonl", g.recorder.Text());
  Json info;
  info.Set("game", g.id);
  info.Set("map", g.map);
  info.Set("seed", Json(static_cast<double>(g.seed)));
  info.Set("rounds", g.rounds);
  info.Set("steps", g.steps);
  info.Set("over", Json(g.shadow.Mode() == InputMode::GameOver));
  if (g.shadow.Winner()) info.Set("winner", net::TeamName(*g.shadow.Winner()));
  info.Set("raw_accepted", Json(g.rawAccepted));
  info.Set("dead", Json(g.dead));
  WriteFile(dir / "game.json", info.Dump() + "\n");
  gamesSummary_.Push(info);
  game_->shadow.SetInputRecorder(nullptr);
  game_.reset();
}

Json BetaSession::EndSession() {
  if (!ended_) {
    FinalizeGame();
    if (server_) server_->Stop();
    server_.reset();
    ended_ = true;
  }
  Json s;
  s.Set("ok", Json(true));
  s.Set("run", config_.runId);
  s.Set("calls", calls_);
  s.Set("rounds", roundsPlayed_);
  s.Set("bytes_in", Json(static_cast<double>(bytesIn_)));
  s.Set("bytes_out", Json(static_cast<double>(bytesOut_)));
  // Rough tool-traffic token estimate (~4 chars/token); the agent's own
  // reasoning is not visible here and is reported separately if known.
  s.Set("tool_tokens_est", Json(static_cast<double>((bytesIn_ + bytesOut_) / 4)));
  Json budget;
  budget.Set("max_calls", config_.maxCalls);
  budget.Set("max_rounds", config_.maxRounds);
  budget.Set("max_games", config_.maxGames);
  s.Set("budget", budget);
  s.Set("games", gamesSummary_);
  s.Set("findings", findings_);
  WriteFile(fs::path(config_.outDir) / "summary.json", s.Dump() + "\n");
  return s;
}

// ---- Tool descriptors ----

namespace {

Json Prop(const char* type, const char* description) {
  Json p;
  p.Set("type", type);
  p.Set("description", description);
  return p;
}

Json Tool(const char* name, const char* description, Json properties,
          std::vector<std::string> required = {}) {
  Json schema;
  schema.Set("type", "object");
  schema.Set("properties", std::move(properties));
  Json req{Json::Array{}};
  for (const auto& r : required) req.Push(r);
  schema.Set("required", std::move(req));
  Json t;
  t.Set("name", name);
  t.Set("description", description);
  t.Set("inputSchema", std::move(schema));
  return t;
}

}  // namespace

Json BetaSession::ToolList() {
  Json tools{Json::Array{}};
  {
    Json p;
    p.Set("seed", Prop("integer", "Map seed (random if omitted)."));
    p.Set("map", Prop("string", "urban (default), hilly, or arena (small seeded yard, fast contact)."));
    tools.Push(Tool("new_game",
                    "Start a fresh seeded match on the test server (ends the current game). You "
                    "control both teams. Every game is recorded as a scenario YAML + ReproLog.",
                    p));
  }
  {
    Json p;
    p.Set("team", Prop("string", "blue or red: whose fog-filtered client view to return."));
    tools.Push(Tool("get_state",
                    "Compact fog-filtered state as that team's client sees it: own figures "
                    "(id, p=[x,y,z], yaw deg, alive, gren, plan), visible enemies, hidden enemy "
                    "ids, unplanned figures per team, remaining budget.",
                    p, {"team"}));
  }
  {
    Json p;
    p.Set("team", Prop("string", "blue or red."));
    p.Set("verbose", Prop("boolean", "Include the planner's prose description per option."));
    tools.Push(Tool("list_candidates",
                    "Pre-validated legal options per unplanned figure from JevPlanner (move/shoot/"
                    "throw/pass). Ids are valid until the next act/commit_turn.",
                    p, {"team"}));
  }
  {
    Json p;
    p.Set("candidate", Prop("string", "A list_candidates id."));
    p.Set("step", Prop("object",
                       "Free-form scripted action through the actor's own client (scenario YAML "
                       "step shape): {action: move, actor, destination: [x,y,z], waypoints?, "
                       "final_facing_degrees?} | {action: shoot, actor, target | at: [x,y,z], "
                       "shots?} | {action: throw, actor, at} | {action: pass|cancel, actor} | "
                       "{action: peek, actor, side: left|right|over}."));
    p.Set("raw", Prop("object",
                      "Raw protocol message sent straight on `team`'s socket, bypassing client "
                      "validation (probes server checks), e.g. {t: move, unit, waypoints: "
                      "[[x,y,z]]}, {t: shoot, unit, target, shots}, {t: commit}, {t: new_match}."));
    p.Set("raw_text", Prop("string", "Like raw but sent verbatim (malformed JSON allowed)."));
    p.Set("team", Prop("string", "Sender for raw/raw_text: blue or red."));
    tools.Push(Tool("act",
                    "Plan one action. Exactly one of candidate | step | raw | raw_text. Returns "
                    "whether the client, server and oracle accepted it.",
                    p));
  }
  {
    Json p;
    p.Set("fill", Prop("string",
                       "none (default) | pass | jev: first plan every still-unplanned living "
                       "figure (pass, or the deterministic planner choice)."));
    tools.Push(Tool("commit_turn",
                    "Commit the round for both teams and play it out. Afterwards the server state "
                    "is checked against the oracle and both clients' fog (desyncs are filed "
                    "automatically).",
                    p));
  }
  {
    Json p;
    p.Set("limit", Prop("integer", "Max events (default 40)."));
    tools.Push(Tool("get_events",
                    "New events since the last call: server notices/errors, simulation log lines "
                    "(oracle: shots, knockdowns, round ends) and filed findings.",
                    p));
  }
  {
    Json p;
    p.Set("kind", Prop("string", "gameplay | rule | exploit | desync."));
    p.Set("title", Prop("string", "One-line summary."));
    p.Set("details", Prop("string", "What you did, expected vs observed."));
    p.Set("rules_ref", Prop("string", "Doc/section the expectation comes from."));
    tools.Push(Tool("report_finding",
                    "Record a judgement-call finding (filed as a needs-triage issue by the router, "
                    "the owner decides). Saves the current game's repro YAML + ReproLog with it.",
                    p, {"kind", "title"}));
  }
  tools.Push(Tool("end_session", "Finish: write the last game's artifacts and summary.json.", Json(Json::Object{})));
  return tools;
}

// ---- MCP (JSON-RPC 2.0) ----

std::string BetaMcp::Handle(const std::string& line) {
  Json msg;
  auto reply = [&](Json idValue, Json result, std::optional<std::pair<int, std::string>> err = {}) {
    Json r;
    r.Set("jsonrpc", "2.0");
    r.Set("id", std::move(idValue));
    if (err) {
      Json e;
      e.Set("code", err->first);
      e.Set("message", err->second);
      r.Set("error", std::move(e));
    } else {
      r.Set("result", std::move(result));
    }
    return r.Dump();
  };
  if (!Json::Parse(line, &msg) || !msg.IsObject()) {
    return reply(Json(), Json(), std::make_pair(-32700, std::string("parse error")));
  }
  if (!msg.Has("id")) return "";  // Notification (e.g. notifications/initialized).
  const Json id = msg["id"];
  const std::string& method = msg["method"].AsString();
  if (method == "initialize") {
    Json result;
    result.Set("protocolVersion", msg["params"]["protocolVersion"].IsString()
                                      ? msg["params"]["protocolVersion"].AsString()
                                      : std::string("2025-06-18"));
    Json caps;
    caps.Set("tools", Json(Json::Object{}));
    result.Set("capabilities", std::move(caps));
    Json info;
    info.Set("name", "tbgwaf-beta-play");
    info.Set("version", "1");
    result.Set("serverInfo", std::move(info));
    return reply(id, std::move(result));
  }
  if (method == "ping") return reply(id, Json(Json::Object{}));
  if (method == "tools/list") {
    Json result;
    result.Set("tools", BetaSession::ToolList());
    return reply(id, std::move(result));
  }
  if (method == "tools/call") {
    const Json& params = msg["params"];
    const Json out = session_->Call(params["name"].AsString(),
                                    params["arguments"].IsObject() ? params["arguments"] : Json(Json::Object{}));
    Json content;
    content.Set("type", "text");
    content.Set("text", out.Dump());
    Json result;
    Json items{Json::Array{}};
    items.Push(std::move(content));
    result.Set("content", std::move(items));
    result.Set("isError", Json(!out["ok"].AsBool(false)));
    return reply(id, std::move(result));
  }
  return reply(id, Json(), std::make_pair(-32601, "unknown method '" + method + "'"));
}

}  // namespace tactics::beta
