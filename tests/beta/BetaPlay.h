#pragma once

// Beta tester L1 (issue #459): a structured play API over the test-control
// server for an LLM agent hunting exploits and rule edge cases.
//
// A BetaSession owns one tbgwaf_server_testctl process and plays games on it
// through the same headless rig the networked scenario tests use (one
// GameLogic mirror + RemoteClient per team, tests/net/NetRig.h). The agent
// drives both teams through a small tool set (new_game, get_state,
// list_candidates, act, commit_turn, get_events, report_finding,
// end_session); BetaMcp exposes it as an MCP server (JSON-RPC 2.0, one
// message per line) over stdio or a Unix socket.
//
// Alongside the networked game the session keeps an in-process "shadow"
// GameLogic that receives the same scripted inputs. It is what the ReproLog
// records (so a log replays headlessly), and after every round the server's
// unfiltered state is checked against it and against each team's fog-filtered
// mirror: a mismatch is filed automatically as a desync finding. A dead server
// is a crash finding, a server that stops answering is a hang finding. Every
// game also becomes a scenario YAML (map spec + units + script) that the
// scenario runners and `tactics_visual_tests --video` accept unchanged.
//
// Layout of the output directory (see docs/beta-tester.md):
//   server.log, summary.json
//   games/g<N>/scenario.yaml, repro.jsonl, game.json
//   findings/f<N>/finding.json, scenario.yaml, repro.jsonl

#include <sys/types.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "net/Json.h"

namespace tactics::beta {

using net::Json;

struct BetaConfig {
  std::string serverBinary;  // tbgwaf_server_testctl.
  std::string outDir = "beta-out";
  // Per-session budget (cost control): every tool call counts; rounds are
  // committed rounds across all games. Exhausted budgets refuse further
  // calls except end_session.
  int maxCalls = 400;
  int maxRounds = 80;
  int maxGames = 5;
  // Abort a single game after this many rounds (stalemates).
  int maxRoundsPerGame = 30;
  std::string runId;  // Free-form; defaults to a timestamp.
};

// Deterministic per-seed shot rolls (k/1000, so the decimal text the YAML
// and the wire carry parses back to the identical float everywhere).
std::vector<float> BetaShotRolls(uint32_t seed);

// Scene spec of a seeded match on `map` ("urban" | "hilly"), with the units
// placed by the live match's spawn hints and written out explicitly. The
// returned spec has been through Json text once, so building a Scene from it
// gives the same numbers the server and the YAML see.
bool BetaSceneSpec(const std::string& map, uint32_t seed, Json* spec, std::string* error);

// Replays a session's repro.jsonl headlessly (scene id "beta:<map>:<seed>").
// Returns false with *error set if it cannot run; mismatches land in
// *mismatches (0 = exact reproduction).
bool ReplayBetaLog(const std::string& text, int* mismatches, int* inputs, std::string* error);

class BetaSession {
 public:
  explicit BetaSession(BetaConfig config);
  ~BetaSession();
  BetaSession(const BetaSession&) = delete;
  BetaSession& operator=(const BetaSession&) = delete;

  // Tool entry point: dispatches by name, applies the budget and accounting.
  // Always returns an object; failures carry {"ok": false, "error": ...}.
  Json Call(const std::string& tool, const Json& args);

  // The tool descriptors (MCP `tools/list` shape).
  static Json ToolList();

  // Finalizes the current game and writes summary.json. Idempotent.
  Json EndSession();

  const BetaConfig& config() const { return config_; }
  // The running server's pid (-1 if none); tests use it to simulate a crash.
  pid_t ServerPid() const;

 private:
  struct Game;
  struct Server;

  Json NewGame(const Json& args);
  Json GetState(const Json& args);
  Json ListCandidates(const Json& args);
  Json Act(const Json& args);
  Json CommitTurn(const Json& args);
  Json GetEvents(const Json& args);
  Json ReportFinding(const Json& args);

  bool EnsureServer(std::string* error);
  void FinalizeGame();
  // Checks the server process / rig after an operation; files crash/hang
  // findings. Returns false if the game can no longer continue.
  bool HealthCheck(const std::string& during);
  void CheckRoundConsistency();
  Json ApplyStep(Team team, const Json& step, bool fromCandidate);
  Json AddFinding(const std::string& kind, const std::string& title, const std::string& details,
                  bool automatic);
  void Event(const std::string& source, Json event);
  std::optional<Team> TeamArg(const Json& args, std::string* error) const;

  BetaConfig config_;
  std::unique_ptr<Server> server_;
  std::unique_ptr<Game> game_;
  int gamesPlayed_ = 0;
  int roundsPlayed_ = 0;
  int calls_ = 0;
  uint64_t bytesIn_ = 0, bytesOut_ = 0;
  int findingsCount_ = 0;
  std::vector<std::string> signatures_;  // Findings filed this session (dedup).
  Json findings_{Json::Array{}};
  Json gamesSummary_{Json::Array{}};
  bool ended_ = false;
};

// MCP JSON-RPC handler over a BetaSession. Handle() takes one message and
// returns the reply line ("" for notifications).
class BetaMcp {
 public:
  explicit BetaMcp(BetaSession* session) : session_(session) {}
  std::string Handle(const std::string& line);

 private:
  BetaSession* session_;
};

}  // namespace tactics::beta
