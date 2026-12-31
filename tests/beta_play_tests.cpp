// Beta tester L1 tool layer (issue #459) against a real tbgwaf_server_testctl:
//   tactics_beta_play_tests <tbgwaf_server_testctl> [out dir]
// Covers every tool (new_game, get_state fog, list_candidates, act via
// candidate / step / raw / raw_text, commit_turn, get_events,
// report_finding, end_session), the MCP JSON-RPC framing, the budget, the
// per-game artifacts (scenario YAML loads and replays in-process, ReproLog
// replays with no hash mismatch) and automatic crash routing (the server is
// killed mid-game -> a crash-class finding with its repro files).

#include <signal.h>
#include <unistd.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

#include "BetaPlay.h"
#include "scenario/Scenario.h"

namespace fs = std::filesystem;
using tactics::beta::BetaConfig;
using tactics::beta::BetaMcp;
using tactics::beta::BetaSession;
using tactics::beta::Json;

namespace {

int g_failures = 0;
#define CHECK(expr)                                                       \
  do {                                                                    \
    if (!(expr)) {                                                        \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures;                                                       \
    }                                                                     \
  } while (0)

Json Args(const std::string& text) {
  Json j;
  if (!Json::Parse(text, &j)) std::fprintf(stderr, "bad test json: %s\n", text.c_str());
  return j;
}

std::string Read(const fs::path& p) {
  std::ifstream in(p, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

bool HasFindingOfClass(const Json& summary, const std::string& cls, const std::string& kind = "") {
  for (const Json& f : summary["findings"].AsArray()) {
    if (f["class"].AsString() == cls && (kind.empty() || f["kind"].AsString() == kind)) return true;
  }
  return false;
}

void TestPlayAndArtifacts(const std::string& server, const fs::path& out) {
  BetaConfig config;
  config.serverBinary = server;
  config.outDir = out.string();
  config.runId = "test";
  Json summary;
  {
    BetaSession s(config);
    Json g = s.Call("new_game", Args(R"({"seed": 7, "map": "urban"})"));
    CHECK(g["ok"].AsBool());
    CHECK(g["units"]["blue"].AsArray().size() == 3);

    // Fog: at the spawn corners blue sees no red figure, and nothing hidden leaks.
    Json st = s.Call("get_state", Args(R"({"team": "blue"})"));
    CHECK(st["ok"].AsBool());
    CHECK(st["round"].AsNumber() == 1);
    CHECK(st["own"].AsArray().size() == 3);
    CHECK(st["enemies"].AsArray().empty());
    CHECK(st["hidden_enemies"].AsArray().size() == 3);
    CHECK(st["unplanned"]["red"].AsArray().size() == 3);
    CHECK(!s.Call("get_state", Args(R"({"team": "green"})"))["ok"].AsBool());

    Json cands = s.Call("list_candidates", Args(R"({"team": "blue"})"));
    CHECK(cands["ok"].AsBool());
    CHECK(!cands["candidates"].AsArray().empty());
    std::string moveId;
    for (const Json& c : cands["candidates"].AsArray()) {
      // The first move: a short step, clear of the squad mates' spots.
      if (moveId.empty() && c["kind"].AsString() == "move" && c["fig"].AsNumber() == 0) {
        moveId = c["id"].AsString();
      }
    }
    CHECK(!moveId.empty());
    Json a = s.Call("act", Args("{\"candidate\": \"" + moveId + "\"}"));
    CHECK(a["ok"].AsBool());
    // Candidates go stale after any act.
    CHECK(!s.Call("act", Args("{\"candidate\": \"" + moveId + "\"}"))["ok"].AsBool());

    // Free-form step: an unreachable move is refused by the client rules.
    Json bad = s.Call("act", Args(R"({"step": {"action": "move", "actor": 1, "destination": [500, 0, 500]}})"));
    CHECK(!bad["ok"].AsBool());
    CHECK(bad["rejected_by"].AsString() == "client");
    CHECK(s.Call("act", Args(R"({"step": {"action": "pass", "actor": 1}})"))["ok"].AsBool());
    CHECK(!s.Call("act", Args(R"({"step": {"action": "fly", "actor": 2}})"))["ok"].AsBool());

    // Raw probes: planning an enemy figure, and malformed JSON.
    Json raw = s.Call("act", Args(R"({"team": "blue", "raw": {"t": "pass", "unit": 4, "seq": 77}})"));
    CHECK(raw["ok"].AsBool());
    CHECK(!raw["accepted"].AsBool());
    CHECK(!raw["server_replies"].AsArray().empty());
    Json junk = s.Call("act", Args(R"({"team": "red", "raw_text": "{not json"})"));
    CHECK(junk["ok"].AsBool());
    CHECK(!junk["accepted"].AsBool());

    // Commit needs every figure planned, unless filled.
    CHECK(!s.Call("commit_turn", Args("{}"))["ok"].AsBool());
    Json c1 = s.Call("commit_turn", Args(R"({"fill": "jev"})"));
    CHECK(c1["ok"].AsBool());
    CHECK(c1["round"].AsNumber() == 2);
    CHECK(c1["new_findings"].AsNumber() == 0);  // Server, oracle and fog agree.
    Json c2 = s.Call("commit_turn", Args(R"({"fill": "pass"})"));
    CHECK(c2["ok"].AsBool());
    CHECK(c2["round"].AsNumber() == 3);

    Json ev = s.Call("get_events", Args(R"({"limit": 200})"));
    CHECK(ev["ok"].AsBool());
    bool sawSim = false, sawReject = false;
    for (const Json& e : ev["events"].AsArray()) {
      if (e["src"].AsString() == "sim") sawSim = true;
      if (e["t"].AsString() == "ack" || e["t"].AsString() == "error") sawReject = true;
    }
    CHECK(sawSim);
    CHECK(sawReject);
    CHECK(s.Call("get_events", Args("{}"))["events"].AsArray().empty());

    Json f = s.Call("report_finding",
                    Args(R"({"kind": "rule", "title": "Test rule finding title", "details": "d"})"));
    CHECK(f["ok"].AsBool());
    CHECK(f["class"].AsString() == "triage");
    Json dup = s.Call("report_finding",
                      Args(R"({"kind": "rule", "title": "Test rule finding title", "details": "again"})"));
    CHECK(dup["duplicate"].AsBool());
    CHECK(!s.Call("report_finding", Args(R"({"kind": "crash", "title": "agents cannot file crashes"})"))["ok"].AsBool());

    summary = s.Call("end_session", Args("{}"));
    CHECK(!s.Call("get_state", Args(R"({"team": "blue"})"))["ok"].AsBool());
  }
  CHECK(summary["games"].AsArray().size() == 1);
  CHECK(summary["rounds"].AsNumber() == 2);
  CHECK(summary["tool_tokens_est"].AsNumber() > 0);
  CHECK(HasFindingOfClass(summary, "triage", "rule"));
  CHECK(fs::exists(out / "summary.json"));
  CHECK(fs::exists(out / "findings" / "f1" / "finding.json"));
  CHECK(fs::exists(out / "findings" / "f1" / "scenario.yaml"));

  // The game's YAML is a valid scenario that plays to the end in-process.
  const fs::path yaml = out / "games" / "g1" / "scenario.yaml";
  CHECK(fs::exists(yaml));
  try {
    const tactics::scenario::Scenario scn = tactics::scenario::LoadScenarioFromFile(yaml.string());
    CHECK(scn.steps.size() >= 10);
    const auto result = tactics::scenario::RunScenario(scn);
    for (const auto& failure : result.failures) std::fprintf(stderr, "  scenario: %s\n", failure.c_str());
    CHECK(result.Passed());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "scenario load failed: %s\n", e.what());
    CHECK(false);
  }
  // The ReproLog reproduces exactly.
  int mismatches = -1, inputs = 0;
  std::string error;
  CHECK(tactics::beta::ReplayBetaLog(Read(out / "games" / "g1" / "repro.jsonl"), &mismatches, &inputs, &error));
  CHECK(mismatches == 0);
  CHECK(inputs > 10);
}

// One complete game: the arena puts the squads in view, so planner moves and
// shots end it within the per-game cap.
void TestGameToTheEnd(const std::string& server, const fs::path& out) {
  BetaConfig config;
  config.serverBinary = server;
  config.outDir = out.string();
  BetaSession s(config);
  CHECK(s.Call("new_game", Args(R"({"seed": 5, "map": "arena"})"))["ok"].AsBool());
  CHECK(!s.Call("get_state", Args(R"({"team": "blue"})"))["enemies"].AsArray().empty());
  bool over = false;
  for (int i = 0; i < 20 && !over; ++i) {
    const Json r = s.Call("commit_turn", Args(R"({"fill": "jev"})"));
    CHECK(r["ok"].AsBool());
    CHECK(r["new_findings"].AsNumber() == 0);
    over = r["over"].AsBool();
  }
  CHECK(over);
  CHECK(!s.Call("commit_turn", Args(R"({"fill": "pass"})"))["ok"].AsBool());
  const Json summary = s.Call("end_session", Args("{}"));
  CHECK(summary["games"].AsArray()[0]["over"].AsBool());
  CHECK(summary["findings"].AsArray().empty());
  try {
    const auto scn = tactics::scenario::LoadScenarioFromFile((out / "games" / "g1" / "scenario.yaml").string());
    CHECK(tactics::scenario::RunScenario(scn).Passed());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "arena scenario load failed: %s\n", e.what());
    CHECK(false);
  }
}

void TestMcpAndBudget(const std::string& server, const fs::path& out) {
  BetaConfig config;
  config.serverBinary = server;
  config.outDir = out.string();
  config.maxCalls = 3;
  BetaSession s(config);
  BetaMcp mcp(&s);
  Json init;
  CHECK(Json::Parse(mcp.Handle(R"({"jsonrpc":"2.0","id":1,"method":"initialize","params":{"protocolVersion":"2025-06-18"}})"), &init));
  CHECK(init["result"]["serverInfo"]["name"].AsString() == "tbgwaf-beta-play");
  CHECK(mcp.Handle(R"({"jsonrpc":"2.0","method":"notifications/initialized"})").empty());
  Json list;
  CHECK(Json::Parse(mcp.Handle(R"({"jsonrpc":"2.0","id":2,"method":"tools/list"})"), &list));
  std::string names;
  for (const Json& t : list["result"]["tools"].AsArray()) names += t["name"].AsString() + ",";
  CHECK(names == "new_game,get_state,list_candidates,act,commit_turn,get_events,report_finding,end_session,");
  Json call;
  CHECK(Json::Parse(mcp.Handle(R"({"jsonrpc":"2.0","id":3,"method":"tools/call","params":{"name":"get_state","arguments":{"team":"blue"}}})"), &call));
  CHECK(call["result"]["isError"].AsBool());  // No game yet.
  CHECK(call["result"]["content"].AsArray().size() == 1);
  Json unknown;
  CHECK(Json::Parse(mcp.Handle(R"({"jsonrpc":"2.0","id":4,"method":"bogus"})"), &unknown));
  CHECK(unknown["error"]["code"].AsNumber() == -32601);
  // Budget: calls 2 and 3 pass the gate, the 4th is refused; end_session still works.
  s.Call("get_events", Args("{}"));
  s.Call("get_events", Args("{}"));
  const Json refused = s.Call("new_game", Args(R"({"seed": 1})"));
  CHECK(!refused["ok"].AsBool());
  CHECK(refused["error"].AsString().find("budget") != std::string::npos);
  CHECK(s.Call("end_session", Args("{}"))["ok"].AsBool());
}

void TestCrashRouting(const std::string& server, const fs::path& out) {
  BetaConfig config;
  config.serverBinary = server;
  config.outDir = out.string();
  Json summary;
  {
    BetaSession s(config);
    CHECK(s.Call("new_game", Args(R"({"seed": 3})"))["ok"].AsBool());
    CHECK(s.Call("act", Args(R"({"step": {"action": "pass", "actor": 0}})"))["ok"].AsBool());
    // Kill the server the way a crash would (SIGSEGV, no handler output).
    CHECK(s.ServerPid() > 0);
    kill(s.ServerPid(), SIGSEGV);
    usleep(300000);
    const Json r = s.Call("commit_turn", Args(R"({"fill": "pass"})"));
    CHECK(!r["ok"].AsBool());
    CHECK(!s.Call("act", Args(R"({"step": {"action": "pass", "actor": 1}})"))["ok"].AsBool());
    // A new game restarts the server.
    CHECK(s.Call("new_game", Args(R"({"seed": 3})"))["ok"].AsBool());
    summary = s.Call("end_session", Args("{}"));
  }
  CHECK(HasFindingOfClass(summary, "crash"));
  bool hasRepro = false;
  for (const Json& f : summary["findings"].AsArray()) {
    if (f["class"].AsString() == "crash") {
      hasRepro = fs::exists(out / "findings" / f["id"].AsString() / "scenario.yaml") &&
                 fs::exists(out / "findings" / f["id"].AsString() / "repro.jsonl");
      CHECK(f["signature"].AsString().rfind(f["kind"].AsString() + "-", 0) == 0);
    }
  }
  CHECK(hasRepro);
  CHECK(summary["games"].AsArray().size() == 2);
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <tbgwaf_server_testctl> [out dir]\n", argv[0]);
    return 2;
  }
  const std::string server = fs::absolute(argv[1]).string();
  const fs::path out = argc > 2 ? fs::path(argv[2]) : fs::temp_directory_path() / "beta_play_tests";
  std::error_code ec;
  fs::remove_all(out, ec);
  TestPlayAndArtifacts(server, out / "play");
  TestGameToTheEnd(server, out / "arena");
  TestMcpAndBudget(server, out / "mcp");
  TestCrashRouting(server, out / "crash");
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("beta_play_tests: all checks passed\n");
  return 0;
}
