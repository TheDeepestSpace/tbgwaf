// Networked scenario test: replays every YAML gameplay scenario through a
// real tbgwaf server process instead of an in-process GameLogic.
//
//   tactics_net_scenario_tests <tbgwaf_server_testctl> [scenario dir]
//
// Topology (see README "Testing"):
//   * the runner spawns the test-control server build on ephemeral ports;
//   * per scenario it loads the scene into a fresh room over the control tap;
//   * it connects one headless client per team on the normal game port -- a
//     GameLogic mirror + net::RemoteClient over a native WebSocket, no GL --
//     and plays the script through each actor's own mirror (the same
//     ClickUnit/ChooseMove/... calls as the in-process runner), letting
//     RemoteClient ship the resulting plans to the server;
//   * assertions are checked against the server's unfiltered state (control
//     `dump_state`), and each client's fog-filtered mirror is cross-checked
//     against it.
// Scripts, YAML and assertion semantics are shared with the in-process
// runner; what this adds is the server, room, serialization and fog path.

#include <sstream>

#include "game/ActionChain.h"
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include <poll.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "net/Json.h"
#include "net/Protocol.h"
#include "net/RemoteClient.h"
#include "NetRig.h"
#include "scenario/PassResults.h"
#include "scenario/Scenario.h"

namespace fs = std::filesystem;
using namespace tactics;
using net::Json;
using scenario::Scenario;
using scenario::ScenarioAction;
using scenario::ScenarioAssertion;
using scenario::ScenarioResult;
using testing::WsClient;

namespace {

using testing::NowMs;
using testing::kWaitMs;
using testing::ServerProcess;
using testing::Player;
using testing::Rig;

// ---- Assertions ----

bool Hidden(const glm::vec3& p) { return p.x >= net::kHiddenCoord * 0.5f; }

// Rebuilds a GameLogic carrying the server's unfiltered state so the shared
// scenario assertion code (positions, facing, visibility, winner, round) can
// run against ground truth unchanged.
GameLogic OracleFromDump(const Scenario& scenario, const Json& dump) {
  GameLogic oracle(scenario.scene);
  GameSnapshot snap = oracle.ExportState();
  // Replay the server's world log so the oracle's geometry (blast holes,
  // removed obstacles) matches before visibility is recomputed.
  for (const Json& e : dump["world"].AsArray()) {
    WorldChange change;
    if (net::DecodeWorldChange(e, &change)) snap.world.push_back(change);
  }
  for (auto& u : snap.units) {
    for (const Json& e : dump["units"].AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) != u.id) continue;
      net::DecodeVec3(e["pos"], &u.position);
      u.facingYaw = static_cast<float>(e["yaw"].AsNumber());
      u.alive = e["alive"].AsBool(true);
      u.grenades = static_cast<int>(e["grenades"].AsNumber(u.grenades));
      u.coverKind = static_cast<uint8_t>(e["cover_kind"].AsNumber(0));
      u.coverTileKind = static_cast<uint8_t>(e["cover_tile_kind"].AsNumber(0));
      u.coverYaw = static_cast<float>(e["cover_yaw"].AsNumber(0));
      u.coverBlend = static_cast<float>(e["cover_blend"].AsNumber(0));
      u.knockdownElapsed = u.alive ? -1.0f : constants::kKnockdownDuration;
      // A stand-in tracer for a figure the server says fired, so `fired`
      // assertions (issue #492) see it.
      if (e["fired"].AsBool(false)) {
        Tracer t;
        t.from = t.to = u.position;
        t.shooterId = u.id;
        snap.tracers.push_back(t);
      }
      // Multi-action turns (issue #399): chain, carry and the peek lean.
      std::vector<PlannedAction> chain;
      if (e["chain"].IsString()) {
        std::istringstream text(e["chain"].AsString());
        tactics::ReadActionList(text, &chain);
      }
      if (!chain.empty()) {
        const PlannedAction& plan = chain.back();
        u.planType = plan.type;
        u.planShootTargetId = plan.shootTargetId;
        u.planHasAimPoint = plan.hasAimPoint;
        u.planAimPoint = plan.aimPoint;
        u.planShots = plan.shots;
        u.planPeekSide = plan.peekSide;
        u.planThrowFuse = plan.throwFuse;
        u.planPath = plan.movePath;
        u.planRides = plan.moveRides;
        u.planEndFacingYaw = plan.endFacingYaw;
        u.planEndFacingPitch = plan.endFacingPitch;
        chain.pop_back();
      }
      u.planPrefix = std::move(chain);
      if (e["carry"].IsString()) {
        std::istringstream text(e["carry"].AsString());
        tactics::ReadActionList(text, &u.carry);
      }
      if (e["peek"].IsArray() && e["peek"].AsArray().size() == 3) {
        u.peekElapsed = static_cast<float>(e["peek"].AsArray()[0].AsNumber(-1));
        u.peekYaw = static_cast<float>(e["peek"].AsArray()[1].AsNumber(0));
        u.peekLean = static_cast<float>(e["peek"].AsArray()[2].AsNumber(0));
      }
    }
  }
  for (const Json& g : dump["grenades"].AsArray()) {
    const auto& row = g.AsArray();
    if (row.size() != 4) continue;
    GameSnapshot::Grenade grenade;
    grenade.thrower = static_cast<int>(row[0].AsNumber());
    grenade.position = glm::vec3(row[1].AsNumber(), row[2].AsNumber(), row[3].AsNumber());
    if (const Unit* thrower = oracle.FindUnit(grenade.thrower)) grenade.team = thrower->team;
    snap.grenades.push_back(grenade);
  }
  snap.roundNumber = static_cast<int>(dump["round"].AsNumber(1));
  snap.mode = dump["over"].AsBool() ? InputMode::GameOver : InputMode::AwaitingSelection;
  const auto winner = net::ParseTeamName(dump["winner"].AsString());
  snap.winner = winner ? static_cast<int>(*winner) : -1;
  if (dump["flag"].IsObject()) {
    const Json& f = dump["flag"];
    snap.flag.carrierId = static_cast<int>(f["carrier"].AsNumber(-1));
    snap.flag.dropElapsed = f["dropped"].AsBool() ? 0.0f : -1.0f;
    net::DecodeVec3(f["pos"], &snap.flag.position);
  }
  oracle.ImportState(snap);
  return oracle;
}

bool DumpSees(const Json& dump, Team viewer, int unitId) {
  for (const Json& id : dump[std::string("visible_") + net::TeamName(viewer)].AsArray()) {
    if (static_cast<int>(id.AsNumber(-1)) == unitId) return true;
  }
  return false;
}

struct AssertionStats {
  int skippedMemory = 0;
};

void CheckNetAssertion(const Scenario& scenario, Rig& rig, const Json& dump,
                       const ScenarioAssertion& a, int step, AssertionStats* stats) {
  ScenarioResult result;
  GameLogic oracle = OracleFromDump(scenario, dump);
  // Cover poses are presentation state set by the per-frame update; the
  // oracle rebuilt from a dump needs one tick to classify its idle units.
  if (a.coverPose) oracle.Update(0.0f);

  // 1. Ground truth, via the shared assertion code (sighting memory is a
  //    client-side presentation concern, handled below).
  ScenarioAssertion truth = a;
  truth.rememberedByTeam.reset();
  truth.remembered.reset();
  truth.ghostAlpha.reset();
  truth.planLegs.reset();  // Plans are not part of the oracle; checked below.
  truth.planThroughGap.reset();
  truth.nearMissed.reset();  // Server-side round state; checked below.
  truth.spooked.reset();
  truth.firedWhileDiving.reset();
  scenario::CheckAssertion(oracle, truth, step, &result);

  // 1a. Reactions trigger / spooked indicator, from the server's dump.
  if (a.unit && (a.nearMissed || a.spooked || a.firedWhileDiving)) {
    for (const Json& e : dump["units"].AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) != *a.unit) continue;
      if (a.nearMissed && e["near_missed"].AsBool(false) != *a.nearMissed) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): unit " +
                                  std::to_string(*a.unit) + " expected near_missed=" +
                                  (*a.nearMissed ? "true" : "false") + " on the server");
      }
      if (a.firedWhileDiving &&
          e["fired_while_diving"].AsBool(false) != *a.firedWhileDiving) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): unit " +
                                  std::to_string(*a.unit) + " expected fired_while_diving=" +
                                  (*a.firedWhileDiving ? "true" : "false") + " on the server");
      }
      const int spooked = static_cast<int>(e["spooked"].AsNumber(0));
      if (a.spooked && spooked != *a.spooked) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): unit " +
                                  std::to_string(*a.unit) + " expected spooked bits " +
                                  std::to_string(*a.spooked) + " but the server has " +
                                  std::to_string(spooked));
      }
    }
  }

  // 1b. Remaining move plan (issue #470): the server's own plan, and the
  //     owning client's mirror of it (legs anchored where the figure stands).
  if (a.unit && a.planLegs) {
    std::vector<glm::vec3> serverLegs;
    Team owner = Team::Blue;
    for (const Json& e : dump["units"].AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) != *a.unit) continue;
      if (const auto team = net::ParseTeamName(e["team"].AsString())) owner = *team;
      net::Action plan;
      std::string error;
      if (net::ParseAction(e["plan"], &plan, &error) && plan.kind == net::ActionKind::Move) {
        serverLegs = plan.waypoints;
      }
    }
    bool same = serverLegs.size() == a.planLegs->size();
    for (size_t i = 0; same && i < serverLegs.size(); ++i) {
      same = glm::distance(serverLegs[i], (*a.planLegs)[i]) <= a.tolerance;
    }
    if (!same) {
      std::string ends;
      for (const glm::vec3& p : serverLegs) {
        ends += (ends.empty() ? "(" : ", (") + std::to_string(p.x) + ", " + std::to_string(p.y) +
                ", " + std::to_string(p.z) + ")";
      }
      result.failures.push_back("step " + std::to_string(step) + " (assert): server's plan for unit " +
                                std::to_string(*a.unit) + " has " + std::to_string(serverLegs.size()) +
                                " leg(s) ending at [" + ends + "], not the expected plan_legs");
    }
    ScenarioAssertion mirror;
    mirror.unit = a.unit;
    mirror.planLegs = a.planLegs;
    mirror.tolerance = a.tolerance;
    ScenarioResult mirrorResult;
    scenario::CheckAssertion(rig.For(owner).game, mirror, step, &mirrorResult);
    for (auto& f : mirrorResult.failures) {
      result.failures.push_back(std::string(net::TeamName(owner)) + " client " + f);
    }
  }
  // 1c. The planned route's crossing of a wall gap (issue #530), on the
  //     owning client's mirror of the plan.
  if (a.unit && a.planThroughGap) {
    Team owner = Team::Blue;
    for (const Json& e : dump["units"].AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) != *a.unit) continue;
      if (const auto team = net::ParseTeamName(e["team"].AsString())) owner = *team;
    }
    ScenarioAssertion mirror;
    mirror.unit = a.unit;
    mirror.planThroughGap = a.planThroughGap;
    ScenarioResult mirrorResult;
    scenario::CheckAssertion(rig.For(owner).game, mirror, step, &mirrorResult);
    for (auto& f : mirrorResult.failures) {
      result.failures.push_back(std::string(net::TeamName(owner)) + " client " + f);
    }
  }

  if (a.unit) {
    // 2. The server's fog computation must match the oracle's recomputation.
    for (Team viewer : {Team::Blue, Team::Red}) {
      const bool expected = oracle.ComputeVisibility(viewer).UnitVisible(*a.unit);
      if (DumpSees(dump, viewer, *a.unit) != expected) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): server's visibility of unit " +
                                  std::to_string(*a.unit) + " to " + net::TeamName(viewer) +
                                  " disagrees with the recomputed value");
      }
    }
    // 3. Each client's fog-filtered mirror must show exactly what its team
    //    may see: the real state if visible (or own), otherwise nothing.
    const Unit* truthUnit = oracle.FindUnit(*a.unit);
    for (Team viewer : {Team::Blue, Team::Red}) {
      const Unit* seen = rig.For(viewer).game.FindUnit(*a.unit);
      if (!truthUnit || !seen) continue;
      const bool visible = truthUnit->team == viewer || DumpSees(dump, viewer, *a.unit);
      const std::string who = std::string(net::TeamName(viewer)) + " client";
      // Issue #399: a figure's own client must price its turn against the
      // same carried-over remainder the server holds.
      if (truthUnit->team == viewer &&
          std::fabs(tactics::CarrySeconds(*seen) - tactics::CarrySeconds(*truthUnit)) > 1e-3f) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): " + who +
                                  " mirror of unit " + std::to_string(*a.unit) +
                                  " carries a different remainder than the server");
      }
      if (visible) {
        if (seen->alive != truthUnit->alive ||
            glm::distance(seen->position, truthUnit->position) > std::max(a.tolerance, 0.05f)) {
          result.failures.push_back("step " + std::to_string(step) + " (assert): " + who +
                                    " mirror of unit " + std::to_string(*a.unit) +
                                    " disagrees with the server's state");
        }
      } else if (!Hidden(seen->position)) {
        result.failures.push_back("step " + std::to_string(step) + " (assert): " + who +
                                  " can see unit " + std::to_string(*a.unit) +
                                  " although the server's fog hides it from that team");
      }
    }
  }

  // 4. Sighting memory lives on the owning client's mirror. Like the
  //    in-process runner's follower pane, only a fully opaque (fresh) sample
  //    is comparable across a snapshot-fed mirror.
  if (a.rememberedByTeam) {
    if (a.ghostAlpha && *a.ghostAlpha != 1.0f) {
      ++stats->skippedMemory;
    } else {
      ScenarioAssertion memory;
      memory.unit = a.unit;
      memory.rememberedByTeam = a.rememberedByTeam;
      memory.remembered = a.remembered;
      memory.ghostAlpha = a.ghostAlpha;
      ScenarioResult mirrorResult;
      scenario::CheckAssertion(rig.For(*a.rememberedByTeam).game, memory, step, &mirrorResult);
      for (auto& f : mirrorResult.failures) result.failures.push_back("client " + f);
    }
  }
  for (auto& f : result.failures) rig.failures.push_back(std::move(f));
}

// ---- Scenario driver ----

std::vector<std::string> RunNetScenario(const Scenario& scenario, int index, ServerProcess& server,
                                        WsClient& control, AssertionStats* stats) {
  const std::string room = "scn" + std::to_string(index);
  Rig rig(server.gamePort, &control, &server);

  {
    std::string error;
    if (!testing::LoadRoom(control, scenario, room, &error)) return {error};
  }
  if (!rig.Join(scenario, room)) return rig.failures;
  // Scenarios default to passive reactions (the live default returns fire); set
  // them the way a player would, through each client's own mirror.
  for (Team team : {Team::Blue, Team::Red}) {
    Player& p = rig.For(team);
    scenario::ApplyScenarioReactions(scenario, &p.game, team);
    p.game.SetFigureOverlapCheckEnabled(scenario.rejectFigureOverlap);
    if (!rig.Sync(p)) return rig.failures;
  }

  for (int i = 0; i < static_cast<int>(scenario.steps.size()) && rig.failures.empty(); ++i) {
    const scenario::ScenarioStep& step = scenario.steps[i];
    if (step.action) {
      const ScenarioAction& action = *step.action;
      if (action.kind == ScenarioAction::Kind::Commit) {
        // Lenient (fuzzer repro): a commit the HUD would grey out is skipped.
        if (scenario.lenient &&
            (!rig.Blue().game.CanCommitRound() || !rig.Red().game.CanCommitRound())) {
          continue;
        }
        rig.Commit();
      } else if (action.kind == ScenarioAction::Kind::NewGame) {
        rig.NewMatch();
      } else if (action.kind == ScenarioAction::Kind::Wait) {
        // Pure client-side time: ghosts fade on each mirror's own clock.
        for (Team team : {Team::Blue, Team::Red}) {
          for (float t = 0.0f; t < action.playSeconds - 1e-4f; t += 0.05f) {
            rig.For(team).game.UpdateSightingMemory(0.05f);
          }
        }
      } else if (action.kind == ScenarioAction::Kind::Camera) {
        // A view change only (PR #436 review): nothing reaches the server.
      } else if (action.kind == ScenarioAction::Kind::Bomb) {
        // Debug bomb (issue #350): place/arm/detonate over the control tap
        // (the server is the authority); the mirrors pick the resulting
        // world delta up from the broadcast {"t":"world"} / round message.
        std::string error;
        if (!testing::ControlBomb(control, room, action, &error)) {
          rig.Fail("step " + std::to_string(i) + ": " + error);
          break;
        }
        for (Team team : {Team::Blue, Team::Red}) {
          if (!rig.Sync(rig.For(team))) break;
        }
      } else {
        const Unit* actor = nullptr;
        for (const Unit& u : scenario.scene.units) if (u.id == action.actor) actor = &u;
        if (!actor && scenario.lenient) continue;  // A click on nothing.
        if (!actor) {
          rig.Fail("step " + std::to_string(i) + ": unknown actor " + std::to_string(action.actor));
          break;
        }
        Player& p = rig.For(actor->team);
        ScenarioResult local;
        const bool ok = scenario::ExecuteAction(p.game, scenario.scene, action, i, &local);
        if (!ok && scenario.lenient) {
          scenario::RecoverToSelection(p.game);  // A refused click, not a failure.
          rig.Sync(p);
          continue;
        }
        for (auto& f : local.failures) rig.failures.push_back(f);
        if (ok) rig.Sync(p);
      }
    } else {
      Json dump;
      if (!rig.DumpState(room, &dump)) break;
      CheckNetAssertion(scenario, rig, dump, *step.assertion, i, stats);
    }
  }
  return rig.failures;
}

// Regression test for issue #449: the visual runner renders for minutes
// without pumping its sockets (software GL), and the server drops a
// connection that stays silent for idleTimeoutMs, so the next barrier timed
// out. Against a server with a short idle timeout, a "render stall" well past
// it must survive when the rig is kept alive -- and (control) must drop the
// clients when it is not, so the test cannot pass vacuously.
std::vector<std::string> KeepAliveRegression(const std::string& binary, const Scenario& scenario) {
  constexpr int kIdleMs = 600;
  constexpr int kStallMs = 3 * kIdleMs;
  ServerProcess server;
  std::string error;
  if (!server.Start(binary, &error, {"--idle-timeout-ms", std::to_string(kIdleMs)})) return {error};
  std::vector<std::string> failures;
  auto stall = [&](Rig& rig, bool keepAlive) {
    for (int64_t until = NowMs() + kStallMs; NowMs() < until;) {
      usleep(20000);
      if (keepAlive) rig.KeepAlive();
    }
  };
  {
    WsClient control;
    Rig rig(server.gamePort, &control, &server);
    if (!control.Connect(server.controlPort, &error) || !testing::LoadRoom(control, scenario, "ka0", &error)) {
      failures.push_back("setup: " + error);
    } else if (!rig.Join(scenario, "ka0")) {
      failures.insert(failures.end(), rig.failures.begin(), rig.failures.end());
    } else {
      stall(rig, true);
      if (!rig.Sync(rig.Blue()) || !rig.Sync(rig.Red())) {
        failures.push_back("kept-alive rig was dropped during a " + std::to_string(kStallMs) +
                           " ms stall:");
        failures.insert(failures.end(), rig.failures.begin(), rig.failures.end());
      }
    }
    if (failures.empty()) {
      // Control: the same stall without KeepAlive must cost the connection.
      if (!testing::LoadRoom(control, scenario, "ka1", &error)) {
        failures.push_back("setup: " + error);
      } else {
        Rig idle(server.gamePort, &control, &server);
        if (!idle.Join(scenario, "ka1")) {
          failures.insert(failures.end(), idle.failures.begin(), idle.failures.end());
        } else {
          stall(idle, false);
          if (idle.Sync(idle.Blue())) {
            failures.push_back("control: a rig silent for " + std::to_string(kStallMs) +
                               " ms was not dropped (is --idle-timeout-ms honored?)");
          } else if (std::getenv("NETDBG")) {
            std::fprintf(stderr, "keepalive control (expected) failure:\n  %s\n", idle.failures.front().c_str());
          }
          if (!idle.failures.empty() && idle.failures.front().find("idle-timeout") == std::string::npos) {
            failures.push_back("control: barrier failure does not name the cause: " +
                               idle.failures.front());
          }
        }
      }
    }
  }
  server.Stop();
  return failures;
}

}  // namespace

int main(int argc, char** argv) {
  // --results-json PATH: per-scenario results for the review page's "Network" pill.
  const std::string resultsJson = scenario::TakeResultsJsonArg(&argc, argv);
  scenario::PassResults passResults("network");
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s <tbgwaf_server_testctl> [scenario dir]\n", argv[0]);
    return 2;
  }
  const fs::path dir = argc > 2 ? fs::path(argv[2]) : fs::path("tests/scenarios");
  std::vector<fs::path> files;
  if (fs::is_directory(dir)) {
    for (const auto& entry : fs::directory_iterator(dir)) {
      const auto ext = entry.path().extension();
      if (entry.is_regular_file() && (ext == ".yaml" || ext == ".yml")) files.push_back(entry.path());
    }
  }
  std::sort(files.begin(), files.end());
  if (files.empty()) {
    std::fprintf(stderr, "no scenario YAML files found under %s\n", dir.string().c_str());
    return 1;
  }

  signal(SIGPIPE, SIG_IGN);
  ServerProcess server;
  std::string error;
  if (!server.Start(argv[1], &error)) {
    std::fprintf(stderr, "FAIL: %s\n", error.c_str());
    return 1;
  }
  WsClient control;
  if (!control.Connect(server.controlPort, &error)) {
    std::fprintf(stderr, "FAIL: control tap: %s\n", error.c_str());
    server.Stop();
    return 1;
  }

  int failed = 0, index = 0;
  AssertionStats stats;
  std::optional<Scenario> keepAliveScenario;  // First passing one, for the regression test.
  for (const auto& file : files) {
    Scenario scenario;
    try {
      scenario = scenario::LoadScenarioFromFile(file.string());
    } catch (const std::exception& e) {
      std::fprintf(stderr, "FAIL %s: %s\n", file.string().c_str(), e.what());
      passResults.Add(file, "fail", {e.what()});
      ++failed;
      continue;
    }
    // The turn timeline/replay (issue #143) is purely client-side view state,
    // with nothing to round-trip through the server; it is covered by the
    // in-process and visual runners.
    const bool usesTimeline = std::any_of(
        scenario.steps.begin(), scenario.steps.end(), [](const scenario::ScenarioStep& st) {
          if (st.assertion) return st.assertion->timelineTicks.has_value();
          using K = ScenarioAction::Kind;
          return st.action->kind == K::TimelineSeek || st.action->kind == K::TimelinePlay ||
                 st.action->kind == K::TimelinePause;
        });
    if (usesTimeline) {
      std::printf("SKIP %s (client-side timeline)\n", scenario.name.c_str());
      passResults.Add(file, "skip", {"uses the client-side turn timeline (nothing to round-trip)"});
      continue;
    }
    const auto failures = RunNetScenario(scenario, index++, server, control, &stats);
    if (failures.empty()) {
      std::printf("PASS %s (%s)\n", scenario.name.c_str(), file.string().c_str());
      passResults.Add(file, "pass");
      if (!keepAliveScenario) keepAliveScenario = scenario;
    } else {
      passResults.Add(file, "fail", failures);
      std::fprintf(stderr, "FAIL %s (%s):\n", scenario.name.c_str(), file.string().c_str());
      for (const auto& f : failures) std::fprintf(stderr, "  %s\n", f.c_str());
      ++failed;
    }
  }
  if (stats.skippedMemory > 0) {
    std::printf("note: %d sighting-memory assertion(s) with memory_age > 0 are only checked in-process\n",
                stats.skippedMemory);
  }

  control.Send(R"({"t":"shutdown"})");
  std::vector<std::string> sink;
  control.Poll(200, &sink);
  server.Stop();

  bool regressionFailed = false;
  if (keepAliveScenario) {
    const auto failures = KeepAliveRegression(argv[1], *keepAliveScenario);
    if (failures.empty()) {
      std::printf("PASS keepalive regression (issue #449)\n");
    } else {
      std::fprintf(stderr, "FAIL keepalive regression (issue #449):\n");
      for (const auto& f : failures) std::fprintf(stderr, "  %s\n", f.c_str());
      regressionFailed = true;
    }
  }
  if (!passResults.Write(resultsJson)) {
    std::fprintf(stderr, "could not write %s\n", resultsJson.c_str());
    return 1;
  }
  std::printf("%d/%zu networked scenarios passed\n", static_cast<int>(files.size()) - failed, files.size());
  return failed == 0 && !regressionFailed ? 0 : 1;
}
