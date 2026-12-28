// Beta tester, level 0 (issue #458): a no-LLM game fuzzer.
//
//   tactics_beta_fuzzer --out DIR [--server tbgwaf_server_testctl] [--seed N]
//                       [--budget-seconds S] [--max-cases N] [--rounds N]
//                       [--case-timeout S] [--net-every N] [--max-shrink-evals N]
//   tactics_beta_fuzzer --out DIR [--server ...] --recheck repro.yaml ...
//
// Each case picks a map (a seeded generated city/hills -- the same
// generator TBGWAF_MAP_SEED drives in the app -- or a small random arena
// with blocks and a destructible building), then plays a few WEGO rounds of
// random-valid and adversarial planning through the scenario runner's
// player-equivalent actions: odd targets (self, team mates, dead or missing
// figures), out-of-range shot counts, moves past the round's 5 s budget or
// off the map edge, multi-leg moves carried over rounds, replans after
// grenade collapses, abandoned planning flows, commits with figures
// unplanned. Every generated step is written out as a `lenient: true`
// tests/scenarios YAML step *before* it runs, so even a crash leaves the
// exact script that caused it.
//
// Invariants (each case runs in a forked child under a watchdog):
//   * no crash, assert, uncaught exception or hang;
//   * after every committed round: every figure exists, has finite
//     coordinates inside the map, sane grenade supply, does not come back to
//     life, the round counter steps by one, and -- when the world changed --
//     `no_floating` (and `debris_inside_circle` on round maps) holds;
//   * replaying the case's ReproLog on a fresh GameLogic reproduces every
//     recorded StateHash;
//   * networked (every --net-every'th case, with --server): the same script
//     through tbgwaf_server_testctl and one headless client per team; after
//     every round the server's dump_state must match each client's mirror
//     (alive/position of what the team may see, nothing it may not, round).
//
// A failing case is shrunk (delta debugging over its steps, keeping the same
// finding signature) to a minimal repro YAML, recorded with its ReproLog and
// summarised in DIR/findings.json for scripts/beta_tester.py, which films it
// (tactics_visual_tests --video), publishes the /beta/ page and files issues.
// TBGWAF_BETA_INJECT=invariant|crash plants a deliberate failure (a committed
// round with a grenade throw planned) to test that pipeline end to end.

#include <execinfo.h>
#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <exception>
#include <filesystem>
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include "NetRig.h"
#include "beta/Fuzzer.h"
#include "game/GameLogic.h"
#include "game/ReproLog.h"
#include "net/Json.h"
#include "net/Protocol.h"
#include "scenario/Scenario.h"

namespace fs = std::filesystem;
using namespace tactics;
using net::Json;
using scenario::Scenario;
using scenario::ScenarioAction;
using K = scenario::ScenarioAction::Kind;

// Deliberate crash for TBGWAF_BETA_INJECT=crash. External linkage so it
// shows up by name in the (-rdynamic) backtrace and thus in the signature.
extern "C" __attribute__((noinline)) void BetaInjectedCrash() {
  std::fprintf(stderr, "beta tester: injected crash\n");
  std::fflush(stderr);
  // raise() rather than the noreturn abort(), so the return address -- and
  // the symbol backtrace() resolves -- stays inside this function.
  raise(SIGABRT);
  std::_Exit(134);
}

extern "C" void BetaCrashHandler(int sig) {
  char head[64];
  const int n = std::snprintf(head, sizeof head, "fatal signal %d\n", sig);
  if (n > 0) (void)!write(STDERR_FILENO, head, static_cast<size_t>(n));
  void* frames[64];
  const int count = backtrace(frames, 64);
  if (char** symbols = backtrace_symbols(frames, count)) {
    for (int i = 0; i < count; ++i) {
      (void)!write(STDERR_FILENO, "  #frame ", 9);
      (void)!write(STDERR_FILENO, symbols[i], std::strlen(symbols[i]));
      (void)!write(STDERR_FILENO, "\n", 1);
    }
  }
  signal(sig, SIG_DFL);
  raise(sig);
}

namespace {

using testing::NowMs;

// ---------------------------------------------------------------------------
// Cases

enum class RunMode { InProcess, Net };

struct CaseSpec {
  uint64_t seed = 0;
  std::string mapLabel;  // "urban seed 12", "arena 18m", ...
  std::string header;    // Top-level YAML (everything but `script:`).
};

std::string Num(float v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.9g", static_cast<double>(v));
  return buf;
}

std::string FullYaml(const std::string& header, const std::vector<std::string>& steps,
                     const std::string& tail = "") {
  std::string out = header + "script:\n";
  if (steps.empty() && tail.empty()) out = header + "script: []\n";
  for (const std::string& s : steps) out += "  " + s + "\n";
  out += tail;
  return out;
}

CaseSpec MakeCase(uint64_t seed) {
  std::mt19937_64 rng(seed);
  auto U = [&](float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng); };
  auto I = [&](int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng); };
  CaseSpec spec;
  spec.seed = seed;
  std::ostringstream y;
  y << "name: beta_" << seed << "\n"
    << "tags: [beta-tester]\n"
    << "lenient: true\n";
  const int kind = I(0, 9);
  if (kind < 4) {
    const int mapSeed = I(1, 100000);
    const bool terrain = I(0, 2) == 0;
    const bool elevated = I(0, 3) == 0;
    spec.mapLabel = "urban seed " + std::to_string(mapSeed);
    y << "map:\n  generate: {type: urban, seed: " << mapSeed << ", elevated: "
      << (elevated ? "true" : "false") << ", features: {terrain: " << (terrain ? "on" : "off")
      << "}}\n";
  } else if (kind < 5) {
    const int mapSeed = I(1, 100000);
    spec.mapLabel = "hilly seed " + std::to_string(mapSeed);
    y << "map:\n  generate: {type: hilly, seed: " << mapSeed << "}\n";
  } else {
    // A small arena: free strips along the west/east edges for the teams,
    // blocks (some with ramps) and maybe a generated building in between.
    const float h = static_cast<float>(I(10, 24));
    spec.mapLabel = "arena " + Num(2 * h) + "m";
    y << "map:\n  half_extent: " << Num(h) << "\n";
    const int blocks = I(0, 4);
    if (blocks > 0) {
      y << "  obstacles:\n";
      for (int i = 0; i < blocks; ++i) {
        const float cx = U(-(h - 6), h - 6), cz = U(-(h - 3), h - 3);
        y << "    - {center: [" << Num(cx) << ", " << Num(cz) << "], half_extent: ["
          << Num(U(0.5f, 3)) << ", " << Num(U(0.5f, 3)) << "], height: " << Num(U(0.6f, 6));
        static const char* kRamps[] = {"-x", "+x", "-z", "+z"};
        if (I(0, 3) == 0) y << ", ramp: \"" << kRamps[I(0, 3)] << "\"";
        y << "}\n";
      }
    }
    if (I(0, 1) == 0 && h >= 14) {
      y << "  buildings:\n    - {seed: " << I(1, 50) << ", center: [" << Num(U(-2, 2)) << ", "
        << Num(U(-3, 3)) << "], half_extent: [" << Num(U(3, 5)) << ", " << Num(U(3, 5)) << "]}\n";
    }
    y << "units:\n";
    int id = 0;
    for (int team = 0; team < 2; ++team) {
      const int n = I(1, 3);
      for (int i = 0; i < n; ++i) {
        const float x = (team == 0 ? -1.0f : 1.0f) * U(h - 3.5f, h - 1.0f);
        const float z = U(-(h - 1.5f), h - 1.5f);
        y << "  - {id: " << id++ << ", team: " << (team == 0 ? "blue" : "red") << ", position: ["
          << Num(x) << ", 0, " << Num(z) << "], facing_degrees: " << (team == 0 ? 0 : 180) << "}\n";
      }
    }
  }
  if (I(0, 3) == 0) y << "friendly_fire: false\n";
  if (I(0, 5) == 0) y << "figure_overlap: false\n";
  if (I(0, 3) == 0) {
    static const char* kReactions[] = {"do_nothing", "shoot", "stop", "continue", "shoot_stop",
                                       "shoot_continue"};
    y << "playbook:\n";
    for (const char* team : {"blue", "red"}) {
      y << "  " << team << ": {stationary_seen: " << kReactions[I(0, 5)]
        << ", moving_seen: " << kReactions[I(0, 5)] << "}\n";
    }
  }
  spec.header = y.str();
  return spec;
}

// ---------------------------------------------------------------------------
// Child-side execution

struct Failure {
  std::string invariant;
  std::string category;
  std::string detail;
  std::string firstMismatch;
  int step = -1;
};

struct ChildJob {
  RunMode mode = RunMode::InProcess;
  std::string header;
  std::vector<std::string> steps;  // Fixed script (empty + generate = fuzz it).
  bool generate = false;
  uint64_t genSeed = 0;
  int rounds = 4;
  std::string scratchDir;
  std::string serverBinary;
  std::string logOut;  // In-process: write the ReproLog here (after every step).
  std::string inject;
};

void WriteAll(int fd, const std::string& text) {
  size_t off = 0;
  while (off < text.size()) {
    const ssize_t n = write(fd, text.data() + off, text.size() - off);
    if (n <= 0) return;
    off += static_cast<size_t>(n);
  }
}

void WriteFile(const std::string& path, const std::string& text) {
  std::ofstream out(path, std::ios::binary | std::ios::trunc);
  out << text;
}

std::string ReadFile(const std::string& path) {
  std::ifstream in(path, std::ios::binary);
  std::stringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

// Online action generator (fuzz mode): looks at the live game to aim its
// random choices at things that exist, plus deliberate nonsense.
class Generator {
 public:
  Generator(uint64_t seed, const Scene& scene) : rng_(seed), scene_(scene) {
    for (const Unit& u : scene.units) ids_.push_back(u.id);
  }

  float U(float a, float b) { return std::uniform_real_distribution<float>(a, b)(rng_); }
  int I(int a, int b) { return std::uniform_int_distribution<int>(a, b)(rng_); }
  bool P(float p) { return U(0.0f, 1.0f) < p; }

  glm::vec3 Ground(float x, float z) const { return {x, scene_.ground.HeightAt(x, z), z}; }

  glm::vec3 Near(const glm::vec3& from, float minR, float maxR) {
    const float a = U(0.0f, 6.2831853f), r = U(minR, maxR);
    return Ground(from.x + r * std::cos(a), from.z + r * std::sin(a));
  }

  glm::vec3 Edge() {
    const float h = scene_.mapHalfExtent;
    if (scene_.mapRadius > 0.0f) {
      const float a = U(0.0f, 6.2831853f), r = scene_.mapRadius + U(-0.5f, 0.5f);
      return Ground(r * std::cos(a), r * std::sin(a));
    }
    const float t = U(-h, h), e = (P(0.5f) ? 1.0f : -1.0f) * (h + U(-0.3f, 0.3f));
    return P(0.5f) ? Ground(t, e) : Ground(e, t);
  }

  glm::vec3 Destination(const glm::vec3& from) {
    const int pick = I(0, 19);
    if (pick < 14) return Near(from, 0.3f, 14.0f);
    if (pick < 16) return Edge();
    if (pick < 17) return Near(from, 30.0f, 400.0f);  // Way past the 5 s budget / off map.
    if (pick < 18) return from;                       // Move onto itself.
    return {from.x + U(-3, 3), from.y + U(-5, 12), from.z + U(-3, 3)};  // Into the air / ground.
  }

  int OddTarget(int self) {
    const int pick = I(0, 9);
    if (pick < 6 && !ids_.empty()) return ids_[static_cast<size_t>(I(0, static_cast<int>(ids_.size()) - 1))];
    if (pick < 8) return self;
    return I(50, 100000);  // No such figure.
  }

  std::optional<int> Shots() {
    if (P(0.5f)) return std::nullopt;
    static const int kShots[] = {-5, 0, 1, 2, 3, 5, 8, 30, 31, 1000};
    return kShots[I(0, 9)];
  }

  ScenarioAction For(const GameLogic& game, const Unit& u) {
    ScenarioAction a;
    a.actor = u.id;
    const int pick = I(0, 99);
    if (pick < 38) {
      a.kind = K::Move;
      if (P(0.25f)) {
        glm::vec3 at = u.position;
        for (int i = I(1, 3); i > 0; --i) {
          at = Near(at, 1.0f, 12.0f);
          a.waypoints.push_back(at);
        }
        a.destination = Near(at, 1.0f, 12.0f);
      } else {
        a.destination = Destination(u.position);
      }
      if (P(0.3f)) a.finalFacingDegrees = U(-720.0f, 720.0f);
      if (P(0.1f)) a.finalPitchDegrees = U(-120.0f, 120.0f);
    } else if (pick < 53) {
      a.kind = K::Shoot;
      a.target = OddTarget(u.id);
      a.shots = Shots();
    } else if (pick < 63) {
      a.kind = K::Shoot;
      glm::vec3 at = Near(u.position, 0.0f, 30.0f);
      for (const Unit& other : game.GetScene().units) {
        if (other.team != u.team && P(0.4f)) at = other.position + glm::vec3(0, U(0.0f, 2.0f), 0);
      }
      if (P(0.05f)) at = {U(-1e5f, 1e5f), U(-100.0f, 1e4f), U(-1e5f, 1e5f)};
      a.shootAt = at;
      a.shots = Shots();
    } else if (pick < 73) {
      a.kind = K::Throw;
      a.shootAt = Near(u.position, 0.0f, 32.0f);
    } else if (pick < 78) {
      a.kind = K::Peek;
      a.peekSide = I(0, 2);
    } else if (pick < 80) {
      a.kind = K::BeginMove;
    } else if (pick < 83) {
      a.kind = K::Cancel;
    } else if (pick < 85) {
      a.kind = K::Focus;
    } else {
      a.kind = K::Pass;
    }
    return a;
  }

  int AnyId() { return ids_.empty() ? 0 : ids_[static_cast<size_t>(I(0, static_cast<int>(ids_.size()) - 1))]; }

  std::mt19937_64& Rng() { return rng_; }

 private:
  std::mt19937_64 rng_;
  const Scene& scene_;
  std::vector<int> ids_;
};

// Per-round bookkeeping for the rule invariants.
struct RoundState {
  int round = 1;
  std::map<int, bool> alive;
  size_t worldSize = 0;
};

RoundState Capture(const GameLogic& game) {
  RoundState s;
  s.round = game.RoundNumber();
  for (const Unit& u : game.GetScene().units) s.alive[u.id] = u.alive;
  s.worldSize = game.WorldLog().size();
  return s;
}

bool Finite(const glm::vec3& v) { return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z); }

std::optional<Failure> CheckRoundInvariants(const GameLogic& game, const Scene& scene,
                                            const RoundState& before, int step) {
  auto Fail = [&](const std::string& invariant, const std::string& category,
                  const std::string& detail) {
    Failure f;
    f.invariant = invariant;
    f.category = category;
    f.detail = "step " + std::to_string(step) + " (commit): " + detail;
    f.step = step;
    return f;
  };
  if (game.Mode() == InputMode::Executing) {
    return Fail("rule", "round-never-finished", "round still executing after the fast-forward");
  }
  if (game.RoundNumber() < before.round || game.RoundNumber() > before.round + 1) {
    return Fail("rule", "round-counter", "round went from " + std::to_string(before.round) + " to " +
                                             std::to_string(game.RoundNumber()));
  }
  const float h = scene.mapHalfExtent + 1.0f;
  for (const Unit& src : scene.units) {
    const Unit* u = game.FindUnit(src.id);
    const std::string who = "unit " + std::to_string(src.id);
    if (!u) return Fail("rule", "unit-missing", who + " vanished");
    if (!Finite(u->position) || !std::isfinite(u->facingYaw)) {
      return Fail("rule", "non-finite", who + " has a non-finite position/facing");
    }
    if (u->alive) {
      if (std::abs(u->position.x) > h || std::abs(u->position.z) > h) {
        return Fail("rule", "outside-map", who + " left the map square");
      }
      if (scene.mapRadius > 0.0f &&
          std::hypot(u->position.x, u->position.z) > scene.mapRadius + 1.5f) {
        return Fail("rule", "outside-circle", who + " left the playable disc");
      }
      if (u->position.y < -60.0f || u->position.y > 400.0f) {
        return Fail("rule", "height", who + " at implausible height " + Num(u->position.y));
      }
    }
    if (u->grenades < 0 || u->grenades > constants::kStartingGrenades) {
      return Fail("rule", "grenades", who + " has " + std::to_string(u->grenades) + " grenades");
    }
    const auto was = before.alive.find(src.id);
    if (was != before.alive.end() && !was->second && u->alive) {
      return Fail("rule", "resurrection", who + " came back to life");
    }
  }
  if (game.WorldLog().size() != before.worldSize) {
    scenario::ScenarioAssertion floating;
    floating.noFloating = true;
    scenario::ScenarioResult r;
    scenario::CheckAssertion(game, floating, step, &r);
    // Category: the failure's kind, ids/coordinates collapsed ("massing #
    // (y #.#..#.#) hangs ..." vs "building # still has an unsupported ...").
    auto Kind = [](const std::string& msg) {
      const size_t colon = msg.find("': ");
      return beta::NormalizeText(colon == std::string::npos ? msg : msg.substr(colon + 3));
    };
    if (!r.Passed()) return Fail("no-floating", Kind(r.failures.front()), r.failures.front());
    if (scene.mapRadius > 0.0f) {
      scenario::ScenarioAssertion circle;
      circle.debrisInsideCircle = true;
      circle.tolerance = 0.5f;
      scenario::ScenarioResult rc;
      scenario::CheckAssertion(game, circle, step, &rc);
      // The assertion also insists debris exists (scenarios pin a blast);
      // a fuzzed round may only have holed a wall -- that's no finding.
      for (const std::string& msg : rc.failures) {
        if (msg.find("no debris at all") == std::string::npos) {
          return Fail("debris-outside-circle", Kind(msg), msg);
        }
      }
    }
  }
  return std::nullopt;
}

bool InjectionFires(const GameLogic& game, const ScenarioAction& a, const std::string& inject) {
  if (inject.empty() || a.kind != K::Commit || !game.CanCommitRound()) return false;
  for (const Unit& u : game.GetScene().units) {
    const Unit* live = game.FindUnit(u.id);
    if (live && live->alive && live->plan.type == PlannedActionType::Throw) return true;
  }
  return false;
}

void SetUpGame(GameLogic& game, const Scenario& s) {
  game.SetPlaybook(Team::Blue, s.playbooks[0]);
  game.SetPlaybook(Team::Red, s.playbooks[1]);
  game.SetFriendlyFireEnabled(s.friendlyFire);
  game.SetFigureOverlapCheckEnabled(s.rejectFigureOverlap);
}

std::vector<ScenarioAction> ActionsOf(const Scenario& s) {
  std::vector<ScenarioAction> out;
  for (const auto& step : s.steps) {
    if (step.action) out.push_back(*step.action);
  }
  return out;
}

Scenario LoadText(const std::string& yaml, const std::string& scratch, const char* name) {
  const std::string path = scratch + "/" + name;
  WriteFile(path, yaml);
  return scenario::LoadScenarioFromFile(path);
}

// In-process run (fuzz or fixed script) + invariants + ReproLog replay.
std::optional<Failure> RunInProcess(const ChildJob& job) {
  const Scenario s = LoadText(FullYaml(job.header, job.generate ? std::vector<std::string>{} : job.steps),
                              job.scratchDir, "case.yaml");
  GameLogic game(s.scene);
  SetUpGame(game, s);
  ReproRecorder recorder([] { return uint64_t{0}; });
  game.SetInputRecorder(&recorder);
  recorder.Start(game, "beta:" + s.name, 0);
  game.UpdateSightingMemory(0.0f);

  // Generated steps are appended to steps.yaml *before* they run.
  int stepsFd = -1;
  if (job.generate) {
    stepsFd = open((job.scratchDir + "/steps.yaml").c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  }
  RoundState before = Capture(game);
  int index = 0;
  std::optional<Failure> failure;

  auto Run = [&](const ScenarioAction& a) -> bool {
    if (stepsFd >= 0) WriteAll(stepsFd, beta::StepToYaml(a) + "\n");
    const int step = index++;
    if (InjectionFires(game, a, job.inject)) {
      if (job.inject == "crash") BetaInjectedCrash();
      Failure f;
      f.invariant = "injected";
      f.category = "throw-commit";
      f.detail = "step " + std::to_string(step) +
                 " (commit): TBGWAF_BETA_INJECT: a round was committed with a grenade throw planned";
      f.step = step;
      failure = f;
      return false;
    }
    if (a.kind == K::Commit || a.kind == K::NewGame) before = Capture(game);
    scenario::ScenarioResult r;
    const bool ok = scenario::ExecuteAction(game, s.scene, a, step, &r);
    if (!ok) scenario::RecoverToSelection(game);
    if (ok && a.kind == K::Commit) {
      failure = CheckRoundInvariants(game, s.scene, before, step);
    }
    if (!job.logOut.empty()) WriteFile(job.logOut, recorder.Text());
    return !failure;
  };

  if (job.generate) {
    Generator gen(job.genSeed, s.scene);
    for (int round = 0; round < job.rounds && !failure; ++round) {
      if (game.Mode() == InputMode::GameOver) {
        if (!gen.P(0.4f)) break;
        ScenarioAction a;
        a.kind = K::NewGame;
        if (!Run(a)) break;
      }
      std::vector<const Unit*> order;
      for (const Unit& u : s.scene.units) {
        if (const Unit* live = game.FindUnit(u.id)) order.push_back(live);
      }
      std::shuffle(order.begin(), order.end(), gen.Rng());
      for (const Unit* u : order) {
        if (failure) break;
        // Dead figures get the odd click too (they must be refused).
        if (!u->alive && !gen.P(0.15f)) continue;
        const int tries = gen.P(0.15f) ? 2 : 1;  // Replan: a second plan overwrites the first.
        for (int t = 0; t < tries && !failure; ++t) Run(gen.For(game, *game.FindUnit(u->id)));
      }
      if (failure) break;
      if (gen.P(0.05f)) {
        ScenarioAction a;
        a.kind = K::Pass;
        a.actor = gen.I(50, 1000);  // No such figure.
        if (!Run(a)) break;
      }
      if (gen.P(0.08f)) {
        ScenarioAction a;
        a.kind = K::Wait;
        a.playSeconds = gen.U(0.1f, 3.0f);
        if (!Run(a)) break;
      }
      // Back out of a half-finished flow the way a player would, then pass
      // anyone still unplanned (mostly; a commit with figures unplanned must
      // be refused too).
      for (int i = 0; i < 4 && !failure && game.Mode() != InputMode::AwaitingSelection &&
                      game.Mode() != InputMode::GameOver;
           ++i) {
        ScenarioAction a;
        a.kind = K::Cancel;
        a.actor = game.SelectedUnitId().value_or(gen.AnyId());
        Run(a);
      }
      if (failure) break;
      const bool fill = gen.P(0.93f);
      for (const Unit& src : s.scene.units) {
        if (failure || !fill) break;
        const Unit* u = game.FindUnit(src.id);
        if (u && u->alive && u->plan.type == PlannedActionType::None) {
          ScenarioAction a;
          a.kind = K::Pass;
          a.actor = u->id;
          Run(a);
        }
      }
      if (failure) break;
      ScenarioAction commit;
      commit.kind = K::Commit;
      Run(commit);
    }
  } else {
    for (const ScenarioAction& a : ActionsOf(s)) {
      if (!Run(a)) break;
    }
  }
  if (stepsFd >= 0) close(stepsFd);
  game.SetInputRecorder(nullptr);
  if (failure) return failure;

  // Replay determinism: the recorded log must reproduce every state hash.
  const ReproLog& log = recorder.Log();
  GameLogic replay(s.scene);
  SetUpGame(replay, s);
  const ReplayReport report = ReplayReproLog(log, s.scene, &replay);
  if (!report.error.empty() || !report.mismatches.empty()) {
    Failure f;
    f.invariant = "replay-divergence";
    if (!report.error.empty()) {
      f.category = "error";
      f.detail = "replay failed: " + report.error;
    } else {
      const auto& m = report.mismatches.front();
      std::string op = "updates";
      for (const ReproEntry& e : log.entries) {
        if (e.seq == m.seq && e.kind == ReproEntry::Kind::Input) op = InputOpName(e.input.op);
      }
      f.category = op;
      f.firstMismatch = "seq " + std::to_string(m.seq) + " (" + op + "): expected " +
                        HashToHex(m.expected) + ", got " + HashToHex(m.actual);
      f.detail = "ReproLog replay diverged at " + f.firstMismatch + " (" +
                 std::to_string(report.mismatches.size()) + " mismatching entries)";
    }
    return f;
  }
  return std::nullopt;
}

bool Hidden(const glm::vec3& p) { return p.x >= net::kHiddenCoord * 0.5f; }

bool DumpSees(const Json& dump, Team viewer, int unitId) {
  for (const Json& id : dump[std::string("visible_") + net::TeamName(viewer)].AsArray()) {
    if (static_cast<int>(id.AsNumber(-1)) == unitId) return true;
  }
  return false;
}

std::optional<Failure> CompareMirrors(testing::Rig& rig, const Json& dump, int step) {
  auto Fail = [&](const std::string& category, const std::string& detail) {
    Failure f;
    f.invariant = "desync";
    f.category = category;
    f.detail = "step " + std::to_string(step) + " (commit): " + detail;
    f.step = step;
    return f;
  };
  for (Team viewer : {Team::Blue, Team::Red}) {
    const GameLogic& mirror = rig.For(viewer).game;
    const std::string who = std::string(net::TeamName(viewer)) + " client";
    if (mirror.RoundNumber() != static_cast<int>(dump["round"].AsNumber(-1))) {
      return Fail("round", who + " is on round " + std::to_string(mirror.RoundNumber()) +
                               ", server on " + std::to_string(static_cast<int>(dump["round"].AsNumber(-1))));
    }
    for (const Json& e : dump["units"].AsArray()) {
      const int id = static_cast<int>(e["id"].AsNumber(-1));
      glm::vec3 pos(0.0f);
      net::DecodeVec3(e["pos"], &pos);
      const bool alive = e["alive"].AsBool(true);
      const Unit* seen = mirror.FindUnit(id);
      if (!seen) return Fail("unit-missing", who + " has no unit " + std::to_string(id));
      const bool own = seen->team == viewer;
      const bool visible = own || DumpSees(dump, viewer, id);
      if (visible) {
        if (seen->alive != alive) {
          return Fail(own ? "alive-own" : "alive-visible",
                      who + " thinks unit " + std::to_string(id) + " is " +
                          (seen->alive ? "alive" : "dead") + ", server says otherwise");
        }
        if (alive && glm::distance(seen->position, pos) > 0.1f) {
          return Fail(own ? "position-own" : "position-visible",
                      who + " has unit " + std::to_string(id) + " " +
                          Num(glm::distance(seen->position, pos)) + " m from the server's position");
        }
      } else if (alive && !Hidden(seen->position)) {
        return Fail("fog-leak", who + " can see unit " + std::to_string(id) +
                                    " although the server's fog hides it");
      }
    }
  }
  return std::nullopt;
}

std::optional<Failure> RunNet(const ChildJob& job) {
  const Scenario s = LoadText(FullYaml(job.header, job.steps), job.scratchDir, "case.yaml");
  signal(SIGPIPE, SIG_IGN);
  testing::ServerProcess server;
  std::string error;
  auto Harness = [&](const std::string& why) {
    Failure f;
    f.invariant = "net-harness";
    f.category = beta::NormalizeText(why).substr(0, 60);
    f.detail = why;
    return f;
  };
  if (!server.Start(job.serverBinary, &error)) return Harness("server start: " + error);
  testing::WsClient control;
  if (!control.Connect(server.controlPort, &error)) {
    server.Stop();
    return Harness("control tap: " + error);
  }
  std::optional<Failure> failure;
  {
    testing::Rig rig(server.gamePort, &control);
    const std::string room = "beta";
    auto RigFailure = [&](int step) {
      Failure f;
      f.invariant = "net-rig";
      f.category = beta::NormalizeText(rig.failures.front()).substr(0, 80);
      f.detail = (step >= 0 ? "step " + std::to_string(step) + ": " : std::string()) + rig.failures.front();
      f.step = step;
      return f;
    };
    if (!testing::LoadRoom(control, s, room, &error)) {
      failure = Harness(error);
    } else if (!rig.Join(s, room)) {
      failure = RigFailure(-1);
    } else {
      for (Team team : {Team::Blue, Team::Red}) {
        testing::Player& p = rig.For(team);
        p.game.SetPlaybook(team, s.playbooks[static_cast<int>(team)]);
        p.game.SetFigureOverlapCheckEnabled(s.rejectFigureOverlap);
        rig.Sync(p);
      }
      const std::vector<ScenarioAction> actions = ActionsOf(s);
      for (int i = 0; i < static_cast<int>(actions.size()) && !failure; ++i) {
        const ScenarioAction& a = actions[static_cast<size_t>(i)];
        if (!rig.failures.empty()) {
          failure = RigFailure(i);
          break;
        }
        if (a.kind == K::Commit) {
          if (!rig.Blue().game.CanCommitRound() || !rig.Red().game.CanCommitRound()) continue;
          if (!rig.Commit()) {
            failure = RigFailure(i);
            break;
          }
          Json dump;
          if (!rig.DumpState(room, &dump)) {
            failure = RigFailure(i);
            break;
          }
          failure = CompareMirrors(rig, dump, i);
        } else if (a.kind == K::NewGame) {
          if (rig.Blue().game.Mode() == InputMode::GameOver) rig.NewMatch();
        } else if (a.kind == K::Wait) {
          for (Team team : {Team::Blue, Team::Red}) {
            for (float t = 0.0f; t < a.playSeconds - 1e-4f; t += 0.05f) {
              rig.For(team).game.UpdateSightingMemory(0.05f);
            }
          }
        } else {
          const Unit* actor = nullptr;
          for (const Unit& u : s.scene.units) {
            if (u.id == a.actor) actor = &u;
          }
          // Clicks for a figure that doesn't exist go nowhere: neither pane
          // has it to click on.
          if (!actor) continue;
          testing::Player& p = rig.For(actor->team);
          scenario::ScenarioResult local;
          if (!scenario::ExecuteAction(p.game, s.scene, a, i, &local)) {
            scenario::RecoverToSelection(p.game);
          }
          rig.Sync(p);
        }
      }
      if (!failure && !rig.failures.empty()) failure = RigFailure(-1);
    }
  }
  control.Send(R"({"t":"shutdown"})");
  std::vector<std::string> sink;
  control.Poll(200, &sink);
  server.Stop();
  return failure;
}

Json FailureJson(const std::optional<Failure>& f) {
  Json out;
  out.Set("failed", Json(f.has_value()));
  if (f) {
    out.Set("invariant", f->invariant);
    out.Set("category", f->category);
    out.Set("detail", f->detail);
    out.Set("first_mismatch", f->firstMismatch);
    out.Set("step", Json(f->step));
  }
  return out;
}

}  // namespace

// The child's entry point. Exported by name (not in the anonymous
// namespace) so TopFrames can cut a crash backtrace here: the frames below
// it are the parent's (fork() copies its stack: shrinker, driver loop),
// which differ between the first hit and the shrinking re-runs.
__attribute__((noinline)) void BetaChildMain(const void* jobPtr, const std::string& resultPath) {
  const ChildJob& job = *static_cast<const ChildJob*>(jobPtr);
  for (int sig : {SIGSEGV, SIGABRT, SIGFPE, SIGBUS, SIGILL}) signal(sig, BetaCrashHandler);
  std::optional<Failure> failure;
  try {
    failure = job.mode == RunMode::Net ? RunNet(job) : RunInProcess(job);
  } catch (const std::exception& e) {
    Failure f;
    f.invariant = "exception";
    f.category = beta::NormalizeText(e.what()).substr(0, 120);
    f.detail = std::string("uncaught exception: ") + e.what();
    failure = f;
  }
  WriteFile(resultPath, FailureJson(failure).Dump());
}

namespace {

// ---------------------------------------------------------------------------
// Parent side: isolation, watchdog, signatures

struct Outcome {
  bool failed = false;
  beta::FindingKey key;
  std::string signature;
  std::string detail;
  std::string firstMismatch;
  std::string stack;  // Raw crash stderr tail.
  double seconds = 0.0;
};

const char* SignalName(int sig) {
  switch (sig) {
    case SIGSEGV: return "SIGSEGV";
    case SIGABRT: return "SIGABRT";
    case SIGFPE: return "SIGFPE";
    case SIGBUS: return "SIGBUS";
    case SIGILL: return "SIGILL";
    case SIGKILL: return "SIGKILL";
    default: return "signal";
  }
}

std::string Tail(const std::string& text, size_t max) {
  return text.size() <= max ? text : text.substr(text.size() - max);
}

Outcome RunIsolated(const ChildJob& job, int timeoutSeconds) {
  Outcome out;
  fs::create_directories(job.scratchDir);
  const std::string resultPath = job.scratchDir + "/result.json";
  const std::string errPath = job.scratchDir + "/stderr.txt";
  fs::remove(resultPath);
  std::fflush(stdout);
  std::fflush(stderr);
  const int64_t start = NowMs();
  const pid_t pid = fork();
  if (pid == 0) {
    setpgid(0, 0);  // So the watchdog can take a spawned server down too.
    const int fd = open(errPath.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      dup2(fd, STDERR_FILENO);
      dup2(fd, STDOUT_FILENO);
      close(fd);
    }
    BetaChildMain(&job, resultPath);
    std::fflush(nullptr);
    _exit(0);
  }
  setpgid(pid, pid);
  int status = 0;
  bool hung = false;
  while (true) {
    const pid_t r = waitpid(pid, &status, WNOHANG);
    if (r == pid) break;
    if (NowMs() - start > timeoutSeconds * 1000LL) {
      kill(-pid, SIGKILL);
      waitpid(pid, &status, 0);
      hung = true;
      break;
    }
    usleep(20000);
  }
  kill(-pid, SIGKILL);  // Reap anything the child left behind (a server).
  out.seconds = (NowMs() - start) / 1000.0;
  const std::string err = ReadFile(errPath);
  if (hung) {
    out.failed = true;
    out.key = {"hang", job.mode == RunMode::Net ? "net" : "in-process", {}};
    out.detail = "no result within the " + std::to_string(timeoutSeconds) + " s watchdog";
    out.stack = Tail(err, 4000);
  } else if (WIFSIGNALED(status) || (WIFEXITED(status) && WEXITSTATUS(status) != 0)) {
    out.failed = true;
    std::string category = WIFSIGNALED(status) ? SignalName(WTERMSIG(status))
                                               : "exit-" + std::to_string(WEXITSTATUS(status));
    const size_t assertAt = err.find("Assertion `");
    if (assertAt != std::string::npos) {
      category += " " + beta::NormalizeText(err.substr(assertAt, err.find('\n', assertAt) - assertAt));
    }
    out.key = {"crash", category, beta::TopFrames(err, 3)};
    out.detail = category + (job.mode == RunMode::Net ? " (networked run)" : "");
    out.stack = Tail(err, 6000);
  } else {
    Json result;
    if (!Json::Parse(ReadFile(resultPath), &result)) {
      out.failed = true;
      out.key = {"harness", "no-result", {}};
      out.detail = "child exited cleanly without a result";
      out.stack = Tail(err, 4000);
    } else if (result["failed"].AsBool()) {
      out.failed = true;
      out.key = {result["invariant"].AsString(), result["category"].AsString(), {}};
      out.detail = result["detail"].AsString();
      out.firstMismatch = result["first_mismatch"].AsString();
    }
  }
  if (out.failed) out.signature = beta::Signature(out.key);
  return out;
}

std::vector<std::string> ReadLines(const std::string& path) {
  std::vector<std::string> lines;
  std::ifstream in(path);
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty()) lines.push_back(line);
  }
  return lines;
}

// ---------------------------------------------------------------------------
// Driver

struct Options {
  fs::path outDir = "beta_out";
  std::string serverBinary;
  uint64_t seed = 0;
  bool seedGiven = false;
  int budgetSeconds = 1800;
  int maxCases = 100000;
  int rounds = 4;
  int caseTimeout = 240;
  int netEvery = 3;
  int maxShrinkEvals = 120;
  int maxFindings = 8;
  std::vector<std::string> recheck;
};

struct Finding {
  Outcome outcome;
  RunMode mode = RunMode::InProcess;
  CaseSpec spec;
  std::vector<uint64_t> seeds;
  int stepsOriginal = 0;
  int stepsShrunk = 0;
  int shrinkEvals = 0;
  std::string dir;  // Relative to outDir.
};

std::string ModeName(RunMode m) { return m == RunMode::Net ? "net" : "in-process"; }

std::string IsoNow() {
  const std::time_t t = std::time(nullptr);
  char buf[32];
  std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", std::gmtime(&t));
  return buf;
}

std::string ReproHeaderComment(const Finding& f) {
  std::ostringstream c;
  c << "# beta-tester repro (issue #458): " << f.outcome.signature << "\n"
    << "# beta-mode: " << ModeName(f.mode) << "\n"
    << "# invariant: " << f.outcome.key.invariant << " / " << f.outcome.key.category << "\n"
    << "# case seed: " << f.spec.seed << " (" << f.spec.mapLabel << "), build " << ReproBuildId() << "\n"
    << "# shrunk from " << f.stepsOriginal << " to " << f.stepsShrunk << " steps\n"
    << "# Re-run: tactics_beta_fuzzer --out DIR"
    << (f.mode == RunMode::Net ? " --server build/tbgwaf_server_testctl" : "")
    << " --recheck repro.yaml\n";
  return c.str();
}

bool Same(const Outcome& a, const Outcome& b) { return a.failed && b.failed && a.signature == b.signature; }

}  // namespace

int main(int argc, char** argv) {
  Options opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto Next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s requires a value\n", arg.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (arg == "--out") opt.outDir = Next();
    else if (arg == "--server") opt.serverBinary = Next();
    else if (arg == "--seed") { opt.seed = std::stoull(Next()); opt.seedGiven = true; }
    else if (arg == "--budget-seconds") opt.budgetSeconds = std::stoi(Next());
    else if (arg == "--max-cases") opt.maxCases = std::stoi(Next());
    else if (arg == "--rounds") opt.rounds = std::stoi(Next());
    else if (arg == "--case-timeout") opt.caseTimeout = std::stoi(Next());
    else if (arg == "--net-every") opt.netEvery = std::stoi(Next());
    else if (arg == "--max-shrink-evals") opt.maxShrinkEvals = std::stoi(Next());
    else if (arg == "--max-findings") opt.maxFindings = std::stoi(Next());
    else if (arg == "--recheck") {
      while (i + 1 < argc && argv[i + 1][0] != '-') opt.recheck.push_back(argv[++i]);
    } else {
      std::fprintf(stderr,
                   "usage: %s --out DIR [--server tbgwaf_server_testctl] [--seed N]\n"
                   "  [--budget-seconds S] [--max-cases N] [--rounds N] [--case-timeout S]\n"
                   "  [--net-every N] [--max-shrink-evals N] [--max-findings N]\n"
                   "  [--recheck repro.yaml ...]\n",
                   argv[0]);
      return 2;
    }
  }
  signal(SIGPIPE, SIG_IGN);
  fs::create_directories(opt.outDir);
  const std::string scratch = (opt.outDir / "scratch").string();
  const char* injectEnv = std::getenv("TBGWAF_BETA_INJECT");
  const std::string inject = injectEnv ? injectEnv : "";
  const bool net = !opt.serverBinary.empty();

  // --- Recheck known repros (is a finding still there on this build?) ---
  if (!opt.recheck.empty()) {
    Json results{Json::Array{}};
    for (const std::string& path : opt.recheck) {
      const std::string text = ReadFile(path);
      const RunMode mode = text.find("# beta-mode: net") != std::string::npos ? RunMode::Net
                                                                              : RunMode::InProcess;
      // Split the repro back into header + steps.
      const size_t at = text.find("\nscript:");
      ChildJob job;
      job.mode = mode;
      job.header = at == std::string::npos ? text : text.substr(0, at + 1);
      if (at != std::string::npos) {
        std::istringstream in(text.substr(at + 9));
        std::string line;
        while (std::getline(in, line)) {
          const size_t dash = line.find("- {action:");
          if (dash != std::string::npos) job.steps.push_back(line.substr(dash));
        }
      }
      job.scratchDir = scratch + "/recheck";
      job.serverBinary = opt.serverBinary;
      job.inject = inject;
      Json entry;
      entry.Set("path", path);
      if (mode == RunMode::Net && !net) {
        entry.Set("skipped", Json(true));
      } else {
        const Outcome o = RunIsolated(job, opt.caseTimeout);
        entry.Set("reproduced", Json(o.failed));
        entry.Set("signature", o.signature);
        std::printf("RECHECK %s: %s\n", path.c_str(), o.failed ? o.signature.c_str() : "clean");
      }
      results.Push(std::move(entry));
    }
    WriteFile((opt.outDir / "recheck.json").string(), results.Dump());
    return 0;
  }

  // --- Fuzz ---
  if (!opt.seedGiven) {
    opt.seed = static_cast<uint64_t>(std::time(nullptr)) * 1000ull;
  }
  const int64_t start = NowMs();
  const int64_t deadline = start + opt.budgetSeconds * 1000LL;
  std::map<std::string, Finding> findings;
  std::vector<std::string> order;
  Json seeds{Json::Array{}};
  int cases = 0, netCases = 0;
  for (int c = 0; c < opt.maxCases && NowMs() < deadline; ++c) {
    const uint64_t caseSeed = opt.seed + static_cast<uint64_t>(c);
    const CaseSpec spec = MakeCase(caseSeed);
    seeds.Push(Json(static_cast<double>(caseSeed)));
    ++cases;
    const std::string caseDir = scratch + "/case";
    ChildJob job;
    job.header = spec.header;
    job.generate = true;
    job.genSeed = caseSeed ^ 0x9e3779b97f4a7c15ull;
    job.rounds = opt.rounds;
    job.scratchDir = caseDir;
    job.serverBinary = opt.serverBinary;
    job.inject = inject;
    Outcome outcome = RunIsolated(job, opt.caseTimeout);
    std::vector<std::string> steps = ReadLines(caseDir + "/steps.yaml");
    RunMode mode = RunMode::InProcess;
    if (!outcome.failed && net && opt.netEvery > 0 && c % opt.netEvery == 0) {
      ChildJob netJob = job;
      netJob.mode = RunMode::Net;
      netJob.generate = false;
      netJob.steps = steps;
      outcome = RunIsolated(netJob, opt.caseTimeout);
      mode = RunMode::Net;
      ++netCases;
    }
    std::printf("case %d seed %llu (%s, %zu steps%s): %s [%.1fs]\n", c,
                static_cast<unsigned long long>(caseSeed), spec.mapLabel.c_str(), steps.size(),
                mode == RunMode::Net ? ", +net" : "",
                outcome.failed ? (outcome.signature + " " + outcome.detail).c_str() : "ok",
                outcome.seconds);
    std::fflush(stdout);
    if (!outcome.failed) continue;
    auto known = findings.find(outcome.signature);
    if (known != findings.end()) {
      known->second.seeds.push_back(caseSeed);
      continue;
    }
    if (static_cast<int>(findings.size()) >= opt.maxFindings) continue;

    // Shrink: the smallest script that still fails with this signature.
    Finding f;
    f.outcome = outcome;
    f.mode = mode;
    f.spec = spec;
    f.seeds.push_back(caseSeed);
    f.stepsOriginal = static_cast<int>(steps.size());
    ChildJob replay = job;
    replay.mode = mode;
    replay.generate = false;
    replay.scratchDir = scratch + "/shrink";
    const int shrinkTimeout =
        outcome.key.invariant == "hang" ? opt.caseTimeout : std::min(opt.caseTimeout, 120);
    const int maxEvals = outcome.key.invariant == "hang" ? 6 : opt.maxShrinkEvals;
    const int64_t shrinkDeadline = NowMs() + std::max<int64_t>(60000, (deadline - NowMs()) / 3);
    auto StillFails = [&](const std::vector<std::string>& candidate) {
      if (NowMs() > shrinkDeadline) return false;
      replay.steps = candidate;
      return Same(RunIsolated(replay, shrinkTimeout), outcome);
    };
    std::vector<std::string> shrunk = steps;
    if (StillFails(steps)) {
      shrunk = beta::ShrinkSteps(steps, StillFails, maxEvals, &f.shrinkEvals);
      int simplifyEvals = 0;
      shrunk = beta::SimplifySteps(shrunk, StillFails, std::max(0, maxEvals - f.shrinkEvals),
                                   &simplifyEvals);
      f.shrinkEvals += simplifyEvals;
      // Dropping actions may have made more steps removable.
      int again = 0;
      shrunk = beta::ShrinkSteps(shrunk, StillFails, std::max(0, maxEvals - f.shrinkEvals), &again);
      f.shrinkEvals += again;
    } else {
      f.outcome.detail += " (did not reproduce from the recorded script; unshrunk)";
    }
    f.stepsShrunk = static_cast<int>(shrunk.size());

    // Record the shrunk repro: YAML (+ a pinning assertion where one exists)
    // and the in-process ReproLog, re-run once more for its exact detail.
    f.dir = "findings/" + outcome.signature;
    const fs::path dir = opt.outDir / f.dir;
    fs::create_directories(dir);
    replay.steps = shrunk;
    replay.logOut = fs::absolute(dir / "repro.jsonl").string();
    const RunMode keep = replay.mode;
    replay.mode = RunMode::InProcess;
    const Outcome recorded = RunIsolated(replay, shrinkTimeout);
    replay.mode = keep;
    replay.logOut.clear();
    if (keep == RunMode::InProcess && Same(recorded, outcome)) {
      f.outcome.detail = recorded.detail;
      f.outcome.firstMismatch = recorded.firstMismatch;
      if (!recorded.stack.empty()) f.outcome.stack = recorded.stack;
    } else if (keep == RunMode::Net) {
      const Outcome again = RunIsolated(replay, shrinkTimeout);
      if (Same(again, outcome)) f.outcome.detail = again.detail;
    }
    std::string tail;
    if (outcome.key.invariant == "no-floating") tail = "  - assert: {no_floating: true}\n";
    if (outcome.key.invariant == "debris-outside-circle") {
      tail = "  - assert: {debris_inside_circle: true, tolerance: 0.5}\n";
    }
    WriteFile((dir / "repro.yaml").string(), ReproHeaderComment(f) + FullYaml(spec.header, shrunk, tail));
    if (!f.outcome.stack.empty()) WriteFile((dir / "stack.txt").string(), f.outcome.stack);
    std::printf("  -> %s shrunk %d -> %d steps (%d evals), %s\n", outcome.signature.c_str(),
                f.stepsOriginal, f.stepsShrunk, f.shrinkEvals, f.dir.c_str());
    std::fflush(stdout);
    order.push_back(outcome.signature);
    findings.emplace(outcome.signature, std::move(f));
  }

  Json summary;
  summary.Set("commit", ReproBuildId());
  summary.Set("date", IsoNow());
  summary.Set("base_seed", Json(static_cast<double>(opt.seed)));
  summary.Set("cases", Json(cases));
  summary.Set("net_cases", Json(netCases));
  summary.Set("rounds", Json(opt.rounds));
  summary.Set("duration_s", Json((NowMs() - start) / 1000.0));
  summary.Set("inject", inject);
  summary.Set("seeds", std::move(seeds));
  Json list{Json::Array{}};
  for (const std::string& sig : order) {
    const Finding& f = findings.at(sig);
    Json e;
    e.Set("signature", sig);
    e.Set("invariant", f.outcome.key.invariant);
    e.Set("category", f.outcome.key.category);
    Json frames{Json::Array{}};
    for (const auto& fr : f.outcome.key.frames) frames.Push(Json(fr));
    e.Set("frames", std::move(frames));
    e.Set("detail", f.outcome.detail);
    e.Set("first_mismatch", f.outcome.firstMismatch);
    e.Set("mode", ModeName(f.mode));
    e.Set("seed", Json(static_cast<double>(f.seeds.front())));
    Json all{Json::Array{}};
    for (uint64_t s : f.seeds) all.Push(Json(static_cast<double>(s)));
    e.Set("seeds", std::move(all));
    e.Set("frequency", Json(static_cast<int>(f.seeds.size())));
    e.Set("map", f.spec.mapLabel);
    e.Set("steps_original", Json(f.stepsOriginal));
    e.Set("steps_shrunk", Json(f.stepsShrunk));
    e.Set("dir", f.dir);
    list.Push(std::move(e));
  }
  summary.Set("findings", std::move(list));
  WriteFile((opt.outDir / "findings.json").string(), summary.Dump());
  std::printf("%d case(s) (%d networked), %zu distinct finding(s) -> %s\n", cases, netCases,
              findings.size(), (opt.outDir / "findings.json").string().c_str());
  return 0;
}
