// Unit tests of the beta-tester fuzzer's helpers (issue #458): the
// delta-debugging shrinker, finding signatures/frame normalisation, and the
// YAML form of fuzzed steps (which must load back through the scenario
// parser unchanged).

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <vector>

#include "beta/Fuzzer.h"
#include "test_util.h"

using namespace tactics;
using tactics::beta::FindingKey;

namespace {

std::vector<std::string> Steps(int n) {
  std::vector<std::string> out;
  for (int i = 0; i < n; ++i) out.push_back("s" + std::to_string(i));
  return out;
}

bool Contains(const std::vector<std::string>& v, const std::string& s) {
  for (const auto& x : v) {
    if (x == s) return true;
  }
  return false;
}

void TestShrinkerFindsMinimalPair() {
  // Fails only while both s3 and s17 are present (in order).
  auto fails = [](const std::vector<std::string>& v) { return Contains(v, "s3") && Contains(v, "s17"); };
  int evals = 0;
  const auto out = beta::ShrinkSteps(Steps(40), fails, 1000, &evals);
  CHECK(out.size() == 2);
  CHECK(out.size() == 2 && out[0] == "s3" && out[1] == "s17");
  CHECK(evals > 0 && evals < 200);
}

void TestShrinkerKeepsOrderAndOneMinimality() {
  // Needs s1 before s5 before s9: a three-step "move, throw, commit".
  auto fails = [](const std::vector<std::string>& v) {
    int stage = 0;
    for (const auto& s : v) {
      if ((stage == 0 && s == "s1") || (stage == 1 && s == "s5") || (stage == 2 && s == "s9")) ++stage;
    }
    return stage == 3;
  };
  const auto out = beta::ShrinkSteps(Steps(12), fails, 1000);
  CHECK((out == std::vector<std::string>{"s1", "s5", "s9"}));
  // 1-minimal: removing any one step makes it pass.
  for (size_t i = 0; i < out.size(); ++i) {
    auto fewer = out;
    fewer.erase(fewer.begin() + static_cast<long>(i));
    CHECK(!fails(fewer));
  }
}

void TestShrinkerDropsEverythingWhenNothingIsNeeded() {
  auto always = [](const std::vector<std::string>&) { return true; };
  CHECK(beta::ShrinkSteps(Steps(9), always, 1000).empty());
  CHECK(beta::ShrinkSteps({}, always, 1000).empty());
}

void TestShrinkerHonoursEvaluationBudget() {
  int calls = 0;
  auto fails = [&](const std::vector<std::string>& v) {
    ++calls;
    return Contains(v, "s0") && Contains(v, "s63");
  };
  int evals = 0;
  const auto out = beta::ShrinkSteps(Steps(64), fails, 5, &evals);
  CHECK(calls == 5 && evals == 5);
  CHECK(Contains(out, "s0") && Contains(out, "s63"));  // Still a failing input.
  CHECK(out.size() < 64);
}

void TestSimplifyReplacesUnneededActionsWithPass() {
  CHECK(beta::PassFor("- {action: move, actor: 12, destination: [1, 0, 2]}") ==
        "- {action: pass, actor: 12}");
  CHECK(beta::PassFor("- {action: pass, actor: 3}").empty());
  CHECK(beta::PassFor("- {action: commit}").empty());
  const std::vector<std::string> steps = {
      "- {action: shoot, actor: 0, target: 1}",
      "- {action: throw, actor: 1, at: [1, 0, 1]}",
      "- {action: move, actor: 2, destination: [3, 0, 3]}",
      "- {action: commit}",
  };
  // Needs the throw itself and four steps (everyone planned + the commit).
  auto fails = [](const std::vector<std::string>& v) {
    bool thrown = false;
    for (const auto& s : v) thrown |= s.find("throw") != std::string::npos;
    return thrown && v.size() == 4;
  };
  int evals = 0;
  const auto out = beta::SimplifySteps(steps, fails, 100, &evals);
  CHECK((out == std::vector<std::string>{"- {action: pass, actor: 0}", steps[1],
                                         "- {action: pass, actor: 2}", steps[3]}));
  CHECK(evals == 3);
}

void TestNormalizeFrame() {
  CHECK(beta::NormalizeFrame("./build/tactics_beta_fuzzer(_ZN7tactics9GameLogic6UpdateEf+0x1a) [0x55d1]") ==
        "tactics::GameLogic::Update");
  CHECK(beta::NormalizeFrame("bin(BetaInjectedCrash+0x2c) [0x1]") == "BetaInjectedCrash");
  // No symbol, libc crash plumbing, and the handler itself are dropped.
  CHECK(beta::NormalizeFrame("/lib/x86_64-linux-gnu/libc.so.6(+0x42520) [0x7f]").empty());
  CHECK(beta::NormalizeFrame("/lib/x86_64-linux-gnu/libc.so.6(abort+0xd3) [0x7f]").empty());
  CHECK(beta::NormalizeFrame("/lib/x86_64-linux-gnu/libc.so.6(gsignal+0x10) [0x7f]").empty());
  CHECK(beta::NormalizeFrame("bin(BetaCrashHandler+0x40) [0x1]").empty());
  CHECK(beta::NormalizeFrame("garbage").empty());
  // Templates keep their brackets, only the argument list goes.
  CHECK(beta::NormalizeFrame("bin(_ZNSt6vectorIiSaIiEE9push_backERKi+0x5) [0x1]") ==
        "std::vector<int, std::allocator<int> >::push_back");
}

void TestTopFramesSkipNoise() {
  const std::string err =
      "beta tester: injected crash\n"
      "fatal signal 6\n"
      "  #frame bin(BetaCrashHandler+0x40) [0x1]\n"
      "  #frame /lib/x86_64-linux-gnu/libc.so.6(+0x42520) [0x2]\n"
      "  #frame /lib/x86_64-linux-gnu/libc.so.6(pthread_kill+0x12c) [0x3]\n"
      "  #frame /lib/x86_64-linux-gnu/libc.so.6(raise+0x16) [0x4]\n"
      "  #frame /lib/x86_64-linux-gnu/libc.so.6(abort+0xd3) [0x5]\n"
      "  #frame bin(BetaInjectedCrash+0x2c) [0x6]\n"
      "  #frame bin(_ZN7tactics9GameLogic11CommitRoundEv+0x9) [0x7]\n"
      "  #frame bin(_Z13BetaChildMainPKvRKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE+0x1) [0x8]\n"
      "  #frame bin(_ZN7tactics4beta11ShrinkStepsEv+0x99) [0x9]\n"
      "  #frame bin(main+0x99) [0xa]\n";
  const auto frames = beta::TopFrames(err, 3);
  // Stops at the child's entry: the forking parent's frames (shrinker,
  // main) must not leak into the signature.
  CHECK((frames == std::vector<std::string>{"BetaInjectedCrash", "tactics::GameLogic::CommitRound"}));
  CHECK(beta::TopFrames(err, 1).size() == 1);
  CHECK(beta::TopFrames("no frames here\n").empty());
}

void TestSignatureStableAndDiscriminating() {
  const FindingKey a{"crash", "SIGSEGV", {"tactics::Collapse::Solve", "tactics::GameLogic::Update"}};
  // Same key -> same signature, prefixed with the invariant.
  CHECK(beta::Signature(a) == beta::Signature(a));
  CHECK(beta::Signature(a).rfind("crash-", 0) == 0);
  CHECK(beta::Signature(a).size() == std::string("crash-").size() + 16);
  // Pinned value: signatures are compared across runs and builds, so the
  // hash must never silently change (that would refile every known issue).
  CHECK(beta::Signature(FindingKey{"injected", "throw-commit", {}}) ==
        "injected-" + beta::Hex16(beta::Fnv1a("injected\nthrow-commit")));
  CHECK(beta::Hex16(beta::Fnv1a("")) == "cbf29ce484222325");
  // Any differing component -> a different signature.
  std::set<std::string> sigs = {
      beta::Signature(a),
      beta::Signature({"crash", "SIGABRT", a.frames}),
      beta::Signature({"crash", "SIGSEGV", {"tactics::Collapse::Solve"}}),
      beta::Signature({"hang", "SIGSEGV", a.frames}),
      beta::Signature({"crash", "SIGSEGV", {"tactics::GameLogic::Update", "tactics::Collapse::Solve"}}),
  };
  CHECK(sigs.size() == 5);
}

void TestNormalizeTextCollapsesNumbers() {
  CHECK(beta::NormalizeText("step 12 (actor 3): unit 4 at 1.25") == "step # (actor #): unit # at #.#");
  CHECK(beta::NormalizeText("a\nb") == "a b");
  // Two messages that differ only in ids/coordinates share a category.
  CHECK(beta::NormalizeText("server rejected red's action: unit 5 is dead") ==
        beta::NormalizeText("server rejected red's action: unit 11 is dead"));
}

void TestStepYamlRoundTripsThroughScenarioParser() {
  using K = scenario::ScenarioAction::Kind;
  std::vector<scenario::ScenarioAction> actions;
  auto Add = [&](K kind, int actor) -> scenario::ScenarioAction& {
    actions.emplace_back();
    actions.back().kind = kind;
    actions.back().actor = actor;
    return actions.back();
  };
  auto& move = Add(K::Move, 0);
  move.destination = {1.1f, 0.0f, -2.123456789f};
  move.waypoints = {{0.5f, 0.0f, 0.25f}};
  move.finalFacingDegrees = -361.5f;
  Add(K::Shoot, 1).target = 99999;
  Add(K::Shoot, 0).shots = -5;
  actions.back().shootAt = glm::vec3(1e5f, -3.0f, 7.0f);
  Add(K::Throw, 1).shootAt = glm::vec3(30.0f, 0.0f, 0.0f);
  Add(K::Peek, 0).peekSide = 2;
  Add(K::BeginMove, 1);
  Add(K::Cancel, 0);
  Add(K::Pass, 1);
  Add(K::Wait, -1).playSeconds = 0.75f;
  Add(K::Commit, -1);
  Add(K::NewGame, -1);

  std::string yaml =
      "name: roundtrip\nlenient: true\nmap: {half_extent: 10}\n"
      "units:\n  - {id: 0, team: blue, position: [-8, 0, 0]}\n  - {id: 1, team: red, position: [8, 0, 0]}\n"
      "script:\n";
  for (const auto& a : actions) yaml += "  " + beta::StepToYaml(a) + "\n";
  const auto path = std::filesystem::temp_directory_path() / "beta_fuzzer_roundtrip.yaml";
  {
    std::ofstream(path) << yaml;
  }
  const scenario::Scenario s = scenario::LoadScenarioFromFile(path.string());
  std::filesystem::remove(path);
  CHECK(s.lenient);
  CHECK(s.steps.size() == actions.size());
  for (size_t i = 0; i < s.steps.size() && i < actions.size(); ++i) {
    CHECK(s.steps[i].action.has_value());
    if (!s.steps[i].action) continue;
    const auto& got = *s.steps[i].action;
    const auto& want = actions[i];
    CHECK(got.kind == want.kind);
    if (want.kind != K::Commit && want.kind != K::NewGame && want.kind != K::Wait) CHECK(got.actor == want.actor);
    CHECK(got.target == want.target);
    CHECK(got.destination == want.destination);  // Exact: %.9g round-trips floats.
    CHECK(got.waypoints == want.waypoints);
    CHECK(got.finalFacingDegrees == want.finalFacingDegrees);
    CHECK(got.shots == want.shots);
    CHECK(got.shootAt == want.shootAt);
    CHECK(got.peekSide == want.peekSide);
    CHECK(got.playSeconds == want.playSeconds);
  }
}

}  // namespace

int main() {
  TestShrinkerFindsMinimalPair();
  TestShrinkerKeepsOrderAndOneMinimality();
  TestShrinkerDropsEverythingWhenNothingIsNeeded();
  TestShrinkerHonoursEvaluationBudget();
  TestSimplifyReplacesUnneededActionsWithPass();
  TestNormalizeFrame();
  TestTopFramesSkipNoise();
  TestSignatureStableAndDiscriminating();
  TestNormalizeTextCollapsesNumbers();
  TestStepYamlRoundTripsThroughScenarioParser();
  if (g_failures == 0) {
    std::printf("All beta fuzzer tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
