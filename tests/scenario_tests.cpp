// Runs every YAML gameplay scenario under tests/scenarios/ (or a directory
// passed as argv[1]) through the cheap/logic-only mode described in
// issue #14: load scenario, replay its scripted actions through the same
// GameLogic click/choose API a player uses, and check state-only assertions
// (no rendering). See tests/scenario/Scenario.h for the file format.

#include <algorithm>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <filesystem>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "scenario/PassResults.h"
#include "scenario/Scenario.h"

namespace fs = std::filesystem;

// Opt-in profiling (TACTICS_PROFILE=1): resident set size in KiB sampled after
// every executed action, reported per scenario. Off by default => zero cost.
static long RssKiB() {
  std::ifstream f("/proc/self/statm");
  long pages = 0, rss = 0;
  if (!(f >> pages >> rss)) return 0;
  return rss * 4;  // 4 KiB pages on Linux CI
}

namespace {

// Everything a destruction/collapse run leaves behind that must repeat
// exactly: the state hash after every action, and the final world-change log.
struct RunFingerprint {
  std::vector<uint64_t> hashes;
  std::vector<tactics::WorldChange> worldLog;
};

RunFingerprint Fingerprint(const tactics::scenario::Scenario& scenario) {
  RunFingerprint fp;
  tactics::scenario::PlaybackHooks hooks;
  hooks.onActionComplete = [&](const tactics::GameLogic& game, int) {
    fp.hashes.push_back(game.StateHash());
    fp.worldLog = game.WorldLog();
  };
  tactics::scenario::RunScenario(scenario, hooks);
  return fp;
}

bool NeedsDeterminismCheck(const tactics::scenario::Scenario& scenario) {
  return std::find_if(scenario.tags.begin(), scenario.tags.end(), [](const std::string& tag) {
           // Reactions (issue #492) trigger off the simulated round itself
           // (sightings, heard shots, near misses): re-run to prove it repeats.
           return tag == "destruction" || tag == "collapse" || tag == "reactions";
         }) != scenario.tags.end();
}

}  // namespace

int main(int argc, char** argv) {
  // --results-json PATH: per-scenario results for the review page's "Local" pill.
  const std::string resultsJson = tactics::scenario::TakeResultsJsonArg(&argc, argv);
  tactics::scenario::PassResults passResults("local");
  const fs::path scenarioDir = argc > 1 ? fs::path(argv[1]) : fs::path("tests/scenarios");

  if (!fs::is_directory(scenarioDir)) {
    std::fprintf(stderr, "scenario directory not found: %s\n", scenarioDir.string().c_str());
    return 1;
  }

  std::vector<fs::path> files;
  for (const auto& entry : fs::directory_iterator(scenarioDir)) {
    if (!entry.is_regular_file()) continue;
    const auto ext = entry.path().extension();
    if (ext == ".yaml" || ext == ".yml") files.push_back(entry.path());
  }
  std::sort(files.begin(), files.end());

  if (files.empty()) {
    std::fprintf(stderr, "no scenario YAML files found under %s\n", scenarioDir.string().c_str());
    return 1;
  }

  const char* profEnv = std::getenv("TACTICS_PROFILE");
  const bool profile = profEnv && *profEnv && std::string(profEnv) != "0";
  std::vector<std::string> rows;
  int scenarioFailures = 0;
  for (const auto& file : files) {
    tactics::scenario::Scenario scenario;
    try {
      scenario = tactics::scenario::LoadScenarioFromFile(file.string());
    } catch (const std::exception& e) {
      std::fprintf(stderr, "FAIL %s: %s\n", file.string().c_str(), e.what());
      passResults.Add(file, "fail", {e.what()});
      ++scenarioFailures;
      continue;
    }

    std::vector<long> rss;
    tactics::scenario::PlaybackHooks hooks;
    if (profile) {
      hooks.onActionComplete = [&](const tactics::GameLogic&, int) { rss.push_back(RssKiB()); };
    }
    const auto result =
        profile ? tactics::scenario::RunScenario(scenario, hooks) : tactics::scenario::RunScenario(scenario);
    if (profile && !rss.empty()) {
      const long first = rss.front(), last = rss.back();
      const long peak = *std::max_element(rss.begin(), rss.end());
      rows.push_back("| " + scenario.name + " | " + std::to_string(rss.size()) + " | " +
                     std::to_string(first / 1024) + " | " + std::to_string(peak / 1024) + " | " +
                     std::to_string((last - first) / 1024) + " |");
    }
    // Destruction/collapse scenarios must be bit-for-bit reproducible: run a
    // second time and compare per-action state hashes and the world log.
    tactics::scenario::ScenarioResult determinism;
    if (NeedsDeterminismCheck(scenario)) {
      const RunFingerprint a = Fingerprint(scenario);
      const RunFingerprint b = Fingerprint(scenario);
      if (a.hashes != b.hashes || !(a.worldLog == b.worldLog)) {
        determinism.failures.push_back("non-deterministic: two runs of the same scenario diverged");
      }
    }
    if (result.Passed() && determinism.Passed()) {
      std::printf("PASS %s (%s)\n", scenario.name.c_str(), file.string().c_str());
      passResults.Add(file, "pass");
    } else {
      std::vector<std::string> failures = result.failures;
      failures.insert(failures.end(), determinism.failures.begin(), determinism.failures.end());
      passResults.Add(file, "fail", failures);
      std::fprintf(stderr, "FAIL %s (%s):\n", scenario.name.c_str(), file.string().c_str());
      for (const auto& msg : result.failures) {
        std::fprintf(stderr, "  %s\n", msg.c_str());
      }
      for (const auto& msg : determinism.failures) {
        std::fprintf(stderr, "  %s\n", msg.c_str());
      }
      ++scenarioFailures;
    }
  }

  if (profile) {
    std::string md = "| scenario | actions | start MiB | peak MiB | growth MiB |\n|---|---|---|---|---|\n";
    for (const auto& r : rows) md += r + "\n";
    std::printf("\n## Scenario RSS profile\n%s", md.c_str());
    if (const char* out = std::getenv("TACTICS_PROFILE_OUT")) std::ofstream(out) << md;
  }

  if (!passResults.Write(resultsJson)) {
    std::fprintf(stderr, "could not write %s\n", resultsJson.c_str());
    return 1;
  }
  if (scenarioFailures == 0) {
    std::printf("All %zu scenario(s) passed.\n", files.size());
    return 0;
  }
  std::fprintf(stderr, "%d of %zu scenario(s) failed.\n", scenarioFailures, files.size());
  return 1;
}
