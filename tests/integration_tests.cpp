// "integration" scenario suite: whole-app flows against a real tbgwaf server
// (the test-control build, SQLite on a temp file, localhost).
//
//   tactics_integration_tests [--server tbgwaf_server_testctl] [--dir tests/integration]
//                             [--list] [--only NAME] [--shard i/N] [--timings]
//
// Each tests/integration/*.yaml scenario scripts one or more headless "apps"
// (alice, bob, ...). An app is what the browser client is without the GL:
// the menu flow (flow/app_flow.yaml via the generated AppFlow.h), the device
// token and last-game memory (localStorage), net::GamesClient for "My games"
// and net::RemoteClient over a native WebSocket for the match. `click` presses
// a menu button by the label DrawMenu draws (ui/MenuButtons.h), so scenarios
// walk Splash -> (Game Mode -> Map Select -> Opponent -> Online) / My games / Continue the way a player
// does. The server can be restarted or killed mid-scenario; its SQLite file
// survives. See tests/integration/README.md for the step vocabulary.
//
// The runner itself lives in tests/net/IntegrationRunner.* (shared with
// tactics_integration_visual, which films the same scenarios per app).
//
// Sharding mirrors the other suites (index % N over the scenario names), so
// CI derives the shard count from --list (scripts/ci_matrix.py).

#include <signal.h>

#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

#include "IntegrationRunner.h"

namespace fs = std::filesystem;
using namespace tactics::testing;

int main(int argc, char** argv) {
  std::string server = (fs::absolute(fs::path(argv[0])).parent_path() / "tbgwaf_server_testctl").string();
  std::string dir = "tests/integration";
  std::string only;
  int shardIndex = 0, shardCount = 1;
  bool list = false, timings = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--server" && i + 1 < argc) server = argv[++i];
    else if (arg == "--dir" && i + 1 < argc) dir = argv[++i];
    else if (arg == "--only" && i + 1 < argc) only = argv[++i];
    else if (arg == "--list") list = true;
    else if (arg == "--timings") timings = true;
    else if (arg == "--shard" && i + 1 < argc) {
      if (std::sscanf(argv[++i], "%d/%d", &shardIndex, &shardCount) != 2 || shardCount < 1 ||
          shardIndex < 0 || shardIndex >= shardCount) {
        std::fprintf(stderr, "bad --shard (want i/N, 0 <= i < N)\n");
        return 2;
      }
    } else {
      std::fprintf(stderr,
                   "usage: %s [--server BIN] [--dir DIR] [--list] [--only NAME] [--shard i/N] "
                   "[--timings]\n", argv[0]);
      return 2;
    }
  }
  std::vector<fs::path> files;
  for (const std::string& f : integration::ListScenarios(dir)) files.push_back(f);
  if (files.empty()) {
    std::fprintf(stderr, "no integration scenarios under %s\n", dir.c_str());
    return 2;
  }
  if (list) {
    for (const auto& f : files) std::printf("%s\n", f.stem().string().c_str());
    return 0;
  }
  signal(SIGPIPE, SIG_IGN);
  int failed = 0, ran = 0;
  for (size_t i = 0; i < files.size(); ++i) {
    const std::string name = files[i].stem().string();
    if (!only.empty() && only != name) continue;
    if (static_cast<int>(i % static_cast<size_t>(shardCount)) != shardIndex) continue;
    ++ran;
    const int64_t start = NowMs();
    std::vector<std::string> failures;
    {
      integration::Runner runner(server, files[i].string());
      runner.Run(&failures);
    }
    if (failures.empty()) {
      std::printf("PASS %s", name.c_str());
    } else {
      ++failed;
      std::printf("FAIL %s", name.c_str());
    }
    if (timings) std::printf(" (%.1fs)", static_cast<double>(NowMs() - start) / 1000.0);
    std::printf("\n");
    for (const std::string& f : failures) std::fprintf(stderr, "  %s\n", f.c_str());
  }
  if (ran == 0) {
    std::fprintf(stderr, "no scenario matched\n");
    return 2;
  }
  if (failed) {
    std::fprintf(stderr, "%d of %d integration scenario(s) failed.\n", failed, ran);
    return 1;
  }
  std::printf("All %d integration scenario(s) passed.\n", ran);
  return 0;
}
