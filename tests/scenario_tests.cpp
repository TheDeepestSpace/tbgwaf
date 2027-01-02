// Runs every YAML gameplay scenario under tests/scenarios/ (or a directory
// passed as argv[1]) through the cheap/logic-only mode described in
// issue #14: load scenario, replay its scripted actions through the same
// GameLogic click/choose API a player uses, and check state-only assertions
// (no rendering). See tests/scenario/Scenario.h for the file format.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdint>
#include <cstdlib>
#include <exception>
#include <fstream>
#include <filesystem>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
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
           return tag == "destruction" || tag == "collapse";
         }) != scenario.tags.end();
}

bool UsesTimeline(const tactics::scenario::Scenario& scenario) {
  using K = tactics::scenario::ScenarioAction::Kind;
  return std::any_of(scenario.steps.begin(), scenario.steps.end(), [](const auto& st) {
    return st.action && (st.action->kind == K::TimelineSeek || st.action->kind == K::TimelinePlay ||
                         st.action->kind == K::TimelinePause);
  });
}

// Issue #565: replays in scenario *videos* must look like the live app.
// Re-runs a timeline scenario with the visual runner's video hooks and checks
// every recorded frame: a timeline_play segment is exactly `seconds` of app
// frames advancing the replay clock by seconds x speed (or ends exactly on
// its until_tick), a playing replay never repeats a frozen frame, and no
// frame (incl. camera glides) shows anything but the replayed moment while a
// replay is on screen.
std::vector<std::string> CheckReplayVideo(const tactics::scenario::Scenario& scenario) {
  using tactics::scenario::ScenarioAction;
  constexpr int kFps = 30;  // tests/visual/visual_main.cpp kVideoFps
  constexpr float kStep = 1.0f / kFps;
  struct Frame {
    bool active = false, playing = false, showsReplay = false;
    float time = 0.0f, speed = 1.0f;
    size_t index = 0;
  };
  const tactics::TurnTimeline* timeline = nullptr;
  const tactics::TimelinePlayback* playback = nullptr;
  std::vector<Frame> frames;
  std::vector<size_t> segmentEnds;  // frames.size() after each completed action
  auto Record = [&](const tactics::GameLogic& g) {
    Frame f;
    f.active = playback->Active();
    f.playing = playback->Playing();
    f.showsReplay = f.active && &g == &playback->Game();
    f.time = playback->Time();
    f.speed = playback->Speed();
    f.index = playback->FrameIndex();
    frames.push_back(f);
  };
  // Both live inside RunScenario: snapshot what the checks need as it runs.
  std::vector<size_t> tickFrames;
  std::vector<float> startTimes;  // Replay clock right after each action (index 0 = initial).
  tactics::scenario::PlaybackHooks hooks;
  hooks.tickSeconds = kStep;
  hooks.holdFramesAfterAction = 15;  // kHoldFrames
  hooks.onTimeline = [&](const tactics::TurnTimeline& t, const tactics::TimelinePlayback& p) {
    timeline = &t;
    playback = &p;
  };
  hooks.onFrame = Record;
  hooks.onCamera = [&](const tactics::GameLogic& g, const ScenarioAction&) { Record(g); };
  hooks.onActionComplete = [&](const tactics::GameLogic&, int) {
    segmentEnds.push_back(frames.size());
    // A play from the live view starts at the Start tick.
    startTimes.push_back(playback->Active() ? playback->Time() : 0.0f);
    tickFrames.clear();
    for (const auto& t : timeline->Ticks()) tickFrames.push_back(t.frame);
  };
  const auto result = tactics::scenario::RunScenario(scenario, hooks);
  std::vector<std::string> failures;
  if (!result.Passed()) failures.push_back("video-mode run failed: " + result.failures.front());

  std::vector<const ScenarioAction*> actions;
  for (const auto& st : scenario.steps) {
    if (st.action) actions.push_back(&*st.action);
  }
  for (size_t a = 0; a < actions.size() && a + 1 < segmentEnds.size(); ++a) {
    const ScenarioAction& action = *actions[a];
    const size_t begin = segmentEnds[a], end = segmentEnds[a + 1];
    const std::string where = "video segment of action " + std::to_string(a + 1) + ": ";
    for (size_t i = begin; i < end; ++i) {
      if (frames[i].active && !frames[i].showsReplay) {
        failures.push_back(where + "frame shows the live game while a replay is on screen");
        break;
      }
      if (i > begin && frames[i].playing && frames[i - 1].playing &&
          frames[i].time <= frames[i - 1].time) {
        failures.push_back(where + "a playing replay repeats a frozen frame (stall)");
        break;
      }
    }
    if (action.kind != ScenarioAction::Kind::TimelinePlay || end == begin) continue;
    const float startTime = startTimes[a];
    const float speed = frames[begin].speed;
    const bool finished = !frames[end - 1].playing;
    if (action.playUntilTick) {
      const size_t stop = tickFrames[*action.playUntilTick];
      for (size_t i = begin; i < end; ++i) {
        if (frames[i].index > stop) {
          failures.push_back(where + "until_tick shows frames past its tick");
          break;
        }
      }
      if (frames[end - 1].index != stop || frames[end - 1].playing) {
        failures.push_back(where + "until_tick did not pause on its tick");
      }
      continue;
    }
    const int expected = static_cast<int>(std::ceil(action.playSeconds / kStep - 1e-3f));
    for (size_t i = begin; i < end; ++i) {
      if (frames[i].time < startTime - 1e-4f ||
          frames[i].time > startTime + expected * kStep * speed + 1e-3f) {
        failures.push_back(where + "frame outside the played range");
        break;
      }
    }
    // One frame per app frame of play; a play that ran into the live end
    // paused there and is then held like any pause.
    const int holds = finished ? hooks.holdFramesAfterAction : 0;
    if (static_cast<int>(end - begin) != expected + holds) {
      failures.push_back(where + "expected " + std::to_string(expected + holds) + " frames for " +
                         std::to_string(action.playSeconds) + " s, got " +
                         std::to_string(end - begin));
    }
    const float advanced = frames[end - 1].time - startTime;
    if (!finished && std::abs(advanced - expected * kStep * speed) > 1e-3f) {
      failures.push_back(where + "replay advanced " + std::to_string(advanced) + " s, expected " +
                         std::to_string(expected * kStep * speed));
    }
  }
  return failures;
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
    if (UsesTimeline(scenario)) {
      for (auto& msg : CheckReplayVideo(scenario)) determinism.failures.push_back(msg);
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
