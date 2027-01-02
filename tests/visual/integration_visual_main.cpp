// Filmed integration scenarios: runs tests/integration/*.yaml exactly as
// tactics_integration_tests does (same Runner, same server), but renders
// every app ("actor": alice, bob, ...) the way the browser client would draw
// it -- the menu screens through ui::DrawMenu, the match through the
// SceneRenderer pane + the app's whole pane HUD (ui::DrawPaneHud: trackers,
// Round panel, squad cards, turn timeline, rotation dome, net status line,
// Leave room) -- and records one WebM per actor. All actors'
// videos share one clock (a frame is emitted for every actor at once), so
// the review page can play them in sync whatever the cast size.
//
//   tactics_integration_visual --server BIN --out DIR [--dir tests/integration]
//                              [--only NAME] [--shard i/N] [--size WxH]
//                              [--strict] [--no-video] [--goldens-dir DIR] [--update-baselines]
//                              [--pixel-threshold N] [--max-diff-fraction F]
//
// A `screenshot: {app, name}` step compares that app's picture against
// <goldens-dir>/<scenario>/<name>.png (pixelmatch-style: a pixel differs when
// a channel moves by more than the threshold; the step fails past the diff
// budget). --update-baselines rewrites the goldens instead. Failures leave
// <out>/<scenario>/screenshots/<name>.{actual,diff}.png.
//
// Per scenario, DIR/<stem>/ gets <actor>.webm and timeline.json: the steps
// (sidebar text, the actors involved, frame span, wall time, pass/fail),
// and per-frame samples -- each actor's 3D scene and GUI render times (frames whose picture
// did not change reuse the last one and carry no sample), its cumulative
// WebSocket payload bytes in/out, and the RSS of this process (all actors)
// and of the server. scripts/generate_integration_review_page.py turns the
// directory into the review page.
//
// Exit status: 0 when every selected scenario was filmed (a scenario that
// fails its checks is still filmed, and marked failed in timeline.json), 1 on a
// recording error or, with --strict, when any scenario failed. timeline.json's
// "passed" is exactly the --strict verdict (no failures, recording errors
// included); the review page reads it as is (scripts/generate_integration_review_page.py).

#include <SDL.h>
#include <GLES3/gl3.h>
#include <backends/imgui_impl_opengl3.h>
#include <imgui.h>
#include <imgui_internal.h>
#include <signal.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "IntegrationRunner.h"
#include "game/TurnTimeline.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "net/GamesClient.h"
#include "ui/GameThumbnail.h"
#include "ui/Hud.h"
#include "ui/PaneHud.h"
#include "ui/Menu.h"
#include "visual/ImageUtil.h"

namespace fs = std::filesystem;
using namespace tactics::testing::integration;
using tactics::GameLogic;
using tactics::InputMode;
using tactics::Team;
using tactics::TeamVisibility;
using visual::Image;

namespace {

constexpr int kFps = 30;
constexpr int kHoldFrames = 18;      // After every step (0.6 s).
constexpr int kClickFrames = 12;     // Cursor closing in on a click target.
constexpr int kTypeFramesPerChar = 2;

// Categorical actor colors (validated for the review page's dark surface);
// the same order the page uses, by order of appearance.
constexpr unsigned kActorColors[] = {0x338ced, 0xe76624, 0x00a888, 0xd28e05,
                                     0xe24d8b, 0x0aac23, 0x9887ef, 0xeb6263};

struct Options {
  std::string server;
  std::string dir = "tests/integration";
  fs::path out = "integration_out";
  std::string only;
  int shardIndex = 0, shardCount = 1;
  int width = 960, height = 540;
  bool video = true;
  bool strict = false;  // Exit 1 when a scenario fails its checks (the ctest gate).
  fs::path goldensDir = "tests/integration_goldens";
  bool updateBaselines = false;
  int pixelThreshold = 6;           // Max per-channel delta still "the same".
  double maxDiffFraction = 0.0002;  // Max differing-pixel fraction (0.02%).
};

// Same encoder settings as the gameplay scenario videos (browser-playable VP9).
class VideoEncoder {
 public:
  bool Open(const fs::path& path, int width, int height, bool enabled = true) {
    disabled_ = !enabled;
    if (disabled_) return true;
    fs::create_directories(path.parent_path());
    char cmd[1024];
    std::snprintf(cmd, sizeof(cmd),
                  "ffmpeg -loglevel error -y -f rawvideo -pixel_format rgb24 "
                  "-video_size %dx%d -framerate %d -i - -c:v libvpx-vp9 -b:v 0 "
                  "-crf 34 -deadline realtime -cpu-used 6 -row-mt 1 "
                  "-pix_fmt yuv420p \"%s\"",
                  width, height, kFps, path.string().c_str());
    pipe_ = popen(cmd, "w");
    bytes_ = static_cast<size_t>(width) * height * 3;
    return pipe_ != nullptr;
  }
  bool Write(const Image& frame) {
    if (disabled_) return true;
    if (!pipe_ || frame.rgb.size() != bytes_) return false;
    return std::fwrite(frame.rgb.data(), 1, bytes_, pipe_) == bytes_;
  }
  bool Close() {
    if (!pipe_) return true;
    const int status = pclose(pipe_);
    pipe_ = nullptr;
    return status == 0;
  }
  ~VideoEncoder() { Close(); }

 private:
  FILE* pipe_ = nullptr;
  size_t bytes_ = 0;
  bool disabled_ = false;
};

double RssMiB(pid_t pid) {
  char path[64];
  if (pid < 0) std::snprintf(path, sizeof(path), "/proc/self/statm");
  else std::snprintf(path, sizeof(path), "/proc/%d/statm", static_cast<int>(pid));
  FILE* f = std::fopen(path, "r");
  if (!f) return -1.0;
  long pages = 0, rss = 0;
  const bool ok = std::fscanf(f, "%ld %ld", &pages, &rss) == 2;
  std::fclose(f);
  if (!ok) return -1.0;
  return static_cast<double>(rss) * static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
}

std::string JsonString(const std::string& s) {
  std::string out = "\"";
  for (const char c : s) {
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\t': out += "\\t"; break;
      default:
        if (static_cast<unsigned char>(c) < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof buf, "\\u%04x", c);
          out += buf;
        } else {
          out += c;
        }
    }
  }
  return out + "\"";
}

// ---- CPU-drawn click marker (a ring closing in on the target plus an
// arrow cursor), painted onto a cached frame so a click never re-renders
// the 3D scene. ----

void Blend(Image& img, int x, int y, unsigned rgb, float a) {
  if (x < 0 || y < 0 || x >= img.width || y >= img.height || a <= 0.0f) return;
  unsigned char* p = img.rgb.data() + (static_cast<size_t>(y) * img.width + x) * 3;
  const float c[3] = {static_cast<float>((rgb >> 16) & 255), static_cast<float>((rgb >> 8) & 255),
                      static_cast<float>(rgb & 255)};
  for (int i = 0; i < 3; ++i) p[i] = static_cast<unsigned char>(p[i] + (c[i] - p[i]) * std::min(a, 1.0f));
}

void Ring(Image& img, float cx, float cy, float r, float width, unsigned rgb, float alpha) {
  const int x0 = static_cast<int>(cx - r - width), x1 = static_cast<int>(cx + r + width);
  const int y0 = static_cast<int>(cy - r - width), y1 = static_cast<int>(cy + r + width);
  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      const float d = std::hypot(x + 0.5f - cx, y + 0.5f - cy);
      const float cover = std::clamp(width * 0.5f + 0.5f - std::fabs(d - r), 0.0f, 1.0f);
      Blend(img, x, y, rgb, cover * alpha);
    }
  }
}

void Disc(Image& img, float cx, float cy, float r, unsigned rgb) {
  for (int y = static_cast<int>(cy - r - 1); y <= static_cast<int>(cy + r + 1); ++y) {
    for (int x = static_cast<int>(cx - r - 1); x <= static_cast<int>(cx + r + 1); ++x) {
      const float d = std::hypot(x + 0.5f - cx, y + 0.5f - cy);
      Blend(img, x, y, rgb, std::clamp(r + 0.5f - d, 0.0f, 1.0f));
    }
  }
}

void Triangle(Image& img, const float (&p)[3][2], unsigned rgb, float grow) {
  float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
  for (const auto& v : p) {
    minX = std::min(minX, v[0]); maxX = std::max(maxX, v[0]);
    minY = std::min(minY, v[1]); maxY = std::max(maxY, v[1]);
  }
  auto edge = [](const float* a, const float* b, float x, float y) {
    const float ex = b[0] - a[0], ey = b[1] - a[1];
    return ((x - a[0]) * ey - (y - a[1]) * ex) / std::max(1e-3f, std::hypot(ex, ey));
  };
  const float sign = edge(p[0], p[1], p[2][0], p[2][1]) > 0 ? 1.0f : -1.0f;
  for (int y = static_cast<int>(minY - grow - 1); y <= static_cast<int>(maxY + grow + 1); ++y) {
    for (int x = static_cast<int>(minX - grow - 1); x <= static_cast<int>(maxX + grow + 1); ++x) {
      const float px = x + 0.5f, py = y + 0.5f;
      const float d = std::min({sign * edge(p[0], p[1], px, py), sign * edge(p[1], p[2], px, py),
                                sign * edge(p[2], p[0], px, py)});
      Blend(img, x, y, rgb, std::clamp(d + grow + 0.5f, 0.0f, 1.0f));
    }
  }
}

void DrawMarker(Image& img, float x, float y, float progress) {
  const float r = 18.0f + 60.0f * (1.0f - progress);
  const float alpha = (140.0f + 115.0f * progress) / 255.0f;
  Ring(img, x, y, r, 9.0f, 0x000000, alpha);
  Ring(img, x, y, r, 5.0f, 0xffdc28, alpha);
  Disc(img, x, y, 7.0f, 0x000000);
  Disc(img, x, y, 5.0f, 0xffdc28);
  const float tri[3][2] = {{x, y}, {x + 20.0f, y + 36.0f}, {x + 36.0f, y + 24.0f}};
  Triangle(img, tri, 0x000000, 2.0f);
  Triangle(img, tri, 0xffffff, 0.0f);
}

ImU32 ActorColor(int index, int alpha = 255) {
  const unsigned c = kActorColors[index % (sizeof kActorColors / sizeof kActorColors[0])];
  return IM_COL32((c >> 16) & 255, (c >> 8) & 255, c & 255, alpha);
}

struct Actor {
  App* app = nullptr;  // Owned by the Runner: not valid in Recorder::Finish.
  std::string name;
  int index = 0;
  VideoEncoder encoder;
  Image cached;
  bool dirty = true;
  gfx::OrbitCamera camera;
  std::string cameraKey;  // Game id + map size the camera was fitted to.
  // Screenshots use their own camera, fitted when the match is first
  // screenshotted: video mode renders (and fits) earlier than --no-video, and
  // the goldens must not depend on the mode.
  gfx::OrbitCamera shotCamera;
  std::string shotCameraKey;
  std::optional<std::string> typing;  // Room code being typed (shown in the box).
  bool notOpen = false;  // Renders the "app not open yet" card.
  // My games card thumbnails (GL textures), one per list row, re-rendered
  // when the row's id / round / finished flag changes.
  tactics::ui::ThumbnailCache thumbs;
  // Squad screen: the figure preview (as the app renders it), the squad it
  // shows, and the figure whose dropdown is drawn open during a `squad` pick.
  GLuint squadPreview = 0;
  std::string squadPreviewKey;
  int openFigure = -1;
  ui::HudLayout hud;
  ui::SquadPanelLayout squad;
  tactics::ui::MenuLayout menu;
  // The turn-timeline strip's history, recorded from the app's game like the
  // app's own (src/main.cpp); never played back (view only).
  tactics::TurnTimeline timeline;
  tactics::TimelinePlayback playback;
  std::string timelineKey;  // Game id the timeline records.
  // First in-match frame whose HUD lacked a panel the app draws (issue #540).
  std::string missingPanel;
  // Per-frame samples (index = global frame).
  // -1: frame reused (picture unchanged), or no 3D scene on screen (gameMs).
  std::vector<double> guiMs;   // ImGui menus/HUD draw time.
  std::vector<double> gameMs;  // 3D scene render time.
  double lastGuiMs = -1.0, lastGameMs = -1.0;  // Set by Render().
  std::vector<uint64_t> bytesIn, bytesOut;
};

struct StepRecord {
  StepText text;
  int startFrame = 0, endFrame = 0;
  double wallMs = 0.0;
  bool ok = true;
};

class Recorder : public RunnerHooks {
 public:
  Recorder(gfx::SceneRenderer& renderer, const Options& options, fs::path dir)
      : renderer_(renderer), options_(options), dir_(std::move(dir)) {
    debug_.disableTrees = true;  // Same trade-off as the gameplay scenario videos.
    debug_.coverView = false;
    debug_.thermal = true;
    debug_.distantCity = true;  // As in the app: the city past the round map's edge.
    debug_.nprSettings = gfx::DefaultAppNprSettings();
  }

  void SetRunner(Runner* runner) { runner_ = runner; }

  // Rounds play back in real time: one video frame per 1/kFps of game time.
  float PlaybackTick() const override { return 1.0f / kFps; }

  void OnAppAdded(App& a) override {
    auto actor = std::make_unique<Actor>();
    actor->app = &a;
    actor->name = a.name;
    actor->index = static_cast<int>(actors_.size());
    if (!actor->encoder.Open(dir_ / (a.name + ".webm"), options_.width, options_.height, options_.video)) {
      ok_ = false;
      std::fprintf(stderr, "could not start ffmpeg for %s\n", a.name.c_str());
    }
    // Pad up to the shared clock: an actor that joins late shows a
    // "not open yet" card until then.
    Image blank;
    if (frames_ > 0) {
      actor->notOpen = true;
      Render(*actor);
      actor->notOpen = false;
      blank = visual::CaptureFramebuffer(options_.width, options_.height);
    }
    for (int f = 0; f < frames_; ++f) {
      if (!actor->encoder.Write(blank)) ok_ = false;
      actor->guiMs.push_back(-1.0);
      actor->gameMs.push_back(-1.0);
      actor->bytesIn.push_back(0);
      actor->bytesOut.push_back(0);
    }
    actors_.push_back(std::move(actor));
  }

  void OnStepBegin(int, const YAML::Node& step) override {
    StepRecord r;
    r.text = DescribeStep(step);
    r.startFrame = frames_;
    steps_.push_back(r);
    stepBegan_ = tactics::testing::NowMs();
    // A "server" step has no on-screen trigger: hold a beat so the sidebar
    // entry gets a visible slice before its effects land.
    MarkAllDirty();
    if (step.IsMap() && step.size() == 1 && step.begin()->first.as<std::string>() == "server") {
      Emit(kHoldFrames / 2);
    }
  }

  void OnStepEnd(int, const YAML::Node&, bool ok) override {
    MarkAllDirty();
    Emit(kHoldFrames);
    StepRecord& r = steps_.back();
    r.endFrame = frames_;
    r.ok = ok;
    r.wallMs = static_cast<double>(tactics::testing::NowMs() - stepBegan_);
  }

  void OnMenuClick(App& a, const std::string& label, int row) override {
    Actor* actor = Find(a);
    if (!actor) return;
    actor->dirty = true;
    Emit(1);  // Lays the menu out (and shows it) before the cursor moves in.
    const bool logButton = label == "Download log" || label == "Log";
    if (logButton) LayOut(*actor);
    if (const auto* b = actor->menu.Find(label, std::max(row, 0))) {
      Click(*actor, b->x, b->y);
    } else if (logButton) {
      NotDrawn(*actor, label);  // The app would have nothing to press.
    }
    actor->dirty = true;
  }

  void OnTypeRoomCode(App& a, const std::string& code) override {
    Actor* actor = Find(a);
    if (!actor) return;
    for (size_t n = 1; n <= code.size(); ++n) {
      actor->typing = code.substr(0, n);
      actor->dirty = true;
      Emit(kTypeFramesPerChar);
    }
    actor->typing.reset();
    actor->dirty = true;
  }

  void OnUnitClick(App& a, int unitId) override {
    Actor* actor = Find(a);
    if (!actor) return;
    if (const tactics::Unit* u = a.game.FindUnit(unitId)) ClickWorld(*actor, u->position);
  }

  void OnGroundClick(App& a, const glm::vec3& point) override {
    if (Actor* actor = Find(a)) ClickWorld(*actor, point);
  }

  void OnHudClick(App& a, const char* label) override {
    Actor* actor = Find(a);
    if (!actor) return;
    actor->dirty = true;
    Emit(1);
    if (std::string(label) == "Download log") LayOut(*actor);
    if (const glm::vec2* p = actor->hud.FindButton(label)) {
      Click(*actor, p->x, p->y);
    } else if (const auto p = SquadOrderButton(*actor, label)) {
      Click(*actor, p->x, p->y);  // The selected figure's squad card.
    } else if (std::string(label) == "Download log") {
      NotDrawn(*actor, label);
    }
    actor->dirty = true;
  }

  // Without video, Emit skips rendering, so the layouts are stale: draw the
  // actor's screen once so a press can be checked against what it shows.
  void LayOut(Actor& actor) {
    if (options_.video) return;
    Render(actor);
    actor.dirty = true;
  }

  // A press the runner is about to apply on a button this frame did not draw.
  void NotDrawn(Actor& actor, const std::string& label) {
    if (!actor.missingPanel.empty()) return;
    actor.missingPanel = "frame " + std::to_string(frames_) + ": " + actor.name + " pressed \"" +
                         label + "\", which its screen does not show";
    std::fprintf(stderr, "%s\n", actor.missingPanel.c_str());
  }

  bool OnScreenshot(App& a, const std::string& name, std::string* why) override {
    Actor* actor = Find(a);
    if (!actor) {
      *why = "screenshot: " + a.name + " is not on screen";
      return false;
    }
    actor->dirty = true;
    ObserveTimeline(*actor, 0.0f);
    std::swap(actor->camera, actor->shotCamera);
    std::swap(actor->cameraKey, actor->shotCameraKey);
    // Trackers / card frames on a pinned clock: goldens must not depend on
    // how many frames were filmed before (video vs --no-video).
    pinnedClock_ = true;
    Render(*actor);
    pinnedClock_ = false;
    std::swap(actor->camera, actor->shotCamera);
    std::swap(actor->cameraKey, actor->shotCameraKey);
    const Image actual = visual::CaptureFramebuffer(options_.width, options_.height);
    actor->dirty = true;
    const fs::path golden = options_.goldensDir / dir_.filename() / (name + ".png");
    if (options_.updateBaselines) {
      if (!visual::SavePng(golden, actual)) {
        *why = "screenshot " + name + ": cannot write " + golden.string();
        return false;
      }
      return true;
    }
    const fs::path shots = dir_ / "screenshots";
    Image expected;
    if (!visual::LoadPng(golden, &expected)) {
      visual::SavePng(shots / (name + ".actual.png"), actual);
      *why = "screenshot " + name + ": no golden at " + golden.string() +
             " (run scripts/update_golden_baselines.sh)";
      return false;
    }
    const visual::DiffResult diff = visual::DiffImages(expected, actual, options_.pixelThreshold);
    if (diff.sizeMismatch || diff.Fraction() > options_.maxDiffFraction) {
      visual::SavePng(shots / (name + ".actual.png"), actual);
      if (!diff.sizeMismatch) visual::SavePng(shots / (name + ".diff.png"), diff.diffImage);
      char msg[320];
      if (diff.sizeMismatch) {
        std::snprintf(msg, sizeof msg, "screenshot %s: size differs from golden", name.c_str());
      } else {
        std::snprintf(msg, sizeof msg,
                      "screenshot %s: %lld px (%.4f%%) differ from golden, budget %.4f%%",
                      name.c_str(), diff.differingPixels, diff.Fraction() * 100.0,
                      options_.maxDiffFraction * 100.0);
      }
      *why = msg;
      return false;
    }
    return true;
  }

  // A gun pick: the cursor opens the figure's dropdown, then moves to the gun.
  void OnSquadPick(App& a, int figure, tactics::WeaponType weapon) override {
    Actor* actor = Find(a);
    if (!actor) return;
    actor->dirty = true;
    Emit(1);  // Lays the screen out before the cursor moves in.
    const std::string combo = "Figure " + std::to_string(figure + 1);
    if (const auto* b = actor->menu.Find(combo)) Click(*actor, b->x, b->y);
    actor->openFigure = figure;
    actor->dirty = true;
    Emit(1);  // The dropdown opens.
    if (const auto* e = actor->menu.Find(tactics::WeaponLabel(weapon))) Click(*actor, e->x, e->y);
    actor->openFigure = -1;
    actor->dirty = true;
  }

  // The pick is queued, not yet acknowledged: the new gun and "Saving...".
  void OnSquadChanged(App& a) override {
    Actor* actor = Find(a);
    if (!actor) return;
    actor->dirty = true;
    Emit(kHoldFrames / 2);
  }

  bool CheckSquadShown(App& a, std::string* why) override {
    Actor* actor = Find(a);
    if (!actor) {
      *why = "the Squad screen is not on screen";
      return false;
    }
    Render(*actor);  // The screen as drawn now (also refreshes actor->menu).
    actor->dirty = true;
    if (!actor->menu.Find("Figure 1")) {
      *why = "the Squad screen still shows \"Loading...\" (no gun dropdowns drawn)";
      return false;
    }
    return true;
  }

  void OnPlaybackTick() override {
    for (auto& actor : actors_) {
      if (actor->app->remote && actor->app->screen == flow::State::Gameplay) actor->dirty = true;
    }
    Emit(1);
  }

  // Closes the videos and writes timeline.json.
  // `failures` is the scenario's verdict (passed iff empty), the one rule shared
  // with integration_tests, --strict and the review page. A recording error is
  // appended to it, so the page never shows "pass" for a job that exits 1.
  bool Finish(const std::string& name, const std::string& description,
              std::vector<std::string>* failures_out) {
    for (auto& actor : actors_) {
      if (!actor->encoder.Close()) ok_ = false;
      if (!actor->missingPanel.empty()) failures_out->push_back(actor->missingPanel);
      if (actor->squadPreview) glDeleteTextures(1, &actor->squadPreview);
      actor->squadPreview = 0;
    }
    if (!ok_) failures_out->push_back("recording error: a video could not be encoded");
    const std::vector<std::string>& failures = *failures_out;
    if (!steps_.empty() && steps_.back().endFrame < steps_.back().startFrame) {
      steps_.back().endFrame = frames_;
    }
    FILE* f = std::fopen((dir_ / "timeline.json").string().c_str(), "w");
    if (!f) return false;
    std::fprintf(f, "{\"name\": %s, \"description\": %s, \"fps\": %d, \"width\": %d, \"height\": %d,\n",
                 JsonString(name).c_str(), JsonString(description).c_str(), kFps, options_.width,
                 options_.height);
    std::fprintf(f, " \"passed\": %s, \"failures\": [", failures.empty() ? "true" : "false");
    for (size_t i = 0; i < failures.size(); ++i) {
      std::fprintf(f, "%s%s", i ? ", " : "", JsonString(failures[i]).c_str());
    }
    std::fprintf(f, "],\n \"frames\": %d,\n \"steps\": [\n", frames_);
    for (size_t i = 0; i < steps_.size(); ++i) {
      const StepRecord& s = steps_[i];
      std::fprintf(f, "  {\"kind\": %s, \"text\": %s, \"actors\": [", JsonString(s.text.kind).c_str(),
                   JsonString(s.text.text).c_str());
      for (size_t j = 0; j < s.text.apps.size(); ++j) {
        std::fprintf(f, "%s%s", j ? ", " : "", JsonString(s.text.apps[j]).c_str());
      }
      std::fprintf(f, "], \"start\": %d, \"end\": %d, \"wall_ms\": %.0f, \"ok\": %s}%s\n",
                   s.startFrame, s.endFrame, s.wallMs, s.ok ? "true" : "false",
                   i + 1 < steps_.size() ? "," : "");
    }
    std::fprintf(f, " ],\n \"client_mib\": [");
    for (size_t i = 0; i < clientMiB_.size(); ++i) std::fprintf(f, "%s%.1f", i ? "," : "", clientMiB_[i]);
    std::fprintf(f, "],\n \"server_mib\": [");
    for (size_t i = 0; i < serverMiB_.size(); ++i) std::fprintf(f, "%s%.1f", i ? "," : "", serverMiB_[i]);
    std::fprintf(f, "],\n \"actors\": [\n");
    for (size_t i = 0; i < actors_.size(); ++i) {
      const Actor& a = *actors_[i];
      std::fprintf(f, "  {\"name\": %s, \"video\": %s", JsonString(a.name).c_str(),
                   JsonString(a.name + ".webm").c_str());
      for (const auto& [key, series] : {std::pair<const char*, const std::vector<double>*>{"gui_ms", &a.guiMs},
                                        {"game_ms", &a.gameMs}}) {
        std::fprintf(f, ", \"%s\": [", key);
        for (size_t k = 0; k < series->size(); ++k) {
          if ((*series)[k] < 0) std::fprintf(f, "%snull", k ? "," : "");
          else std::fprintf(f, "%s%.1f", k ? "," : "", (*series)[k]);
        }
        std::fprintf(f, "]");
      }
      std::fprintf(f, ", \"bytes_in\": [");
      for (size_t k = 0; k < a.bytesIn.size(); ++k) {
        std::fprintf(f, "%s%llu", k ? "," : "", static_cast<unsigned long long>(a.bytesIn[k]));
      }
      std::fprintf(f, "], \"bytes_out\": [");
      for (size_t k = 0; k < a.bytesOut.size(); ++k) {
        std::fprintf(f, "%s%llu", k ? "," : "", static_cast<unsigned long long>(a.bytesOut[k]));
      }
      std::fprintf(f, "]}%s\n", i + 1 < actors_.size() ? "," : "");
    }
    std::fprintf(f, " ]}\n");
    const bool wrote = std::fclose(f) == 0;
    return ok_ && wrote;
  }

  int frames() const { return frames_; }

 private:
  Actor* Find(const App& a) {
    for (auto& actor : actors_) {
      if (actor->app == &a) return actor.get();
    }
    return nullptr;
  }
  void MarkAllDirty() {
    for (auto& actor : actors_) actor->dirty = true;
  }

  // Records the app's turn history for the timeline strip, as the app does
  // every frame (TurnTimeline::Observe); restarts it for a different game.
  void ObserveTimeline(Actor& actor, float dt) {
    App& a = *actor.app;
    if (!a.remote || a.screen != flow::State::Gameplay || a.game.GetScene().units.empty()) return;
    if (a.remote->game_id() != actor.timelineKey) {
      actor.timelineKey = a.remote->game_id();
      actor.timeline.Reset(a.game);
      actor.playback.Reset();
      return;
    }
    if (actor.timeline.Observe(a.game, dt)) actor.playback.Reset();
  }

  // Center of `label`'s order button on the selected figure's squad card.
  std::optional<glm::vec2> SquadOrderButton(const Actor& actor, const std::string& label) {
    using Kind = ui::SquadCardAction::Kind;
    std::optional<Kind> kind;
    if (label == "Move") kind = Kind::Move;
    else if (label == "Shoot") kind = Kind::Shoot;
    else if (label == "Throw") kind = Kind::Throw;
    else if (label == "Pass") kind = Kind::Pass;
    const auto selected = actor.app->game.SelectedUnitId();
    if (!kind || !selected) return std::nullopt;
    for (const auto& card : actor.squad.cards) {
      if (card.unitId != *selected) continue;
      for (const auto& order : card.orders) {
        if (order.kind == *kind) return (order.min + order.max) * 0.5f;
      }
    }
    return std::nullopt;
  }

  void ClickWorld(Actor& actor, const glm::vec3& world) {
    actor.dirty = true;
    Emit(1);
    const glm::vec2 p = ui::WorldToWindow(world, actor.camera, ui::PaneRect{0, options_.width},
                                          options_.height);
    Click(actor, p.x, p.y);
    actor.dirty = true;
  }

  void Click(Actor& actor, float x, float y) {
    for (int i = 0; i < kClickFrames; ++i) {
      const float progress = std::min(1.0f, static_cast<float>(i + 1) / (kClickFrames * 0.7f));
      Emit(1, &actor, x, y, progress);
    }
  }

  // Emits `count` frames of every actor (re-rendering only the dirty ones);
  // `marked`, if set, gets the click marker at (x, y).
  void Emit(int count, Actor* marked = nullptr, float x = 0, float y = 0, float progress = 0) {
    for (int n = 0; n < count; ++n) {
      for (auto& actor : actors_) {
        ObserveTimeline(*actor, 1.0f / kFps);
        double guiMs = -1.0, gameMs = -1.0;
        // Without video nothing but `screenshot` steps reads a frame: skip the (slow) render.
        if (options_.video && (actor->dirty || actor->cached.rgb.empty())) {
          Render(*actor);
          actor->cached = visual::CaptureFramebuffer(options_.width, options_.height);
          guiMs = actor->lastGuiMs;
          gameMs = actor->lastGameMs;
          actor->dirty = false;
          if (std::getenv("INTEG_VIS_DEBUG")) {  // Per-render timings.
            std::fprintf(stderr, "frame %d %s scene %.0f ms gui %.0f ms\n", frames_,
                         actor->name.c_str(), gameMs, guiMs);
          }
        }
        bool wrote;
        if (actor.get() == marked && options_.video) {
          Image frame = actor->cached;
          DrawMarker(frame, x, y, progress);
          wrote = actor->encoder.Write(frame);
        } else {
          wrote = actor->encoder.Write(actor->cached);
        }
        if (!wrote) ok_ = false;
        actor->guiMs.push_back(guiMs);
        actor->gameMs.push_back(gameMs);
        actor->bytesIn.push_back(actor->app->bytesIn);
        actor->bytesOut.push_back(actor->app->bytesOut);
      }
      if (runner_) runner_->KeepAlive();
      clientMiB_.push_back(RssMiB(-1));
      const pid_t server = runner_ ? runner_->serverPid() : -1;
      serverMiB_.push_back(server > 0 ? RssMiB(server) : 0.0);
      ++frames_;
    }
  }

  void Render(Actor& actor) {
    App& a = *actor.app;
    const int w = options_.width, h = options_.height;
    // The Squad screen, as the app builds it: the squad client's state plus
    // the figure preview (re-rendered when the guns change).
    tactics::ui::SquadMenu squad;
    if (!actor.notOpen && a.screen == flow::State::Squad) {
      squad.squad = a.squad.squad();
      squad.loaded = a.squad.loaded();
      squad.saved = a.squad.saved();
      if (!a.squad.lastError().empty()) squad.status = "Server: " + a.squad.lastError();
      if (squad.loaded) {
        std::string key;
        for (const tactics::FigureLoadout& f : squad.squad.figures) key += std::string(tactics::WeaponId(f.weapon)) + ",";
        if (key != actor.squadPreviewKey || actor.squadPreview == 0) {
          gfx::RenderDebugOptions options = debug_;
          options.stats = nullptr;
          tactics::ui::RenderSquadPreview(renderer_, squad.squad, &actor.squadPreview, options);
          actor.squadPreviewKey = key;
        }
      }
      squad.previewTexture = actor.squadPreview;
      squad.openFigure = actor.openFigure;
    }
    // One ImGui context films every actor: drop another actor's open dropdown.
    if (GImGui->OpenPopupStack.Size > 0) ImGui::ClosePopupToLevel(0, false);
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(0, 0, w, h);
    glClearColor(0.07f, 0.08f, 0.10f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

    const auto nowMs = [] {
      return 1000.0 * static_cast<double>(SDL_GetPerformanceCounter()) /
             static_cast<double>(SDL_GetPerformanceFrequency());
    };
    actor.lastGameMs = -1.0;
    const double sceneStart = nowMs();
    const bool inMatch = !actor.notOpen && a.screen == flow::State::Gameplay && a.remote && a.remote->team() &&
                         !a.remote->resumeLoading() && !a.game.GetScene().units.empty();
    if (inMatch) {
      const GameLogic& game = a.game;
      const Team team = *a.remote->team();
      const std::string key = a.remote->game_id() + "/" +
                              std::to_string(game.GetScene().mapHalfExtent);
      if (key != actor.cameraKey) {
        // Frame the actor's own squad (the whole city would leave the
        // figures a few pixels tall), with room for a round of moves.
        glm::vec3 center(0.0f);
        int n = 0;
        for (const tactics::Unit& u : game.GetScene().units) {
          if (u.team != team) continue;
          center += u.position;
          ++n;
        }
        float extent = game.GetScene().mapHalfExtent;
        actor.camera = gfx::OrbitCamera{};
        if (n > 0) {
          center /= static_cast<float>(n);
          float spread = 0.0f;
          for (const tactics::Unit& u : game.GetScene().units) {
            if (u.team == team) spread = std::max(spread, glm::length(u.position - center));
          }
          extent = std::min(extent, std::max(12.0f, spread + 10.0f));
          actor.camera.target = glm::vec3(center.x, 0.0f, center.z);
        }
        actor.camera.FitToExtent(extent);
        actor.camera.Update(1.0e3f);
        actor.cameraKey = key;
      }
      const bool matchOver = game.Mode() == InputMode::GameOver;
      TeamVisibility visibility;
      if (!matchOver) visibility = game.ComputeVisibility(team);
      gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(game, team);
      overlays.spectatorFov = matchOver;
      renderer_.RenderPane(game, team, !matchOver, visibility, actor.camera, 0, 0, w, h, overlays, 0,
                           debug_);
      glFinish();
      actor.lastGameMs = nowMs() - sceneStart;
    }
    const double guiStart = nowMs();

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(w), static_cast<float>(h));
    io.DeltaTime = 1.0f / kFps;
    // Filled by the in-match draw for the panel check after the frame.
    std::optional<ui::PaneHudInput> hudIn;
    ui::PaneHudPanels drawn;
    TeamVisibility hudVisibility;
    auto draw = [&] {
      actor.hud = ui::HudLayout{};
      actor.squad = ui::SquadPanelLayout{};
      if (actor.notOpen) {
        Banner("The app is not open yet", true);
      } else if (inMatch) {
        using Status = tactics::net::RemoteClient::Status;
        const bool playing = a.remote->status() == Status::Playing;
        const bool planning = a.game.Mode() != InputMode::Executing &&
                              a.game.Mode() != InputMode::GameOver && playing &&
                              !a.remote->CommitLocked();
        ui::NetHudInfo net;
        net.committed = a.remote->CommitLocked();
        net.peerReady = a.remote->peerReady();
        // The app's pane HUD, through the app's own draw path (src/main.cpp):
        // a human, non-spectating remote client, so squad cards on.
        const Team team = *a.remote->team();
        const bool matchOver = a.game.Mode() == InputMode::GameOver;
        if (!matchOver) hudVisibility = a.game.ComputeVisibility(team);
        static const bool kLightPreset = false;  // Dark, as debug_ renders.
        ui::PaneHudInput in;
        in.game = &a.game;
        in.team = team;
        in.planning = planning;
        in.rect = ui::PaneRect{0, w};
        in.windowHeight = h;
        in.camera = &actor.camera;
        in.time = pinnedClock_ ? 0.0 : static_cast<double>(frames_) / kFps;
        in.visibility = matchOver ? nullptr : &hudVisibility;
        in.net = &net;
        in.lightPreset = &kLightPreset;
        in.squadPanel = !a.remote->spectating();
        in.squadForceCollapsed = false;  // No real mouse; ImGui state is shared by actors.
        in.timeline = &actor.timeline;
        in.playback = &actor.playback;
        // As the app's debug-panel defaults leave them (main.cpp).
        in.rotationDome = ui::kRotationDomeDefault;
        in.domeBlackHot = false;  // Dark preset: not black-hot (matches the style push).
        in.paneId = 0;
        in.statusText = a.remote->StatusText();
        // Actors reach a match through the menus (Create / Join / Resume),
        // which is the app's connectedFromMenu.
        in.leaveRoom = true;
        // The match's Download log window (main.cpp: server mode), with the
        // runner's download state; `download_log` clicks its button.
        in.matchLog = ui::MatchLogInfo{tactics::net::MatchLogTrouble(*a.remote), a.logStatus,
                                       a.bundleRequest != nullptr};
        ui::PushThermalHudStyle();
        ui::PaneHudResult result = ui::DrawPaneHud(in);
        ui::PopThermalHudStyle();
        actor.hud = std::move(result.layout);
        actor.squad = std::move(result.squadLayout);
        hudIn = in;
        drawn = result.drawn;
      } else if (a.screen == flow::State::Gameplay && a.remote && a.remote->resumeLoading()) {
        tactics::ui::DrawResumeLoading(w, h, 0, "Resuming...");
      } else if (a.screen == flow::State::Gameplay) {
        // In a match but nothing to draw yet (waiting for the opponent).
        std::string text = a.remote ? a.remote->StatusText() : "Connecting...";
        if (a.remote && !a.remote->room_code().empty()) text += "\nRoom code: " + a.remote->room_code();
        Banner(text, true);
      } else {
        tactics::ui::GamesMenu games;
        games.loaded = a.games.loaded();
        for (const auto& e : a.games.entries()) {
          games.rows.push_back({e.id, tactics::net::GamesClient::Title(e), e.finished});
        }
        if (a.screen == flow::State::MyGames) {
          const auto& entries = a.games.entries();
          actor.thumbs.Prune(a.games, [](unsigned texture) {
            const GLuint id = texture;
            glDeleteTextures(1, &id);
          });
          actor.thumbs.Update(
              entries, 0, static_cast<int>(entries.size()),
              [&](const tactics::net::GamesClient::Entry& entry, unsigned* texture) {
                gfx::RenderDebugOptions options = debug_;
                options.stats = nullptr;
                GLuint id = *texture;
                tactics::ui::RenderGameThumbnail(renderer_, entry, &id, options);
                *texture = id;
                glBindFramebuffer(GL_FRAMEBUFFER, 0);
                glViewport(0, 0, w, h);
              });
          for (auto& row : games.rows) row.thumbnailTexture = actor.thumbs.Texture(row.id);
        }
        tactics::ui::RoomForm room;
        room.fill = actor.typing ? *actor.typing : a.typedCode;
        room.error = a.error;
        uint32_t seed = 1;
        // Online play is available, so the app's menus end in Download log.
        tactics::ui::LogButton log;
        log.status = a.logStatus;
        tactics::ui::DrawMenu(a.screen, w, h, &seed, /*onlineAvailable=*/true, &room, nullptr,
                              &games, &squad, &actor.menu, &log);
      }
      Badge(actor);
    };
    // Auto-sized windows settle over a couple of frames (as in the app).
    for (int warmup = 0; warmup < 2; ++warmup) {
      ImGui_ImplOpenGL3_NewFrame();
      ImGui::NewFrame();
      draw();
      ImGui::EndFrame();
    }
    ImGui_ImplOpenGL3_NewFrame();
    ImGui::NewFrame();
    draw();
    // Issue #540: an in-match frame must show every panel the app draws.
    if (hudIn && actor.missingPanel.empty()) {
      const char* missing = ui::MissingPaneHudPanel(*hudIn, drawn);
      if (*missing) {
        actor.missingPanel = "frame " + std::to_string(frames_) + ": " + actor.name +
                             "'s HUD is missing the " + missing;
        std::fprintf(stderr, "%s\n", actor.missingPanel.c_str());
      }
    }
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glFinish();
    actor.lastGuiMs = nowMs() - guiStart;
  }

  void Banner(const std::string& text, bool center = false) {
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowPos(ImVec2(display.x * 0.5f, center ? display.y * 0.5f : 12.0f),
                            ImGuiCond_Always, ImVec2(0.5f, center ? 0.5f : 0.0f));
    ImGui::SetNextWindowBgAlpha(0.8f);
    ImGui::Begin("##status", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoInputs);
    if (center) ImGui::SetWindowFontScale(1.5f);
    ImGui::TextUnformatted(text.c_str());
    ImGui::End();
  }

  // Who this is, bottom-left: the actor's name in its page color.
  void Badge(const Actor& actor) {
    ImDrawList* d = ImGui::GetForegroundDrawList();
    const float scale = 1.6f;
    const float size = ImGui::GetFontSize() * scale;
    const std::string& name = actor.name;
    const ImVec2 text = ImGui::GetFont()->CalcTextSizeA(size, FLT_MAX, 0.0f, name.c_str());
    const ImVec2 lo(10.0f, ImGui::GetIO().DisplaySize.y - text.y - 22.0f);
    const ImVec2 hi(lo.x + text.x + 34.0f, lo.y + text.y + 12.0f);
    d->AddRectFilled(lo, hi, IM_COL32(0, 0, 0, 190), 6.0f);
    d->AddCircleFilled(ImVec2(lo.x + 13.0f, (lo.y + hi.y) * 0.5f), 6.0f, ActorColor(actor.index));
    d->AddText(ImGui::GetFont(), size, ImVec2(lo.x + 26.0f, lo.y + 6.0f), IM_COL32(235, 235, 235, 255),
               name.c_str());
  }

  gfx::SceneRenderer& renderer_;
  const Options& options_;
  fs::path dir_;
  Runner* runner_ = nullptr;
  gfx::RenderDebugOptions debug_;
  std::vector<std::unique_ptr<Actor>> actors_;
  std::vector<StepRecord> steps_;
  std::vector<double> clientMiB_, serverMiB_;
  int64_t stepBegan_ = 0;
  int frames_ = 0;
  bool ok_ = true;
  bool pinnedClock_ = false;  // Screenshot renders: HUD animation clock at 0.
};

bool ParseArgs(int argc, char** argv, Options* o) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto next = [&]() -> const char* { return i + 1 < argc ? argv[++i] : nullptr; };
    const char* v = nullptr;
    if (arg == "--server" && (v = next())) o->server = v;
    else if (arg == "--dir" && (v = next())) o->dir = v;
    else if (arg == "--out" && (v = next())) o->out = v;
    else if (arg == "--only" && (v = next())) o->only = v;
    else if (arg == "--shard" && (v = next())) {
      if (std::sscanf(v, "%d/%d", &o->shardIndex, &o->shardCount) != 2 || o->shardCount < 1 ||
          o->shardIndex < 0 || o->shardIndex >= o->shardCount) {
        std::fprintf(stderr, "bad --shard (want i/N, 0 <= i < N)\n");
        return false;
      }
    } else if (arg == "--strict") {
      o->strict = true;
    } else if (arg == "--no-video") {
      o->video = false;
    } else if (arg == "--goldens-dir" && (v = next())) {
      o->goldensDir = v;
    } else if (arg == "--update-baselines") {
      o->updateBaselines = true;
    } else if (arg == "--pixel-threshold" && (v = next())) {
      o->pixelThreshold = std::atoi(v);
    } else if (arg == "--max-diff-fraction" && (v = next())) {
      o->maxDiffFraction = std::atof(v);
    } else if (arg == "--size" && (v = next())) {
      if (std::sscanf(v, "%dx%d", &o->width, &o->height) != 2 || o->width < 320 || o->height < 240) {
        std::fprintf(stderr, "bad --size (want WxH)\n");
        return false;
      }
    } else {
      std::fprintf(stderr,
                   "usage: %s --server BIN --out DIR [--dir DIR] [--only NAME] [--shard i/N] "
                   "[--size WxH] [--strict] [--no-video] [--goldens-dir DIR] [--update-baselines] "
                   "[--pixel-threshold N] [--max-diff-fraction F]\n",
                   argv[0]);
      return false;
    }
  }
  if (o->server.empty()) {
    std::fprintf(stderr, "--server is required\n");
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!ParseArgs(argc, argv, &options)) return 2;
  const std::vector<std::string> files = ListScenarios(options.dir);
  if (files.empty()) {
    std::fprintf(stderr, "no integration scenarios under %s\n", options.dir.c_str());
    return 2;
  }

  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
    return 1;
  }
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
  SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
  SDL_Window* window = SDL_CreateWindow("tbgwaf integration videos", SDL_WINDOWPOS_CENTERED,
                                        SDL_WINDOWPOS_CENTERED, options.width, options.height,
                                        SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
  if (!window) {
    std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
    return 1;
  }
  SDL_GLContext context = SDL_GL_CreateContext(window);
  if (!context) {
    std::fprintf(stderr, "SDL_GL_CreateContext failed: %s\n", SDL_GetError());
    return 1;
  }
  int dw = 0, dh = 0;
  SDL_GL_GetDrawableSize(window, &dw, &dh);
  if (dw != options.width || dh != options.height) {
    std::fprintf(stderr, "drawable size %dx%d != %dx%d\n", dw, dh, options.width, options.height);
    return 1;
  }
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  ImGui::GetIO().IniFilename = nullptr;
  ImGui_ImplOpenGL3_Init("#version 300 es");
  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;
  // The live app's default FOV overlay (the CPU-analytic path is far too
  // slow on a full generated city).
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::ShadowMap);
  signal(SIGPIPE, SIG_IGN);
  // Reproducible map seeds and room codes (they are printed on My games cards).
  setenv("TBGWAF_RNG_SEED", "1", 1);

  int errors = 0, filmed = 0, failed = 0;
  for (size_t i = 0; i < files.size(); ++i) {
    const std::string stem = fs::path(files[i]).stem().string();
    if (!options.only.empty() && options.only != stem) continue;
    if (static_cast<int>(i % static_cast<size_t>(options.shardCount)) != options.shardIndex) continue;
    std::string name = stem, description;
    try {
      const YAML::Node root = YAML::LoadFile(files[i]);
      if (root["name"]) name = root["name"].as<std::string>();
      if (root["description"]) description = root["description"].as<std::string>();
    } catch (const YAML::Exception&) {
    }
    const fs::path dir = options.out / stem;
    fs::create_directories(dir);
    const int64_t start = tactics::testing::NowMs();
    Recorder recorder(renderer, options, dir);
    std::vector<std::string> failures;
    {
      Runner runner(options.server, files[i], &recorder);
      recorder.SetRunner(&runner);
      runner.Run(&failures);
      recorder.SetRunner(nullptr);
    }
    const bool wrote = recorder.Finish(name, description, &failures);
    ++filmed;
    if (!failures.empty()) ++failed;
    if (!wrote) ++errors;
    std::printf("%s %s: %d frames, %.1fs%s\n", failures.empty() ? "PASS" : "FAIL", stem.c_str(),
                recorder.frames(), static_cast<double>(tactics::testing::NowMs() - start) / 1000.0,
                wrote ? "" : " (recording error)");
    for (const std::string& f : failures) std::fprintf(stderr, "  %s\n", f.c_str());
  }

  renderer.Destroy();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui::DestroyContext();
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  if (filmed == 0) {
    std::fprintf(stderr, "no scenario matched\n");
    return 2;
  }
  std::printf("Filmed %d integration scenario(s), %d failed their checks.\n", filmed, failed);
  return (errors || (options.strict && failed)) ? 1 : 0;
}
