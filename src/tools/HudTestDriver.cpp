#include "tools/HudTestDriver.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <string>
#include <sys/stat.h>
#include <thread>
#include <vector>

#include <GLES3/gl3.h>
#include <glm/glm.hpp>
#include <imgui.h>

namespace hudtest {
namespace {

// Taps time out after this many frames before a retry / failure. Frame
// counts, never wall-clock alone: CI frame rates vary a lot. Settling waits
// (camera glides, the soak) also have a wall-clock floor, since the tests run
// HUD-only (TBGWAF_HUD_ONLY) at a high frame rate where a few frames are
// only milliseconds.
constexpr int kTapTimeoutFrames = 60;
constexpr int kTapRetries = 3;
constexpr int kCarefulAlternations = 3;
constexpr int kBurstTaps = 24;        // Rapid alternating taps, no settling.
constexpr int kBurstSpacingFrames = 3;
constexpr int kSoakFrames = 90;      // Selection held: marching dashes animate.
constexpr int kWatchdogSeconds = 20;  // No finished frame for this long = froze.
constexpr double kOverallTimeoutSeconds = 150.0;
constexpr double kIntroSettleSeconds = 1.0;  // Gameplay intro / camera framing.
constexpr double kFocusSettleSeconds = 0.5;  // A card's camera focus glide.
constexpr double kSoakSeconds = 3.0;         // Same soak as the browser suite.

struct PendingEvent {
  int delayFrames;  // Frames to wait before pushing (relative to the previous event).
  SDL_Event event;
};

glm::vec2 CardCenter(const ui::SquadPanelLayout::Card& card) {
  return (card.min + card.max) * 0.5f;
}

// Run-recording video rate (TBGWAF_HUD_TEST_RECORD). Kept on wall-clock time
// so tap timestamps line up with what the video shows: a slow frame is
// repeated, frames arriving faster than the video rate are dropped.
constexpr int kVideoFps = 15;

std::string JsonEscape(const std::string& in) {
  std::string out;
  for (char c : in) {
    if (c == '"' || c == '\\') {
      out += '\\';
      out += c;
    } else if (static_cast<unsigned char>(c) < 0x20) {
      out += ' ';
    } else {
      out += c;
    }
  }
  return out;
}

}  // namespace

struct Driver::Impl {
  Impl(bool touchMode, bool throwAimMode)
      : touch(touchMode), throwAim(throwAimMode), runStart(std::chrono::steady_clock::now()) {
    if (const char* dir = std::getenv("TBGWAF_HUD_TEST_RECORD"); dir && *dir) {
      ::mkdir(dir, 0755);
      recordDir = std::string(dir) + "/hud_input_" + Name();
      ::mkdir(recordDir.c_str(), 0755);
      tapLog = std::fopen((recordDir + "/taps.jsonl").c_str(), "w");
      WriteResult("running", "");
    }
  }

  const bool touch;
  const bool throwAim;  // The throw_aim script (mouse).
  const char* Name() const { return throwAim ? "throw_aim" : touch ? "touch" : "mouse"; }
  const std::chrono::steady_clock::time_point runStart;

  // Run recording (TBGWAF_HUD_TEST_RECORD); empty dir = off.
  std::string recordDir;
  FILE* tapLog = nullptr;
  FILE* video = nullptr;
  bool videoFailed = false;
  int videoWidth = 0;
  int videoHeight = 0;
  uint64_t videoFramesWritten = 0;
  std::chrono::steady_clock::time_point videoStart;
  std::vector<unsigned char> pixels;
  std::string phase = "boot";

  // Script state.
  int pc = 0;
  uint64_t frame = 0;
  uint64_t waitUntilFrame = 0;
  std::chrono::steady_clock::time_point waitUntilTime{};
  uint64_t deadlineFrame = 0;
  int retries = 0;
  int alternations = 0;
  int burstTaps = 0;
  int cardUnit = -1;
  int worldUnit = -1;
  int zoomSteps = 0;
  // throw_aim script: camera / fuse readings before each gesture.
  float aimDistance = 0.0f;
  float aimYaw = 0.0f;
  float aimFuse = 0.0f;
  uint64_t lastZoomFrame = 0;
  glm::vec2 prevWorldPos{-1e9f, -1e9f};
  glm::vec2 lastTapAt{0.0f};
  bool prevWorldPosValid = false;
  std::vector<PendingEvent> queue;
  int exitCode = -1;
  bool done = false;
  bool resized = false;
  std::chrono::steady_clock::time_point scriptStart;
  bool scriptStarted = false;

  // Freeze watchdog.
  std::atomic<uint64_t> heartbeat{0};
  std::atomic<bool> stopWatchdog{false};
  std::thread watchdog;

  void StartWatchdog() {
    if (watchdog.joinable()) return;
    scriptStart = std::chrono::steady_clock::now();
    scriptStarted = true;
    watchdog = std::thread([this] {
      uint64_t last = heartbeat.load();
      auto lastChange = std::chrono::steady_clock::now();
      while (!stopWatchdog.load()) {
        std::this_thread::sleep_for(std::chrono::milliseconds(250));
        const uint64_t now = heartbeat.load();
        if (now != last) {
          last = now;
          lastChange = std::chrono::steady_clock::now();
        } else if (std::chrono::steady_clock::now() - lastChange >
                   std::chrono::seconds(kWatchdogSeconds)) {
          std::fprintf(stderr,
                       "HUD_TEST FREEZE: no frame finished for %d s (frame %llu) -- "
                       "the UI stopped advancing\n",
                       kWatchdogSeconds, static_cast<unsigned long long>(last));
          std::fflush(stderr);
          if (tapLog) std::fflush(tapLog);
          WriteResult("failed", "freeze: no frame finished for " +
                                    std::to_string(kWatchdogSeconds) + " s (phase: " + phase +
                                    ")");
          std::_Exit(2);
        }
      }
    });
  }

  ~Impl() {
    stopWatchdog.store(true);
    if (watchdog.joinable()) watchdog.join();
    if (video) {
      if (pclose(video) != 0) std::fprintf(stderr, "HUD_TEST: run video encoding failed\n");
      video = nullptr;
    }
    if (tapLog) std::fclose(tapLog);
  }

  // --- Run recording. ---

  double Seconds() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - runStart).count();
  }
  // Position in the run video (0 before its first frame).
  double VideoSeconds() const {
    if (!video) return 0.0;
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - videoStart).count();
  }

  // Rewritten at start and on finish; the watchdog writes it on a freeze
  // (best-effort: plain fopen/fprintf from the watchdog thread right before
  // _Exit).
  void WriteResult(const char* status, const std::string& message) const {
    if (recordDir.empty()) return;
    FILE* f = std::fopen((recordDir + "/result.json").c_str(), "w");
    if (!f) return;
    std::fprintf(f,
                 "{\"name\":\"hud_input_%s\",\"input\":\"%s\",\"status\":\"%s\","
                 "\"durationSeconds\":%.2f,\"frames\":%llu,\"videoFrames\":%llu,"
                 "\"video\":%s,\"message\":\"%s\"}\n",
                 Name(), touch ? "touch" : "mouse", status, Seconds(),
                 static_cast<unsigned long long>(frame),
                 static_cast<unsigned long long>(videoFramesWritten),
                 videoFramesWritten > 0 ? "\"video.webm\"" : "null",
                 JsonEscape(message).c_str());
    std::fclose(f);
  }

  void LogInput(const char* kind, const char* target, int unitId, glm::vec2 at) {
    if (!tapLog) return;
    std::fprintf(tapLog,
                 "{\"t\":%.2f,\"frame\":%llu,\"kind\":\"%s\",\"input\":\"%s\","
                 "\"target\":\"%s\",\"unit\":%d,\"x\":%.0f,\"y\":%.0f,\"phase\":\"%s\"}\n",
                 VideoSeconds(), static_cast<unsigned long long>(frame), kind,
                 touch ? "touch" : "mouse", target, unitId, at.x, at.y,
                 JsonEscape(phase).c_str());
    std::fflush(tapLog);
  }

  void Capture(SDL_Window* window) {
    if (recordDir.empty() || videoFailed || !window || !resized) return;
    int w = 0, h = 0;
    SDL_GL_GetDrawableSize(window, &w, &h);
    if (w <= 0 || h <= 0) return;
    if (!video) {
      // Start once the script's resize took effect (the boot frames before
      // it are the splash at the old size).
      if (w != 960 && frame < 30) return;
      w &= ~1;  // yuv420p needs even dimensions.
      h &= ~1;
      char cmd[1024];
      std::snprintf(cmd, sizeof(cmd),
                    "ffmpeg -loglevel error -y -f rawvideo -pixel_format rgba "
                    "-video_size %dx%d -framerate %d -i - -vf vflip -c:v libvpx-vp9 -b:v 0 "
                    "-crf 34 -deadline realtime -cpu-used 6 -row-mt 1 -pix_fmt yuv420p "
                    "\"%s/video.webm\"",
                    w, h, kVideoFps, recordDir.c_str());
      video = popen(cmd, "w");
      if (!video) {
        videoFailed = true;
        return;
      }
      videoWidth = w;
      videoHeight = h;
      videoStart = std::chrono::steady_clock::now();
      pixels.resize(static_cast<size_t>(w) * h * 4);
    }
    if (w < videoWidth || h < videoHeight) return;  // Window shrank: skip.
    // Video frames due by now on wall-clock time (the first one always).
    const uint64_t due = static_cast<uint64_t>(VideoSeconds() * kVideoFps) + 1;
    if (due <= videoFramesWritten) return;  // Ahead of the video clock: drop.
    glPixelStorei(GL_PACK_ALIGNMENT, 1);
    glReadPixels(0, h - videoHeight, videoWidth, videoHeight, GL_RGBA, GL_UNSIGNED_BYTE,
                 pixels.data());
    // Repeat the frame up to the wall-clock frame count.
    uint64_t copies = due - videoFramesWritten;
    for (; copies > 0; --copies) {
      if (std::fwrite(pixels.data(), 1, pixels.size(), video) != pixels.size()) {
        std::fprintf(stderr, "HUD_TEST: run video pipe closed (is ffmpeg installed?)\n");
        pclose(video);
        video = nullptr;
        videoFailed = true;
        return;
      }
      ++videoFramesWritten;
    }
  }

  void Fail(const char* what) {
    std::fprintf(stderr, "HUD_TEST FAIL (%s, frame %llu, pc %d): %s\n", Name(),
                 static_cast<unsigned long long>(frame), pc, what);
    std::fprintf(stderr, "  last tap at (%.0f, %.0f)\n", lastTapAt.x, lastTapAt.y);
    exitCode = 1;
    done = true;
    WriteResult("failed", std::string(what) + " (phase: " + phase + ")");
  }
  void DumpState(const FrameState& s) {
    const auto sel = s.game->SelectedUnitId();
    std::fprintf(stderr, "  mode %d, selected %d\n", static_cast<int>(s.game->Mode()),
                 sel ? *sel : -1);
    if (s.panel) {
      for (const auto& card : s.panel->cards) {
        std::fprintf(stderr, "  card unit %d: (%.0f, %.0f)-(%.0f, %.0f)\n", card.unitId,
                     card.min.x, card.min.y, card.max.x, card.max.y);
      }
    }
  }

  void Pass() {
    std::printf("HUD_TEST PASS (%s, %llu frames)\n", Name(),
                static_cast<unsigned long long>(frame));
    exitCode = 0;
    done = true;
    WriteResult("passed", "");
  }

  // --- Event injection: the same SDL events the platform layer delivers. ---

  SDL_Event BaseEvent(const FrameState& s, Uint32 type) const {
    SDL_Event e;
    std::memset(&e, 0, sizeof(e));
    e.type = type;
    e.common.timestamp = SDL_GetTicks();
    return e;
  }

  void QueueMotion(const FrameState& s, int x, int y, int delay) {
    SDL_Event e = BaseEvent(s, SDL_MOUSEMOTION);
    e.motion.windowID = SDL_GetWindowID(s.window);
    e.motion.which = touch ? SDL_TOUCH_MOUSEID : 0;
    e.motion.state = 0;
    e.motion.x = x;
    e.motion.y = y;
    queue.push_back({delay, e});
  }

  void QueueButton(const FrameState& s, int x, int y, bool down, int delay) {
    SDL_Event e = BaseEvent(s, down ? SDL_MOUSEBUTTONDOWN : SDL_MOUSEBUTTONUP);
    e.button.windowID = SDL_GetWindowID(s.window);
    e.button.which = touch ? SDL_TOUCH_MOUSEID : 0;
    e.button.button = SDL_BUTTON_LEFT;
    e.button.state = down ? SDL_PRESSED : SDL_RELEASED;
    e.button.clicks = 1;
    e.button.x = x;
    e.button.y = y;
    queue.push_back({delay, e});
  }

  void QueueFinger(const FrameState& s, int x, int y, bool down, int delay) {
    SDL_Event e = BaseEvent(s, down ? SDL_FINGERDOWN : SDL_FINGERUP);
    e.tfinger.touchId = 1;
    e.tfinger.fingerId = 1;
    e.tfinger.x = s.windowWidth > 0 ? static_cast<float>(x) / s.windowWidth : 0.0f;
    e.tfinger.y = s.windowHeight > 0 ? static_cast<float>(y) / s.windowHeight : 0.0f;
    e.tfinger.pressure = 1.0f;
    queue.push_back({delay, e});
  }

  // A full tap at (x, y). Mouse: move, press, release over a few frames.
  // Touch: the finger events plus the emulated mouse events (SDL's
  // touch->mouse synthesis, which = SDL_TOUCH_MOUSEID) a mobile browser's
  // SDL port produces -- motion+down together on touchstart, up on touchend.
  void QueueTap(const FrameState& s, glm::vec2 at, const char* target, int unitId,
                int holdFrames = 3) {
    const int x = static_cast<int>(std::lround(at.x));
    const int y = static_cast<int>(std::lround(at.y));
    lastTapAt = at;
    LogInput("tap", target, unitId, at);
    if (touch) {
      // Park the inert desktop cursor under the tap first. This is not part
      // of the gesture: ImGui's SDL2 backend re-polls the global (X11)
      // cursor on every buttons-up frame, which would yank the pointer off
      // the card between our touch press and release. A mobile browser has
      // no such global cursor (the Emscripten backend disables that re-poll),
      // so the warp only neutralizes a desktop-harness artifact.
      SDL_WarpMouseInWindow(s.window, x, y);
      QueueFinger(s, x, y, true, 1);
      QueueMotion(s, x, y, 0);
      QueueButton(s, x, y, true, 0);
      QueueFinger(s, x, y, false, holdFrames);
      QueueButton(s, x, y, false, 0);
    } else {
      SDL_WarpMouseInWindow(s.window, x, y);
      QueueMotion(s, x, y, 1);
      QueueButton(s, x, y, true, 1);
      QueueButton(s, x, y, false, holdFrames);
    }
  }

  void PumpQueue() {
    while (!queue.empty()) {
      if (queue.front().delayFrames > 0) {
        --queue.front().delayFrames;
        return;  // The rest of the queue waits behind it.
      }
      SDL_Event e = queue.front().event;
      queue.erase(queue.begin());
      SDL_PushEvent(&e);
    }
  }

  // --- Script helpers. ---

  // Hold the script for at least `frames` frames and `seconds` wall clock.
  void WaitFor(int frames, double seconds) {
    waitUntilFrame = frame + static_cast<uint64_t>(frames);
    waitUntilTime = std::chrono::steady_clock::now() +
                    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                        std::chrono::duration<double>(seconds));
  }

  std::optional<glm::vec2> ProjectUnit(const FrameState& s, const tactics::Unit& unit) const {
    const glm::vec3 world = unit.position + glm::vec3(0.0f, 1.0f, 0.0f);
    const float aspect =
        static_cast<float>(s.paneRect.width) / static_cast<float>(s.windowHeight);
    const glm::vec4 clip =
        s.camera->ProjectionMatrix(aspect) * s.camera->ViewMatrix() * glm::vec4(world, 1.0f);
    if (clip.w < 0.1f) return std::nullopt;
    const glm::vec2 ndc(clip.x / clip.w, clip.y / clip.w);
    if (std::fabs(ndc.x) > 0.95f || std::fabs(ndc.y) > 0.95f) return std::nullopt;
    return ui::WorldToWindow(world, *s.camera, s.paneRect, s.windowHeight);
  }

  const ui::SquadPanelLayout::Card* FindCard(const FrameState& s, int unitId) const {
    if (!s.panel) return nullptr;
    for (const auto& card : s.panel->cards) {
      if (card.unitId == unitId) return &card;
    }
    return nullptr;
  }

  // A blue figure whose projected position is safely tappable: inside pane
  // 0 with margins clear of the Round panel / timeline / squad panel, away
  // from every card, outside the selected figure's floating action menu
  // (drawn just above its head), and not on the selected figure itself.
  // Prefers the farthest from the selection.
  struct WorldTarget {
    int unitId = -1;
    glm::vec2 at{0.0f};
  };
  struct RejectStats {
    int offscreen = 0;  // Not projectable / outside the frustum: zoom out.
    int margins = 0;    // On screen but pushed into the edge bands: zoom out.
    int ui = 0;         // Hidden behind the menu / another figure: zoom in.
  };
  std::optional<WorldTarget> PickWorldTarget(const FrameState& s, int selectedUnit,
                                             bool report = false,
                                             RejectStats* stats = nullptr) const {
    // The HUD reports where it drew its buttons (the floating action menu
    // among them); keep taps clear of each with button-sized margins.
    std::optional<glm::vec2> selectedAt;
    if (const tactics::Unit* sel = s.game->FindUnit(selectedUnit)) {
      selectedAt = ProjectUnit(s, *sel);
    }
    auto overHudButton = [&](const glm::vec2& pos) -> bool {
      if (!s.hud) return false;
      for (const auto& button : s.hud->buttons) {
        if (std::fabs(pos.x - button.second.x) < 40.0f &&
            std::fabs(pos.y - button.second.y) < 35.0f) {
          return true;
        }
      }
      return false;
    };
    std::optional<WorldTarget> best;
    float bestDist = -1.0f;
    for (const tactics::Unit& unit : s.game->GetScene().units) {
      if (!unit.alive || unit.team != tactics::Team::Blue || unit.id == selectedUnit) continue;
      const auto posOpt = ProjectUnit(s, unit);
      const char* reject = nullptr;
      glm::vec2 pos(0.0f);
      if (!posOpt) {
        reject = "offscreen";
      } else {
        pos = *posOpt;
        if (pos.x < s.paneRect.x + 30.0f || pos.x > s.paneRect.x + s.paneRect.width - 30.0f ||
            pos.y < 130.0f || pos.y > s.windowHeight - 170.0f) {
          reject = "margins";
        } else if (overHudButton(pos)) {
          reject = "hud button";
        } else if (selectedAt && glm::length(pos - *selectedAt) < 50.0f) {
          reject = "selected figure";
        } else if (s.panel) {
          for (const auto& card : s.panel->cards) {
            if (pos.x >= card.min.x - 10.0f && pos.x <= card.max.x + 10.0f &&
                pos.y >= card.min.y - 10.0f && pos.y <= card.max.y + 60.0f) {
              reject = "squad panel";
              break;
            }
          }
        }
      }
      if (reject) {
        if (stats) {
          if (!posOpt) ++stats->offscreen;
          else if (std::strcmp(reject, "margins") == 0) ++stats->margins;
          else ++stats->ui;
        }
        if (report) {
          std::fprintf(stderr, "  unit %d at (%.0f, %.0f): %s\n", unit.id,
                       posOpt ? pos.x : -1.0f, posOpt ? pos.y : -1.0f, reject);
        }
        continue;
      }
      const float dist = selectedAt ? glm::length(pos - *selectedAt) : 1e9f;
      if (dist > bestDist) {
        bestDist = dist;
        best = WorldTarget{unit.id, pos};
      }
    }
    return best;
  }

  // Real wheel input at the pane center: zooms the world camera (out when
  // figures sit off screen, in when they overlap on screen). The pointer
  // must be over the world, not an ImGui window, for the app to take it.
  void QueueZoom(const FrameState& s, float wheelY, const char* kind = nullptr) {
    // Park the pointer over bare world first: a wheel over an ImGui window
    // (the floating action menu often sits at pane center) is captured by
    // the UI and never zooms.
    glm::vec2 center(s.paneRect.x + s.paneRect.width * 0.5f, s.windowHeight * 0.4f);
    const float xs[] = {0.5f, 0.75f, 0.25f, 0.6f, 0.4f};
    const float ys[] = {0.3f, 0.45f, 0.6f, 0.25f};
    [&] {
      for (float fy : ys) {
        for (float fx : xs) {
          const glm::vec2 at(s.paneRect.x + s.paneRect.width * fx, s.windowHeight * fy);
          bool clear = true;
          if (s.hud) {
            for (const auto& button : s.hud->buttons) {
              if (std::fabs(at.x - button.second.x) < 60.0f &&
                  std::fabs(at.y - button.second.y) < 50.0f) {
                clear = false;
                break;
              }
            }
          }
          if (clear && s.panel) {
            for (const auto& card : s.panel->cards) {
              if (at.x >= card.min.x - 20.0f && at.x <= card.max.x + 20.0f &&
                  at.y >= card.min.y - 20.0f && at.y <= card.max.y + 80.0f) {
                clear = false;
                break;
              }
            }
          }
          if (clear) {
            center = at;
            return;
          }
        }
      }
    }();
    // Warp the real cursor too, in both modes: between taps (no button down)
    // ImGui's SDL2 backend snaps its pointer to the global cursor, and a
    // stray cursor hovering an ImGui window makes it capture the wheel. The
    // zoom parking is test scaffolding, not the gesture under test.
    SDL_WarpMouseInWindow(s.window, static_cast<int>(center.x), static_cast<int>(center.y));
    QueueMotion(s, static_cast<int>(center.x), static_cast<int>(center.y), 1);
    SDL_Event e = BaseEvent(s, SDL_MOUSEWHEEL);
    e.wheel.windowID = SDL_GetWindowID(s.window);
    e.wheel.which = touch ? SDL_TOUCH_MOUSEID : 0;
    e.wheel.y = wheelY < 0.0f ? -1 : 1;
#if SDL_VERSION_ATLEAST(2, 0, 18)
    e.wheel.preciseY = wheelY;
#endif
    // Same event batch as the motion: the app reads the wheel's pane off the
    // pointer position updated by the events before it in this frame's poll
    // (with no real cursor in touch mode, a later frame would reset it).
    queue.push_back({0, e});
    LogInput(kind ? kind : wheelY < 0.0f ? "zoom out" : "zoom in", "world", -1, center);
  }

  // A right-button drag over bare world (orbits the camera), starting where
  // QueueZoom last parked the pointer.
  void QueueRightDrag(const FrameState& s, int dx) {
    SDL_Event down = BaseEvent(s, SDL_MOUSEBUTTONDOWN);
    down.button.windowID = SDL_GetWindowID(s.window);
    down.button.button = SDL_BUTTON_RIGHT;
    down.button.state = SDL_PRESSED;
    down.button.clicks = 1;
    int x = 0, y = 0;
    SDL_GetMouseState(&x, &y);
    down.button.x = x;
    down.button.y = y;
    queue.push_back({1, down});
    for (int i = 1; i <= 4; ++i) {
      SDL_Event m = BaseEvent(s, SDL_MOUSEMOTION);
      m.motion.windowID = SDL_GetWindowID(s.window);
      m.motion.state = SDL_BUTTON_RMASK;
      m.motion.x = x + dx * i / 4;
      m.motion.y = y;
      m.motion.xrel = dx / 4;
      queue.push_back({1, m});
    }
    SDL_Event up = down;
    up.type = SDL_MOUSEBUTTONUP;
    up.button.state = SDL_RELEASED;
    up.button.x = x + dx;
    queue.push_back({1, up});
    LogInput("right drag", "world", -1, glm::vec2(x, y));
  }

  bool SelectedIs(const FrameState& s, int unitId) const {
    const auto sel = s.game->SelectedUnitId();
    return sel && *sel == unitId;
  }

  void TapCard(const FrameState& s, int unitId) {
    if (const auto* card = FindCard(s, unitId)) QueueTap(s, CardCenter(*card), "card", unitId);
  }

  // --- The script: one tap per step, selection asserted between. ---

  bool Step(const FrameState& s);
};

bool Driver::Impl::Step(const FrameState& s) {
  ++frame;
  heartbeat.fetch_add(1);
  if (done) return true;
  PumpQueue();
  if (frame < waitUntilFrame || std::chrono::steady_clock::now() < waitUntilTime) return false;
  if (scriptStarted && std::chrono::duration<double>(std::chrono::steady_clock::now() -
                                                     scriptStart)
                               .count() > kOverallTimeoutSeconds) {
    Fail("overall wall-clock timeout");
    return true;
  }

  switch (pc) {
    case 0: {  // Wait for gameplay with an expanded squad panel (>= 2 alive cards).
      if (!resized && s.window) {
        // Smaller window: keeps the software-GL frames (and the recorded
        // video) cheap. Park the real cursor over bare world
        // so its hover never shadows the scripted input (see QueueZoom).
        SDL_SetWindowSize(s.window, 960, 540);
        SDL_WarpMouseInWindow(s.window, 300, 160);
        resized = true;
      }
      if (!s.gameplay || !s.planning || !s.panel || s.panel->collapsed) return false;
      int alive = 0;
      for (const auto& card : s.panel->cards) {
        if (s.game->FindUnit(card.unitId) && s.game->FindUnit(card.unitId)->alive) ++alive;
      }
      if (alive < 2) return false;
      StartWatchdog();
      phase = "world select";
      pc = 1;
      WaitFor(40, kIntroSettleSeconds);  // Let intro/camera settle.
      deadlineFrame = frame + 800;
      return false;
    }
    case 1: {  // World select: planning starts in AwaitingSelection, where a
               // tap on a figure selects it. Wait for a stable projection.
      RejectStats rejects;
      const auto target = PickWorldTarget(s, s.game->SelectedUnitId().value_or(-1), false,
                                          &rejects);
      if (!target) {
        if (frame > deadlineFrame) {
          std::fprintf(stderr, "HUD_TEST: candidate figures this frame:\n");
          PickWorldTarget(s, s.game->SelectedUnitId().value_or(-1), /*report=*/true);
          Fail("no tappable figure on screen (clear of panels and buttons)");
          return true;
        }
        // Real wheel input fixes an unusable framing: zoom out while the
        // other figures sit off screen or in the edge bands, zoom in (a
        // gentle half-notch) while they hide behind HUD windows or each
        // other.
        if (zoomSteps < 12 && frame >= lastZoomFrame + 25 && queue.empty()) {
          QueueZoom(s, rejects.offscreen > 0 || rejects.margins > 0 ? -0.5f : 0.5f);
          ++zoomSteps;
          lastZoomFrame = frame;
        }
        prevWorldPosValid = false;
        return false;
      }
      // Require the projection to hold still for a frame (camera settled).
      if (!prevWorldPosValid || target->unitId != worldUnit ||
          glm::length(target->at - prevWorldPos) > 1.5f) {
        worldUnit = target->unitId;
        prevWorldPos = target->at;
        prevWorldPosValid = true;
        if (frame > deadlineFrame) {
          Fail("figure projection never settled");
          return true;
        }
        return false;
      }
      phase = "world select";
      QueueTap(s, target->at, "figure", target->unitId);
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 2;
      return false;
    }
    case 2: {
      if (SelectedIs(s, worldUnit)) {
        retries = 0;
        // The card to alternate with: another figure's card.
        cardUnit = -1;
        for (const auto& card : s.panel->cards) {
          const tactics::Unit* unit = s.game->FindUnit(card.unitId);
          if (unit && unit->alive && card.unitId != worldUnit) {
            cardUnit = card.unitId;
            break;
          }
        }
        if (cardUnit < 0) {
          Fail("no second living card to alternate with");
          return true;
        }
        pc = throwAim ? 20 : 3;
        waitUntilFrame = frame + 10;
        return false;
      }
      if (frame > deadlineFrame) {
        if (++retries > kTapRetries) {
          Fail("world tap did not select the figure");
          return true;
        }
        pc = 1;  // Re-pick and re-tap (the camera may have moved).
        prevWorldPosValid = false;
        deadlineFrame = frame + 400;
      }
      return false;
    }
    // Careful alternation (the reported gesture): a no-op world tap on the
    // other figure while a card selection's menu is open (by design a tap
    // on a figure only selects from AwaitingSelection), then the card taps
    // that actually switch the selection, asserted each time.
    case 3: {  // Tap the other figure's card; it must take the selection.
      phase = "careful alternation " + std::to_string(alternations + 1);
      TapCard(s, cardUnit);
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 4;
      return false;
    }
    case 4: {
      if (std::getenv("TBGWAF_HUD_TEST_DEBUG")) {
        const ImGuiIO& io = ImGui::GetIO();
        std::fprintf(stderr, "dbg f%llu pos(%.0f,%.0f) down%d want%d sel%d mode%d\n",
                     (unsigned long long)frame, io.MousePos.x, io.MousePos.y,
                     io.MouseDown[0] ? 1 : 0, io.WantCaptureMouse ? 1 : 0,
                     s.game->SelectedUnitId().value_or(-1), (int)s.game->Mode());
      }
      if (SelectedIs(s, cardUnit)) {
        retries = 0;
        pc = 5;
        WaitFor(15, kFocusSettleSeconds);  // Card focus animates the camera.
        return false;
      }
      if (frame > deadlineFrame) {
        if (++retries > kTapRetries) {
          DumpState(s);
          Fail("card tap did not select its figure");
          return true;
        }
        TapCard(s, cardUnit);
        deadlineFrame = frame + kTapTimeoutFrames;
      }
      return false;
    }
    case 5: {  // World tap on the first figure while the menu is open: the
               // game must stay responsive and keep the card selection.
      if (s.game->FindUnit(worldUnit)) {
        // Only if it lands clear of HUD windows (otherwise skip the no-op).
        const auto target = PickWorldTarget(s, cardUnit);
        if (target && target->unitId == worldUnit) {
          QueueTap(s, target->at, "figure (no-op, menu open)", worldUnit);
        }
      }
      pc = 6;
      waitUntilFrame = frame + 15;
      return false;
    }
    case 6: {
      if (!SelectedIs(s, cardUnit)) {
        Fail("a world tap while the action menu was open changed the selection");
        return true;
      }
      // Back to the first figure via its card, closing the loop.
      TapCard(s, worldUnit);
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 7;
      return false;
    }
    case 7: {
      if (SelectedIs(s, worldUnit)) {
        retries = 0;
        if (++alternations >= kCarefulAlternations) {
          pc = 8;
          burstTaps = 0;
          waitUntilFrame = frame + 10;
        } else {
          pc = 3;
          waitUntilFrame = frame + 10;
        }
        return false;
      }
      if (frame > deadlineFrame) {
        if (++retries > kTapRetries) {
          Fail("card tap back to the first figure did not select it");
          return true;
        }
        TapCard(s, worldUnit);
        deadlineFrame = frame + kTapTimeoutFrames;
      }
      return false;
    }
    case 8: {  // Rapid alternation burst: no settling, no per-tap asserts.
      phase = "rapid burst";
      if (burstTaps >= kBurstTaps) {
        pc = 9;
        waitUntilFrame = frame + 20;
        return false;
      }
      switch (burstTaps % 4) {
        case 0: TapCard(s, cardUnit); break;
        case 2: TapCard(s, worldUnit); break;
        default: {
          const int unitId = burstTaps % 4 == 1 ? worldUnit : cardUnit;
          if (const tactics::Unit* unit = s.game->FindUnit(unitId); unit && unit->alive) {
            if (const auto pos = ProjectUnit(s, *unit)) QueueTap(s, *pos, "figure", unitId, 1);
          }
          break;
        }
      }
      ++burstTaps;
      waitUntilFrame = frame + kBurstSpacingFrames;
      return false;
    }
    case 9: {  // After the burst the UI must still respond: a card tap selects.
      phase = "after burst";
      TapCard(s, cardUnit);
      deadlineFrame = frame + kTapTimeoutFrames;
      retries = 0;
      pc = 10;
      return false;
    }
    case 10: {
      if (SelectedIs(s, cardUnit)) {
        pc = 11;
        // Selection held: dashes march on real-time phases (freeze soak).
        WaitFor(kSoakFrames, kSoakSeconds);
        return false;
      }
      if (frame > deadlineFrame) {
        if (++retries > kTapRetries) {
          Fail("UI unresponsive after the rapid tap burst");
          return true;
        }
        TapCard(s, cardUnit);
        deadlineFrame = frame + kTapTimeoutFrames;
      }
      return false;
    }
    case 11: {
      phase = "selection soak";
      if (!SelectedIs(s, cardUnit)) {
        Fail("selection lost during the animation soak");
        return true;
      }
      Pass();
      return true;
    }
    // --- throw_aim (issue #513): camera input while aiming a throw. ---
    case 20: {  // Open Throw aiming from the selected figure's action menu.
      phase = "open throw aiming";
      const glm::vec2* button = s.hud ? s.hud->FindButton("Throw") : nullptr;
      if (s.game->Mode() != tactics::InputMode::ActionMenu || !button) {
        if (frame > deadlineFrame + 200) {
          DumpState(s);
          Fail("no Throw button in the action menu");
          return true;
        }
        return false;
      }
      QueueTap(s, *button, "Throw", worldUnit);
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 21;
      return false;
    }
    case 21: {
      if (s.game->Mode() != tactics::InputMode::AwaitingThrowTarget) {
        if (frame > deadlineFrame) {
          if (++retries > kTapRetries) {
            DumpState(s);
            Fail("Throw button did not start throw aiming");
            return true;
          }
          pc = 20;
          deadlineFrame = frame;
        }
        return false;
      }
      retries = 0;
      pc = 22;
      WaitFor(10, kFocusSettleSeconds);
      return false;
    }
    case 22: {  // Plain wheel: zooms, fuse untouched.
      phase = "aiming: plain scroll";
      aimDistance = s.camera->TargetDistance();
      aimFuse = s.game->ThrowAimFuse();
      QueueZoom(s, aimDistance > 20.0f ? 1.0f : -1.0f, "scroll (aiming)");
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 23;
      return false;
    }
    case 23: {
      if (s.game->ThrowAimFuse() != aimFuse) {
        Fail("plain scroll while aiming a throw changed the fuse");
        return true;
      }
      if (s.camera->TargetDistance() == aimDistance) {
        if (frame > deadlineFrame) {
          if (++retries > kTapRetries) {
            Fail("plain scroll while aiming a throw did not zoom the camera");
            return true;
          }
          pc = 22;
        }
        return false;
      }
      if (s.game->Mode() != tactics::InputMode::AwaitingThrowTarget) {
        Fail("scrolling left throw aiming");
        return true;
      }
      retries = 0;
      aimYaw = s.camera->Yaw();
      phase = "aiming: right drag";
      QueueRightDrag(s, 80);
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 24;
      return false;
    }
    case 24: {  // Right drag: rotates, fuse untouched.
      if (s.camera->Yaw() == aimYaw) {
        if (frame > deadlineFrame) {
          Fail("right drag while aiming a throw did not rotate the camera");
          return true;
        }
        return false;
      }
      WaitFor(10, 0.0);
      pc = 25;
      return false;
    }
    case 25: {
      if (s.game->ThrowAimFuse() != aimFuse) {
        Fail("right drag while aiming a throw changed the fuse");
        return true;
      }
      if (s.game->Mode() != tactics::InputMode::AwaitingThrowTarget) {
        Fail("right drag left throw aiming");
        return true;
      }
      // Shift+wheel: three notches down slide the blast earlier.
      phase = "aiming: shift+scroll";
      aimDistance = s.camera->TargetDistance();
      SDL_SetModState(KMOD_LSHIFT);
      QueueZoom(s, -3.0f, "shift+scroll (aiming)");
      deadlineFrame = frame + kTapTimeoutFrames;
      pc = 26;
      return false;
    }
    case 26: {
      if (s.game->ThrowAimFuse() == aimFuse) {
        if (frame > deadlineFrame) {
          SDL_SetModState(KMOD_NONE);
          if (++retries > kTapRetries) {
            Fail("shift+scroll while aiming a throw did not change the fuse");
            return true;
          }
          pc = 25;
        }
        return false;
      }
      SDL_SetModState(KMOD_NONE);
      const float expected = aimFuse - 0.3f;
      if (std::fabs(s.game->ThrowAimFuse() - expected) > 0.05f) {
        std::fprintf(stderr, "  fuse %.3f -> %.3f (expected ~%.3f)\n", aimFuse,
                     s.game->ThrowAimFuse(), expected);
        Fail("shift+scroll moved the fuse by the wrong amount");
        return true;
      }
      if (s.camera->TargetDistance() != aimDistance) {
        Fail("shift+scroll while aiming a throw zoomed the camera");
        return true;
      }
      Pass();
      return true;
    }
    default:
      Fail("bad script state");
      return true;
  }
}

Driver::Driver(bool touch, bool throwAim) : impl_(new Impl(touch, throwAim)) {}
Driver::~Driver() = default;

std::unique_ptr<Driver> Driver::FromEnv() {
  const char* mode = std::getenv("TBGWAF_HUD_TEST");
  if (!mode || !*mode) return nullptr;
  if (std::strcmp(mode, "mouse") == 0) return std::unique_ptr<Driver>(new Driver(false, false));
  if (std::strcmp(mode, "touch") == 0) return std::unique_ptr<Driver>(new Driver(true, false));
  if (std::strcmp(mode, "throw_aim") == 0) {
    return std::unique_ptr<Driver>(new Driver(false, true));
  }
  std::fprintf(stderr, "TBGWAF_HUD_TEST: unknown script '%s' (mouse|touch|throw_aim)\n", mode);
  std::_Exit(1);
}

bool Driver::Frame(const FrameState& s) { return impl_->Step(s); }

int Driver::ExitCode() const { return impl_->exitCode; }

void Driver::CaptureFrame(SDL_Window* window) { impl_->Capture(window); }

}  // namespace hudtest
