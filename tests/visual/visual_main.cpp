// Visual gameplay scenario runner (issue #14 stages 2+3): replays the same
// YAML scenarios as the cheap/logic-only `scenario_tests` target, but with
// rendering. For every "turn" (each executed script action, plus the
// initial state) it draws both teams' fog-of-war panes through the exact
// same gfx::SceneRenderer pass the interactive app uses, and:
//
//  - screenshot mode (default): captures one PNG per team per turn and
//    diffs it against a checked-in golden under tests/goldens/ with a
//    pixelmatch-style tolerance (per-channel threshold + max fraction of
//    differing pixels), absorbing driver/AA noise without exact matching.
//    `--update-baselines` regenerates the goldens instead of comparing.
//  - `--video`: additionally records one continuous full-scenario video per
//    team (move animations advanced at a fixed 30 fps tick, with short
//    holds on each turn's outcome), piped as raw frames to ffmpeg.
//
// Meant to run headless under xvfb + LIBGL_ALWAYS_SOFTWARE=1, like the
// existing smoke_test. See CMakeLists.txt (visual_tests) and
// .github/workflows/pr-preview.yml for the CI wiring.

#include <SDL.h>
#include <GLES3/gl3.h>
#include <glm/glm.hpp>
#include <imgui.h>
#include <imgui_internal.h>
#include <backends/imgui_impl_opengl3.h>

#include <unistd.h>

#include <algorithm>
#include <optional>
#include <array>
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <memory>
#include <signal.h>
#include <filesystem>
#include <string>
#include <utility>
#include <vector>

#include "visual/ImageUtil.h"
#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "game/Visibility.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "NetRig.h"
#include "scenario/Scenario.h"
#include "ui/Hud.h"

namespace fs = std::filesystem;

using tactics::GameLogic;
using tactics::InputMode;
using tactics::Team;
using tactics::TeamVisibility;

using visual::CaptureFramebuffer;
using visual::CropColumns;
using visual::CropRows;
using visual::DiffImages;
using visual::DiffResult;
using visual::Image;
using visual::LoadPng;
using visual::SavePng;

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kVideoFps = 30;
// Frames held on the initial state and after each action so video viewers
// can actually read each turn's outcome (0.5 s at kVideoFps).
constexpr int kHoldFrames = 15;
// Docked HUD panels (ui::IsDockedPanelWindow: the squad / figure cards) are
// recorded apart from the scene (PR #495 review): each pane's view is drawn
// without them, and they get their own panels-only image -- the pane's full
// width, the rows the panels occupy plus this margin -- over a plain
// background matching the review page, at the same pixel scale.
constexpr int kPanelsMargin = 6;
constexpr float kPanelsBackground[3] = {20 / 255.0f, 22 / 255.0f, 26 / 255.0f};

// Frames recorded while the camera eases over a double-clicked figure (2 s).
constexpr int kFocusGlideFrames = 60;

// Frames the click marker is shown before each scripted click lands (video
// only): a ring contracting onto the click point, then a brief hold.
constexpr int kClickFrames = 12;

// Cap on one round's playback length in --server recordings (issue #474): a
// playback that never finishes (dropped connection, stuck animation) fails
// after this much video instead of rendering 40000 frames (~35-40 min of
// wall clock under llvmpipe). Generous: whole scenarios median ~2 min.
constexpr int kMaxRoundPlaybackSeconds = 150;

// Pane 0 is the left half (Blue), pane 1 the right half (Red) -- same
// arbitrary-but-fixed assignment as the interactive app.
using ui::PaneTeam;
const char* TeamName(Team team) { return team == Team::Blue ? "blue" : "red"; }

struct Options {
  fs::path goldensDir = "tests/goldens";
  fs::path outDir = "visual_out";
  bool updateBaselines = false;
  bool skipGoldens = false;
  bool video = false;
  // --server <tbgwaf_server_testctl>: film the scenarios through a real
  // server (one RemoteClient per team) instead of an in-process GameLogic.
  std::string serverBinary;
  // Issue #110: force the shadow-map FOV mask for every scenario (normally
  // only scenarios with `render: {fov_overlay: shadow_map}` use it), and/or
  // print per-pane scene render timings (glFinish-bracketed, so they
  // include GPU time -- under llvmpipe that is CPU rasterization time).
  bool forceShadowMapFov = false;
  bool profile = false;
  // Voxel AO overrides (issue #447), applied after any scenario `render:`
  // settings -- the screenshot/benchmark matrix renders one scenario under
  // every preset x mode without committing a golden per combination.
  std::string aoPreset;  // "off" | "mobile" | "desktop" | "ultra"; empty = scenario's.
  std::string aoMode;    // "ssao" | "voxel" | "hybrid"; empty = scenario's/preset's.
  // Soft block-edge bevel (issue #448) override for A/B screenshots and
  // profiling: "on" | "off"; empty keeps the preset's setting.
  std::string bevel;
  int pixelThreshold = 25;       // Max per-channel delta still considered "same".
  double maxDiffFraction = 0.002;  // Max fraction of differing pixels still passing.
  std::vector<fs::path> scenarios;
  // --shard i/N: run every N-th scenario, starting at the i-th (CI splits
  // the suite this way).
  int shardIndex = 0;
  int shardCount = 1;
};

// Scenario/CLI AO quality settings -> render options (issue #447).
void ApplyAoSettings(const std::string& preset, const std::string& mode,
                     gfx::RenderDebugOptions* debug) {
  if (!preset.empty()) {
    gfx::AoQualityPreset parsed = gfx::AoQualityPreset::Off;
    if (gfx::ParseAoQualityPreset(preset.c_str(), &parsed)) {
      gfx::ApplyAoQualityPreset(parsed, &debug->voxelAo);
      // A preset pins the whole look the live app ships at that tier (PR
      // #448 follow-up): the soft-lighting settings plus the softened
      // contact AO and the shadow sliders. Scenarios without ao_preset
      // keep the legacy neutral defaults their goldens pin.
      gfx::ApplyLightingPreset(parsed, &debug->lighting, &debug->thermalAo,
                               &debug->thermalShadowVisibility, &debug->thermalShadowDarkness);
    } else {
      std::fprintf(stderr, "unknown AO preset '%s' (off/mobile/desktop/ultra)\n",
                   preset.c_str());
    }
  }
  if (mode == "ssao") {
    debug->voxelAo.enabled = false;
    debug->voxelAo.ssao = true;
  } else if (mode == "voxel") {
    debug->voxelAo.enabled = true;
    debug->voxelAo.ssao = false;
  } else if (mode == "hybrid") {
    debug->voxelAo.enabled = true;
    debug->voxelAo.ssao = true;
  } else if (!mode.empty()) {
    std::fprintf(stderr, "unknown AO mode '%s' (ssao/voxel/hybrid)\n", mode.c_str());
  }
}

// One ffmpeg process fed raw RGB frames over a pipe, encoding a browser-
// playable VP9 WebM (the PR review page embeds these directly). Realtime
// deadline keeps VP9 encoding fast enough for CI; -b:v 0 makes -crf a pure
// constant-quality target.
class VideoEncoder {
 public:
  bool Open(const fs::path& outPath, int width, int height) {
    fs::create_directories(outPath.parent_path());
    char cmd[1024];
    std::snprintf(cmd, sizeof(cmd),
                  "ffmpeg -loglevel error -y -f rawvideo -pixel_format rgb24 "
                  "-video_size %dx%d -framerate %d -i - -c:v libvpx-vp9 -b:v 0 "
                  "-crf 32 -deadline realtime -cpu-used 5 -row-mt 1 "
                  "-pix_fmt yuv420p \"%s\"",
                  width, height, kVideoFps, outPath.string().c_str());
    pipe_ = popen(cmd, "w");
    frameBytes_ = static_cast<size_t>(width) * height * 3;
    return pipe_ != nullptr;
  }

  bool WriteFrame(const Image& frame) {
    if (!pipe_ || frame.rgb.size() != frameBytes_) return false;
    return std::fwrite(frame.rgb.data(), 1, frameBytes_, pipe_) == frameBytes_;
  }

  // Returns false if ffmpeg exited non-zero (e.g. it's not installed).
  bool Close() {
    if (!pipe_) return true;
    const int status = pclose(pipe_);
    pipe_ = nullptr;
    return status == 0;
  }

 private:
  FILE* pipe_ = nullptr;
  size_t frameBytes_ = 0;
};

// Golden/output directories are keyed by the scenario *file stem* (not the
// YAML `name` field): stable under renames of the display name, unique
// within tests/scenarios/, and derivable for deleted scenarios too.
std::string SanitizedStem(const fs::path& path) {
  std::string stem = path.stem().string();
  for (char& c : stem) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '_') c = '_';
  }
  return stem;
}

struct ScenarioRunStats {
  int failures = 0;
  int comparedImages = 0;
  int updatedImages = 0;
};

// Resident set size in MiB of `pid` (-1 = this process), from /proc statm.
// Best-effort: returns -1 when unavailable (non-Linux, process gone), and the
// timing sidecar then simply omits the memory fields for that frame.
double RssMiB(pid_t pid) {
  char path[64];
  if (pid < 0) {
    std::snprintf(path, sizeof(path), "/proc/self/statm");
  } else {
    std::snprintf(path, sizeof(path), "/proc/%d/statm", static_cast<int>(pid));
  }
  FILE* f = std::fopen(path, "r");
  if (!f) return -1.0;
  long pages = 0, rss = 0;
  const bool ok = std::fscanf(f, "%ld %ld", &pages, &rss) == 2;
  std::fclose(f);
  if (!ok) return -1.0;
  static const double pageMiB = static_cast<double>(sysconf(_SC_PAGESIZE)) / (1024.0 * 1024.0);
  return static_cast<double>(rss) * pageMiB;
}

// Test-control server shared by all scenarios of a --server run.
struct NetSession {
  tactics::testing::ServerProcess server;
  tactics::testing::WsClient control;
  int nextRoom = 0;
};

// Scenarios that use the client-side turn timeline have nothing to round-trip
// through a server (same exclusion as net_scenario_tests).
bool UsesTimeline(const tactics::scenario::Scenario& scenario) {
  using K = tactics::scenario::ScenarioAction::Kind;
  return std::any_of(scenario.steps.begin(), scenario.steps.end(),
                     [](const tactics::scenario::ScenarioStep& st) {
                       if (st.assertion) return st.assertion->timelineTicks.has_value();
                       return st.action->kind == K::TimelineSeek ||
                              st.action->kind == K::TimelinePlay ||
                              st.action->kind == K::TimelinePause;
                     });
}

void RunOneScenario(const fs::path& file, const Options& options, gfx::SceneRenderer& renderer,
                    NetSession* netSession, ScenarioRunStats* stats) {
  const std::string stem = SanitizedStem(file);

  tactics::scenario::Scenario scenario;
  try {
    scenario = tactics::scenario::LoadScenarioFromFile(file.string());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL %s: %s\n", file.string().c_str(), e.what());
    ++stats->failures;
    return;
  }
  NetSession* net = netSession && !UsesTimeline(scenario) ? netSession : nullptr;
  if (netSession && !net) {
    std::printf("NOTE %s uses the client-side timeline; filmed in-process\n", stem.c_str());
  }

  // Start from the same map-fitted view as the app. Scenario camera fields
  // are optional adjustments to that baseline. Nothing perturbs the cameras
  // at runtime, so captures are deterministic.
  // A `camera` script step (PR #436 review) moves a pane to another view
  // with the same baseline-relative fields, so each pane keeps them.
  struct CameraView {
    glm::vec2 target;
    float yaw, pitch, zoom;
  };
  std::array<gfx::OrbitCamera, ui::kPaneCount> cameras;
  std::array<CameraView, ui::kPaneCount> cameraViews;
  const auto placeCamera = [&](gfx::OrbitCamera& camera, const CameraView& view) {
    camera = gfx::OrbitCamera();
    camera.FitToExtent(scenario.scene.mapHalfExtent);
    camera.target = glm::vec3(view.target.x, 0.0f, view.target.y);
    camera.Rotate(glm::radians(view.yaw), glm::radians(view.pitch));
    camera.Zoom(view.zoom);
    camera.Update(1.0e3f);  // Snap any scenario zoom adjustment.
  };
  for (int pane = 0; pane < ui::kPaneCount; ++pane) {
    gfx::OrbitCamera& camera = cameras[pane];
    camera.FitToExtent(scenario.scene.mapHalfExtent);
    const glm::vec2 fitted(camera.target.x, camera.target.z);
    cameraViews[pane] = {scenario.cameraTarget.value_or(fitted), scenario.cameraYawDegrees,
                         scenario.cameraPitchDegrees, scenario.cameraZoom};
    placeCamera(camera, cameraViews[pane]);
  }
  // Glides the pane camera(s) a `camera` step names to its view; `frame`
  // (video mode only) is called after each in-between pose.
  const auto moveCameras = [&](const tactics::scenario::ScenarioAction& action, const std::function<void()>& frame) {
    std::array<CameraView, ui::kPaneCount> from = cameraViews;
    for (int pane = 0; pane < ui::kPaneCount; ++pane) {
      if (action.cameraTeam && PaneTeam(pane) != *action.cameraTeam) continue;
      CameraView& view = cameraViews[pane];
      if (action.cameraTarget) view.target = *action.cameraTarget;
      if (action.cameraYawDegrees) view.yaw = *action.cameraYawDegrees;
      if (action.cameraPitchDegrees) view.pitch = *action.cameraPitchDegrees;
      if (action.cameraZoom) view.zoom = *action.cameraZoom;
    }
    const auto pose = [&](float t) {
      for (int pane = 0; pane < ui::kPaneCount; ++pane) {
        const CameraView& a = from[pane];
        const CameraView& b = cameraViews[pane];
        placeCamera(cameras[pane],
                    {glm::mix(a.target, b.target, t), glm::mix(a.yaw, b.yaw, t),
                     glm::mix(a.pitch, b.pitch, t), glm::mix(a.zoom, b.zoom, t)});
      }
    };
    if (frame) {
      for (int f = 1; f < kFocusGlideFrames; ++f) {
        const float t = static_cast<float>(f) / kFocusGlideFrames;
        pose(t * t * (3.0f - 2.0f * t));
        frame();
      }
    }
    pose(1.0f);
  };

  const int paneWidth = kWindowWidth / 2;

  // Turn timeline (issue #143): every capture draws the HUD timeline strip,
  // as the live app does (RunScenario hands over its recorder/replay
  // controller via hooks.onTimeline below).
  const tactics::TurnTimeline* timelineView = nullptr;
  const tactics::TimelinePlayback* timelinePlayback = nullptr;
  const GameLogic* liveGame = nullptr;  // in-process runner only

  // Issue #110: the scenario (or --fov-shadow-map) picks the FOV overlay
  // path; restored to the CPU default after the scenario.
  const bool shadowMapFov =
      options.forceShadowMapFov || scenario.fovOverlay == tactics::scenario::Scenario::FovOverlay::ShadowMap;
  renderer.SetFovOverlayMode(shadowMapFov ? gfx::FovOverlayMode::ShadowMap
                                          : gfx::FovOverlayMode::CpuAnalytic);
  renderer.SetFovProbeHeight(scenario.fovProbeHeight);
  gfx::RenderDebugOptions renderDebug;
  // Decorative trees are covered separately; keep gameplay goldens unchanged.
  renderDebug.disableTrees = true;
  // Cover styling is hidden in goldens, matching the live default (outline-only).
  renderDebug.coverView = false;
  // Scenarios default to the AO view. Diorama works with any base view.
  renderDebug.diorama = scenario.diorama;
  renderDebug.thermal = scenario.thermal;
  renderDebug.thermalBlackHot = scenario.thermalBlackHot;
  // Ink outlines (NPR over the AO view) only where a scenario asks for them;
  // the default goldens pin the plain AO view.
  renderDebug.npr = scenario.npr;
  renderDebug.nearMissSpheres = scenario.nearMissSpheres;
  renderDebug.nprSettings = gfx::DefaultAppNprSettings();
  // Voxel AO (issue #447): the scenario's `render:` settings, overridden by
  // the --ao-preset/--ao-mode flags. The default stays the pre-#447
  // SSAO-only look every existing golden pins.
  ApplyAoSettings(options.aoPreset.empty() ? scenario.aoPreset : options.aoPreset,
                  options.aoMode.empty() ? scenario.aoMode : options.aoMode, &renderDebug);
  // --bevel on|off: force the soft block-edge bevel (issue #448) over the
  // preset's setting, for before/after captures of one scenario.
  if (options.bevel == "on") renderDebug.lighting.bevel = true;
  if (options.bevel == "off") renderDebug.lighting.bevel = false;
  // --profile: per-pane RenderPane wall time (glFinish before and after)
  // and the number of own living units whose cones were drawn, so the cost
  // per pane and per unit can be read off.
  struct PaneProfile {
    double totalMs = 0.0;
    int frames = 0;
    int unitCones = 0;
  };
  std::array<PaneProfile, ui::kPaneCount> profiles;

  // Optional cursor marker: `progress` runs 0 -> 1 as the ring closes in.
  // Either a world-space click (figure/ground, projected through the pane's
  // camera) or, when `button` is set, a press of the named HUD button at
  // whatever screen position the HUD reports for it this frame.
  struct ClickMarker {
    Team team;
    glm::vec3 world{0.0f};
    float progress = 0.0f;
    const char* button = nullptr;
  };
  // Panes' overlays come from the same BuildPaneOverlays the interactive app
  // uses. Draws both 3D panes, then the same HUD the interactive app builds
  // (ui::DrawHud), then the click marker on the acting team's pane.
  // Each pane draws its own GameLogic: the same one in the in-process runner,
  // each team's own RemoteClient mirror in --server mode.
  using PaneGames = std::array<const GameLogic*, ui::kPaneCount>;
  // A pane's docked panels, rendered alone: the pane's full-height column and
  // the rows [top, bottom) the panels (plus kPanelsMargin) cover in it.
  struct PanelShot {
    Image column;
    int top = 0;
    int bottom = 0;
    Image Cropped() const { return CropRows(column, top, bottom - top); }
  };
  // One captured frame: the whole window with both panes' scenes and HUD
  // minus the docked panels, plus each pane's panels (if it has any).
  struct PaneFrame {
    Image scene;
    std::array<std::optional<PanelShot>, ui::kPaneCount> panels;
  };
  auto renderPanes = [&](const PaneGames& games,
                         const ClickMarker* marker = nullptr) -> PaneFrame {
    // Kept across the pane render loop so the HUD's figure trackers draw
    // from the same fog-of-war set the 3D pane was rendered with.
    std::array<TeamVisibility, ui::kPaneCount> paneVisibility;
    std::array<bool, ui::kPaneCount> paneFogActive{};
    for (int pane = 0; pane < 2; ++pane) {
      const GameLogic& game = *games[pane];
      // Once the live match is over, a replay reveals both teams (as in the app).
      const bool matchOver = liveGame && liveGame->Mode() == InputMode::GameOver;
      const bool fogActive = game.Mode() != InputMode::GameOver && !matchOver;
      const Team team = PaneTeam(pane);
      TeamVisibility& visibility = paneVisibility[pane];
      paneFogActive[pane] = fogActive;
      if (fogActive) visibility = game.ComputeVisibility(team);
      gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(game, team);
      // After the match both teams' FOV is shown to everyone (as in the app).
      overlays.spectatorFov = overlays.spectatorFov || matchOver;
      if (options.profile) {
        glFinish();
        const auto start = std::chrono::steady_clock::now();
        renderer.RenderPane(game, team, fogActive, visibility, cameras[pane], pane * paneWidth,
                            0, paneWidth, kWindowHeight, overlays, 0, renderDebug);
        glFinish();
        const auto end = std::chrono::steady_clock::now();
        PaneProfile& p = profiles[pane];
        p.totalMs += std::chrono::duration<double, std::milli>(end - start).count();
        ++p.frames;
        for (const tactics::Unit& unit : game.GetScene().units) {
          if (unit.alive && unit.team == team) ++p.unitCones;
        }
      } else {
        renderer.RenderPane(game, team, fogActive, visibility, cameras[pane], pane * paneWidth, 0,
                            paneWidth, kWindowHeight, overlays, 0, renderDebug);
      }
    }

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2(static_cast<float>(kWindowWidth), static_cast<float>(kWindowHeight));
    io.DeltaTime = 1.0f / kVideoFps;
    // Each team's pane gets its own HUD, as in its own browser tab. Button
    // positions are collected per pane so a menu-click marker can land on
    // the actual button a player would press.
    std::array<ui::HudLayout, ui::kPaneCount> layouts;
    auto drawHud = [&]() {
      // Thermal scenarios get the same sensor-green HUD as the live app.
      if (renderDebug.thermal) ui::PushThermalHudStyle(renderDebug.thermalBlackHot);
      for (int pane = 0; pane < ui::kPaneCount; ++pane) {
        const GameLogic& g = *games[pane];
        const bool planning =
            g.Mode() != InputMode::Executing && g.Mode() != InputMode::GameOver;
        layouts[pane] = ui::HudLayout{};
        // Figure state trackers on a pinned clock (time 0), so the pulse and
        // marching dashes sit at a fixed phase in every golden.
        ui::DrawFigureTrackers(g, PaneTeam(pane), planning,
                               ui::ComputePaneRect(pane, kWindowWidth), kWindowHeight,
                               cameras[pane], 0.0,
                               paneFogActive[pane] ? &paneVisibility[pane] : nullptr);
        ui::DrawHud(g, PaneTeam(pane), planning, ui::ComputePaneRect(pane, kWindowWidth),
                    kWindowHeight, cameras[pane], &layouts[pane]);
        if (timelineView && timelinePlayback) {
          ui::DrawTimeline(*timelineView, *timelinePlayback, PaneTeam(pane),
                           ui::ComputePaneRect(pane, kWindowWidth), kWindowHeight,
                           &layouts[pane]);
        }
        // Squad profile cards panel (issue #425), opt-in per scenario so
        // pre-panel goldens stay unchanged. Collapse and hover are pinned
        // from the YAML: the headless runner has no real mouse.
        if (scenario.squadPanel) {
          ui::DrawSquadPanel(g, PaneTeam(pane), planning,
                             ui::ComputePaneRect(pane, kWindowWidth), kWindowHeight,
                             cameras[pane], scenario.squadPanelCollapsed,
                             scenario.squadHoverUnit);
        }
      }
      if (renderDebug.thermal) ui::PopThermalHudStyle();
    };
    // Auto-resize windows need a couple of frames to settle on their content
    // size (and stay hidden meanwhile), as they would in the live app; run
    // throw-away frames first so every capture is fully laid out.
    for (int warmup = 0; warmup < 3; ++warmup) {
      ImGui_ImplOpenGL3_NewFrame();
      ImGui::NewFrame();
      drawHud();
      ImGui::EndFrame();
    }
    ImGui_ImplOpenGL3_NewFrame();
    ImGui::NewFrame();
    drawHud();
    if (marker) {
      const int pane = marker->team == Team::Blue ? 0 : 1;
      glm::vec2 p;
      bool haveTarget = true;
      if (marker->button) {
        // HUD button press: use the position the HUD reported this frame.
        // If the button is not on screen (unexpected), skip the marker but
        // still emit the frame so timing stays intact.
        if (const glm::vec2* center = layouts[pane].FindButton(marker->button)) {
          p = *center;
        } else {
          haveTarget = false;
        }
      } else {
        p = ui::WorldToWindow(marker->world, cameras[pane],
                              ui::ComputePaneRect(pane, kWindowWidth), kWindowHeight);
      }
      if (haveTarget) {
        ImDrawList* draw = ImGui::GetForegroundDrawList();
        const ImVec2 c(p.x, p.y);
        const float radius = 18.0f + 60.0f * (1.0f - marker->progress);
        const int alpha = static_cast<int>(140 + 115 * marker->progress);
        // Dark under-stroke keeps the ring readable against any background.
        draw->AddCircle(c, radius, IM_COL32(0, 0, 0, alpha), 48, 9.0f);
        draw->AddCircle(c, radius, IM_COL32(255, 220, 40, alpha), 48, 5.0f);
        draw->AddCircleFilled(c, 7.0f, IM_COL32(0, 0, 0, 255));
        draw->AddCircleFilled(c, 5.0f, IM_COL32(255, 220, 40, 255));
        // Arrow cursor with its tip on the click point.
        const ImVec2 b(c.x + 20, c.y + 36), r(c.x + 36, c.y + 24);
        draw->AddTriangleFilled(c, b, r, IM_COL32(255, 255, 255, 255));
        draw->AddTriangle(c, b, r, IM_COL32(0, 0, 0, 255), 2.5f);
      }
    }
    ImGui::Render();
    const ImDrawData& drawData = *ImGui::GetDrawData();
    // Sort the frame's draw lists: those of docked panel windows (and their
    // child windows), per pane, versus everything else. Each pane's panels
    // span the union of their windows' rows.
    std::array<std::vector<const ImDrawList*>, ui::kPaneCount> dockedLists;
    std::array<std::optional<std::pair<float, float>>, ui::kPaneCount> dockedRows;
    for (const ImGuiWindow* window : ImGui::GetCurrentContext()->Windows) {
      if (!window->Active || window->Hidden || !window->RootWindow ||
          !ui::IsDockedPanelWindow(window->RootWindow->Name)) {
        continue;
      }
      const int pane = window->RootWindow->Pos.x >= static_cast<float>(paneWidth) ? 1 : 0;
      dockedLists[pane].push_back(window->DrawList);
      const float top = window->Pos.y, bottom = window->Pos.y + window->Size.y;
      auto& rows = dockedRows[pane];
      rows = rows ? std::make_pair(std::min(rows->first, top), std::max(rows->second, bottom))
                  : std::make_pair(top, bottom);
    }
    auto isDocked = [&](const ImDrawList* list, int pane) {
      const auto& lists = dockedLists[pane];
      return std::find(lists.begin(), lists.end(), list) != lists.end();
    };
    auto subset = [&](auto keep) {
      ImDrawData out = drawData;
      out.CmdLists.clear();
      out.CmdListsCount = out.TotalVtxCount = out.TotalIdxCount = 0;
      for (ImDrawList* list : drawData.CmdLists) {
        if (!keep(list)) continue;
        out.CmdLists.push_back(list);
        ++out.CmdListsCount;
        out.TotalVtxCount += list->VtxBuffer.Size;
        out.TotalIdxCount += list->IdxBuffer.Size;
      }
      return out;
    };
    ImDrawData sceneData =
        subset([&](const ImDrawList* list) { return !isDocked(list, 0) && !isDocked(list, 1); });
    ImGui_ImplOpenGL3_RenderDrawData(&sceneData);
    PaneFrame frame;
    frame.scene = CaptureFramebuffer(kWindowWidth, kWindowHeight);
    for (int pane = 0; pane < ui::kPaneCount; ++pane) {
      if (dockedLists[pane].empty()) continue;
      GLfloat clear[4];
      glGetFloatv(GL_COLOR_CLEAR_VALUE, clear);
      glDisable(GL_SCISSOR_TEST);
      glClearColor(kPanelsBackground[0], kPanelsBackground[1], kPanelsBackground[2], 1.0f);
      glClear(GL_COLOR_BUFFER_BIT);
      glClearColor(clear[0], clear[1], clear[2], clear[3]);
      ImDrawData panelsData = subset([&](const ImDrawList* list) { return isDocked(list, pane); });
      ImGui_ImplOpenGL3_RenderDrawData(&panelsData);
      PanelShot shot;
      shot.column = CaptureFramebuffer(paneWidth, kWindowHeight, pane * paneWidth);
      shot.top = std::max(0, static_cast<int>(std::floor(dockedRows[pane]->first)) - kPanelsMargin);
      shot.bottom = std::min(kWindowHeight,
                             static_cast<int>(std::ceil(dockedRows[pane]->second)) + kPanelsMargin);
      frame.panels[pane] = std::move(shot);
    }
    return frame;
  };
  auto renderBothPanes = [&](const GameLogic& game, const ClickMarker* marker = nullptr) {
    return renderPanes({&game, &game}, marker);
  };

  std::array<VideoEncoder, 2> encoders;
  bool videoOk = true;
  if (options.video) {
    for (int pane = 0; pane < 2; ++pane) {
      const fs::path videoPath =
          options.outDir / stem / (std::string(TeamName(PaneTeam(pane))) + ".webm");
      if (!encoders[pane].Open(videoPath, paneWidth, kWindowHeight)) {
        std::fprintf(stderr, "FAIL %s: could not start ffmpeg for %s\n", stem.c_str(),
                     videoPath.string().c_str());
        videoOk = false;
      }
    }
  }

  // Each pane's panels-only video (<team>_panels.webm), opened on the first
  // frame once its panels' rows are known (encoder frames are fixed-size; the
  // panels' footprint is fixed per scenario). Kept frame-for-frame in step
  // with the pane's view video: a frame without panels encodes a blank strip.
  std::array<VideoEncoder, 2> panelEncoders;
  std::array<std::optional<std::pair<int, int>>, 2> panelVideoRows;  // (top, height)

  int imageFailures = 0;
  // Frames fed to the (per-team, frame-identical) encoders so far, and the
  // frame count at each completed action: both panes advance in lockstep, so
  // one counter indexes either video. Written out as timing.json next to the
  // webm files for the review page's breakdown sync / click-to-seek.
  int framesWritten = 0;
  std::vector<std::pair<int, int>> actionFrames;  // (completedActions, framesWritten)
  // Wall-clock ms spent producing each captured frame (render + readback), in
  // frame order: the encoded rate is constant, this is what varies.
  std::vector<double> frameMs;
  // RSS sampled at each captured frame (parallel to frameMs), separating the
  // client side (this process: the game mirrors plus the renderer/encoder,
  // i.e. what a player's app carries) from the spawned server process in
  // --server runs. -1 marks a failed sample.
  std::vector<double> clientMiB;
  std::vector<double> serverMiB;
  tactics::scenario::PlaybackHooks hooks;
  // --server: services the rig's sockets after every captured frame, so a
  // long software-GL render stretch (a rendered round, hold frames, camera
  // glides) never leaves the server's keepalive pings unanswered -- the
  // server drops a connection silent for 60 s, which cut videos short with
  // "blue barrier timed out" (issue #449).
  std::function<void()> serviceNet;
  // Declared outside the `if`: the hooks below outlive its scope.
  auto writePaneFrames = [&](const PaneGames& games, const ClickMarker* marker) {
    const Uint64 t0 = SDL_GetPerformanceCounter();
    const PaneFrame frame = renderPanes(games, marker);
    frameMs.push_back(1000.0 * static_cast<double>(SDL_GetPerformanceCounter() - t0) /
                      static_cast<double>(SDL_GetPerformanceFrequency()));
    clientMiB.push_back(RssMiB(-1));
    if (net) serverMiB.push_back(RssMiB(net->server.pid));
    for (int pane = 0; pane < 2; ++pane) {
      if (!encoders[pane].WriteFrame(CropColumns(frame.scene, pane * paneWidth, paneWidth))) {
        videoOk = false;
      }
      const std::optional<PanelShot>& panels = frame.panels[pane];
      std::optional<std::pair<int, int>>& rows = panelVideoRows[pane];
      if (!rows && panels && framesWritten == 0) {
        // yuv420p needs an even height: grow downwards, else upwards.
        int top = panels->top, height = panels->bottom - panels->top;
        if (height % 2 != 0) {
          if (top + height < kWindowHeight) ++height; else --top, ++height;
        }
        const fs::path path =
            options.outDir / stem / (std::string(TeamName(PaneTeam(pane))) + "_panels.webm");
        if (!panelEncoders[pane].Open(path, paneWidth, height)) videoOk = false;
        rows = std::make_pair(top, height);
      }
      if (rows) {
        Image strip;
        if (panels) {
          strip = CropRows(panels->column, rows->first, rows->second);
        } else {
          strip.width = paneWidth;
          strip.height = rows->second;
          strip.rgb.resize(static_cast<size_t>(strip.width) * strip.height * 3);
          for (size_t i = 0; i < strip.rgb.size(); ++i) {
            strip.rgb[i] = static_cast<unsigned char>(kPanelsBackground[i % 3] * 255.0f + 0.5f);
          }
        }
        if (!panelEncoders[pane].WriteFrame(strip)) videoOk = false;
      }
    }
    ++framesWritten;
    if (serviceNet) serviceNet();
  };
  auto writeVideoFrame = [&](const GameLogic& game, const ClickMarker* marker) {
    writePaneFrames({&game, &game}, marker);
  };
  if (options.video && videoOk) {
    hooks.tickSeconds = 1.0f / kVideoFps;
    hooks.holdFramesAfterAction = kHoldFrames;
    hooks.onFrame = [&](const GameLogic& game) { writeVideoFrame(game, nullptr); };
    // Show the cursor landing on the figure/ground point before the click
    // takes effect, instead of jump-cutting between states.
    hooks.onClick = [&](const GameLogic& game, Team team, const glm::vec3& worldPoint) {
      for (int i = 0; i < kClickFrames; ++i) {
        const float progress = std::min(1.0f, static_cast<float>(i + 1) / (kClickFrames * 0.7f));
        const ClickMarker marker{team, worldPoint, progress};
        writeVideoFrame(game, &marker);
      }
    };
    // Same treatment for HUD action-menu presses (Move/Shoot/Pass/Cancel):
    // the menu is visible in the pre-press state, so the marker closes in on
    // the actual button before the choice takes effect.
    hooks.onMenuClick = [&](const GameLogic& game, Team team, const char* button) {
      for (int i = 0; i < kClickFrames; ++i) {
        ClickMarker marker;
        marker.team = team;
        marker.progress = std::min(1.0f, static_cast<float>(i + 1) / (kClickFrames * 0.7f));
        marker.button = button;
        writeVideoFrame(game, &marker);
      }
    };
  }
  if (options.video && videoOk) {
    hooks.onMoveFrontier = [&](const GameLogic& game, Team) { writeVideoFrame(game, nullptr); };
  }
  // Double-click on a figure: ease that team's pane camera over the unit's
  // movement frontier (same FocusOn call as main.cpp). Video mode records
  // the glide; either way the camera is then settled so the post-action
  // golden is the converged framing.
  hooks.onFocus = [&](const GameLogic& game, int unitId, Team team) {
    const tactics::Unit* unit = game.FindUnit(unitId);
    if (!unit) return;
    gfx::OrbitCamera& camera = cameras[team == Team::Blue ? 0 : 1];
    camera.FocusOn(unit->position,
                   unit->MoveBudget() + 2.0f * tactics::constants::kAgentRadius);
    if (options.video && videoOk) {
      for (int i = 0; i < kFocusGlideFrames; ++i) {
        camera.Update(1.0f / kVideoFps);
        writeVideoFrame(game, nullptr);
      }
    }
    camera.Update(1.0e3f);
  };
  hooks.onCamera = [&](const GameLogic& game, const tactics::scenario::ScenarioAction& action) {
    moveCameras(action, options.video && videoOk
                            ? std::function<void()>([&] { writeVideoFrame(game, nullptr); })
                            : std::function<void()>());
  };
  hooks.onTimeline = [&](const tactics::TurnTimeline& timeline,
                         const tactics::TimelinePlayback& playback) {
    timelineView = &timeline;
    timelinePlayback = &playback;
  };
  hooks.onLiveGame = [&](const GameLogic& live) { liveGame = &live; };
  hooks.onActionComplete = [&](const GameLogic& game, int turn) {
    // The holds for this action have already been emitted, so framesWritten
    // is the exclusive end of the action's video segment (turn 0 = the
    // initial-state hold).
    if (options.video && videoOk) actionFrames.emplace_back(turn, framesWritten);
    const PaneFrame frame = renderBothPanes(game);
    // Each pane's view golden (turn_NN_<team>.png) and, when it has docked
    // panels, their panels-only golden (turn_NN_<team>_panels.png).
    auto checkImage = [&](const Image& paneImage, const char* shot) {
      const fs::path goldenPath = options.goldensDir / stem / shot;
      if (options.updateBaselines) {
        if (SavePng(goldenPath, paneImage)) {
          ++stats->updatedImages;
        } else {
          std::fprintf(stderr, "FAIL %s: could not write golden %s\n", stem.c_str(),
                       goldenPath.string().c_str());
          ++imageFailures;
        }
        return;
      }
      if (options.skipGoldens) return;

      ++stats->comparedImages;
      Image golden;
      if (!LoadPng(goldenPath, &golden)) {
        std::fprintf(stderr,
                     "FAIL %s %s: golden %s missing/unreadable (run "
                     "scripts/update_golden_baselines.sh to regenerate)\n",
                     stem.c_str(), shot, goldenPath.string().c_str());
        ++imageFailures;
        return;
      }
      const DiffResult diff = DiffImages(golden, paneImage, options.pixelThreshold);
      if (diff.sizeMismatch || diff.Fraction() > options.maxDiffFraction) {
        const fs::path actualPath = options.outDir / stem / (std::string(shot) + ".actual.png");
        SavePng(actualPath, paneImage);
        if (!diff.sizeMismatch) {
          SavePng(options.outDir / stem / (std::string(shot) + ".diff.png"), diff.diffImage);
        }
        const std::string reason =
            diff.sizeMismatch
                ? std::string("golden has different dimensions")
                : std::to_string(diff.Fraction() * 100.0) + "% of pixels differ";
        std::fprintf(stderr,
                     "FAIL %s %s: %s (threshold %d, budget %.4f%%); actual/diff written under "
                     "%s\n",
                     stem.c_str(), shot, reason.c_str(), options.pixelThreshold,
                     options.maxDiffFraction * 100.0, (options.outDir / stem).string().c_str());
        ++imageFailures;
      }
    };
    for (int pane = 0; pane < 2; ++pane) {
      const char* team = TeamName(PaneTeam(pane));
      char shot[64];
      std::snprintf(shot, sizeof(shot), "turn_%02d_%s.png", turn, team);
      checkImage(CropColumns(frame.scene, pane * paneWidth, paneWidth), shot);
      if (frame.panels[pane]) {
        std::snprintf(shot, sizeof(shot), "turn_%02d_%s_panels.png", turn, team);
        checkImage(frame.panels[pane]->Cropped(), shot);
      }
    }
  };

  // --server: instead of one in-process GameLogic, play the script through a
  // real server with one RemoteClient per team and film each team's own
  // client mirror, so the video shows exactly what a connected browser tab
  // would (server fog filtering, replayed rounds, tracers).
  auto runThroughServer = [&]() {
    using tactics::scenario::ScenarioAction;
    tactics::scenario::ScenarioResult result;
    const std::string room = "vis" + std::to_string(net->nextRoom++);
    std::string error;
    // The server drops a silent connection after its idle timeout (60 s), and
    // in-process (timeline) scenarios leave the control tap unpolled for that
    // long. Notice a dropped tap and reconnect before using it.
    {
      std::vector<std::string> sink;
      net->control.Poll(0, &sink);
      if (!net->control.open()) {
        net->control.Close();
        if (!net->control.Connect(net->server.controlPort, &error)) {
          result.failures.push_back("control tap reconnect failed: " + error);
          return result;
        }
      }
    }
    if (!tactics::testing::LoadRoom(net->control, scenario, room, &error)) {
      result.failures.push_back(error);
      return result;
    }
    tactics::testing::Rig rig(net->server.gamePort, &net->control, &net->server);
    serviceNet = [&rig] { rig.KeepAlive(); };
    struct ClearOnExit {
      std::function<void()>& f;
      ~ClearOnExit() { f = nullptr; }
    } clearServiceNet{serviceNet};
    rig.maxPlayoutFrames = kMaxRoundPlaybackSeconds * kVideoFps;
    // Every recorded frame services the sockets first, as the live app's
    // frame loop does. Under software rendering a frame can take seconds;
    // without this the server's ping goes unanswered during long planning
    // holds or round playbacks and it drops the connection as idle after
    // 60 s -- the "server stopped answering" hangs of issue #474.
    auto drawMarkerFrame = [&](const ClickMarker* marker) {
      rig.Pump(0);
      writePaneFrames({&rig.Blue().game, &rig.Red().game}, marker);
    };
    auto drawFrame = [&] { drawMarkerFrame(nullptr); };
    // Advance both mirrors one frame the way main.cpp's loop does: a client
    // skips GameLogic::Update while a round plays back (snapshots pose it;
    // Rig::PlayOut), and runs it every other frame -- so planning-time
    // animation (idle, the cover-pose blend easing in the moment a figure
    // stops on a cover tile) behaves exactly as in the live game.
    auto tickMirrors = [&](float dt) {
      for (tactics::testing::Player* p : {&rig.Blue(), &rig.Red()}) {
        if (p->game.Mode() != InputMode::Executing) p->game.Update(dt);
        p->game.UpdateSightingMemory(dt);
      }
    };
    auto hold = [&] {
      for (int i = 0; i < kHoldFrames; ++i) {
        tickMirrors(1.0f / kVideoFps);
        drawFrame();
      }
    };
    auto done = [&] {
      for (auto& f : rig.failures) result.failures.push_back(f);
      return !result.failures.empty();
    };
    if (!rig.Join(scenario, room)) {
      done();
      return result;
    }
    for (Team team : {Team::Blue, Team::Red}) {
      tactics::testing::Player& p = rig.For(team);
      tactics::scenario::ApplyScenarioReactions(scenario, &p.game, team);
      p.game.SetFigureOverlapCheckEnabled(scenario.rejectFigureOverlap);
      if (!rig.Sync(p)) {
        done();
        return result;
      }
    }
    rig.playDt = 1.0f / kVideoFps;
    if (options.video && videoOk) rig.onFrame = drawFrame;
    // The same presentation hooks the in-process runner films with, so a
    // --server video shows the identical planning flow a real player drives:
    // click the figure, press "Move", hold on the movement range, click the
    // destination, press "Done" (and likewise for shots and passes). Each
    // lambda draws both mirrors' panes; the acting mirror carries the
    // selection/menu state the marker points at.
    tactics::scenario::PlaybackHooks serverHooks;
    if (options.video && videoOk) {
      serverHooks.tickSeconds = 1.0f / kVideoFps;
      serverHooks.holdFramesAfterAction = kHoldFrames;
      serverHooks.onMoveFrontier = [&](const GameLogic&, Team team) {
        // ExecuteAction's hold loop ticks the acting mirror; keep the other
        // pane's planning animation running too, as its player's app would.
        tactics::testing::Player& other = rig.For(team == Team::Blue ? Team::Red : Team::Blue);
        if (other.game.Mode() != InputMode::Executing) other.game.Update(1.0f / kVideoFps);
        other.game.UpdateSightingMemory(1.0f / kVideoFps);
        drawFrame();
      };
      serverHooks.onClick = [&](const GameLogic&, Team team, const glm::vec3& worldPoint) {
        for (int i = 0; i < kClickFrames; ++i) {
          const float progress =
              std::min(1.0f, static_cast<float>(i + 1) / (kClickFrames * 0.7f));
          const ClickMarker marker{team, worldPoint, progress};
          drawMarkerFrame(&marker);
        }
      };
      serverHooks.onMenuClick = [&](const GameLogic&, Team team, const char* button) {
        for (int i = 0; i < kClickFrames; ++i) {
          ClickMarker marker;
          marker.team = team;
          marker.progress = std::min(1.0f, static_cast<float>(i + 1) / (kClickFrames * 0.7f));
          marker.button = button;
          drawMarkerFrame(&marker);
        }
      };
    }
    int completed = 0;
    auto finishAction = [&] {
      if (!options.video || !videoOk) return;
      hold();
      actionFrames.emplace_back(completed, framesWritten);
    };
    finishAction();
    for (int i = 0; i < static_cast<int>(scenario.steps.size()); ++i) {
      const auto& step = scenario.steps[i];
      // Assertions are checked against the server's state by the
      // net_scenario_tests target; this runner only films the script.
      if (!step.action) continue;
      const ScenarioAction& action = *step.action;
      if (action.kind == ScenarioAction::Kind::Commit) {
        // Either pane has the button; show the press in Blue's, as the
        // in-process runner does.
        if (serverHooks.onMenuClick) {
          serverHooks.onMenuClick(rig.Blue().game, Team::Blue, "Commit Round");
        }
        rig.Commit();
      } else if (action.kind == ScenarioAction::Kind::NewGame) {
        rig.NewMatch();
      } else if (action.kind == ScenarioAction::Kind::Wait) {
        // Client-side time passing, ticked as the app's frame loop would.
        const float step = options.video && videoOk ? 1.0f / kVideoFps : 0.05f;
        for (float t = 0.0f; t < action.playSeconds - 1e-4f; t += step) {
          tickMirrors(step);
          if (options.video && videoOk) drawFrame();
        }
      } else if (action.kind == ScenarioAction::Kind::Camera) {
        moveCameras(action, options.video && videoOk ? std::function<void()>(drawFrame)
                                                     : std::function<void()>());
      } else if (action.kind == ScenarioAction::Kind::Bomb) {
        // Debug bomb (issue #350): the server detonates; the filmed mirrors
        // pick the world delta up from the broadcast.
        std::string error;
        if (!tactics::testing::ControlBomb(net->control, room, action, &error)) {
          result.failures.push_back("step " + std::to_string(i) + ": " + error);
          break;
        }
        for (Team team : {Team::Blue, Team::Red}) rig.Sync(rig.For(team));
      } else {
        const tactics::Unit* actor = nullptr;
        for (const tactics::Unit& u : scenario.scene.units) {
          if (u.id == action.actor) actor = &u;
        }
        if (!actor) {
          result.failures.push_back("step " + std::to_string(i) + ": unknown actor");
          break;
        }
        tactics::testing::Player& p = rig.For(actor->team);
        const bool ok = tactics::scenario::ExecuteAction(p.game, scenario.scene, action, i,
                                                         &result, serverHooks);
        if (ok) rig.Sync(p);
        if (ok && action.kind == ScenarioAction::Kind::Focus) {
          if (const tactics::Unit* unit = p.game.FindUnit(action.actor)) {
            gfx::OrbitCamera& camera = cameras[actor->team == Team::Blue ? 0 : 1];
            camera.FocusOn(unit->position,
                           unit->MoveBudget() + 2.0f * tactics::constants::kAgentRadius);
            for (int f = 0; f < kFocusGlideFrames && options.video && videoOk; ++f) {
              camera.Update(1.0f / kVideoFps);
              drawFrame();
            }
            camera.Update(1.0e3f);
          }
        }
      }
      if (done()) break;
      ++completed;
      finishAction();
    }
    return result;
  };

  const auto result =
      net ? runThroughServer() : tactics::scenario::RunScenario(scenario, hooks);

  if (options.profile) {
    for (int pane = 0; pane < ui::kPaneCount; ++pane) {
      const PaneProfile& p = profiles[pane];
      if (p.frames == 0) continue;
      std::printf("PROFILE %s %s fov=%s panes=%d avg_ms=%.2f avg_units=%.2f\n", stem.c_str(),
                  TeamName(PaneTeam(pane)), shadowMapFov ? "shadow_map" : "cpu", p.frames,
                  p.totalMs / p.frames, static_cast<double>(p.unitCones) / p.frames);
    }
  }
  if (!clientMiB.empty()) {
    auto peak = [](const std::vector<double>& v) {
      double m = 0.0;
      for (double x : v) m = std::max(m, x);
      return m;
    };
    std::printf("MEMORY %s frames=%zu client_peak_mib=%.1f", stem.c_str(), clientMiB.size(),
                peak(clientMiB));
    if (!serverMiB.empty()) std::printf(" server_peak_mib=%.1f", peak(serverMiB));
    std::printf("\n");
  }
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::CpuAnalytic);
  renderer.SetFovProbeHeight(0.0f);

  if (options.video) {
    for (auto& encoder : encoders) {
      if (!encoder.Close()) videoOk = false;
    }
    for (auto& encoder : panelEncoders) {
      if (!encoder.Close()) videoOk = false;
    }
    if (!videoOk) {
      std::fprintf(stderr, "FAIL %s: video encoding failed (is ffmpeg installed?)\n",
                   stem.c_str());
    } else {
      // Sidecar mapping each completed action to its segment-end frame in
      // either team's video (both are frame-identical in time). A missing or
      // unwritable sidecar only degrades the review page's sync, so it does
      // not fail the scenario.
      const fs::path timingPath = options.outDir / stem / "timing.json";
      fs::create_directories(timingPath.parent_path());
      if (FILE* f = std::fopen(timingPath.string().c_str(), "w")) {
        std::fprintf(f, "{\"fps\": %d, \"actions\": [", kVideoFps);
        for (size_t i = 0; i < actionFrames.size(); ++i) {
          std::fprintf(f, "%s{\"index\": %d, \"frame\": %d, \"time\": %.3f}", i ? ", " : "",
                       actionFrames[i].first, actionFrames[i].second,
                       static_cast<double>(actionFrames[i].second) / kVideoFps);
        }
        // Per-frame production cost for the review page's timing graph, plus
        // the RSS sampled at that frame: client_mib is this (client) process,
        // server_mib the spawned server of a --server run. Fields are omitted
        // where sampling failed; readers treat them as optional.
        std::fprintf(f, "], \"frames\": [");
        for (size_t i = 0; i < frameMs.size(); ++i) {
          std::fprintf(f, "%s{\"frame\": %zu, \"ms\": %.2f", i ? ", " : "", i + 1, frameMs[i]);
          if (i < clientMiB.size() && clientMiB[i] >= 0.0) {
            std::fprintf(f, ", \"client_mib\": %.1f", clientMiB[i]);
          }
          if (i < serverMiB.size() && serverMiB[i] >= 0.0) {
            std::fprintf(f, ", \"server_mib\": %.1f", serverMiB[i]);
          }
          std::fprintf(f, "}");
        }
        std::fprintf(f, "]}\n");
        std::fclose(f);
      } else {
        std::fprintf(stderr, "WARN %s: could not write %s\n", stem.c_str(),
                     timingPath.string().c_str());
      }
    }
  }

  const bool logicPassed = result.Passed();
  if (!logicPassed) {
    std::fprintf(stderr, "FAIL %s (%s): scenario script failed during visual playback:\n",
                 scenario.name.c_str(), file.string().c_str());
    for (const auto& msg : result.failures) std::fprintf(stderr, "  %s\n", msg.c_str());
  }
  if (!logicPassed || imageFailures > 0 || (options.video && !videoOk)) {
    ++stats->failures;
  } else {
    std::printf("PASS %s (%s)\n", scenario.name.c_str(), file.string().c_str());
  }
}

bool ParseArgs(int argc, char** argv, Options* options) {
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto NextValue = [&](const char* flag) -> const char* {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s requires a value\n", flag);
        return nullptr;
      }
      return argv[++i];
    };
    if (arg == "--shard") {
      const char* v = NextValue("--shard");
      if (!v) return false;
      if (std::sscanf(v, "%d/%d", &options->shardIndex, &options->shardCount) != 2 ||
          options->shardIndex < 0 || options->shardIndex >= options->shardCount) {
        std::fprintf(stderr, "bad --shard (want i/N, 0 <= i < N)\n");
        return false;
      }
    } else if (arg == "--goldens-dir") {
      const char* v = NextValue("--goldens-dir");
      if (!v) return false;
      options->goldensDir = v;
    } else if (arg == "--out-dir") {
      const char* v = NextValue("--out-dir");
      if (!v) return false;
      options->outDir = v;
    } else if (arg == "--update-baselines") {
      options->updateBaselines = true;
    } else if (arg == "--skip-goldens") {
      options->skipGoldens = true;
    } else if (arg == "--server") {
      const char* v = NextValue("--server");
      if (!v) return false;
      options->serverBinary = v;
    } else if (arg == "--video") {
      options->video = true;
    } else if (arg == "--fov-shadow-map") {
      options->forceShadowMapFov = true;
    } else if (arg == "--ao-preset") {
      const char* v = NextValue("--ao-preset");
      if (!v) return false;
      options->aoPreset = v;
    } else if (arg == "--ao-mode") {
      const char* v = NextValue("--ao-mode");
      if (!v) return false;
      options->aoMode = v;
    } else if (arg == "--bevel") {
      const char* v = NextValue("--bevel");
      if (!v) return false;
      options->bevel = v;
      if (options->bevel != "on" && options->bevel != "off") {
        std::fprintf(stderr, "--bevel takes on or off\n");
        return false;
      }
    } else if (arg == "--profile") {
      options->profile = true;
    } else if (arg == "--pixel-threshold") {
      const char* v = NextValue("--pixel-threshold");
      if (!v) return false;
      options->pixelThreshold = std::atoi(v);
    } else if (arg == "--max-diff-fraction") {
      const char* v = NextValue("--max-diff-fraction");
      if (!v) return false;
      options->maxDiffFraction = std::atof(v);
    } else if (arg == "--help" || arg == "-h") {
      std::printf(
          "usage: tactics_visual_tests [--update-baselines] [--skip-goldens] [--video]\n"
          "         [--server tbgwaf_server_testctl] [--shard i/N]\n"
          "         [--fov-shadow-map] [--profile]\n"
          "         [--ao-preset off|mobile|desktop|ultra] [--ao-mode ssao|voxel|hybrid]\n"
          "         [--bevel on|off]\n"
          "         [--goldens-dir DIR] [--out-dir DIR] [--pixel-threshold N]\n"
          "         [--max-diff-fraction F] [scenario.yaml ...]\n"
          "Runs all scenarios under tests/scenarios/ when none are listed.\n"
          "--fov-shadow-map forces the issue #110 shadow-map FOV mask for every\n"
          "scenario (goldens then won't match); --profile prints per-pane render\n"
          "timings.\n");
      return false;
    } else if (!arg.empty() && arg[0] == '-') {
      std::fprintf(stderr, "unknown flag %s (try --help)\n", arg.c_str());
      return false;
    } else {
      options->scenarios.push_back(arg);
    }
  }

  if (options->scenarios.empty()) {
    const fs::path scenarioDir = "tests/scenarios";
    if (!fs::is_directory(scenarioDir)) {
      std::fprintf(stderr, "no scenarios listed and %s not found\n",
                   scenarioDir.string().c_str());
      return false;
    }
    for (const auto& entry : fs::directory_iterator(scenarioDir)) {
      if (!entry.is_regular_file()) continue;
      const auto ext = entry.path().extension();
      if (ext == ".yaml" || ext == ".yml") options->scenarios.push_back(entry.path());
    }
    std::sort(options->scenarios.begin(), options->scenarios.end());
  }
  std::vector<fs::path> shard;
  for (size_t i = options->shardIndex; i < options->scenarios.size(); i += options->shardCount) {
    shard.push_back(options->scenarios[i]);
  }
  options->scenarios = std::move(shard);
  if (options->scenarios.empty()) {
    std::fprintf(stderr, "no scenario YAML files to run\n");
    return false;
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  Options options;
  if (!ParseArgs(argc, argv, &options)) return 1;

  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
    return 1;
  }
  // Same GL setup as the interactive app so the captures exercise the
  // identical context configuration (ES 3.0 over EGL, depth+stencil).
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
  SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

  SDL_Window* window =
      SDL_CreateWindow("tbgwaf visual tests", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                       kWindowWidth, kWindowHeight, SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
  if (!window) {
    std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
    SDL_Quit();
    return 1;
  }
  SDL_GLContext glContext = SDL_GL_CreateContext(window);
  if (!glContext) {
    std::fprintf(stderr, "SDL_GL_CreateContext failed: %s\n", SDL_GetError());
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }

  int drawableWidth = 0, drawableHeight = 0;
  SDL_GL_GetDrawableSize(window, &drawableWidth, &drawableHeight);
  if (drawableWidth != kWindowWidth || drawableHeight != kWindowHeight) {
    // Captures/goldens are only comparable at the fixed reference size.
    std::fprintf(stderr, "drawable size %dx%d != required %dx%d\n", drawableWidth, drawableHeight,
                 kWindowWidth, kWindowHeight);
    return 1;
  }

  IMGUI_CHECKVERSION();
  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;

  ScenarioRunStats stats;
  std::unique_ptr<NetSession> netSession;
  if (!options.serverBinary.empty()) {
    // Goldens are of the in-process render; --server is for filming.
    if (!options.skipGoldens && !options.updateBaselines) {
      std::fprintf(stderr, "--server requires --skip-goldens (it only records video)\n");
      return 1;
    }
    signal(SIGPIPE, SIG_IGN);
    netSession = std::make_unique<NetSession>();
    std::string error;
    if (!netSession->server.Start(options.serverBinary, &error) ||
        !netSession->control.Connect(netSession->server.controlPort, &error)) {
      std::fprintf(stderr, "FAIL: could not start server: %s\n", error.c_str());
      netSession->server.Stop();
      return 1;
    }
  }
  for (const auto& file : options.scenarios) {
    // ImGui without the SDL backend: no input, we set DisplaySize/DeltaTime
    // ourselves per frame, so the HUD renders deterministically. A context
    // per scenario: window state (a collapsed panel keeps its last expanded
    // width) must not depend on which scenarios ran earlier in this shard.
    ImGui::CreateContext();
    ImGui::StyleColorsDark();
    ImGui::GetIO().IniFilename = nullptr;
    ImGui_ImplOpenGL3_Init("#version 300 es");
    RunOneScenario(file, options, renderer, netSession.get(), &stats);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui::DestroyContext();
  }
  if (netSession) {
    netSession->control.Send(R"({"t":"shutdown"})");
    std::vector<std::string> sink;
    netSession->control.Poll(200, &sink);
    netSession->server.Stop();
  }

  renderer.Destroy();
  SDL_GL_DeleteContext(glContext);
  SDL_DestroyWindow(window);
  SDL_Quit();

  if (options.updateBaselines) {
    std::printf("Updated %d golden image(s) under %s\n", stats.updatedImages,
                options.goldensDir.string().c_str());
  } else if (!options.skipGoldens) {
    std::printf("Compared %d golden image(s)\n", stats.comparedImages);
  }
  if (stats.failures > 0) {
    std::fprintf(stderr, "%d of %zu scenario(s) failed.\n", stats.failures,
                 options.scenarios.size());
    return 1;
  }
  std::printf("All %zu scenario(s) passed.\n", options.scenarios.size());
  return 0;
}
