// Planning-phase frame profiler (issue #400 follow-up): frame cost of the
// planning state as plans accumulate -- move ghosts (ghost FOV mask passes),
// planned shot cones, peeks -- against the empty-plan baseline, with the FOV
// overlay on and off. Manual-run only, like the performance suite:
//
//   xvfb-run --auto-servernum ./build/tactics_planning_profile [seed] [frames]

#include <SDL.h>
#include <GLES3/gl3.h>

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/Visibility.h"
#include "gfx/Camera.h"
#include "gfx/MoveMarkerGeometry.h"
#include "gfx/SceneRenderer.h"

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kPaneCount = 2;

struct Sample {
  double frameMs = 0.0;
  int drawCalls = 0;       // Both panes, one frame.
  long long triangles = 0; // Both panes, one frame.
};

Sample RenderFrames(gfx::SceneRenderer* renderer, const tactics::GameLogic& game,
                    gfx::OrbitCamera* cameras, int frames, bool disableFov) {
  std::array<tactics::TeamVisibility, kPaneCount> visibility;
  visibility[0] = game.ComputeVisibility(tactics::Team::Blue);
  visibility[1] = game.ComputeVisibility(tactics::Team::Red);
  const tactics::Team teams[kPaneCount] = {tactics::Team::Blue, tactics::Team::Red};
  Sample sample;
  glFinish();
  const Uint64 start = SDL_GetPerformanceCounter();
  for (int f = 0; f < frames; ++f) {
    gfx::RenderFrameStats stats;
    gfx::RenderDebugOptions debug;
    debug.disableFov = disableFov;
    debug.stats = &stats;
    for (int pane = 0; pane < kPaneCount; ++pane) {
      renderer->RenderPane(game, teams[pane], /*fogActive=*/true, visibility[pane],
                           cameras[pane], pane * (kWindowWidth / kPaneCount), 0,
                           kWindowWidth / kPaneCount, kWindowHeight,
                           gfx::BuildPaneOverlays(game, teams[pane]), 0, debug);
    }
    SDL_GL_SwapWindow(SDL_GL_GetCurrentWindow());
    glFinish();
    sample.drawCalls = stats.drawCalls;
    sample.triangles = stats.triangles;
  }
  const Uint64 end = SDL_GetPerformanceCounter();
  sample.frameMs = 1000.0 * static_cast<double>(end - start) /
                   static_cast<double>(SDL_GetPerformanceFrequency()) / frames;
  return sample;
}

}  // namespace

int main(int argc, char** argv) {
  uint32_t seed = 2024;
  int frames = 40;
  if (argc > 1) seed = static_cast<uint32_t>(std::strtoul(argv[1], nullptr, 10));
  if (argc > 2) frames = std::atoi(argv[2]);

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
  SDL_Window* window =
      SDL_CreateWindow("planning profile", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                       kWindowWidth, kWindowHeight, SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
  SDL_GLContext context = SDL_GL_CreateContext(window);
  SDL_GL_SetSwapInterval(0);

  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;
  // The app default (issue #110 prototype).
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::ShadowMap);

  tactics::GameLogic game(tactics::GenerateUrbanMap(seed));
  gfx::OrbitCamera cameras[kPaneCount];
  for (gfx::OrbitCamera& camera : cameras) camera.FitToExtent(game.GetScene().mapHalfExtent);

  std::printf("seed %u: obstacles=%zu walkSurfaces=%zu massing=%zu units=%zu\n", seed,
              game.GetScene().obstacles.size(), game.GetScene().walkSurfaces.size(),
              game.GetScene().massing.size(), game.GetScene().units.size());

  // Warm up (shader compiles, mesh uploads, FOV maps).
  RenderFrames(&renderer, game, cameras, 10, false);

  const Sample idleFov = RenderFrames(&renderer, game, cameras, frames, false);
  const Sample idleNoFov = RenderFrames(&renderer, game, cameras, frames, true);

  // Move selected with the next-position marker shown (issue #392): held
  // still, and dragged to a new spot every frame. Plus the CPU cost of one
  // rebuild of the marker's draped geometry, which a still marker caches.
  Sample markerStill, markerDrag;
  double markerBuildMs = 0.0;
  for (const tactics::Unit& snapshot : game.GetScene().units) {
    if (!snapshot.alive || snapshot.team != tactics::Team::Blue) continue;
    game.ClickUnit(snapshot.id, snapshot.team);
    game.ChooseMove();
    const std::optional<glm::vec3> placed = game.PlaceDefaultMoveMarker(snapshot.team);
    if (!placed) break;
    RenderFrames(&renderer, game, cameras, 5, false);
    markerStill = RenderFrames(&renderer, game, cameras, frames, false);
    glm::vec3 marker = *placed;
    for (int f = 0; f < frames; ++f) {
      const float a = 0.37f * f;
      marker = game.DragMoveMarker(*placed + glm::vec3(std::cos(a), 0.0f, std::sin(a)),
                                   snapshot.team, marker);
      markerDrag.frameMs += RenderFrames(&renderer, game, cameras, 1, false).frameMs / frames;
    }
    const Uint64 start = SDL_GetPerformanceCounter();
    for (int i = 0; i < 100; ++i) {
      gfx::BuildStrikeMarkGeometry(game.GetScene(), marker, glm::vec3(1.0f, 0.0f, 0.0f));
    }
    markerBuildMs = 10.0 * static_cast<double>(SDL_GetPerformanceCounter() - start) /
                    static_cast<double>(SDL_GetPerformanceFrequency());
    break;
  }
  for (int i = 0; i < 4 && game.Mode() != tactics::InputMode::AwaitingSelection; ++i) {
    game.CancelAction();
  }

  // Plan a move for every living figure on both teams: pick the farthest
  // reached frontier node as the destination, so each gets a destination
  // ghost (and its ghost FOV mask).
  int movesPlanned = 0;
  const auto backToSelection = [&game]() {
    for (int i = 0; i < 4 && game.Mode() != tactics::InputMode::AwaitingSelection; ++i) {
      game.CancelAction();
    }
  };
  for (const tactics::Unit& snapshot : game.GetScene().units) {
    if (!snapshot.alive) continue;
    const int id = snapshot.id;
    const tactics::Team team = snapshot.team;
    backToSelection();
    game.ClickUnit(id, team);
    if (game.Mode() != tactics::InputMode::ActionMenu) continue;
    game.ChooseMove();
    const tactics::ReachField* f = game.MoveFrontier();
    if (!f || f->nx <= 0) {
      backToSelection();
      continue;
    }
    // Try the farthest reached nodes until one of them takes the plan (a
    // node can be rejected, e.g. when it overlaps another plan's end).
    std::vector<std::pair<float, glm::vec3>> candidates;
    for (int iz = 0; iz < f->nz; ++iz) {
      for (int ix = 0; ix < f->nx; ++ix) {
        if (!f->Reached(ix, iz)) continue;
        const glm::vec3 node = f->Node(ix, iz);
        const float d = glm::distance(glm::vec2(node.x, node.z),
                                      glm::vec2(snapshot.position.x, snapshot.position.z));
        candidates.emplace_back(d, node);
      }
    }
    std::sort(candidates.begin(), candidates.end(),
              [](const auto& a, const auto& b) { return a.first > b.first; });
    for (size_t c = 0; c < candidates.size() && c < 50; ++c) {
      game.ClickGround(candidates[c].second, team);
      const tactics::Unit* after = game.FindUnit(id);
      if (after && after->plan.type == tactics::PlannedActionType::Move) break;
    }
    game.FinishMovePlan();
    backToSelection();
    const tactics::Unit* after = game.FindUnit(id);
    if (after && after->plan.type == tactics::PlannedActionType::Move) {
      ++movesPlanned;
    } else {
      std::printf("unit %d (team %d): no move planned\n", id, static_cast<int>(team));
    }
  }
  std::printf("planned moves: %d\n", movesPlanned);

  RenderFrames(&renderer, game, cameras, 10, false);  // Warm ghost FOV maps.
  const Sample movesFov = RenderFrames(&renderer, game, cameras, frames, false);
  const Sample movesNoFov = RenderFrames(&renderer, game, cameras, frames, true);

  // Swap every move plan for a free-aim shot (aim point a few units ahead),
  // to price the planned-shot cones (DrawShotCone footprint passes).
  int shotsPlanned = 0;
  for (const tactics::Unit& snapshot : game.GetScene().units) {
    if (!snapshot.alive) continue;
    const int id = snapshot.id;
    const tactics::Team team = snapshot.team;
    backToSelection();
    game.ClickUnit(id, team);
    if (game.Mode() != tactics::InputMode::ActionMenu) continue;
    game.ChooseShoot();
    if (game.Mode() != tactics::InputMode::AwaitingShootTarget) {
      backToSelection();
      continue;
    }
    const glm::vec3 ahead = snapshot.position + snapshot.FacingDirection() * 12.0f +
                            glm::vec3(0.0f, 1.2f, 0.0f);
    game.PlaceAimPoint(ahead, team);
    game.ConfirmAim(team);
    backToSelection();
    const tactics::Unit* after = game.FindUnit(id);
    if (after && after->plan.type == tactics::PlannedActionType::Shoot) ++shotsPlanned;
  }
  std::printf("planned shots: %d\n", shotsPlanned);

  RenderFrames(&renderer, game, cameras, 10, false);
  const Sample shotsFov = RenderFrames(&renderer, game, cameras, frames, false);
  const Sample shotsNoFov = RenderFrames(&renderer, game, cameras, frames, true);

  const auto row = [](const char* label, const Sample& s) {
    std::printf("  %-34s %8.2f ms  %6d draws  %10lld tris\n", label, s.frameMs, s.drawCalls,
                s.triangles);
  };
  std::printf("frame cost (%d frames, %d panes, whole-map camera):\n", frames, kPaneCount);
  row("planning idle, fov on", idleFov);
  row("planning idle, fov off", idleNoFov);
  std::printf("  marker shown (move selected): still %.2f ms, dragged %.2f ms, "
              "strike mark rebuild %.3f ms\n",
              markerStill.frameMs, markerDrag.frameMs, markerBuildMs);
  row("all moves planned, fov on", movesFov);
  row("all moves planned, fov off", movesNoFov);
  row("+ shots planned, fov on", shotsFov);
  row("+ shots planned, fov off", shotsNoFov);
  std::printf("  deltas: moves+ghostFov=%.2f ms, ghost+team fov masks=%.2f ms, "
              "shot cones=%.2f ms\n",
              movesFov.frameMs - idleFov.frameMs, movesFov.frameMs - movesNoFov.frameMs,
              shotsFov.frameMs - movesFov.frameMs);

  renderer.Destroy();
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return 0;
}
