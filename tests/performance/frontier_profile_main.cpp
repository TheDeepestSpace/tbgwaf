// Move-planning profiler (issue #256): frame cost while planning a move with
// the movement frontier open (static and orbiting camera, see-through fade on
// and off) plus the latency of the frontier-opening click itself. Manual-run
// only, like the performance suite:
//
//   xvfb-run --auto-servernum ./build/tactics_frontier_profile [seed] [frames] [map]

#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/Visibility.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"

namespace {

int kWindowWidth = 1280;
int kWindowHeight = 720;
constexpr int kPaneCount = 2;
// App-like render options (thermal + NPR outlines + distant city, as
// src/main.cpp sets them) instead of the plain lit view.
bool g_appView = false;
// Draw calls of the last rendered frame (both panes).
int g_lastDrawCalls = 0;

double RenderFrames(gfx::SceneRenderer* renderer, const tactics::GameLogic& game,
                    gfx::OrbitCamera* cameras, int frames, bool disableFade,
                    bool orbit = false) {
  std::array<tactics::TeamVisibility, kPaneCount> visibility;
  visibility[0] = game.ComputeVisibility(tactics::Team::Blue);
  visibility[1] = game.ComputeVisibility(tactics::Team::Red);
  const tactics::Team teams[kPaneCount] = {tactics::Team::Blue, tactics::Team::Red};
  glFinish();
  const Uint64 start = SDL_GetPerformanceCounter();
  for (int f = 0; f < frames; ++f) {
    if (orbit) {
      for (int pane = 0; pane < kPaneCount; ++pane) cameras[pane].Rotate(0.01f, 0.0f);
    }
    gfx::RenderFrameStats stats;
    gfx::RenderDebugOptions debug;
    debug.disableOcclusionFade = disableFade;
    debug.coverView = true;
    debug.stats = &stats;
    if (g_appView) {
      debug.thermal = true;
      debug.npr = true;
      debug.distantCity = true;
    }
    for (int pane = 0; pane < kPaneCount; ++pane) {
      const gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(game, teams[pane]);
      renderer->RenderPane(game, teams[pane], /*fogActive=*/true, visibility[pane],
                           cameras[pane], pane * (kWindowWidth / kPaneCount), 0,
                           kWindowWidth / kPaneCount, kWindowHeight, overlays, 0, debug);
    }
    SDL_GL_SwapWindow(SDL_GL_GetCurrentWindow());
    glFinish();
    g_lastDrawCalls = stats.drawCalls;
  }
  const Uint64 end = SDL_GetPerformanceCounter();
  return 1000.0 * static_cast<double>(end - start) /
         static_cast<double>(SDL_GetPerformanceFrequency()) / frames;
}

}  // namespace

int main(int argc, char** argv) {
  uint32_t seed = 2024;
  int frames = 60;
  if (argc > 1) seed = static_cast<uint32_t>(std::strtoul(argv[1], nullptr, 10));
  if (argc > 2) frames = std::atoi(argv[2]);
  // Optional: half-extent of the ground area the cameras frame around the
  // moving unit (0 = whole map), "app" for the app's render options, and a
  // window width (a tiny window takes the fill cost out of software GL, so
  // the CPU and per-draw cost shows).
  float focusExtent = 0.0f;
  if (argc > 3) focusExtent = static_cast<float>(std::atof(argv[3]));
  if (argc > 4) g_appView = std::string(argv[4]) == "app";
  if (argc > 5) {
    kWindowWidth = std::max(64, std::atoi(argv[5]));
    kWindowHeight = kWindowWidth * 9 / 16;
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
  SDL_Window* window =
      SDL_CreateWindow("frontier profile", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                       kWindowWidth, kWindowHeight, SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
  SDL_GLContext context = SDL_GL_CreateContext(window);
  SDL_GL_SetSwapInterval(0);

  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::ShadowMap);

  tactics::GameLogic game(tactics::GenerateMapByKind(seed, argc > 3 ? argv[3] : ""));
  gfx::OrbitCamera cameras[kPaneCount];
  const auto& scene = game.GetScene();
  for (gfx::OrbitCamera& camera : cameras) {
    if (scene.water && !scene.units.empty()) camera.target.y = scene.units.front().position.y;
    camera.FitToExtent(scene.mapHalfExtent);
  }

  std::printf("seed %u: obstacles=%zu walkSurfaces=%zu massing=%zu units=%zu ziplines=%zu\n",
              seed, game.GetScene().obstacles.size(), game.GetScene().walkSurfaces.size(),
              game.GetScene().massing.size(), game.GetScene().units.size(),
              game.GetScene().ziplines.size());

  int unitId = -1;
  for (const tactics::Unit& u : game.GetScene().units) {
    if (u.alive && u.team == tactics::Team::Blue) {
      unitId = u.id;
      if (focusExtent > 0.0f) {
        for (gfx::OrbitCamera& camera : cameras) {
          camera.target = u.position;
          camera.FitToExtent(focusExtent);
        }
      }
      break;
    }
  }

  // Warm up (shader compiles, mesh uploads).
  RenderFrames(&renderer, game, cameras, 10, false);

  const double closedFade = RenderFrames(&renderer, game, cameras, frames, false);
  const double closedNoFade = RenderFrames(&renderer, game, cameras, frames, true);

  const int closedDraws = g_lastDrawCalls;
  // Open the frontier for the first living Blue unit.
  game.ClickUnit(unitId, tactics::Team::Blue);
  const Uint64 t0 = SDL_GetPerformanceCounter();
  game.ChooseMove();
  const Uint64 t1 = SDL_GetPerformanceCounter();
  const double openMs = 1000.0 * static_cast<double>(t1 - t0) /
                        static_cast<double>(SDL_GetPerformanceFrequency());
  const tactics::ReachField* f = game.MoveFrontier();
  int reached = 0;
  if (f) {
    for (int iz = 0; iz < f->nz; ++iz)
      for (int ix = 0; ix < f->nx; ++ix) reached += f->Reached(ix, iz) ? 1 : 0;
  }
  std::printf("ChooseMove (frontier open) latency: %.2f ms; field %dx%d, %d reached, "
              "%zu zipline frontiers\n",
              openMs, f ? f->nx : 0, f ? f->nz : 0, reached, game.ZiplineFrontiers().size());

  RenderFrames(&renderer, game, cameras, 10, false);  // Warm frontier meshes.
  const double openFade = RenderFrames(&renderer, game, cameras, frames, false);
  const int openDraws = g_lastDrawCalls;
  const double openNoFade = RenderFrames(&renderer, game, cameras, frames, true);
  const int openNoFadeDraws = g_lastDrawCalls;
  const double orbitFade = RenderFrames(&renderer, game, cameras, frames, false, true);
  const double orbitNoFade = RenderFrames(&renderer, game, cameras, frames, true, true);

  std::printf("frame ms (%d frames, %d panes):\n", frames, kPaneCount);
  std::printf("  frontier closed, fade on : %8.2f\n", closedFade);
  std::printf("  frontier closed, fade off: %8.2f\n", closedNoFade);
  std::printf("  frontier open,   fade on : %8.2f\n", openFade);
  std::printf("  frontier open,   fade off: %8.2f\n", openNoFade);
  std::printf("  open + orbiting, fade on : %8.2f\n", orbitFade);
  std::printf("  open + orbiting, fade off: %8.2f\n", orbitNoFade);
  std::printf("  draw calls/frame: closed %d (fade off), open %d, open fade off %d\n",
              closedDraws, openDraws, openNoFadeDraws);
  std::printf("  fade cost closed: %.2f ms, open: %.2f ms, open+orbit: %.2f ms\n",
              closedFade - closedNoFade, openFade - openNoFade, orbitFade - orbitNoFade);

  renderer.Destroy();
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return 0;
}
