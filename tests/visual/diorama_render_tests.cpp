// Exercise the actual GLES focus and composite passes, including changes
// of pane size, and check that selected figures bypass both effects.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "gfx/SceneRenderer.h"

namespace {
void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void CheckDiorama(gfx::SceneRenderer& renderer) {
  tactics::Scene scene;
  scene.mapHalfExtent = 10.0f;
  tactics::Obstacle block;
  block.bounds = {{-4.0f, 0.0f, 1.0f}, {-2.0f, 3.0f, 4.0f}};
  scene.obstacles.push_back(block);
  tactics::Unit unit;
  unit.id = 1;
  unit.team = tactics::Team::Red;
  unit.position = {0.0f, 0.0f, 0.0f};
  scene.units.push_back(unit);
  tactics::GameLogic game(scene);
  game.ClickUnit(unit.id, unit.team);
  Require(game.SelectedUnitId() == unit.id, "Could not select the test figure");
  const auto overlays = gfx::BuildPaneOverlays(game, unit.team);
  gfx::OrbitCamera camera;
  camera.target.y = 0.7f;
  gfx::RenderDebugOptions options;
  options.disableFov = true;
  options.disableShadows = true;
  glClearColor(1, 0, 1, 1);
  glClear(GL_COLOR_BUFFER_BIT);
  auto render = [&](int w = 321, int h = 359) {
    renderer.RenderPane(game, unit.team, false, {}, camera, 7, 5, w, h, overlays, 0, options);
    std::vector<unsigned char> image(w * h * 4);
    glReadPixels(7, 5, w, h, GL_RGBA, GL_UNSIGNED_BYTE, image.data());
    Require(glGetError() == GL_NO_ERROR, "GL error during diorama render");
    return image;
  };

  const auto lit = render();
  options.diorama = true;
  auto& settings = options.dioramaSettings;
  const auto miniature = render();
  settings.vignetteStrength = 0.0f;
  const auto depth = render();
  Require(depth != miniature, "Vignette had no effect");
  Require(depth != lit, "Depth blur had no effect");
  settings.focusOffset = 10.0f;
  Require(render() != depth, "Focus offset had no effect");
  settings.screenBand = true;
  Require(render() != depth, "Screen band had no effect");
  settings.screenBandWidth = 1.0f;
  Require(render() == lit, "Fully focused pane changed the lit image");
  settings = {};
  render(641, 719);
  Require(render() == miniature, "Larger pane leaked into a smaller pane");
  unsigned char outside[4];
  glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, outside);
  Require(outside[0] == 255 && outside[1] == 0 && outside[2] == 255, "Wrote outside the pane");

  // Force the figure far outside the focus band at both zoom stops.
  settings.focusOffset = 30.0f;
  settings.maxBlurPx = 12.0f;
  for (float zoom : {-500.0f, 500.0f}) {
    camera.Zoom(zoom);
    camera.Update(1.0f);
    options.diorama = false;
    const auto before = render(641, 719);
    options.diorama = true;
    const auto after = render(641, 719);
    int red = 0;
    for (size_t i = 0; i < before.size(); i += 4) {
      if (before[i] <= std::max(before[i + 1], before[i + 2]) + 30) continue;
      ++red;
      Require(std::equal(before.begin() + i, before.begin() + i + 3, after.begin() + i),
              "Diorama changed a figure pixel");
    }
    Require(red > 0, "No visible red figure at zoom limit");
  }
}
}  // namespace

int main() {
  if (SDL_Init(SDL_INIT_VIDEO) != 0) return 1;
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
  SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
  SDL_Window* window = SDL_CreateWindow("Diorama tests", 0, 0, 660, 730,
                                        SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN);
  SDL_GLContext context = window ? SDL_GL_CreateContext(window) : nullptr;
  if (!context) {
    std::fprintf(stderr, "GL context failed: %s\n", SDL_GetError());
    return 1;
  }
  int result = 0;
  try {
    gfx::SceneRenderer renderer;
    Require(renderer.Init(), "Renderer initialization failed");
    CheckDiorama(renderer);
    renderer.Destroy();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL diorama: %s\n", e.what());
    result = 1;
  }
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return result;
}
