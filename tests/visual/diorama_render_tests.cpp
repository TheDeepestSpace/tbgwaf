// Exercise the actual GLES focus and composite passes, including changes
// of pane size, and check that figures and aim markers bypass both effects.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <vector>

#include "gfx/SceneRenderer.h"

namespace {
void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void CheckDiorama(gfx::SceneRenderer& renderer, bool ao, bool npr) {
  tactics::Scene scene;
  scene.mapHalfExtent = 10.0f;
  tactics::Obstacle block;
  block.bounds = {{-4.0f, 0.0f, 1.0f}, {-2.0f, 3.0f, 4.0f}};
  scene.obstacles.push_back(block);
  tactics::Unit unit;
  unit.id = 1;
  unit.team = tactics::Team::Red;
  unit.position = {-0.6f, 0.0f, -0.45f};
  scene.units.push_back(unit);
  tactics::Unit target;
  target.id = 2;
  target.team = tactics::Team::Blue;
  target.position = -unit.position;
  scene.units.push_back(target);
  tactics::GameLogic game(scene);
  game.ClickUnit(unit.id, unit.team);
  Require(game.SelectedUnitId() == unit.id, "Could not select the test figure");
  auto overlays = gfx::BuildPaneOverlays(game, unit.team);
  gfx::OrbitCamera camera;
  camera.target.y = 0.7f;
  gfx::RenderDebugOptions options;
  options.thermal = ao;
  options.npr = npr;
  if (ao && npr) gfx::ApplyThermalProfile(true, &options);  // Live app defaults.
  options.disableFov = true;
  options.disableShadows = true;
  glClearColor(1, 0, 1, 1);
  glClear(GL_COLOR_BUFFER_BIT);
  int paneX = 7, paneY = 5;
  auto render = [&](int w = 321, int h = 359) {
    renderer.RenderPane(game, unit.team, false, {}, camera, paneX, paneY, w, h, overlays, 0,
                        options);
    std::vector<unsigned char> image(w * h * 4);
    glReadPixels(paneX, paneY, w, h, GL_RGBA, GL_UNSIGNED_BYTE, image.data());
    Require(glGetError() == GL_NO_ERROR, "GL error during diorama render");
    return image;
  };

  // In the live app AO and NPR have already allocated the shared capture
  // before the player enables Diorama for the first time.
  const auto original = render();
  options.diorama = true;
  auto& settings = options.dioramaSettings;
  const auto miniature = render();
  if (ao && npr) {
    const auto saved = options;
    options.thermalAo.strength = 0.0f;
    Require(render() != miniature, "Diorama dropped contact shading");
    options = saved;
    options.nprSettings.outlineStrength = 0.0f;
    Require(render() != miniature, "Diorama dropped NPR outlines");
    options = saved;
  }
  settings.vignetteStrength = 0.0f;
  const auto depth = render();
  Require(depth != miniature, "Vignette had no effect");
  Require(depth != original, "Depth blur had no effect");
  settings.focusOffset = 10.0f;
  Require(render() != depth, "Focus offset had no effect");
  settings.screenBand = true;
  Require(render() != depth, "Screen band had no effect");
  settings.screenBandWidth = 1.0f;
  Require(render() == original, "Fully focused pane changed the base view");
  settings = {};
  options.diorama = false;
  Require(render() == original, "Diorama leaked into the base view");
  options.diorama = true;
  render(641, 719);
  Require(render() == miniature, "Larger pane leaked into a smaller pane");
  unsigned char outside[4];
  glReadPixels(0, 0, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, outside);
  Require(outside[0] == 255 && outside[1] == 0 && outside[2] == 255, "Wrote outside the pane");

  // Isolate the overlay contribution by subtracting the same scene with
  // the effect hidden. A defocused edge spreads beyond its original pixels.
  settings.focusOffset = 30.0f;
  settings.maxBlurPx = 12.0f;
  settings.vignetteStrength = 0.0f;
  const auto blurred = render();
  const auto checkOverlay = [&](const char* message) {
    options.diorama = false;
    const auto sharpOverlay = render();
    options.diorama = true;
    const auto softOverlay = render();
    // A full-strength vignette should black out the overlay too.
    const auto saved = settings;
    settings.vignetteRadius = 0.0f;
    settings.vignetteSoftness = 0.01f;
    settings.vignetteStrength = 1.0f;
    const auto vignette = render();
    settings = saved;
    int visible = 0, spread = 0, darkened = 0;
    for (size_t i = 0; i < original.size(); i += 4) {
      const auto delta = [i](const auto& a, const auto& b) {
        int diff = 0;
        for (int c = 0; c < 3; ++c) diff += std::abs(a[i + c] - b[i + c]);
        return diff;
      };
      const int sharp = delta(sharpOverlay, original);
      const int soft = delta(softOverlay, blurred);
      if (sharp > 10 && soft > 10) {
        ++visible;
        if (vignette[i] + vignette[i + 1] + vignette[i + 2] == 0) ++darkened;
      }
      if (sharp == 0 && soft > 10) ++spread;
    }
    Require(visible > 100 && spread > 100 && darkened > visible / 2, message);
  };
  options.disableFov = false;
  checkOverlay("Analytic FOV bypassed the diorama");
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::ShadowMap);
  checkOverlay("Shadow-map FOV bypassed the diorama");
  renderer.SetFovOverlayMode(gfx::FovOverlayMode::CpuAnalytic);
  options.disableFov = true;
  const std::vector<glm::vec3> path{{-3.0f, 0.1f, -3.0f}, {4.0f, 0.1f, -3.0f}};
  overlays.movePreviewPath = &path;
  checkOverlay("Move preview bypassed the diorama");
  overlays.movePreviewPath = nullptr;
  const auto originalState = game.ExportState();
  auto blast = originalState;
  blast.explosions.push_back({unit.team, {3.0f, 0.8f, 1.0f}, 1.5f, 0.0f, 0, 0.25f});
  Require(game.ImportState(blast), "Could not stage the blast");
  checkOverlay("Grenade blast sphere bypassed the diorama");
  Require(game.ImportState(originalState), "Could not clear the blast");
  settings = {};

  // Force both figures and the aim marker between them outside the focus
  // band. Compare the marker's silhouette because its translucent pixels
  // pick up some of the background color.
  overlays.aimMarker = camera.target;
  settings.focusOffset = 30.0f;
  settings.maxBlurPx = 12.0f;
  // Diorama captures at the origin. Draw the plain view there too, so both
  // rasterize the figures' fine silhouette edges identically.
  paneX = paneY = 0;
  for (float zoom : {-500.0f, 500.0f}) {
    camera.Zoom(zoom);
    camera.Update(1.0f);
    options.diorama = false;
    const auto before = render(641, 719);
    options.diorama = true;
    const auto after = render(641, 719);
    Require(before != after, "Diorama had no effect at zoom limit");
    int red = 0, blue = 0, green = 0;
    for (size_t i = 0; i < before.size(); i += 4) {
      const auto marker = [i](const auto& pixels) {
        return pixels[i + 1] > std::max(pixels[i], pixels[i + 2]) + 30;
      };
      Require(marker(before) == marker(after), "Diorama changed the aim marker silhouette");
      if (marker(before)) ++green;
      const bool selected = before[i] > std::max(before[i + 1], before[i + 2]) + 30;
      const bool enemy = before[i + 2] > std::max(before[i], before[i + 1]) + 30;
      if (!selected && !enemy) continue;
      red += selected;
      blue += enemy;
      // The capture round trip can round an RGB byte by one.
      const int tolerance = 1;
      for (int c = 0; c < 3; ++c) {
        Require(std::abs(before[i + c] - after[i + c]) <= tolerance,
                "Diorama changed a figure pixel");
      }
    }
    Require(red > 0 && blue > 0, "Missing selected figure or target at zoom limit");
    Require(green > 0, "No visible aim marker at zoom limit");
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
    CheckDiorama(renderer, true, true);
    CheckDiorama(renderer, false, false);
    CheckDiorama(renderer, false, true);
    CheckDiorama(renderer, true, false);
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
