// Exercise thermal post-processing state independently of screenshot goldens:
// contact shading, fog privacy, offscreen targets, pane isolation, resize,
// polarity, and returning to normal.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <vector>

#include "game/GameLogic.h"
#include "gfx/SceneRenderer.h"

namespace {
void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

std::vector<unsigned char> Capture(int x, int y, int width, int height) {
  std::vector<unsigned char> pixels(width * height * 4);
  glReadPixels(x, y, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
  Require(glGetError() == GL_NO_ERROR, "GL error during thermal render/readback");
  return pixels;
}

void CheckRenderer() {
  constexpr int width = 128, height = 96, x = 13, y = 11;
  constexpr int targetWidth = 300, targetHeight = 180;
  GLuint fbo = 0, color = 0, depth = 0;
  glGenFramebuffers(1, &fbo);
  glGenTextures(1, &color);
  glBindTexture(GL_TEXTURE_2D, color);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, targetWidth, targetHeight, 0,
               GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenRenderbuffers(1, &depth);
  glBindRenderbuffer(GL_RENDERBUFFER, depth);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, targetWidth, targetHeight);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depth);
  Require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
          "Offscreen framebuffer incomplete");

  tactics::Scene scene;
  scene.mapHalfExtent = 10.0f;
  tactics::Obstacle building;
  building.bounds = {glm::vec3(-2.0f, 0.0f, -2.0f), glm::vec3(2.0f, 4.0f, 2.0f)};
  scene.obstacles.push_back(building);
  tactics::GameLogic game(scene);
  gfx::OrbitCamera camera;
  camera.FitToExtent(scene.mapHalfExtent);
  gfx::SceneRenderer renderer;
  Require(renderer.Init(), "Renderer initialization failed");
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glClearColor(1.0f, 0.0f, 1.0f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT);

  gfx::RenderDebugOptions options;
  options.disableFov = true;
  auto render = [&](int paneX, int w, int h) {
    renderer.RenderPane(game, tactics::Team::Blue, false, {}, camera,
                         paneX, y, w, h, {}, fbo, options);
    return Capture(paneX, y, w, h);
  };
  const auto normal = render(x, width, height);
  options.thermal = true;
  const auto blackHot = render(x, width, height);
  Require(normal != blackHot, "Thermal toggle did not change the world image");
  options.thermalBlackHot = false;
  const auto whiteHot = render(x + width + 8, width, height);
  Require(Capture(x, y, width, height) == blackHot, "Second pane changed the first pane");
  Require(Capture(0, 0, 1, 1) == std::vector<unsigned char>({255, 0, 255, 255}),
          "Thermal filtering wrote outside its viewport");
  int paleRoofPixels = 0, midtonePixels = 0, coloredPixels = 0;
  // The night-sky void (issue #402) is the same dark, mottled gray in either
  // polarity (0.20 plus blotches and grain, under 80/255), so it is exempt
  // from the polarity-inversion check — as are the pixels the sensor blur
  // mixes with it (the map/void boundary). No heat surface is that dark in
  // both polarities.
  std::vector<char> darkInBoth(width * height, 0);
  for (int p = 0; p < width * height; ++p) {
    darkInBoth[p] = blackHot[p * 4] < 80 && whiteHot[p * 4] < 80;
  }
  const auto nearDarkInBoth = [&](int p) {
    const int px = p % width, py = p / width;
    for (int dy = -4; dy <= 4; ++dy) {
      for (int dx = -4; dx <= 4; ++dx) {
        const int nx = px + dx, ny = py + dy;
        if (nx < 0 || ny < 0 || nx >= width || ny >= height) continue;
        if (darkInBoth[ny * width + nx]) return true;
      }
    }
    return false;
  };
  for (size_t i = 0; i < blackHot.size(); i += 4) {
    // Figures keep their team color (PR #178 review) in both polarities;
    // everything else is gray and must invert with the polarity switch.
    const bool colored =
        !(blackHot[i] == blackHot[i + 1] && blackHot[i] == blackHot[i + 2]);
    if (colored) {
      ++coloredPixels;
      Require(!(whiteHot[i] == whiteHot[i + 1] && whiteHot[i] == whiteHot[i + 2]),
              "White-hot lost a figure's team color");
      continue;
    }
    const int pixel = int(i / 4);
    if (darkInBoth[pixel]) continue;
    if (blackHot[i] > 240) ++paleRoofPixels;
    if (blackHot[i] > 100 && blackHot[i] < 225) ++midtonePixels;
    if (nearDarkInBoth(pixel)) continue;
    // The lens falloff darkens pane corners identically in both polarities,
    // so the strict inversion only holds in the sensor shader's un-vignetted
    // center (r2 <= 0.35; checked with a small margin for the edge blur).
    const float cx = (float(pixel % width) + 0.5f) / width * 2.0f - 1.0f;
    const float cy = (float(pixel / width) + 0.5f) / height * 2.0f - 1.0f;
    if (cx * cx + cy * cy > 0.33f) continue;
    // Sensor noise/8-bit rounding may differ by a few levels (the grain is
    // added after the polarity flip, so it shifts both captures the same
    // way); the heat image itself must invert.
    Require(std::abs(int(blackHot[i]) + int(whiteHot[i]) - 255) <= 8,
            "White-hot did not invert the same heat image");
  }
  Require(paleRoofPixels > 20 && midtonePixels > 100,
          "Thermal scene lost its roof/surroundings contrast");
  // No figures in this scene: the world itself carries no color.
  Require(coloredPixels == 0, "Thermal world has a color tint");
  options.thermalBlackHot = true;
  // The AO targets grow to the largest pane and are shared: a smaller pane
  // (the other half of an odd-width window) must render into their corner
  // exactly as it would into tight targets of its own.
  const auto smallShared = render(x, 79, 61);
  {
    gfx::SceneRenderer fresh;
    Require(fresh.Init(), "Second renderer initialization failed");
    fresh.RenderPane(game, tactics::Team::Blue, false, {}, camera, x, y, 79, 61, {}, fbo,
                     options);
    Require(Capture(x, y, 79, 61) == smallShared,
            "Smaller pane rendered differently in shared (larger) AO targets");
    fresh.Destroy();
  }
  Require(render(x, width, height) == blackHot, "Thermal image changed after a viewport resize");
  options.thermal = false;
  Require(render(x, width, height) == normal, "Thermal state leaked into normal rendering");

  // Compare identical ground points with/without nearby geometry. Contact
  // shading must come from the building, not a painted material gradient;
  // it must fall off while exposed roof centers stay pale.
  options.thermal = true;
  tactics::Scene emptyScene = scene;
  emptyScene.obstacles.clear();
  tactics::GameLogic emptyGame(emptyScene);
  renderer.RenderPane(emptyGame, tactics::Team::Blue, false, {}, camera,
                       x, y, width, height, {}, fbo, options);
  const auto empty = Capture(x, y, width, height);
  glm::mat4 vp = camera.ProjectionMatrix(float(width) / height) * camera.ViewMatrix();
  auto brightness = [&](const auto& pixels, const glm::vec3& point) {
    const glm::vec4 clip = vp * glm::vec4(point, 1.0f);
    const int px = int((clip.x / clip.w * 0.5f + 0.5f) * width);
    const int py = int((clip.y / clip.w * 0.5f + 0.5f) * height);
    Require(px > 0 && px < width - 1 && py > 0 && py < height - 1,
            "AO probe outside pane");
    int sum = 0;
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) sum += pixels[((py + dy) * width + px + dx) * 4];
    }
    return float(sum) / 9.0f;
  };
  const glm::vec3 contact(2.5f, 0.0f, 0.0f), openGround(6.0f, 0.0f, 0.0f);
  Require(brightness(empty, contact) - brightness(blackHot, contact) > 1.5f,
          "Building did not cast soft ambient contact shading");
  Require(std::abs(brightness(empty, openGround) - brightness(blackHot, openGround)) < 4.0f,
          "Ambient occlusion spread beyond nearby geometry");
  Require(brightness(blackHot, glm::vec3(0.0f, 4.0f, 0.0f)) > 240.0f,
          "Exposed roof was incorrectly occluded");

  tactics::Scene floatingScene = scene;
  floatingScene.obstacles[0].bounds.min.y += 6.0f;
  floatingScene.obstacles[0].bounds.max.y += 6.0f;
  tactics::GameLogic floatingGame(floatingScene);
  renderer.RenderPane(floatingGame, tactics::Team::Blue, false, {}, camera,
                       x, y, width, height, {}, fbo, options);
  Require(std::abs(brightness(Capture(x, y, width, height), contact) -
                   brightness(empty, contact)) < 4.0f,
          "Distant geometry cast a false screen-space contact shadow");

  // Hidden enemies must contribute neither silhouettes nor contact shading.
  tactics::Scene hiddenScene = scene;
  tactics::Unit enemy;
  enemy.id = 7;
  enemy.team = tactics::Team::Red;
  enemy.position = glm::vec3(5.0f, 0.0f, 0.0f);
  hiddenScene.units.push_back(enemy);
  tactics::GameLogic hiddenGame(hiddenScene);
  renderer.RenderPane(hiddenGame, tactics::Team::Blue, true, {}, camera,
                       x, y, width, height, {}, fbo, options);
  Require(Capture(x, y, width, height) == blackHot, "AO exposed a fog-hidden enemy");

  // A visible enemy keeps its team color (red) on the gray world: a
  // team-colored figure is the only chroma in the pane.
  renderer.RenderPane(hiddenGame, tactics::Team::Blue, false, {}, camera,
                       x, y, width, height, {}, fbo, options);
  const auto visibleFigure = Capture(x, y, width, height);
  int redFigurePixels = 0, otherColoredPixels = 0;
  for (size_t i = 0; i < visibleFigure.size(); i += 4) {
    const int r = visibleFigure[i], g = visibleFigure[i + 1], b = visibleFigure[i + 2];
    if (r == g && r == b) continue;
    if (r > g + 20 && r > b + 20) ++redFigurePixels;
    // Faint chroma is the figure's edge blended into gray by the sensor's
    // blur, not a tint of the world.
    else if (std::max({r, g, b}) - std::min({r, g, b}) > 20) ++otherColoredPixels;
  }
  Require(redFigurePixels > 10, "Visible figure lost its team color in thermal view");
  Require(otherColoredPixels < redFigurePixels, "Thermal world has a color tint beyond the figure");

  renderer.Destroy();
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteRenderbuffers(1, &depth);
  glDeleteTextures(1, &color);
  glDeleteFramebuffers(1, &fbo);
}
}  // namespace

int main() {
  if (SDL_Init(SDL_INIT_VIDEO) != 0) return 1;
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_Window* window = SDL_CreateWindow("Thermal renderer tests", 0, 0, 320, 200,
                                        SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN);
  SDL_GLContext context = window ? SDL_GL_CreateContext(window) : nullptr;
  if (!context) {
    std::fprintf(stderr, "GL context failed: %s\n", SDL_GetError());
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }
  int result = 0;
  try {
    CheckRenderer();
    std::puts("PASS thermal renderer: contact shading, fog privacy, polarity, pane isolation, "
              "resize, mode switching");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL thermal renderer: %s\n", e.what());
    result = 1;
  }
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return result;
}
