// Exercise the actual GLES focus and composite passes, including changes
// of pane size, and check that figures and aim markers bypass both effects.
// Shot tracers blur by their own distance, not the world behind them.
// TBGWAF_DIORAMA_SHOTS=<dir> also writes the tracer frames there as PNGs.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

#include "gfx/SceneRenderer.h"
#include "visual/ImageUtil.h"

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

// Issue #563. A tracer hovering in front of the ground is rendered with the
// focus on the tracer, then on the ground behind it, then along one long
// tracer from near to far. Line pixels are where a tracer changes the plain
// (diorama off) frame; a line pixel is "sharp" when the diorama frame keeps
// the plain frame's colour there.
void CheckTracerFocus(gfx::SceneRenderer& renderer, bool ao, bool npr) {
  tactics::Scene scene;
  scene.mapHalfExtent = 20.0f;
  tactics::Obstacle block;  // Detail behind the tracers for the blur to act on.
  block.bounds = {{-1.5f, 0.0f, -1.5f}, {1.5f, 2.0f, 1.5f}};
  scene.obstacles.push_back(block);
  for (int i = 0; i < 2; ++i) {
    tactics::Unit unit;
    unit.id = i + 1;
    unit.team = i == 0 ? tactics::Team::Red : tactics::Team::Blue;
    unit.position = i == 0 ? glm::vec3(18.0f, 0.0f, 18.0f) : glm::vec3(-18.0f, 0.0f, -18.0f);
    scene.units.push_back(unit);
  }
  tactics::GameLogic game(scene);
  const auto overlays = gfx::BuildPaneOverlays(game, tactics::Team::Red);
  gfx::OrbitCamera camera;
  gfx::RenderDebugOptions options;
  options.thermal = ao;
  options.npr = npr;
  if (ao && npr) gfx::ApplyThermalProfile(true, &options);
  options.disableFov = true;
  options.disableShadows = true;
  const int w = 480, h = 360;
  const glm::vec3 eye = camera.Position();
  const glm::vec3 forward = glm::normalize(camera.target - eye);
  const glm::vec3 right = glm::normalize(glm::cross(forward, glm::vec3(0.0f, 1.0f, 0.0f)));
  const float orbit = glm::length(eye - camera.target);
  const glm::mat4 viewProj =
      camera.ProjectionMatrix(static_cast<float>(w) / h) * camera.ViewMatrix();
  const auto viewDepth = [&](const glm::vec3& p) { return glm::dot(p - eye, forward); };
  const auto screen = [&](const glm::vec3& p) {
    const glm::vec4 c = viewProj * glm::vec4(p, 1.0f);
    return glm::vec2((c.x / c.w * 0.5f + 0.5f) * w, (c.y / c.w * 0.5f + 0.5f) * h);
  };

  const auto base = game.ExportState();
  const auto render = [&](const std::vector<tactics::Tracer>& tracers) {
    auto state = base;
    state.tracers = tracers;
    Require(game.ImportState(state), "Could not stage the tracers");
    glClearColor(1, 0, 1, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    renderer.RenderPane(game, tactics::Team::Red, false, {}, camera, 0, 0, w, h, overlays, 0,
                        options);
    std::vector<unsigned char> image(w * h * 4);
    glReadPixels(0, 0, w, h, GL_RGBA, GL_UNSIGNED_BYTE, image.data());
    Require(glGetError() == GL_NO_ERROR, "GL error during tracer render");
    return image;
  };
  const char* shots = std::getenv("TBGWAF_DIORAMA_SHOTS");
  const auto save = [&](const std::string& name) {
    if (!shots || !*shots) return;
    const std::string mode = std::string(ao ? "ao" : "lit") + (npr ? "-npr" : "");
    visual::SavePng(visual::fs::path(shots) / (name + "-" + mode + ".png"),
                    visual::CaptureFramebuffer(w, h));
  };
  const auto diff = [](const std::vector<unsigned char>& a, const std::vector<unsigned char>& b,
                       size_t i) {
    int d = 0;
    for (int c = 0; c < 3; ++c) d += std::abs(a[i + c] - b[i + c]);
    return d;
  };
  struct Result {
    int line = 0, sharp = 0, spread = 0;
    std::vector<size_t> pixels;  // Line pixel indices (RGBA byte offsets).
    std::vector<char> sharpAt;
  };
  // Age 0: both the dots and the white-hot flash line are at full strength.
  const auto measure = [&](const tactics::Tracer& tracer, const char* name) {
    options.diorama = false;
    const auto plainEmpty = render({});
    const auto plain = render({tracer});
    options.diorama = true;
    const auto softEmpty = render({});
    const auto soft = render({tracer});
    save(name);
    Result r;
    for (size_t i = 0; i < plain.size(); i += 4) {
      const bool line = diff(plain, plainEmpty, i) > 60;
      if (line) {
        ++r.line;
        const bool sharp = diff(soft, plain, i) <= 6;
        r.sharp += sharp;
        r.pixels.push_back(i);
        r.sharpAt.push_back(sharp);
      } else if (diff(soft, softEmpty, i) > 10 && diff(plain, plainEmpty, i) == 0) {
        ++r.spread;
      }
    }
    return r;
  };

  auto& settings = options.dioramaSettings;
  settings.vignetteStrength = 0.0f;
  settings.maxBlurPx = 12.0f;
  settings.bandWidth = 2.0f;
  // A short tracer across the view, well in front of the block and ground.
  const float nearDepth = orbit * 0.55f;
  const glm::vec3 centre = eye + forward * nearDepth;
  tactics::Tracer across{tactics::Team::Blue, centre - right * 2.0f, centre + right * 2.0f, 0.0f,
                         0.0f};

  // Focus on the tracer: the world behind it is far out of focus.
  settings.focusOffset = nearDepth - orbit;
  options.diorama = false;
  const auto plainWorld = render({});
  options.diorama = true;
  Require(render({}) != plainWorld, "Background behind the tracer was not blurred");
  const Result inFocus = measure(across, "tracer-in-focus");
  Require(inFocus.line > 50, "In-focus tracer is not visible");
  if (inFocus.sharp < inFocus.line * 9 / 10) {
    std::fprintf(stderr, "in focus: %d of %d line pixels sharp\n", inFocus.sharp, inFocus.line);
    throw std::runtime_error("Tracer in the focus band blurred with the world behind it");
  }

  // Focus on the ground behind it: the tracer itself is out of focus.
  settings.focusOffset = 0.0f;
  const Result outOfFocus = measure(across, "tracer-out-of-focus");
  Require(outOfFocus.line > 50, "Out-of-focus tracer is not visible");
  if (outOfFocus.sharp > outOfFocus.line / 5 || outOfFocus.spread < outOfFocus.line) {
    std::fprintf(stderr, "out of focus: %d of %d sharp, %d spread\n", outOfFocus.sharp,
                 outOfFocus.line, outOfFocus.spread);
    throw std::runtime_error("Tracer far from the focus band stayed sharp");
  }

  // One long tracer from in front of the focus band to well behind it.
  const glm::vec3 nearEnd = eye + forward * (orbit * 0.45f) - right * 2.5f;
  const glm::vec3 ahead = glm::normalize(glm::vec3(forward.x, 0.0f, forward.z));
  const glm::vec3 farEnd =
      camera.target + glm::vec3(0.0f, 2.5f, 0.0f) + ahead * 4.0f + right * 3.5f;
  Require(viewDepth(farEnd) > viewDepth(nearEnd) + orbit * 0.4f, "Long tracer is not deep");
  settings.focusOffset = viewDepth(nearEnd) + 1.0f - orbit;
  const tactics::Tracer along{tactics::Team::Red, nearEnd, farEnd, 0.0f, 0.0f};
  const Result gradient = measure(along, "tracer-gradient");
  const glm::vec2 a = screen(nearEnd), b = screen(farEnd);
  int nearLine = 0, nearSharp = 0, farLine = 0, farSharp = 0;
  for (size_t k = 0; k < gradient.pixels.size(); ++k) {
    const size_t pixel = gradient.pixels[k] / 4;
    const glm::vec2 p(static_cast<float>(pixel % w) + 0.5f, static_cast<float>(pixel / w) + 0.5f);
    const float t = glm::dot(p - a, b - a) / glm::dot(b - a, b - a);
    if (t < 0.2f) {
      ++nearLine;
      nearSharp += gradient.sharpAt[k];
    } else if (t > 0.6f) {
      ++farLine;
      farSharp += gradient.sharpAt[k];
    }
  }
  if (nearLine < 10 || farLine < 10 || nearSharp < nearLine * 8 / 10 ||
      farSharp > farLine / 5) {
    std::fprintf(stderr, "gradient: near %d of %d sharp, far %d of %d sharp\n", nearSharp,
                 nearLine, farSharp, farLine);
    throw std::runtime_error("Long tracer did not blur with its own depth");
  }
  Require(game.ImportState(base), "Could not clear the tracers");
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
    for (const bool ao : {false, true}) {
      for (const bool npr : {false, true}) CheckTracerFocus(renderer, ao, npr);
    }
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
