// Issue #519: the sun shadow must follow the casting roof edge, at the same
// place regardless of the map's size.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <cmath>
#include <cstdio>
#include <algorithm>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "gfx/SceneRenderer.h"

namespace {
constexpr int kWidth = 640, kHeight = 480;

void Require(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

struct Probe {
  std::vector<unsigned char> lit, unshadowed;
  glm::mat4 viewProj;
  bool Pixel(const glm::vec3& p, size_t* index) const {
    const glm::vec4 clip = viewProj * glm::vec4(p, 1.0f);
    const int px = int((clip.x / clip.w * 0.5f + 0.5f) * kWidth);
    const int py = int((clip.y / clip.w * 0.5f + 0.5f) * kHeight);
    if (clip.w <= 0.0f || px < 1 || px >= kWidth - 1 || py < 1 || py >= kHeight - 1) return false;
    *index = (size_t(py) * kWidth + px) * 4;
    return true;
  }
  bool InPane(const glm::vec3& p) const {
    size_t i;
    return Pixel(p, &i);
  }
  // How much the sun shadow darkens the pixel showing `p`.
  float Darkening(const glm::vec3& p) const {
    size_t i = 0;
    Require(Pixel(p, &i), "probe outside pane");
    return float(unshadowed[i]) - float(lit[i]);
  }
  bool Shadowed(const glm::vec3& p) const { return Darkening(p) > 6.0f; }
};

// Scans from `from` (inside the shadow) toward `to` and returns the first
// distance at which the darkening falls below half its value at `from`:
// the middle of the PCF ramp, i.e. where the shadow edge is.
float EdgeDistance(const Probe& probe, const glm::vec3& from, const glm::vec3& to,
                   const std::string& name) {
  const float full = probe.Darkening(from);
  Require(full > 12.0f, name + ": no shadow where the caster must shade");
  const float length = glm::distance(from, to);
  for (float t = 0.0f; t <= length; t += 0.005f) {
    if (probe.Darkening(from + (to - from) * (t / length)) < full * 0.5f) return t;
  }
  Require(false, name + ": shadow never ends");
  return 0.0f;
}

class Harness {
 public:
  Harness() {
    glGenFramebuffers(1, &fbo_);
    glGenTextures(1, &color_);
    glBindTexture(GL_TEXTURE_2D, color_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kWidth, kHeight, 0, GL_RGBA, GL_UNSIGNED_BYTE,
                 nullptr);
    glGenRenderbuffers(1, &depth_);
    glBindRenderbuffer(GL_RENDERBUFFER, depth_);
    glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, kWidth, kHeight);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_, 0);
    glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                              depth_);
    Require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
            "offscreen framebuffer incomplete");
    Require(renderer_.Init(), "renderer init failed");
  }
  ~Harness() {
    renderer_.Destroy();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glDeleteRenderbuffers(1, &depth_);
    glDeleteTextures(1, &color_);
    glDeleteFramebuffers(1, &fbo_);
  }
  // `aoView`: the app's AO view with its sun shadows fully visible. It
  // shades by the shadow term alone (no N.L), so it shows what the shadow
  // map says about faces turned away from the sun.
  Probe Render(const tactics::Scene& scene, const gfx::OrbitCamera& camera,
               bool aoView = false) {
    tactics::GameLogic game(scene);
    Probe probe;
    probe.viewProj = camera.ProjectionMatrix(float(kWidth) / kHeight) * camera.ViewMatrix();
    gfx::RenderDebugOptions options;
    options.disableFov = true;
    if (aoView) {
      options.thermal = true;
      options.thermalShadowVisibility = 1.0f;
      options.thermalShadowDarkness = 0.6f;
    }
    probe.lit = Draw(game, camera, options);
    options.disableShadows = true;
    probe.unshadowed = Draw(game, camera, options);
    return probe;
  }

 private:
  std::vector<unsigned char> Draw(const tactics::GameLogic& game, const gfx::OrbitCamera& camera,
                                  const gfx::RenderDebugOptions& options) {
    renderer_.RenderPane(game, tactics::Team::Blue, false, {}, camera, 0, 0, kWidth, kHeight, {},
                         fbo_, options);
    std::vector<unsigned char> pixels(size_t(kWidth) * kHeight * 4);
    glBindFramebuffer(GL_FRAMEBUFFER, fbo_);
    glReadPixels(0, 0, kWidth, kHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
    Require(glGetError() == GL_NO_ERROR, "GL error during render/readback");
    return pixels;
  }
  GLuint fbo_ = 0, color_ = 0, depth_ = 0;
  gfx::SceneRenderer renderer_;
};

tactics::Obstacle Box(glm::vec3 min, glm::vec3 max) {
  tactics::Obstacle box;
  box.bounds = {min, max};
  return box;
}

void SetYaw(gfx::OrbitCamera* camera, float yaw) { camera->Rotate(yaw - camera->Yaw(), 0.0f); }

// A generated building's shell: thin walls and a thin roof slab.
void AddHollowBuilding(tactics::Scene* scene, glm::vec3 min, glm::vec3 max) {
  constexpr float kWall = 0.45f, kSlab = 0.3f;
  auto& o = scene->obstacles;
  o.push_back(Box(min, {min.x + kWall, max.y, max.z}));
  o.push_back(Box({max.x - kWall, min.y, min.z}, max));
  o.push_back(Box({min.x + kWall, min.y, min.z}, {max.x - kWall, max.y, min.z + kWall}));
  o.push_back(Box({min.x + kWall, min.y, max.z - kWall}, {max.x - kWall, max.y, max.z}));
  o.push_back(Box({min.x + kWall, max.y - kSlab, min.z + kWall},
                  {max.x - kWall, max.y, max.z - kWall}));
}

// The renderer's sun direction (SceneRenderer::Init).
const glm::vec3 kLight = glm::normalize(glm::vec3(0.35f, -1.0f, 0.25f));
// Horizontal travel of the sun ray per unit of drop.
const float kRunX = kLight.x / -kLight.y;
const float kRunZ = kLight.z / -kLight.y;

void Save(const Probe& probe, const std::string& name) {
  const char* dir = std::getenv("SHADOW_BIAS_DUMP");
  if (!dir) return;
  const std::string path = std::string(dir) + "/" + name + ".ppm";
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return;
  std::fprintf(f, "P6 %d %d 255\n", kWidth, kHeight);
  for (int y = kHeight - 1; y >= 0; --y) {
    for (int x = 0; x < kWidth; ++x) std::fwrite(&probe.lit[(size_t(y) * kWidth + x) * 4], 1, 3, f);
  }
  std::fclose(f);
}

// Building A (roof at kRoof) shades the sun-facing west wall of building B
// across a `gap`-wide alley. The shadow line on B's wall is A's roof edge
// projected along the sun ray. Returns the measured edge height minus the
// projected one (negative: the shadow is pulled down/back).
float WallEdgeError(Harness& harness, float mapHalfExtent, float gap, float zoom,
                    const std::string& name) {
  constexpr float kRoof = 12.0f;
  tactics::Scene scene;
  scene.mapHalfExtent = mapHalfExtent;
  // A ends at z = 0; the sun ray also runs +z, so its east roof edge's
  // shadow reaches past that on B's wall, where a camera to the north sees
  // down the alley.
  AddHollowBuilding(&scene, {-6.0f, 0.0f, -8.0f}, {0.0f, kRoof, 0.0f});
  AddHollowBuilding(&scene, {gap, 0.0f, -8.0f}, {gap + 6.0f, kRoof + 4.0f, 8.0f});
  const float edgeY = kRoof - gap / kRunX;
  const float z = gap * kRunZ - 0.3f;
  const float x = gap - 0.005f;
  gfx::OrbitCamera camera;
  SetYaw(&camera, 2.4f);  // From the north-west, past A's north end.
  camera.target = glm::vec3(x, edgeY, z);
  camera.FitToExtent(zoom);
  const Probe probe = harness.Render(scene, camera);
  Save(probe, name);
  const float lit = edgeY - 1.0f + EdgeDistance(probe, {x, edgeY - 1.0f, z}, {x, edgeY + 1.0f, z}, name);
  // No acne on the sunlit rest of B's wall.
  for (float y = edgeY + 0.5f; y < kRoof + 3.5f; y += 0.25f) {
    if (probe.InPane({x, y, z})) Require(!probe.Shadowed({x, y, z}), name + ": acne on the sunlit wall");
  }
  return lit - edgeY;
}

// A thin raised slab (an awning, a car roof, an overpass deck) over flat
// ground: its shadow is the slab's outline shifted along the sun ray.
// Returns the error of the shadow's far edge along +x (negative: pulled
// back toward the slab).
float GroundEdgeError(Harness& harness, float mapHalfExtent, float top, float zoom,
                      const std::string& name) {
  constexpr float kThick = 0.3f;
  tactics::Scene scene;
  scene.mapHalfExtent = mapHalfExtent;
  scene.obstacles.push_back(Box({-3.0f, top - kThick, -3.0f}, {3.0f, top, 3.0f}));
  const float edgeX = 3.0f + top * kRunX;  // The slab's east edge on the ground.
  const float z = top * kRunZ;
  gfx::OrbitCamera camera;
  SetYaw(&camera, 0.0f);  // From the east, looking at the slab's shaded side.
  camera.target = glm::vec3(edgeX, 0.0f, z);
  camera.FitToExtent(zoom);
  const Probe probe = harness.Render(scene, camera);
  Save(probe, name);
  // Start on the ground just east of the slab, inside its shadow.
  const float start = edgeX - std::min(0.6f, top * kRunX - 0.08f);
  const float lit = start + EdgeDistance(probe, {start, 0.0f, z}, {edgeX + 1.0f, 0.0f, z}, name);
  // No acne on the open ground or the slab's sunlit top.
  for (float x = edgeX + 0.3f; x < edgeX + 4.0f; x += 0.25f) {
    for (float dz = -2.0f; dz <= 2.0f; dz += 1.0f) {
      const glm::vec3 p(x, 0.0f, z + dz);
      if (probe.InPane(p)) Require(!probe.Shadowed(p), name + ": acne on open ground");
    }
  }
  for (float t = -2.5f; t <= 2.5f; t += 0.5f) {
    const glm::vec3 p(t, top, 0.0f);
    if (probe.InPane(p)) Require(!probe.Shadowed(p), name + ": acne on the slab top");
  }
  return lit - edgeX;
}

// A wall turned away from the sun is shadowed all the way to its roof line
// and corners: no lit fringe where the depth bias outruns the distance to
// the silhouette. Seen in the AO view, which has no N.L term to hide it.
void CheckBackFacingWall(Harness& harness, float mapHalfExtent, float zoom,
                         const std::string& name) {
  constexpr float kRoof = 12.0f;
  tactics::Scene scene;
  scene.mapHalfExtent = mapHalfExtent;
  scene.obstacles.push_back(Box({-3.0f, 0.0f, -3.0f}, {3.0f, kRoof, 3.0f}));
  const float x = 3.005f;  // The east wall: the sun ray leaves through it.
  gfx::OrbitCamera camera;
  SetYaw(&camera, 0.0f);  // From the east.
  camera.target = glm::vec3(x, kRoof - 2.0f, 0.0f);
  camera.FitToExtent(zoom);
  const Probe probe = harness.Render(scene, camera, /*aoView=*/true);
  Save(probe, name);
  const float full = probe.Darkening({x, kRoof - 6.0f, 0.0f});
  Require(full > 12.0f, name + ": wall facing away from the sun is not shadowed");
  // Stay a couple of screen pixels inside the wall's outline.
  const float inset = 0.05f + zoom * 0.01f;
  for (float y = kRoof - 6.0f; y <= kRoof - inset; y += 0.02f) {
    for (float z : {inset - 3.0f, -2.0f, 0.0f, 2.0f, 3.0f - inset}) {
      const glm::vec3 p(x, y, z);
      if (!probe.InPane(p)) continue;
      if (probe.Darkening(p) < full * 0.8f) {
        char where[96];
        std::snprintf(where, sizeof where, ": lit fringe %.2f m below the roof line at z=%.2f",
                      kRoof - y, z);
        Require(false, name + where);
      }
    }
  }
}

// The light depth range follows the view, not the map, and keeps every
// caster in the height band inside [0, 1] anywhere in the window.
void CheckFit() {
  const glm::vec3 focus(37.0f, 0.0f, -12.0f);
  const gfx::SunShadowFit fit = gfx::FitSunShadow(kLight, focus, 30.0f, -2.0f, 40.0f, 2048);
  Require(fit.depthRange < 120.0f, "light depth range not fitted to the view");
  for (float y : {-2.0f, 19.0f, 40.0f}) {
    for (float u : {-1.0f, 0.0f, 1.0f}) {
      for (float v : {-1.0f, 0.0f, 1.0f}) {
        // A point that lands in the window's (u, v) corner at height y.
        glm::vec3 p = focus + glm::vec3(u * 29.0f * 0.7f, 0.0f, v * 29.0f * 0.7f);
        p += kLight * ((y - p.y) / kLight.y);
        const glm::vec4 clip = fit.lightSpace * glm::vec4(p, 1.0f);
        Require(std::fabs(clip.x) <= 1.0f && std::fabs(clip.y) <= 1.0f, "probe left window");
        Require(clip.z > -1.0f && clip.z < 1.0f, "caster clipped by the light depth range");
      }
    }
  }
}

void Check(Harness& harness) {
  CheckFit();
  bool ok = true;
  // Map half extents: a test box, the default elevated city, a large city.
  for (float extent : {12.0f, 158.0f, 250.0f}) {
    for (float zoom : {8.0f, 30.0f}) {
      // One PCF footprint (about 1.5 shadow texels) plus the 1 cm probe step.
      const float texel = 2.0f * std::min(extent * 1.5f, zoom * 2.4f) / 2048.0f;
      const float tolerance = 2.0f * texel + 0.03f;
      for (float gap : {0.6f, 3.0f}) {
        char name[64];
        std::snprintf(name, sizeof name, "wall_gap%.1f_map%.0f_zoom%.0f", gap, extent, zoom);
        const float error = WallEdgeError(harness, extent, gap, zoom, name);
        std::printf("%-26s edge error %+.3f m (tolerance %.3f)\n", name, error, tolerance);
        ok &= std::fabs(error) <= tolerance;
      }
      {
        char name[64];
        std::snprintf(name, sizeof name, "backwall_map%.0f_zoom%.0f", extent, zoom);
        CheckBackFacingWall(harness, extent, zoom, name);
      }
      for (float top : {0.9f, 3.0f}) {
        char name[64];
        std::snprintf(name, sizeof name, "ground_top%.1f_map%.0f_zoom%.0f", top, extent, zoom);
        const float error = GroundEdgeError(harness, extent, top, zoom, name);
        std::printf("%-26s edge error %+.3f m (tolerance %.3f)\n", name, error, tolerance);
        ok &= std::fabs(error) <= tolerance;
      }
    }
  }
  Require(ok, "shadow edge strays from the projected roof edge");
}
}  // namespace

int main() {
  if (SDL_Init(SDL_INIT_VIDEO) != 0) return 1;
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_Window* window = SDL_CreateWindow("Shadow bias tests", 0, 0, 320, 200,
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
    Harness harness;
    Check(harness);
    std::puts("PASS shadow bias: shadow edges follow the projected roof edge at every map size");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL shadow bias: %s\n", e.what());
    result = 1;
  }
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return result;
}
