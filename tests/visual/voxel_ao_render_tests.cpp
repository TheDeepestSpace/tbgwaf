// Exercise the voxel-AO hybrid (issue #447) without screenshot goldens: the
// toggle changes the image and is deterministic, disabling it restores the
// screen-space-only output bit-exactly (golden safety), voxel-only darkens
// building bases, the bounce tint warms the grayscale world, the reduced-
// resolution path works, a world change re-bakes the grid in place, and the
// AO-view sun-shadow sliders (PR #448 review) work and default to off.
// Set VOXEL_AO_DUMP_DIR to also write PPM images.
#include <SDL.h>
#include <GLES3/gl3.h>

#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "game/WorldChange.h"
#include "gfx/SceneRenderer.h"

namespace {
void Require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

std::vector<unsigned char> Capture(int x, int y, int width, int height) {
  std::vector<unsigned char> pixels(width * height * 4);
  glReadPixels(x, y, width, height, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
  Require(glGetError() == GL_NO_ERROR, "GL error during voxel AO render/readback");
  return pixels;
}

void Dump(const char* name, const std::vector<unsigned char>& px, int w, int h) {
  const char* dir = std::getenv("VOXEL_AO_DUMP_DIR");
  if (!dir) return;
  const std::string path = std::string(dir) + "/" + name + ".ppm";
  FILE* f = std::fopen(path.c_str(), "wb");
  if (!f) return;
  std::fprintf(f, "P6\n%d %d\n255\n", w, h);
  for (int row = h - 1; row >= 0; --row)
    for (int col = 0; col < w; ++col) std::fwrite(&px[(row * w + col) * 4], 1, 3, f);
  std::fclose(f);
}

long TotalRed(const std::vector<unsigned char>& px) {
  long sum = 0;
  for (size_t i = 0; i < px.size(); i += 4) sum += px[i];
  return sum;
}

// Pixels leaning warm (r > b): the bounce tint's signature in a world that
// is otherwise gray or cool.
long WarmPixels(const std::vector<unsigned char>& px) {
  long warm = 0;
  for (size_t i = 0; i < px.size(); i += 4) {
    if (px[i] > px[i + 2] + 2) ++warm;
  }
  return warm;
}

void CheckRenderer() {
  constexpr int width = 320, height = 192, x = 7, y = 5;
  constexpr int targetWidth = 340, targetHeight = 200;
  GLuint fbo = 0, color = 0, depth = 0;
  glGenFramebuffers(1, &fbo);
  glGenTextures(1, &color);
  glBindTexture(GL_TEXTURE_2D, color);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, targetWidth, targetHeight, 0, GL_RGBA,
               GL_UNSIGNED_BYTE, nullptr);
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

  // A street canyon: two tall slabs with a gap between them, so the voxel
  // term has long-reach geometry the screen-space pass cannot see.
  tactics::Scene scene;
  scene.mapHalfExtent = 12.0f;
  const auto slab = [](glm::vec3 lo, glm::vec3 hi) {
    tactics::Obstacle o;
    o.bounds = {lo, hi};
    o.footprint = {{lo.x, lo.z}, {hi.x, lo.z}, {hi.x, hi.z}, {lo.x, hi.z}};
    return o;
  };
  scene.obstacles.push_back(slab({-6.0f, 0.0f, -8.0f}, {-2.0f, 9.0f, 8.0f}));
  scene.obstacles.push_back(slab({2.0f, 0.0f, -8.0f}, {6.0f, 9.0f, 8.0f}));
  tactics::Unit enemy;
  enemy.id = 7;
  enemy.team = tactics::Team::Red;
  enemy.position = glm::vec3(9.0f, 0.0f, 0.0f);
  scene.units.push_back(enemy);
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
  options.thermal = true;  // The AO view, like the live app and the goldens.
  auto render = [&]() {
    renderer.RenderPane(game, tactics::Team::Blue, false, {}, camera, x, y, width, height, {},
                        fbo, options);
    return Capture(x, y, width, height);
  };

  const auto ssaoOnly = render();
  Dump("ssao_only", ssaoOnly, width, height);
  Require(render() == ssaoOnly, "Baseline SSAO render is not deterministic");

  gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Desktop, &options.voxelAo);
  options.voxelAo.bounce = false;  // Bounce is asserted separately below.
  const auto hybrid = render();
  Dump("hybrid", hybrid, width, height);
  Require(hybrid != ssaoOnly, "Enabling voxel AO did not change the image");
  Require(render() == hybrid, "Voxel AO render is not deterministic");
  Require(TotalRed(hybrid) < TotalRed(ssaoOnly),
          "The voxel term should darken the street canyon");
  Require(Capture(0, 0, 1, 1) == std::vector<unsigned char>({255, 0, 255, 255}),
          "Voxel AO wrote outside its viewport");

  // Voxel-only: still darker than no AO at all, and different from hybrid
  // (the screen-space contact detail is really gone).
  options.voxelAo.ssao = false;
  const auto voxelOnly = render();
  Dump("voxel_only", voxelOnly, width, height);
  Require(voxelOnly != hybrid, "Disabling SSAO under the hybrid had no effect");
  Require(TotalRed(voxelOnly) < TotalRed(ssaoOnly),
          "Voxel-only AO should still darken the scene");
  options.voxelAo.ssao = true;
  Require(render() == hybrid, "SSAO toggle leaked state");

  // Bounce tint: warms the occluded fraction of the grayscale world.
  options.voxelAo.bounce = true;
  const auto bounced = render();
  Dump("bounce", bounced, width, height);
  Require(bounced != hybrid, "Bounce tint had no effect");
  Require(WarmPixels(bounced) > WarmPixels(hybrid) + 100,
          "Bounce tint did not warm the occluded areas");
  options.voxelAo.bounce = false;
  Require(render() == hybrid, "Bounce setting leaked state");

  // Reduced-resolution AO (the mobile preset's path): deterministic and
  // restores the exact full-res output when set back.
  options.voxelAo.resolutionScale = 0.5f;
  const auto halfRes = render();
  Require(halfRes != hybrid, "Half-res AO should differ from full-res");
  Require(render() == halfRes, "Half-res AO render is not deterministic");
  options.voxelAo.resolutionScale = 1.0f;
  Require(render() == hybrid, "Resolution scale leaked state");

  // Destruction: removing a building re-bakes the grid in place (same
  // GameLogic, bumped sight revision) and visibly lifts the street shading.
  {
    tactics::WorldChange change;
    change.id = static_cast<int>(game.WorldLog().size());
    change.kind = tactics::WorldChangeKind::ObstacleRemoved;
    change.target = 0;
    Require(game.AcceptWorldChange(change), "World change was rejected");
    const auto afterBlast = render();
    Dump("after_blast", afterBlast, width, height);
    Require(afterBlast != hybrid, "Voxel grid did not re-bake after a world change");
    Require(TotalRed(afterBlast) > TotalRed(hybrid),
            "Removing a canyon wall should brighten the street");
    Require(render() == afterBlast, "Post-change voxel AO render is not deterministic");
  }

  // Switching the feature off restores the screen-space-only output
  // bit-exactly -- the golden-safety guarantee (the destroyed wall changed
  // the scene, so compare against a fresh SSAO-only render).
  gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Off, &options.voxelAo);
  const auto offAfter = render();
  options.voxelAo = gfx::VoxelAoSettings{};
  Require(render() == offAfter, "Preset Off must equal the default-constructed settings");

  // Sun shadows under the AO view (PR #448 review): off by default; the
  // sliders darken the remaining wall's cast shadow, scale with darkness,
  // and "Disable shadows" or zero visibility restore the plain output.
  options.thermalShadowVisibility = 1.0f;
  options.thermalShadowDarkness = 0.5f;
  const auto shadowed = render();
  Dump("ao_shadows", shadowed, width, height);
  Require(shadowed != offAfter, "AO-view shadow sliders had no effect");
  Require(TotalRed(shadowed) < TotalRed(offAfter), "AO-view shadows should darken the scene");
  Require(render() == shadowed, "AO-view shadow render is not deterministic");
  options.thermalShadowDarkness = 1.0f;
  Require(TotalRed(render()) < TotalRed(shadowed), "Shadow darkness should deepen the shadow");
  options.thermalShadowVisibility = 0.5f;
  options.thermalShadowDarkness = 0.5f;
  const auto faded = render();
  Require(TotalRed(faded) > TotalRed(shadowed) && TotalRed(faded) < TotalRed(offAfter),
          "Shadow visibility should fade the shadow");
  options.disableShadows = true;
  Require(render() == offAfter, "Disable shadows must override the AO-view shadow sliders");
  options.disableShadows = false;
  options.thermalShadowVisibility = 0.0f;
  Require(render() == offAfter, "Zero shadow visibility must restore the plain AO output");

  // Soft lighting (PR #448 follow-up): hemisphere ambient changes the image
  // deterministically; ambient-only AO darkens less than whole-pixel AO;
  // albedo variation and exposure act; the coloured bounce warms the
  // occluded pixels around the red figure by the remaining canyon wall; and
  // neutral settings restore the legacy output bit-exactly.
  {
    gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Desktop, &options.voxelAo);
    options.voxelAo.bounce = false;
    const auto legacy = render();
    gfx::LightingSettings& lighting = options.lighting;
    gfx::ApplyLightingPreset(gfx::AoQualityPreset::Desktop, &lighting, &options.thermalAo,
                             &options.thermalShadowVisibility, &options.thermalShadowDarkness);
    lighting.colorBounce = false;
    const auto soft = render();
    Dump("soft_lighting", soft, width, height);
    Require(soft != legacy, "Soft lighting had no effect");
    Require(render() == soft, "Soft lighting render is not deterministic");

    // Soft block-edge bevel (issue #448): on under the preset. Toggling it
    // off -- or zeroing either slider -- must restore hard edges exactly;
    // the radius slider keeps acting past the default.
    Require(lighting.bevel, "Preset should turn the edge bevel on");
    lighting.bevel = false;
    const auto hardEdges = render();
    Dump("bevel_off", hardEdges, width, height);
    Require(hardEdges != soft, "Edge bevel had no effect");
    Require(render() == hardEdges, "Hard-edge render is not deterministic");
    lighting.bevel = true;
    lighting.bevelRadius = 0.0f;
    Require(render() == hardEdges, "Zero bevel radius must keep hard edges");
    lighting.bevelRadius = 0.25f;
    Require(render() != soft && render() != hardEdges, "Bevel radius slider had no effect");
    lighting.bevelRadius = 0.06f;
    lighting.bevelStrength = 0.0f;
    Require(render() == hardEdges, "Zero bevel strength must keep hard edges");
    lighting.bevelStrength = 1.0f;
    Require(render() == soft, "Bevel sliders leaked state");

    lighting.aoAmbientOnly = 0.0f;
    Require(TotalRed(render()) < TotalRed(soft),
            "Whole-pixel AO should darken more than ambient-only AO");
    lighting.aoAmbientOnly = 1.0f;

    lighting.albedoVariation = 0.0f;
    Require(render() != soft, "Albedo variation had no effect");
    lighting.albedoVariation = 0.55f;

    const float exposure = lighting.exposure;
    lighting.exposure = exposure * 1.3f;
    Require(TotalRed(render()) > TotalRed(soft), "Exposure should brighten the image");
    lighting.exposure = exposure;

    lighting.colorBounce = true;
    const auto colorBounced = render();
    Dump("color_bounce", colorBounced, width, height);
    Require(WarmPixels(colorBounced) > WarmPixels(soft) + 50,
            "Coloured bounce did not tint the occluded pixels near the red figure");
    lighting.colorBounce = false;
    Require(render() == soft, "Coloured bounce leaked state");

    options.lighting = gfx::LightingSettings{};
    options.thermalAo = gfx::AmbientOcclusionSettings{};
    options.thermalShadowVisibility = 0.0f;
    options.thermalShadowDarkness = 0.5f;
    Require(render() == legacy, "Neutral lighting must restore the legacy output");
  }

  renderer.Destroy();
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteRenderbuffers(1, &depth);
  glDeleteTextures(1, &color);
  glDeleteFramebuffers(1, &fbo);
}

// PR #407 review: the see-through mechanic must not change the voxel AO of
// the surrounding world -- a ghost building is still standing and keeps
// shading its neighbours; only what the cutaway reveals (receivers inside
// the faded volume) reads the shell as gone. A block between the camera and
// a blue figure fades; pixels on a separate wall across the street (clear of
// the ghost on screen) must not change at all.
void CheckFadedVolumes() {
  constexpr int width = 320, height = 192;
  GLuint fbo = 0, color = 0, depth = 0;
  glGenFramebuffers(1, &fbo);
  glGenTextures(1, &color);
  glBindTexture(GL_TEXTURE_2D, color);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenRenderbuffers(1, &depth);
  glBindRenderbuffer(GL_RENDERBUFFER, depth);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depth);
  Require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
          "Offscreen framebuffer incomplete");

  tactics::Scene scene;
  scene.mapHalfExtent = 12.0f;
  const auto slab = [](glm::vec3 lo, glm::vec3 hi) {
    tactics::Obstacle o;
    o.bounds = {lo, hi};
    o.footprint = {{lo.x, lo.z}, {hi.x, lo.z}, {hi.x, hi.z}, {lo.x, hi.z}};
    return o;
  };
  // The default orbit camera sits toward +x/-z; this block straddles its
  // sightline to a figure at the origin, so it fades. The wall sits to the
  // camera's screen-right, across the street, within the voxel term's reach
  // of the block.
  scene.obstacles.push_back(slab({1.0f, 0.0f, -5.0f}, {4.0f, 8.0f, -1.0f}));
  scene.obstacles.push_back(slab({-8.0f, 0.0f, -7.0f}, {-5.0f, 8.0f, -3.0f}));
  tactics::Unit probe;
  probe.id = 3;
  probe.team = tactics::Team::Blue;
  probe.position = glm::vec3(0.0f, 0.0f, 0.0f);
  scene.units.push_back(probe);
  tactics::GameLogic game(scene);
  gfx::OrbitCamera camera;
  camera.FitToExtent(scene.mapHalfExtent);
  gfx::SceneRenderer renderer;
  Require(renderer.Init(), "Renderer initialization failed");

  gfx::RenderDebugOptions options;
  options.disableFov = true;
  options.thermal = true;
  gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Desktop, &options.voxelAo);
  options.voxelAo.bounce = false;
  // A short screen-space radius keeps the SSAO term's samples around the
  // ghost's silhouette well clear of the compared wall region.
  options.thermalAo.radius = 2.0f;
  auto render = [&]() {
    renderer.RenderPane(game, tactics::Team::Blue, false, {}, camera, 0, 0, width, height, {},
                        fbo, options);
    return Capture(0, 0, width, height);
  };

  options.disableOcclusionFade = true;
  const auto solid = render();
  Dump("faded_volume_solid", solid, width, height);
  options.disableOcclusionFade = false;
  const auto faded = render();
  Dump("faded_volume_faded", faded, width, height);
  Require(faded != solid, "The block between camera and figure did not fade");
  Require(render() == faded, "Faded render is not deterministic");

  // The right 30% of the pane (the wall and the street around it, clear of
  // the ghost): fading the block must leave it bit-identical.
  const auto rightRegion = [&](const std::vector<unsigned char>& px) {
    std::vector<unsigned char> out;
    for (int row = 0; row < height; ++row) {
      const int first = width * 7 / 10;
      out.insert(out.end(), px.begin() + (row * width + first) * 4,
                 px.begin() + (row + 1) * width * 4);
    }
    return out;
  };
  Require(rightRegion(faded) == rightRegion(solid),
          "Fading a block changed the shading of the world beside it");

  renderer.Destroy();
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteRenderbuffers(1, &depth);
  glDeleteTextures(1, &color);
  glDeleteFramebuffers(1, &fbo);
}

// PR #407 follow-up: a faded building's occlusion volume is the union of its
// parts, so a multi-part building's box can cover open street (the reported
// artifact: flat bright rectangles on the ground around ghosts, with a hard
// edge at the box boundary). Only receivers the ghost covers -- under its
// roof or slabs -- read the shell as gone; open ground inside the box keeps
// the ghost's shade. Two towers of one building flank a street gap; the
// nearer tower straddles the camera's sightline to a figure, so the whole
// building fades and its union box spans the gap, which must stay
// bit-identical.
void CheckFadedVolumeStreet() {
  constexpr int width = 320, height = 192;
  GLuint fbo = 0, color = 0, depth = 0;
  glGenFramebuffers(1, &fbo);
  glGenTextures(1, &color);
  glBindTexture(GL_TEXTURE_2D, color);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenRenderbuffers(1, &depth);
  glBindRenderbuffer(GL_RENDERBUFFER, depth);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depth);
  Require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
          "Offscreen framebuffer incomplete");

  tactics::Scene scene;
  scene.mapHalfExtent = 12.0f;
  const auto slab = [](glm::vec3 lo, glm::vec3 hi) {
    tactics::Obstacle o;
    o.bounds = {lo, hi};
    o.footprint = {{lo.x, lo.z}, {hi.x, lo.z}, {hi.x, hi.z}, {lo.x, hi.z}};
    o.building = 0;
    return o;
  };
  scene.obstacles.push_back(slab({0.0f, 0.0f, -5.0f}, {3.0f, 8.0f, -1.0f}));
  scene.obstacles.push_back(slab({9.0f, 0.0f, -5.0f}, {12.0f, 8.0f, -1.0f}));
  scene.buildings.emplace_back();
  tactics::Unit probe;
  probe.id = 3;
  probe.team = tactics::Team::Blue;
  probe.position = glm::vec3(0.0f, 0.0f, 0.0f);
  scene.units.push_back(probe);
  tactics::GameLogic game(scene);
  gfx::OrbitCamera camera;
  camera.FitToExtent(scene.mapHalfExtent);
  gfx::SceneRenderer renderer;
  Require(renderer.Init(), "Renderer initialization failed");

  gfx::RenderDebugOptions options;
  options.disableFov = true;
  options.thermal = true;
  gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Desktop, &options.voxelAo);
  options.voxelAo.bounce = false;
  // A short screen-space radius keeps the SSAO term's samples in the middle
  // of the gap clear of the towers' silhouettes.
  options.thermalAo.radius = 2.0f;
  auto render = [&]() {
    renderer.RenderPane(game, tactics::Team::Blue, false, {}, camera, 0, 0, width, height, {},
                        fbo, options);
    return Capture(0, 0, width, height);
  };

  options.disableOcclusionFade = true;
  const auto solid = render();
  Dump("faded_street_solid", solid, width, height);
  options.disableOcclusionFade = false;
  const auto faded = render();
  Dump("faded_street_faded", faded, width, height);
  Require(faded != solid, "The tower between camera and figure did not fade");

  // The street gap between the towers, inside the building's union box but
  // under open sky: fading must leave it bit-identical. The window sits in
  // the middle of the gap, clear of both ghost silhouettes and of the SSAO
  // fringe around them (radius 2.0 above).
  const auto gapRegion = [&](const std::vector<unsigned char>& px) {
    std::vector<unsigned char> out;
    for (int row = 46; row < 66; ++row) {
      out.insert(out.end(), px.begin() + (row * width + 115) * 4,
                 px.begin() + (row * width + 135) * 4);
    }
    return out;
  };
  Require(gapRegion(faded) == gapRegion(solid),
          "Fading a two-tower building changed the open street between the towers");

  renderer.Destroy();
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glDeleteRenderbuffers(1, &depth);
  glDeleteTextures(1, &color);
  glDeleteFramebuffers(1, &fbo);
}

// PR #407 follow-up: free-standing faded pieces (an overpass deck, its
// piers) got no occlusion volume at all, so the street a ghost deck reveals
// kept the still-baked deck's occupancy overhead and slammed to the
// occlusion cap -- a dark rectangle the size of the deck's footprint on the
// road below (the rectangles reported on the pages deployment). A faded
// elevated slab over the road: the road beneath it must read exactly as a
// scene without the slab, while the road beside it keeps the ghost's shade.
void CheckFadedDeckStreet() {
  constexpr int width = 320, height = 192;
  GLuint fbo = 0, color = 0, depth = 0;
  glGenFramebuffers(1, &fbo);
  glGenTextures(1, &color);
  glBindTexture(GL_TEXTURE_2D, color);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glGenRenderbuffers(1, &depth);
  glBindRenderbuffer(GL_RENDERBUFFER, depth);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER, depth);
  Require(glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE,
          "Offscreen framebuffer incomplete");

  const auto buildScene = [](bool withDeck) {
    tactics::Scene scene;
    scene.mapHalfExtent = 12.0f;
    // A tall block clear of the sightline pins the bake's bounds, so both
    // scenes share one grid and the comparison below can be bit-exact.
    tactics::Obstacle anchor;
    anchor.bounds = {{-11.0f, 0.0f, -11.0f}, {-9.0f, 8.0f, -9.0f}};
    anchor.footprint = {{-11.0f, -11.0f}, {-9.0f, -11.0f}, {-9.0f, -9.0f}, {-11.0f, -9.0f}};
    scene.obstacles.push_back(anchor);
    if (withDeck) {
      // An elevated slab straddling the default camera's (+x/-z) sightline
      // to the figure at the origin, floating like an overpass deck: a walk
      // surface with no building, so it fades as a free piece.
      tactics::WalkSurface deck;
      deck.vertices = {{1.0f, 7.5f, -7.0f},
                       {1.0f, 7.5f, 1.0f},
                       {8.0f, 7.5f, 1.0f},
                       {8.0f, 7.5f, -7.0f}};
      deck.overpass = true;
      scene.walkSurfaces.push_back(deck);
    }
    tactics::Unit probe;
    probe.id = 3;
    probe.team = tactics::Team::Blue;
    probe.position = glm::vec3(0.0f, 0.0f, 0.0f);
    scene.units.push_back(probe);
    return scene;
  };

  gfx::SceneRenderer renderer;
  Require(renderer.Init(), "Renderer initialization failed");
  gfx::RenderDebugOptions options;
  options.disableFov = true;
  options.thermal = true;
  gfx::ApplyAoQualityPreset(gfx::AoQualityPreset::Desktop, &options.voxelAo);
  options.voxelAo.bounce = false;
  // A short screen-space radius keeps the SSAO term's street samples clear
  // of the deck's silhouette.
  options.thermalAo.radius = 2.0f;
  gfx::OrbitCamera camera;
  camera.FitToExtent(12.0f);

  const auto render = [&](tactics::GameLogic& game) {
    renderer.RenderPane(game, tactics::Team::Blue, false, {}, camera, 0, 0, width, height, {},
                        fbo, options);
    return Capture(0, 0, width, height);
  };
  tactics::GameLogic withDeck(buildScene(true));
  tactics::GameLogic noDeck(buildScene(false));

  options.disableOcclusionFade = true;
  const auto solid = render(withDeck);
  Dump("faded_deck_solid", solid, width, height);
  options.disableOcclusionFade = false;
  const auto faded = render(withDeck);
  Dump("faded_deck_faded", faded, width, height);
  options.disableOcclusionFade = true;
  const auto bare = render(noDeck);
  Dump("faded_deck_bare", bare, width, height);
  Require(faded != solid, "The deck between camera and figure did not fade");

  const auto region = [&](const std::vector<unsigned char>& px, int row0, int row1, int col0,
                          int col1) {
    std::vector<unsigned char> out;
    for (int row = row0; row < row1; ++row) {
      out.insert(out.end(), px.begin() + (row * width + col0) * 4,
                 px.begin() + (row * width + col1) * 4);
    }
    return out;
  };
  // The road under the deck, visible below the ghost's silhouette: it must
  // read exactly as if the deck were not there. On the previous code it
  // kept the baked deck's occupancy overhead and went flat-dark.
  Require(region(faded, 34, 44, 150, 159) == region(bare, 34, 44, 150, 159),
          "The road under a faded deck still carries the ghost deck's occlusion");
  // The road beside the deck's footprint keeps the ghost's shade: fading
  // must not lift the deck's occlusion off its surroundings.
  Require(region(faded, 26, 44, 190, 240) == region(solid, 26, 44, 190, 240),
          "Fading a deck changed the street beside its footprint");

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
  SDL_Window* window = SDL_CreateWindow("Voxel AO renderer tests", 0, 0, 340, 200,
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
    CheckFadedVolumes();
    CheckFadedVolumeStreet();
    CheckFadedDeckStreet();
    std::puts(
        "PASS voxel AO renderer: hybrid combine, voxel-only, bounce tint, half-res, re-bake, soft lighting, faded volumes, faded street, faded deck");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL voxel AO renderer: %s\n", e.what());
    result = 1;
  }
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return result;
}
