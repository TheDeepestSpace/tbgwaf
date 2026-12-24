#pragma once

#include "gfx/Shader.h"
#include "gfx/VoxelAo.h"

namespace gfx {

// What the AO passes need to sample a baked voxel grid (issue #447); built
// from a VoxelAoGrid by the caller. A null/zero binding disables the term.
struct VoxelAoBinding {
  GLuint texture = 0;
  glm::vec3 origin{0.0f};
  glm::vec3 invExtent{0.0f};  // 1 / (dims * voxelSize).
  float voxelSize = 1.0f;     // Effective world units per voxel.
};

// Debug-panel tunables for the thermal contact shading (PR #178 review asked
// for softer, less choppy occlusion with knobs to play with). Defaults are
// the shipped look; the headless visual runner always renders defaults.
struct AmbientOcclusionSettings {
  float radius = 6.0f;    // World-space reach of the shading, in map units.
  float strength = 1.0f;  // Occlusion-to-darkening multiplier.
  int quality = 4;        // Depth samples marched per ray (more = smoother).
  int softness = 3;       // Bilateral blur half-width in pixels.
};

// Grayscale NPR look (tactical-comic cel shading + AO + screen-space
// outlines). Distances are screen pixels so the line weight does not change
// with zoom or pane size. Defaults are the shipped look.
struct NprSettings {
  float outlineThickness = 1.5f;  // Outline reach in screen pixels (0 = off).
  float outlineStrength = 0.85f;  // Outline opacity, 0..1.
  // World size of the finest detail worth outlining (window frames, sills).
  // From afar, edges on features near/below this size would alias into
  // dotted lines, so they fade out and only large steps (silhouettes) keep
  // their outline -- a distance LOD that declutters small screens. 0 = off.
  float detailSize = 0.1f;
  int celBands = 4;               // Lit tone steps (>= 2).
  float celSoftness = 0.5f;       // Band edge width, 0 (hard) .. 1 (fully smooth).
  // Cheaper than the thermal defaults: the AO is evaluated at half
  // resolution and blurred over a small kernel (mobile GPUs).
  AmbientOcclusionSettings ao{4.0f, 0.9f, 3, 1};
};

// The app's default NPR look (tuned thinner/subtler than the struct defaults).
// Shared by the live app and the visual runner so goldens match what ships.
inline NprSettings DefaultAppNprSettings() {
  NprSettings s;
  s.outlineThickness = 0.8f;
  s.outlineStrength = 0.46f;
  s.detailSize = 0.02f;
  return s;
}

// Pane-local, screen-space ambient occlusion for the thermal world. Capture
// opaque color, world normals and depth; composite before translucent geometry
// and sensor processing. Uses only core GLES3/WebGL2 attachment formats.
// Targets grow to the largest pane seen and are shared by every pane; a
// smaller pane uses their lower-left corner.
class AmbientOcclusion {
 public:
  bool Init();
  void Destroy();
  bool Begin(int width, int height, float background);
  // `voxel`/`grid` (issue #447): optional voxel-AO term layered under the
  // screen-space one -- hemisphere rays marched through the baked occupancy
  // grid, combined as 1-(1-ssao)(1-voxel). A null `voxel` -- or one with
  // default-constructed settings (enabled false, scale 1), or an unready
  // grid with scale 1 -- keeps today's screen-space-only output
  // bit-identical. `voxel->resolutionScale` < 1 runs the occlusion pass at
  // reduced resolution (the composite stays full-res), like the NPR path's
  // half-res; it applies even with the voxel term off, so a cheap
  // SSAO-only fallback tier stays cheap.
  void Composite(GLuint target, int x, int y, const glm::mat4& view,
                 const glm::mat4& projection, bool blackHot,
                 const AmbientOcclusionSettings& settings,
                 const VoxelAoSettings* voxel = nullptr,
                 const VoxelAoBinding* grid = nullptr,
                 const NprSettings* outlines = nullptr);  // Non-null: NPR outlines on top.
  // NPR variant: half-res AO, then one full-res pass that applies the AO
  // and draws depth/normal outlines. Figures (normal alpha 0) keep their
  // team color; only a lightly darkened rim is drawn on them.
  void CompositeNpr(GLuint target, int x, int y, const glm::mat4& view,
                    const glm::mat4& projection, const NprSettings& settings,
                    const VoxelAoSettings* voxel = nullptr,
                    const VoxelAoBinding* grid = nullptr);
  // See-through geometry: BeginFaded() rebinds the G-buffer (keeping the
  // opaque depth, stencil cleared) so the faded blocks can be drawn into it
  // tagged (normal alpha 0.75 for the shell, 0.5 for a faded building's
  // floors and stairs); CompositeFadedOutlines() then blends outlines of
  // just those pixels onto `target`, scaled by `opacity` or
  // `interiorOpacity` per tag.
  void BeginFaded();
  // Round maps (issue #398): contact shading and outlines fade out with the
  // lit pass's haze past the playable circle (radius 0 = none).
  void SetHaze(float radius, float depth) { haze_ = glm::vec2(radius, depth); }
  void CompositeFadedOutlines(GLuint target, int x, int y, const glm::mat4& view,
                              const glm::mat4& projection, const NprSettings& settings,
                              float opacity, float interiorOpacity);
  // The occlusion target the last Composite/CompositeNpr sampled, so the
  // see-through colour redraw can shade its ghost by the same per-pixel
  // occlusion the composite applied to the opaque backdrop (PR #448 review:
  // unshaded flat-white slabs over the AO-darkened world read as angle-
  // dependent patches). OcclusionUvScale() maps pane-relative UVs (0..1
  // across the pane) into this texture, reduced AO resolution included.
  GLuint OcclusionTexture() const { return occlusion_; }
  glm::vec2 OcclusionUvScale() const { return occlusionUvScale_; }

 private:
  Shader occlusionShader_, compositeShader_, nprShader_, fadedOutlineShader_;
  GLuint sceneFbo_ = 0, occlusionFbo_ = 0, vao_ = 0;
  GLuint color_ = 0, normal_ = 0, depth_ = 0, occlusion_ = 0;
  glm::vec2 haze_{0.0f};
  glm::vec2 occlusionUvScale_{0.0f};
  int width_ = 0, height_ = 0;                    // Current pane.
  int allocatedWidth_ = 0, allocatedHeight_ = 0;  // Target textures.
  bool warned_ = false;
};

}  // namespace gfx
