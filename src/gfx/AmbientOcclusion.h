#pragma once

#include <vector>

#include "gfx/Diorama.h"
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
  // Camera-faded (see-through) volumes (PR #407 review). The bake keeps
  // faded geometry, so a ghost building shades its surroundings exactly like
  // the standing building it still is; only a receiver inside one of these
  // boxes skips occupancy hits inside that box, so the cutaway it reveals
  // (interior floors, the ground under the ghost) reads as if the shell were
  // gone -- the screen-space term already sees the world that way because
  // the opaque pass skips faded geometry. Boxes past kMaxFadedVolumes are
  // ignored by the occlusion pass.
  static constexpr int kMaxFadedVolumes = 16;
  struct FadedVolume {
    glm::vec3 min{0.0f};
    glm::vec3 max{0.0f};
  };
  std::vector<FadedVolume> fadedVolumes;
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

// Soft-lighting look for the AO view (PR #448 follow-up): hemisphere ambient
// (a cool sky tint from above, a warm/neutral ground bounce from below), AO
// multiplied into that ambient term rather than the whole pixel, subtle
// per-material albedo tints with low-frequency tone variation, an optional
// coloured bounce around saturated objects, and an exposure/contrast pair
// applied by the composite. A default-constructed value is an exact no-op:
// every guard in the shaders branches away before touching the pixel, so
// the pre-existing goldens stay bit-identical.
struct LightingSettings {
  // Replace the flat material tones with albedo * (hemisphere ambient + sun
  // diffuse). Sun shadows (the AO view's shadow sliders) attenuate only the
  // sun term, so shade lifts to the ambient floor instead of going black.
  // The light is normalised so a fully sunlit, sky-facing surface gets
  // exactly its albedo brightness: each tone profile keeps its tuned
  // ceiling, and the ambient/sun values set the shade depth and hue ratio
  // rather than re-exposing the image (that's what `exposure` is for).
  bool hemisphere = false;
  glm::vec3 skyColor{0.60f, 0.67f, 0.78f};    // Ambient on up-facing surfaces.
  glm::vec3 groundColor{0.78f, 0.74f, 0.68f}; // Bounce on down-facing surfaces.
  float ambientIntensity = 0.85f;             // Scales both hemisphere colours.
  float sunIntensity = 0.35f;                 // Direct (lambert) term on top.
  // 0 = AO darkens the whole pixel (legacy), 1 = only its ambient share --
  // contact shading stays in the shade tones, sunlit surfaces keep their
  // light. Fractions blend between the two.
  float aoAmbientOnly = 0.0f;
  // Per-material chroma (warm masonry, cool asphalt/metal/glass) plus
  // low-frequency tone patchiness at building scale, both scaled by this.
  float albedoVariation = 0.0f;
  // Coloured bounce: occluded pixels near a saturated object (figures, for
  // now the only chromatic things in the scene) lean toward its albedo.
  bool colorBounce = false;
  float colorBounceStrength = 0.6f;
  float exposure = 1.0f;  // Post multiply on the composited pane...
  float contrast = 1.0f;  // ...then a pivot around mid-gray.
  // Soft, chamfered-looking block edges (issue #448): within bevelRadius of
  // a building/obstacle block edge the fragment normal turns toward the
  // adjacent face (a rounded-edge falloff), so edges catch light, shadow
  // and AO softly. The radius is world metres, constant whatever the block's
  // scale. Applies to both the normal and the thermal/AO lit paths; figures
  // and spheres are untouched. Off keeps the legacy hard edges bit-exactly.
  bool bevel = false;
  float bevelRadius = 0.06f;   // World metres, 0..0.25.
  float bevelStrength = 1.0f;  // 0 = hard edges, 1 = fully rounded normals.

  bool operator==(const LightingSettings& o) const {
    return hemisphere == o.hemisphere && skyColor == o.skyColor &&
           groundColor == o.groundColor && ambientIntensity == o.ambientIntensity &&
           sunIntensity == o.sunIntensity && aoAmbientOnly == o.aoAmbientOnly &&
           albedoVariation == o.albedoVariation && colorBounce == o.colorBounce &&
           colorBounceStrength == o.colorBounceStrength && exposure == o.exposure &&
           contrast == o.contrast && bevel == o.bevel && bevelRadius == o.bevelRadius &&
           bevelStrength == o.bevelStrength;
  }
  bool operator!=(const LightingSettings& o) const { return !(*this == o); }
};

// One saturated object the composite's coloured bounce tints occluded
// pixels around (position/world radius/albedo).
struct BounceLight {
  glm::vec3 position{0.0f};
  float radius = 3.0f;
  glm::vec3 color{1.0f};
};

// Per-preset defaults of the soft-lighting look, applied alongside
// ApplyAoQualityPreset. Off restores the neutral legacy values (and leaves
// `contact` and the shadow sliders alone -- the legacy look owns those);
// the quality tiers share one look, except the coloured bounce stays off on
// Mobile. `contact` (the screen-space AO) is softened to a short radius and
// lower strength: gentle gradients at contacts, while the long-reach
// darkening stays the voxel term's job and the ambient-only AO keeps either
// from crushing streets toward black. Null out-params are skipped.
void ApplyLightingPreset(AoQualityPreset preset, LightingSettings* lighting,
                         AmbientOcclusionSettings* contact, float* shadowVisibility,
                         float* shadowDarkness);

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

// Pane-local screen-space passes for thermal, NPR and diorama views.
// AO/NPR shade opaque geometry. Diorama filters the completed 3D pane.
// Uses only core GLES3/WebGL2 attachment formats.
// Targets grow to the largest pane seen and are shared by every pane; a
// smaller pane uses their lower-left corner.
class AmbientOcclusion {
 public:
  bool Init();
  void Destroy();
  bool Begin(int width, int height, const glm::vec3& background, bool diorama, bool shaded);
  // The lit pane can keep drawing into the original capture. AO/NPR need
  // a separate target because they sample it and reuse it for faded outlines.
  GLuint DioramaTarget() const { return DioramaSource().fbo; }
  static void SetMaskWrites(bool enabled);
  void CompositeDiorama(GLuint target, int x, int y, const glm::mat4& projection,
                        float orbitDistance, const DioramaSettings& settings);
  // `voxel`/`grid` (issue #447): optional voxel-AO term layered under the
  // screen-space one -- hemisphere rays marched through the baked occupancy
  // grid, combined as 1-(1-ssao)(1-voxel). A null `voxel` -- or one with
  // default-constructed settings (enabled false, scale 1), or an unready
  // grid with scale 1 -- keeps today's screen-space-only output
  // bit-identical. `voxel->resolutionScale` < 1 runs the occlusion pass at
  // reduced resolution (the composite stays full-res), like the NPR path's
  // half-res; it applies even with the voxel term off, so a cheap
  // SSAO-only fallback tier stays cheap.
  // `lighting`/`bounceLights` (PR #448 follow-up): the soft-lighting look's
  // composite-side terms -- AO scaled by the scene's per-pixel ambient
  // fraction (written to the capture's alpha), the coloured bounce around
  // `bounceLights`, and the final exposure/contrast. Null (or neutral
  // settings) keeps the output bit-identical.
  void Composite(GLuint target, int x, int y, const glm::mat4& view,
                 const glm::mat4& projection, bool blackHot,
                 const AmbientOcclusionSettings& settings,
                 const VoxelAoSettings* voxel = nullptr,
                 const VoxelAoBinding* grid = nullptr,
                 const NprSettings* outlines = nullptr,  // Non-null: NPR outlines on top.
                 const LightingSettings* lighting = nullptr,
                 const std::vector<BounceLight>* bounceLights = nullptr);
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
  // Issue #405 see-through crossfade: SaveScene() copies the G-buffer
  // aside and rebinds it for more opaque geometry (depth kept), so a second
  // Composite() can show the scene with blocks mid-transition still opaque;
  // RestoreScene() puts the saved G-buffer back for the passes that follow.
  void SaveScene();
  void RestoreScene();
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
  Shader reduceShader_, discBlurShader_, dioramaShader_;
  // Lazily allocated half-resolution colour targets for downsampling and blur.
  GLuint reducedFbo_ = 0, blurFbo_ = 0, reduced_ = 0, blur_ = 0;
  struct Capture {
    // Attachment 1 holds normals and material tags in the scene, and only
    // a blur mask after shading. The lit view reuses the normals' red channel.
    GLuint fbo = 0, color = 0, attributes = 0, depth = 0;
    bool Resize(int width, int height, bool normals);
    void Destroy();
  };
  Capture scene_, shaded_;
  bool useShaded_ = false;
  const Capture& DioramaSource() const { return useShaded_ ? shaded_ : scene_; }
  GLuint occlusionFbo_ = 0, occlusion_ = 0, vao_ = 0;
  GLuint backupFbo_ = 0, backupColor_ = 0, backupNormal_ = 0, backupDepth_ = 0;
  int backupWidth_ = 0, backupHeight_ = 0;
  glm::vec2 haze_{0.0f};
  glm::vec2 occlusionUvScale_{0.0f};
  int width_ = 0, height_ = 0;                    // Current pane.
  int allocatedWidth_ = 0, allocatedHeight_ = 0;  // Target textures.
  bool warned_ = false;
};

}  // namespace gfx
