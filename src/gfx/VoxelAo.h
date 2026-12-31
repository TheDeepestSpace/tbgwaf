#pragma once

#include <GLES3/gl3.h>
#include <glm/glm.hpp>

#include "game/VoxelOccupancy.h"

namespace tactics {
struct Scene;
}

namespace gfx {

// Voxel ambient occlusion settings (issue #447): world-space hemisphere rays
// marched through a baked occupancy grid, combined with the existing
// screen-space AO (which keeps the tight contact detail). All defaults are
// "off"/neutral so existing goldens and the visual runner are unchanged.
struct VoxelAoSettings {
  bool enabled = false;      // Sample the baked grid per pixel.
  bool ssao = true;          // Keep the screen-space contact term.
  int rayCount = 16;         // Hemisphere rays per pixel (mobile 8-16, desktop up to 128+).
  float maxDistance = 12.0f; // World units a ray marches before giving up.
  float strength = 1.0f;     // Voxel-occlusion-to-darkening multiplier.
  bool bounce = false;       // Subtle warm bounce tint where voxel occlusion is high.
  float voxelSize = 1.0f;    // Requested grid resolution, world units per voxel.
  // AO buffer resolution relative to the pane (occlusion pass only; the
  // composite stays full-res). 1 = today's full-res pass; mobile runs 0.5.
  // Honoured even with `enabled` false: a cheap SSAO-only tier stays cheap.
  float resolutionScale = 1.0f;

  bool operator==(const VoxelAoSettings& o) const {
    return enabled == o.enabled && ssao == o.ssao && rayCount == o.rayCount &&
           maxDistance == o.maxDistance && strength == o.strength && bounce == o.bounce &&
           voxelSize == o.voxelSize && resolutionScale == o.resolutionScale;
  }
  bool operator!=(const VoxelAoSettings& o) const { return !(*this == o); }
};

// Quality presets (issue #447). Off is the pre-#447 SSAO-only look. The
// web page picks Mobile or Desktop from the user agent; Ultra is opt-in.
enum class AoQualityPreset { Off = 0, Mobile = 1, Desktop = 2, Ultra = 3 };

void ApplyAoQualityPreset(AoQualityPreset preset, VoxelAoSettings* settings);
// The app's "Dark mode" tuning of a preset (PR #448 review), applied on top
// of ApplyAoQualityPreset: Mobile -- the dark-mode startup tier -- trades
// rays for a full-res AO buffer, longer reach and a lighter voxel term.
// Other presets are left as they are.
void ApplyDarkModeVoxelAo(AoQualityPreset preset, VoxelAoSettings* settings);
// The Light visual preset's tuning of a preset (issue #515), likewise on
// top of ApplyAoQualityPreset: Mobile gets few rays over a fine grid at full
// resolution and a light voxel term. Other presets are left as they are.
void ApplyLightModeVoxelAo(AoQualityPreset preset, VoxelAoSettings* settings);
const char* AoQualityPresetName(AoQualityPreset preset);
// "off" / "mobile" / "desktop" / "ultra"; false (and *out untouched) otherwise.
bool ParseAoQualityPreset(const char* name, AoQualityPreset* out);

// Owns the 3D occupancy texture for one world: wraps the GL-free
// tactics::VoxelOccupancy bake and uploads only its dirty chunks.
class VoxelAoGrid {
 public:
  // CPU bake/refresh + GPU upload of whatever changed. Requires a current GL
  // context. Returns true when the texture is ready to sample. `fade`
  // excludes this pane's camera-faded (see-through) primitives from the
  // bake; see VoxelOccupancy::FadeMask.
  bool Update(const tactics::Scene& scene, unsigned long long revision, float voxelSize,
              const tactics::VoxelOccupancy::FadeMask* fade = nullptr);
  void Destroy();

  bool Ready() const { return texture_ != 0 && grid_.Baked(); }
  GLuint Texture() const { return texture_; }
  glm::vec3 Origin() const { return grid_.Origin(); }
  float VoxelSize() const { return grid_.VoxelSize(); }
  // 1 / (dims * voxelSize): world offset from Origin() to normalized texture
  // coordinates in one multiply.
  glm::vec3 InvExtent() const;
  size_t TextureBytes() const { return grid_.VoxelBytes(); }

 private:
  tactics::VoxelOccupancy grid_;
  GLuint texture_ = 0;
  glm::ivec3 allocatedDims_{0};
  glm::ivec3 failedDims_{0};  // Last dims glTexImage3D rejected (no per-frame retry).
  GLint maxDim_ = 0;          // GL_MAX_3D_TEXTURE_SIZE, queried once.
};

}  // namespace gfx
