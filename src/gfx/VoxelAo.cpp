#include "gfx/VoxelAo.h"

#include <cstdio>
#include <cstring>

#include "game/Scene.h"

namespace gfx {

void ApplyAoQualityPreset(AoQualityPreset preset, VoxelAoSettings* settings) {
  VoxelAoSettings s;  // Neutral defaults; each preset overrides from here.
  switch (preset) {
    case AoQualityPreset::Off:
      // The pre-#447 look: screen-space contact shading only.
      s.enabled = false;
      break;
    case AoQualityPreset::Mobile:
      // Cheap: few rays over a coarse grid, short reach, half-res AO buffer.
      s.enabled = true;
      s.rayCount = 12;
      s.voxelSize = 2.0f;
      s.maxDistance = 8.0f;
      s.strength = 0.9f;
      s.bounce = false;
      s.resolutionScale = 0.5f;
      break;
    case AoQualityPreset::Desktop:
      s.enabled = true;
      s.rayCount = 48;
      s.voxelSize = 1.0f;
      s.maxDistance = 16.0f;
      s.strength = 1.0f;
      s.bounce = true;
      break;
    case AoQualityPreset::Ultra:
      s.enabled = true;
      s.rayCount = 128;
      s.voxelSize = 0.5f;  // Clamped by the grid's voxel budget on big maps.
      s.maxDistance = 24.0f;
      s.strength = 1.0f;
      s.bounce = true;
      break;
  }
  *settings = s;
}

void ApplyDarkModeVoxelAo(AoQualityPreset preset, VoxelAoSettings* settings) {
  if (preset != AoQualityPreset::Mobile) return;
  settings->rayCount = 4;
  settings->maxDistance = 15.0f;
  settings->voxelSize = 1.97f;
  settings->strength = 0.55f;
  settings->resolutionScale = 1.0f;
}

void ApplyLightModeVoxelAo(AoQualityPreset preset, VoxelAoSettings* settings) {
  if (preset != AoQualityPreset::Mobile) return;
  settings->enabled = true;
  settings->ssao = true;
  settings->rayCount = 5;
  settings->maxDistance = 10.0f;
  settings->voxelSize = 1.02f;
  settings->strength = 0.31f;
  settings->bounce = false;
  settings->resolutionScale = 1.0f;
}

const char* AoQualityPresetName(AoQualityPreset preset) {
  switch (preset) {
    case AoQualityPreset::Off: return "off";
    case AoQualityPreset::Mobile: return "mobile";
    case AoQualityPreset::Desktop: return "desktop";
    case AoQualityPreset::Ultra: return "ultra";
  }
  return "off";
}

bool ParseAoQualityPreset(const char* name, AoQualityPreset* out) {
  if (!name) return false;
  for (const AoQualityPreset preset : {AoQualityPreset::Off, AoQualityPreset::Mobile,
                                       AoQualityPreset::Desktop, AoQualityPreset::Ultra}) {
    if (std::strcmp(name, AoQualityPresetName(preset)) == 0) {
      *out = preset;
      return true;
    }
  }
  return false;
}

glm::vec3 VoxelAoGrid::InvExtent() const {
  const glm::ivec3 dims = grid_.Dims();
  const float size = grid_.VoxelSize();
  if (dims.x <= 0 || dims.y <= 0 || dims.z <= 0 || size <= 0.0f) return glm::vec3(0.0f);
  return 1.0f / (glm::vec3(dims) * size);
}

void VoxelAoGrid::Destroy() {
  if (texture_) glDeleteTextures(1, &texture_);
  texture_ = 0;
  allocatedDims_ = glm::ivec3(0);
}

bool VoxelAoGrid::Update(const tactics::Scene& scene, unsigned long long revision,
                         float voxelSize, const tactics::VoxelOccupancy::FadeMask* fade) {
  // GLES 3.0 guarantees only 256 texels per 3D-texture axis; the bake grows
  // its voxel size to fit the device limit.
  if (maxDim_ == 0) {
    glGetIntegerv(GL_MAX_3D_TEXTURE_SIZE, &maxDim_);
    if (maxDim_ <= 0) maxDim_ = 256;
  }
  grid_.Update(scene, revision, voxelSize, maxDim_, fade);
  if (!grid_.Baked()) return false;
  const glm::ivec3 dims = grid_.Dims();
  if (dims == failedDims_) return false;  // Allocation already failed; don't retry per frame.
  glActiveTexture(GL_TEXTURE0);
  // The CPU buffer is tightly packed; the default 4-byte row alignment would
  // mis-stride any grid whose width is not a multiple of 4.
  glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
  if (dims != allocatedDims_) {
    if (!texture_) glGenTextures(1, &texture_);
    glBindTexture(GL_TEXTURE_3D, texture_);
    // Trilinear occupancy reads soften voxel edges into gradients, which the
    // march turns into soft occlusion without extra taps.
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_3D, GL_TEXTURE_WRAP_R, GL_CLAMP_TO_EDGE);
    while (glGetError() != GL_NO_ERROR) {
    }
    glTexImage3D(GL_TEXTURE_3D, 0, GL_R8, dims.x, dims.y, dims.z, 0, GL_RED, GL_UNSIGNED_BYTE,
                 grid_.Voxels().data());
    if (glGetError() != GL_NO_ERROR) {
      // Out of memory or an unsupported size: fall back to SSAO-only
      // silently rather than sampling a broken texture every frame.
      std::fprintf(stderr, "Voxel AO 3D texture %dx%dx%d failed to allocate; voxel term off\n",
                   dims.x, dims.y, dims.z);
      failedDims_ = dims;
      Destroy();
      glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
      return false;
    }
    allocatedDims_ = dims;
    grid_.ClearDirty();
    std::fprintf(stderr,
                 "Voxel AO grid %dx%dx%d (%.1f MiB, %.2f units/voxel)\n", dims.x, dims.y,
                 dims.z, static_cast<double>(grid_.VoxelBytes()) / (1024.0 * 1024.0),
                 static_cast<double>(grid_.VoxelSize()));
  } else if (!grid_.DirtyChunks().empty()) {
    glBindTexture(GL_TEXTURE_3D, texture_);
    // Chunk sub-uploads address the CPU buffer with the full-grid pitch.
    glPixelStorei(GL_UNPACK_ROW_LENGTH, dims.x);
    glPixelStorei(GL_UNPACK_IMAGE_HEIGHT, dims.y);
    for (const int chunk : grid_.DirtyChunks()) {
      glm::ivec3 lo, hi;
      grid_.ChunkRange(chunk, &lo, &hi);
      const uint8_t* base = grid_.Voxels().data() +
                            (static_cast<size_t>(lo.z) * dims.y + lo.y) * dims.x + lo.x;
      glTexSubImage3D(GL_TEXTURE_3D, 0, lo.x, lo.y, lo.z, hi.x - lo.x, hi.y - lo.y, hi.z - lo.z,
                      GL_RED, GL_UNSIGNED_BYTE, base);
    }
    glPixelStorei(GL_UNPACK_ROW_LENGTH, 0);
    glPixelStorei(GL_UNPACK_IMAGE_HEIGHT, 0);
    grid_.ClearDirty();
  }
  glPixelStorei(GL_UNPACK_ALIGNMENT, 4);
  glBindTexture(GL_TEXTURE_3D, 0);
  return Ready();
}

}  // namespace gfx
