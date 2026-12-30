#include "gfx/VisualPreset.h"

#include <algorithm>
#include <cstring>

namespace gfx {

const char* VisualPresetName(VisualPreset preset) {
  return preset == VisualPreset::Light ? "light" : "dark";
}

bool ParseVisualPreset(const char* name, VisualPreset* out) {
  if (!name) return false;
  for (const VisualPreset preset : {VisualPreset::Dark, VisualPreset::Light}) {
    if (std::strcmp(name, VisualPresetName(preset)) == 0) {
      *out = preset;
      return true;
    }
  }
  return false;
}

VisualPresetLook VisualPresetLookFor(VisualPreset preset, AoQualityPreset tier) {
  VisualPresetLook look;
  RenderDebugOptions base;
  const bool dark = preset == VisualPreset::Dark;
  ApplyThermalProfile(dark, &base);
  look.contactAo = base.thermalAo;
  look.shadowVisibility = base.thermalShadowVisibility;
  look.shadowDarkness = base.thermalShadowDarkness;
  ApplyAoQualityPreset(tier, &look.voxelAo);
  if (dark) {
    // The shipped look: the dark-mode voxel tuning plus the soft-lighting
    // preset, which also overrides the contact AO and shadow baselines on
    // the voxel tiers.
    ApplyDarkModeVoxelAo(tier, &look.voxelAo);
    ApplyLightingPreset(tier, &look.lighting, &look.contactAo, &look.shadowVisibility,
                        &look.shadowDarkness);
  } else {
    // Light (issue #515): flat tones (no hemisphere light, no bevel) at
    // every tier, light sun shadows; contact AO comes from the profile.
    ApplyLightModeVoxelAo(tier, &look.voxelAo);
    look.lighting = LightingSettings{};
    look.shadowVisibility = 0.30f;
    look.shadowDarkness = 0.37f;
  }
  return look;
}

void ApplyVisualPresetLook(const VisualPresetLook& look, RenderDebugOptions* options) {
  options->lighting = look.lighting;
  options->voxelAo = look.voxelAo;
  options->thermalAo = look.contactAo;
  options->thermalShadowVisibility = look.shadowVisibility;
  options->thermalShadowDarkness = look.shadowDarkness;
}

VisualPresetLook CaptureVisualPresetLook(const RenderDebugOptions& options) {
  VisualPresetLook look;
  look.lighting = options.lighting;
  look.voxelAo = options.voxelAo;
  look.contactAo = options.thermalAo;
  look.shadowVisibility = options.thermalShadowVisibility;
  look.shadowDarkness = options.thermalShadowDarkness;
  return look;
}

void ApplyVisualPreset(VisualPreset preset, AoQualityPreset tier, RenderDebugOptions* options) {
  options->disableShadows = false;
  options->thermal = true;
  options->npr = true;
  options->nprSettings = DefaultAppNprSettings();
  ApplyThermalProfile(preset == VisualPreset::Dark, options);
  ApplyVisualPresetLook(VisualPresetLookFor(preset, tier), options);
}

int VisualLookMemory::Clamp(int tier) { return std::clamp(tier, 0, 3); }

void VisualLookMemory::Reset(VisualPreset preset) {
  preset_ = preset;
  for (int i = 0; i < 4; ++i) ResetSlot(i);
}

void VisualLookMemory::ResetSlot(int tier) {
  slots_[Clamp(tier)] = VisualPresetLookFor(preset_, static_cast<AoQualityPreset>(Clamp(tier)));
}

void VisualLookMemory::Save(int tier, const RenderDebugOptions& options) {
  slots_[Clamp(tier)] = CaptureVisualPresetLook(options);
}

void VisualLookMemory::Restore(int tier, RenderDebugOptions* options) const {
  ApplyVisualPresetLook(slots_[Clamp(tier)], options);
}

const VisualPresetLook& VisualLookMemory::Slot(int tier) const { return slots_[Clamp(tier)]; }

}  // namespace gfx
