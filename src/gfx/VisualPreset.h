#pragma once

#include <array>

#include "gfx/AmbientOcclusion.h"
#include "gfx/SceneRenderer.h"
#include "gfx/VoxelAo.h"

namespace gfx {

// Player-facing visual presets (issue #515), chosen in the "Visual" panel
// (and the debug panel's "Dark mode" checkbox). Dark is the shipped default
// look; Light is the black-hot look tuned in the owner's debug-panel
// screenshot. Selecting one sets every setting it owns, so switching back
// and forth is lossless.
enum class VisualPreset { Dark = 0, Light = 1 };

// "dark" / "light".
const char* VisualPresetName(VisualPreset preset);
// Accepts "dark" / "light"; false (and *out untouched) otherwise.
bool ParseVisualPreset(const char* name, VisualPreset* out);

// The AO tier every preset starts on unless `ao=` / TBGWAF_AO_* pins one
// (PR #448 review: the tuned Mobile tier on every platform).
inline constexpr AoQualityPreset kVisualPresetAoTier = AoQualityPreset::Mobile;

// The part of a preset that depends on the AO quality tier and that the
// debug panel's per-preset look memory keeps per tier: soft lighting, voxel
// AO, contact AO and the AO view's shadow sliders.
struct VisualPresetLook {
  LightingSettings lighting;
  VoxelAoSettings voxelAo;
  AmbientOcclusionSettings contactAo;
  float shadowVisibility = 0.0f;
  float shadowDarkness = 0.5f;

  bool operator==(const VisualPresetLook& o) const {
    return lighting == o.lighting && voxelAo == o.voxelAo &&
           contactAo.radius == o.contactAo.radius && contactAo.strength == o.contactAo.strength &&
           contactAo.quality == o.contactAo.quality && contactAo.softness == o.contactAo.softness &&
           shadowVisibility == o.shadowVisibility && shadowDarkness == o.shadowDarkness;
  }
  bool operator!=(const VisualPresetLook& o) const { return !(*this == o); }
};

// `preset`'s defaults at AO tier `tier`.
VisualPresetLook VisualPresetLookFor(VisualPreset preset, AoQualityPreset tier);
void ApplyVisualPresetLook(const VisualPresetLook& look, RenderDebugOptions* options);
VisualPresetLook CaptureVisualPresetLook(const RenderDebugOptions& options);

// Every setting `preset` owns, at AO tier `tier`: AO view and NPR on, sun
// shadows enabled, polarity/tones/FOV tint/outlines (ApplyThermalProfile)
// and the tier's look. Gameplay/debug toggles (FOV cones, cover view,
// occlusion fade, distant city, ...) are left alone.
void ApplyVisualPreset(VisualPreset preset, AoQualityPreset tier, RenderDebugOptions* options);

// Per-AO-tier look memory (PR #448 follow-up): debug-panel tuning persists
// per tier within a session. It belongs to one visual preset: Reset() on a
// preset switch rebuilds every slot from the new preset's defaults, so one
// mode's tuning never carries into the other.
class VisualLookMemory {
 public:
  explicit VisualLookMemory(VisualPreset preset = VisualPreset::Dark) { Reset(preset); }
  void Reset(VisualPreset preset);
  // Rebuilds one tier's slot from the preset defaults ("Reset to preset").
  void ResetSlot(int tier);
  void Save(int tier, const RenderDebugOptions& options);
  void Restore(int tier, RenderDebugOptions* options) const;
  const VisualPresetLook& Slot(int tier) const;
  VisualPreset Preset() const { return preset_; }

 private:
  static int Clamp(int tier);
  VisualPreset preset_ = VisualPreset::Dark;
  std::array<VisualPresetLook, 4> slots_;
};

}  // namespace gfx
