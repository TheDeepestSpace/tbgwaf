// Visual presets (issue #515): every value each preset sets, and lossless
// Dark -> Light -> Dark round trips (including the per-AO-tier look memory).
#include <cmath>
#include <string_view>

#include "gfx/VisualPreset.h"
#include "test_util.h"

namespace {

using gfx::AoQualityPreset;
using gfx::RenderDebugOptions;
using gfx::VisualPreset;

bool Near(float a, float b) { return std::fabs(a - b) < 1e-6f; }

bool SameAo(const gfx::AmbientOcclusionSettings& a, const gfx::AmbientOcclusionSettings& b) {
  return a.radius == b.radius && a.strength == b.strength && a.quality == b.quality &&
         a.softness == b.softness;
}

// Every RenderDebugOptions field a preset could touch, plus the gameplay
// toggles it must leave alone.
bool SameOptions(const RenderDebugOptions& a, const RenderDebugOptions& b) {
  const auto& na = a.nprSettings;
  const auto& nb = b.nprSettings;
  return a.disableTrees == b.disableTrees && a.disableFov == b.disableFov &&
         a.coverView == b.coverView && a.disableShadows == b.disableShadows &&
         a.thermal == b.thermal && a.thermalBlackHot == b.thermalBlackHot &&
         a.thermalWhiteHotGray == b.thermalWhiteHotGray &&
         a.thermalWhiteHotContrast == b.thermalWhiteHotContrast &&
         a.thermalFovAlpha == b.thermalFovAlpha && SameAo(a.thermalAo, b.thermalAo) &&
         a.thermalShadowVisibility == b.thermalShadowVisibility &&
         a.thermalShadowDarkness == b.thermalShadowDarkness && a.voxelAo == b.voxelAo &&
         a.lighting == b.lighting && a.disableOcclusionFade == b.disableOcclusionFade &&
         a.monochrome == b.monochrome && a.npr == b.npr && a.distantCity == b.distantCity &&
         na.outlineThickness == nb.outlineThickness && na.outlineStrength == nb.outlineStrength &&
         na.detailSize == nb.detailSize && na.celBands == nb.celBands &&
         na.celSoftness == nb.celSoftness && SameAo(na.ao, nb.ao);
}

// The app's startup sequence before issue #515 (main.cpp), Mobile tier:
// the look "Dark" must reproduce exactly.
RenderDebugOptions LegacyDarkStartup() {
  RenderDebugOptions o;
  o.thermal = true;
  o.npr = true;
  o.distantCity = true;
  o.nprSettings = gfx::DefaultAppNprSettings();
  gfx::ApplyThermalProfile(true, &o);
  gfx::ApplyAoQualityPreset(AoQualityPreset::Mobile, &o.voxelAo);
  gfx::ApplyDarkModeVoxelAo(AoQualityPreset::Mobile, &o.voxelAo);
  gfx::ApplyLightingPreset(AoQualityPreset::Mobile, &o.lighting, &o.thermalAo,
                           &o.thermalShadowVisibility, &o.thermalShadowDarkness);
  return o;
}

RenderDebugOptions Startup(VisualPreset preset) {
  RenderDebugOptions o;
  o.distantCity = true;
  gfx::ApplyVisualPreset(preset, gfx::kVisualPresetAoTier, &o);
  return o;
}

void CheckLightValues() {
  // The issue's table, setting by setting.
  const RenderDebugOptions o = Startup(VisualPreset::Light);
  CHECK(gfx::kVisualPresetAoTier == AoQualityPreset::Mobile);  // AO preset: Mobile.
  CHECK(!o.disableShadows);
  CHECK(!o.lighting.bevel);
  CHECK(o.thermal);  // AO (thermal view).
  CHECK(o.thermalBlackHot);
  CHECK(Near(o.thermalFovAlpha, 0.25f));
  CHECK(Near(o.thermalShadowVisibility, 0.30f));
  CHECK(Near(o.thermalShadowDarkness, 0.37f));
  CHECK(Near(o.thermalAo.radius, 3.0f));
  CHECK(Near(o.thermalAo.strength, 0.9f));
  CHECK(o.thermalAo.quality == 4);
  CHECK(o.thermalAo.softness == 1);
  CHECK(!o.lighting.hemisphere);
  CHECK(o.voxelAo.enabled);
  CHECK(o.voxelAo.ssao);
  CHECK(o.voxelAo.rayCount == 5);
  CHECK(Near(o.voxelAo.maxDistance, 10.0f));
  CHECK(Near(o.voxelAo.voxelSize, 1.02f));
  CHECK(Near(o.voxelAo.strength, 0.31f));
  CHECK(!o.voxelAo.bounce);
  CHECK(Near(o.voxelAo.resolutionScale, 1.0f));
  CHECK(o.npr);
  CHECK(Near(o.nprSettings.outlineThickness, 0.8f));
  CHECK(Near(o.nprSettings.outlineStrength, 0.46f));
  CHECK(Near(o.nprSettings.detailSize, 0.02f));
  // White-hot tone sliders (hidden in black-hot) stay neutral.
  CHECK(o.thermalWhiteHotGray == 0.0f);
  CHECK(o.thermalWhiteHotContrast == 1.0f);
  // Flat tones at every tier, not only Mobile.
  for (int tier = 0; tier < 4; ++tier) {
    const auto look = gfx::VisualPresetLookFor(VisualPreset::Light, AoQualityPreset(tier));
    CHECK(!look.lighting.hemisphere);
    CHECK(!look.lighting.bevel);
    CHECK(Near(look.shadowVisibility, 0.30f));
    CHECK(Near(look.contactAo.strength, 0.9f));
  }
}

void CheckDarkIsToday() {
  const RenderDebugOptions o = Startup(VisualPreset::Dark);
  CHECK(SameOptions(o, LegacyDarkStartup()));
  // Spot-check the literal shipped values too, so a change to a shared
  // helper can't silently move both sides.
  CHECK(!o.thermalBlackHot);
  CHECK(Near(o.thermalWhiteHotGray, -0.15f));
  CHECK(Near(o.thermalWhiteHotContrast, 0.51f));
  CHECK(o.lighting.hemisphere);
  CHECK(o.lighting.bevel);
  CHECK(o.voxelAo.rayCount == 4);
  CHECK(Near(o.voxelAo.voxelSize, 1.97f));
  CHECK(Near(o.nprSettings.outlineStrength, 0.62f));
  CHECK(Near(o.thermalShadowVisibility, 1.0f));
}

void CheckRoundTrip() {
  // Gameplay/debug toggles survive a preset switch untouched.
  for (int tier = 0; tier < 4; ++tier) {
    const AoQualityPreset t = AoQualityPreset(tier);
    RenderDebugOptions dark;
    dark.distantCity = true;
    dark.coverView = true;
    gfx::ApplyVisualPreset(VisualPreset::Dark, t, &dark);
    const RenderDebugOptions original = dark;
    RenderDebugOptions o = dark;
    // Hand-tune everything a preset owns, then go Light and back.
    o.disableShadows = true;
    o.thermal = false;
    o.npr = false;
    o.thermalFovAlpha = 0.9f;
    o.nprSettings.celBands = 7;
    o.thermalAo.radius = 5.5f;
    o.voxelAo.rayCount = 99;
    o.lighting.exposure = 1.7f;
    gfx::ApplyVisualPreset(VisualPreset::Light, t, &o);
    RenderDebugOptions light;
    light.distantCity = true;
    light.coverView = true;
    gfx::ApplyVisualPreset(VisualPreset::Light, t, &light);
    CHECK(SameOptions(o, light));
    gfx::ApplyVisualPreset(VisualPreset::Dark, t, &o);
    CHECK(SameOptions(o, original));
  }
}

void CheckLookMemory() {
  // The app's flow: tune the Mobile slot in Dark, visit Desktop (saving
  // Mobile's tuning), switch to Light, come back to Mobile: Light's own
  // defaults, never Dark's tuning. Then back to Dark: today's look again.
  gfx::VisualLookMemory memory(VisualPreset::Dark);
  RenderDebugOptions o = Startup(VisualPreset::Dark);
  memory.Save(1, o);
  o.thermalAo.strength = 7.0f;
  o.voxelAo.rayCount = 77;
  memory.Save(1, o);
  memory.Restore(2, &o);
  o.lighting.contrast = 1.9f;
  memory.Save(2, o);
  CHECK(memory.Slot(1).voxelAo.rayCount == 77);

  memory.Reset(VisualPreset::Light);
  CHECK(memory.Preset() == VisualPreset::Light);
  gfx::ApplyVisualPreset(VisualPreset::Light, AoQualityPreset::Mobile, &o);
  for (int tier = 0; tier < 4; ++tier) {
    CHECK(memory.Slot(tier) ==
          gfx::VisualPresetLookFor(VisualPreset::Light, AoQualityPreset(tier)));
  }
  memory.Restore(2, &o);
  memory.Restore(1, &o);
  CHECK(SameOptions(o, Startup(VisualPreset::Light)));

  memory.Reset(VisualPreset::Dark);
  gfx::ApplyVisualPreset(VisualPreset::Dark, AoQualityPreset::Mobile, &o);
  CHECK(SameOptions(o, Startup(VisualPreset::Dark)));
  CHECK(SameOptions(o, LegacyDarkStartup()));
  memory.Restore(1, &o);
  CHECK(SameOptions(o, LegacyDarkStartup()));
  CHECK(memory.Slot(2) == gfx::VisualPresetLookFor(VisualPreset::Dark, AoQualityPreset::Desktop));

  // "Reset to preset" rebuilds one slot from the active preset.
  o.thermalAo.strength = 3.3f;
  memory.Save(1, o);
  memory.ResetSlot(1);
  CHECK(memory.Slot(1) == gfx::VisualPresetLookFor(VisualPreset::Dark, AoQualityPreset::Mobile));
}

void CheckNames() {
  VisualPreset p = VisualPreset::Dark;
  CHECK(gfx::ParseVisualPreset("light", &p) && p == VisualPreset::Light);
  CHECK(gfx::ParseVisualPreset("dark", &p) && p == VisualPreset::Dark);
  CHECK(!gfx::ParseVisualPreset("Light", &p) && p == VisualPreset::Dark);
  CHECK(!gfx::ParseVisualPreset(nullptr, &p));
  CHECK(std::string_view(gfx::VisualPresetName(VisualPreset::Light)) == "light");
}

}  // namespace

int main() {
  CheckLightValues();
  CheckDarkIsToday();
  CheckRoundTrip();
  CheckLookMemory();
  CheckNames();
  if (g_failures) std::fprintf(stderr, "%d check(s) failed\n", g_failures);
  return g_failures ? 1 : 0;
}
