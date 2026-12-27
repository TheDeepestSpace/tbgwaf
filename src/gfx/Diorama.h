#pragma once

#include <algorithm>
#include <cmath>

namespace gfx {

struct DioramaSettings {
  bool screenBand = false;
  float focusOffset = 0.0f;      // Map units along the view direction.
  float bandWidth = 4.0f;        // Full width in map units.
  float screenBandWidth = 0.24f;  // Fraction of pane height in screen mode.
  float maxBlurPx = 6.0f;
  float vignetteStrength = 0.38f;
  float vignetteRadius = 0.45f;  // Start of falloff, centre to corner = 1.
  float vignetteSoftness = 0.55f;
};

// Linear view depth in map units, or normalized pane Y for the screen band.
// The two shader passes use the same ramp, in full-resolution pixels.
struct DioramaBlur {
  float focus, halfWidth, pixelsPerUnit, cap;

  float Radius(float depth) const {
    return std::clamp((std::abs(depth - focus) - halfWidth) * pixelsPerUnit, 0.0f, cap);
  }
};

inline DioramaBlur MakeDioramaBlur(float orbitDistance, const DioramaSettings& settings) {
  // Ease the cap down below the camera's initial 18-unit orbit. Farther out,
  // spread the ramp over a fraction of the view as more of the map fits.
  const float cap = std::max(settings.maxBlurPx, 0.0f) *
                    std::clamp(orbitDistance / 18.0f, 0.0f, 1.0f);
  if (settings.screenBand) {
    return {0.5f, settings.screenBandWidth * 0.5f, cap / 0.30f, cap};
  }
  return {orbitDistance + settings.focusOffset, settings.bandWidth * 0.5f,
          cap / std::max(orbitDistance * 0.18f, 4.0f), cap};
}

}  // namespace gfx
