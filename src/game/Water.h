#pragma once

#include "game/MapGenerator.h"

namespace tactics {

// Hydrostatic equilibrium of a single connected basin of equal-area
// columns. Volume is in cubic metres, samples are cell centres.
float SettleWater(const HeightField& bed, double volume);

Scene GenerateWaterfront(uint32_t seed, const MapGeneratorConfig& config);

}  // namespace tactics
