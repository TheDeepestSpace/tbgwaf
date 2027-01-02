#pragma once

#include "game/Types.h"

namespace tactics {

// Hydrostatic equilibrium of a single connected basin of equal-area
// columns. Volume is in cubic metres, samples are cell centres.
float SettleWater(const HeightField& bed, double volume);

}  // namespace tactics
