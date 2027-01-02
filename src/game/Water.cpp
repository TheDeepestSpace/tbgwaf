#include "game/Water.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace tactics {

float SettleWater(const HeightField& bed, double volume) {
  // Raise all submerged columns together until the next bed height
  // joins them. Solves sum(max(0, level - bed)) * area == volume
  // directly, with no timestep, convergence tolerance or residual flow.
  if (bed.Empty() || volume <= 0 || bed.step <= 0)
    return -std::numeric_limits<float>::infinity();
  auto heights = bed.heights;
  std::sort(heights.begin(), heights.end());
  double remaining = volume / (bed.step * bed.step);
  double level = heights.front();
  size_t wet = 1;
  for (; wet < heights.size(); ++wet) {
    const double cost = (heights[wet] - level) * wet;
    if (cost > remaining) break;
    remaining -= cost;
    level = heights[wet];
  }
  return static_cast<float>(level + remaining / wet);
}

}  // namespace tactics
