#include "game/Water.h"

#include <algorithm>
#include <cmath>
#include <random>

#include "game/Weapon.h"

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

namespace {

// Bounded, piecewise-linear bend. Leave a dry strip at the quay even
// where the channel swings furthest out. The central crossing is straight.
void Carve(HeightField& bed, float half, bool river, uint32_t seed) {
  bed.minX = bed.minZ = -half;
  bed.nx = bed.nz = 1 + static_cast<int>(std::ceil(4 * half));
  bed.step = 2 * half / (bed.nx - 1);
  bed.heights.reserve(static_cast<size_t>(bed.nx) * bed.nz);
  std::mt19937 rng(seed ^ 0x57544552u);
  std::vector<float> bend(bed.nz / 32 + 2);
  for (float& x : bend) x = (static_cast<int>(rng() % 33) - 16) / 16.0f;
  // Fill from the straight design section. Bends redistribute this
  // same volume over the actual bed.
  double volume = 0.0;
  auto section = [](float distance) {
    const float in = std::max(0.0f, 8.0f - distance);
    return -std::min(3.1f, 0.35f * in + 0.55f * std::max(0.0f, in - 4.0f));
  };
  for (int j = 0; j < bed.nz; ++j) {
    const float z = bed.minZ + j * bed.step;
    const float offset = glm::mix(bend[j / 32], bend[j / 32 + 1], (j % 32) / 32.0f) *
                         std::clamp((std::abs(z) - 12) / 8, 0.0f, 1.0f);
    for (int i = 0; i < bed.nx; ++i) {
      const float x = bed.minX + i * bed.step;
      const float d = river ? std::abs(x) : half - 20 - x;
      volume += std::max(0.0f, -0.4f - section(d));
      bed.heights.push_back(section(river ? std::abs(x - offset) : d - 2 * offset));
    }
  }
  bed.waterLevel = SettleWater(bed, volume * bed.step * bed.step);
}

std::vector<glm::vec3> Quad(float x0, float x1, float z0, float z1, float y) {
  return {{x0, y, z0}, {x1, y, z0}, {x1, y, z1}, {x0, y, z1}};
}

}  // namespace

Scene GenerateWaterfront(uint32_t seed, const MapGeneratorConfig& config) {
  Scene scene;
  const float half = scene.mapHalfExtent = UrbanMapHalfExtent(config);
  const bool river = config.waterfront == Waterfront::River;
  Carve(scene.ground, half, river, seed);

  // Lay out dry city blocks on either side of the reserved
  // bank corridor. Shore cross streets terminate at the promenade.
  constexpr float span = 9.5f, road = 2.5f;
  const int rows = std::max(1, static_cast<int>(half / 26));
  const float pitch = half / rows;
  std::mt19937 rng(seed ^ 0x51554159u);
  auto district = [&](float left, float right) {
    const int cols = std::max(1, static_cast<int>((right - left) / 22));
    const float width = (right - left) / cols;
    for (int row = 1 - rows; row < rows; ++row) {
      const float z = row * pitch;
      scene.roads.push_back({Quad(left, right, z - road, z + road, 0.025f)});
    }
    for (int col = 0; col < cols; ++col) {
      const float x = left + col * width;
      if (col) scene.roads.push_back({Quad(x - road, x + road, -half, half, 0.025f)});
      for (int row = -rows; row < rows; ++row) {
        const float z = (row + 0.5f) * pitch;
        const float hx = width * 0.5f - 6 - (rng() % 16) * 0.1f;
        const float hz = pitch * 0.5f - 6 - (rng() % 24) * 0.1f;
        AppendGeneratedBuilding(&scene, {static_cast<uint32_t>(rng()), x + width * 0.5f, z, hx, hz});
        if (config.features.furniture.mode != FeatureMode::Off && col) {
          scene.props.push_back({StreetPropKind::StreetNameSign, {x + 3, 0, row * pitch + 3},
                                 0, 1.5707963f});
        }
      }
    }
  };
  const float east = river ? half : half - 31;
  district(-half, river ? -span : east);
  if (river) {
    district(span, east);
    for (int row = 1 - rows; row < rows; ++row) {
      const float z = row * pitch;
      WalkSurface deck;
      deck.overpass = true;
      deck.vertices = Quad(-span, span, z - road, z + road, 0);
      deck.groundConnections = {{-span, 0, z}, {span, 0, z}};
      scene.walkSurfaces.push_back(std::move(deck));
    }
  }
  for (int id = 0; id < 6; ++id) {
    Unit u;
    u.id = id;
    u.team = id < 3 ? Team::Blue : Team::Red;
    u.position = {id < 3 ? -half + 2 : east - 2, 0, (id % 3 - 1) * 3.0f};
    u.facingYaw = id < 3 ? 0 : 3.14159265f;
    u.weapon = DefaultWeaponForUnit(id);
    scene.units.push_back(u);
  }
  SuggestSpawnHints(&scene);
  scene.spawnHints.blue->x = -half + 3;
  scene.spawnHints.red->x = east - 3;
  if (river) scene.spawnHints.flag = glm::vec2(-span, 0);
  return scene;
}

}  // namespace tactics
