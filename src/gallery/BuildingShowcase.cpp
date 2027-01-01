#include "gallery/BuildingShowcase.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <mutex>
#include <optional>
#include <tuple>

#include "game/MapGenerator.h"
#include "game/WorldChange.h"

namespace gallery {
namespace {

using tactics::BuildingKind;

// Seeds searched per kind before giving up (every kind shows up long before).
constexpr uint32_t kFirstSeed = kFirstShowcaseSeed;
constexpr int kSeedTries = 40;
// How far past the footprint a stoop or rear platform (walk surfaces with
// no building index) may reach.
constexpr float kStoopReach = 3.0f;

tactics::MapGeneratorConfig ShowcaseConfig() {
  tactics::MapGeneratorConfig c;
  c.blocksX = 4;
  c.blocksZ = 4;
  c.elevatedHighway = tactics::OverpassMode::Off;
  c.maxZiplinesPerBlock = 0;
  c.features.terrain.mode = tactics::FeatureMode::Off;
  c.features.furniture.mode = tactics::FeatureMode::Off;
  c.features.trees.mode = tactics::FeatureMode::Off;
  c.features.facades.mode = tactics::FeatureMode::On;
  return c;
}

float FootprintArea(const std::vector<glm::vec2>& f) {
  float area = 0.0f;
  for (size_t i = 0; i < f.size(); ++i) {
    const glm::vec2& a = f[i];
    const glm::vec2& b = f[(i + 1) % f.size()];
    area += a.x * b.y - b.x * a.y;
  }
  return 0.5f * std::abs(area);
}

glm::vec2 Centroid(const std::vector<glm::vec2>& f) {
  glm::vec2 c(0.0f);
  for (const glm::vec2& v : f) c += v / static_cast<float>(f.size());
  return c;
}

// Best building of `kind` in `scene`, or -1.
int PickBuilding(const tactics::Scene& scene, BuildingKind kind) {
  int best = -1;
  auto score = [&](const tactics::Building& b) {
    return std::make_tuple(b.enterable ? 1 : 0, b.floorCount, FootprintArea(b.footprint));
  };
  for (size_t i = 0; i < scene.buildings.size(); ++i) {
    const tactics::Building& b = scene.buildings[i];
    if (b.kind != kind || b.simplified || b.dead || b.footprint.size() < 3) continue;
    // Whole building inside the circle: the cut-off part would be a plain prism.
    if (scene.mapRadius > 0.0f) {
      bool inside = true;
      for (const glm::vec2& v : b.footprint) inside &= glm::length(v) < scene.mapRadius - 2.0f;
      if (!inside) continue;
    }
    if (best < 0 || score(b) > score(scene.buildings[best])) best = static_cast<int>(i);
  }
  return best;
}

bool BelongsTo(const tactics::Building& b, int index, int obstacle,
               const tactics::Obstacle& o) {
  return o.building == index || obstacle == b.obstacle || obstacle == b.upperObstacle;
}

// What makes two variants look alike: same palette, storeys, hollow or
// solid, corner count and footprint area to within about 8 m^2.
using VariantSignature = std::tuple<int, int, bool, size_t, int>;

VariantSignature Signature(const tactics::Building& b) {
  return {b.style, b.floorCount, b.enterable, b.footprint.size(),
          static_cast<int>(std::lround(FootprintArea(b.footprint) / 8.0f))};
}

// One showcase city's pick per kind (nullopt: none of that kind).
using SeedPicks = std::array<std::optional<VariantSignature>, tactics::kBuildingKindCount>;

struct VariantCache {
  std::mutex mutex;
  std::vector<SeedPicks> seeds;  // seeds[i]: kFirstSeed + i, scanned in order.
  std::array<std::optional<std::vector<uint32_t>>, tactics::kBuildingKindCount> variants;
};

VariantCache& Cache() {
  static VariantCache cache;
  return cache;
}

const SeedPicks& ScanSeed(VariantCache& cache, int i) {
  while (static_cast<int>(cache.seeds.size()) <= i) {
    const uint32_t seed = kFirstSeed + static_cast<uint32_t>(cache.seeds.size());
    const tactics::Scene scene = tactics::GenerateUrbanMap(seed, ShowcaseConfig());
    SeedPicks picks;
    for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
      const int index = PickBuilding(scene, static_cast<BuildingKind>(k));
      if (index >= 0) picks[k] = Signature(scene.buildings[index]);
    }
    cache.seeds.push_back(picks);
  }
  return cache.seeds[i];
}

}  // namespace

const char* BuildingShowcaseLabel(BuildingKind kind) {
  switch (kind) {
    case BuildingKind::Residential: return "Residential (apartments)";
    case BuildingKind::MixedUse: return "Mixed-use (shops + flats)";
    case BuildingKind::Office: return "Office";
    case BuildingKind::Commercial: return "Commercial hall";
    case BuildingKind::Civic: return "Civic tower";
    case BuildingKind::Garage: return "Parking garage";
  }
  return "Building";
}

const char* BuildingShowcaseSlug(BuildingKind kind) {
  switch (kind) {
    case BuildingKind::Residential: return "residential";
    case BuildingKind::MixedUse: return "mixed_use";
    case BuildingKind::Office: return "office";
    case BuildingKind::Commercial: return "commercial";
    case BuildingKind::Civic: return "civic";
    case BuildingKind::Garage: return "garage";
  }
  return "building";
}

const std::vector<uint32_t>& BuildingVariantSeeds(BuildingKind kind) {
  VariantCache& cache = Cache();
  std::lock_guard<std::mutex> lock(cache.mutex);
  std::optional<std::vector<uint32_t>>& slot = cache.variants[static_cast<int>(kind)];
  if (slot) return *slot;
  std::vector<uint32_t> seeds;
  std::vector<VariantSignature> kept;
  for (int i = 0; i < kVariantSeedRange && static_cast<int>(seeds.size()) < kMaxBuildingVariants;
       ++i) {
    const std::optional<VariantSignature>& pick = ScanSeed(cache, i)[static_cast<int>(kind)];
    if (!pick || std::find(kept.begin(), kept.end(), *pick) != kept.end()) continue;
    kept.push_back(*pick);
    seeds.push_back(kFirstSeed + static_cast<uint32_t>(i));
  }
  slot = std::move(seeds);
  return *slot;
}

BuildingShowcase MakeBuildingShowcase(BuildingKind kind) {
  for (int attempt = 0; attempt < kSeedTries; ++attempt) {
    BuildingShowcase out = MakeBuildingShowcase(kind, kFirstSeed + static_cast<uint32_t>(attempt));
    if (out.building >= 0) return out;
  }
  return {};
}

BuildingShowcase MakeBuildingShowcase(BuildingKind kind, uint32_t seed) {
  BuildingShowcase out;
  {
    tactics::Scene scene = tactics::GenerateUrbanMap(seed, ShowcaseConfig());
    const int index = PickBuilding(scene, kind);
    if (index < 0) return out;
    out.scene = std::move(scene);
    out.building = index;
    out.seed = seed;
  }

  tactics::Scene& scene = out.scene;
  const int index = out.building;
  scene.units.clear();
  // Kill every prism that is not this building's. KillObstacle takes the
  // other buildings' openings, massing and floor/stair surfaces with them.
  {
    const tactics::Building keep = scene.buildings[index];
    for (size_t i = 0; i < scene.obstacles.size(); ++i) {
      if (!BelongsTo(keep, index, static_cast<int>(i), scene.obstacles[i])) {
        tactics::KillObstacle(&scene, static_cast<int>(i));
      }
    }
  }
  const tactics::Building& b = scene.buildings[index];

  glm::vec2 lo(1e9f), hi(-1e9f);
  for (const glm::vec2& v : b.footprint) {
    lo = glm::min(lo, v);
    hi = glm::max(hi, v);
  }
  // Walk surfaces: the building's own, plus the unowned stoops and rear
  // platforms against its walls; nothing else (decks, other blocks).
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const tactics::WalkSurface& s = scene.walkSurfaces[i];
    if (s.dead || s.building == index) continue;
    bool near = s.building < 0 && !s.overpass && !s.terrain && !s.vertices.empty();
    for (const glm::vec3& v : s.vertices) {
      near &= v.x > lo.x - kStoopReach && v.x < hi.x + kStoopReach &&
              v.z > lo.y - kStoopReach && v.z < hi.y + kStoopReach;
    }
    if (!near) tactics::KillWalkSurface(&scene, static_cast<int>(i));
  }
  for (tactics::MassingDetail& d : scene.massing) {
    if (d.building == index || d.dead) continue;
    d.dead = true;
    d.footprint.clear();
    d.top.clear();
  }
  for (tactics::Zipline& z : scene.ziplines) z.dead = true;
  scene.litter.clear();
  scene.props.clear();
  scene.trees.clear();
  scene.distantCity.clear();
  scene.roads.clear();
  scene.sidewalks.clear();
  scene.sidewalkSurfaces.clear();
  const float y = b.baseY;
  // No boundary ring or haze: the building stands alone.
  scene.mapRadius = 0.0f;

  float top = y;
  for (const tactics::Obstacle& o : scene.obstacles) {
    if (!o.dead && o.building == index) top = std::max(top, o.bounds.max.y);
  }
  for (const tactics::MassingDetail& d : scene.massing) {
    if (!d.dead && d.building == index) top = std::max(top, d.y1);
  }
  const glm::vec2 c = Centroid(b.footprint);
  for (const glm::vec2& v : b.footprint) out.radius = std::max(out.radius, glm::distance(v, c));
  out.height = top - y;
  out.focus = glm::vec3(c.x, y + 0.45f * out.height, c.y);
  // Face the street frontage (the courtyard side for a building without one).
  const int n = static_cast<int>(b.footprint.size());
  const int front = b.frontageEdge >= 0 && b.frontageEdge < n ? b.frontageEdge : 0;
  const glm::vec2 mid = 0.5f * (b.footprint[front] + b.footprint[(front + 1) % n]);
  const glm::vec2 out2 = mid - c;
  out.frontYaw = std::atan2(out2.y, out2.x);
  out.viewDistance = std::max(out.radius * 2.6f, out.height * 1.7f) + 4.0f;
  // The ground and shadow frustum only need to cover the building.
  scene.mapHalfExtent = std::max(std::abs(c.x), std::abs(c.y)) + out.radius + 20.0f;
  return out;
}

}  // namespace gallery
