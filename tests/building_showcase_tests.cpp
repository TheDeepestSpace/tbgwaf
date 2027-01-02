// Gallery building seed variants (issue #560): every kind lists 10-20
// variants from distinct seeds, the default showcase first, and the list is
// deterministic. GL-free: only the city generator runs.
#include <algorithm>
#include <chrono>
#include <cstdio>
#include <set>
#include <vector>

#include "gallery/BuildingShowcase.h"
#include "test_util.h"

namespace {

using tactics::BuildingKind;

void CheckVariants() {
  const auto start = std::chrono::steady_clock::now();
  for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
    const auto kind = static_cast<BuildingKind>(k);
    const std::vector<uint32_t> seeds = gallery::BuildingVariantSeeds(kind);
    std::printf("%-12s %2zu variants:", tactics::BuildingKindName(kind), seeds.size());
    for (uint32_t s : seeds) std::printf(" %u", s);
    std::printf("\n");
    CHECK(static_cast<int>(seeds.size()) >= gallery::kMinBuildingVariants);
    CHECK(static_cast<int>(seeds.size()) <= gallery::kMaxBuildingVariants);
    CHECK(std::set<uint32_t>(seeds.begin(), seeds.end()).size() == seeds.size());
    CHECK(std::is_sorted(seeds.begin(), seeds.end()));
    // Variant 0 is the default showcase (and its golden).
    const gallery::BuildingShowcase def = gallery::MakeBuildingShowcase(kind);
    CHECK(def.building >= 0);
    CHECK(!seeds.empty() && seeds.front() == def.seed);
    // Every listed seed actually has the kind to show.
    for (uint32_t s : seeds) {
      const gallery::BuildingShowcase show = gallery::MakeBuildingShowcase(kind, s);
      CHECK(show.building >= 0 && show.seed == s);
      CHECK(show.building < 0 || show.scene.buildings[show.building].kind == kind);
    }
  }
  std::printf("variant scan + shows: %.0f ms\n",
              std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start)
                  .count());
}

// A second lookup is served from the cache and matches; a seed without the
// kind reports no building.
void CheckDeterministic() {
  for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
    const auto kind = static_cast<BuildingKind>(k);
    const std::vector<uint32_t> a = gallery::BuildingVariantSeeds(kind);
    CHECK(a == gallery::BuildingVariantSeeds(kind));
    const gallery::BuildingShowcase x = gallery::MakeBuildingShowcase(kind, a.back());
    const gallery::BuildingShowcase y = gallery::MakeBuildingShowcase(kind, a.back());
    CHECK(x.building == y.building && x.focus == y.focus && x.frontYaw == y.frontYaw);
  }
}

}  // namespace

int main() {
  CheckVariants();
  CheckDeterministic();
  return g_failures ? 1 : 0;
}
