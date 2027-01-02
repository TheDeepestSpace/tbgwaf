// Map-only visual tests: renders each seeded procedural city (no units, no
// fog, no team panes) full-frame and diffs it against a golden under
// tests/map_goldens/. A change to the generator's output for a seed shows up
// as a golden diff. Separate from the gameplay scenario runner
// (visual_main.cpp); same headless xvfb + software-GL setup.
//
// `--update-baselines` regenerates the goldens instead of comparing.

#include <SDL.h>
#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "../OldSizeConfig.h"
#include "visual/ImageUtil.h"
#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/Visibility.h"
#include "gallery/BuildingShowcase.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "gfx/VisualPreset.h"

namespace fs = std::filesystem;

namespace {

constexpr int kWindowWidth = 1280;
constexpr int kWindowHeight = 720;
constexpr int kPixelThreshold = 25;
constexpr double kMaxDiffFraction = 0.002;
constexpr float kCityCameraZoom = 250.0f;
// Hilly maps are half the city's extent; zoom in proportionally.
constexpr float kHillyCameraZoom = 115.0f;
const std::vector<uint32_t> kCitySeeds = {7, 42, 2024};
// Hilly goldens also pin the navmesh boundary debug overlay, so a terrain or
// navmesh regression shows up as a visual diff.
const std::vector<uint32_t> kHillySeeds = {7, 2024};
// 50 randomly drawn seeds of the default (seed-driven terrain / overpass)
// city (half of them at 8x8, see below), so the gallery's map view samples
// what players actually get.
const std::vector<uint32_t> kRandomCitySeeds = {
    6805,  7622,  13514, 15121, 16096, 16478, 16693, 18035, 19376, 22493,
    24711, 25257, 26421, 27757, 32252, 32727, 37632, 38105, 39138, 39683,
    40925, 46219, 47957, 48757, 50859, 51093, 54145, 58507, 59312, 59877,
    64344, 65145, 66154, 66720, 75266, 80231, 80930, 81365, 82666, 83042,
    87158, 87288, 87781, 89225, 90416, 91714, 92269, 92718, 94609, 94951};

struct Options {
  fs::path goldensDir = "tests/map_goldens";
  fs::path outDir = "map_visual_out";
  bool updateBaselines = false;
  std::string only;  // --only SUBSTR: run just the cases whose name contains it.
};

}  // namespace

int main(int argc, char** argv) {
  Options options;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "--update-baselines") {
      options.updateBaselines = true;
    } else if (arg == "--goldens-dir" && i + 1 < argc) {
      options.goldensDir = argv[++i];
    } else if (arg == "--out-dir" && i + 1 < argc) {
      options.outDir = argv[++i];
    } else if (arg == "--only" && i + 1 < argc) {
      options.only = argv[++i];
    } else {
      std::fprintf(stderr,
                   "usage: tactics_map_visual_tests [--update-baselines] [--goldens-dir DIR] "
                   "[--out-dir DIR] [--only SUBSTR]\n");
      return 1;
    }
  }

  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
    return 1;
  }
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
  SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

  SDL_Window* window =
      SDL_CreateWindow("tbgwaf map tests", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                       kWindowWidth, kWindowHeight, SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN);
  if (!window) {
    std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
    SDL_Quit();
    return 1;
  }
  SDL_GLContext glContext = SDL_GL_CreateContext(window);
  if (!glContext) {
    std::fprintf(stderr, "SDL_GL_CreateContext failed: %s\n", SDL_GetError());
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }
  int drawableWidth = 0, drawableHeight = 0;
  SDL_GL_GetDrawableSize(window, &drawableWidth, &drawableHeight);
  if (drawableWidth != kWindowWidth || drawableHeight != kWindowHeight) {
    std::fprintf(stderr, "drawable size %dx%d != required %dx%d\n", drawableWidth, drawableHeight,
                 kWindowWidth, kWindowHeight);
    return 1;
  }

  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;

  struct MapCase {
    std::string name;
    tactics::Scene scene;
    float cameraZoom;
    bool showNavMesh;  // Hilly maps pin the navmesh boundary overlay too.
    float pitchOffset = 0.0f;
    float yawOffset = 0.0f;
    glm::vec3 cameraTarget = glm::vec3(0.0f);
    // When set, pins the move-frontier overlay of a unit standing here
    // (issue #102: it must stay on the deck, not spill over its edges).
    std::optional<glm::vec3> frontierFrom;
    float frontierBudget = 0.0f;
    bool thermal = false;
    bool distantCity = false;  // Issues #397/#398: draw Scene::distantCity.
    bool whiteHot = false;
    bool npr = false;
    bool showTrees = false;  // Include the park and tree layer.
  };
  std::vector<MapCase> cases;
  // Whole-city overviews (issue #398 and on): the playable circle inside its
  // distant city, as a match shows it, instead of a square island of blocks
  // floating in the void.
  const auto city = [&](std::string name, uint32_t seed, const tactics::MapGeneratorConfig& config,
                        float zoom, float pitch = 0.0f, float yaw = 0.0f) {
    MapCase shot{std::move(name), tactics::GenerateUrbanMap(seed, config), zoom,
                 /*showNavMesh=*/false, pitch, yaw};
    shot.scene.distantCity =
        tactics::BuildDistantCity(seed, config, 5.4f * shot.scene.mapHalfExtent);
    shot.distantCity = true;
    cases.push_back(std::move(shot));
  };
  // Overpass presence is seed-driven by default (issue #130); every golden
  // here pins an explicit presence (and layout) so it tests one variant.
  tactics::MapGeneratorConfig gradeConfig = tactics::OldSizeConfig();
  gradeConfig.elevatedHighway = tactics::OverpassMode::Off;
  // Terrain is seed-driven too; the flat-city goldens pin it off (terrain has its own).
  gradeConfig.features.terrain.mode = tactics::FeatureMode::Off;
  for (const uint32_t seed : kCitySeeds) {
    city("city_seed_" + std::to_string(seed), seed, gradeConfig, kCityCameraZoom);
  }
  // Diagonal paths on the broad central block and a street-aligned park
  // in the black-hot view. Include the trees to pin clearance over the walks.
  for (uint32_t seed : {4u, 7u}) {
    MapCase shot{"city_park_seed_" + std::to_string(seed),
                 tactics::GenerateUrbanMap(seed, gradeConfig), seed == 4 ? 34.0f : 22.0f,
                 false, seed == 4 ? 0.23f : 0.06f, seed == 4 ? 0.52f : -0.42f};
    const auto& parks = shot.scene.parks;
    if (parks.empty()) {
      std::fprintf(stderr, "Missing park in seed %u\n", seed);
      return 1;
    }
    shot.cameraTarget = std::min_element(parks.begin(), parks.end(), [](const auto& a, const auto& b) {
      return glm::length(a.center) < glm::length(b.center);
    })->center;
    shot.showTrees = true;
    shot.thermal = seed == 7;
    cases.push_back(std::move(shot));
  }
  // Street-level detail (#423). The same flat seed already in the suite,
  // close enough to see the mixed-use shop, balconies and rear stairs.
  const auto exterior = [&](const char* name, glm::vec3 target, float zoom, float pitch,
                            float yaw, bool thermal, bool whiteHot) {
    MapCase shot{name, cases.front().scene, zoom, false, pitch, yaw};
    shot.cameraTarget = target;
    shot.thermal = thermal;
    shot.whiteHot = whiteHot;
    cases.push_back(std::move(shot));
  };
  exterior("city_rooftops_seed_7", {34.7f, 11, 26.4f}, 7, -0.44f, -0.5f, false, false);
  exterior("city_shopfront_seed_7", {-9.3f, 4.0f, -24.6f}, -5, -0.81f, -0.23f, false, false);
  exterior("city_balconies_black_hot_seed_7", {19.8f, 6, 38.9f}, -1, -0.68f, 3.62f, true, false);
  exterior("city_escape_white_hot_seed_7", {-42.4f, 15, -13.6f}, -6, -0.45f, 2.1f, true, true);
  // Look across the first water tank's ladder so the hoop spacing, drum
  // proportions and slope of the lid read in both daylight and thermal.
  for (uint32_t seed : {1u, 7u}) {
    MapCase shot{"city_water_tank_seed_" + std::to_string(seed),
                 tactics::GenerateUrbanMap(seed, gradeConfig), -13.2f, false, -0.56f};
    const auto& details = shot.scene.massing;
    const auto tank = std::find_if(details.begin(), details.end(),
                                   [](const auto& d) { return d.tankRoofRise > 0; });
    if (tank == details.end()) {
      std::fprintf(stderr, "Missing water tank in seed %u\n", seed);
      return 1;
    }
    const auto& ring = tank->footprint;
    const glm::vec2 center = (ring[0] + ring[ring.size() / 2]) * 0.5f;
    const glm::vec2 face = (ring[0] + ring[1]) * 0.5f - center;
    shot.cameraTarget = {center.x, 0.5f * (tank->y0 + tank->y1 + tank->tankRoofRise), center.y};
    shot.yawOffset = std::atan2(face.y, face.x) - gfx::OrbitCamera{}.Yaw() +
                     (seed == 1 ? -0.6f : 0.6f);
    shot.thermal = shot.npr = seed == 7;
    cases.push_back(std::move(shot));
  }
  tactics::MapGeneratorConfig terrainConfig = gradeConfig;
  terrainConfig.features.terrain.mode = tactics::FeatureMode::On;
  for (const uint32_t seed : kCitySeeds) {
    city("city_terrain_seed_" + std::to_string(seed), seed, terrainConfig, 180.0f,
         /*pitch=*/-0.4f, /*yaw=*/-1.0f);
  }
  // Default seed 7 is the reported combination of terrain, an elevated
  // artery and stairs. Keep its complete geometry pinned together.
  tactics::MapGeneratorConfig terrainAutoConfig = tactics::OldSizeConfig();
  city("city_terrain_auto_seed_7", 7, terrainAutoConfig, 180.0f, /*pitch=*/-0.4f,
       /*yaw=*/-1.0f);
  // Distant-city continuation (issues #397/#398): the same seed-7 city with
  // its off-map backdrop drawn, pulled back so the golden pins the seam --
  // streets, blocks, terrain tiers and the overpass must read as one city
  // across the playable boundary, in the same style as the playable map.
  {
    MapCase distant{"city_distant_continuation_seed_7",
                    tactics::GenerateUrbanMap(7, terrainAutoConfig), 330.0f,
                    /*showNavMesh=*/false, /*pitchOffset=*/0.55f, /*yawOffset=*/-1.0f};
    distant.scene.distantCity = tactics::BuildDistantCity(
        7, terrainAutoConfig, 5.4f * distant.scene.mapHalfExtent);
    distant.distantCity = true;
    cases.push_back(std::move(distant));
  }
  // Issue #398: the round map's boundary up close -- a building the circle
  // cuts in two (windows, doorway and roof dressing on the inside half, a
  // plain box past it) with the dark boundary line running along the
  // street, up its wall and over its roof.
  {
    const tactics::Scene round = tactics::GenerateUrbanMap(7, gradeConfig);
    const size_t parcels = tactics::UrbanParcels(7, gradeConfig).size();
    glm::vec3 target(0.0f);
    float yaw = 0.0f;
    for (size_t i = parcels; i < round.buildings.size(); ++i) {
      const tactics::Building& cut = round.buildings[i];
      if (!cut.simplified || cut.obstacle < 0) continue;
      const tactics::Obstacle& prism = round.obstacles[cut.obstacle];
      glm::vec2 centre(0.0f);
      for (const glm::vec2& v : prism.footprint) {
        centre += v / static_cast<float>(prism.footprint.size());
      }
      if (prism.bounds.max.y - prism.bounds.min.y < 8.0f) continue;  // A tall one reads best.
      const glm::vec2 onCircle = glm::normalize(centre) * round.mapRadius;
      target = glm::vec3(onCircle.x, prism.bounds.min.y, onCircle.y);
      yaw = std::atan2(centre.y, centre.x);
      break;
    }
    MapCase boundary{"city_round_boundary_seed_7", round, 60.0f, /*showNavMesh=*/false,
                     /*pitchOffset=*/0.1f, /*yawOffset=*/yaw + 3.1416f};
    boundary.cameraTarget = target;
    cases.push_back(std::move(boundary));
  }
  // Terrain under an overpass (issue #155): the deck starts on one level,
  // flies over the walls it crosses and settles onto the level at its far
  // end; the branch ramps between its own level and the deck.
  tactics::MapGeneratorConfig terrainElevatedConfig = terrainConfig;
  terrainElevatedConfig.arteryCount = 2;
  terrainElevatedConfig.elevatedHighway = tactics::OverpassMode::On;
  city("city_terrain_elevated_seed_16", 16, terrainElevatedConfig, 180.0f, /*pitch=*/-0.4f,
       /*yaw=*/-1.0f);
  // Roads tunnelled through a raised level (issue #156): the artery (seed
  // 72) and a local street (seed 41) hold their grade through the band as a
  // two-portal bore under the restored terrain roof, which the streets above
  // cross. Framed low at the entrance portal, looking along the road.
  {
    tactics::MapGeneratorConfig tunnelConfig = terrainConfig;
    tunnelConfig.maxZiplinesPerBlock = 0;
    const std::pair<const char*, uint32_t> kTunnels[] = {
        {"city_terrain_tunnel_artery_seed_72", 72},
        {"city_terrain_tunnel_street_seed_41", 41},
    };
    for (const auto& [name, seed] : kTunnels) {
      MapCase tunnel{name, tactics::GenerateUrbanMap(seed, tunnelConfig), 25.0f,
                     /*showNavMesh=*/false, /*pitchOffset=*/-0.6f, /*yawOffset=*/0.0f};
      if (!tunnel.scene.terrainTunnels.empty()) {
        const tactics::TerrainTunnel& t = tunnel.scene.terrainTunnels.front();
        const glm::vec3 along = glm::normalize(t.exit - t.entrance);
        tunnel.cameraTarget = t.entrance + along * 4.0f;
        tunnel.yawOffset = std::atan2(-along.z, -along.x) + 0.9f;  // Camera behind the portal.
      }
      cases.push_back(std::move(tunnel));
    }
  }
  // Street furniture and traffic props (issue #150), forced on (and framed
  // closer) so the golden pins the layer regardless of the seed's Auto draw.
  tactics::MapGeneratorConfig furnitureConfig = gradeConfig;
  furnitureConfig.features.furniture.mode = tactics::FeatureMode::On;
  cases.push_back({"city_furniture_seed_7", tactics::GenerateUrbanMap(7, furnitureConfig),
                   45.0f, /*showNavMesh=*/false, /*pitchOffset=*/-0.45f});
  {
    // Seed 1 on the issue #398 round map (benches are rare, and the
    // furniture past the playable circle is gone): it draws all three
    // models, and the coach-bus closeup below samples the same scene.
    const tactics::Scene street = tactics::GenerateUrbanMap(1, furnitureConfig);
    using Model = tactics::StreetFixtureModel;
    for (const auto& [model, name] : {
             std::pair{Model::Bench, "bench"}, std::pair{Model::Dumpster, "dumpster"},
             std::pair{Model::TrashBin, "trash_bin"}}) {
      const auto item = std::find_if(street.obstacles.begin(), street.obstacles.end(),
                                     [&](const auto& o) { return o.fixtureModel == model; });
      if (item == street.obstacles.end()) {
        std::fprintf(stderr, "Missing street fixture in seed 1: %s\n", name);
        return 1;
      }
      MapCase closeup{std::string("city_") + name + "_seed_1", street, -8.0f,
                       /*showNavMesh=*/false, /*pitchOffset=*/-0.3f,
                       /*yawOffset=*/item->fixtureYaw - 0.4f};
      closeup.cameraTarget = item->bounds.Center();
      closeup.thermal = true;
      cases.push_back(std::move(closeup));
    }
  }
  // The hydrant is only 26 cm across. Frame it from the street so the
  // pumper cap and the smaller side caps are visible in both render modes.
  for (uint32_t seed : {1u, 7u}) {
    MapCase closeup{"city_fire_hydrant_seed_" + std::to_string(seed),
                    tactics::GenerateUrbanMap(seed, furnitureConfig), -15.0f,
                    /*showNavMesh=*/false, /*pitchOffset=*/-0.55f};
    const auto& obstacles = closeup.scene.obstacles;
    const auto item = std::find_if(obstacles.begin(), obstacles.end(), [](const auto& o) {
      return o.fixtureModel == tactics::StreetFixtureModel::FireHydrant;
    });
    if (item == obstacles.end()) {
      std::fprintf(stderr, "Missing fire hydrant in seed %u\n", seed);
      return 1;
    }
    closeup.thermal = seed == 7;
    closeup.yawOffset = item->fixtureYaw - (closeup.thermal ? 0.55f : 0.0f);
    closeup.cameraTarget = item->bounds.Center();
    cases.push_back(std::move(closeup));
  }
  // Stand on the sidewalk facing the dial or mail slot. Leave room for the
  // 3 m camera orbit between the fixture and the buildings in these close-ups.
  auto sidewalkConfig = furnitureConfig;
  sidewalkConfig.sidewalkWidth = 3.5f;
  for (uint32_t seed : {1u, 42u}) {
    const auto street = tactics::GenerateUrbanMap(seed, sidewalkConfig);
    const bool outlines = seed == 1;
    using Model = tactics::StreetFixtureModel;
    for (const auto& [model, name] : {std::pair{Model::ParkingMeter, "parking_meter"},
                                      std::pair{Model::Mailbox, "mailbox"}}) {
      const auto item = std::find_if(street.obstacles.begin(), street.obstacles.end(),
                                     [&](const auto& o) { return o.fixtureModel == model; });
      if (item == street.obstacles.end()) {
        std::fprintf(stderr, "Missing %s in seed %u\n", name, seed);
        return 1;
      }
      MapCase closeup{std::string("city_") + name + "_seed_" + std::to_string(seed),
                      street, -15.0f, /*showNavMesh=*/false,
                      /*pitchOffset=*/outlines ? -0.71f : -0.40f,
                      /*yawOffset=*/item->fixtureYaw + (outlines ? 2.8f : 1.94f)};
      if (model == Model::Mailbox && outlines) {
        // Face the door more directly to see both folds of the envelope.
        closeup.pitchOffset = -0.57f;
        closeup.yawOffset = item->fixtureYaw + 2.62f;
      }
      closeup.npr = closeup.thermal = outlines;
      closeup.cameraTarget = item->bounds.Center();
      cases.push_back(std::move(closeup));
    }
  }
  // A coach bus stopped mid-street (seed 1 draws one): pins that it stands
  // square in the lane with parked vehicles kept clear of it.
  {
    const tactics::Scene street = tactics::GenerateUrbanMap(1, furnitureConfig);
    using Model = tactics::StreetFixtureModel;
    const auto bus = std::find_if(street.obstacles.begin(), street.obstacles.end(),
                                  [&](const auto& o) { return o.fixtureModel == Model::CoachBus; });
    if (bus == street.obstacles.end()) {
      std::fprintf(stderr, "Missing coach bus in seed 1\n");
      return 1;
    }
    // Looking down the street from above, so no frontage hides the bus.
    MapCase closeup{"city_coach_bus_seed_1", street, 10.0f, /*showNavMesh=*/false,
                     /*pitchOffset=*/0.25f, /*yawOffset=*/bus->fixtureYaw + 0.35f};
    closeup.cameraTarget = bus->bounds.Center();
    cases.push_back(std::move(closeup));
  }
  // Close views of actual generated fixtures catch a regression back to
  // collision boxes that would be almost invisible in a whole-city golden.
  // Render both normal and thermal: silhouette/detail must work without color.
  {
    const tactics::Scene source = tactics::GenerateUrbanMap(1, furnitureConfig);
    using Model = tactics::StreetFixtureModel;
    const std::pair<Model, const char*> models[] = {
        {Model::ParkedCar, "car"}, {Model::Suv, "suv"}, {Model::Pickup, "pickup"},
        {Model::CoachBus, "coach_bus"}, {Model::Bench, "bench"},
        {Model::Dumpster, "dumpster"}, {Model::TrashBin, "trash_bin"},
        {Model::Newsstand, "newsstand"}, {Model::Planter, "planter"}};
    for (const auto& [model, name] : models) {
      const auto found = std::find_if(source.obstacles.begin(), source.obstacles.end(),
                                      [&](const auto& o) { return o.fixtureModel == model; });
      tactics::Obstacle item;
      if (found != source.obstacles.end()) {
        item = *found;
      } else {
        // Rarer models may not spawn in this seed; build the gameplay box directly.
        const glm::vec3 extent = tactics::StreetFixtureExtent(model);
        item.bounds = tactics::AABB{glm::vec3(-0.5f * extent.x, 0.0f, -0.5f * extent.z),
                                    glm::vec3(0.5f * extent.x, extent.y, 0.5f * extent.z)};
        item.kind = tactics::ObstacleKind::Cover;
        item.fixtureModel = model;
      }
      const glm::vec3 offset(item.bounds.Center().x, item.fixtureBaseY, item.bounds.Center().z);
      item.bounds.min -= offset;
      item.bounds.max -= offset;
      item.fixtureBaseY = 0.0f;
      tactics::Scene isolated;
      isolated.mapHalfExtent = 6.0f;
      isolated.obstacles.push_back(item);
      // Frame each model to its own length: the sedan, SUV and pickup a
      // little closer than the sidewalk items, the 12 m coach well back.
      const float zoom = model == Model::CoachBus ? -2.0f
                         : tactics::IsCurbVehicle(model) ? -12.0f : -14.0f;
      for (bool thermal : {false, true}) {
        MapCase closeup{std::string("street_fixture_") + name + (thermal ? "_thermal" : ""),
                         isolated, zoom,
                         /*showNavMesh=*/false, /*pitchOffset=*/-0.50f,
                         /*yawOffset=*/item.fixtureYaw};
        closeup.cameraTarget.y = 0.5f;
        closeup.thermal = thermal;
        cases.push_back(std::move(closeup));
      }
    }
  }
  tactics::MapGeneratorConfig mergeConfig = gradeConfig;
  mergeConfig.arteryCount = 2;
  city("city_merge_seed_42", 42, mergeConfig, kCityCameraZoom);
  tactics::MapGeneratorConfig mergeConfigAuto = tactics::OldSizeConfig();  // Seed-driven overpass presence and layout.
  mergeConfigAuto.arteryCount = 2;
  mergeConfigAuto.features.terrain.mode = tactics::FeatureMode::Off;  // Overpass vs terrain: roadmap 4.4.
  tactics::MapGeneratorConfig elevatedConfig = mergeConfig;
  elevatedConfig.elevatedHighway = tactics::OverpassMode::On;
  elevatedConfig.overpassLayout = tactics::OverpassLayout::RampUpRampDown;
  elevatedConfig.branchEnd = tactics::BranchEnd::Ramp;
  // Framed low and from the side so the deck, both ramps, the on-ramp fork
  // and the pier bents beneath all read clearly.
  city("city_elevated_seed_7", 7, elevatedConfig, 180.0f, /*pitch=*/-0.55f, /*yaw=*/-1.6f);
  // The overpass layouts (issue #130) come from seeds whose default (Auto)
  // draw naturally yields them: nothing is forced. Same framing as above;
  // elevated ends are cut off flush at the map edge and the branch ramps
  // between grade and the deck, or (seed 26) runs off-map with no ramp.
  const std::pair<const char*, uint32_t> kNaturalOverpasses[] = {
      {"city_overpass_ramp_up_ramp_down_seed_33", 33},
      {"city_overpass_through_seed_4", 4},
      {"city_overpass_enter_ramp_up_seed_16", 16},
      {"city_overpass_enter_ramp_down_seed_22", 22},
      {"city_overpass_branch_off_map_seed_26", 26},
  };
  for (const auto& [name, seed] : kNaturalOverpasses) {
    city(name, seed, mergeConfigAuto, 180.0f, /*pitch=*/-0.55f, /*yaw=*/-1.6f);
  }
  // A wide city shot hides a rail detouring away from the inner fork.
  // Raised terrain narrows the twin deck here: the join must use the real
  // slab edges, not the nominal full-width highway lines.
  {
    tactics::MapGeneratorConfig forkConfig = elevatedConfig;
    forkConfig.features.terrain.mode = tactics::FeatureMode::On;
    forkConfig.pierForm = tactics::PierForm::Twin;
    MapCase fork{"city_overpass_inner_fork_terrain_seed_7",
                 tactics::GenerateUrbanMap(7, forkConfig), 0.0f,
                 /*showNavMesh=*/false, /*pitchOffset=*/-0.30f, /*yawOffset=*/-1.6f};
    fork.cameraTarget = glm::vec3(-34.7f, 9.68059f, 0.3f);
    cases.push_back(std::move(fork));
  }
  // Frontier of a unit on the deck, framed low and side-on at the deck edge.
  {
    MapCase deckFrontier{"city_elevated_deck_frontier_seed_7",
                         tactics::GenerateUrbanMap(7, elevatedConfig), 28.0f,
                         /*showNavMesh=*/false, /*pitchOffset=*/-0.35f, /*yawOffset=*/-1.2f};
    deckFrontier.cameraTarget = glm::vec3(-11.52f, 5.0f, 1.869f);
    deckFrontier.frontierFrom = glm::vec3(-11.52f, 5.0f, 1.869f);
    deckFrontier.frontierBudget = 12.0f;
    cases.push_back(std::move(deckFrontier));
  }
  // Frontier of a unit standing on a stair flight at a terrain level edge
  // (issue #292): the boundary must follow the straight cliff line and the
  // stair's flanks instead of the grid rasterisation of the layer step.
  // The unit stands a third of the way up the flight nearest the spot the
  // golden was first framed on (the level edges bend per seed, #517).
  {
    MapCase cliffFrontier{"city_terrain_cliff_frontier_seed_58920953",
                          tactics::GenerateUrbanMap(58920953), 32.0f,
                          /*showNavMesh=*/false, /*pitchOffset=*/-0.55f, /*yawOffset=*/-0.4f};
    glm::vec3 onFlight(-66.0f, 2.4f, -105.0f);
    float nearest = std::numeric_limits<float>::infinity();
    for (const tactics::TerrainWall& wall : cliffFrontier.scene.terrainWalls) {
      for (const tactics::TerrainAccess& access : wall.accesses) {
        const glm::vec3 p = glm::mix(access.bottom, access.top, 0.35f);
        const float d = glm::distance(glm::vec2(p.x, p.z), glm::vec2(-66.0f, -105.0f));
        if (d < nearest) {
          nearest = d;
          onFlight = glm::vec3(p.x, cliffFrontier.scene.ground.HeightAt(p.x, p.z), p.z);
        }
      }
    }
    cliffFrontier.cameraTarget = onFlight;
    cliffFrontier.frontierFrom = onFlight;
    cliffFrontier.frontierBudget = 20.0f;
    cases.push_back(std::move(cliffFrontier));
  }
  // Every other random seed uses the default 8x8 ("Urban x4") city, the rest
  // the 4x4 one, so the gallery samples both Map Select entries. The x4 maps
  // are twice as wide, so the camera pulls back twice as far.
  const tactics::MapGeneratorConfig x4Config;
  for (size_t i = 0; i < kRandomCitySeeds.size(); ++i) {
    const uint32_t seed = kRandomCitySeeds[i];
    const bool x4 = i % 2 == 0;
    city(std::string(x4 ? "city_random_x4_seed_" : "city_random_seed_") + std::to_string(seed),
         seed, x4 ? x4Config : terrainAutoConfig, x4 ? 260.0f : 180.0f,
         /*pitch=*/x4 ? 0.6f : -0.4f, /*yaw=*/-1.0f);
  }
  // Building archetypes and massing (issue #151): one close-framed golden
  // per forced block character, so each archetype mix (and its parapets,
  // roof furniture, awnings and office setbacks) is pinned on its own. Seed
  // 7's downtown-side blocks fill the frame; the layout is identical in all
  // three, only kinds/heights/dressing differ.
  const std::pair<const char*, tactics::BlockCharacter> kCharacters[] = {
      {"city_archetypes_downtown_seed_7", tactics::BlockCharacter::Downtown},
      {"city_archetypes_residential_seed_7", tactics::BlockCharacter::Residential},
      {"city_archetypes_industrial_seed_7", tactics::BlockCharacter::Industrial},
  };
  for (const auto& [name, character] : kCharacters) {
    tactics::MapGeneratorConfig config = gradeConfig;
    config.character = character;
    MapCase archetypes{name, tactics::GenerateUrbanMap(7, config), 60.0f,
                       /*showNavMesh=*/false, /*pitchOffset=*/-0.45f, /*yawOffset=*/-0.9f};
    archetypes.cameraTarget = glm::vec3(-20.0f, 0.0f, 10.0f);
    cases.push_back(std::move(archetypes));
  }
  // One golden per building kind (the gallery's "Buildings" items): the
  // building cut out of its city on its own, three-quarter front view.
  for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
    const auto kind = static_cast<tactics::BuildingKind>(k);
    gallery::BuildingShowcase show = gallery::MakeBuildingShowcase(kind);
    if (show.building < 0) {
      std::fprintf(stderr, "No %s building to showcase\n", tactics::BuildingKindName(kind));
      return 1;
    }
    MapCase building{std::string("building_") + gallery::BuildingShowcaseSlug(kind),
                     std::move(show.scene), show.viewDistance - 18.0f, /*showNavMesh=*/false,
                     /*pitchOffset=*/-0.55f, /*yawOffset=*/0.0f};
    // OrbitCamera starts at yaw -0.9; turn it to the front, 35 degrees off.
    building.yawOffset = show.frontYaw + 0.6f + 0.9f;
    building.cameraTarget = show.focus;
    cases.push_back(std::move(building));
  }
  for (const uint32_t seed : kHillySeeds) {
    cases.push_back({"hilly_seed_" + std::to_string(seed), tactics::GenerateHillyMap(seed),
                     kHillyCameraZoom, /*showNavMesh=*/true});
  }

  const auto rig = [&](const char* view, float zoom, float pitch, float yaw, glm::vec3 target,
                       bool outlines = false) {
    MapCase c{std::string("oil_rig_") + view + "_seed_7", tactics::GenerateOilRigMap(7),
              zoom, false, pitch, yaw, target};
    c.npr = c.thermal = outlines;
    cases.push_back(std::move(c));
  };
  rig("overview", 87, -0.35f, 2.02f, {0, 12, 0}, true);
  rig("jacket", 81, -0.47f, -0.13f, {0, 13, -3});
  rig("process", 24, -0.43f, 2.08f, {-13, 12, 6});
  rig("drill", 16, -0.13f, 2.88f, {14, 16, -4});
  rig("landing", 10, -0.67f, 2.07f, {23, 5, 20});
  rig("cellar", -9, -0.72f, 1.5f, {0, 7.5f, 9}, true);
  rig("cabins", -13.75f, -0.61f, 2.44f, {-19.5f, 16.1f, -15.6f}, true);
  rig("control", -12, -0.71f, 2.14f, {-17, 20, -15}, true);

  // Saves (--update-baselines) or diffs one rendered frame against its golden.
  int failures = 0;
  const auto checkImage = [&](const std::string& name, const visual::Image& image) {
    const fs::path goldenPath = options.goldensDir / (name + ".png");
    if (options.updateBaselines) {
      if (!visual::SavePng(goldenPath, image)) {
        std::fprintf(stderr, "FAIL %s: could not write %s\n", name.c_str(),
                     goldenPath.string().c_str());
        ++failures;
      }
      return;
    }

    visual::Image golden;
    if (!visual::LoadPng(goldenPath, &golden)) {
      std::fprintf(stderr,
                   "FAIL %s: golden %s missing/unreadable (run "
                   "scripts/update_golden_baselines.sh to regenerate)\n",
                   name.c_str(), goldenPath.string().c_str());
      ++failures;
      return;
    }
    const visual::DiffResult diff = visual::DiffImages(golden, image, kPixelThreshold);
    if (diff.sizeMismatch || diff.Fraction() > kMaxDiffFraction) {
      visual::SavePng(options.outDir / (name + ".actual.png"), image);
      if (!diff.sizeMismatch) visual::SavePng(options.outDir / (name + ".diff.png"), diff.diffImage);
      std::fprintf(stderr, "FAIL %s: %s (actual/diff written under %s)\n", name.c_str(),
                   diff.sizeMismatch ? "golden has different dimensions"
                                     : (std::to_string(diff.Fraction() * 100.0) + "% of pixels differ").c_str(),
                   options.outDir.string().c_str());
      ++failures;
    } else {
      std::printf("PASS %s\n", name.c_str());
    }
  };

  for (MapCase& mapCase : cases) {
    const std::string& name = mapCase.name;
    if (name.find(options.only) == std::string::npos) continue;

    gfx::OrbitCamera camera;
    camera.Rotate(mapCase.yawOffset, mapCase.pitchOffset);
    camera.Zoom(mapCase.cameraZoom);
    camera.target = mapCase.cameraTarget;
    camera.Update(1.0e3f);

    tactics::Scene scene = std::move(mapCase.scene);
    scene.units.clear();  // Map only: no figures.
    tactics::GameLogic game(scene);
    tactics::NavMesh navMesh;
    gfx::PaneOverlays overlays;
    gfx::RenderDebugOptions debug;
    debug.thermal = mapCase.thermal;
    debug.thermalBlackHot = !mapCase.whiteHot;
    debug.npr = mapCase.npr;
    if (debug.npr) debug.nprSettings = gfx::DefaultAppNprSettings();
    debug.distantCity = mapCase.distantCity;
    tactics::ReachField reach;
    if (mapCase.frontierFrom) {
      // Windowed like GameLogic::EnsureNavMeshFor: a full-map build prices
      // all-pairs surface routes, which takes minutes on a default-size
      // city, and the window provably prices every in-budget route the same.
      const float reachExtent =
          mapCase.frontierBudget + 2.0f * tactics::constants::kAgentRadius;
      const float half = game.GetScene().mapHalfExtent;
      tactics::NavRegion region;
      region.xMin = std::max(-half, mapCase.frontierFrom->x - reachExtent);
      region.xMax = std::min(half, mapCase.frontierFrom->x + reachExtent);
      region.zMin = std::max(-half, mapCase.frontierFrom->z - reachExtent);
      region.zMax = std::min(half, mapCase.frontierFrom->z + reachExtent);
      navMesh.Build(game.GetScene().obstacles, region, tactics::constants::kAgentRadius,
                    &game.GetScene().ground, &game.GetScene().walkSurfaces);
      reach = navMesh.ComputeReachField(*mapCase.frontierFrom, mapCase.frontierBudget);
      tactics::FillLevelEdgeDistances(game.GetScene(), &reach);
      overlays.moveFrontier = &reach;
    }
    if (mapCase.showNavMesh) {
      navMesh.Build(game.GetScene().obstacles, game.GetScene().mapHalfExtent,
                    tactics::constants::kAgentRadius, &game.GetScene().ground,
                    &game.GetScene().walkSurfaces);
      overlays.navMeshDebug = &navMesh;
    }
    debug.disableTrees = !mapCase.showTrees;
    renderer.RenderPane(game, tactics::Team::Blue, /*fogActive=*/false, tactics::TeamVisibility{},
                        camera, 0, 0, kWindowWidth, kWindowHeight, overlays, 0, debug);
    const visual::Image image = visual::CaptureFramebuffer(kWindowWidth, kWindowHeight);

    checkImage(name, image);
  }

  // Seed-variant contact sheets (issue #560): per building kind, every
  // gallery variant (gallery::BuildingVariantSeeds, default first) in a 5x4
  // grid of tiles, each framed like the building goldens above. One sheet in
  // plain colour, and one each in the game's Light and Dark visual presets.
  constexpr int kSheetColumns = 5;
  constexpr int kSheetRows = 4;
  static_assert(kSheetColumns * kSheetRows >= gallery::kMaxBuildingVariants);
  constexpr int kTileWidth = kWindowWidth / kSheetColumns;
  constexpr int kTileHeight = kWindowHeight / kSheetRows;
  const std::pair<const char*, std::optional<gfx::VisualPreset>> kSheetLooks[] = {
      {"", std::nullopt},
      {"_light", gfx::VisualPreset::Light},
      {"_dark", gfx::VisualPreset::Dark},
  };
  for (const auto& [suffix, preset] : kSheetLooks) {
    for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
      const auto kind = static_cast<tactics::BuildingKind>(k);
      const std::string name = std::string("building_variants_") +
                               gallery::BuildingShowcaseSlug(kind) + suffix;
      gfx::RenderDebugOptions debug;
      if (preset) gfx::ApplyVisualPreset(*preset, gfx::kVisualPresetAoTier, &debug);
      if (name.find(options.only) == std::string::npos) continue;
      glViewport(0, 0, kWindowWidth, kWindowHeight);
      glDisable(GL_SCISSOR_TEST);
      glClearColor(0.0f, 0.0f, 0.0f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
      const std::vector<uint32_t>& seeds = gallery::BuildingVariantSeeds(kind);
      for (size_t v = 0; v < seeds.size(); ++v) {
        gallery::BuildingShowcase show = gallery::MakeBuildingShowcase(kind, seeds[v]);
        if (show.building < 0) {
          std::fprintf(stderr, "FAIL %s: no building in seed %u\n", name.c_str(), seeds[v]);
          ++failures;
          continue;
        }
        gfx::OrbitCamera camera;
        camera.Rotate(show.frontYaw + 0.6f + 0.9f, -0.55f);
        camera.Zoom(show.viewDistance - 18.0f);
        camera.target = show.focus;
        camera.Update(1.0e3f);
        show.scene.units.clear();
        tactics::GameLogic game(std::move(show.scene));
        const int column = static_cast<int>(v) % kSheetColumns;
        const int row = static_cast<int>(v) / kSheetColumns;  // Top row first.
        renderer.RenderPane(game, tactics::Team::Blue, /*fogActive=*/false,
                            tactics::TeamVisibility{}, camera, column * kTileWidth,
                            (kSheetRows - 1 - row) * kTileHeight, kTileWidth, kTileHeight,
                            {}, 0, debug);
      }
      checkImage(name, visual::CaptureFramebuffer(kWindowWidth, kWindowHeight));
    }

  }

  renderer.Destroy();
  SDL_GL_DeleteContext(glContext);
  SDL_DestroyWindow(window);
  SDL_Quit();

  if (failures > 0) {
    std::fprintf(stderr, "%d of %zu map(s) failed.\n", failures, cases.size());
    return 1;
  }
  return 0;
}
