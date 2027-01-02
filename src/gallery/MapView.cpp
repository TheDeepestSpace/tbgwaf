#include "gallery/MapView.h"

#include <GLES3/gl3.h>

#include <algorithm>
#include <cmath>

#include "game/MapGenerator.h"

namespace gallery {

namespace {
constexpr double kTwoPi = 6.28318530717958647692;
// Three-quarter view: 35 degrees off the frontage, looking down a little.
constexpr float kBuildingYawOffset = 0.6f;
constexpr float kBuildingPitch = 0.41f;

// The initial framing of a building: three-quarter front view.
gfx::OrbitCamera BuildingCamera(const glm::vec3& focus, float frontYaw, float distance) {
  gfx::OrbitCamera camera;
  camera.target = focus;
  camera.Rotate(frontYaw + kBuildingYawOffset - camera.Yaw(), kBuildingPitch - camera.Pitch());
  camera.Zoom(distance - camera.TargetDistance());
  camera.Update(1.0e3f);
  return camera;
}
}  // namespace

bool MapView::Init() { return renderer_.Init(); }

void MapView::Destroy() {
  game_.reset();
  buildings_.clear();
  building_ = nullptr;
  renderer_.Destroy();
}

void MapView::Open(uint32_t seed, const std::string& kind) {
  // Same scene and backdrop as a match on that Map Select entry.
  tactics::Scene scene = tactics::GenerateMapByKind(seed, kind);
  scene.distantCity = tactics::BuildDistantCityByKind(seed, kind, scene.mapHalfExtent);
  camera_ = gfx::OrbitCamera();
  if (scene.water && !scene.units.empty()) camera_.target.y = scene.units.front().position.y;
  scene.units.clear();  // Map only: no figures.
  game_ = std::make_unique<tactics::GameLogic>(std::move(scene));
  camera_.FitToExtent(game_->GetScene().mapHalfExtent);
}

// Same speeds as the game's main loop (src/main.cpp).
void MapView::Pan(float dx, float dy) { camera_.Pan(-dx * 0.0015f, dy * 0.0015f); }
void MapView::Rotate(float dx, float dy) { camera_.Rotate(-dx * 0.005f, dy * 0.005f); }
void MapView::Zoom(float wheelTicks) {
  camera_.Zoom(-wheelTicks * 0.625f * camera_.TargetDistance());
}

void MapView::Render(float dt, int width, int height) {
  if (!game_) return;
  camera_.Update(dt);
  gfx::RenderDebugOptions debug;
  debug.monochrome = true;
  debug.distantCity = true;
  renderer_.RenderPane(*game_, tactics::Team::Blue, /*fogActive=*/false, tactics::TeamVisibility{},
                       camera_, 0, 0, width, height, {}, 0, debug);
}

void MapView::ShowBuilding(tactics::BuildingKind kind, int variant) {
  auto it = std::find_if(buildings_.begin(), buildings_.end(), [&](const Building& b) {
    return b.kind == kind && b.variant == variant;
  });
  if (it != buildings_.end()) {
    buildings_.splice(buildings_.begin(), buildings_, it);
  } else {
    BuildingShowcase show;
    if (variant == 0) {
      show = MakeBuildingShowcase(kind);
    } else {
      const std::vector<uint32_t>& seeds = BuildingVariantSeeds(kind);
      if (variant > 0 && variant < static_cast<int>(seeds.size())) {
        show = MakeBuildingShowcase(kind, seeds[variant]);
      }
    }
    Building entry;
    entry.kind = kind;
    entry.variant = variant;
    if (show.building >= 0) {
      entry.focus = show.focus;
      entry.frontYaw = show.frontYaw;
      entry.distance = show.viewDistance;
      entry.game = std::make_unique<tactics::GameLogic>(std::move(show.scene));
    }
    buildings_.push_front(std::move(entry));
    if (buildings_.size() > kMaxCachedBuildings) buildings_.pop_back();
  }
  it = buildings_.begin();
  building_ = it->game ? &*it : nullptr;
  buildingYaw_ = 0.0f;
  if (!building_) return;
  buildingCamera_ = BuildingCamera(building_->focus, building_->frontYaw, building_->distance);
}

void MapView::RotateBuilding(float dx, float dy) {
  buildingYaw_ += dx * 0.01f;
  buildingCamera_.Rotate(0.0f, dy * 0.01f);
}

void MapView::ZoomBuilding(float wheelTicks) {
  buildingCamera_.Zoom(-wheelTicks * 0.15f * buildingCamera_.TargetDistance());
}

void MapView::RenderBuilding(double t, double duration, float dt, int width, int height) {
  if (!building_) {
    glViewport(0, 0, width, height);
    glClearColor(0.10f, 0.11f, 0.13f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    return;
  }
  const float spin = duration > 0.0 ? static_cast<float>(kTwoPi * t / duration) : 0.0f;
  const float yaw = building_->frontYaw + kBuildingYawOffset + buildingYaw_ + spin;
  buildingCamera_.Rotate(yaw - buildingCamera_.Yaw(), 0.0f);
  buildingCamera_.Update(dt);
  renderer_.RenderPane(*building_->game, tactics::Team::Blue, /*fogActive=*/false,
                       tactics::TeamVisibility{}, buildingCamera_, 0, 0, width, height, {}, 0,
                       gfx::RenderDebugOptions{});
}

void MapView::RenderBuildingStill(gfx::VisualPreset preset, int width, int height) {
  if (!building_) return;
  gfx::RenderDebugOptions debug;
  gfx::ApplyVisualPreset(preset, gfx::kVisualPresetAoTier, &debug);
  renderer_.RenderPane(
      *building_->game, tactics::Team::Blue, /*fogActive=*/false, tactics::TeamVisibility{},
      BuildingCamera(building_->focus, building_->frontYaw, building_->distance), 0, 0, width,
      height, {}, 0, debug);
}

}  // namespace gallery
