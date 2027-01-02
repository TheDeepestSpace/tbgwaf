#pragma once

#include <cstdint>
#include <list>
#include <memory>
#include <string>

#include "game/GameLogic.h"
#include "gallery/BuildingShowcase.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "gfx/VisualPreset.h"

namespace gallery {

// The gallery's views drawn through the game's own SceneRenderer (so
// buildings, facades, street furniture and shadows match the game):
//
// - Map-seed viewer: regenerates a selected map (with its distant city past
//   the playable circle, where the map kind has one), without figures or fog,
//   in greyscale. Camera input mirrors the game: left-drag pans, right-drag
//   rotates, wheel zooms.
// - Building items: one BuildingShowcase per kind and seed variant, in
//   colour, the camera circling it once per loop; drag turns the orbit,
//   wheel zooms. Each also renders as single stills in the game's Light and
//   Dark visual presets.
//
// The two keep separate scenes and cameras and share the renderer, so the
// map modal opening over a selected building leaves it intact.
class MapView {
 public:
  // Requires a current GL context.
  bool Init();
  void Destroy();

  void Open(uint32_t seed, const std::string& kind);
  void Close() { game_.reset(); }
  bool IsOpen() const { return game_ != nullptr; }

  void Pan(float dxPixels, float dyPixels);
  void Rotate(float dxPixels, float dyPixels);
  void Zoom(float wheelTicks);

  void Render(float dt, int width, int height);

  // Building items. ShowBuilding builds the showcase of `variant` (index
  // into BuildingVariantSeeds(kind); 0 = the default pick, which needs no
  // variant scan) on first use and resets the framing to a three-quarter
  // front view. The last kMaxCachedBuildings showcases stay cached.
  void ShowBuilding(tactics::BuildingKind kind, int variant = 0);
  void RotateBuilding(float dxPixels, float dyPixels);
  void ZoomBuilding(float wheelTicks);
  // `t` / `duration`: loop time and length; the camera makes one full turn
  // per loop around the building.
  void RenderBuilding(double t, double duration, float dt, int width, int height);
  // One frame of the selected building under the game's `preset`, from the
  // initial framing: drag, zoom and the turntable don't apply.
  void RenderBuildingStill(gfx::VisualPreset preset, int width, int height);

 private:
  gfx::SceneRenderer renderer_;
  gfx::OrbitCamera camera_;
  std::unique_ptr<tactics::GameLogic> game_;

  static constexpr size_t kMaxCachedBuildings = 8;
  struct Building {
    tactics::BuildingKind kind = tactics::BuildingKind::Residential;
    int variant = 0;
    std::unique_ptr<tactics::GameLogic> game;
    glm::vec3 focus{0.0f};
    float frontYaw = 0.0f;
    float distance = 0.0f;
  };
  std::list<Building> buildings_;  // Most recently shown first.
  const Building* building_ = nullptr;
  gfx::OrbitCamera buildingCamera_;
  float buildingYaw_ = 0.0f;  // User drag on top of the turntable.
};

}  // namespace gallery
