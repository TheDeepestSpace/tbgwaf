#pragma once

#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include "game/GameLogic.h"
#include "gallery/BuildingShowcase.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"

namespace gallery {

// The gallery's views drawn through the game's own SceneRenderer (so
// buildings, facades, street furniture and shadows match the game):
//
// - Map-seed viewer: regenerates a selected map (with its distant city past
//   the playable circle, where the map kind has one), without figures or fog,
//   in greyscale. Camera input mirrors the game: left-drag pans, right-drag
//   rotates, wheel zooms.
// - Building items: one BuildingShowcase per kind, in colour, the camera
//   circling it once per loop; drag turns the orbit, wheel zooms.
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

  // Building items. ShowBuilding builds the kind's showcase on first use
  // (cached after) and resets the framing to a three-quarter front view.
  void ShowBuilding(tactics::BuildingKind kind);
  void RotateBuilding(float dxPixels, float dyPixels);
  void ZoomBuilding(float wheelTicks);
  // `t` / `duration`: loop time and length; the camera makes one full turn
  // per loop around the building.
  void RenderBuilding(double t, double duration, float dt, int width, int height);

 private:
  gfx::SceneRenderer renderer_;
  gfx::OrbitCamera camera_;
  std::unique_ptr<tactics::GameLogic> game_;

  struct Building {
    std::unique_ptr<tactics::GameLogic> game;
    glm::vec3 focus{0.0f};
    float frontYaw = 0.0f;
    float distance = 0.0f;
  };
  std::map<tactics::BuildingKind, Building> buildings_;
  const Building* building_ = nullptr;
  gfx::OrbitCamera buildingCamera_;
  float buildingYaw_ = 0.0f;  // User drag on top of the turntable.
};

}  // namespace gallery
