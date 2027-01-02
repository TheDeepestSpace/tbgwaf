#pragma once

// Layout and camera of the Squad screen's 3D preview, kept free of GL so a
// headless test can pin the on-screen order to the dropdown order.

#include <glm/glm.hpp>

#include "game/BuilderScene.h"
#include "game/Squad.h"
#include "gfx/Camera.h"

namespace tactics::ui {

inline constexpr int kSquadPreviewWidth = 720;
inline constexpr int kSquadPreviewHeight = 270;

// Three green figures on a flat plane, standing still and facing the camera.
// Unit i is squad figure i; figure 0 is leftmost on screen, like its dropdown.
inline Scene SquadPreviewScene(const Squad& squad) {
  BuilderScene bs;
  bs.name = "squad";
  for (int i = 0; i < kSquadSize; ++i) {
    // The camera looks down -X, so screen-left is +Z. Yaw 0 (+X) faces it.
    bs.figures.push_back(
        {Team::Blue, squad.figures[i].weapon, 0.0f, (1 - i) * 3.0f, 0.0f, /*hasYaw=*/true});
  }
  Scene scene = BuildScene(bs);
  for (Unit& unit : scene.units) unit.bodyColorOverride = glm::vec4(0.25f, 0.75f, 0.35f, 1.0f);
  return scene;
}

inline gfx::OrbitCamera SquadPreviewCamera() {
  gfx::OrbitCamera camera;
  camera.target = glm::vec3(0.0f, 0.5f, 0.0f);
  camera.Rotate(0.9f, -0.5f);  // Square on to the row, low enough to see the guns.
  camera.FitToExtent(2.6f);
  camera.Update(1.0e3f);
  return camera;
}

}  // namespace tactics::ui
