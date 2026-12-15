#pragma once

#include <glm/glm.hpp>

namespace gfx {

struct Ray {
  glm::vec3 origin{0.0f};
  glm::vec3 direction{0.0f, 0.0f, -1.0f};
};

// Bird's-eye orbit camera: rotates and zooms around a fixed ground-plane
// focus point, and pans that focus point across the ground plane.
class OrbitCamera {
 public:
  void Rotate(float deltaYawRadians, float deltaPitchRadians);
  // Adjusts the zoom *target*; Update() glides the actual distance toward it.
  void Zoom(float deltaDistance);
  // Advances zoom smoothing by dt seconds (frame-rate independent).
  void Update(float dt);
  // Snaps zoom (no glide) to the distance at which a square ground area of
  // the given half-extent fits the view, even in a narrow split-screen pane.
  void FitToExtent(float halfExtent);
  // Starts an eased move that centers on `focusPoint`, tilts to the steepest
  // allowed pitch, and zooms so a square ground area of the given half-extent
  // fits the view. Any manual Pan()/Rotate() cancels the target/pitch glide.
  void FocusOn(const glm::vec3& focusPoint, float halfExtent);
  // Keeps the view near a map of the given half-extent so the surroundings
  // (hazy neighbor maps) can never be reached: Update() eases a panned-away
  // target back inside kPanMargin * halfExtent. Zoom-out stays at kMaxDistance.
  // 0 (the default) removes the pan limit.
  void SetMapBounds(float halfExtent);
  float MaxDistance() const { return maxDistance_; }
  float Yaw() const { return yaw_; }
  float Pitch() const { return pitch_; }
  float TargetDistance() const { return targetDistance_; }

  // Moves `target` along the ground-projected right/forward axes (derived
  // from yaw only, so pitch never tilts the pan plane). Deltas are scaled by
  // the orbit distance so pan speed feels consistent across zoom levels.
  void Pan(float deltaRight, float deltaForward);

  // Keeps the orbit focus point inside the playable square
  // [-halfExtent, halfExtent]^2 and, when `radius` > 0, inside the playable
  // disc of that radius (a focus glide aimed outside is pulled back in).
  void ClampTarget(float halfExtent, float radius = 0.0f);

  glm::vec3 Position() const;
  glm::mat4 ViewMatrix() const;
  glm::mat4 ProjectionMatrix(float aspectRatio) const;

  // Unprojects a screen-space point (pixels, origin top-left) into a world
  // ray from the camera through that pixel.
  Ray ScreenPointToRay(float screenX, float screenY, float screenWidth, float screenHeight) const;

  // Intersects a ray with the y=0 ground plane. Returns false if the ray is
  // parallel to the plane or points away from it.
  static bool IntersectGroundPlane(const Ray& ray, glm::vec3* outPoint);

  glm::vec3 target{0.0f, 0.0f, 0.0f};

 private:
  float yaw_ = -0.9f;                    // Radians around Y.
  float pitch_ = 0.9599f;                // ~55 degrees above horizon.
  float distance_ = 18.0f;
  float targetDistance_ = 18.0f;
  float panLimit_ = 0.0f;  // Max |target.x|, |target.z|; 0 = unlimited.
  float maxDistance_ = kMaxDistance;
  bool focusing_ = false;
  glm::vec3 focusTarget_{0.0f};
  float focusPitch_ = 0.9599f;
  static constexpr float kMinPitch = 0.0349f;   // ~2 degrees.
  static constexpr float kMaxPitch = 1.4835f;   // ~85 degrees.
  static constexpr float kMinDistance = 3.0f;
  static constexpr float kMaxDistance = 260.0f;
  static constexpr float kPanMargin = 1.15f;   // Of the map half-extent.
  static constexpr float kNearPlane = 0.5f;   // Minimum near plane.
  static constexpr float kFarPlane = 400.0f;  // Minimum far plane.
  static constexpr float kZoomDampingRate = 24.0f;  // 1/s; higher = snappier.
};

}  // namespace gfx
