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
  // Focus mode: orbits a fixed pivot (any surface point, not just ground).
  // EnterFocus saves the top-view state and eases (~300ms) to a lower pitch
  // and closer distance around `pivot`; ExitFocus eases back to the saved
  // view. Pan() is ignored while focused; Rotate() orbits with a tighter
  // pitch clamp; Zoom() dollies toward the pivot with a larger min distance.
  void EnterFocus(const glm::vec3& pivot);
  void ExitFocus();
  bool InFocus() const { return inFocus_; }
  const glm::vec3& Pivot() const { return pivot_; }
  // Moves the pivot of an active focus (e.g. focus-cycle / auto-framing).
  void SetPivot(const glm::vec3& pivot);
  bool Transitioning() const { return transitioning_; }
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
  bool focusing_ = false;
  struct View {
    glm::vec3 target{0.0f};
    float yaw = 0.0f, pitch = 0.0f, distance = 0.0f;
  };
  View CurrentView() const { return {target, yaw_, pitch_, distance_}; }
  void BeginTransition(const View& to);
  bool inFocus_ = false;
  bool transitioning_ = false;
  float transitionT_ = 0.0f;
  View from_, to_, saved_;
  glm::vec3 pivot_{0.0f};
  static constexpr float kTransitionSeconds = 0.3f;
  static constexpr float kFocusMinPitch = 0.1745f;  // ~10 degrees.
  static constexpr float kFocusMaxPitch = 1.4835f;
  static constexpr float kFocusPitch = 0.6109f;     // ~35 degrees.
  static constexpr float kFocusMinDistance = 2.0f;
  static constexpr float kFocusDistance = 10.0f;
  glm::vec3 focusTarget_{0.0f};
  float focusPitch_ = 0.9599f;
  static constexpr float kMinPitch = 0.0349f;   // ~2 degrees.
  static constexpr float kMaxPitch = 1.4835f;   // ~85 degrees.
  static constexpr float kMinDistance = 3.0f;
  static constexpr float kMaxDistance = 260.0f;
  static constexpr float kZoomDampingRate = 24.0f;  // 1/s; higher = snappier.
};

// One focus toggle per hotkey press. The event loop records presses with
// Press(); the per-frame handler calls Apply(), which consumes the press
// (dropping it when `allowed` is false, e.g. in menus or the builder) and
// runs at most one EnterFocus/ExitFocus. The consume lives here, not in the
// app loop, so a press can never re-toggle on later frames (a stuck flag
// restarted the transition every frame: camera shake, swallowed drag input,
// and a "return to top view" that instantly re-entered focus).
class FocusToggle {
 public:
  void Press() { pending_ = true; }
  bool Pending() const { return pending_; }
  // Enters focus around `pivot`, or exits back to the saved top view.
  // Returns true when a toggle ran this frame.
  bool Apply(OrbitCamera& camera, const glm::vec3& pivot, bool allowed = true) {
    const bool fire = pending_ && allowed;
    pending_ = false;
    if (!fire) return false;
    if (camera.InFocus()) {
      camera.ExitFocus();
    } else {
      camera.EnterFocus(pivot);
    }
    return true;
  }

 private:
  bool pending_ = false;
};

}  // namespace gfx
