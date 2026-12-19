// Headless tests for OrbitCamera::FocusOn (double-click focus). glm only; no
// SDL/GL dependency.

#include <cmath>
#include <cstdio>

#include "gfx/AimGizmo.h"
#include "gfx/Camera.h"
#include "gfx/RotationDome.h"

namespace {

int g_failures = 0;

#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures; \
    } \
  } while (0)

void Settle(gfx::OrbitCamera& cam) {
  for (int i = 0; i < 600; ++i) cam.Update(1.0f / 60.0f);
}

void TestFocusOnEasesToPointAndZoom() {
  gfx::OrbitCamera cam;
  cam.FocusOn(glm::vec3(5.0f, 3.0f, -4.0f), 4.0f);
  // Eased, not snapped.
  cam.Update(1.0f / 60.0f);
  CHECK(std::fabs(cam.target.x - 5.0f) > 0.01f);
  Settle(cam);
  CHECK(std::fabs(cam.target.x - 5.0f) < 0.02f);
  CHECK(std::fabs(cam.target.y) < 1e-6f);  // Projected to the ground.
  CHECK(std::fabs(cam.target.z + 4.0f) < 0.02f);
  CHECK(std::fabs(cam.TargetDistance() - 9.6f) < 1e-4f);
}

void TestClampTargetKeepsFocusOnMap() {
  gfx::OrbitCamera cam;
  cam.target = glm::vec3(500.0f, 0.0f, -500.0f);
  cam.ClampTarget(144.0f);
  CHECK(cam.target.x == 144.0f && cam.target.z == -144.0f);
  cam.FocusOn(glm::vec3(900.0f, 0.0f, 0.0f), 4.0f);
  cam.ClampTarget(144.0f);
  Settle(cam);
  cam.ClampTarget(144.0f);
  CHECK(cam.target.x <= 144.0f + 1e-3f);
}

void TestPanCancelsFocusGlide() {
  gfx::OrbitCamera cam;
  cam.FocusOn(glm::vec3(10.0f, 0.0f, 10.0f), 4.0f);
  cam.Update(1.0f / 60.0f);
  cam.Pan(0.0f, 0.0f);
  const glm::vec3 held = cam.target;
  Settle(cam);
  CHECK(glm::length(cam.target - held) < 1e-6f);
}

void TestRotateCancelsFocusGlide() {
  gfx::OrbitCamera cam;
  cam.FocusOn(glm::vec3(10.0f, 0.0f, 10.0f), 4.0f);
  cam.Update(1.0f / 60.0f);
  cam.Rotate(0.0f, 0.0f);
  const glm::vec3 held = cam.target;
  Settle(cam);
  CHECK(glm::length(cam.target - held) < 1e-6f);
}

void TestFocusOrbitAndReturn() {
  gfx::OrbitCamera cam;
  cam.FitToExtent(20.0f);
  const glm::vec3 t0 = cam.target;
  const float d0 = cam.TargetDistance(), yaw0 = cam.Yaw(), pitch0 = cam.Pitch();
  const glm::vec3 pivot(4.0f, 3.0f, -2.0f);
  cam.EnterFocus(pivot);
  CHECK(cam.InFocus());
  cam.Update(0.15f);
  CHECK(cam.Transitioning());  // ~300ms, eased.
  cam.Update(0.2f);
  CHECK(!cam.Transitioning());
  CHECK(glm::length(cam.target - pivot) < 1e-4f);  // Pivot keeps its height.
  // Orbit keeps the pivot fixed and clamps pitch.
  cam.Rotate(0.5f, 10.0f);
  CHECK(cam.Pitch() <= 1.4835f + 1e-5f);
  cam.Rotate(0.0f, -100.0f);
  CHECK(cam.Pitch() >= 0.1745f - 1e-5f);
  CHECK(glm::length(cam.target - pivot) < 1e-6f);
  // Pan ignored; zoom clamps at the focus min distance and keeps the pivot.
  cam.Pan(1.0f, 1.0f);
  CHECK(glm::length(cam.target - pivot) < 1e-6f);
  cam.Zoom(-1000.0f);
  Settle(cam);
  CHECK(std::fabs(cam.Position().y - pivot.y) >= 0.0f);
  CHECK(glm::length(cam.Position() - pivot) >= 2.0f - 1e-3f);
  CHECK(glm::length(cam.target - pivot) < 1e-6f);
  // Return restores the top view.
  cam.ExitFocus();
  CHECK(!cam.InFocus());
  Settle(cam);
  CHECK(glm::length(cam.target - t0) < 1e-4f);
  CHECK(std::fabs(cam.Pitch() - pitch0) < 1e-4f);
  CHECK(std::fabs(std::remainder(cam.Yaw() - yaw0, 6.2831853f)) < 1e-4f);
  CHECK(std::fabs(cam.TargetDistance() - d0) < 1e-3f);
}

// Scenario (PR #393): press F to focus a spot, orbit, press F once to return
// to the top view, frame by frame the way main.cpp drives it. The old app
// loop never cleared its "F pressed" flag, so one press re-toggled focus on
// every following frame: the forever-restarting transition shook the camera,
// swallowed drag input, and made the return re-enter focus immediately.
void TestReturnToTopViewScenario() {
  gfx::OrbitCamera cam;
  gfx::FocusToggle toggle;
  // One app frame: apply any pending toggle, then advance the camera.
  const auto frame = [&](const glm::vec3& pivot, bool allowed = true) {
    const bool toggled = toggle.Apply(cam, pivot, allowed);
    cam.Update(1.0f / 60.0f);
    return toggled;
  };
  cam.FitToExtent(20.0f);
  const glm::vec3 top = cam.target;
  const float d0 = cam.TargetDistance(), yaw0 = cam.Yaw(), pitch0 = cam.Pitch();
  const glm::vec3 pivot(4.0f, 3.0f, -2.0f);

  // Press F: focus starts on that frame and holds across later frames.
  toggle.Press();
  CHECK(frame(pivot));
  CHECK(cam.InFocus());
  for (int i = 0; i < 120; ++i) CHECK(!frame(pivot));
  CHECK(cam.InFocus());
  CHECK(glm::length(cam.target - pivot) < 1e-4f);

  // Orbit away so the return transition has real work to do.
  cam.Rotate(1.0f, 0.3f);

  // Press F again: exactly one toggle, and no re-entry on later frames.
  toggle.Press();
  CHECK(frame(pivot));
  CHECK(!cam.InFocus());
  for (int i = 0; i < 120; ++i) CHECK(!frame(pivot));
  CHECK(!cam.InFocus());

  // The return lands back on the saved top view...
  CHECK(glm::length(cam.target - top) < 1e-4f);
  CHECK(std::fabs(cam.Pitch() - pitch0) < 1e-4f);
  CHECK(std::fabs(std::remainder(cam.Yaw() - yaw0, 6.2831853f)) < 1e-4f);
  CHECK(std::fabs(cam.TargetDistance() - d0) < 1e-3f);

  // ...and holds perfectly still frame to frame (no shaking).
  for (int i = 0; i < 60; ++i) {
    const glm::vec3 t = cam.target;
    const float y = cam.Yaw(), p = cam.Pitch();
    const glm::vec3 pos = cam.Position();
    CHECK(!frame(pivot));
    CHECK(glm::length(cam.target - t) < 1e-6f);
    CHECK(std::fabs(cam.Yaw() - y) < 1e-6f);
    CHECK(std::fabs(cam.Pitch() - p) < 1e-6f);
    CHECK(glm::length(cam.Position() - pos) < 1e-6f);
  }

  // A press outside gameplay (menu, builder) is dropped, not queued.
  toggle.Press();
  CHECK(!frame(pivot, /*allowed=*/false));
  CHECK(!frame(pivot));
  CHECK(!cam.InFocus());
}

void TestDomeProjection() {
  gfx::OrbitCamera cam;
  const float y = cam.Yaw(), p = cam.Pitch();
  // Camera direction matches OrbitCamera::Position().
  const glm::vec3 d = gfx::DomeDirection(y, p);
  CHECK(glm::length(d * 18.0f - (cam.Position() - cam.target)) < 1e-4f);
  // The point toward the camera projects to the center and faces the viewer.
  CHECK(glm::length(gfx::DomeProject(d, y, p) - glm::vec2(0.0f)) < 1e-5f);
  CHECK(gfx::DomeDepth(d, y, p) > 0.99f);
  CHECK(gfx::DomeDepth(-d, y, p) < -0.99f);
  // Projection matches the real camera's screen axes: world up is screen up.
  CHECK(gfx::DomeProject(glm::vec3(0, 1, 0), y, p).y < 0.0f);
  // Everything on the unit sphere stays within the unit disc.
  CHECK(glm::length(gfx::DomeProject(glm::vec3(0.6f, 0.0f, -0.8f), y, p)) <= 1.0001f);
  // Dragging right yaws the camera the same way as map drag-rotate.
  const glm::vec2 da = gfx::DomeDragDelta(glm::vec2(10.0f, -4.0f), 0.005f);
  CHECK(std::fabs(da.x - (-10.0f * 0.005f)) < 1e-6f);
  CHECK(std::fabs(da.y - (-4.0f * 0.005f)) < 1e-6f);
  // Pitch stays clamped no matter how far the drag pushes.
  cam.Rotate(0.0f, 10.0f);
  CHECK(cam.Pitch() <= 1.4835f + 1e-6f);
  cam.Rotate(0.0f, -10.0f);
  CHECK(cam.Pitch() >= 0.0349f - 1e-6f);
}

void TestAimGizmo() {
  using tactics::constants::kAttackPitchArc;
  using tactics::kAttackArc;
  // Sphere centre: the level leaned eye, anchored to the obstacle normal.
  const glm::vec3 feet(2.0f, 1.0f, -3.0f);
  const float normalYaw = 0.0f;  // Facing +X into the sill.
  const glm::vec3 center = gfx::AimGizmoCenter(feet, normalYaw);
  CHECK(glm::length(center - (feet + glm::vec3(tactics::kAttackLeanForward,
                                               tactics::constants::kEyeHeight, 0.0f))) < 1e-5f);
  // The handle sits on the aim sphere, above centre height when pitched up.
  const glm::vec3 handle = gfx::AimGizmoHandle(center, 0.3f, 0.2f);
  CHECK(std::fabs(glm::length(handle - center) - gfx::kAimGizmoRadius) < 1e-5f);
  CHECK(handle.y > center.y);
  // Ray-to-point distance: perpendicular miss distance; behind the origin
  // measures to the origin (so a handle behind the camera never grabs).
  CHECK(std::fabs(gfx::RayPointDistance(glm::vec3(0.0f), glm::vec3(1.0f, 0.0f, 0.0f),
                                        glm::vec3(5.0f, 2.0f, 0.0f)) - 2.0f) < 1e-5f);
  CHECK(std::fabs(gfx::RayPointDistance(glm::vec3(0.0f), glm::vec3(1.0f, 0.0f, 0.0f),
                                        glm::vec3(-3.0f, 4.0f, 0.0f)) - 5.0f) < 1e-5f);
  // A ray shot straight at the handle recovers its (yaw, pitch).
  float yaw = 0.0f, pitch = 0.0f;
  const glm::vec3 eye = center + glm::vec3(8.0f, 2.0f, 5.0f);
  CHECK(gfx::AimGizmoDrag(eye, glm::normalize(handle - eye), center, normalYaw, &yaw, &pitch));
  CHECK(std::fabs(yaw - 0.3f) < 1e-3f);
  CHECK(std::fabs(pitch - 0.2f) < 1e-3f);
  // Both axes clamp to their arcs: aim far past the right/down stops.
  const glm::vec3 wide = center + gfx::AimGizmoDirection(normalYaw + 1.2f, -1.0f) * 10.0f;
  CHECK(gfx::AimGizmoDrag(eye, glm::normalize(wide - eye), center, normalYaw, &yaw, &pitch));
  CHECK(yaw <= normalYaw + kAttackArc + 1e-4f);
  CHECK(pitch >= -kAttackPitchArc - 1e-4f);
  CHECK(std::fabs(pitch + kAttackPitchArc) < 0.2f);  // Pinned near the down stop.
  // A ray missing the sphere maps to the nearest rim point instead of dying.
  const glm::vec3 grazing = center + glm::vec3(0.0f, 3.0f * gfx::kAimGizmoRadius, 0.0f);
  CHECK(gfx::AimGizmoDrag(eye, glm::normalize(grazing - eye), center, normalYaw, &yaw, &pitch));
  CHECK(std::fabs(pitch - kAttackPitchArc) < 1e-4f);  // Clamped to straight-up stop.
  // Sphere behind the ray: no drag.
  CHECK(!gfx::AimGizmoDrag(eye, glm::normalize(eye - center), center, normalYaw, &yaw, &pitch));
}

}  // namespace

int main() {
  TestDomeProjection();
  TestAimGizmo();
  TestFocusOnEasesToPointAndZoom();
  TestClampTargetKeepsFocusOnMap();
  TestPanCancelsFocusGlide();
  TestRotateCancelsFocusGlide();
  TestFocusOrbitAndReturn();
  TestReturnToTopViewScenario();
  if (g_failures == 0) {
    std::printf("All camera tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
