// Headless tests for OrbitCamera::FocusOn (double-click focus). glm only; no
// SDL/GL dependency.

#include <cmath>
#include <cstdio>

#include "gfx/AimGizmo.h"
#include "gfx/Camera.h"
#include "gfx/Diorama.h"
#include "gfx/RotationDome.h"
#include "ui/SquadPreview.h"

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

void TestDioramaBlur() {
  gfx::DioramaSettings settings;
  settings.focusOffset = 3.0f;
  settings.bandWidth = 4.0f;
  settings.maxBlurPx = 8.0f;
  const auto blur = gfx::MakeDioramaBlur(18.0f, settings);
  CHECK(blur.Radius(21.0f) == 0.0f);
  CHECK(blur.Radius(19.0f) == 0.0f);
  CHECK(blur.Radius(23.0f) == 0.0f);
  CHECK(blur.Radius(18.0f) > 0.0f);
  CHECK(blur.Radius(18.0f) == blur.Radius(24.0f));
  CHECK(blur.Radius(25.0f) > blur.Radius(24.0f));
  CHECK(blur.Radius(25.0f) < settings.maxBlurPx);
  CHECK(blur.Radius(400.0f) == settings.maxBlurPx);
  CHECK(gfx::MakeDioramaBlur(260.0f, settings).Radius(0.5f) == settings.maxBlurPx);
  const float close = gfx::MakeDioramaBlur(3.0f, settings).Radius(400.0f);
  CHECK(close > 0.0f && close < settings.maxBlurPx);

  settings.screenBand = true;
  const auto screen = gfx::MakeDioramaBlur(18.0f, settings);
  CHECK(screen.Radius(0.5f) == 0.0f);
  CHECK(screen.Radius(0.0f) == settings.maxBlurPx);
  CHECK(screen.Radius(1.0f) == settings.maxBlurPx);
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

// The Squad preview reads left to right in the dropdowns' order (figure 1
// leftmost), with every figure facing the viewer.
void TestSquadPreviewMatchesListOrder() {
  tactics::Squad squad;
  squad.figures[0].weapon = tactics::WeaponType::SniperRifle;
  squad.figures[1].weapon = tactics::WeaponType::AssaultRifle;
  squad.figures[2].weapon = tactics::WeaponType::DesertEagle;
  const tactics::Scene scene = tactics::ui::SquadPreviewScene(squad);
  const gfx::OrbitCamera camera = tactics::ui::SquadPreviewCamera();
  const float aspect = static_cast<float>(tactics::ui::kSquadPreviewWidth) /
                       static_cast<float>(tactics::ui::kSquadPreviewHeight);
  const glm::mat4 viewProjection = camera.ProjectionMatrix(aspect) * camera.ViewMatrix();
  CHECK(scene.units.size() == static_cast<size_t>(tactics::kSquadSize));
  float previousX = -1.0f;  // Left edge in NDC.
  for (size_t i = 0; i < scene.units.size(); ++i) {
    const tactics::Unit& unit = scene.units[i];
    CHECK(unit.weapon == squad.figures[i].weapon);
    const glm::vec4 clip = viewProjection * glm::vec4(unit.position, 1.0f);
    const float x = clip.x / clip.w;
    CHECK(x > previousX && x < 1.0f);
    previousX = x;
    const glm::vec3 toCamera = camera.Position() - unit.position;
    const glm::vec3 facing(std::cos(unit.facingYaw), 0.0f, std::sin(unit.facingYaw));
    CHECK(glm::dot(facing, toCamera) > 0.0f);
    CHECK(unit.facingYaw == scene.units[0].facingYaw);
  }
}

}  // namespace

int main() {
  TestSquadPreviewMatchesListOrder();
  TestDioramaBlur();
  TestDomeProjection();
  TestAimGizmo();
  TestFocusOnEasesToPointAndZoom();
  TestClampTargetKeepsFocusOnMap();
  TestPanCancelsFocusGlide();
  TestRotateCancelsFocusGlide();
  if (g_failures == 0) {
    std::printf("All camera tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
