// Headless tests for OrbitCamera::FocusOn (double-click focus). glm only; no
// SDL/GL dependency.

#include <cmath>
#include <cstdio>
#include <vector>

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

// Issue #584: the handle tracks the cursor from any camera angle. From behind
// the figure the handle's cap is the far side of the aim sphere, so the near
// ray crossing used to land ~180 degrees off and snap both axes to their
// limits.
void TestAimGizmoDragFromAnyAngle() {
  using tactics::constants::kAttackPitchArc;
  using tactics::kAttackArc;
  const float normalYaw = 0.7f;
  const glm::vec3 center = gfx::AimGizmoCenter(glm::vec3(3.0f, 5.25f, -2.0f), normalYaw);
  const glm::vec3 n = gfx::AimGizmoDirection(normalYaw, 0.0f);
  const glm::vec3 side(-n.z, 0.0f, n.x);
  const glm::vec3 up(0.0f, 1.0f, 0.0f);
  struct View {
    const char* name;
    glm::vec3 offset;
  };

  // 1) Sweep the handle across its arcs with the cursor ray aimed straight at
  // it: every step recovers that aim, and a ~0.1 degree cursor nudge moves
  // the aim only a little. Views that see the cap face-on enough for the
  // cursor to pin one aim (not the edge-on ones below).
  const View faceViews[] = {
      {"front", n * 10.0f + up * 3.0f},
      {"behind", -n * 10.0f + up * 3.0f},
      {"behind level", -n * 9.0f},
      {"behind above", -n * 7.0f + up * 8.0f},
      {"front left", n * 8.0f + side * 5.0f + up * 2.0f},
      {"behind right", -n * 8.0f - side * 5.0f + up * 2.0f},
  };
  const float limit = 0.95f;  // Stay inside the arcs so limits never clamp.
  const auto target = [&](int i, int j, float* yawT, float* pitchT) {
    const int jj = (i % 2 == 0) ? j : 20 - j;  // Serpentine: small steps.
    *yawT = normalYaw + kAttackArc * limit * (i / 10.0f - 1.0f);
    *pitchT = kAttackPitchArc * limit * (jj / 10.0f - 1.0f);
  };
  for (const View& view : faceViews) {
    const glm::vec3 eye = center + view.offset;
    float yaw = 0.0f, pitch = 0.0f;
    target(0, 0, &yaw, &pitch);
    glm::vec2 current(yaw, pitch);  // The drag starts on the handle.
    int bad = 0, jumps = 0;
    for (int i = 0; i <= 20; ++i) {
      for (int j = 0; j <= 20; ++j) {
        float yawT = 0.0f, pitchT = 0.0f;
        target(i, j, &yawT, &pitchT);
        const glm::vec3 handle = gfx::AimGizmoHandle(center, yawT, pitchT);
        // The grab test (main.cpp) is pure ray math: nothing in front of the
        // handle blocks it from behind.
        if (gfx::RayPointDistance(eye, handle - eye, handle) > 1e-3f) ++bad;
        if (!gfx::AimGizmoDrag(eye, handle - eye, center, normalYaw, &yaw, &pitch, &current)) {
          ++bad;
          continue;
        }
        if (std::fabs(yaw - yawT) > 2e-3f || std::fabs(pitch - pitchT) > 2e-3f) ++bad;
        const glm::vec3 d = glm::normalize(handle - eye);
        const glm::vec3 right = glm::normalize(glm::cross(d, up));
        float nudgedYaw = 0.0f, nudgedPitch = 0.0f;
        gfx::AimGizmoDrag(eye, d + right * 0.002f, center, normalYaw, &nudgedYaw, &nudgedPitch,
                          &current);
        if (std::fabs(nudgedYaw - yaw) > 0.1f || std::fabs(nudgedPitch - pitch) > 0.1f) ++jumps;
        current = glm::vec2(yaw, pitch);
      }
    }
    if (bad || jumps) std::printf("  view %s: %d mistracked, %d jumps\n", view.name, bad, jumps);
    CHECK(bad == 0);
    CHECK(jumps == 0);
  }

  // 2) From every view, edge-on ones included (the cap seen side-on, or from
  // straight above, where the ray can cross it twice), grab the handle at the
  // normal and sweep the cursor over the arcs' screen footprint plus a
  // margin past the stops: the aim always stays within the arcs, and
  // consecutive small cursor moves never jump it -- edge-on, where the arcs
  // are squashed to a sliver and a pixel spans a lot of arc, never from one
  // stop to the other.
  const struct {
    View view;
    float maxStep;
  } sweeps[] = {
      {{"front", n * 10.0f + up * 3.0f}, 0.2f},
      {{"behind", -n * 10.0f + up * 3.0f}, 0.2f},
      {{"behind above", -n * 7.0f + up * 8.0f}, 0.2f},
      {{"front left", n * 8.0f + side * 5.0f + up * 2.0f}, 0.2f},
      {{"behind right", -n * 8.0f - side * 5.0f + up * 2.0f}, 0.2f},
      {{"left", side * 10.0f + up * 2.0f}, kAttackArc},
      {{"right", -side * 10.0f + up * 2.0f}, kAttackArc},
      {{"above", up * 12.0f - n * 0.5f}, kAttackArc},
  };
  for (const auto& sweep : sweeps) {
    const View& view = sweep.view;
    const glm::vec3 eye = center + view.offset;
    const glm::vec3 fwd = glm::normalize(gfx::AimGizmoHandle(center, normalYaw, 0.0f) - eye);
    const glm::vec3 right = glm::normalize(glm::cross(fwd, std::fabs(fwd.y) > 0.9f ? n : up));
    const glm::vec3 camUp = glm::cross(right, fwd);
    // Screen half-extent (radians) of the arcs, from their corners, plus half.
    float span = 0.0f;
    for (float sy : {-1.0f, 1.0f}) {
      for (float sp : {-1.0f, 1.0f}) {
        const glm::vec3 corner = glm::normalize(
            gfx::AimGizmoHandle(center, normalYaw + sy * kAttackArc, sp * kAttackPitchArc) - eye);
        span = glm::max(span, std::atan2(std::fabs(glm::dot(corner, right)), glm::dot(corner, fwd)));
        span = glm::max(span, std::atan2(std::fabs(glm::dot(corner, camUp)), glm::dot(corner, fwd)));
      }
    }
    span *= 1.5f;
    // Cursor path, in (right, up) screen angles: grab at the handle, slide
    // down to the bottom edge, then serpentine out to one side. Run once to
    // each side.
    constexpr int kSteps = 200;
    int jumps = 0, outside = 0;
    for (float sideSign : {1.0f, -1.0f}) {
      std::vector<glm::vec2> path;
      for (int j = 0; j <= kSteps / 2; ++j) path.push_back({0.0f, -span * 2.0f * j / kSteps});
      for (int i = 0; i <= kSteps; ++i) {
        for (int j = 0; j <= kSteps; ++j) {
          const int jj = (i % 2 == 0) ? j : kSteps - j;
          path.push_back({sideSign * span * i / kSteps, span * (2.0f * jj / kSteps - 1.0f)});
        }
      }
      glm::vec2 current(normalYaw, 0.0f);
      for (const glm::vec2& uv : path) {
        float yaw = 0.0f, pitch = 0.0f;
        CHECK(gfx::AimGizmoDrag(eye, fwd + right * std::tan(uv.x) + camUp * std::tan(uv.y), center,
                                normalYaw, &yaw, &pitch, &current));
        if (std::fabs(yaw - normalYaw) > kAttackArc + 1e-4f ||
            std::fabs(pitch) > kAttackPitchArc + 1e-4f) {
          ++outside;
        }
        if (std::fabs(yaw - current.x) > sweep.maxStep ||
            std::fabs(pitch - current.y) > sweep.maxStep) {
          ++jumps;
        }
        current = glm::vec2(yaw, pitch);
      }
    }
    if (jumps || outside) std::printf("  sweep %s: %d jumps, %d outside\n", view.name, jumps, outside);
    CHECK(jumps == 0);
    CHECK(outside == 0);
  }

  // Without a current aim the behind view still finds the
  // front cap rather than the near, back-hemisphere crossing.
  const glm::vec3 behind = center - n * 10.0f + up * 3.0f;
  const glm::vec3 handle = gfx::AimGizmoHandle(center, normalYaw + 0.2f, -0.1f);
  float yaw = 0.0f, pitch = 0.0f;
  CHECK(gfx::AimGizmoDrag(behind, handle - behind, center, normalYaw, &yaw, &pitch));
  CHECK(std::fabs(yaw - (normalYaw + 0.2f)) < 1e-3f);
  CHECK(std::fabs(pitch + 0.1f) < 1e-3f);
  // Past the rim from behind, the aim pins at the nearer stop.
  const glm::vec3 pastRight = gfx::AimGizmoHandle(center, normalYaw + 0.9f, 0.0f);
  CHECK(gfx::AimGizmoDrag(behind, pastRight - behind, center, normalYaw, &yaw, &pitch));
  CHECK(std::fabs(yaw - (normalYaw + kAttackArc)) < 1e-4f);
  CHECK(std::fabs(pitch) < 0.1f);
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
  TestAimGizmoDragFromAnyAngle();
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
