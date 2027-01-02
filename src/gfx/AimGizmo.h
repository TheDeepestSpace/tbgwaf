#pragma once

// Math for the attack-position aim gizmo (issue #370): two angled slider
// arcs floating in front of a planned-move ghost leaning at a window sill or
// deck railing -- a left/right arc and an up/down arc crossing at the
// planned aim direction. The player drags the intersection handle to steer
// both axes at once; each arc shows how far that axis can still travel.
// Header-only and glm-only (plus constexpr game constants) so it is
// unit-testable without SDL/GL.

#include <cmath>

#include <glm/glm.hpp>

#include "game/Cover.h"  // kAttackArc, kAttackLeanForward.
#include "game/Types.h"  // kAttackPitchArc, kEyeHeight.

namespace gfx {

// Radius of the aim sphere around the leaning eye. The eye sits at most
// kAttackProbeDistance + a wall's thickness (~0.5) inside the outer wall
// face, so this floats the crosshair a bit outside the window frame.
constexpr float kAimGizmoRadius = 1.75f;
// World-space slack around the intersection handle for grabbing it.
constexpr float kAimGizmoGrabRadius = 0.4f;

// Unit aim direction for (yaw, pitch); pitch > 0 looks up.
inline glm::vec3 AimGizmoDirection(float yaw, float pitch) {
  return glm::vec3(std::cos(pitch) * std::cos(yaw), std::sin(pitch),
                   std::cos(pitch) * std::sin(yaw));
}

// Centre of the aim sphere: the level leaned eye above `feet`. Anchored to
// the obstacle normal (not the current facing or pitch) so the arcs hold
// still while the intersection is dragged along them.
inline glm::vec3 AimGizmoCenter(const glm::vec3& feet, float normalYaw) {
  return feet + AimGizmoDirection(normalYaw, 0.0f) * tactics::kAttackLeanForward +
         glm::vec3(0.0f, tactics::constants::kEyeHeight, 0.0f);
}

// World position of the two arcs' intersection: the draggable handle.
inline glm::vec3 AimGizmoHandle(const glm::vec3& center, float yaw, float pitch) {
  return center + AimGizmoDirection(yaw, pitch) * kAimGizmoRadius;
}

// Distance from the ray (origin, direction) to `p`; points behind the origin
// measure to the origin itself, so a sphere behind the camera never grabs.
inline float RayPointDistance(const glm::vec3& origin, const glm::vec3& direction,
                              const glm::vec3& p) {
  const glm::vec3 d = glm::normalize(direction);
  const float t = glm::dot(p - origin, d);
  return glm::length(p - (origin + d * glm::max(t, 0.0f)));
}

// Cursor ray -> clamped (yaw, pitch) on the gizmo sphere. A hitting ray
// crosses the sphere twice, and the handle's cap around `normalYaw` faces
// the camera from in front of the figure but is the sphere's *far* side from
// behind it (issue #584), so the near crossing alone lands ~180 degrees off
// and snaps to the stops. With `current` (the handle's present world (yaw,
// pitch)) take the crossing nearest it, so the drag follows the branch under
// the cursor from any angle -- including side-on and top-down views, where
// the ray can cross the cap twice. Without it, take the crossing on the cap
// (past the rim, the nearer to it; the near one on ties). A ray missing the
// sphere maps to the sphere point nearest the ray, so the handle tracks the
// cursor past the silhouette instead of snapping. Both axes clamp to their
// arcs around `normalYaw` / level, same limits the game's setters enforce.
// False when the sphere is behind the ray.
inline bool AimGizmoDrag(const glm::vec3& origin, const glm::vec3& direction,
                         const glm::vec3& center, float normalYaw, float* yaw, float* pitch,
                         const glm::vec2* current = nullptr) {
  using tactics::kAttackArc;
  using tactics::constants::kAttackPitchArc;
  constexpr float kTwoPi = 6.28318530717958647692f;
  const glm::vec3 d = glm::normalize(direction);
  const float tMid = glm::dot(center - origin, d);
  if (tMid <= 0.0f) return false;
  const glm::vec3 mid = origin + d * tMid;
  const float h2 = kAimGizmoRadius * kAimGizmoRadius - glm::dot(mid - center, mid - center);
  glm::vec3 a = glm::normalize(mid - center);
  if (h2 > 0.0f) {
    const float h = std::sqrt(h2);
    const glm::vec3 nearDir = glm::normalize(origin + d * (tMid - h) - center);
    const glm::vec3 farDir = glm::normalize(origin + d * (tMid + h) - center);
    bool takeFar = false;
    if (current) {
      const glm::vec3 want = AimGizmoDirection(current->x, current->y);
      takeFar = glm::dot(farDir, want) > glm::dot(nearDir, want);
    } else {
      // How far (radians, summed over both axes) a direction lies past the arcs.
      const auto excess = [&](const glm::vec3& v) {
        const float off = std::remainder(std::atan2(v.z, v.x) - normalYaw, kTwoPi);
        const float p = std::asin(glm::clamp(v.y, -1.0f, 1.0f));
        return glm::max(std::fabs(off) - kAttackArc, 0.0f) +
               glm::max(std::fabs(p) - kAttackPitchArc, 0.0f);
      };
      takeFar = excess(farDir) < excess(nearDir) - 1e-4f;
    }
    a = takeFar ? farDir : nearDir;
  }
  *pitch = glm::clamp(std::asin(glm::clamp(a.y, -1.0f, 1.0f)), -kAttackPitchArc, kAttackPitchArc);
  const float offset = std::remainder(std::atan2(a.z, a.x) - normalYaw, kTwoPi);
  *yaw = normalYaw + glm::clamp(offset, -kAttackArc, kAttackArc);
  return true;
}

}  // namespace gfx
