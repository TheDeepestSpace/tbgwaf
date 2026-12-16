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

// Cursor ray -> clamped (yaw, pitch) on the gizmo sphere: the near ray-sphere
// intersection when the ray hits, else the sphere point nearest the ray (so
// the handle tracks the cursor past the rim instead of snapping). Both axes
// clamp to their arcs around `normalYaw` / level, same limits the game's
// setters enforce. False when the sphere is behind the ray.
inline bool AimGizmoDrag(const glm::vec3& origin, const glm::vec3& direction,
                         const glm::vec3& center, float normalYaw, float* yaw, float* pitch) {
  const glm::vec3 d = glm::normalize(direction);
  const float tMid = glm::dot(center - origin, d);
  if (tMid <= 0.0f) return false;
  const glm::vec3 mid = origin + d * tMid;
  const float h2 = kAimGizmoRadius * kAimGizmoRadius - glm::dot(mid - center, mid - center);
  const glm::vec3 p = h2 > 0.0f ? origin + d * (tMid - std::sqrt(h2)) : mid;
  const glm::vec3 a = glm::normalize(p - center);
  *pitch = glm::clamp(std::asin(glm::clamp(a.y, -1.0f, 1.0f)),
                      -tactics::constants::kAttackPitchArc, tactics::constants::kAttackPitchArc);
  constexpr float kTwoPi = 6.28318530717958647692f;
  const float offset = std::remainder(std::atan2(a.z, a.x) - normalYaw, kTwoPi);
  *yaw = normalYaw + glm::clamp(offset, -tactics::kAttackArc, tactics::kAttackArc);
  return true;
}

}  // namespace gfx
