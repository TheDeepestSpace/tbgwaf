#pragma once

// Plan-mode draggable next-position marker (issue #392): pure, headless
// helpers for the touch/mouse interaction around the move selector. The
// marker itself is the game's move hover preview; this only decides where a
// press lands (handle vs camera pan), where the dragged marker sits relative
// to the finger, and when to edge-pan the camera.

#include <algorithm>
#include <cmath>

#include <glm/glm.hpp>

#include "gfx/Camera.h"

namespace tactics::ui {

// Drag handle hit radius in pixels: a >= 44px square target per touch
// guidelines (radius 22 would be exactly 44px across; use a bit more).
constexpr float kMarkerHandleHitRadiusPx = 26.0f;
// While dragging, the marker sits this many pixels above the pointer so the
// finger never hides it (fat-finger offset).
constexpr float kMarkerDragOffsetPx = 56.0f;
// Dragging within this distance of a pane edge pans the camera.
constexpr float kMarkerEdgePanZonePx = 48.0f;
// Camera pan speed at the very edge, in Pan() units per second.
constexpr float kMarkerEdgePanSpeed = 0.9f;

// Projects a world point into pane pixels (origin top-left of the pane).
// False when the point is behind the camera.
inline bool WorldToPane(const gfx::OrbitCamera& camera, const glm::vec3& world, float paneWidth,
                        float paneHeight, glm::vec2* out) {
  if (paneWidth <= 0.0f || paneHeight <= 0.0f) return false;
  const glm::vec4 clip = camera.ProjectionMatrix(paneWidth / paneHeight) *
                         camera.ViewMatrix() * glm::vec4(world, 1.0f);
  if (clip.w <= 1e-5f) return false;
  const glm::vec2 ndc(clip.x / clip.w, clip.y / clip.w);
  *out = glm::vec2((ndc.x * 0.5f + 0.5f) * paneWidth, (0.5f - ndc.y * 0.5f) * paneHeight);
  return true;
}

// True when a press at `press` (pane pixels) starts a drag of a marker whose
// handle is drawn at `handle`. Anything else pans the camera.
inline bool HitsMarkerHandle(const glm::vec2& press, const glm::vec2& handle) {
  return glm::length(press - handle) <= kMarkerHandleHitRadiusPx;
}

// Screen point the marker's ray should go through for a pointer at `pointer`
// while dragging: shifted up by the fat-finger offset.
inline glm::vec2 DragAimPoint(const glm::vec2& pointer) {
  return glm::vec2(pointer.x, pointer.y - kMarkerDragOffsetPx);
}

// Edge-pan velocity (right, forward) in Pan() units per second for a pointer
// at `pointer` inside a pane of the given size: zero away from the edges,
// ramping to kMarkerEdgePanSpeed at the edge. Screen-up pans forward.
inline glm::vec2 EdgePanVelocity(const glm::vec2& pointer, float paneWidth, float paneHeight) {
  auto axis = [](float pos, float size) {
    const float lo = (kMarkerEdgePanZonePx - pos) / kMarkerEdgePanZonePx;
    const float hi = (pos - (size - kMarkerEdgePanZonePx)) / kMarkerEdgePanZonePx;
    return std::clamp(hi, 0.0f, 1.0f) - std::clamp(lo, 0.0f, 1.0f);
  };
  const float x = axis(pointer.x, paneWidth);
  const float y = axis(pointer.y, paneHeight);
  return glm::vec2(x * kMarkerEdgePanSpeed, -y * kMarkerEdgePanSpeed);
}

// Sensible auto-placed default for the next position: straight ahead of the
// chain end along `facingYaw` (the game's yaw convention: atan2(z, x)), at
// half the move budget (capped), before legality/ground snapping.
inline glm::vec3 DefaultMarkerPoint(const glm::vec3& chainEnd, float facingYaw, float budget) {
  const float dist = std::clamp(budget * 0.5f, 1.0f, 8.0f);
  return chainEnd + glm::vec3(std::cos(facingYaw), 0.0f, std::sin(facingYaw)) * dist;
}

}  // namespace tactics::ui
