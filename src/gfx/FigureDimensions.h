#pragma once

// Shared by the procedural pose and skin. Unit id phases the idle cycle,
// but all units currently have the same dimensions.
namespace gfx::figure {
constexpr float kUpperLegLength = 0.22f;
constexpr float kLowerLegLength = 0.22f;
constexpr float kLegRadius = 0.14f;
constexpr float kLegSideOffset = 0.16f;
constexpr float kHipHeight = 0.42f;
constexpr float kTorsoHeight = 0.57f;
constexpr float kTorsoWidth = 0.62f;  // Side to side (Z).
constexpr float kTorsoDepth = 0.46f;  // Front to back (X).
// Keep the head centered where the old ellipsoid was, but use its smaller
// front-to-back radius on every axis so the head is a true sphere.
constexpr float kHeadCenterHeight = 1.375f;
constexpr float kHeadRadius = 0.72f * 0.5f;
constexpr float kShoulderHeight = 0.93f;
constexpr float kUpperArmLength = 0.26f;
constexpr float kLowerArmLength = 0.23f;
constexpr float kArmRadius = 0.11f;
constexpr float kArmSideOffset = kTorsoWidth * 0.48f;
}  // namespace gfx::figure
