#pragma once

#include <algorithm>

#include <glm/glm.hpp>

namespace tactics {

// The blast response shared by debris chunks (Destruction.cpp) and ragdolled
// figures (gfx/Ragdoll.cpp), so a figure and a chunk at the same spot are
// thrown the same way at comparable speed. Pure functions only.

// 1 at the blast centre, falling linearly to 0 at the radius.
inline float BlastPush(float dist, float radius) {
  return radius > 1e-4f ? std::clamp(1.0f - dist / radius, 0.0f, 1.0f) : 0.0f;
}

// Launch speed along the horizontal "away" direction, and the upward speed,
// of a loose thrown body at the given push (before the bomb's impulse scale).
inline float BlastSpeed(float push) { return 2.0f + 4.5f * push; }
inline float BlastLift(float push) { return 0.6f + 2.2f * push; }

// Launch velocity for horizontal unit direction `away` (XZ in x/z).
inline glm::vec3 BlastVelocity(const glm::vec3& away, float push, float impulse = 1.0f) {
  return glm::vec3(away.x * BlastSpeed(push), BlastLift(push), away.z * BlastSpeed(push)) * impulse;
}

// A blast victim's knockdownAxis is (up x away) with length 1 + push (a
// bullet's is exactly 1), so push round-trips through the replicated axis.
inline float BlastAxisLength(float push) { return 1.0f + std::clamp(push, 0.0f, 1.0f); }
inline float PushFromAxisLength(float len) { return std::clamp(len - 1.0f, 0.0f, 1.0f); }

}  // namespace tactics
