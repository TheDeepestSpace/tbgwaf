#pragma once

#include <iosfwd>
#include <vector>

#include "game/Types.h"

namespace tactics {

// A step is half a stride (left foot to right foot).
constexpr float kMaxJumpGap = 2.5f * constants::kWalkStrideLength * 0.5f;
constexpr float kMaxClimb = 0.5f * constants::kUnitHeight;
constexpr float kMaxDrop = 2.0f * constants::kUnitHeight;

enum class TraversalKind { None, Window, Climb, Jump, Drop };

struct TraversalLink {
  TraversalKind kind = TraversalKind::None;
  glm::vec3 from{0.0f}, to{0.0f};
  float sill = 0.0f;  // World Y of a window sill.
  bool operator==(const TraversalLink& o) const {
    return kind == o.kind && from == o.from && to == o.to && sill == o.sill;
  }
  float Seconds() const { return kind == TraversalKind::Drop ? 0.5f : 1.0f; }
  glm::vec3 Position(float phase) const;
};

// Move cost of a crossing (from `phase` on): the one price the planner,
// the move boundary and the server's re-check all charge for it. It depends
// on the kind only, so every crossing of a span costs the same.
inline float TraversalCost(const TraversalLink& link, float speed, float phase = 0.0f) {
  return speed * ((1.0f - phase) * link.Seconds());
}

// A contiguous stretch of roof edge over which one crossing stays valid.
// Take-off and landing slide together: every u in [0, 1] is a crossing.
// Window vaults are discrete (both ends coincide).
struct TraversalSpan {
  TraversalKind kind = TraversalKind::None;
  glm::vec3 fromA{0.0f}, fromB{0.0f}, toA{0.0f}, toB{0.0f};
  float sill = 0.0f;
  TraversalLink At(float u) const {
    return {kind, fromA + (fromB - fromA) * u, toA + (toB - toA) * u, sill};
  }
  // The u whose take-off is nearest p (XZ).
  float Closest(glm::vec3 p) const;
  // True if `link` is one of this span's crossings.
  bool Contains(const TraversalLink& link) const;
};

// The phase, including a frozen partial beat, drives both rig and hit box.
struct TraversalState {
  TraversalLink link;
  float phase = 0.0f;
  bool Active() const { return link.kind != TraversalKind::None; }
  float Remaining() const { return Active() ? TraversalCost(link, 1.0f, phase) : 0.0f; }
  float Tuck() const;
};

// Special segment of a resolved move. Non-negative indices are scene
// ziplines. A generated traversal keeps its original endpoints even when
// the first point of a carried path is partway along the arc.
// -1 carries a traversal. -2 is an ordinary stride at half speed, recorded
// with the path so chain duration, overlap sweeps and replay need no scene.
struct PathRide {
  static constexpr int kWade = -2;
  bool Wading() const { return zipline == kWade; }
  int segment = 0;
  int zipline = 0;
  TraversalState traversal;
  bool operator==(const PathRide& o) const {
    return segment == o.segment && zipline == o.zipline &&
           traversal.link == o.traversal.link && traversal.phase == o.traversal.phase;
  }
};

const PathRide* RideAtSegment(const std::vector<PathRide>& rides, size_t segment);
constexpr float kWadeCostFactor = 2.0f;
inline float WalkFactor(float waterLevel, float fromY, float toY) {
  return (fromY + toY) * 0.5f < waterLevel ? kWadeCostFactor : 1.0f;
}
inline float WalkCost(const HeightField& ground, glm::vec3 a, glm::vec3 b) {
  return glm::distance(a, b) * WalkFactor(ground.waterLevel, a.y, b.y);
}
void MarkWading(const HeightField& ground, const std::vector<glm::vec3>& path,
                std::vector<PathRide>* rides);
float SegmentCost(float length, const PathRide* ride, float speed);
float MovePathCost(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                   float speed);
glm::vec3 PathPositionAt(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                         float speed, float seconds, TraversalState* pose = nullptr);
void WriteTraversal(std::ostream& out, const TraversalState& state);
bool ReadTraversal(std::istream& in, TraversalState* state);
void WriteRide(std::ostream& out, const PathRide& ride);
bool ReadRide(std::istream& in, PathRide* ride);

}  // namespace tactics
