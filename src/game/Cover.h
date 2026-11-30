#pragma once

#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "game/NavMesh.h"
#include "game/Types.h"

namespace tactics {

// Cover (issue #290, phase 1). Purely geometric and static: it depends only
// on the obstacles around a tile, never on where enemies stand, and uses no
// randomness or floating accumulation, so it is replay-safe (cf. #284).
//
// A tile is a cover tile when it stands beside a wall face -- in front of
// the face, not past its span (diagonally off a corner is no cover).
//  - Flat: the wall keeps running (standing along a wall) -- nothing to
//    peek around.
//  - Tactical: the stretch of wall leading up to an open end (building
//    corner, end of a car), cut at 45 degrees: the tile is within
//    kCoverEdgeReach of the corner along the wall and no farther from the
//    wall than from the corner, so the wedge tapers to a point at the
//    corner itself.
enum class CoverKind : uint8_t { None = 0, Flat = 1, Tactical = 2 };

constexpr float kCoverProbeDistance = 0.7f;  // Tile centre to blocker face probe.
constexpr float kCoverEdgeReach = 0.75f;     // How far along the wall an open edge counts.
// A crouched figure is ~1.15 tall; a blocker must hide at least 70% of that
// (more than 30% visible = no protection, so it is not cover at all).
// The heights themselves live in constants:: (Types.h) because the crouched
// pose also shrinks the sim's hit box and sight/aim probes (issue #292).
constexpr float kCrouchedHeight = constants::kCrouchedHeight;
constexpr float kCoverMinHeight = 0.7f * kCrouchedHeight;  // Blocker must rise this far above the feet.
constexpr float kCoverStandHeight = 1.4f;  // At/above this the figure stands with its back to it.
// Chest height of a figure holding the crouch pose, for judging whether a
// blocker actually lies on an enemy's shot line at it (it sits below
// kCoverMinHeight, so any qualifying blocker crossing that line stops it).
constexpr float kCrouchChestHeight = constants::kCrouchChestHeight;

struct CoverTile {
  CoverKind kind = CoverKind::None;
  // Bit k set = a blocker lies in compass direction k, the direction at
  // angle k * 45 degrees from +X toward +Z (matches Unit::facingYaw).
  uint8_t dirMask = 0;
  // Tallest adjacent blocker rises less than kCoverStandHeight above the feet:
  // the figure crouches behind it instead of standing against it.
  bool crouch = false;
};

// Classifies a feet position. `yaw` (if given) receives the world yaw
// pointing at the blockers (mean of the wall directions), for poses.
CoverTile ClassifyCover(const std::vector<Obstacle>& obstacles, const glm::vec3& feet,
                        float* yaw = nullptr);

// One cover-zone rectangle for overlays (issue #292): a band-deep stretch
// along a wall face. A face with an open end contributes a tactical stretch
// (the kCoverEdgeReach of wall leading up to the corner) and the remainder
// is flat; rects of one face never overlap. The overlay draws tactical
// rects as solid fills and flat rects as angled stripes -- schematic marks,
// not gradients.
struct CoverZoneRect {
  glm::vec2 origin{0.0f};  // On the face line, at the stretch's start.
  glm::vec2 along{0.0f};   // Unit direction from origin toward the stretch's end.
  glm::vec2 out{0.0f};     // Unit outward normal of the face.
  float length = 0.0f;     // Stretch length along the face.
  float depth = 0.0f;      // Band depth, outward from the face.
  bool tactical = false;
};

// All cover-zone rectangles for feet standing at height `feetY`, `band` deep
// off each qualifying wall face. Same face/height/open-end rules as
// ClassifyCover, so the drawn zones follow the walls exactly instead of the
// nav grid.
std::vector<CoverZoneRect> CoverZoneRects(const std::vector<Obstacle>& obstacles, float feetY,
                                          float band);

// Attack positions (issue #369). Beside a leanable obstacle -- a window sill
// or a deck railing, flagged Obstacle::leanable by the generator -- whose top
// is a comfortable elbow rest (kAttackMinHeight..kAttackMaxHeight above the
// feet), a figure leans onto the edge and fires over it. Like cover this is
// purely geometric and static (replay-safe). The position takes precedence
// over plain cover on the same tile: it faces the obstacle (not back to it)
// and the player may rotate within +-kAttackArc of that normal.
constexpr float kAttackProbeDistance = 0.7f;  // Tile centre to obstacle face.
constexpr float kAttackMinHeight = 0.7f;      // Lowest edge worth leaning on (covers the
                                              // generator's 0.75 residential sills).
constexpr float kAttackMaxHeight = 1.3f;      // Highest: above this is a wall, not a rest.
constexpr float kAttackMinFaceLength = 0.6f;  // Narrower than this is a post, not a sill.
// Allowed facing arc either side of the obstacle normal (30 degrees). Tune here.
constexpr float kAttackArc = 30.0f * 3.14159265358979f / 180.0f;
constexpr float kAttackLeanForward = constants::kAttackLeanReach;  // Head/muzzle reach over the edge.

// True when standing at `feet` is an attack position. `normalYaw` (if given)
// receives the yaw pointing from the figure into the obstacle face: the
// centre of the allowed facing arc.
bool ClassifyAttackPosition(const std::vector<Obstacle>& obstacles, const glm::vec3& feet,
                            float* normalYaw = nullptr);

// `yaw` limited to within kAttackArc of `normalYaw` (result in the same
// 2*pi window around normalYaw).
float ClampAttackFacing(float yaw, float normalYaw);

// `pitch` limited to the attack position's up/down look arc (issue #370):
// +-constants::kAttackPitchArc, negative = peering down over the edge.
float ClampAttackPitch(float pitch);

// Per-node cover for every node of `field` (same grid and indexing). Nodes
// the field does not reach stay None.
struct CoverMap {
  int nx = 0, nz = 0;
  std::vector<CoverTile> tiles;
  const CoverTile& At(int ix, int iz) const { return tiles[iz * nx + ix]; }
};

CoverMap ComputeCoverMap(const std::vector<Obstacle>& obstacles, const ReachField& field);

}  // namespace tactics
