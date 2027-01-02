#pragma once

#include <array>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>

#include "game/Unit.h"
#include "game/Weapon.h"
#include "gfx/Ragdoll.h"

namespace gfx {

// Procedural humanoid figure + weapon construction (issue #126), shared by
// the in-game SceneRenderer (solid, depth and wireframe passes) and the
// asset/animation gallery. Pure math: no GL calls, so it links into any
// target that has glm.

enum class FigurePrimitive { Rounded, Box };

// Loop lengths of the retargeted cover clips (Crouch_Idle_Loop and
// Idle_FoldArms_Loop from the Quaternius Universal Animation Library, see
// THIRD_PARTY.md). BuildFigure loops them over unit.idleElapsed while the
// unit holds cover; the asset gallery uses them as item durations.
inline constexpr float kCoverCrouchLoopSeconds = 2.933f;
inline constexpr float kCoverLeanLoopSeconds = 2.5f;

// One rigid attachment or prop: a world (or caller-frame)
// model matrix over either the shared unit sphere (Rounded) or the shared
// unit cube spanning [0,1]^3 (Box).
struct FigurePart {
  glm::mat4 model{1.0f};
  glm::vec4 color{1.0f};
  FigurePrimitive primitive = FigurePrimitive::Rounded;
};

using FigureParts = std::vector<FigurePart>;

// Parent-before-child order. A bone's origin is its joint, with +X forward,
// +Y up and +Z right at bind. Limbs extend along local -Y.
enum Bone {
  Pelvis, Spine, Chest, Neck, Head,
  ClavicleL, UpperArmL, ForearmL, HandL,
  ClavicleR, UpperArmR, ForearmR, HandR,
  ThighL, ShinL, FootL, ThighR, ShinR, FootR,
  Weapon, Back,
  ElbowL, ElbowR, KneeL, KneeR,  // Half-angle helpers for the round joints.
  BoneCount
};
using BoneMatrices = std::array<glm::mat4, BoneCount>;

// The shapes BuildFigure draws, for screen-space framing (HUD tracker
// rectangles). A weapon dropped by a downed figure is left out.
std::vector<tactics::BodyShape> FigureShapes(const tactics::Unit& unit);

struct FigurePose {
  BoneMatrices local;  // Relative to the parent, pelvis in world space.
  BoneMatrices World() const;
};

const FigurePose& FigureBindPose();
RagdollPose JointPositions(const BoneMatrices& world);
FigurePose AnimatedFigurePose(const tactics::Unit& unit);
RagdollPose AnimatedPose(const tactics::Unit& unit);
FigurePose BuildFigurePose(const tactics::Unit& unit);  // Includes physics.
FigurePose BuildFigureRestPose(const tactics::Unit& unit);  // Unarmed portrait.

struct Figure {
  BoneMatrices world;
  glm::vec4 color;
  FigureParts attachments;
};
Figure BuildFigure(const tactics::Unit& unit);

// The neutral flag planted at `base` (feet-level point on the ground), pole
// up, cloth trailing toward -X. `dropElapsed` (seconds since a carrier let it
// fall; <0 for one simply at rest) plays the drop/plant settle: the pole
// swings from lying over to upright over tactics::constants::kFlagDropDuration.
// A figure with unit.carryingFlag instead gets a scaled-down flag stowed
// on its back from BuildFigure (it rotates with the figure).
FigureParts BuildPlantedFlag(const glm::vec3& base, float dropElapsed);

// The weapon alone, in its local frame: origin at the top of the grip
// (where the hand wraps), +X toward the muzzle, +Y up, +Z the weapon's
// right-hand side. Used by the gallery's weapon turntables; BuildFigure
// places the same parts into the figure's hands.
FigureParts BuildWeaponParts(tactics::WeaponType type);

// Overall muzzle-to-butt length of a weapon model, for gallery framing.
float WeaponLength(tactics::WeaponType type);

// Axis-aligned bounds of BuildWeaponParts(type) in the weapon-local frame.
void WeaponLocalBounds(tactics::WeaponType type, glm::vec3* outMin, glm::vec3* outMax);

}  // namespace gfx
