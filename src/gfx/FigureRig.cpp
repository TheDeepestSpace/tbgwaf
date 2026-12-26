#include "gfx/FigureRig.h"

#include "game/Cover.h"
#include "gfx/Ragdoll.h"

#include <algorithm>
#include <array>
#include <cmath>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>
#include <glm/gtc/quaternion.hpp>

using tactics::Team;
using tactics::Unit;
using tactics::WeaponClass;
using tactics::WeaponType;

namespace gfx {
namespace {

// ---------------------------------------------------------------------------
// Procedural humanoid figure. The visible skin is assembled from overlapping
// ellipsoids over a small hierarchical biped rig. Upper/lower limbs have
// separate shoulder/elbow and hip/knee transforms, so the same rig can be
// sampled by idle, locomotion, aim, recoil, and knockdown animation layers.
//
// Figure-local frame: +X forward (FacingDirection), +Y up, +Z the figure's
// right-hand side. A positive local-Z joint rotation moves a hanging bone
// forward. The rounded segments overlap at every joint, hiding seams and
// making the silhouette read as one soft body like the original sketch.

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
constexpr float kArmSplay = glm::radians(28.0f);

// Compact retarget of the Idle and Walking clips from RobotExpressive.glb
// (Tomás Laulhé / Quaternius, CC0 1.0). The pinned source and extraction
// details live in THIRD_PARTY.md. Eight samples per loop are enough for this
// small on-screen figure; SampleLoop smooths between them. Angles are degrees
// in the source rig's sagittal plane, then scaled below for the doll's very
// short limbs.
constexpr int kBipedKeyCount = 8;
using BipedCurve = std::array<float, kBipedKeyCount>;
constexpr BipedCurve kWalkLeftHip = {46.2f, 63.7f, 28.2f, -17.1f,
                                     -6.6f, 16.4f, 64.4f, 69.2f};
constexpr BipedCurve kWalkLeftKnee = {-24.6f, -61.1f, -36.6f, -6.7f,
                                      -46.2f, -78.8f, -104.7f, -80.5f};
constexpr BipedCurve kWalkRightHip = {-35.9f, -18.1f, 20.2f, 81.6f,
                                      58.7f, 45.2f, -0.9f, -9.0f};
constexpr BipedCurve kWalkRightKnee = {-34.6f, -66.8f, -97.7f, -110.8f,
                                       -41.7f, -48.1f, -14.4f, -38.2f};
constexpr BipedCurve kWalkLeftShoulder = {-21.6f, -20.4f, -12.2f, -0.7f,
                                          6.6f, 4.3f, -3.8f, -11.8f};
constexpr BipedCurve kWalkLeftElbow = {65.4f, 65.4f, 65.4f, 65.8f,
                                       65.7f, 65.7f, 65.5f, 65.7f};
constexpr BipedCurve kWalkRightShoulder = {-5.1f, -2.7f, -8.0f, -21.4f,
                                           -29.8f, -35.9f, -28.2f, -14.6f};
constexpr BipedCurve kWalkRightElbow = {60.0f, 60.4f, 58.3f, 56.8f,
                                        56.1f, 56.2f, 56.6f, 57.5f};
constexpr BipedCurve kWalkBob = {0.4f, 0.0f, 0.9f, 0.6f, 0.2f, 0.5f, 1.0f, 0.8f};
constexpr BipedCurve kIdleLeftHip = {16.6f, 22.8f, 26.8f, 21.9f,
                                     17.0f, 21.6f, 26.9f, 23.2f};
constexpr BipedCurve kIdleLeftKnee = {-31.7f, -41.9f, -48.9f, -40.5f,
                                      -31.7f, -39.9f, -48.7f, -42.7f};
constexpr BipedCurve kIdleRightHip = {16.1f, 22.2f, 26.2f, 21.4f,
                                      16.5f, 21.0f, 26.3f, 22.7f};
constexpr BipedCurve kIdleRightKnee = {-31.0f, -41.0f, -47.8f, -39.6f,
                                       -31.0f, -39.0f, -47.6f, -41.7f};
constexpr BipedCurve kIdleBob = {1.0f, 0.4f, 0.0f, 0.5f, 1.0f, 0.6f, 0.0f, 0.4f};
constexpr float kWalkBobHeight = 0.04f;
constexpr float kIdleBobHeight = 0.008f;

// Cover poses (issue #290): compact retargets of the Crouch_Idle_Loop (UAL1)
// and Idle_FoldArms_Loop (UAL2) clips from the Quaternius Universal Animation
// Library (CC0 1.0; pinned source and extraction details in THIRD_PARTY.md,
// sampled with scripts/extract_biped_clip.py). Tactical cover plays the
// crouch; flat cover plays the relaxed weight-shifted stand (its folded arms
// are unused -- the arms keep carrying the weapon). Unlike the walk gait
// these are pose retargets, so hip/knee angles are kept at full scale; only
// the spine pitch is damped for the doll's oversized torso.
constexpr BipedCurve kCrouchLeftHip = {102.1f, 101.8f, 101.1f, 100.5f,
                                       100.2f, 100.5f, 101.2f, 101.8f};
constexpr BipedCurve kCrouchLeftKnee = {-94.9f, -94.7f, -94.1f, -93.5f,
                                        -93.3f, -93.5f, -94.1f, -94.7f};
constexpr BipedCurve kCrouchRightHip = {56.9f, 57.2f, 58.6f, 60.2f,
                                        61.2f, 60.9f, 59.5f, 57.9f};
constexpr BipedCurve kCrouchRightKnee = {-135.1f, -135.0f, -134.9f, -134.8f,
                                         -134.9f, -135.0f, -135.2f, -135.2f};
constexpr BipedCurve kCrouchSpinePitch = {36.5f, 36.3f, 35.8f, 34.9f,
                                          34.3f, 34.6f, 35.4f, 36.1f};
constexpr BipedCurve kLeanLeftHip = {16.5f, 17.9f, 19.4f, 18.0f,
                                     16.1f, 17.6f, 19.4f, 18.4f};
constexpr BipedCurve kLeanLeftKnee = {-19.9f, -22.5f, -25.3f, -24.4f,
                                      -21.3f, -23.0f, -25.3f, -23.3f};
constexpr BipedCurve kLeanRightHip = {-5.2f, -3.3f, -1.4f, -3.1f,
                                      -5.3f, -3.6f, -1.4f, -2.7f};
constexpr BipedCurve kLeanRightKnee = {-12.0f, -15.6f, -19.4f, -16.6f,
                                       -12.5f, -15.5f, -19.3f, -16.7f};
constexpr BipedCurve kLeanSpinePitch = {4.8f, 4.5f, 6.1f, 6.2f,
                                        4.8f, 4.5f, 6.1f, 6.2f};
constexpr float kCoverSpinePitchScale = 0.6f;
constexpr float kCrouchLean = 16.0f;     // Spine toward the edge, degrees.
// Attack position (issue #369): a modest forward tip -- the "resting on the
// sill" read comes from the arms coming up to a level weapon hold (below),
// not from folding at the waist.
constexpr float kAttackLean = 14.0f;
// Up/down look at the attack position (issue #370): peering fully down adds
// kAttackLeanDownDeg of spine tip (hanging out over the edge); looking fully
// up straightens the spine by kAttackLeanUpDeg while the legs ease toward
// the crouch clip (ducking behind the sill).
constexpr float kAttackLeanDownDeg = 18.0f;
constexpr float kAttackLeanUpDeg = 8.0f;
constexpr float kFlatCoverLean = 11.0f;  // Spine resting back on the wall, degrees.

// Tactical peek (issue #291, reworked in PR #371): the figure's sim
// position never leaves its tile, but the drawn figure peeks like a
// person would. The legs hold their pre-peek heading (unit.peekLegYaw) in
// the subtle bent-knee stance of the kLean* clip above while the spine
// tips out past the corner. How much of the figure swings with the turned
// sim facing depends on where the corner is:
//  - corner right at the shoulder (within kPeekBodyNearDist): the body
//    holds at kPeekBodyTurnNear -- a quarter-ish turn -- and the look
//    around the corner reads as a head turn and a shoulder poking out
//    (the FOV cone carries the head's view);
//  - corner further along the wall: the swing cap opens up to a full turn,
//    read as a torso twist of up to kPeekTorsoTwistMax before the feet
//    pivot along.
// The drawn swing always goes out on the corner's side: the sim's own
// turn takes the shortest arc to the wall facing, which for one of a
// tile's two corners winds through the direction pointing away from the
// corner (PR #371 review: the "extra rotation" on one peek side), so the
// rig mirrors that sweep onto the corner's side. The sweep also rides the
// beat's out/hold/return envelope rather than turnLag (which snaps even a
// half turn closed in a fraction of a second -- PR #371 review: the
// instant about-face before the lean), so the turn and the lean read as
// one smooth motion.
// The drawn head's lateral travel follows the sim's Unit::PeekLeanOffset()
// exactly (a spine lean of up to kPeekLeanMaxDegrees, any remaining
// distance as a whole-figure *step* toward the corner -- feet included,
// straddling the step line -- so the legs never shear off the torso), and
// the figure is drawn peeking from precisely where its FOV, LOS and
// exposure actually originate. The arms keep carrying the weapon; the aim
// raise reuses the shot beat's pose.
constexpr float kPeekLeanMaxDegrees = 26.0f;  // Spine tip toward the corner.
constexpr float kPeekTorsoTwistMax = 2.1f;    // Radians of torso-vs-legs twist.
constexpr float kPeekBodyTurnNear = glm::radians(100.0f);  // Swing cap at the shoulder.
constexpr float kPeekBodyNearDist = 0.30f;  // Corner-to-body gap that counts as "at the shoulder".
constexpr float kPeekStrideSplit = 0.4f;  // Fraction of the step the feet straddle...
constexpr float kPeekStrideMax = 0.22f;   // ...up to this wide a split.

constexpr float kTwoPi = 6.28318530717958647692f;
// Grenade throw (unit.throwElapsed): the arm cocks back-up, sweeps overarm
// through the vertical at kThrowReleaseTime, then settles back to rest.
constexpr float kThrowCockSwing = glm::radians(-132.0f);   // Arm cocked back and up.
constexpr float kThrowReleaseSwing = glm::radians(-270.0f);  // Follow-through, forward-down.
constexpr float kThrowSweepDuration = 0.15f;
constexpr float kThrowRecoverDuration = 0.3f;
constexpr float kThrowLean = glm::radians(22.0f);  // Peak forward lean at the release.
constexpr float kGrabLean = glm::radians(32.0f);  // Peak forward dip of the flag-grab reach.

float SampleLoop(const BipedCurve& curve, float phase) {
  float wrapped = std::fmod(phase, kTwoPi);
  if (wrapped < 0.0f) wrapped += kTwoPi;
  const float cursor = wrapped * (kBipedKeyCount / kTwoPi);
  const int current = static_cast<int>(std::floor(cursor)) % kBipedKeyCount;
  const int next = (current + 1) % kBipedKeyCount;
  float t = cursor - std::floor(cursor);
  t = t * t * (3.0f - 2.0f * t);  // C1-continuous easing at each sampled key.
  return glm::mix(curve[current], curve[next], t);
}

// Shot beat (unit.shootElapsed over kShootAnimDuration):
//  stage 1, draw/aim: the weapon comes up from its carry pose to a level
//    aim (ease-out over kAimRaiseDuration) while twisting onto the target's
//    bearing;
//  stage 2, recoil: at the end of the raise the shot "fires" -- the weapon
//    kicks (muzzle flip + rearward slide), decaying exponentially (same
//    decay form as the camera zoom damping) -- and over the last
//    kLowerDuration everything eases back down to the carry pose.
constexpr float kAimRaiseDuration = tactics::constants::kShootRecoilStart;
constexpr float kLowerDuration = 0.25f;
constexpr float kRecoilDecayRate = 12.0f;              // Per second.
constexpr float kRecoilArmKick = glm::radians(18.0f);  // Whole-arm lift (handgun).
constexpr float kRecoilMuzzleFlip = glm::radians(22.0f);
constexpr float kRecoilSlide = 0.07f;  // Weapon pushed back along its barrel.
// Rifles are braced with both hands and the shoulder, so their kick is a
// fraction of the two-handed hand-cannon's.
constexpr float kRifleRecoilScale = 0.4f;

// Aiming a rifle blades the upper body (right shoulder back) around the
// vertical axis: it reads as shouldering the stock and brings the left
// shoulder forward far enough that the short support arm can reach the
// handguard.
constexpr float kRifleAimBlade = glm::radians(35.0f);
// Where the head leans at full rifle aim (figure-local, before the twist
// onto the target bearing): back over the stock and down to the sight line,
// so the eyepiece/rear sight meets the front of the face and the figure
// reads as looking through the scope / down the sights.
const glm::vec3 kRifleAimHeadCenter(-0.14f, 1.30f, 0.03f);
// The pistol's gun arm angles inward as the aim comes up (the wrist
// counter-yaws so the barrel stays on the target bearing); together with
// the support hand joining the grip this makes a two-handed firing stance.
constexpr float kPistolAimInward = glm::radians(30.0f);
// The palm wraps the pistol grip this far below the grip top, so the fist
// reads as holding the grip rather than clamped around the slide.
constexpr float kPistolGripDrop = 0.12f;
// Where the support (left) hand clasps the pistol at full aim, in the
// weapon-local frame: front of the grip, slightly on the left side.
const glm::vec3 kPistolSupportHandLocal(0.02f, -0.10f, -0.05f);

float EaseOutQuad(float t) {
  t = glm::clamp(t, 0.0f, 1.0f);
  return 1.0f - (1.0f - t) * (1.0f - t);
}

// Everything the shot beat needs, sampled at the unit's shootElapsed.
struct ShootPose {
  float raise = 0.0f;   // 0 = weapon at the carry pose, 1 = fully aimed.
  float recoil = 0.0f;  // 1 at the instant of the shot, decaying to 0.
  float aimYawDelta = 0.0f;  // Twist toward the target, relative to facingYaw.
};

ShootPose SampleShootPose(const Unit& unit) {
  ShootPose pose;
  if (unit.shootElapsed < 0.0f) return pose;
  // A rider hangs from the trolley with the weapon slung: no aim, recoil or
  // muzzle flash while on the cable.
  if (unit.rideTravel >= 0.0f && unit.rideLength > 0.0f) return pose;
  const float t = unit.shootElapsed;
  const float lowerStart = tactics::constants::kShootAnimDuration - kLowerDuration;
  if (t < kAimRaiseDuration) {
    pose.raise = EaseOutQuad(t / kAimRaiseDuration);
  } else {
    pose.raise = 1.0f - EaseOutQuad((t - lowerStart) / kLowerDuration);
    pose.recoil = std::exp(-kRecoilDecayRate * (t - kAimRaiseDuration));
  }
  pose.aimYawDelta = std::remainder(unit.shootAimYaw - unit.VisualYaw(), kTwoPi) * pose.raise;
  return pose;
}

// Zipline ride (unit.rideTravel along a cable of unit.rideLength). Mount
// (first kZiplineMountDistance): the figure runs up, jumps with the knees
// tucked, and its arms reach up to the trolley handle while its weapon is
// slung. Hang (middle): body hangs below the cable with the legs swinging
// forward on a downhill ride (gliding) and trailing back on an uphill one
// (being hauled up). Dismount (last kZiplineMountDistance): the legs reach
// out to land, the hands release and the weapon comes back up. Every phase
// is distance-driven, so it plays the same at any ride speed.
struct RidePose {
  bool riding = false;
  float hang = 0.0f;      // 0 = standing, 1 = fully hanging (body lifted, legs glide).
  float armsUp = 0.0f;    // 0 = arms in the carry pose, 1 = both hands on the handle.
  float lift = 0.0f;      // Body lift above the foot-to-foot line.
  float kick = 0.0f;      // Mount jump beat, 0..1..0.
  float land = 0.0f;      // Dismount landing beat, 0..1..0.
  float hip = 0.0f;       // Glide hip angle (before the mount/landing beats).
  float knee = 0.0f;
  float sway = 0.0f;      // Gentle leg swing, opposite on each leg.
};

float SmoothStep01(float t) {
  t = glm::clamp(t, 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

RidePose SampleRidePose(const Unit& unit) {
  RidePose pose;
  if (!unit.alive || unit.rideTravel < 0.0f || unit.rideLength <= 0.0f) return pose;
  const float mount = tactics::constants::kZiplineMountDistance;
  const float travel = glm::clamp(unit.rideTravel, 0.0f, unit.rideLength);
  const float toEnd = unit.rideLength - travel;
  const float edge = std::min(travel, toEnd);
  pose.riding = true;
  pose.hang = SmoothStep01(edge / mount);
  pose.armsUp = SmoothStep01(edge / (0.6f * mount));
  pose.lift = tactics::constants::kZiplineHangLift * pose.hang;
  if (travel < mount) pose.kick = std::sin(glm::pi<float>() * travel / mount);
  if (toEnd < mount) pose.land = std::sin(glm::pi<float>() * toEnd / mount);
  // Downhill (slope < 0): legs swing forward. Uphill: they trail back.
  const float forward = 0.5f * (glm::clamp(-unit.rideSlope * 3.0f, -1.0f, 1.0f) + 1.0f);
  pose.hip = glm::radians(glm::mix(-6.0f, 26.0f, forward));
  pose.knee = glm::radians(glm::mix(-14.0f, -30.0f, forward));
  pose.sway = glm::radians(4.0f) * std::sin(travel * 1.3f + unit.id * 0.73f);
  return pose;
}

// Tip-over transform pivoting at the feet (unit.position) around
// knockdownAxis, ease-out from 0 to ~85 degrees. Identity for standing units.
glm::mat4 KnockdownModel(const Unit& unit) {
  if (unit.alive || unit.knockdownElapsed < 0.0f) return glm::mat4(1.0f);
  constexpr float kMaxTilt = glm::radians(85.0f);
  const float t = glm::clamp(unit.knockdownElapsed / tactics::constants::kKnockdownDuration, 0.0f,
                             1.0f);
  const float eased = 1.0f - (1.0f - t) * (1.0f - t);
  return glm::translate(glm::mat4(1.0f), unit.position) *
         glm::rotate(glm::mat4(1.0f), kMaxTilt * eased, unit.knockdownAxis) *
         glm::translate(glm::mat4(1.0f), -unit.position);
}

// unit.position / unit.facingYaw as a frame. The rotation axis is (0,-1,0)
// rather than the more usual (0,1,0): FacingDirection() defines "forward"
// directly as (cos(yaw), 0, sin(yaw)) rather than via a rotation matrix, and
// glm::rotate(yaw, {0,1,0}) turns the local +X axis into (cos(yaw), 0,
// -sin(yaw)) -- the mirror image. Negating the axis cancels that sign flip
// so the figure visually faces the same way as its FOV cone.
glm::mat4 YawFrame(const glm::vec3& origin, float yaw) {
  return glm::translate(glm::mat4(1.0f), origin) *
         glm::rotate(glm::mat4(1.0f), yaw, glm::vec3(0.0f, -1.0f, 0.0f));
}

glm::mat4 BoxModel(const glm::vec3& minCorner, const glm::vec3& size) {
  return glm::translate(glm::mat4(1.0f), minCorner) * glm::scale(glm::mat4(1.0f), size);
}

glm::mat4 EllipsoidModel(const glm::mat4& frame, const glm::vec3& center,
                         const glm::vec3& radii) {
  return frame * glm::translate(glm::mat4(1.0f), center) *
         glm::scale(glm::mat4(1.0f), radii);
}

// Frame of a limb hanging from `pivot` (in the figure frame), swung forward
// by `swing` radians about the pivot, optionally twisted about the vertical
// axis first (yaw, same sign convention as facingYaw). The limb's own
// segment then extends from the pivot down the frame's -Y axis.
// `splay` tilts the hanging limb sideways about the forward (X) axis before
// the swing: positive moves the limb toward the figure's left (-Z), so each
// side negates it to splay outward.
glm::mat4 LimbFrame(const glm::mat4& figure, const glm::vec3& pivot, float swing,
                    float yawTwist = 0.0f, float splay = 0.0f) {
  return figure * glm::translate(glm::mat4(1.0f), pivot) *
         glm::rotate(glm::mat4(1.0f), yawTwist, glm::vec3(0.0f, -1.0f, 0.0f)) *
         glm::rotate(glm::mat4(1.0f), splay, glm::vec3(1.0f, 0.0f, 0.0f)) *
         glm::rotate(glm::mat4(1.0f), swing, glm::vec3(0.0f, 0.0f, 1.0f));
}

glm::mat4 ChildBoneFrame(const glm::mat4& parent, float parentLength, float bend) {
  return parent * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -parentLength, 0.0f)) *
         glm::rotate(glm::mat4(1.0f), bend, glm::vec3(0.0f, 0.0f, 1.0f));
}

glm::mat4 RoundedSegment(const glm::mat4& bone, float length, float radius) {
  // A little extra length makes adjacent ellipsoids overlap at the joint.
  return EllipsoidModel(bone, glm::vec3(0.0f, -length * 0.5f, 0.0f),
                        glm::vec3(radius, length * 0.56f, radius));
}

glm::mat4 JointBall(const glm::mat4& joint, float radius) {
  return EllipsoidModel(joint, glm::vec3(0.0f), glm::vec3(radius));
}

// ---------------------------------------------------------------------------
// Weapons (issue #126). Each is a handful of boxes in the weapon-local frame
// documented on BuildWeaponParts: origin at the grip top, +X toward the
// muzzle, +Y up. Proportions are sized against the ~1.7-unit figure.

const glm::vec4 kBlackMetal(0.12f, 0.12f, 0.14f, 1.0f);
const glm::vec4 kGunMetal(0.22f, 0.22f, 0.25f, 1.0f);
const glm::vec4 kDarkFurniture(0.30f, 0.30f, 0.34f, 1.0f);
const glm::vec4 kSteel(0.52f, 0.53f, 0.56f, 1.0f);
const glm::vec4 kOlive(0.27f, 0.30f, 0.20f, 1.0f);
const glm::vec4 kOliveDark(0.20f, 0.23f, 0.15f, 1.0f);

void AddBox(FigureParts* parts, const glm::mat4& frame, const glm::vec3& minCorner,
            const glm::vec3& size, const glm::vec4& color) {
  parts->push_back({frame * BoxModel(minCorner, size), color, FigurePrimitive::Box});
}

// Oversized blocky hand cannon: bulky steel slide over a dark frame, raked
// grip at the origin.
void AppendDesertEagle(FigureParts* parts, const glm::mat4& frame) {
  AddBox(parts, frame, {-0.10f, 0.020f, -0.038f}, {0.44f, 0.075f, 0.076f}, kSteel);  // Slide.
  AddBox(parts, frame, {-0.08f, -0.022f, -0.034f}, {0.30f, 0.048f, 0.068f}, kGunMetal);  // Frame.
  // Grip, raked back from the origin.
  const glm::mat4 grip = frame * glm::rotate(glm::mat4(1.0f), glm::radians(-12.0f),
                                             glm::vec3(0.0f, 0.0f, 1.0f));
  AddBox(parts, grip, {-0.095f, -0.175f, -0.030f}, {0.095f, 0.175f, 0.060f}, kBlackMetal);
  // Trigger guard: bottom bar + front bar.
  AddBox(parts, frame, {0.005f, -0.068f, -0.012f}, {0.075f, 0.018f, 0.024f}, kBlackMetal);
  AddBox(parts, frame, {0.062f, -0.060f, -0.012f}, {0.018f, 0.045f, 0.024f}, kBlackMetal);
  AddBox(parts, frame, {0.305f, 0.095f, -0.008f}, {0.020f, 0.022f, 0.016f}, kBlackMetal);  // Front sight.
}

// Carbine: boxy receiver with a top rail, chunky handguard, thin barrel with
// a front-sight block, straight stock, raked pistol grip, forward-tilted mag.
void AppendAssaultRifle(FigureParts* parts, const glm::mat4& frame) {
  AddBox(parts, frame, {-0.12f, -0.015f, -0.034f}, {0.30f, 0.100f, 0.068f}, kBlackMetal);  // Receiver.
  AddBox(parts, frame, {-0.10f, 0.085f, -0.020f}, {0.26f, 0.025f, 0.040f}, kGunMetal);  // Top rail.
  AddBox(parts, frame, {0.18f, -0.005f, -0.030f}, {0.18f, 0.078f, 0.060f}, kDarkFurniture);  // Handguard.
  AddBox(parts, frame, {0.36f, 0.022f, -0.014f}, {0.17f, 0.028f, 0.028f}, kGunMetal);  // Barrel.
  AddBox(parts, frame, {0.40f, 0.050f, -0.008f}, {0.025f, 0.055f, 0.016f}, kBlackMetal);  // Front sight.
  AddBox(parts, frame, {-0.345f, -0.005f, -0.028f}, {0.235f, 0.085f, 0.056f}, kDarkFurniture);  // Stock.
  AddBox(parts, frame, {-0.375f, -0.022f, -0.030f}, {0.032f, 0.120f, 0.060f}, kBlackMetal);  // Butt pad.
  const glm::mat4 grip = frame * glm::rotate(glm::mat4(1.0f), glm::radians(-15.0f),
                                             glm::vec3(0.0f, 0.0f, 1.0f));
  AddBox(parts, grip, {-0.040f, -0.160f, -0.026f}, {0.072f, 0.160f, 0.052f}, kBlackMetal);
  const glm::mat4 mag = frame * glm::rotate(glm::mat4(1.0f), glm::radians(10.0f),
                                            glm::vec3(0.0f, 0.0f, 1.0f));
  AddBox(parts, mag, {0.050f, -0.200f, -0.024f}, {0.075f, 0.190f, 0.048f}, kGunMetal);  // Magazine.
}

// Bolt-action long rifle: olive stock with a cheek riser, long thin barrel
// with a muzzle brake, and a scope (tube + objective bell + eyepiece) on
// mounts above the action.
void AppendSniperRifle(FigureParts* parts, const glm::mat4& frame) {
  AddBox(parts, frame, {-0.38f, -0.030f, -0.030f}, {0.50f, 0.095f, 0.060f}, kOlive);  // Stock/body.
  AddBox(parts, frame, {-0.33f, 0.062f, -0.026f}, {0.185f, 0.036f, 0.052f}, kOliveDark);  // Cheek riser.
  AddBox(parts, frame, {-0.412f, -0.042f, -0.032f}, {0.032f, 0.125f, 0.064f}, kBlackMetal);  // Butt pad.
  AddBox(parts, frame, {0.12f, 0.014f, -0.014f}, {0.46f, 0.028f, 0.028f}, kGunMetal);  // Barrel.
  AddBox(parts, frame, {0.565f, 0.004f, -0.019f}, {0.055f, 0.048f, 0.038f}, kBlackMetal);  // Muzzle brake.
  AddBox(parts, frame, {-0.12f, 0.102f, -0.021f}, {0.26f, 0.042f, 0.042f}, kBlackMetal);  // Scope tube.
  AddBox(parts, frame, {0.095f, 0.092f, -0.028f}, {0.070f, 0.058f, 0.056f}, kBlackMetal);  // Objective bell.
  AddBox(parts, frame, {-0.165f, 0.096f, -0.025f}, {0.050f, 0.050f, 0.050f}, kBlackMetal);  // Eyepiece.
  AddBox(parts, frame, {-0.065f, 0.058f, -0.012f}, {0.030f, 0.050f, 0.024f}, kGunMetal);  // Mount.
  AddBox(parts, frame, {0.035f, 0.058f, -0.012f}, {0.030f, 0.050f, 0.024f}, kGunMetal);  // Mount.
  AddBox(parts, frame, {-0.105f, 0.030f, 0.028f}, {0.035f, 0.022f, 0.048f}, kGunMetal);  // Bolt handle.
  const glm::mat4 grip = frame * glm::rotate(glm::mat4(1.0f), glm::radians(-18.0f),
                                             glm::vec3(0.0f, 0.0f, 1.0f));
  AddBox(parts, grip, {-0.042f, -0.150f, -0.025f}, {0.070f, 0.150f, 0.050f}, kOliveDark);
  AddBox(parts, frame, {0.055f, -0.105f, -0.022f}, {0.090f, 0.085f, 0.044f}, kBlackMetal);  // Magazine.
}

void AppendWeapon(FigureParts* parts, const glm::mat4& frame, WeaponType type,
                  bool compact) {
  if (compact) {
    // Single bounding box stand-in for wireframe ghosts (see
    // BuildFigureWireframe).
    glm::vec3 lo, hi;
    WeaponLocalBounds(type, &lo, &hi);
    parts->push_back({frame * BoxModel(lo, hi - lo), kGunMetal, FigurePrimitive::Box});
    return;
  }
  switch (type) {
    case WeaponType::DesertEagle: AppendDesertEagle(parts, frame); break;
    case WeaponType::AssaultRifle: AppendAssaultRifle(parts, frame); break;
    case WeaponType::SniperRifle: AppendSniperRifle(parts, frame); break;
  }
}

// Muzzle flash: a small bright blob just past the barrel tip for the first
// instants of each shot's recoil, so every shot of a burst reads as its own
// bang rather than one long carry pose.
constexpr float kMuzzleFlashRecoilThreshold = 0.35f;  // ~0.09 s after the shot.

void AppendMuzzleFlash(FigureParts* parts, const glm::mat4& frame, WeaponType type,
                       float recoil, bool compact) {
  if (compact || recoil < kMuzzleFlashRecoilThreshold) return;
  glm::vec3 lo, hi;
  WeaponLocalBounds(type, &lo, &hi);
  const float size = type == WeaponType::DesertEagle ? 0.045f : 0.055f;
  const glm::vec3 center(hi.x + 0.5f * size, lo.y + 0.65f * (hi.y - lo.y), 0.5f * (lo.z + hi.z));
  parts->push_back({EllipsoidModel(frame, center, glm::vec3(size * 1.6f, size, size)),
                    glm::vec4(1.0f, 0.85f, 0.35f, 1.0f), FigurePrimitive::Rounded});
}

// Where the supporting (left) hand wraps the weapon, in the weapon-local
// frame: on the handguard (AR) / barrel ahead of the magazine (sniper), not
// back at the receiver.
glm::vec3 WeaponLeftHandLocal(WeaponType type) {
  return type == WeaponType::SniperRifle ? glm::vec3(0.22f, 0.02f, 0.0f)
                                         : glm::vec3(0.26f, 0.03f, 0.0f);
}

// ---------------------------------------------------------------------------
// Two-bone arm IK for the rifle carry: both hands are pinned to the weapon,
// so the arm is solved from the shoulder to the hand instead of being
// forward-posed from swing angles.

// Frame whose -Y axis runs from `origin` toward `toward` (the convention
// RoundedSegment extends along). The roll about that axis is arbitrary --
// the segments are rotationally symmetric.
glm::mat4 BoneFrame(const glm::vec3& origin, const glm::vec3& toward) {
  const glm::vec3 y = -glm::normalize(toward - origin);
  glm::vec3 helper = std::abs(y.x) < 0.9f ? glm::vec3(1.0f, 0.0f, 0.0f)
                                          : glm::vec3(0.0f, 0.0f, 1.0f);
  const glm::vec3 x = glm::normalize(glm::cross(y, helper));
  const glm::vec3 z = glm::cross(x, y);
  glm::mat4 frame(1.0f);
  frame[0] = glm::vec4(x, 0.0f);
  frame[1] = glm::vec4(y, 0.0f);
  frame[2] = glm::vec4(z, 0.0f);
  frame[3] = glm::vec4(origin, 1.0f);
  return frame;
}

// Upper arm + elbow ball + forearm from `shoulder` to (as near as reachable)
// `target`, all in the figure-local frame; the elbow bends toward `pole`.
// Appends the three parts transformed into `figure`'s space.
void AppendArmIK(FigureParts* parts, const glm::mat4& figure, const glm::vec3& shoulder,
                 const glm::vec3& target, const glm::vec3& pole, const glm::vec4& color,
                 glm::vec3* elbowOut = nullptr, glm::vec3* handOut = nullptr) {
  const float a = kUpperArmLength;
  const float b = kLowerArmLength;
  glm::vec3 toTarget = target - shoulder;
  float length = glm::length(toTarget);
  if (length < 1e-5f) {
    toTarget = glm::vec3(0.0f, -1.0f, 0.0f);
    length = 1e-5f;
  }
  const glm::vec3 dir = toTarget / length;
  length = glm::clamp(length, std::abs(a - b) + 0.01f, a + b - 0.005f);

  glm::vec3 bend = pole - dir * glm::dot(pole, dir);
  if (glm::dot(bend, bend) < 1e-8f) {
    bend = glm::vec3(0.0f, -1.0f, 0.0f) - dir * glm::dot(glm::vec3(0.0f, -1.0f, 0.0f), dir);
  }
  bend = glm::normalize(bend);
  const float cosA = glm::clamp((a * a + length * length - b * b) / (2.0f * a * length),
                                -1.0f, 1.0f);
  const float sinA = std::sqrt(std::max(0.0f, 1.0f - cosA * cosA));
  const glm::vec3 elbow = shoulder + dir * (a * cosA) + bend * (a * sinA);
  const glm::vec3 hand = shoulder + dir * length;
  if (elbowOut) *elbowOut = glm::vec3(figure * glm::vec4(elbow, 1.0f));
  if (handOut) *handOut = glm::vec3(figure * glm::vec4(hand, 1.0f));

  parts->push_back({RoundedSegment(figure * BoneFrame(shoulder, elbow), a, kArmRadius), color});
  parts->push_back({JointBall(figure * glm::translate(glm::mat4(1.0f), elbow), kArmRadius),
                    color});
  parts->push_back({RoundedSegment(figure * BoneFrame(elbow, hand), b, kArmRadius * 0.92f),
                    color});
}

// ---------------------------------------------------------------------------
// Neutral flag: a slim pole with a finial, a rectangular cloth streaming
// toward -X, and (planted only) a small round foot. Local frame: origin at
// the pole's foot, +Y up. `scale` shrinks it for the back-stowed carry.

const glm::vec4 kFlagPole(0.78f, 0.78f, 0.80f, 1.0f);
const glm::vec4 kFlagCloth(0.97f, 0.82f, 0.15f, 1.0f);
const glm::vec4 kFlagFoot(0.25f, 0.25f, 0.28f, 1.0f);
constexpr float kFlagPoleHeight = 2.2f;

void AppendFlag(FigureParts* parts, const glm::mat4& frame, float scale, bool withFoot) {
  const float h = kFlagPoleHeight * scale;
  AddBox(parts, frame, {-0.025f * scale, 0.0f, -0.025f * scale}, {0.05f * scale, h, 0.05f * scale},
         kFlagPole);
  parts->push_back({EllipsoidModel(frame, glm::vec3(0.0f, h + 0.03f * scale, 0.0f),
                                   glm::vec3(0.06f * scale)),
                    kFlagCloth, FigurePrimitive::Rounded});
  AddBox(parts, frame, {-0.75f * scale, h - 0.70f * scale, -0.015f * scale},
         {0.72f * scale, 0.55f * scale, 0.03f * scale}, kFlagCloth);
  if (withFoot) {
    parts->push_back({EllipsoidModel(frame, glm::vec3(0.0f, 0.02f, 0.0f),
                                     glm::vec3(0.22f, 0.05f, 0.22f)),
                      kFlagFoot, FigurePrimitive::Rounded});
  }
}

}  // namespace

FigureParts BuildPlantedFlag(const glm::vec3& base, float dropElapsed) {
  float tilt = 0.0f;
  if (dropElapsed >= 0.0f) {
    const float t = glm::clamp(dropElapsed / tactics::constants::kFlagDropDuration, 0.0f, 1.0f);
    tilt = glm::radians(75.0f) * (1.0f - EaseOutQuad(t));
  }
  FigureParts parts;
  const glm::mat4 frame = glm::translate(glm::mat4(1.0f), base) *
                          glm::rotate(glm::mat4(1.0f), tilt, glm::vec3(0.0f, 0.0f, 1.0f));
  AppendFlag(&parts, frame, 1.0f, /*withFoot=*/false);
  parts.push_back({EllipsoidModel(glm::translate(glm::mat4(1.0f), base), glm::vec3(0.0f, 0.02f, 0.0f),
                                  glm::vec3(0.22f, 0.05f, 0.22f)),
                   kFlagFoot, FigurePrimitive::Rounded});
  return parts;
}

FigureParts BuildWeaponParts(WeaponType type) {
  FigureParts parts;
  AppendWeapon(&parts, glm::mat4(1.0f), type, /*compact=*/false);
  return parts;
}

void WeaponLocalBounds(WeaponType type, glm::vec3* outMin, glm::vec3* outMax) {
  const FigureParts parts = BuildWeaponParts(type);
  glm::vec3 lo(1e9f), hi(-1e9f);
  for (const FigurePart& part : parts) {
    for (int corner = 0; corner < 8; ++corner) {
      const glm::vec4 local(corner & 1 ? 1.0f : 0.0f, corner & 2 ? 1.0f : 0.0f,
                            corner & 4 ? 1.0f : 0.0f, 1.0f);
      const glm::vec3 p = glm::vec3(part.model * local);
      lo = glm::min(lo, p);
      hi = glm::max(hi, p);
    }
  }
  *outMin = lo;
  *outMax = hi;
}

float WeaponLength(WeaponType type) {
  switch (type) {
    case WeaponType::DesertEagle: return 0.54f;
    case WeaponType::AssaultRifle: return 0.91f;
    case WeaponType::SniperRifle: return 1.03f;
  }
  return 1.0f;
}

// Zipline trolley: a pulley block on the cable, with a strap down to the
// handlebar the rider's hands grip (`handleY`, figure-local).
void AppendTrolley(FigureParts* parts, const glm::mat4& figure, float cableY, float handleY) {
  const glm::vec4 steel = kSteel;
  AddBox(parts, figure, {-0.07f, cableY - 0.05f, -0.07f}, {0.20f, 0.10f, 0.14f}, steel);
  AddBox(parts, figure, {0.0f, handleY, -0.012f}, {0.024f, std::max(0.0f, cableY - handleY), 0.024f},
         kBlackMetal);
  AddBox(parts, figure, {0.0f, handleY - 0.02f, -0.19f}, {0.05f, 0.04f, 0.38f}, kBlackMetal);
}

// Turn animation tuning (issue #237).
constexpr float kTurnLegTrail = 0.35f;        // Legs lag this share of the remaining turn.
constexpr float kTurnLegTwistMax = 0.9f;      // Radians.
constexpr float kTurnStepFullAngle = 1.2f;    // Remaining turn at which the pivot step peaks.
const float kTurnStepHip = glm::radians(35.0f);
constexpr float kTurnBankMaxLag = 0.6f;       // Radians of lag that bank the body.
constexpr float kTurnBank = 0.35f;            // Lean per radian of lag while moving.

// Downed figure (issue #217): the same parts as the standing rig, but placed
// by the render-side ragdoll's joint positions instead of the animation.
FigureParts BuildRagdollFigure(const Unit& unit, bool compactWeapon) {
  const glm::vec4 teamColor = unit.team == Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, 1.0f)
                                                      : glm::vec4(0.9f, 0.25f, 0.22f, 1.0f);
  const RagdollPose p = SampleRagdoll(unit);
  FigureParts parts;
  parts.reserve(32);

  // Torso frame: origin at the pelvis, +Y toward the neck, +Z toward the
  // right shoulder, same axes as the standing figure frame.
  const glm::vec3 up = glm::normalize(p[kRagNeck] - p[kRagPelvis]);
  glm::vec3 right = p[kRagShoulderR] - p[kRagShoulderL];
  right = glm::normalize(right - up * glm::dot(right, up));
  const glm::vec3 fwd = glm::cross(up, right);
  glm::mat4 torso(1.0f);
  torso[0] = glm::vec4(fwd, 0.0f);
  torso[1] = glm::vec4(up, 0.0f);
  torso[2] = glm::vec4(right, 0.0f);
  torso[3] = glm::vec4(p[kRagPelvis], 1.0f);
  parts.push_back({EllipsoidModel(torso, glm::vec3(0.0f, kTorsoHeight * 0.5f, 0.0f),
                                  glm::vec3(kTorsoDepth * 0.5f, kTorsoHeight * 0.56f,
                                            kTorsoWidth * 0.5f)),
                   teamColor});
  parts.push_back({EllipsoidModel(glm::translate(glm::mat4(1.0f), p[kRagHead]), glm::vec3(0.0f),
                                  glm::vec3(kHeadRadius)),
                   teamColor});

  auto limb = [&](int from, int to, float radius) {
    const float length = glm::length(p[to] - p[from]);
    if (length < 1e-5f) return;
    parts.push_back({RoundedSegment(BoneFrame(p[from], p[to]), length, radius), teamColor});
  };
  auto ball = [&](int at, float radius) {
    parts.push_back({JointBall(glm::translate(glm::mat4(1.0f), p[at]), radius), teamColor});
  };
  limb(kRagHipL, kRagKneeL, kLegRadius);
  ball(kRagKneeL, kLegRadius * 0.96f);
  limb(kRagKneeL, kRagFootL, kLegRadius * 0.94f);
  limb(kRagHipR, kRagKneeR, kLegRadius);
  ball(kRagKneeR, kLegRadius * 0.96f);
  limb(kRagKneeR, kRagFootR, kLegRadius * 0.94f);
  limb(kRagShoulderL, kRagElbowL, kArmRadius);
  ball(kRagElbowL, kArmRadius);
  limb(kRagElbowL, kRagHandL, kArmRadius * 0.92f);
  limb(kRagShoulderR, kRagElbowR, kArmRadius);
  ball(kRagElbowR, kArmRadius);
  limb(kRagElbowR, kRagHandR, kArmRadius * 0.92f);

  // The weapon stays in the right hand, barrel along the forearm, unless the
  // figure let go of it: then it is a free body from the ragdoll sim.
  const RagdollGun gun = SampleRagdollGun(unit);
  glm::vec3 x = p[kRagHandR] - p[kRagElbowR];
  if (gun.dropped) {
    glm::mat4 weapon = glm::mat4_cast(gun.rot);
    weapon[3] = glm::vec4(gun.pos, 1.0f);
    AppendWeapon(&parts, weapon, unit.weapon, compactWeapon);
  } else if (glm::length(x) > 1e-5f) {
    x = glm::normalize(x);
    glm::vec3 z = glm::cross(x, glm::vec3(0.0f, 1.0f, 0.0f));
    if (glm::length(z) < 1e-4f) z = glm::vec3(0.0f, 0.0f, 1.0f);
    z = glm::normalize(z);
    glm::mat4 weapon(1.0f);
    weapon[0] = glm::vec4(x, 0.0f);
    weapon[1] = glm::vec4(glm::cross(z, x), 0.0f);
    weapon[2] = glm::vec4(z, 0.0f);
    weapon[3] = glm::vec4(p[kRagHandR], 1.0f);
    AppendWeapon(&parts, weapon, unit.weapon, compactWeapon);
  }
  if (unit.carryingFlag && !compactWeapon) {
    AppendFlag(&parts,
               torso * glm::translate(glm::mat4(1.0f), glm::vec3(-0.27f, -0.10f, 0.0f)) *
                   glm::rotate(glm::mat4(1.0f), glm::radians(12.0f), glm::vec3(0.0f, 0.0f, 1.0f)),
               0.6f, /*withFoot=*/false);
  }
  return parts;
}

FigureParts BuildFigureBase(const Unit& unit, bool compactWeapon, RagdollPose* joints = nullptr,
                            bool unarmed = false) {
  if (!joints && RagdollActive(unit)) return BuildRagdollFigure(unit, compactWeapon);
  // Every body part shares the one flat team color; only the weapon differs.
  const glm::vec4 teamColor = unit.team == Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, 1.0f)
                                                      : glm::vec4(0.9f, 0.25f, 0.22f, 1.0f);

  const float idlePhase = unit.idleElapsed * (kTwoPi / tactics::constants::kIdleAnimDuration) +
                          unit.id * 0.73f;
  const float walk = unit.traversal.Active() ? 0.0f : unit.walkBlend;

  // Retarget the source's human proportions onto the short plush rig. Idle
  // deltas are intentionally tiny; they keep a standing figure alive without
  // making it visibly shuffle. Locomotion preserves the captured asymmetry,
  // knee flex, bent elbows, and double-support timing instead of reducing the
  // motion to mirrored sine waves.
  const float idleLeftHip = glm::radians((SampleLoop(kIdleLeftHip, idlePhase) - 21.9f) * 0.16f);
  const float idleRightHip =
      glm::radians((SampleLoop(kIdleRightHip, idlePhase) - 21.4f) * 0.16f);
  const float idleLeftKnee =
      glm::radians(-12.0f + (SampleLoop(kIdleLeftKnee, idlePhase) + 40.7f) * 0.12f);
  const float idleRightKnee =
      glm::radians(-12.0f + (SampleLoop(kIdleRightKnee, idlePhase) + 40.0f) * 0.12f);
  const float leftHipWalk =
      glm::mix(idleLeftHip, glm::radians(SampleLoop(kWalkLeftHip, unit.walkPhase) * 0.55f), walk);
  const float rightHipWalk = glm::mix(
      idleRightHip, glm::radians(SampleLoop(kWalkRightHip, unit.walkPhase) * 0.55f), walk);
  const float leftKneeWalk = glm::mix(
      idleLeftKnee, glm::radians(SampleLoop(kWalkLeftKnee, unit.walkPhase) * 0.50f), walk);
  const float rightKneeWalk = glm::mix(
      idleRightKnee, glm::radians(SampleLoop(kWalkRightKnee, unit.walkPhase) * 0.50f), walk);
  float bob = glm::mix(kIdleBobHeight * SampleLoop(kIdleBob, idlePhase),
                       kWalkBobHeight * SampleLoop(kWalkBob, unit.walkPhase), walk);

  const RidePose ride = SampleRidePose(unit);
  float leftHip = leftHipWalk, rightHip = rightHipWalk;
  float leftKnee = leftKneeWalk, rightKnee = rightKneeWalk;
  // Stair climb (issue #160): unit.climbBlend eases in while the figure
  // strides on a stair flight. Same captured stride, retargeted toward a
  // step-up gait -- thighs lifted high, knees deeply flexed, a touch more
  // bob -- so the figure reads as taking steps rather than gliding up a ramp.
  const float climb = unit.climbBlend * walk;
  if (climb > 0.0f) {
    const float climbLeftHip =
        glm::radians(SampleLoop(kWalkLeftHip, unit.walkPhase) * 0.80f + 6.0f);
    const float climbRightHip =
        glm::radians(SampleLoop(kWalkRightHip, unit.walkPhase) * 0.80f + 6.0f);
    const float climbLeftKnee =
        glm::radians(SampleLoop(kWalkLeftKnee, unit.walkPhase) * 0.70f - 8.0f);
    const float climbRightKnee =
        glm::radians(SampleLoop(kWalkRightKnee, unit.walkPhase) * 0.70f - 8.0f);
    leftHip = glm::mix(leftHip, climbLeftHip, climb);
    rightHip = glm::mix(rightHip, climbRightHip, climb);
    leftKnee = glm::mix(leftKnee, climbLeftKnee, climb);
    rightKnee = glm::mix(rightKnee, climbRightKnee, climb);
    bob += kWalkBobHeight * 0.5f * SampleLoop(kWalkBob, unit.walkPhase) * climb;
  }
  if (ride.riding) {
    leftHip = glm::mix(leftHip, ride.hip + ride.sway, ride.hang);
    rightHip = glm::mix(rightHip, ride.hip - ride.sway, ride.hang);
    leftKnee = glm::mix(leftKnee, ride.knee, ride.hang);
    rightKnee = glm::mix(rightKnee, ride.knee, ride.hang);
    // Mount: jump with the knees tucked. Dismount: reach out to land.
    const float hipBeat = glm::radians(24.0f) * ride.kick + glm::radians(32.0f) * ride.land;
    const float kneeBeat = glm::radians(-40.0f) * ride.kick + glm::radians(22.0f) * ride.land;
    leftHip += hipBeat;
    rightHip += hipBeat;
    leftKnee += kneeBeat;
    rightKnee += kneeBeat;
  }

  ShootPose shot = SampleShootPose(unit);
  const glm::mat4 fall = KnockdownModel(unit);
  // Flag pickup beat: the figure dips forward to reach the pole and comes
  // back up (a quick overlay; it never blocks walking or shooting).  Wireframe
  // ghosts (plan previews, sighting memory) copy the live unit's state but
  // are not performing the grab, so they skip it.
  float grabLean = 0.0f;
  if (unit.grabElapsed >= 0.0f && !compactWeapon) {
    const float t = glm::clamp(unit.grabElapsed / tactics::constants::kGrabAnimDuration, 0.0f, 1.0f);
    grabLean = kGrabLean * std::sin(glm::pi<float>() * t);
  }
  // Throw beat: arm swing (rotation about the shoulder, 0 = hanging, positive =
  // forward), a forward lean peaking at the release, and a blend weight.
  float throwSwing = 0.0f;
  float throwWeight = 0.0f;
  if (unit.throwElapsed >= 0.0f && !compactWeapon &&
      !(unit.rideTravel >= 0.0f && unit.rideLength > 0.0f)) {
    const float d = tactics::constants::kThrowAnimDuration;
    const float rel = tactics::constants::kThrowReleaseTime;
    const float t = unit.throwElapsed;
    if (t < rel) {
      throwSwing = kThrowCockSwing * EaseOutQuad(t / rel);
    } else if (t < d - kThrowRecoverDuration) {
      throwSwing = glm::mix(kThrowCockSwing, kThrowReleaseSwing,
                            EaseOutQuad((t - rel) / kThrowSweepDuration));
    } else {
      throwSwing = kThrowReleaseSwing * (1.0f - EaseOutQuad((t - (d - kThrowRecoverDuration)) /
                                                            kThrowRecoverDuration));
    }
    throwWeight = glm::clamp(std::min(t / 0.08f, (d - t) / 0.15f), 0.0f, 1.0f);
    const float lean = glm::clamp((t - rel + kThrowSweepDuration) /
                                      (2.0f * kThrowSweepDuration), 0.0f, 1.0f);
    grabLean += kThrowLean * std::sin(glm::pi<float>() * lean) * throwWeight;
  }
  // Turn animation (issue #237). The body frame follows the animated heading
  // (VisualYaw), so the torso, head and arms lead the turn; the legs trail it
  // by a fraction of the remaining angle (legTwist) and then catch up, with
  // the foot on the turning side stepping toward the new heading (pivot
  // step, strongest when standing). Moving figures instead bank into the
  // turn, which reads as an arc for shallow path corners. A peeking figure
  // is the exception: its drawn swing rides the peek beat's own envelope
  // (below), not turnLag, so the sim's snap to the wall facing at the
  // beat's start must not fire the leg trail / pivot step either.
  const bool peeking = !joints && unit.alive && unit.peekElapsed >= 0.0f && !ride.riding;
  const float lag = ride.riding || peeking ? 0.0f : unit.turnLag;
  const float legTwist = -glm::clamp(lag * kTurnLegTrail, -kTurnLegTwistMax, kTurnLegTwistMax);
  const float stepAmount = glm::clamp(std::fabs(lag) / kTurnStepFullAngle, 0.0f, 1.0f) *
                           kTurnStepHip * (1.0f - walk);
  if (lag > 0.0f) {
    rightHip += stepAmount;  // Turning right (+Z side): plant the right foot.
  } else if (lag < 0.0f) {
    leftHip += stepAmount;
  }
  const float bank = -glm::clamp(lag, -kTurnBankMaxLag, kTurnBankMaxLag) * kTurnBank * walk;

  // Cover pose (issue #290): the legs and spine play a retargeted authored
  // clip -- a crouch for tactical cover, a relaxed weight-shifted stand for
  // flat cover -- while the arms keep carrying the weapon. On top of the
  // clip the spine tips toward the wall (in the figure's own frame, so the
  // pose reads whichever way it is facing) and the body shifts into contact.
  float coverDrop = 0.0f;
  float spineLean = 0.0f;
  float coverPitch = 0.0f;
  // Attack position (coverKind 3, issue #369): how far the arms are into the
  // elbows-on-the-sill weapon hold, and the weapon pitch that counters the
  // forward spine lean so the barrel stays level over the edge.
  float attackHold = 0.0f;
  float attackPitch = 0.0f;
  glm::vec3 spineAxis(0.0f, 0.0f, 1.0f);
  glm::vec3 coverShift(0.0f);
  if (!joints && unit.coverBlend > 0.0f && unit.coverKind != 0 && unit.alive &&
      !ride.riding) {
    // Ease in as the walk cycle eases out (the sim starts the blend the
    // moment the figure stops), smoothstepped so the pose neither pops in
    // nor lingers at the ends.
    const float raw = glm::clamp(unit.coverBlend * (1.0f - walk), 0.0f, 1.0f);
    const float b = raw * raw * (3.0f - 2.0f * raw);
    const bool attack = unit.coverKind == 3;  // Leaning on a sill/railing (issue #369).
    const bool flat = unit.coverKind == 1 || attack;
    // The attack position's up/down look (issue #370), -1 (peering down over
    // the edge) .. +1 (crouched, looking up).
    const float pitchT =
        attack ? glm::clamp(unit.facingPitch / tactics::constants::kAttackPitchArc, -1.0f, 1.0f)
               : 0.0f;
    const float lookDown = std::max(0.0f, -pitchT);
    const float lookUp = std::max(0.0f, pitchT);
    const float coverPhase =
        unit.idleElapsed *
            (kTwoPi / (flat ? kCoverLeanLoopSeconds : kCoverCrouchLoopSeconds)) +
        unit.id * 0.73f;
    const auto reach = [](float h, float k) {
      return kUpperLegLength * std::cos(h) + kLowerLegLength * std::cos(h + k);
    };
    const auto curve = [&](const BipedCurve& flatCurve, const BipedCurve& crouchCurve) {
      return glm::radians(SampleLoop(flat ? flatCurve : crouchCurve, coverPhase));
    };
    // Legs: the flat/crouch clip of the pose kind, except that looking up at
    // an attack position (issue #370) eases them toward the crouch clip --
    // the figure drops behind the sill to angle the look upward.
    const auto legCurve = [&](const BipedCurve& flatCurve, const BipedCurve& crouchCurve) {
      return glm::radians(glm::mix(SampleLoop(flat ? flatCurve : crouchCurve, coverPhase),
                                   SampleLoop(crouchCurve, coverPhase), lookUp));
    };
    leftHip = glm::mix(leftHip, legCurve(kLeanLeftHip, kCrouchLeftHip), b);
    rightHip = glm::mix(rightHip, legCurve(kLeanRightHip, kCrouchRightHip), b);
    leftKnee = glm::mix(leftKnee, legCurve(kLeanLeftKnee, kCrouchLeftKnee), b);
    rightKnee = glm::mix(rightKnee, legCurve(kLeanRightKnee, kCrouchRightKnee), b);
    // Keep the lower foot on the ground: drop by the leg length lost.
    const float standing = kUpperLegLength + kLowerLegLength * std::cos(glm::radians(12.0f));
    coverDrop = std::max(0.0f, standing - std::min(reach(leftHip, leftKnee),
                                                   reach(rightHip, rightKnee)));
    const float cy = std::cos(unit.coverYaw - unit.VisualYaw());
    const float sy = std::sin(unit.coverYaw - unit.VisualYaw());
    spineAxis = glm::vec3(sy, 0.0f, -cy);  // Tips +Y toward the wall.
    const float attackLeanDeg =
        kAttackLean + kAttackLeanDownDeg * lookDown - kAttackLeanUpDeg * lookUp;
    spineLean = glm::radians(attack ? attackLeanDeg : (flat ? kFlatCoverLean : kCrouchLean)) * b;
    coverPitch = curve(kLeanSpinePitch, kCrouchSpinePitch) * kCoverSpinePitchScale * b;
    coverShift =
        glm::vec3(cy, 0.0f, sy) *
        ((attack ? 0.16f + 0.10f * lookDown - 0.08f * lookUp : (flat ? 0.10f : 0.04f)) * b);
    if (attack) {
      attackHold = b;
      // The facing may sit up to kAttackArc off the sill normal; only the
      // sagittal component of the lean pitches the barrel. The up/down look
      // (issue #370) then tilts the barrel with the eye line.
      attackPitch = spineLean * cy + unit.facingPitch * b;
    }
  }

  // Tactical peek (issue #291, reworked in PR #371): an in-place peek around
  // the corner -- planted legs, the torso twisting with the turned facing,
  // the spine tipping and the chest shifting out so the drawn head tracks
  // the sim's leaned eye, and the weapon rising with the shot beat's aim
  // pose. Layered after the cover block so the figure cross-fades from its
  // cover pose into the peek stance as the cover blend eases out.
  float legYaw = legTwist;
  float bodyYaw = unit.VisualYaw();
  glm::vec3 peekStep(0.0f);    // World: the whole drawn figure, feet included.
  glm::vec3 peekStride(0.0f);  // Hip-local: half the feet's straddle of the step.
  if (peeking) {
    const float t = unit.peekElapsed;
    constexpr float kOut = tactics::constants::kPeekOutSeconds;
    constexpr float kHold = tactics::constants::kPeekHoldSeconds;
    constexpr float kReturn = tactics::constants::kPeekReturnSeconds;
    float stance, aim;
    if (t < kOut) {
      stance = SmoothStep01(t / 0.35f);
      aim = SmoothStep01(t / kOut);
    } else if (t < kOut + kHold) {
      stance = 1.0f;
      aim = 1.0f;
    } else {
      const float r = glm::clamp((t - kOut - kHold) / kReturn, 0.0f, 1.0f);
      // Ease the whole stance out over the last stretch so the hand-off to
      // the tile's own cover pose (which re-blends after the peek ends)
      // starts from upright instead of popping.
      stance = 1.0f - SmoothStep01((r - 0.7f) / 0.3f);
      aim = 1.0f - SmoothStep01(r);
    }
    const float b = stance;
    // Ready stance: the subtle bent-knee lean clip, alive on the idle
    // clock like the cover poses (no creep -- the feet only move with the
    // peek's own step below, never with the loop).
    const float phase =
        unit.idleElapsed * (kTwoPi / kCoverLeanLoopSeconds) + unit.id * 0.73f;
    const auto sample = [&](const BipedCurve& curve) {
      return glm::radians(SampleLoop(curve, phase));
    };
    leftHip = glm::mix(leftHip, sample(kLeanLeftHip), b);
    rightHip = glm::mix(rightHip, sample(kLeanRightHip), b);
    leftKnee = glm::mix(leftKnee, sample(kLeanLeftKnee), b);
    rightKnee = glm::mix(rightKnee, sample(kLeanRightKnee), b);
    const auto reach = [](float h, float k) {
      return kUpperLegLength * std::cos(h) + kLowerLegLength * std::cos(h + k);
    };
    const float standing = kUpperLegLength + kLowerLegLength * std::cos(glm::radians(12.0f));
    coverDrop = std::max(0.0f, standing - std::min(reach(leftHip, leftKnee),
                                                   reach(rightHip, rightKnee)));
    // How far the body itself swings with the turned sim facing scales with
    // where the corner is. A corner right up against the shoulder (the lean
    // is barely more than the head clearance) is peeked with the body held
    // to kPeekBodyTurnNear -- mostly a head turn and a shoulder poking out,
    // nothing below moving -- while a corner further along the wall opens
    // the cap up to a full turn-around. The sim facing (FOV, aim) is not
    // capped; only the drawn body is.
    const float cornerDist = std::max(0.0f, unit.peekLean - tactics::kPeekHeadClearance);
    const float far01 =
        glm::clamp((cornerDist - kPeekBodyNearDist) /
                       (tactics::kCoverEdgeReach - kPeekBodyNearDist),
                   0.0f, 1.0f);
    // An over-the-top peek (no lean) is a full about-face: stand, turn to the
    // wall, and turn back -- nothing is held to a shoulder-poke cap.
    const float bodyCap =
        unit.peekLean <= 0.0f ? glm::pi<float>()
                              : glm::mix(kPeekBodyTurnNear, glm::pi<float>(), far01);
    // The sim's turn to the wall facing takes the shortest arc, which for
    // one of a tile's two corners winds through the direction pointing
    // *away* from that corner -- drawn as-is the figure rotates away from
    // the corner it is peeking (the odd extra rotation on one peek side).
    // Keep the sweep's magnitude but mirror it onto the corner's side
    // whenever the shortest arc to the wall passes the anti-corner;
    // peekWallYaw stays valid through the pull-back (the sim facing is
    // already restored then), so the unwind retraces the same side.
    const float wallTurn = std::remainder(unit.peekWallYaw - unit.peekLegYaw, kTwoPi);
    const float antiCorner =
        std::remainder(unit.peekYaw + glm::pi<float>() - unit.peekLegYaw, kTwoPi);
    const bool mirrored =
        antiCorner * wallTurn > 0.0f && std::fabs(antiCorner) < std::fabs(wallTurn);
    // The sweep rides the beat's own aim envelope, not VisualYaw: the sim
    // facing snaps to the wall when the beat starts and turnLag closes
    // even a half turn in a fraction of a second, which drew as an instant
    // about-face followed by the lean (PR #371 review). On the envelope
    // the turn eases out *with* the lean over kPeekOutSeconds, holds, and
    // unwinds through the return -- one smooth rotation-and-peek.
    const float swing = (mirrored ? -wallTurn : wallTurn) * aim;
    bodyYaw = unit.peekLegYaw + glm::clamp(swing, -bodyCap, bodyCap);
    // The legs hold the pre-peek heading while the body frame turns toward
    // the wall: the turn reads as a torso twist over the feet. Past the
    // believable twist the feet pivot along (only reachable with the far
    // corner's open cap). No stance ramp here: the swing itself rides the
    // aim envelope, so the correction starts at zero on its own, winds up
    // with the turn, and unwinds to zero through the return before the
    // beat state clears.
    legYaw += glm::clamp(std::remainder(unit.peekLegYaw - bodyYaw, kTwoPi),
                         -kPeekTorsoTwistMax, kPeekTorsoTwistMax);
    // Tip and step the figure so the drawn head travels exactly the sim's
    // lean offset: a spine lean covers the first stretch, and any
    // remainder (a deep lean from a tile further along the wall) is a
    // whole-figure step toward the corner -- feet included, so the legs
    // never shear off the torso (PR #371 review). The feet straddle the
    // step line, corner-side foot leading, so the wider the step the more
    // it reads as one taken stride; everything rides the lean envelope,
    // so the step eases out and back with the lean itself.
    const glm::vec3 worldLean = unit.PeekLeanOffset();
    const float leanDist = glm::length(worldLean);
    const float lever = kHeadCenterHeight - kHipHeight;
    const float leanAngle = std::min(glm::radians(kPeekLeanMaxDegrees),
                                     std::asin(glm::clamp(leanDist / lever, 0.0f, 1.0f)));
    const float cy = std::cos(unit.peekYaw - bodyYaw);
    const float sy = std::sin(unit.peekYaw - bodyYaw);
    spineAxis = glm::vec3(sy, 0.0f, -cy);  // Tips +Y toward the corner side.
    spineLean = leanAngle;  // The out/hold/return envelope is baked into leanDist.
    const float stepDist = std::max(0.0f, leanDist - std::sin(leanAngle) * lever);
    peekStep = glm::vec3(std::cos(unit.peekYaw), 0.0f, std::sin(unit.peekYaw)) * stepDist;
    peekStride = glm::vec3(cy, 0.0f, sy) *
                 ((sy >= 0.0f ? 0.5f : -0.5f) *
                  std::min(stepDist * kPeekStrideSplit, kPeekStrideMax));
    coverPitch = sample(kLeanSpinePitch) * kCoverSpinePitchScale * b;
    coverShift = glm::vec3(0.0f);
    // The weapon comes up as the figure leans out (shouldering a rifle,
    // straightening a pistol), via the shot beat's own raise pose; a real
    // reaction shot mid-peek layers its recoil on top unchanged.
    shot.raise = std::max(shot.raise, aim);
    // A real reaction shot mid-peek still aims at its world target: the
    // aim delta is measured from the drawn body heading, which the cap may
    // have held short of the sim facing.
    if (unit.shootElapsed >= 0.0f) {
      shot.aimYawDelta +=
          std::remainder(unit.VisualYaw() - bodyYaw, kTwoPi) * shot.raise;
    }
  }

  // Phase is authoritative and stops during planning. Lead with one knee
  // on a pull-up, tuck both at the apex and compress on impact.
  float reach = 0.0f;
  if (unit.traversal.Active()) {
    const auto& beat = unit.traversal;
    const float swing = std::sin(glm::pi<float>() * beat.phase);
    const float tuck = beat.Tuck();
    const bool pull = beat.link.kind == tactics::TraversalKind::Climb ||
                      beat.link.kind == tactics::TraversalKind::Window;
    const float lead = pull ? swing : 0.0f;
    const float air = beat.link.kind == tactics::TraversalKind::Jump ? swing : 0.0f;
    reach = lead * (1.0f - SmoothStep01((beat.phase - 0.45f) / 0.5f));
    leftHip = glm::radians(78.0f * tuck + 40.0f * lead + 24.0f * air);
    rightHip = glm::radians(72.0f * tuck - 14.0f * air);
    leftKnee = glm::radians(-12.0f - 110.0f * tuck - 36.0f * lead - 16.0f * air);
    rightKnee = glm::radians(-12.0f - 118.0f * tuck - 38.0f * air);
    coverPitch = glm::radians(34.0f * tuck + 14.0f * lead);
    coverDrop = 0.31f * tuck;
    bob = 0.0f;
    // Jumping and dropping leave the weapon free to fire in mid-air.
    const float heading = unit.shootElapsed >= 0.0f ? unit.VisualYaw() : unit.facingYaw;
    bodyYaw = heading;
    legYaw = 0.0f;
    if (unit.HandsOnLedge()) shot = {};
  }

  const glm::mat4 hipFrame =
      fall * YawFrame(unit.position + peekStep +
                          glm::vec3(0.0f, bob + ride.lift - coverDrop, 0.0f),
                      bodyYaw) *
      glm::rotate(glm::mat4(1.0f), bank, glm::vec3(1.0f, 0.0f, 0.0f)) *
      glm::translate(glm::mat4(1.0f), glm::vec3(coverShift));
  // Everything above the hips (torso, head, arms, weapon) rides the spine.
  // The cover clip's sagittal pitch (hunching forward over the knees in the
  // crouch, a slight slouch in the lean) pivots at the hips like the wall
  // tip. A peek's step (peekStep) already moved the hip frame itself, legs
  // and all, so nothing here shears the upper body off the legs.
  const glm::mat4 figure =
      hipFrame * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, kHipHeight, 0.0f)) *
      glm::rotate(glm::mat4(1.0f), spineLean, spineAxis) *
      glm::rotate(glm::mat4(1.0f), -coverPitch, glm::vec3(0.0f, 0.0f, 1.0f)) *
      glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -kHipHeight, 0.0f)) *
      glm::rotate(glm::mat4(1.0f), -grabLean, glm::vec3(0.0f, 0.0f, 1.0f));

  // Rifle aim blades the torso/shoulders onto the target bearing plus
  // kRifleAimBlade and leans the head to the sight line; both follow
  // shot.raise so idle/run/knockdown are untouched.
  const bool rifleCarry = ClassOf(unit.weapon) != WeaponClass::Handgun;
  // The attack-position hold blades the torso like the aim does: shouldering
  // the rifle over the sill swings the support shoulder forward far enough
  // for its elbow to reach down onto the edge.
  const float torsoYaw =
      rifleCarry ? shot.aimYawDelta + kRifleAimBlade * std::max(shot.raise, attackHold)
                 : 0.0f;
  const glm::mat3 aimRot = glm::mat3(
      glm::rotate(glm::mat4(1.0f), shot.aimYawDelta, glm::vec3(0.0f, -1.0f, 0.0f)));
  glm::vec3 headCenter(0.0f, kHeadCenterHeight, 0.0f);
  if (rifleCarry) {
    headCenter = glm::mix(headCenter, aimRot * kRifleAimHeadCenter, shot.raise);
  }

  FigureParts parts;
  parts.reserve(36);
  // Riding: the trolley rides the cable (kZiplinePostHeight above the
  // foot-to-foot line, so below that in the lifted figure frame), the
  // handlebar hangs as far down its strap as the arms can reach.
  const float cableY = tactics::constants::kZiplinePostHeight - ride.lift;
  const float handleY = std::min(cableY - 0.12f, kShoulderHeight + kUpperArmLength + kLowerArmLength - 0.1f);
  const glm::vec3 handleRight(0.04f, handleY, 0.14f);
  const glm::vec3 handleLeft(0.04f, handleY, -0.14f);
  if (ride.riding) AppendTrolley(&parts, figure, cableY, handleY);
  parts.push_back({EllipsoidModel(
                       figure * glm::rotate(glm::mat4(1.0f), torsoYaw,
                                            glm::vec3(0.0f, -1.0f, 0.0f)),
                       glm::vec3(0.0f, kHipHeight + kTorsoHeight * 0.5f, 0.0f),
                       glm::vec3(kTorsoDepth * 0.5f, kTorsoHeight * 0.56f,
                                 kTorsoWidth * 0.5f)),
                   teamColor});
  parts.push_back({EllipsoidModel(figure, headCenter, glm::vec3(kHeadRadius)), teamColor});

  const glm::mat4 leftThigh = LimbFrame(
      hipFrame, glm::vec3(0.0f, kHipHeight, -kLegSideOffset) - peekStride, leftHip, legYaw);
  const glm::mat4 leftShin = ChildBoneFrame(leftThigh, kUpperLegLength, leftKnee);
  const glm::mat4 rightThigh = LimbFrame(
      hipFrame, glm::vec3(0.0f, kHipHeight, kLegSideOffset) + peekStride, rightHip, legYaw);
  const glm::mat4 rightShin = ChildBoneFrame(rightThigh, kUpperLegLength, rightKnee);
  // Where an IK-solved arm ends up, for the ragdoll's starting pose.
  auto armOut = [&](int elbow, int hand, glm::vec3** e, glm::vec3** h) {
    *e = joints ? &(*joints)[elbow] : nullptr;
    *h = joints ? &(*joints)[hand] : nullptr;
  };
  if (joints) {
    auto at = [&](const glm::mat4& m, float down) {
      return glm::vec3(m * glm::vec4(0.0f, -down, 0.0f, 1.0f));
    };
    (*joints)[kRagHead] = glm::vec3(figure * glm::vec4(headCenter, 1.0f));
    (*joints)[kRagNeck] = glm::vec3(figure * glm::vec4(0.0f, kHipHeight + kTorsoHeight, 0.0f, 1.0f));
    (*joints)[kRagPelvis] = glm::vec3(figure * glm::vec4(0.0f, kHipHeight, 0.0f, 1.0f));
    (*joints)[kRagHipL] = at(leftThigh, 0.0f);
    (*joints)[kRagHipR] = at(rightThigh, 0.0f);
    (*joints)[kRagKneeL] = at(leftShin, 0.0f);
    (*joints)[kRagKneeR] = at(rightShin, 0.0f);
    (*joints)[kRagFootL] = at(leftShin, kLowerLegLength);
    (*joints)[kRagFootR] = at(rightShin, kLowerLegLength);
  }
  parts.push_back({RoundedSegment(leftThigh, kUpperLegLength, kLegRadius), teamColor});
  parts.push_back({JointBall(leftShin, kLegRadius * 0.96f), teamColor});
  parts.push_back({RoundedSegment(leftShin, kLowerLegLength, kLegRadius * 0.94f), teamColor});
  parts.push_back({RoundedSegment(rightThigh, kUpperLegLength, kLegRadius), teamColor});
  parts.push_back({JointBall(rightShin, kLegRadius * 0.96f), teamColor});
  parts.push_back({RoundedSegment(rightShin, kLowerLegLength, kLegRadius * 0.94f), teamColor});

  if (unarmed) {
    // Portrait stance: no weapon, both arms hanging straight down at the
    // sides -- straight, mirror-symmetric about the figure's median plane,
    // like a starfish with the hands lowered.
    constexpr float kRestSplay = glm::radians(25.0f);
    constexpr float kRestElbow = 0.0f;
    for (const float side : {-1.0f, 1.0f}) {
      const glm::mat4 upper =
          LimbFrame(figure, glm::vec3(0.0f, kShoulderHeight, side * kArmSideOffset), 0.0f, 0.0f,
                    -side * kRestSplay);
      const glm::mat4 fore = ChildBoneFrame(upper, kUpperArmLength, kRestElbow);
      parts.push_back({RoundedSegment(upper, kUpperArmLength, kArmRadius), teamColor});
      parts.push_back({JointBall(fore, kArmRadius), teamColor});
      parts.push_back({RoundedSegment(fore, kLowerArmLength, kArmRadius * 0.92f), teamColor});
    }
  } else if (ClassOf(unit.weapon) == WeaponClass::Handgun) {
    // One-handed carry (the original rig): the free left arm hangs/swings
    // with the gait, the gun arm swings too while running, snaps up to a
    // straight horizontal aim for the shot, and the pistol pitches between
    // low-ready (barrel forward while the arm hangs) and aim.
    // A grenade throw uses the free left arm.
    const float leftShoulder =
        unit.throwElapsed >= 0.0f && throwWeight > 0.0f
            ? glm::mix(glm::radians(SampleLoop(kWalkLeftShoulder, unit.walkPhase) * 0.75f) * walk,
                       throwSwing, throwWeight)
            : glm::radians(SampleLoop(kWalkLeftShoulder, unit.walkPhase) * 0.75f) * walk;
    const float rightShoulder =
        glm::radians(SampleLoop(kWalkRightShoulder, unit.walkPhase) * 0.75f) * walk;
    const float leftElbow = glm::mix(
        glm::mix(glm::radians(48.0f),
                 glm::radians(SampleLoop(kWalkLeftElbow, unit.walkPhase) * 0.75f), walk),
        glm::radians(25.0f), throwWeight);
    const float rightElbow = glm::mix(
        glm::radians(45.0f), glm::radians(SampleLoop(kWalkRightElbow, unit.walkPhase) * 0.78f),
        walk);

    // The gun arm's two bones straighten into a single forward line while
    // aiming; recoil layers on the shoulder after that blend. The attack
    // position (coverKind 3) holds the same two-handed stance over the sill
    // between shots, pistol along the facing.
    const float holdUp = std::max(shot.raise, attackHold);
    const float gunArmSwing = glm::mix(rightShoulder, glm::half_pi<float>(), holdUp) +
                              kRecoilArmKick * shot.recoil;
    const float gunElbow = glm::mix(rightElbow, 0.0f, holdUp);
    // Pistol in the hand: tilted 90 degrees so it points forward while the
    // arm hangs (low ready), aligning with the arm as the aim comes up, then
    // flipping up with the recoil.
    const float gunPitch =
        glm::half_pi<float>() * (1.0f - holdUp) + kRecoilMuzzleFlip * shot.recoil;

    // Arm frames are built figure-local (identity base) so the weapon frame
    // can double as the IK target space for the support hand below.
    const glm::vec3 leftShoulderPivot(0.0f, kShoulderHeight, -kArmSideOffset);
    const glm::mat4 leftUpperArm =
        LimbFrame(glm::mat4(1.0f), leftShoulderPivot,
                  glm::mix(leftShoulder, glm::radians(88.0f), reach), 0.0f, kArmSplay);
    const glm::mat4 leftForearm = ChildBoneFrame(leftUpperArm, kUpperArmLength, leftElbow);

    // The gun arm angles inward as the aim comes up so the support hand can
    // reach the grip; negative yawTwist turns it toward the body's center.
    const float inward = -kPistolAimInward * holdUp;
    const glm::mat4 gunUpperArm =
        LimbFrame(glm::mat4(1.0f), glm::vec3(0.0f, kShoulderHeight, kArmSideOffset),
                  gunArmSwing, shot.aimYawDelta + inward, -kArmSplay * (1.0f - shot.raise));
    const glm::mat4 gunForearm = ChildBoneFrame(gunUpperArm, kUpperArmLength, gunElbow);
    if (joints) {
      const glm::mat4 gunLocal = gunForearm;
      (*joints)[kRagShoulderR] = glm::vec3(figure * glm::vec4(0.0f, kShoulderHeight, kArmSideOffset, 1.0f));
      (*joints)[kRagShoulderL] = glm::vec3(figure * glm::vec4(leftShoulderPivot, 1.0f));
      (*joints)[kRagElbowR] = glm::vec3(figure * gunLocal * glm::vec4(0, 0, 0, 1));
      (*joints)[kRagHandR] =
          glm::vec3(figure * gunLocal * glm::vec4(0.0f, -kLowerArmLength, 0.0f, 1.0f));
      (*joints)[kRagElbowL] = glm::vec3(figure * leftForearm * glm::vec4(0, 0, 0, 1));
      (*joints)[kRagHandL] =
          glm::vec3(figure * leftForearm * glm::vec4(0.0f, -kLowerArmLength, 0.0f, 1.0f));
    }
    if (ride.armsUp <= 0.0f) {
      parts.push_back({RoundedSegment(figure * gunUpperArm, kUpperArmLength, kArmRadius),
                       teamColor});
      parts.push_back({JointBall(figure * gunForearm, kArmRadius), teamColor});
      parts.push_back({RoundedSegment(figure * gunForearm, kLowerArmLength, kArmRadius * 0.92f),
                       teamColor});
    }

    // Pistol gripped at the hand (end of the arm). The weapon-local +X
    // (barrel) must run along the pitched hand frame's -Y, which
    // rotate(-90 deg about Z) provides; the wrist counter-yaws the inward
    // arm angle so the barrel stays on the aim bearing, the grip drops so
    // the fist wraps it below the slide, and recoil slides the gun back
    // along the barrel.
    glm::mat4 weaponFrame =
        gunForearm *
        glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -kLowerArmLength, 0.0f)) *
        glm::rotate(glm::mat4(1.0f), gunPitch, glm::vec3(0.0f, 0.0f, 1.0f)) *
        glm::rotate(glm::mat4(1.0f), -glm::half_pi<float>(), glm::vec3(0.0f, 0.0f, 1.0f)) *
        glm::rotate(glm::mat4(1.0f), -inward, glm::vec3(0.0f, -1.0f, 0.0f)) *
        glm::translate(glm::mat4(1.0f),
                       glm::vec3(-kRecoilSlide * shot.recoil, kPistolGripDrop, 0.0f));
    // Riding: the pistol goes to the hip holster while both hands grip the handle.
    weaponFrame[3] = glm::mix(weaponFrame[3], glm::vec4(0.05f, 0.5f, 0.34f, 1.0f), ride.armsUp);
    AppendWeapon(&parts, figure * weaponFrame, unit.weapon, compactWeapon);
    AppendMuzzleFlash(&parts, figure * weaponFrame, unit.weapon, shot.recoil, compactWeapon);

    if (ride.armsUp > 0.0f) {
      const glm::vec3 gunHand =
          glm::vec3(gunForearm * glm::vec4(0.0f, -kLowerArmLength, 0.0f, 1.0f));
      const glm::vec3 swingHand =
          glm::vec3(leftForearm * glm::vec4(0.0f, -kLowerArmLength, 0.0f, 1.0f));
      glm::vec3 *e, *h;
      armOut(kRagElbowR, kRagHandR, &e, &h);
      AppendArmIK(&parts, figure, glm::vec3(0.0f, kShoulderHeight, kArmSideOffset),
                  glm::mix(gunHand, handleRight, ride.armsUp), glm::vec3(-0.3f, -0.6f, 0.8f),
                  teamColor, e, h);
      armOut(kRagElbowL, kRagHandL, &e, &h);
      AppendArmIK(&parts, figure, leftShoulderPivot, glm::mix(swingHand, handleLeft, ride.armsUp),
                  glm::vec3(-0.3f, -0.6f, -0.8f), teamColor, e, h);
    } else if (unit.shootElapsed >= 0.0f || holdUp > 0.0f) {
      // Two-handed firing stance: the support hand leaves its gait swing and
      // clasps the front of the grip as the gun comes up (and rides the
      // recoil with it, since the target lives in the weapon frame).
      const glm::vec3 swingHand =
          glm::vec3(leftForearm * glm::vec4(0.0f, -kLowerArmLength, 0.0f, 1.0f));
      const glm::vec3 supportHand =
          glm::vec3(weaponFrame * glm::vec4(kPistolSupportHandLocal, 1.0f));
      glm::vec3 *e, *h;
      armOut(kRagElbowL, kRagHandL, &e, &h);
      AppendArmIK(&parts, figure, leftShoulderPivot,
                  glm::mix(swingHand, supportHand, holdUp),
                  glm::vec3(-0.6f, -0.8f, -0.3f), teamColor, e, h);
    } else {
      parts.push_back({RoundedSegment(figure * leftUpperArm, kUpperArmLength, kArmRadius),
                       teamColor});
      parts.push_back({JointBall(figure * leftForearm, kArmRadius), teamColor});
      parts.push_back({RoundedSegment(figure * leftForearm, kLowerArmLength,
                                      kArmRadius * 0.92f),
                       teamColor});
    }
  } else {
    // Two-handed rifle carry: the weapon frame is posed from the torso
    // (low-ready across the chest, blending up to a level chest-height aim
    // on the target's bearing), and both arms are IK-solved onto it, so
    // they never swing with the gait -- the distinct "run with rifle" look.
    // A slight yaw sway while running keeps the carry from looking welded.
    const float sway = glm::radians(5.0f) * std::sin(unit.walkPhase) * walk;
    // Low carry sits slightly left of center so the support hand reaches the
    // handguard; the aim grip rises toward the leaned head's sight line.
    const glm::vec3 gripLow(0.26f, 0.75f, -0.02f);
    const glm::vec3 gripAim(0.22f, 1.02f, 0.03f);
    // Attack position (coverKind 3): held level along the facing at sill
    // height between shots, both hands forward on the weapon so the elbows
    // drop onto the edge; a shot still raises it to the sight line.
    const glm::vec3 gripAttack(0.22f, 1.0f, 0.03f);
    // Riding: the rifle is slung muzzle-up across the back.
    const glm::vec3 gripSling(-0.26f, 0.62f, 0.10f);
    const float hold = std::max(shot.raise, attackHold);
    const glm::vec3 gripUp = glm::mix(gripAim, gripAttack, attackHold * (1.0f - shot.raise));
    const glm::vec3 grip = glm::mix(glm::mix(gripLow, gripUp, hold), gripSling, ride.armsUp);
    // rotate(+angle, +Y) yaws the muzzle toward the figure's left (-Z);
    // rotate(+angle, Z) pitches it up.
    const float weaponYaw =
        glm::mix(glm::radians(35.0f) + sway, 0.0f, hold) * (1.0f - ride.armsUp);
    const float carryPitch = glm::mix(glm::radians(-35.0f), attackPitch, attackHold);
    const float weaponPitch = glm::mix(glm::mix(carryPitch, 0.0f, shot.raise) +
                                           kRecoilMuzzleFlip * kRifleRecoilScale * shot.recoil,
                                       glm::radians(80.0f), ride.armsUp);
    // The whole weapon-and-arms assembly twists onto the target's bearing
    // around the torso's vertical axis (same sign convention as facingYaw).
    const glm::mat4 weaponFig =
        glm::rotate(glm::mat4(1.0f), shot.aimYawDelta, glm::vec3(0.0f, -1.0f, 0.0f)) *
        glm::translate(glm::mat4(1.0f), grip) *
        glm::rotate(glm::mat4(1.0f), weaponYaw, glm::vec3(0.0f, 1.0f, 0.0f)) *
        glm::rotate(glm::mat4(1.0f), weaponPitch, glm::vec3(0.0f, 0.0f, 1.0f)) *
        glm::translate(glm::mat4(1.0f),
                       glm::vec3(-kRecoilSlide * kRifleRecoilScale * shot.recoil, 0.0f, 0.0f));
    AppendWeapon(&parts, figure * weaponFig, unit.weapon, compactWeapon);
    AppendMuzzleFlash(&parts, figure * weaponFig, unit.weapon, shot.recoil, compactWeapon);

    glm::vec3 rightHand =
        glm::mix(glm::vec3(weaponFig * glm::vec4(0.0f, -0.03f, 0.0f, 1.0f)), handleRight,
                 ride.armsUp);
    if (throwWeight > 0.0f) {
      // The grenade arm leaves the rifle grip (the left hand keeps the
      // handguard) and sweeps overarm about the shoulder.
      const float reach = (kUpperArmLength + kLowerArmLength) * 0.92f;
      const glm::vec3 throwHand =
          glm::vec3(0.0f, kShoulderHeight, kArmSideOffset) +
          reach * glm::vec3(std::sin(throwSwing), -std::cos(throwSwing), 0.0f);
      rightHand = glm::mix(rightHand, throwHand, throwWeight);
    }
    glm::vec3 leftHand =
        glm::mix(glm::vec3(weaponFig * glm::vec4(WeaponLeftHandLocal(unit.weapon), 1.0f)),
                 handleLeft, ride.armsUp);
    leftHand = glm::mix(leftHand, glm::vec3(0.41f, kShoulderHeight + 0.12f, -kArmSideOffset), reach);
    // The IK shoulders ride the bladed torso (torsoYaw), which swings the
    // left shoulder forward toward the handguard while aiming.
    const glm::mat3 shoulderRot = glm::mat3(
        glm::rotate(glm::mat4(1.0f), torsoYaw, glm::vec3(0.0f, -1.0f, 0.0f)));
    glm::vec3 *e, *h;
    armOut(kRagElbowR, kRagHandR, &e, &h);
    AppendArmIK(&parts, figure,
                shoulderRot * glm::vec3(0.0f, kShoulderHeight, kArmSideOffset), rightHand,
                glm::vec3(-0.2f, -1.0f, 0.5f), teamColor, e, h);
    armOut(kRagElbowL, kRagHandL, &e, &h);
    AppendArmIK(&parts, figure,
                shoulderRot * glm::vec3(0.0f, kShoulderHeight, -kArmSideOffset), leftHand,
                glm::vec3(-0.2f, -1.0f, -0.5f), teamColor, e, h);
    if (joints) {
      (*joints)[kRagShoulderR] =
          glm::vec3(figure * glm::vec4(shoulderRot * glm::vec3(0.0f, kShoulderHeight, kArmSideOffset), 1.0f));
      (*joints)[kRagShoulderL] =
          glm::vec3(figure * glm::vec4(shoulderRot * glm::vec3(0.0f, kShoulderHeight, -kArmSideOffset), 1.0f));
    }
  }
  if (unit.carryingFlag && !compactWeapon) {
    // Stowed backpack-style: pole strapped behind the torso, leaning back
    // slightly, cloth streaming; rides the figure frame so it turns with it.
    AppendFlag(&parts,
               figure * glm::translate(glm::mat4(1.0f), glm::vec3(-0.27f, 0.32f, 0.0f)) *
                   glm::rotate(glm::mat4(1.0f), glm::radians(12.0f), glm::vec3(0.0f, 0.0f, 1.0f)),
               0.6f, /*withFoot=*/false);
  }
  return parts;
}

RagdollPose AnimatedPose(const Unit& unit) {
  Unit standing = unit;
  standing.alive = true;
  standing.knockdownElapsed = -1.0f;
  RagdollPose pose{};
  BuildFigureBase(standing, true, &pose);
  return pose;
}

FigureParts BuildFigureImpl(const Unit& unit, bool compactWeapon) {
  return BuildFigureBase(unit, compactWeapon);
}

FigureParts BuildFigure(const Unit& unit) { return BuildFigureImpl(unit, false); }

FigureParts BuildFigureWireframe(const Unit& unit) { return BuildFigureImpl(unit, true); }

FigureParts BuildFigureRestPose(const Unit& unit) {
  Unit idle;  // Default-constructed: standing idle, nothing in flight.
  idle.id = unit.id;
  idle.team = unit.team;
  idle.weapon = unit.weapon;
  return BuildFigureBase(idle, true, nullptr, /*unarmed=*/true);
}

}  // namespace gfx
