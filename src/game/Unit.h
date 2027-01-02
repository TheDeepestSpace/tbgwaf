#pragma once

#include <cmath>
#include <vector>

#include <glm/glm.hpp>

#include "game/Traversal.h"
#include "game/Weapon.h"

namespace tactics {

// WEGO plan-then-commit round model: during the planning phase both teams
// choose an action for each of their figures, which only records what the
// figure *will* do -- nothing executes until the whole round is committed
// (see GameLogic::CommitRound), at which point every plan on both teams
// plays out together.
// Peek (issue #291): only plannable while the figure stands on a *tactical*
// cover tile (an open corner to lean around, see game/Cover.h). The round's
// whole action: the figure stays planted on its tile, turns its torso toward
// the wall and leans its head out past the corner, holds there exposed
// (seeing -- and being seen/shot -- around the wall; whether it opens fire
// on what it sights is its squad playbook's stationary row, so a peek is
// recon or attack by configuration), and pulls back automatically.
enum class PlannedActionType { None, Move, Shoot, Pass, Throw, Peek };

struct PlannedAction {
  PlannedActionType type = PlannedActionType::None;
  std::vector<glm::vec3> movePath;  // Resolved by NavMesh::FindMovePath.
  std::vector<PathRide> moveRides;  // Zipline and traversal steps within movePath (usually empty).
  // Rides of queuedLegs[i]; may be shorter than queuedLegs (missing = walk only).
  std::vector<std::vector<PathRide>> queuedLegRides;
  // Further legs the player chained after movePath, one per later round.
  // Each leg is a polyline of at most MoveBudget() length that starts where
  // the previous leg (movePath for the first) ends; FinishRound arms the next.
  std::vector<std::vector<glm::vec3>> queuedLegs;
  float endFacingYaw = 0.0f;        // Final facing once the path ends, for type == Move.
  // Final up/down look (issue #370): meaningful only when the path ends at
  // an attack position, where it stays within +-constants::kAttackPitchArc
  // (SetPlannedMovePitch clamps); 0 (level) everywhere else.
  float endFacingPitch = 0.0f;
  int shootTargetId = -1;           // For type == Shoot at a locked-on figure.
  // Free-aim shot (issue #129): type == Shoot with hasAimPoint fires a real
  // ballistic trace from the muzzle toward aimPoint instead of resolving
  // against a locked target. shootTargetId stays -1 for these.
  bool hasAimPoint = false;
  glm::vec3 aimPoint{0.0f};
  // Burst size for type == Shoot (issue #138): how many shots this one
  // action fires, clamped to [1, MaxShotsPerAction(weapon, kRoundDuration)]
  // wherever a plan is recorded or imported. Default 1 keeps every
  // pre-burst scenario/golden unchanged.
  int shots = 1;
  // type == Throw reuses hasAimPoint/aimPoint as the grenade's landing point.
  // Throw only (issue #513): an airburst fuse, seconds from release to the
  // blast, in [kMinThrowFuseSeconds, kGrenadeFuseSeconds) and a multiple of
  // kSimStepSeconds; 0 = the full kGrenadeFuseSeconds fuse (every pre-airburst
  // plan, save and message).
  float throwFuse = 0.0f;
  // For type == Peek (issue #291): which open corner side to step around,
  // 0 = left of the figure facing its wall, 1 = right (see Cover.h's
  // PeekOption). The peek spot itself is re-derived from the live geometry
  // when the round commits; a side no longer open degrades to a Pass.
  int peekSide = 0;
  // Multi-action turns (issue #399): seconds of this action already played
  // out in an earlier round. Zero for anything freshly planned; set on a
  // carried-over action that froze mid-playout at the 5 s mark, so it
  // resumes exactly where it stopped (a peek's lean clock, a burst's
  // schedule). A carried move needs no progress: its path is trimmed to
  // what is left of it.
  float progress = 0.0f;
  // Shoot only, carried bursts: shots of `shots` already fired before the freeze.
  int shotsDone = 0;
};

// What a figure does, on its own, on a tick where at least one living enemy
// is inside its FOV+LOS. A persistent config set outside the turn economy
// it stays in force across rounds
// until the player changes it. Stop/Continue/ShootStop/ShootContinue only
// mean something to a moving figure -- "continue" just keeps executing the
// already-committed path this round; for a stationary figure they behave as
// DoNothing / Shoot.
enum class ReactionAction { DoNothing, Shoot, Stop, Continue, ShootStop, ShootContinue };

inline bool ReactionShoots(ReactionAction a) {
  return a == ReactionAction::Shoot || a == ReactionAction::ShootStop ||
         a == ReactionAction::ShootContinue;
}
inline bool ReactionStops(ReactionAction a) {
  return a == ReactionAction::Stop || a == ReactionAction::ShootStop;
}

// Squad-wide reaction lookup: (moving | stationary) x (some sighted enemy can
// see me back | none can) -> action. One table per team, shared by all of its
// figures.
struct SquadPlaybook {
  ReactionAction table[2][2] = {
      // [moving][canSeeMe]
      {ReactionAction::DoNothing, ReactionAction::Shoot},          // Stationary.
      {ReactionAction::Continue, ReactionAction::ShootContinue},   // Moving.
  };

  // When true, a stationary figure ignores visible enemies that are idle
  // (not mid-move) and only reacts to ones moving into view.
  bool ignoreIdle = false;

  // Take cover on return fire (issue #291): when true, a figure a burst
  // opens fire on (targeted, not merely hit -- a hit already knocks it
  // down) scrambles mid-round to the nearest cover tile it can still reach
  // in the round's remaining window, or just stops if it is already on one.
  // Shots already due on the triggering tick still resolve against the
  // tick-start snapshot; the dive begins on the next tick. At most one dive
  // per figure per round. Cover is enemy-agnostic (any wall).
  bool takeCoverOnFire = false;

  // All-neutral table (never shoots or stops); for tests/scenarios that
  // aren't about reactions.
  static SquadPlaybook Passive() {
    SquadPlaybook pb;
    pb.table[0][0] = pb.table[0][1] = ReactionAction::DoNothing;
    pb.table[1][0] = pb.table[1][1] = ReactionAction::Continue;
    return pb;
  }

  ReactionAction& At(bool moving, bool canSeeMe) { return table[moving ? 1 : 0][canSeeMe ? 1 : 0]; }
  ReactionAction At(bool moving, bool canSeeMe) const {
    return table[moving ? 1 : 0][canSeeMe ? 1 : 0];
  }
  bool operator==(const SquadPlaybook& o) const {
    for (int m = 0; m < 2; ++m)
      for (int s = 0; s < 2; ++s)
        if (table[m][s] != o.table[m][s]) return false;
    return ignoreIdle == o.ignoreIdle && takeCoverOnFire == o.takeCoverOnFire;
  }
  bool operator!=(const SquadPlaybook& o) const { return !(*this == o); }
};

// One drawn piece of a posed figure in world space: the unit sphere (rounded)
// or the unit cube [0,1]^3 under `model`. The HUD frames figures and bodies by
// the projected bounds of these.
struct BodyShape {
  glm::mat4 model{1.0f};
  bool rounded = true;
};

struct Unit {
  int id = -1;
  Team team = Team::Blue;
  glm::vec3 position{0.0f};  // Feet position; unit box spans [position, position + (0,height,0)].
  float facingYaw = 0.0f;    // Radians, measured from +X axis in the XZ plane.
  // Up/down look held at an attack position (issue #370), radians within
  // +-constants::kAttackPitchArc. Negative peers down over the edge
  // (deepening the lean, see LeanOffset); positive looks up (crouching
  // behind the sill). Always 0 away from an attack position; set from the
  // plan's endFacingPitch when a move ends.
  float facingPitch = 0.0f;
  // Visual-only turn animation (issue #237): how far (signed radians,
  // wrapped to [-pi, pi]) the figure's drawn heading still trails the sim's
  // discrete facingYaw. Set by SetFacingYaw, eased to 0 by GameLogic::Update.
  // Stored (and mirrored in snapshots) like walkPhase so live, follower and
  // replay frames all draw the same pose; the sim never reads it.
  float turnLag = 0.0f;
  bool alive = true;
  // Visual-only fall state for a downed unit. Axis is horizontal; tipping
  // around it topples the figure in the shot's direction of travel.
  glm::vec3 knockdownAxis{1.0f, 0.0f, 0.0f};
  float knockdownElapsed = -1.0f;  // Seconds since hit; <0 = not falling.
  // Further hits that land on the figure while it is still falling (visual
  // only): when (knockdownElapsed at the hit) and the horizontal fall axis,
  // same convention as knockdownAxis. The ragdoll applies each as a shove.
  struct KnockdownImpact {
    float at = 0.0f;
    glm::vec3 axis{1.0f, 0.0f, 0.0f};
  };
  std::vector<KnockdownImpact> knockdownImpacts;
  // How far above the ground the figure was when hit (a zipline rider hangs
  // on the cable); the ragdoll falls this far before it lands. 0 = on the ground.
  float knockdownDrop = 0.0f;
  // Momentum a figure killed in mid-crossing carries into its fall (zero
  // otherwise). The ragdoll launches with it on top of the shot impulse.
  glm::vec3 knockdownVelocity{0.0f};
  // A hit ends the ride, but its exact pose still seeds the fall.
  float knockdownRideTravel = -1.0f;
  // Visual-only walk cycle: phase in radians (advances with distance moved,
  // 2*pi per kWalkStrideLength) and a 0..1 blend of how much the walk pose
  // overrides the rest pose (eases toward 1 while a planned move is in
  // flight, back to 0 once it ends).
  float walkPhase = 0.0f;
  float walkBlend = 0.0f;
  // Visual-only climb gait (issue #160): 0..1 blend of how much the stride is
  // the high-knee stepping gait, eased toward 1 while a moving figure stands
  // on a stair-flight WalkSurface (see OnStairSurface) and back to 0 off it.
  // Mirrored in snapshots like walkBlend so followers draw the same climb.
  float climbBlend = 0.0f;
  // Looping clock for the subtle standing pose. Stored per unit so mirrored
  // clients render the same sampled rig pose during execution.
  float idleElapsed = 0.0f;
  // Cover pose (issue #290, derived by GameLogic):
  // pose the figure holds (0 none, 1 back against the wall for tall cover,
  // 2 crouch for low cover), the yaw pointing at the blocker, a 0..1 blend
  // into the pose, and the position the tile was last classified at.
  // The crouch is not just visual (issue #292): CrouchAmount() shrinks
  // Bounds(), SightPosition() and TorsoAimPosition(), so a crouched figure
  // is seen and shot at as the smaller body it actually is.
  // coverTileKind is the tile's geometric classification; coverKind is the
  // pose actually held, which stays 0 while a sighted enemy's shots the
  // blockers cannot stop make the pose useless (issue #292, see
  // GameLogic::UpdateCoverPoses).
  uint8_t coverKind = 0;
  uint8_t coverTileKind = 0;
  float coverYaw = 0.0f;
  float coverBlend = 0.0f;
  glm::vec3 coverFrom{1e9f};
  // Peek beat (issue #291, reworked in PR #371): seconds into an executing
  // peek (<0 = not peeking), the world yaw of the lean from the tile past
  // the corner, how far the head travels at full extension, the world yaw
  // the legs keep while the torso turns (the figure's facing at commit),
  // and the world yaw toward the wall being peeked around (the facing the
  // sim turns to; kept here because the sim restores the facing at the
  // hold's end while the rig still needs the wall through the pull-back to
  // keep the drawn swing on the corner's side). The figure's sim *position
  // never moves*: PeekLeanOffset() below shifts the eye/sight/aim points
  // past the corner on the fixed out/hold/return clock, which is the sim's
  // whole exposure -- the rig draws the matching step-and-lean from the
  // same state. All five are mirrored in snapshots so followers and
  // replays see the identical beat.
  float peekElapsed = -1.0f;
  float peekYaw = 0.0f;
  float peekLean = 0.0f;
  float peekLegYaw = 0.0f;
  float peekWallYaw = 0.0f;
  // Visual-only quick-draw beat: seconds since this figure's shot resolved
  // (<0 = idle) and the world yaw toward the target it fired at, so the gun
  // arm can swing onto the target even when it sits off-center in the FOV.
  float shootElapsed = -1.0f;
  float shootAimYaw = 0.0f;
  TraversalState traversal;
  // Visual-only zipline ride (drives the mount / hang / dismount pose):
  // distance travelled along the cable (<0 = not riding), the cable's
  // length and its slope (rise over run, + = riding uphill).
  float rideTravel = -1.0f;
  float rideLength = 0.0f;
  float rideSlope = 0.0f;
  // Neutral flag (CTF): true while this figure carries it (stowed on its
  // back; derived from GameLogic's flag state), and seconds since it picked
  // the flag up (<0 = none) for the visual reach beat.
  bool carryingFlag = false;
  float grabElapsed = -1.0f;
  // Seconds since this figure began throwing a grenade (<0 = none); visual only.
  float throwElapsed = -1.0f;
  float runSpeed = constants::kMoveSpeed;  // World units per second while moving.
  // Loadout (issue #126): the model in the figure's hands and the carry/aim
  // animation class; since issue #138 also the magazine/fire-interval cap on
  // one shooting action's burst (see WeaponStats). Creation sites assign
  // DefaultWeaponForUnit(id) once the id is known.
  WeaponType weapon = WeaponType::AssaultRifle;
  // Grenade supply (Throw action): a Throw can only be planned while > 0;
  // committing a round with a Throw plan spends one (issue #349).
  int grenades = constants::kStartingGrenades;
  // Presentation only: when alpha > 0 the figure's body is drawn in this
  // color instead of its team's (the squad menu's green figures).
  glm::vec4 bodyColorOverride{0.0f};
  PlannedAction plan;  // This figure's plan for the current/upcoming round commit.
  // Multi-action turns (issue #399). A turn is an ordered chain of actions
  // that play back to back inside the 5 s budget: `carry` (whatever the
  // previous round froze mid-playout, resumed first; never editable),
  // then `planPrefix` (actions planned earlier in this turn's chain, before
  // the one being edited), then `plan` (the last, editable action -- the
  // only one for every single-action turn, so pre-chain code paths are
  // unchanged). See game/ActionChain.h for the timing rules.
  std::vector<PlannedAction> planPrefix;
  std::vector<PlannedAction> carry;

  // A frozen crossing finishes before the next editable action.
  glm::vec3 PlanningPosition() const {
    return alive && traversal.Active() ? traversal.link.to : position;
  }

  // Climbing, vaulting and ladders (issue #559) take both hands: no shooting
  // until the figure is over. Jumps and drops leave it free to fire in mid-air.
  bool HandsOnLedge() const {
    return traversal.link.kind == TraversalKind::Climb ||
           traversal.link.kind == TraversalKind::Window ||
           traversal.link.kind == TraversalKind::Ladder;
  }

  // How far this figure can move in one round's fixed execution window --
  // the length of one planned leg (longer routes are chained leg by leg, see
  // PlannedAction::queuedLegs).
  float MoveBudget() const { return runSpeed * constants::kRoundDuration; }

  // 0..1 how far out an executing peek's lean is right now: eases out over
  // kPeekOutSeconds, holds at 1, eases back over kPeekReturnSeconds. The
  // same smoothstep schedule on both ends, so simulator, followers and the
  // drawn rig always agree on the exposure.
  float PeekLeanBlend() const {
    if (!alive || peekElapsed < 0.0f || peekLean <= 0.0f) return 0.0f;
    const auto smooth = [](float t) {
      t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
      return t * t * (3.0f - 2.0f * t);
    };
    const float t = peekElapsed;
    if (t < constants::kPeekOutSeconds) return smooth(t / constants::kPeekOutSeconds);
    if (t < constants::kPeekOutSeconds + constants::kPeekHoldSeconds) return 1.0f;
    return 1.0f - smooth((t - constants::kPeekOutSeconds - constants::kPeekHoldSeconds) /
                         constants::kPeekReturnSeconds);
  }

  // Lateral world offset of the leaning upper body during a peek (zero
  // otherwise): along peekYaw, up to peekLean at the hold. Added to the
  // eye/sight/aim points below, it *is* the peek's exposure -- the feet
  // (position) never move.
  glm::vec3 PeekLeanOffset() const {
    const float s = PeekLeanBlend();
    if (s <= 0.0f) return glm::vec3(0.0f);
    return glm::vec3(std::cos(peekYaw), 0.0f, std::sin(peekYaw)) * (peekLean * s);
  }

  // The figure's own viewpoint: always standing eye height. A crouched
  // figure still peeks over its blocker, so its outgoing sight (FOV, LOS,
  // the stand-up-when-flanked re-check) never shrinks with the pose --
  // only how others see and hit it does (SightPosition/TorsoAimPosition).
  // A peek leans the eye past the corner (PeekLeanOffset).
  glm::vec3 EyePosition() const {
    return position + LeanOffset() + PeekLeanOffset() +
           glm::vec3(0.0f, constants::kEyeHeight, 0.0f);
  }

  // Forward reach of the attack-position lean (coverKind 3, issue #369): the
  // head and weapon lean out over the sill/railing along the facing, so vision
  // and fire come from the leaned pose. The up/down look (issue #370) steers
  // it: peering down leans further out and dips the eye over the edge (to see
  // close under the obstacle face), looking up pulls back behind the sill and
  // crouches the eye down (clearing an upward sightline through the opening).
  // Blends in with the pose.
  glm::vec3 LeanOffset() const {
    if (!alive || coverKind != 3) return glm::vec3(0.0f);
    const float t = glm::clamp(facingPitch / constants::kAttackPitchArc, -1.0f, 1.0f);
    const float down = glm::max(0.0f, -t), up = glm::max(0.0f, t);
    const float reach = constants::kAttackLeanReach + constants::kAttackLeanDownReach * down -
                        constants::kAttackCrouchPull * up;
    const float rise = -(constants::kAttackLeanDownDip * down + constants::kAttackCrouchDrop * up);
    return (FacingDirection() * reach + glm::vec3(0.0f, rise, 0.0f)) * coverBlend;
  }

  // 0..1 how deep into the crouch pose the body is right now. The lean
  // (coverKind 1) keeps the standing silhouette; only the crouch shrinks it.
  float CrouchAmount() const {
    if (alive && traversal.Active()) return traversal.Tuck();
    return alive && coverKind == 2 ? coverBlend : 0.0f;
  }

  // Where this figure is *sighted and locked onto* by others: the head,
  // sinking from standing eye to crouched head as the pose blends in --
  // and leaning past the corner during a peek, so the peeking head really
  // is spottable (and the lock really is breakable by pulling back).
  glm::vec3 SightPosition() const {
    return position + LeanOffset() + PeekLeanOffset() +
           glm::vec3(0.0f,
                     glm::mix(constants::kEyeHeight, constants::kCrouchEyeHeight, CrouchAmount()),
                     0.0f);
  }

  // Where a locked-on burst at this figure aims (and gates its open-fire
  // LOS): the torso, sinking to the in-cover chest as the pose blends in --
  // the same chest height GameLogic::CoverExposedToSightedEnemy judges, so
  // a pose held because it protects really does block the shots.
  glm::vec3 TorsoAimPosition() const {
    return position + PeekLeanOffset() +
           glm::vec3(0.0f,
                     glm::mix(constants::kTorsoAimHeight, constants::kCrouchChestHeight,
                              CrouchAmount()),
                     0.0f);
  }

  // World position of the gun tip when aiming (see constants::kMuzzle*).
  // Rides the peek lean with the rest of the upper body, so a reaction shot
  // taken mid-peek leaves from past the corner, not from inside the wall.
  glm::vec3 MuzzlePosition() const {
    const glm::vec3 fwd = FacingDirection();
    const glm::vec3 right(-fwd.z, 0.0f, fwd.x);
    return position + LeanOffset() + PeekLeanOffset() + fwd * constants::kMuzzleForward +
           right * constants::kMuzzleSide +
           glm::vec3(0.0f, constants::kMuzzleHeight, 0.0f);
  }

  // The animated heading the body, FoV cone and facing marker are drawn at.
  float VisualYaw() const { return facingYaw - turnLag; }

  // Turns the sim heading, keeping the drawn heading continuous: the angle
  // between old and new facing is added to turnLag (shortest arc) so the
  // visuals rotate there over the next few ticks instead of snapping.
  void SetFacingYaw(float yaw) {
    constexpr float kTwoPi = 6.28318530717958647692f;
    if (yaw == facingYaw) return;
    turnLag = std::remainder(turnLag + (yaw - facingYaw), kTwoPi);
    facingYaw = yaw;
  }

  glm::vec3 FacingDirection() const {
    return glm::vec3(std::cos(facingYaw), 0.0f, std::sin(facingYaw));
  }

  AABB Bounds() const {
    glm::vec3 halfExtents(constants::kUnitHalfWidth, 0.0f, constants::kUnitHalfWidth);
    glm::vec3 base = position - halfExtents;
    // Crouching sinks the box top with the pose blend, so bullets (which
    // trace this box) pass over a figure tucked behind low cover.
    float height = glm::mix(constants::kUnitHeight, constants::kCrouchedHeight, CrouchAmount());
    if (!alive && knockdownElapsed >= 0.0f) {
      // A downed figure collapses: the box sinks to a lying thickness over the
      // tip-over (and to the ground, for a rider shot off the cable) so shots
      // pass through the air it no longer fills.
      constexpr float kLyingHeight = 0.3f;
      const float s = glm::clamp(knockdownElapsed / constants::kKnockdownDuration, 0.0f, 1.0f);
      height = glm::mix(constants::kUnitHeight, kLyingHeight, s);
      base.y -= knockdownDrop;
    }
    glm::vec3 top = glm::vec3(position.x, base.y, position.z) + halfExtents +
                    glm::vec3(0.0f, height, 0.0f);
    return AABB{base, top};
  }

  // The upper body a peek leans past the corner, as its own hit box: chest
  // to head around the leaned points, so bullet/aim rays (which trace
  // Bounds(), still parked on the tile) can also strike what the peek
  // actually exposes. With no lean it sits inside Bounds() and adds nothing.
  AABB PeekLeanBounds() const {
    const glm::vec3 halfExtents(constants::kUnitHalfWidth, 0.0f, constants::kUnitHalfWidth);
    const glm::vec3 chest = position + PeekLeanOffset();
    return AABB{chest - halfExtents + glm::vec3(0.0f, constants::kTorsoAimHeight * 0.75f, 0.0f),
                chest + halfExtents + glm::vec3(0.0f, constants::kUnitHeight, 0.0f)};
  }
};

}  // namespace tactics
