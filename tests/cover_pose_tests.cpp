// Cover poses are real joint poses (issue #290): the crouch must lower the
// head with the feet planted, and both poses must lean the head toward the wall.
#include <cmath>
#include <cstdio>

#include "game/Cover.h"
#include "game/Unit.h"
#include "gfx/FigureRig.h"

using namespace tactics;

static int gFailures = 0;
#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++gFailures; \
    } \
  } while (0)

namespace {
// Highest part center = the head.
glm::vec3 Head(const Unit& u) {
  glm::vec3 best(0.0f, -1e9f, 0.0f);
  for (const gfx::FigurePart& p : gfx::BuildFigure(u)) {
    const glm::vec3 c(p.model[3]);
    if (p.primitive == gfx::FigurePrimitive::Rounded && c.y > best.y) best = c;
  }
  return best;
}
}  // namespace

int main() {
  Unit u;
  u.alive = true;
  u.position = glm::vec3(0.0f);
  u.facingYaw = 0.0f;  // Facing +X; the wall is toward +Z (the figure's right).
  u.coverYaw = glm::half_pi<float>();
  const glm::vec3 stand = Head(u);

  u.coverKind = 2;  // Tactical: crouch.
  u.coverBlend = 1.0f;
  const glm::vec3 crouch = Head(u);
  CHECK(crouch.y < stand.y - 0.15f);
  CHECK(crouch.z > stand.z + 0.05f);

  u.coverKind = 1;  // Flat: lean against the wall.
  const glm::vec3 lean = Head(u);
  CHECK(lean.z > stand.z + 0.1f);
  CHECK(lean.y > stand.y - 0.1f);  // Still upright-ish, not crouched.

  // The cover poses are looping retargeted clips, not static poses: the
  // figure keeps breathing/shifting while holding cover.
  u.coverKind = 2;
  const glm::vec3 crouchA = Head(u);
  u.idleElapsed = 0.4f * gfx::kCoverCrouchLoopSeconds;
  const glm::vec3 crouchB = Head(u);
  CHECK(glm::length(crouchB - crouchA) > 1e-3f);
  u.idleElapsed = 0.0f;

  // Attack position (coverKind 3, issue #369): leans forward over the edge
  // (toward the obstacle at +Z here) staying upright, and the eye and muzzle
  // reach out with it; blended out, they are back at the standing spot.
  u.coverKind = 3;
  u.coverBlend = 1.0f;
  u.facingYaw = glm::half_pi<float>();
  u.coverYaw = glm::half_pi<float>();
  {
    Unit s = u;
    s.coverKind = 0;
    s.coverBlend = 0.0f;
    const glm::vec3 headStand = Head(s), headLean = Head(u);
    CHECK(headLean.z > headStand.z + 0.1f);
    CHECK(headLean.y > headStand.y - 0.15f);
    CHECK(u.EyePosition().z > s.EyePosition().z + 0.2f);
    CHECK(u.SightPosition().z > s.SightPosition().z + 0.2f);
    CHECK(u.MuzzlePosition().z > s.MuzzlePosition().z + 0.2f);
    u.coverBlend = 0.0f;
    CHECK(glm::length(u.EyePosition() - s.EyePosition()) < 1e-5f);
  }
  u.facingYaw = 0.0f;
  u.coverYaw = glm::half_pi<float>();

  // The attack hold places the elbows on the sill with the weapon level
  // along the facing (issue #370): the wireframe weapon box (the only Box
  // part) must point forward and horizontal from a grip held out at
  // elbow-rest height -- not the pitched low carry of a figure merely bent
  // over the edge.
  {
    Unit a;
    a.alive = true;
    a.position = glm::vec3(0.0f);
    a.facingYaw = 0.0f;  // Facing +X, sill toward +X.
    a.coverYaw = 0.0f;
    a.coverKind = 3;
    a.coverBlend = 1.0f;
    a.weapon = WeaponType::AssaultRifle;
    const auto WeaponBox = [](const Unit& unit) {
      for (const gfx::FigurePart& p : gfx::BuildFigureWireframe(unit)) {
        if (p.primitive == gfx::FigurePrimitive::Box) return p.model;
      }
      return glm::mat4(0.0f);
    };
    const glm::mat4 held = WeaponBox(a);
    const glm::vec3 barrel = glm::normalize(glm::vec3(held[0]));
    CHECK(barrel.x > 0.9f);              // Along the facing...
    CHECK(std::fabs(barrel.y) < 0.15f);  // ...and level over the edge.
    const glm::vec3 center(held * glm::vec4(0.5f, 0.5f, 0.5f, 1.0f));
    CHECK(center.x > 0.3f);                       // Held out over the sill...
    CHECK(center.y > 0.75f && center.y < 1.15f);  // ...at elbow-rest height.
    Unit s = a;
    s.coverKind = 0;
    s.coverBlend = 0.0f;
    const glm::vec3 carry = glm::normalize(glm::vec3(WeaponBox(s)[0]));
    CHECK(std::fabs(carry.y) > 0.4f);  // Standing low carry stays pitched.

    // The up/down look (issue #370). Pitched down, the figure leans further
    // out over the edge -- eye forward of and below the level hold's -- and
    // the barrel follows the look downward. Pitched up it crouches behind
    // the sill: eye pulled back and dropped, head lower, barrel tilted up.
    Unit down = a;
    down.facingPitch = -constants::kAttackPitchArc;
    Unit up = a;
    up.facingPitch = constants::kAttackPitchArc;
    CHECK(down.EyePosition().x > a.EyePosition().x + 0.1f);
    CHECK(down.EyePosition().y < a.EyePosition().y - 0.05f);
    CHECK(down.MuzzlePosition().x > a.MuzzlePosition().x + 0.1f);
    CHECK(up.EyePosition().x < a.EyePosition().x - 0.05f);
    CHECK(up.EyePosition().y < a.EyePosition().y - 0.2f);
    CHECK(up.SightPosition().y < a.SightPosition().y - 0.2f);
    const glm::vec3 barrelDown = glm::normalize(glm::vec3(WeaponBox(down)[0]));
    const glm::vec3 barrelUp = glm::normalize(glm::vec3(WeaponBox(up)[0]));
    CHECK(barrelDown.y < -0.3f);
    CHECK(barrelUp.y > 0.3f);
    CHECK(Head(down).x > Head(a).x + 0.05f);  // Hanging further out...
    CHECK(Head(up).y < Head(a).y - 0.1f);     // ...vs ducked down behind the sill.
  }

  u.coverKind = 2;
  u.coverBlend = 0.0f;
  CHECK(std::fabs(Head(u).z - stand.z) < 1e-4f);

  // Tactical peek beat (issue #291, reworked in PR #371): a lean plus, when
  // the lean alone cannot cover the distance, a step. Holding, the head has
  // travelled the sim's full lean offset toward the peek side (+Z here) --
  // the drawn head tracks Unit::PeekLeanOffset exactly -- and the pose
  // stays alive across the hold (idle loop). On the way out the head is
  // partway through the same travel.
  u.peekYaw = glm::half_pi<float>();  // Leaning toward +Z (figure's right).
  u.peekLegYaw = u.facingYaw;        // Legs keep the pre-peek heading.
  u.peekWallYaw = u.facingYaw;       // No turn in this beat: facing held.
  u.peekElapsed = tactics::constants::kPeekOutSeconds + 0.2f;  // Holding.
  u.peekLean = 0.0f;  // Same stance with no lean: the travel baseline.
  const glm::vec3 holdBase = Head(u);
  u.peekLean = 0.6f;  // Head travel the sim needs to clear the corner.
  const glm::vec3 hold = Head(u);
  // The drawn head travels the sim's lean offset (lean angle + torso
  // shift), toward +Z only, and stays upright-ish -- nowhere near a crouch.
  CHECK(std::fabs((hold.z - holdBase.z) - 0.6f) < 0.08f);
  CHECK(std::fabs(hold.x - holdBase.x) < 0.15f);
  CHECK(hold.y < holdBase.y - 0.02f);  // Tipped over the lean...
  CHECK(hold.y > stand.y - 0.45f);     // ...not sunk into a crouch.
  u.idleElapsed = 0.4f * gfx::kCoverLeanLoopSeconds;
  CHECK(glm::length(Head(u) - hold) > 1e-3f);  // Alive across the hold.
  u.idleElapsed = 0.0f;
  u.peekElapsed = 0.5f * tactics::constants::kPeekOutSeconds;  // Leaning out.
  const glm::vec3 out = Head(u);
  CHECK(out.z > holdBase.z + 0.1f);
  CHECK(out.z < hold.z - 0.1f);
  u.peekElapsed = -1.0f;
  u.peekLean = 0.0f;
  CHECK(std::fabs(Head(u).y - stand.y) < 1e-4f);
  CHECK(std::fabs(Head(u).z - stand.z) < 1e-4f);

  // The body swing is capped by corner distance (PR #371 review): with the
  // corner right at the shoulder (lean barely past the head clearance) a
  // facing flipped a half-turn draws the body held to a quarter-ish turn --
  // the peek reads as a head turn and a poke out -- while a corner at the
  // far end of the tactical stretch lets the torso swing all the way round.
  u.facingYaw = glm::pi<float>();  // Sim facing flipped toward the wall...
  u.turnLag = 0.0f;                // ...and the drawn heading caught up.
  u.peekWallYaw = u.facingYaw;
  u.weapon = WeaponType::DesertEagle;  // No rifle blade: torso yaw is the body yaw.
  u.peekLegYaw = 0.0f;             // Feet keep the old heading.
  u.peekYaw = glm::half_pi<float>();
  u.peekElapsed = tactics::constants::kPeekOutSeconds + 0.2f;  // Holding.
  const auto torsoYawOf = [](const Unit& unit) {
    // The torso is the first part BuildFigure emits; its model's X column
    // is the figure's forward (scaled). Project onto the ground plane.
    const glm::vec4 fwd = gfx::BuildFigure(unit)[0].model[0];
    return std::atan2(fwd.z, fwd.x);
  };
  u.peekLean = tactics::kPeekHeadClearance + 0.05f;  // Corner at the shoulder.
  const float nearYaw = std::fabs(torsoYawOf(u));
  u.peekLean = tactics::kPeekHeadClearance + tactics::kCoverEdgeReach;  // Far corner.
  const float farYaw = std::fabs(torsoYawOf(u));
  CHECK(nearYaw < glm::radians(130.0f));  // Held short: quarter-to-half turn.
  CHECK(farYaw > glm::radians(150.0f));   // Swung all the way round.
  // Capped body or not, the drawn head still travels the sim's exact lean.
  u.peekLean = 0.0f;
  const glm::vec3 nearBase = Head(u);
  u.peekLean = tactics::kPeekHeadClearance + 0.05f;
  const glm::vec3 nearHold = Head(u);
  CHECK(std::fabs((nearHold.z - nearBase.z) - u.peekLean) < 0.08f);
  CHECK(std::fabs(nearHold.x - nearBase.x) < 0.15f);

  // A deep lean is a step, not a shear (PR #371 review: the legs must
  // never detach from the torso): what the spine lean cannot cover moves
  // the whole figure, feet included, and the feet straddle the step.
  const auto lowestOf = [](const Unit& unit) {
    glm::vec3 best(0.0f, 1e9f, 0.0f);
    for (const gfx::FigurePart& p : gfx::BuildFigure(unit)) {
      const glm::vec3 c(p.model[3]);
      if (c.y < best.y) best = c;
    }
    return best;
  };
  u.peekLean = tactics::kPeekHeadClearance + tactics::kCoverEdgeReach;
  const glm::vec3 farTorso(gfx::BuildFigure(u)[0].model[3]);
  const glm::vec3 farFoot = lowestOf(u);
  CHECK(farFoot.z > 0.3f);  // The feet stepped toward the corner (+Z)...
  CHECK(std::hypot(farTorso.x - farFoot.x, farTorso.z - farFoot.z) < 0.6f);  // ...under the torso.
  // And the head still lands on the sim's exact lean offset.
  CHECK(std::fabs((Head(u).z - nearBase.z) - u.peekLean) < 0.08f);

  // The drawn swing goes out on the corner's side (PR #371 review: the
  // odd "extra rotation" on one peek side): when the sim's shortest-arc
  // turn to the wall facing winds through the anti-corner, the drawn body
  // mirrors the sweep onto the corner's side.
  u.facingYaw = 0.9f * glm::pi<float>();  // Shortest arc from the legs: +.
  u.peekWallYaw = u.facingYaw;
  u.peekLean = tactics::kPeekHeadClearance + tactics::kCoverEdgeReach;  // Open cap.
  u.peekYaw = -glm::half_pi<float>();  // Corner on the other (-) side...
  CHECK(torsoYawOf(u) < -glm::radians(120.0f));  // ...so the swing mirrors.
  u.peekYaw = glm::half_pi<float>();  // Corner on the sim turn's own side:
  CHECK(torsoYawOf(u) > glm::radians(120.0f));  // ...the sweep is kept as-is.

  // The turn rides the peek's own envelope, not turnLag (PR #371 review:
  // the figure whipped around in a blink and only then leaned): even with
  // the sim facing already snapped to the wall (turnLag 0), halfway out
  // the body has swept only part of the wall turn; the full sweep is only
  // reached at the hold.
  const float holdYaw = torsoYawOf(u);
  u.peekElapsed = 0.5f * tactics::constants::kPeekOutSeconds;
  const float midYaw = torsoYawOf(u);
  CHECK(midYaw > glm::radians(30.0f));
  CHECK(midYaw < 0.75f * holdYaw);

  if (gFailures == 0) std::printf("cover pose tests passed\n");
  return gFailures == 0 ? 0 : 1;
}
