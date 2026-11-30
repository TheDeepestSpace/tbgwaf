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
