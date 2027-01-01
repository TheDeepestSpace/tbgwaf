#include <cmath>
#include <cstdio>
#include <vector>

#include "game/Cover.h"
#include "game/MapGenerator.h"

using namespace tactics;

static int gFailures = 0;
#define CHECK(expr) \
  do { \
    if (!(expr)) { \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++gFailures; \
    } \
  } while (0)

static Obstacle Box(float x0, float z0, float x1, float z1, float h = 3.0f) {
  Obstacle o;
  o.bounds.min = glm::vec3(x0, 0.0f, z0);
  o.bounds.max = glm::vec3(x1, h, z1);
  return o;
}

int main() {
  // A long wall along z in [0,1], x in [-20,20].
  const std::vector<Obstacle> wall = {Box(-20, 0, 20, 1)};
  CHECK(ClassifyCover(wall, {0, 0, -3}).kind == CoverKind::None);
  const CoverTile flat = ClassifyCover(wall, {0, 0, -0.4f});
  CHECK(flat.kind == CoverKind::Flat);
  CHECK(flat.dirMask & (1u << 2));  // +Z side.
  float yaw = 0;
  ClassifyCover(wall, {0, 0, -0.4f}, &yaw);
  CHECK(yaw > 1.5f && yaw < 1.65f);

  // Near the wall's end: tactical; deep in the wall: flat.
  const std::vector<Obstacle> block = {Box(0, 0, 1.2f, 1)};
  CHECK(ClassifyCover(block, {0.6f, 0, -0.4f}).kind == CoverKind::Tactical);  // Short car-sized block.
  const std::vector<Obstacle> longer = {Box(0, 0, 12, 1)};
  CHECK(ClassifyCover(longer, {6, 0, -0.4f}).kind == CoverKind::Flat);
  CHECK(ClassifyCover(longer, {0.5f, 0, -0.4f}).kind == CoverKind::Tactical);
  // The tactical wedge is cut at 45 degrees from the corner: a spot nearer
  // the corner along the wall than its distance from the wall face is past
  // the cut and only flat.
  CHECK(ClassifyCover(longer, {0.3f, 0, -0.4f}).kind == CoverKind::Flat);
  CHECK(ClassifyCover(longer, {0.3f, 0, -0.2f}).kind == CoverKind::Tactical);

  // Obstacles thinner than a figure (poles, lamps) are never cover; at
  // figure width they are.
  const std::vector<Obstacle> pole = {Box(0, 0, 0.3f, 0.3f, 5.0f)};
  CHECK(ClassifyCover(pole, {0.15f, 0, -0.4f}).kind == CoverKind::None);
  CHECK(CoverZoneRects(pole, 0.0f, 0.7f).empty());
  const std::vector<Obstacle> post = {Box(0, 0, 0.7f, 0.7f, 5.0f)};
  CHECK(ClassifyCover(post, {0.35f, 0, -0.4f}).kind != CoverKind::None);

  // Low blockers (below cover height) and overhead ones don't count.
  CHECK(ClassifyCover({Box(-20, 0, 20, 1, 0.5f)}, {0, 0, -0.4f}).kind == CoverKind::None);
  Obstacle crown = Box(-20, 0, 20, 1);
  crown.bounds.min.y = 2.0f;
  CHECK(ClassifyCover({crown}, {0, 0, -0.4f}).kind == CoverKind::None);

  // Height decides the pose: tall = stand with back to it, low = crouch,
  // and below the 70%-of-crouched-height line it is not cover at all.
  CHECK(!ClassifyCover({Box(-20, 0, 20, 1, 3.0f)}, {0, 0, -0.4f}).crouch);
  CHECK(!ClassifyCover({Box(-20, 0, 20, 1, kCoverStandHeight)}, {0, 0, -0.4f}).crouch);
  CHECK(ClassifyCover({Box(-20, 0, 20, 1, 1.0f)}, {0, 0, -0.4f}).crouch);
  CHECK(ClassifyCover({Box(-20, 0, 20, 1, kCoverMinHeight + 0.01f)}, {0, 0, -0.4f}).kind ==
        CoverKind::Flat);
  CHECK(ClassifyCover({Box(-20, 0, 20, 1, kCoverMinHeight - 0.01f)}, {0, 0, -0.4f}).kind ==
        CoverKind::None);
  // Crouched, no more than 30% of the figure shows above the cover.
  CHECK((kCrouchedHeight - kCoverMinHeight) / kCrouchedHeight <= 0.3f + 1e-4f);

  // Deterministic and map consistent with point classification.
  ReachField f;
  f.minX = -1; f.minZ = -2; f.step = 0.25f; f.nx = 9; f.nz = 9; f.budget = 5;
  f.dist.assign(81, 1.0f);
  f.surfaceY.assign(81, 0.0f);
  const CoverMap a = ComputeCoverMap(longer, f), b = ComputeCoverMap(longer, f);
  bool same = true, any = false;
  for (int i = 0; i < 81; ++i) {
    same &= a.tiles[i].kind == b.tiles[i].kind && a.tiles[i].dirMask == b.tiles[i].dirMask;
    any |= a.tiles[i].kind != CoverKind::None;
  }
  CHECK(same);
  CHECK(any);
  CHECK(a.At(0, 8).kind == ClassifyCover(longer, f.Node(0, 8)).kind);

  // --- Scenarios showcasing various covers ---
  const float kPi = 3.14159265f;

  // Open ground: no cover anywhere near.
  CHECK(ClassifyCover({}, {0, 0, 0}).kind == CoverKind::None);
  CHECK(ClassifyCover(wall, {0, 0, 5}).kind == CoverKind::None);

  // Too far from the wall face (beyond probe distance) is not cover.
  CHECK(ClassifyCover(wall, {0, 0, -1.0f}).kind == CoverKind::None);

  // Wall on the other side faces the opposite way (-Z blocker => yaw ~ -pi/2).
  {
    float y = 0;
    CHECK(ClassifyCover(wall, {0, 0, 1.4f}, &y).kind == CoverKind::Flat);
    CHECK(y < -1.5f && y > -1.65f);
  }

  // Wall facing +X / -X use the matching compass bits and yaw.
  {
    const std::vector<Obstacle> tall = {Box(0, -20, 1, 20)};
    float y = 9;
    const CoverTile t = ClassifyCover(tall, {-0.4f, 0, 0}, &y);
    CHECK(t.kind == CoverKind::Flat);
    CHECK(t.dirMask & (1u << 0));
    CHECK(y > -0.1f && y < 0.1f);
    CHECK(ClassifyCover(tall, {1.4f, 0, 0}, &y).kind == CoverKind::Flat);
    CHECK(y > kPi - 0.1f || y < -kPi + 0.1f);
  }

  // Building corner: tactical is only the stretch of wall leading up to the
  // corner, inside the 45-degree wedge; the corner's diagonal is no cover.
  {
    const std::vector<Obstacle> building = {Box(0, 0, 10, 10)};
    CHECK(ClassifyCover(building, {-0.4f, 0, 5}).kind == CoverKind::Flat);   // Mid-face.
    CHECK(ClassifyCover(building, {-0.4f, 0, 0.5f}).kind == CoverKind::Tactical);  // In the wedge.
    CHECK(ClassifyCover(building, {-0.4f, 0, 0.3f}).kind == CoverKind::Flat);  // Past the 45-degree cut.
    CHECK(ClassifyCover(building, {-0.2f, 0, 0.3f}).kind == CoverKind::Tactical);  // Hugging the wall.
    CHECK(ClassifyCover(building, {-0.4f, 0, -0.4f}).kind == CoverKind::None);  // Diagonally off the corner.
    CHECK(ClassifyCover(building, {-3, 0, -3}).kind == CoverKind::None);
  }

  // Alley between two parallel walls: cover on both sides at once.
  {
    const std::vector<Obstacle> alley = {Box(-20, 0, 20, 1), Box(-20, 2.0f, 20, 3.0f)};
    const CoverTile t = ClassifyCover(alley, {0, 0, 1.5f});
    CHECK(t.kind == CoverKind::Flat);
    CHECK((t.dirMask & (1u << 2)) && (t.dirMask & (1u << 6)));
  }

  // Row of cars with a gap.
  {
    const std::vector<Obstacle> cars = {Box(0, 0, 4, 1.5f, 1.4f), Box(6, 0, 10, 1.5f, 1.4f)};
    CHECK(ClassifyCover(cars, {3.5f, 0, -0.4f}).kind == CoverKind::Tactical);  // Leading up to the gap.
    CHECK(ClassifyCover(cars, {4.3f, 0, -0.4f}).kind == CoverKind::None);     // Diagonally off the car corner.
    CHECK(ClassifyCover(cars, {4.4f, 0, 0.7f}).kind != CoverKind::None);      // Inside the gap, beside a car end.
    CHECK(ClassifyCover(cars, {2.0f, 0, -0.4f}).kind != CoverKind::None);
  }

  // Waist-high barrier is not cover; a tall one next to it is.
  {
    const std::vector<Obstacle> mixed = {Box(-5, 0, 5, 1, 0.6f), Box(-5, 4, 5, 5, 3.0f)};
    CHECK(ClassifyCover(mixed, {0, 0, -0.4f}).kind == CoverKind::None);
    CHECK(ClassifyCover(mixed, {0, 0, 3.6f}).kind == CoverKind::Flat);
  }

  // CoverZoneRects: the schematic rectangles the frontier overlay draws.
  // Solid (tactical) on the band-deep stretch within kCoverEdgeReach of an
  // open corner, striped (flat) along the rest of the face, nothing
  // diagonally past a corner or on open ground.
  {
    // 0 = no rect, 1 = flat, 2 = tactical (tactical wins where rects touch).
    const auto kindAt = [](const std::vector<CoverZoneRect>& rects, float x, float z) {
      int kind = 0;
      for (const CoverZoneRect& r : rects) {
        const glm::vec2 d = glm::vec2(x, z) - r.origin;
        const float s = glm::dot(d, r.along), o = glm::dot(d, r.out);
        if (s < 0.0f || s > r.length || o < 0.0f || o > r.depth) continue;
        if (kind < (r.tactical ? 2 : 1)) kind = r.tactical ? 2 : 1;
      }
      return kind;
    };
    const std::vector<Obstacle> building = {Box(0, 0, 10, 10)};
    const std::vector<CoverZoneRect> rects = CoverZoneRects(building, 0.0f, 0.8f);
    CHECK(rects.size() == 12);  // Per face: corner stretch, middle, corner stretch.
    for (const CoverZoneRect& r : rects) CHECK(r.depth == 0.8f);
    CHECK(kindAt(rects, -0.4f, 5) == 1);      // Mid-face: striped flat mark.
    CHECK(kindAt(rects, -0.75f, 5) == 1);     // Deeper band than gameplay cover.
    CHECK(kindAt(rects, -0.4f, 0.5f) == 2);   // Beside the corner: solid tactical mark.
    CHECK(kindAt(rects, -0.4f, 0.3f) == 2);   // Near the corner, full depth.
    CHECK(kindAt(rects, -0.5f, -0.5f) == 0);  // Corner diagonal: nothing.
    CHECK(kindAt(rects, -2, 5) == 0);         // Open ground.
    // A joint between collinear boxes is not an open end: no tactical
    // stretch beside it, and a short face with open ends both sides is one
    // whole tactical rect.
    const std::vector<Obstacle> joined = {Box(0, 0, 4, 1), Box(4, 0, 8, 1)};
    const std::vector<CoverZoneRect> jr = CoverZoneRects(joined, 0.0f, 0.8f);
    CHECK(kindAt(jr, 3.8f, -0.4f) == 1);  // Beside the joint: still flat.
    CHECK(kindAt(jr, 0.4f, -0.4f) == 2);  // Open left end: tactical.
    const std::vector<CoverZoneRect> car = CoverZoneRects({Box(0, 0, 1.2f, 1)}, 0.0f, 0.8f);
    for (const CoverZoneRect& r : car) CHECK(r.tactical);
  }

  // Unreached nodes in a ReachField stay None even beside a wall.
  {
    ReachField g;
    g.minX = -1; g.minZ = -2; g.step = 0.25f; g.nx = 9; g.nz = 9; g.budget = 5;
    g.dist.assign(81, 1e9f);
    g.surfaceY.assign(81, 0.0f);
    const CoverMap m = ComputeCoverMap(longer, g);
    bool allNone = true;
    for (const CoverTile& t : m.tiles) allNone &= t.kind == CoverKind::None;
    CHECK(allNone);
  }

  // Attack positions (issue #369): only leanable obstacles of elbow height.
  {
    Obstacle rail = Box(-3, 0, 3, 0.4f, 1.0f);
    rail.leanable = true;
    float normal = 0.0f;
    CHECK(ClassifyAttackPosition({rail}, {0, 0, -0.4f}, &normal));
    CHECK(std::fabs(normal - 1.5707963f) < 1e-3f);  // Obstacle lies toward +Z.
    CHECK(!ClassifyAttackPosition({rail}, {0, 0, -2.0f}));   // Too far.
    CHECK(!ClassifyAttackPosition({rail}, {4.0f, 0, 0.2f}));  // Past the face's span.
    CHECK(!ClassifyAttackPosition({rail}, {0, 0, 0.2f}));     // Inside it.
    Obstacle plain = rail;
    plain.leanable = false;
    CHECK(!ClassifyAttackPosition({plain}, {0, 0, -0.4f}));
    Obstacle tooLow = Box(-3, 0, 3, 0.4f, 0.5f);
    tooLow.leanable = true;
    CHECK(!ClassifyAttackPosition({tooLow}, {0, 0, -0.4f}));
    Obstacle tooHigh = Box(-3, 0, 3, 0.4f, 2.0f);
    tooHigh.leanable = true;
    CHECK(!ClassifyAttackPosition({tooHigh}, {0, 0, -0.4f}));
    Obstacle post = Box(0, 0, 0.3f, 0.4f, 1.0f);
    post.leanable = true;
    CHECK(!ClassifyAttackPosition({post}, {0.15f, 0, -0.4f}));
    // Feet on a higher level measure the edge from there.
    CHECK(!ClassifyAttackPosition({rail}, {0, 0.5f, -0.4f}));
  }
  // Facing arc: +-kAttackArc around the normal, wrapping across +-pi.
  {
    const float n = 1.5707963f;
    CHECK(std::fabs(ClampAttackFacing(n + 0.1f, n) - (n + 0.1f)) < 1e-5f);
    CHECK(std::fabs(ClampAttackFacing(n + 1.0f, n) - (n + kAttackArc)) < 1e-5f);
    CHECK(std::fabs(ClampAttackFacing(n - 2.0f, n) - (n - kAttackArc)) < 1e-5f);
    const float pi = 3.14159265f;
    const float wrapped = ClampAttackFacing(-pi + 0.1f, pi);  // 0.1 past the normal.
    CHECK(std::fabs(std::remainder(wrapped - pi, 2.0f * pi) - 0.1f) < 1e-4f);
  }
  // Up/down look (issue #370): clamped to +-kAttackPitchArc.
  {
    CHECK(std::fabs(ClampAttackPitch(0.1f) - 0.1f) < 1e-6f);
    CHECK(std::fabs(ClampAttackPitch(-0.2f) + 0.2f) < 1e-6f);
    CHECK(std::fabs(ClampAttackPitch(2.0f) - constants::kAttackPitchArc) < 1e-6f);
    CHECK(std::fabs(ClampAttackPitch(-2.0f) + constants::kAttackPitchArc) < 1e-6f);
  }
  // --- Tactical peek spots (issue #291) ---
  {
    // Car-sized block, feet near its left (x = 0) corner: exactly one peek
    // option, around that corner. Facing the wall (+Z), stepping toward -X
    // is stepping to the figure's right.
    const std::vector<Obstacle> car = {Box(0, 0, 1.2f, 1)};
    const std::vector<PeekOption> one = PeekOptions(car, {0.3f, 0, -0.25f});
    CHECK(one.size() == 1);
    CHECK(one[0].side == 1);
    CHECK(std::fabs(one[0].lean - (0.3f + kPeekHeadClearance)) < 1e-4f);
    CHECK(std::fabs(one[0].spot.x - (0.3f - (0.3f + kPeekHeadClearance))) < 1e-4f);
    CHECK(std::fabs(one[0].spot.z - (-0.25f)) < 1e-4f);
    CHECK(one[0].wallYaw > 1.5f && one[0].wallYaw < 1.65f);  // Toward +Z.
    CHECK(std::fabs(std::fabs(one[0].stepYaw) - kPi) < 0.01f);  // Lean toward -X.

    // Mid-face and close in: both corners are inside the wedge -> two
    // options, sorted left (side 0) first; left steps +X past x = 1.2.
    const std::vector<PeekOption> both = PeekOptions(car, {0.6f, 0, -0.3f});
    CHECK(both.size() == 2);
    CHECK(both[0].side == 0 && both[1].side == 1);
    CHECK(both[0].spot.x > 1.2f);
    CHECK(both[1].spot.x < 0.0f);

    // A blocker parked on the lean point (but clear of the corner-openness
    // probes, so the tile itself stays tactical) removes the option.
    const std::vector<Obstacle> parked = {Box(0, 0, 1.2f, 1),
                                          Box(-0.62f, -0.5f, -0.32f, -0.1f)};
    CHECK(ClassifyCover(parked, {0.3f, 0, -0.25f}).kind == CoverKind::Tactical);
    CHECK(PeekOptions(parked, {0.3f, 0, -0.25f}).empty());

    // Flat cover (mid-wall, far from any corner) offers nothing to peek
    // around; open ground neither.
    const std::vector<Obstacle> longWall = {Box(-20, 0, 20, 1)};
    CHECK(PeekOptions(longWall, {0, 0, -0.4f}).empty());
    CHECK(PeekOptions(longWall, {0, 0, -5.0f}).empty());

    // Low cover (chest high: the figure crouches behind it) offers the
    // over-the-top peek -- mid-wall as well as at a corner, no lean, facing
    // the wall -- while tall cover and open ground never do.
    const std::vector<Obstacle> lowWall = {Box(-20, 0, 20, 1, 1.2f)};
    const std::vector<PeekOption> over = PeekOptions(lowWall, {0, 0, -0.4f});
    CHECK(over.size() == 1);
    CHECK(over[0].side == kPeekOver);
    CHECK(over[0].lean == 0.0f);
    CHECK(over[0].spot == glm::vec3(0, 0, -0.4f));
    CHECK(over[0].wallYaw > 1.5f && over[0].wallYaw < 1.65f);  // Toward +Z.
    CHECK(PeekOptions(lowWall, {0, 0, -5.0f}).empty());
    const std::vector<Obstacle> lowCar = {Box(0, 0, 1.2f, 1, 1.2f)};
    const std::vector<PeekOption> lowBoth = PeekOptions(lowCar, {0.3f, 0, -0.25f});
    CHECK(lowBoth.size() == 2);  // The corner side, then over (sorted by side).
    CHECK(lowBoth[0].side == 1 && lowBoth[1].side == kPeekOver);

    // Deterministic.
    const std::vector<PeekOption> again = PeekOptions(car, {0.6f, 0, -0.3f});
    CHECK(again.size() == both.size());
    for (size_t i = 0; i < again.size(); ++i) {
      CHECK(again[i].side == both[i].side);
      CHECK(again[i].spot == both[i].spot);
    }
  }

  // Bridge column (issue #418): a tall shaft is a wall (lean at its corner,
  // standing cover); its low wide footing is crouch cover.
  {
    const std::vector<Obstacle> shaft = {Box(0, 0, 1.6f, 1.6f, 6.0f)};
    const CoverTile at = ClassifyCover(shaft, {0.8f, 0, -0.4f});
    CHECK(at.kind != CoverKind::None && !at.crouch);
    CHECK(!PeekOptions(shaft, {0.3f, 0, -0.25f}).empty());
    const float base = MapGeneratorConfig{}.pierBaseHeight;
    const std::vector<Obstacle> footing = {Box(-0.45f, -0.45f, 2.05f, 2.05f, base)};
    const CoverTile low = ClassifyCover(footing, {0.8f, 0, -0.85f});
    CHECK(low.kind != CoverKind::None && low.crouch);
  }

  // Terrain level faces (issue #561): the unseen 0.3-thin nav walls along a
  // cliff (navOnly, kind TerrainCliff) are cover walls on the low side;
  // other nav-only walls (boundary ring, tree stand-ins) stay no cover.
  {
    // A face along x in [0, 8] (z in [0, 0.3]), rising `rise` from the
    // ground on its -z (low) side, in two collinear pieces like the
    // generator's; the level is at z > 0.3.
    const auto cliff = [](float rise) {
      std::vector<Obstacle> pieces = {Box(0, 0, 4, 0.3f, rise), Box(4, 0, 8, 0.3f, rise)};
      for (Obstacle& o : pieces) {
        o.bounds.min.y = -0.15f;
        o.navOnly = true;
        o.kind = ObstacleKind::TerrainCliff;
      }
      return pieces;
    };
    const std::vector<Obstacle> face = cliff(4.7f);
    // Foot of the face: lean (standing) cover, including across the joint.
    const CoverTile lean = ClassifyCover(face, {2, 0, -0.4f});
    CHECK(lean.kind == CoverKind::Flat && !lean.crouch && (lean.dirMask & (1u << 2)));
    CHECK(ClassifyCover(face, {4, 0, -0.4f}).kind == CoverKind::Flat);
    CHECK(PeekOptions(face, {4, 0, -0.4f}).empty());
    CHECK(!CoverZoneRects(face, 0.0f, 0.7f).empty());
    // End of the face: tactical, peek around it (left and right ends).
    CHECK(ClassifyCover(face, {7.6f, 0, -0.3f}).kind == CoverKind::Tactical);
    const std::vector<PeekOption> right = PeekOptions(face, {7.6f, 0, -0.3f});
    CHECK(right.size() == 1 && right[0].side != kPeekOver && right[0].spot.x > 8.0f);
    const std::vector<PeekOption> left = PeekOptions(face, {0.4f, 0, -0.3f});
    CHECK(left.size() == 1 && left[0].spot.x < 0.0f && left[0].side != right[0].side);
    // A ramp or stair beside the face: the face ends where the ramp's side
    // wall turns up the level, so the foot beside it is still a corner.
    std::vector<Obstacle> withRamp = face;
    Obstacle rampSide = Box(7.85f, 0.15f, 8.15f, 6.0f, 4.7f);
    rampSide.bounds.min.y = -0.15f;
    rampSide.navOnly = true;
    rampSide.kind = ObstacleKind::TerrainCliff;
    withRamp.push_back(rampSide);
    CHECK(PeekOptions(withRamp, {7.6f, 0, -0.3f}).size() == 1);
    // The high side, at the brink: no wall behind the figure.
    CHECK(ClassifyCover(face, {2, 4.7f, 0.7f}).kind == CoverKind::None);
    CHECK(PeekOptions(face, {7.6f, 4.7f, 0.6f}).empty());
    // A short step: crouch cover between cover and standing height, none
    // below cover height (it only hides the legs) -- the low-cover rules.
    const CoverTile step = ClassifyCover(cliff(1.0f), {2, 0, -0.4f});
    CHECK(step.kind == CoverKind::Flat && step.crouch);
    CHECK(ClassifyCover(cliff(kCoverMinHeight - 0.2f), {2, 0, -0.4f}).kind == CoverKind::None);
    // Any other nav-only wall is still no cover.
    std::vector<Obstacle> unseen = face;
    for (Obstacle& o : unseen) o.kind = ObstacleKind::Generic;
    CHECK(ClassifyCover(unseen, {2, 0, -0.4f}).kind == CoverKind::None);
    CHECK(PeekOptions(unseen, {7.6f, 0, -0.3f}).empty());
    CHECK(CoverZoneRects(unseen, 0.0f, 0.7f).empty());
  }

  if (gFailures) return 1;
  std::puts("cover_tests passed");
  return 0;
}
