#include "game/House.h"

#include <algorithm>
#include <cmath>

#include "game/Geometry.h"
#include "game/MapRng.h"

namespace tactics {
namespace {

using glm::vec2;

// Local coordinates run along a CCW wall and into the building.
struct Frame {
  vec2 origin, along, inward;
  explicit Frame(const std::vector<vec2>& fp, size_t e)
      : origin(fp[e]), along(glm::normalize(fp[(e + 1) % fp.size()] - origin)),
        inward(-along.y, along.x) {}
  vec2 At(float u, float v) const { return origin + u * along + v * inward; }
  std::vector<vec2> Rect(float a, float b, float front, float back) const {
    return {At(a, front), At(b, front), At(b, back), At(a, back)};
  }
};

// Intersect the horizontal slices at the front and back of a plot. Because
// the lot is convex the entire rectangle between them is safe, including
// the approach to the door. Leave side gardens against skew party walls.
bool PlotSpan(const UrbanParcel& lot, const Frame& frame, float depth, float* lo, float* hi) {
  const auto& fp = lot.footprint;
  *lo = 0;
  *hi = glm::distance(frame.origin, fp[(lot.frontageEdge + 1) % fp.size()]);
  for (size_t i = 0; i < fp.size(); ++i) {
    if (static_cast<int>(i) == lot.frontageEdge) continue;
    const vec2 edge = fp[(i + 1) % fp.size()] - fp[i];
    const vec2 n = glm::normalize(vec2(-edge.y, edge.x));
    const float slope = glm::dot(frame.along, n);
    const float margin = std::abs(slope) > 0.5f ? 0.68f : 0.16f;
    const float offset = glm::dot(frame.origin - fp[i], n) +
                         std::min(0.0f, depth * glm::dot(frame.inward, n)) - margin;
    if (slope > 1e-4f) *lo = std::max(*lo, -offset / slope);
    else if (slope < -1e-4f) *hi = std::min(*hi, -offset / slope);
    else if (offset < 0) return false;
  }
  return *hi - *lo >= 5.8f;
}

}  // namespace

bool FitHouse(const UrbanParcel& lot, BlockCharacter character, uint32_t seed,
              Building* b, HousePlan* plan) {
  if (character == BlockCharacter::Industrial || character == BlockCharacter::Downtown ||
      lot.street == UrbanStreetClass::Highway || lot.depth < 4.75f ||
      b->kind == BuildingKind::Civic || b->kind == BuildingKind::Office) return false;

  // Rows on residential streets, occasional infill among flats on mixed
  // blocks. Keep the tall parts of the skyline and the main roads dense.
  MapRng rng(seed);
  const bool residential = character == BlockCharacter::Residential;
  float chance = residential ? 0.88f : 0.38f;
  if (b->kind != BuildingKind::Residential) chance *= residential ? 0.72f : 0.28f;
  if (b->floorCount > 4) chance *= 0.18f;
  if (!rng.Chance(chance)) return false;

  Frame frame(lot.footprint, lot.frontageEdge);
  const float setback = rng.Float(0.48f, std::min(2.6f, lot.depth - 4.2f));
  float depth = std::min(rng.Float(5.0f, 7.6f), lot.depth - setback - 0.2f);
  float lo, hi;
  while (!PlotSpan(lot, frame, setback + depth, &lo, &hi)) {
    depth -= 0.35f;
    if (depth < 4.0f) return false;
  }
  // A short open garage at one end gives an L-shaped ground floor. Both
  // the driveway and the main entrance stay wholly inside the original lot.
  if (hi - lo > 8.25f && rng.Chance(0.65f)) {
    b->annexEdge = rng.Chance(0.5f) ? 1 : 3;
    plan->wingWidth = rng.Float(2.4f, std::min(3.5f, hi - lo - 5.8f));
    plan->wingDepth = depth * rng.Float(0.63f, 0.95f);
    if (b->annexEdge == 1) hi -= plan->wingWidth;
    else lo += plan->wingWidth;
  }
  const float width = rng.Float(5.8f, std::min(9.2f, hi - lo));
  // Keep broad apartment frontages where an acute corner would squeeze
  // the house into a small fraction of the street edge.
  const float frontage = glm::distance(frame.origin, lot.footprint[(lot.frontageEdge + 1) % lot.footprint.size()]);
  if (width + plan->wingWidth < 0.42f * frontage) return false;
  const float start = rng.Float(lo, hi - width);
  b->footprint = frame.Rect(start, start + width, setback, setback + depth);
  b->kind = BuildingKind::House;
  b->setback = setback;
  b->frontageEdge = 0;
  b->floorCount = rng.Chance(0.68f) ? 2 : 3;
  b->groundFloorHeight = b->floorHeight = rng.Float(2.68f, 2.96f);
  b->exteriorSeed = rng.Int(0, 0x7ffffffe);
  b->style = rng.Int(0, 2);
  plan->preferredStair = rng.Int(1, 3);
  const float limit = width * 0.5f - 2.05f;
  b->doorOffset = rng.Float(-limit, limit);
  plan->stairShift = rng.Float(-0.41f, 0.41f);
  return true;
}

namespace {

// All solids carry the same building id as the shell. Profiled prisms
// share the normal ray, shadow, fracture and support paths with walls.
struct HouseBuilder {
  Scene& scene;
  int index;
  const Building& b;
  MapRng rng;
  Frame front;
  float width, depth;

  HouseBuilder(Scene& scene, int index, const Building& b)
      : scene(scene), index(index), b(b), rng(b.exteriorSeed), front(b.footprint, 0),
        width(glm::distance(b.footprint[0], b.footprint[1])),
        depth(glm::distance(b.footprint[0], b.footprint[3])) {}

  Obstacle& Solid(std::vector<vec2> fp, float bottom, float top,
                  ObstacleKind kind = ObstacleKind::Generic) {
    Obstacle o;
    o.bounds = {{fp[0].x, bottom, fp[0].y}, {fp[0].x, top, fp[0].y}};
    for (vec2 p : fp) {
      o.bounds.min = glm::min(o.bounds.min, glm::vec3(p.x, bottom, p.y));
      o.bounds.max = glm::max(o.bounds.max, glm::vec3(p.x, top, p.y));
    }
    o.building = index;
    o.kind = kind;
    o.footprint = std::move(fp);
    scene.obstacles.push_back(std::move(o));
    return scene.obstacles.back();
  }

  void Roof() {
    const bool gableFront = rng.Chance(0.46f);
    const Frame gable(b.footprint, gableFront ? 0 : 1);
    const float span = gableFront ? width : depth, run = gableFront ? depth : width;
    const float y = b.baseY + b.Height();
    const float rise = std::min(2.8f, span * rng.Float(0.24f, 0.43f));
    const float ridge = span * rng.Float(0.42f, 0.58f);
    const float lip = 0.23f;
    auto& attic = Solid(gable.Rect(-lip, span + lip, -lip, run + lip), y, y + rise);
    const float end = span + 2 * lip;
    attic.profile = {{0, y}, {end, y}};
    const bool gambrel = rng.Chance(0.27f);
    if (gambrel) attic.profile.emplace_back(end * 0.81f, y + rise * 0.68f);
    attic.profile.emplace_back(ridge + lip, y + rise);
    if (gambrel) attic.profile.emplace_back(end * 0.19f, y + rise * 0.68f);

    // Bargeboards follow both ends of the actual roof profile, including
    // the break in pitch on a gambrel. They fall with the attic.
    const int atticId = static_cast<int>(scene.obstacles.size()) - 1;
    for (float v : {-lip, run + lip}) {
      const auto endPoint = [&](vec2 p) {
        const vec2 pos = gable.At(p.x - lip, v);
        return glm::vec3(pos.x, p.y, pos.y);
      };
      for (size_t i = 1; i < attic.profile.size(); ++i) {
        scene.beams.push_back({endPoint(attic.profile[i]),
                               endPoint(attic.profile[(i + 1) % attic.profile.size()]),
                               0.12f, 0.13f, Beam::Paint::White, atticId});
      }
    }

    if (rng.Chance(0.64f)) {
      const float u = ridge + rng.Float(-0.6f, 0.6f), v = run * rng.Float(0.58f, 0.81f);
      const float top = y + rise + rng.Float(0.4f, 0.93f);
      Solid(gable.Rect(u - 0.27f, u + 0.27f, v - 0.33f, v + 0.33f), y, top);
      // The cap is trim on the chimney, above the last load-bearing wall.
      const vec2 p = gable.At(u - 0.34f, v), q = gable.At(u + 0.34f, v);
      scene.beams.push_back({{p.x, top, p.y}, {q.x, top, q.y}, 0.8f, 0.18f,
                             Beam::Paint::Steel, static_cast<int>(scene.obstacles.size()) - 1});
    }
    // A small cross gable on the street-facing pitch.
    if (!gableFront && !gambrel && rng.Chance(0.62f)) {
      const float u = width * rng.Float(0.28f, 0.71f);
      const float head = y + 0.72f * rise;
      auto& dormer = Solid(front.Rect(u - 0.81f, u + 0.81f, 0.24f, ridge), y, head + 0.42f);
      dormer.profile = {{0, y}, {1.62f, y}, {1.62f, head}, {0.81f, head + 0.42f}, {0, head}};
      const int owner = static_cast<int>(scene.obstacles.size()) - 1;
      const auto pane = [&](float u0, float u1, float h) {
        const vec2 a = front.At(u0, 0.21f), q = front.At(u1, 0.21f);
        scene.beams.push_back({{a.x, h, a.y}, {q.x, h, q.y}, 0.06f, 0.46f,
                               Beam::Paint::Steel, owner});
      };
      pane(u - 0.49f, u - 0.04f, head - 0.33f);
      pane(u + 0.04f, u + 0.49f, head - 0.33f);
    }
  }

  void Garage(const HousePlan& plan) {
    if (b.annexEdge < 0) return;
    const bool right = b.annexEdge == 1;
    const float x = right ? width : 0, w = plan.wingWidth;
    const float a = right ? x : x - w, z = a + w;
    const float end = depth - rng.Float(0, 0.14f), start = end - plan.wingDepth;
    const float y = b.baseY, top = y + 2.23f;
    Solid(front.Rect(a, z, end - 0.21f, end), y, top, ObstacleKind::Wall);
    Solid(front.Rect(right ? z - 0.22f : a, right ? z : a + 0.22f, start, end - 0.21f),
          y, top, ObstacleKind::Wall);
    auto& roof = Solid(front.Rect(a, z, start - 0.16f, end), top, top + 0.53f);
    roof.profile = {{0, top}, {w, top}, {w, top + (right ? 0.14f : 0.53f)},
                    {0, top + (right ? 0.53f : 0.14f)}};
  }

  void Garden() {
    // Low garden walls are cover. Keep a wide gap centred on the real
    // doorway and reserve the full garage approach.
    const float gate = width * 0.5f + b.doorOffset;
    const float y = b.baseY, v = -b.setback + 0.09f;
    const float h = rng.Float(0.68f, 1.08f);
    for (bool left : {true, false}) {
      if (!rng.Chance(0.78f)) continue;
      const float a = left ? 0 : gate + 1.17f, z = left ? gate - 1.17f : width;
      Solid(front.Rect(a, z, v, v + 0.15f), y, y + h);
      const int owner = static_cast<int>(scene.obstacles.size()) - 1;
      const vec2 p = front.At(a, v + 0.075f), q = front.At(z, v + 0.075f);
      scene.beams.push_back({{p.x, y + h, p.y}, {q.x, y + h, q.y}, 0.21f, 0.08f,
                             Beam::Paint::White, owner});
      for (vec2 post : {p, q}) {
        scene.beams.push_back({{post.x, y, post.y}, {post.x, y + h + 0.13f, post.y},
                               0.2f, 0.2f, Beam::Paint::White, owner});
      }
    }
  }

  void Rooms() {
    // Run a hall beside the stair on every floor. Divide the remaining
    // strip independently per storey. Short returns enclose bedrooms,
    // longer gaps leave an open living space on the ground floor.
    const Frame stair(b.footprint, b.stairEdge);
    const bool across = b.stairEdge == 2;
    const float length = across ? width : depth;
    const float far = (across ? depth : width) - 0.3f;
    for (int f = 0; f < b.floorCount; ++f) {
      const auto& floor = b.floors[f];
      // Leave the middle of the house free for circulation, especially
      // on deep lots with the stair along a side wall.
      const float hall = std::max(2.87f, (far + 0.3f) * 0.5f + 0.59f) + rng.Float(0, 0.22f);
      const int rooms = length > 7.1f && rng.Chance(f ? 0.78f : 0.37f) ? 3 : 2;
      const auto partition = [&](float a, float z, float v0, float v1) {
        Solid(stair.Rect(a, z, v0, v1), floor.y0, floor.y1 - (f + 1 == b.floorCount ? 0.3f : 0.5f),
              ObstacleKind::Interior);
      };
      float last = 0.3f;
      for (int r = 1; r < rooms; ++r) {
        float u = length * r / rooms + rng.Float(-0.32f, 0.32f);
        // Keep the entry and the space to turn inside it clear.
        if (!f && across) {
          const float door = width * 0.5f - b.doorOffset;
          if (std::abs(u - door) < 1.04f) u = door + (u < door ? -1.04f : 1.04f);
        }
        if (u < last + 1.37f || u > length - 1.67f) continue;
        partition(u - 0.08f, u + 0.08f, hall, far);
        if (far - hall > 1.65f && (f || !across) && rng.Chance(f ? 0.8f : 0.42f)) {
          // Door opens into the common hall, never into another room.
          const float opening = rng.Float(1.15f, std::min(1.6f, u - last - 0.18f));
          partition(last + opening, u - 0.08f, hall, hall + 0.16f);
        }
        last = u + 0.08f;
      }
    }
  }
};

}  // namespace

void FurnishHouse(Scene* scene, int index, const Building& b, const HousePlan& plan) {
  HouseBuilder builder(*scene, index, b);
  builder.Rooms();
  builder.Roof();
  builder.Garage(plan);
  builder.Garden();
}

}  // namespace tactics
