#include "game/MapGenerator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <limits>
#include <random>
#include <unordered_map>
#include <vector>

#include "game/Geometry.h"
#include "game/NavMesh.h"
#include "game/Water.h"

namespace tactics {
namespace {

// Rng sub-streams. Every pass draws from its own `Rng(seed ^ constant)` so
// adding or forcing one never reshuffles another (issue #146). New passes
// pick a fresh constant and add a row here.
//
//   constant      pass             draws
//   (seed)        parcels, towers  park/height/gap/junction draws per block, then tower picks
//   0x0ebe7a55u   overpass         presence + layout (ResolveOverpass)
//   0xa17e2d31u   highway plan     artery placement and profile
//   0x5b2a9c47u   highway branch   branch end, ramp fraction/length
//   0xb10c5eedu   street graph     avenues and cross streets
//   0xa2233e18u   terrain presence on/off draw
//   0x7e22ac31u   terrain levels   level-step lines, raised sides, rises
//   0x57544552u   water           basin presence and shape
//   0x3c9d51e7u   highway profile  deck layout against the levels, ramp spots
//   0x6a09e667u   ramp channels   which avenue ramps through each level
//   0x1567e11u    terrain tunnels highway and local road tunnel choices
//   0x1eae1007u   terrain accesses stair flights
//   0x21b1e5a7u   ziplines         roof/anchor selection
//   0xa5c47e75u   archetypes       floors, facade variants
//   0x7d1f0b2du   enterable      which parcels are hollow
//   0x61c88647u   roof access    free-vs-anchored roof stair, bulkhead, wall pick
//   0x3a55196eu   massing          parapets, roof furniture, awnings
//   0xcda412b7u   water tanks      drum proportions and lid pitch
//   0x51f0a3c9u   facades          door spots, stoops, rear platforms, window grids
//   0x6c57f00du   furniture        feature presence, then curb-side item stations/kinds
//   0x8a513d21u   parking meters   metered vs. plain posts per block edge
//   0x4c0b3a7du   cover items    parked cars, bus stops, newsstands, planters, dumpsters
//   0x9e41c7b3u   artery wrecks  artery/branch bus draw, then car clusters (EmitArteryWrecks)
//   0x51674ea1u   traffic control  light-vs-sign draws per junction, street-name corners
//   0x5c71123eu   skyline         height-field waves, per-building floor jitter
//   0x3a27e41bu   extra arteries  how many avenues are widened into arteries, and which
//   0x4c4f4e47u   long blocks      apartment row vs. street-divided block subdivisions
//   0x7d3a94c5u   pier form        T-bent vs twin-column bent draw (ResolvePierForm)
//   0x732fc581u   exterior         facade and rooftop decoration
//   0x74ee270bu   trees            placement, variant, scale, yaw, tint
//   0x5a74db31u   parks            path orientation, width and plaza size
constexpr uint32_t kStreetStream = 0xb10c5eedu;
constexpr uint32_t kPierFormStream = 0x7d3a94c5u;
constexpr uint32_t kRampChannelStream = 0x6a09e667u;
constexpr uint32_t kTunnelStream = 0x01567e11u;
constexpr uint32_t kFurnitureStream = 0x6c57f00du;
constexpr uint32_t kParkingMeterStream = 0x8a513d21u;
constexpr uint32_t kTrafficStream = 0x51674ea1u;
constexpr uint32_t kCoverStream = 0x4c0b3a7du;
constexpr uint32_t kLongBlockStream = 0x4c4f4e47u;
constexpr uint32_t kSkylineStream = 0x5c71123eu;
constexpr uint32_t kExtraArteryStream = 0x3a27e41bu;

constexpr float kPi = 3.14159265358979323846f;
constexpr float kSidewalkHeight = 0.12f;  // Curb: purely visual, well under a step.

// Every urban scene emitter places its output relative to this sampled base.
// Sampling at emission keeps buildings, pavement and spawns on the field.
using GroundY = std::function<float(float, float)>;

// std::mt19937 output is fully specified by the standard, but the
// <random> distributions are not, so draw values by hand to keep a seed's
// output identical across standard libraries.
class Rng {
 public:
  explicit Rng(uint32_t seed) : engine_(seed) {}
  int Int(int lo, int hi) { return lo + static_cast<int>(engine_() % static_cast<uint32_t>(hi - lo + 1)); }
  float Unit01() { return static_cast<float>(engine_() >> 8) / 16777216.0f; }
  float Float(float lo, float hi) { return lo + (hi - lo) * Unit01(); }
  bool Chance(float p) { return Unit01() < p; }

 private:
  std::mt19937 engine_;
};

void AddBuilding(Scene* scene, float x0, float z0, float x1, float z1, float height,
                 const GroundY& groundY) {
  const float baseY = groundY(0.5f * (x0 + x1), 0.5f * (z0 + z1));
  scene->obstacles.push_back(Obstacle{
      AABB{glm::vec3(x0, baseY, z0), glm::vec3(x1, baseY + height, z1)}});
}

// Splits [a, b] into `count` buildings. Junction i (between building i and
// i+1) is a gap of `gapWidth` if gaps[i], else the footprints touch.
// `startGap`/`endGap` shorten the run to leave an opening at that end.
// Calls emit(lo, hi) per building.
template <typename Emit>
void SplitRun(float a, float b, const std::vector<bool>& gaps, float gapWidth, bool startGap,
              bool endGap, Emit emit) {
  if (startGap) a += gapWidth;
  if (endGap) b -= gapWidth;
  const int count = static_cast<int>(gaps.size()) + 1;
  int gapCount = 0;
  for (bool g : gaps) gapCount += g ? 1 : 0;
  const float buildable = (b - a) - gapCount * gapWidth;
  const float each = buildable / static_cast<float>(count);
  float cursor = a;
  for (int i = 0; i < count; ++i) {
    emit(cursor, cursor + each);
    cursor += each;
    if (i < count - 1 && gaps[i]) cursor += gapWidth;
  }
}

// One axis of the street grid: `n` blocks separated by n+1 straight streets
// that fill exactly `total`. Rim streets keep the nominal width; interior
// streets vary. Block sizes vary too, but never drop below the floor.
struct Span { float start, size; };
std::vector<Span> LayoutAxis(int n, float total, const MapGeneratorConfig& c, Rng* rng) {
  std::vector<float> streets(n + 1, c.streetWidth);
  float streetSum = 2.0f * c.streetWidth;
  for (int i = 1; i < n; ++i) {
    streets[i] = c.streetWidth * rng->Float(c.streetWidthMin, c.streetWidthMax);
    streetSum += streets[i];
  }
  const float blockSum = total - streetSum;
  const float extra = std::max(0.0f, blockSum - n * c.minBlockSize);
  std::vector<float> weights(n);
  float weightSum = 0.0f;
  for (int i = 0; i < n; ++i) weightSum += weights[i] = rng->Float(0.5f, 1.5f);
  std::vector<Span> spans;
  float cursor = -total * 0.5f;
  for (int i = 0; i < n; ++i) {
    cursor += streets[i];
    const float size = extra > 0.0f ? c.minBlockSize + extra * weights[i] / weightSum
                                    : blockSum / static_cast<float>(n);
    spans.push_back({cursor, size});
    cursor += size;
  }
  return spans;
}

struct Layout {
  std::vector<Span> xs, zs;
};

Layout LayoutCity(const MapGeneratorConfig& c, Rng* rng) {
  const float total = 2.0f * UrbanMapHalfExtent(c);
  Layout layout;
  layout.xs = LayoutAxis(c.blocksX, total, c, rng);
  layout.zs = LayoutAxis(c.blocksZ, total, c, rng);
  return layout;
}

// A lot is one or more grid cells joined into a single city block (the
// streets between them are built over): a rectangle of 1-3 cells, an
// L of three cells around a 2x2 corner, or an empty open area.
struct Lot {
  int cx0, cx1, cz0, cz1;      // Inclusive cell ranges (the bounding box).
  bool empty = false;          // Open area: sidewalks only, no buildings.
  bool notch = false;          // L-shape: the 2x2 box minus one corner cell.
  bool missingEast = false, missingNorth = false;  // Which corner cell is missing.
};

std::vector<Lot> AssignLots(const MapGeneratorConfig& c, Rng* rng) {
  const int nx = c.blocksX, nz = c.blocksZ;
  std::vector<int> owner(static_cast<size_t>(nx) * nz, -1);
  auto at = [&](int x, int z) -> int& { return owner[x * nz + z]; };
  // The middle east-west street stays open so the spawn rows keep a clear run.
  const int midRow = nz >= 2 ? nz / 2 : -1;
  auto crossesMid = [&](int z0, int z1) { return midRow >= 0 && z0 < midRow && z1 >= midRow; };
  std::vector<Lot> lots;
  auto free = [&](int x0, int x1, int z0, int z1) {
    if (x0 < 0 || z0 < 0 || x1 >= nx || z1 >= nz || crossesMid(z0, z1)) return false;
    for (int x = x0; x <= x1; ++x)
      for (int z = z0; z <= z1; ++z)
        if (at(x, z) >= 0) return false;
    return true;
  };
  auto claim = [&](Lot lot) {
    const int id = static_cast<int>(lots.size());
    for (int x = lot.cx0; x <= lot.cx1; ++x)
      for (int z = lot.cz0; z <= lot.cz1; ++z) {
        const bool missing = lot.notch && x == (lot.missingEast ? lot.cx1 : lot.cx0) &&
                             z == (lot.missingNorth ? lot.cz0 : lot.cz1);
        if (!missing) at(x, z) = id;
      }
    lots.push_back(lot);
  };
  for (int x = 0; x < nx; ++x) {
    for (int z = 0; z < nz; ++z) {
      if (at(x, z) >= 0) continue;
      const float roll = rng->Unit01();
      const bool alongX = rng->Chance(0.5f);
      const int len = rng->Chance(0.3f) ? 3 : 2;
      const int corner = rng->Int(0, 3);
      Lot lot{x, x, z, z};
      if (roll < 0.10f) {
        lot.empty = true;
      } else if (roll < 0.30f) {  // Two or three cells in a row, plus the roads between.
        const int ex = alongX ? x + len - 1 : x, ez = alongX ? z : z + len - 1;
        if (free(x, ex, z, ez)) { lot.cx1 = ex; lot.cz1 = ez; }
      } else if (roll < 0.42f) {  // Three cells at an angle.
        // The 2x2 box anchored at (x, z) with one corner cell dropped; only
        // corners other than the anchor cell itself, which we know is free.
        if (free(x, x + 1, z, z + 1)) {
          lot.cx1 = x + 1; lot.cz1 = z + 1; lot.notch = true;
          lot.missingEast = corner & 1;
          lot.missingNorth = corner & 2;
          if (!lot.missingEast && lot.missingNorth) lot.missingEast = true;  // Keep the anchor.
        }
      }
      claim(lot);
    }
  }
  return lots;
}

float PointSegmentDistance(glm::vec2 p, glm::vec2 a, glm::vec2 b) {
  const glm::vec2 ab = b - a;
  const float denom = glm::dot(ab, ab);
  const float t = denom > 1e-8f ? std::clamp(glm::dot(p - a, ab) / denom, 0.0f, 1.0f) : 0.0f;
  return glm::distance(p, a + ab * t);
}

UrbanBlock MakeUrbanBlock(std::vector<glm::vec2> vertices) {
  if (PolygonSignedArea(vertices) < 0.0f) std::reverse(vertices.begin(), vertices.end());
  UrbanBlock block;
  block.vertices = std::move(vertices);
  block.x0 = block.z0 = std::numeric_limits<float>::infinity();
  block.x1 = block.z1 = -std::numeric_limits<float>::infinity();
  for (const glm::vec2& p : block.vertices) {
    block.x0 = std::min(block.x0, p.x);
    block.x1 = std::max(block.x1, p.x);
    block.z0 = std::min(block.z0, p.y);
    block.z1 = std::max(block.z1, p.y);
  }
  return block;
}

struct BlockAxis {
  glm::vec2 direction{1.0f, 0.0f};
  float lo = 0.0f, hi = 0.0f;
  float depth = 0.0f;
};

// Measures a convex block along the direction of its longest boundary.
// Missing-street blocks are broad rectangles rather than thin wedges, so
// the fill check below keeps acute/sliver polygons out of this treatment.
BlockAxis LongBlockAxis(const std::vector<glm::vec2>& polygon) {
  BlockAxis best;
  float bestSpan = -1.0f;
  for (size_t edge = 0; edge < polygon.size(); ++edge) {
    const glm::vec2 delta = polygon[(edge + 1) % polygon.size()] - polygon[edge];
    const float edgeLength = glm::length(delta);
    if (edgeLength < 1.0e-4f) continue;
    const glm::vec2 axis = delta / edgeLength;
    const glm::vec2 across(-axis.y, axis.x);
    float lo = std::numeric_limits<float>::infinity(), hi = -lo;
    float crossLo = std::numeric_limits<float>::infinity(), crossHi = -crossLo;
    for (const glm::vec2& point : polygon) {
      const float along = glm::dot(axis, point);
      const float cross = glm::dot(across, point);
      lo = std::min(lo, along);
      hi = std::max(hi, along);
      crossLo = std::min(crossLo, cross);
      crossHi = std::max(crossHi, cross);
    }
    if (hi - lo > bestSpan) {
      bestSpan = hi - lo;
      best = {axis, lo, hi, crossHi - crossLo};
    }
  }
  return best;
}

bool IsLongBlock(const UrbanBlock& block, const MapGeneratorConfig& c, BlockAxis* shape) {
  *shape = LongBlockAxis(block.vertices);
  const float length = shape->hi - shape->lo;
  if (length < c.blockSize * 1.65f || shape->depth < c.minBlockSize * 0.55f ||
      length < shape->depth * 1.6f) {
    return false;
  }
  return PolygonArea(block.vertices) >= length * shape->depth * 0.6f;
}

glm::vec2 Rotate(glm::vec2 v, float radians);

// Shortest slab side: five residential windows (1.1 wide, 1.0 gap) across
// with the facade end margins either side.
constexpr float kMinSlabSpan = 5.0f * 1.1f + 4.0f * 1.0f + 2.0f * 0.7f;

// Freestanding apartment slabs for a long block's sidewalk-inset polygon:
// angled across the short dimension, well inside the block. Empty unless at
// least three keep a decent size, so only blocks that really fit a row get one.
std::vector<std::vector<glm::vec2>> ApartmentRowSlabs(const std::vector<glm::vec2>& outer,
                                                      const MapGeneratorConfig& c,
                                                      size_t blockIndex) {
  const BlockAxis shape = LongBlockAxis(outer);
  const float inset = std::min(c.gapWidth * 0.65f, shape.depth * 0.1f);
  std::vector<glm::vec2> buildable = InsetConvexPolygon(outer, inset);
  // Very short corner edges can invert when inset a second time. The first
  // sidewalk inset is still a valid fallback and the smaller rectangles
  // below provide their own edge clearance.
  bool buildableValid = buildable.size() == outer.size() && PolygonSignedArea(buildable) > 0.0f;
  for (size_t i = 0; buildableValid && i < buildable.size(); ++i) {
    const glm::vec2 a =
        buildable[i] - buildable[(i + buildable.size() - 1) % buildable.size()];
    const glm::vec2 b = buildable[(i + 1) % buildable.size()] - buildable[i];
    buildableValid = a.x * b.y - a.y * b.x > 0.0f;
  }
  if (!buildableValid) buildable = outer;
  const glm::vec2 rowAxis = shape.direction;
  const glm::vec2 crossAxis(-rowAxis.y, rowAxis.x);
  float rowLo = std::numeric_limits<float>::infinity(), rowHi = -rowLo;
  float crossLo = std::numeric_limits<float>::infinity(), crossHi = -crossLo;
  for (const glm::vec2& point : buildable) {
    rowLo = std::min(rowLo, glm::dot(rowAxis, point));
    rowHi = std::max(rowHi, glm::dot(rowAxis, point));
    crossLo = std::min(crossLo, glm::dot(crossAxis, point));
    crossHi = std::max(crossHi, glm::dot(crossAxis, point));
  }
  const float length = rowHi - rowLo;
  const float buildableDepth = crossHi - crossLo;
  const float targetPitch = std::max(24.0f, c.blockSize * 0.95f);
  const int count = std::clamp(static_cast<int>(std::floor(length / targetPitch)), 2, 6);
  const float pitch = length / static_cast<float>(count);

  const float lean = glm::radians((blockIndex & 1u) ? 18.0f : -18.0f);
  const glm::vec2 longAxis = Rotate(crossAxis, lean);
  const glm::vec2 shortAxis(-longAxis.y, longAxis.x);
  const float slabWidth = std::min(std::max(c.buildingDepth * 1.2f, kMinSlabSpan), pitch * 0.5f);
  // Leaning slabs stay a clear alley apart along the row.
  const float slabLength = std::min(
      buildableDepth * 0.8f, (pitch - slabWidth * 0.95f - c.gapWidth * 2.0f) / 0.32f);

  // A convex block can taper near an end. Put every centre halfway across
  // its local cross-section and shorten only the slab at that position as
  // needed to keep all four corners inside the inset buildable area.
  auto crossSection = [&](float along, float* lo, float* hi) {
    *lo = std::numeric_limits<float>::infinity();
    *hi = -*lo;
    for (size_t edge = 0; edge < buildable.size(); ++edge) {
      const glm::vec2 a = buildable[edge];
      const glm::vec2 b = buildable[(edge + 1) % buildable.size()];
      const float ta = glm::dot(rowAxis, a), tb = glm::dot(rowAxis, b);
      if (std::fabs(ta - along) < 1.0e-4f) {
        const float across = glm::dot(crossAxis, a);
        *lo = std::min(*lo, across);
        *hi = std::max(*hi, across);
      }
      if (std::fabs(tb - ta) < 1.0e-5f ||
          along < std::min(ta, tb) - 1.0e-4f ||
          along > std::max(ta, tb) + 1.0e-4f) {
        continue;
      }
      const float u = std::clamp((along - ta) / (tb - ta), 0.0f, 1.0f);
      const float across = glm::dot(crossAxis, a + (b - a) * u);
      *lo = std::min(*lo, across);
      *hi = std::max(*hi, across);
    }
    return std::isfinite(*lo) && *hi > *lo;
  };
  auto rectangle = [&](glm::vec2 center, float scale) {
    const glm::vec2 u = longAxis * (slabLength * scale * 0.5f);
    const glm::vec2 v = shortAxis * (slabWidth * 0.5f);  // Width never shrinks.
    return std::vector<glm::vec2>{center - u - v, center + u - v,
                                  center + u + v, center - u + v};
  };
  auto fits = [&](glm::vec2 center, float scale) {
    for (const glm::vec2& corner : rectangle(center, scale)) {
      if (!PointInConvexPolygon(corner, buildable)) return false;
    }
    return true;
  };

  std::vector<glm::vec2> centers;
  std::vector<float> scales;
  for (int i = 0; i < count; ++i) {
    const float along = rowLo + pitch * (static_cast<float>(i) + 0.5f);
    float localCrossLo = 0.0f, localCrossHi = 0.0f;
    if (!crossSection(along, &localCrossLo, &localCrossHi)) continue;
    const glm::vec2 center =
        rowAxis * along + crossAxis * ((localCrossLo + localCrossHi) * 0.5f);
    centers.push_back(center);
    float scale = 1.0f;
    if (!fits(center, scale)) {
      float lo = 0.0f, hi = 1.0f;
      for (int step = 0; step < 12; ++step) {
        const float mid = (lo + hi) * 0.5f;
        if (fits(center, mid)) lo = mid;
        else hi = mid;
      }
      scale = lo;
    }
    scales.push_back(scale);
  }
  std::vector<std::vector<glm::vec2>> slabs;
  // Decent: most of the full length survives and the slab stays elongated.
  auto decentSlab = [&](float scale) {
    return scale >= 0.7f && slabLength * scale >= slabWidth * 1.3f;
  };
  int decent = 0;
  for (const float scale : scales) decent += decentSlab(scale) ? 1 : 0;
  if (decent < 3) return slabs;
  for (size_t i = 0; i < centers.size(); ++i) {
    if (decentSlab(scales[i])) slabs.push_back(rectangle(centers[i], scales[i]));
  }
  return slabs;
}

// --- Hierarchical oblique city (issue #92). ---

constexpr float kGradeY = 0.025f;        // Pavement lift over the base plane (avoids z-fighting).
constexpr float kRoadSampleStep = 3.0f;  // Centerline sampling; short enough for smooth ramps.
// How far an elevated deck end that runs off-map continues past the map
// bounds. Zero: the deck is cut off flush with the map edge.
constexpr float kDeckOverhang = 0.0f;

// Whether this (seed, config) generates terrain levels. Presence has its
// own stream so forcing terrain never reshuffles the rest of a layout.
bool TerrainEnabled(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount <= 0) return false;
  const FeatureToggle& toggle = c.features.terrain;
  if (toggle.mode == FeatureMode::Off) return false;
  if (toggle.mode == FeatureMode::On) return true;
  Rng presence(seed ^ 0xa2233e18u);
  return presence.Chance(toggle.chance);
}

// Presence and layout draws (issue #130) use their own stream so forcing
// either never reshuffles the rest of a seed's layout; both are drawn
// unconditionally for the same reason.
OverpassChoice ResolveOverpass(uint32_t seed, const MapGeneratorConfig& c) {
  Rng rng(seed ^ 0x0ebe7a55u);
  // Terrain levels invite flyovers: a terrain-enabled seed draws presence
  // with a boosted chance. Still one draw, so terrain on/off never shifts
  // the layout draw that follows.
  const float chance = TerrainEnabled(seed, c) ? 1.0f - (1.0f - c.overpassChance) * 0.5f
                                               : c.overpassChance;
  const bool drawnPresence = rng.Chance(chance);
  const auto drawnLayout = static_cast<OverpassLayout>(1 + rng.Int(0, 3));
  OverpassChoice choice;
  choice.elevated = c.elevatedHighway == OverpassMode::Auto ? drawnPresence
                                                            : c.elevatedHighway == OverpassMode::On;
  choice.layout =
      c.overpassLayout == OverpassLayout::Auto ? drawnLayout : c.overpassLayout;
  return choice;
}

// Bent column form (issue #223): one draw per seed from its own stream, so
// forcing a form (or toggling the overpass) never reshuffles anything else.
PierForm ResolvePierForm(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.pierForm != PierForm::Auto) return c.pierForm;
  Rng rng(seed ^ kPierFormStream);
  return rng.Chance(0.5f) ? PierForm::Twin : PierForm::TBent;
}

glm::vec2 Rotate(glm::vec2 v, float radians) {
  const float c = std::cos(radians), s = std::sin(radians);
  return {c * v.x - s * v.y, s * v.x + c * v.y};
}

// Parameter range of origin + t*dir inside the [-half, half]^2 square.
void ClipLineToSquare(glm::vec2 origin, glm::vec2 dir, float half, float* tMin, float* tMax) {
  *tMin = -std::numeric_limits<float>::infinity();
  *tMax = std::numeric_limits<float>::infinity();
  for (int axis = 0; axis < 2; ++axis) {
    const float o = axis ? origin.y : origin.x;
    const float d = axis ? dir.y : dir.x;
    if (std::fabs(d) < 1e-6f) continue;
    const float t0 = (-half - o) / d, t1 = (half - o) / d;
    *tMin = std::max(*tMin, std::min(t0, t1));
    *tMax = std::min(*tMax, std::max(t0, t1));
  }
}

// The through-highway and its branching avenue as straight centerlines, so
// the street grid can carve convex blocks against them exactly.
struct ArterySpec {
  glm::vec2 origin{0.0f}, dir{1.0f, 0.0f}, normal{0.0f, 1.0f};
  float sMin = 0.0f, sMax = 0.0f;  // Boundary-to-boundary params.
  // Sampled range: equals [sMin, sMax] at grade; an elevated end that runs
  // off-map extends kDeckOverhang past its boundary.
  float s0 = 0.0f, s1 = 0.0f;
  float rise0 = 0.0f, rise1 = 0.0f, fall0 = 0.0f, fall1 = 0.0f;  // Overpass profile params.
};

struct BranchSpec {
  glm::vec2 start{0.0f};       // On the map boundary.
  glm::vec2 dir{1.0f, 0.0f};   // Unit, start -> merge.
  float length = 0.0f;
  float width = 0.0f;
  float mergeS = 0.0f;         // Artery parameter of the merge point.
  float riseStart = 0.0f;      // Branch parameter where the on-ramp starts climbing.
  float riseEnd = 0.0f;        // Branch parameter where the on-ramp reaches deck height.
  bool offMap = false;         // Stays at deck height and runs off-map; no ramp.
  float u0 = 0.0f;             // First sampled param; -kDeckOverhang when off-map.
  int side = 1;                // Sign of dot(artery normal, branch - artery origin).
};

struct HighwayPlan {
  ArterySpec artery;
  bool elevated = false;
  OverpassLayout layout = OverpassLayout::RampUpRampDown;
  bool hasBranch = false;
  BranchSpec branch;
  // Branch draws made before the terrain is known (same stream order as
  // ever, so a flat city keeps its layout): merge fraction and turn.
  float mergeUnit = 0.0f, turn = 0.0f;
  int preferredTurn = 1;
};

// The overpass deck between its rise and fall ramps, as the legacy layouts
// place them on a flat city. A ramp a layout never takes is parked far
// outside the sampled range, so the shared smoothstep profile formula
// (rise minus fall) applies unchanged to every layout.
void ApplyLegacyLayout(ArterySpec* artery, OverpassLayout layout) {
  ArterySpec& a = *artery;
  const float length = a.sMax - a.sMin;
  const float far = 100.0f * length;
  a.s0 = a.sMin;
  a.s1 = a.sMax;
  a.rise0 = a.sMin + 0.10f * length;
  a.rise1 = a.sMin + 0.36f * length;
  a.fall0 = a.sMin + 0.64f * length;
  a.fall1 = a.sMin + 0.90f * length;
  switch (layout) {
    case OverpassLayout::Auto:  // Resolved by the caller; both ramps on-map.
    case OverpassLayout::RampUpRampDown:
      break;
    case OverpassLayout::Through:
      a.s0 = a.sMin - kDeckOverhang;
      a.s1 = a.sMax + kDeckOverhang;
      a.rise0 = -far;
      a.rise1 = -far + 1.0f;
      a.fall0 = far;
      a.fall1 = far + 1.0f;
      break;
    case OverpassLayout::EnterRampUp:
      a.s1 = a.sMax + kDeckOverhang;
      a.rise0 = a.sMin + 0.22f * length;
      a.rise1 = a.sMin + 0.52f * length;
      a.fall0 = far;
      a.fall1 = far + 1.0f;
      break;
    case OverpassLayout::EnterRampDown:
      a.s0 = a.sMin - kDeckOverhang;
      a.rise0 = -far;
      a.rise1 = -far + 1.0f;
      a.fall0 = a.sMin + 0.48f * length;
      a.fall1 = a.sMin + 0.78f * length;
      break;
  }
}

// First half of the highway plan: the artery line, the overpass draw and
// the branch draws. The deck profile and the branch itself are settled by
// FinishHighwayPlan once the terrain levels are known.
HighwayPlan BeginHighwayPlan(uint32_t seed, const MapGeneratorConfig& c) {
  Rng rng(seed ^ 0xa17e2d31u);
  const float half = UrbanMapHalfExtent(c);
  HighwayPlan plan;
  const OverpassChoice overpass = ResolveOverpass(seed, c);
  plan.elevated = overpass.elevated;
  plan.layout = overpass.layout;
  ArterySpec& artery = plan.artery;
  // One draw per statement: the order two draws in one expression run in is
  // up to the compiler, and the server and the web client must agree.
  const float angleSize = glm::radians(rng.Float(11.0f, 21.0f));
  const float angle = angleSize * (rng.Chance(0.5f) ? 1.0f : -1.0f);
  artery.dir = glm::vec2(std::cos(angle), std::sin(angle));
  artery.normal = glm::vec2(-artery.dir.y, artery.dir.x);
  artery.origin = artery.normal * (half * rng.Float(-0.12f, 0.12f));
  ClipLineToSquare(artery.origin, artery.dir, half, &artery.sMin, &artery.sMax);
  ApplyLegacyLayout(&artery, plan.elevated ? plan.layout : OverpassLayout::RampUpRampDown);
  plan.hasBranch = c.arteryCount >= 2 || plan.elevated;
  // Branch draws happen unconditionally so toggling the branch or the deck
  // never reshuffles the rest of a seed's layout.
  plan.mergeUnit = rng.Unit01();
  plan.preferredTurn = rng.Chance(0.5f) ? 1 : -1;
  plan.turn = glm::radians(rng.Float(30.0f, 44.0f));
  return plan;
}

float SmoothStep01(float t) {
  t = std::clamp(t, 0.0f, 1.0f);
  return t * t * (3.0f - 2.0f * t);
}

// --- Map-spanning terrain levels (issue #155). ---
//
// Terrain comes first. A terrain-enabled seed raises whole portions of the
// map behind sheer cliffs: each level step is a straight line crossing
// the entire map, roughly perpendicular to the artery. A narrow strip on
// its low side (a stair strip and a walkway) is carved
// between the blocks, so no block straddles a wall and no street is owed
// to it; the local streets are drawn independently and may run into a
// wall or ramp through it. Steps stack where raised sides overlap,
// nesting tiers at different heights. The tiers are sharp: no rolling
// noise. The highway profile is planned against the walls
// (FinishHighwayPlan), and stairs climb each wall along its face.

constexpr uint32_t kTerrainStream = 0x7e22ac31u;
constexpr uint32_t kHighwayProfileStream = 0x3c9d51e7u;
constexpr float kRampGrade = 0.30f;   // Max rise/run of a road ramping through a wall.
constexpr float kDeckGrade = 0.22f;   // Rise/run of an overpass ramp.
constexpr float kStairGrade = 0.80f;  // Along-wall stair flight.
constexpr float kStepBlend = 0.02f;   // A level step is sheer: no grid sample lands on its feather.
constexpr float kFlightWidth = 2.4f;  // Stair flight hugging the cliff on its low side.
constexpr float kLanding = 2.4f;      // Flat landing at the flight's head, at the level's height.
constexpr float kFlightMargin = 1.5f; // Clear cliff line past a stair's ends.
// A level edge is a block boundary like a street: a band this wide, centered
// on the step line, is carved from the blocks on both sides, so sidewalk
// rings and buildings keep a street's setback from the cliff. The low half
// holds the stairs.
constexpr float kLevelBand = 6.4f;
// Heightfield spacing. A cliff smears over one cell on each side of its step
// line, and figures may stand anywhere the nav wall's padded band (half-width
// kNavHalfWidth + constants::kNavWallPad = 0.25) doesn't block, so the smear
// must fit inside that band or figures near a brink stand on interpolated
// (sunken) heights.
constexpr float kGroundStep = 0.25f;
constexpr float kDeckClearMargin = 8.0f;  // Deck at full height this far either side of a wall it flies over.
constexpr float kDeckUnderClearance = 2.2f;  // Headroom a deck keeps over any tier beneath it.
constexpr float kFlatMargin = 9.0f;       // Flat corridor either side of a wall ramped through at grade.

// A ramped opening through one wall where an avenue crosses it: inside the
// across-band around `foot + t * along` (for t up to `length` past the
// edge), the wall's step becomes a linear climb over `length` instead of a
// sharp cliff. The crossing lies on one straight stretch of the edge, whose
// line `dot(n, p) = d0` (n toward the raised side) the climb is measured
// from.
struct TerrainChannel {
  glm::vec2 foot{0.0f}, along{0.0f, 1.0f};  // `along` points at the raised side.
  float width = 0.0f, length = 1.0f;
  glm::vec2 n{0.0f, 1.0f};
  float d0 = 0.0f;
  size_t seg = 0;  // The edge segment it crosses.
};

// A stair attached along the cliff face, on the low side: a straight flight
// at kStairGrade, then a flat landing (kLanding) at the level's height.
// Movement follows these planar grades in the heightfield; the renderer
// draws the same shape as one extruded wedge. A flight and its landing lie
// on one straight stretch of the edge.
struct TerrainFlight {
  float tFoot = 0.0f;  // Edge arclength param of the foot.
  float dir = 1.0f;    // Climbs toward increasing (+1) or decreasing (-1) t.
  float run = 1.0f;    // Flight length along the wall (rise / kStairGrade).
  glm::vec2 foot{0.0f};             // The foot's point on the edge.
  glm::vec2 along{1.0f, 0.0f};      // Unit climb direction along the edge.
  glm::vec2 n{0.0f, 1.0f};          // Unit normal of its stretch toward the raised side.
};

// Liang-Barsky: clips the param range [*t0, *t1] of o + t*d to the square.
bool ClipParamToSquare(glm::vec2 o, glm::vec2 d, float half, float* t0, float* t1) {
  for (int axis = 0; axis < 2; ++axis) {
    const float oa = axis == 0 ? o.x : o.y, da = axis == 0 ? d.x : d.y;
    if (std::fabs(da) < 1e-9f) {
      if (std::fabs(oa) > half) return false;
      continue;
    }
    float a = (-half - oa) / da, b = (half - oa) / da;
    if (a > b) std::swap(a, b);
    *t0 = std::max(*t0, a);
    *t1 = std::min(*t1, b);
  }
  return *t1 > *t0;
}

void MergeIntervals(std::vector<std::pair<float, float>>* intervals) {
  std::sort(intervals->begin(), intervals->end());
  std::vector<std::pair<float, float>> merged;
  for (const auto& i : *intervals) {
    if (!(i.second > i.first)) continue;
    if (!merged.empty() && i.first <= merged.back().second) {
      merged.back().second = std::max(merged.back().second, i.second);
    } else {
      merged.push_back(i);
    }
  }
  *intervals = std::move(merged);
}

// Param interval of o + t*d within `radius` of segment [a, b] (empty: an
// inverted pair). The capsule is convex, so the set is one interval.
std::pair<float, float> LineCapsuleInterval(glm::vec2 o, glm::vec2 d, glm::vec2 a, glm::vec2 b,
                                            float radius) {
  float lo = std::numeric_limits<float>::infinity(), hi = -lo;
  // Each disc end.
  for (const glm::vec2 c : {a, b}) {
    const glm::vec2 rel = o - c;
    const float bq = glm::dot(rel, d), cq = glm::dot(rel, rel) - radius * radius;
    const float disc = bq * bq - cq;
    if (disc < 0.0f) continue;
    const float r = std::sqrt(disc);
    lo = std::min(lo, -bq - r);
    hi = std::max(hi, -bq + r);
  }
  // The rectangle between them.
  const glm::vec2 e = b - a;
  const float length = glm::length(e);
  if (length > 1e-6f) {
    const glm::vec2 ed = e / length, en(-ed.y, ed.x);
    float t0 = -std::numeric_limits<float>::infinity(), t1 = -t0;
    bool empty = false;
    const auto clip = [&](glm::vec2 n, float lo0, float hi0) {
      const float f = glm::dot(n, o - a), slope = glm::dot(n, d);
      if (std::fabs(slope) < 1e-9f) {
        if (f < lo0 || f > hi0) empty = true;
        return;
      }
      float x = (lo0 - f) / slope, y = (hi0 - f) / slope;
      if (x > y) std::swap(x, y);
      t0 = std::max(t0, x);
      t1 = std::min(t1, y);
    };
    clip(en, -radius, radius);
    clip(ed, 0.0f, length);
    if (!empty && t1 > t0) {
      lo = std::min(lo, t0);
      hi = std::max(hi, t1);
    }
  }
  return {lo, hi};
}

// One level edge (issue #517): a bent polyline, a graph over the main axis
// `dir` (see TerrainWall), its end segments continuing as rays. Positions
// along it are arclength params from the first vertex (negative before it,
// past the last one along the end ray).
struct TerrainWallSpec {
  glm::vec2 origin{0.0f}, dir{1.0f, 0.0f};  // Main axis; origin on the edge at the artery crossing.
  glm::vec2 raisedN{0.0f, 1.0f};            // Unit main-axis normal toward the raised side.
  glm::vec2 lineOrigin{0.0f};               // == origin.
  std::vector<glm::vec2> pts;               // The edge, ordered along `dir`.
  std::vector<float> arc;                   // Arclength at each vertex.
  float rise = 0.0f;
  bool bank = false;                        // Sheer water step, never ramped or tunnelled.
  float cutWidth = 0.0f;                    // Band carved from the blocks around the edge.
  float arteryS = 0.0f;                     // Artery param of the street crossing.
  bool arteryRamp = false;                  // Artery ramps through (vs deck flying over).
  bool branchRamp = false;                  // Same for the branch, when it crosses.
  float branchU = -1000.0f;                 // Branch param of the crossing, if any.
  std::vector<TerrainChannel> channels;     // Filled by the terrain emitter.
  std::vector<TerrainFlight> flights;       // Likewise.
  std::vector<std::pair<float, float>> gaps;  // Edge arclength intervals left open.

  // Per-segment frames, filled by Finish(): unit direction, unit normal
  // toward the raised side, that line's offset, and each vertex's position
  // along the main axis.
  std::vector<glm::vec2> segDir, segN;
  std::vector<float> segD, us;

  void Finish() {
    arc.assign(pts.size(), 0.0f);
    for (size_t i = 1; i < pts.size(); ++i) arc[i] = arc[i - 1] + glm::distance(pts[i - 1], pts[i]);
    lineOrigin = origin;
    segDir.clear();
    segN.clear();
    segD.clear();
    us.clear();
    for (size_t k = 0; k + 1 < pts.size(); ++k) {
      const glm::vec2 e = glm::normalize(pts[k + 1] - pts[k]);
      glm::vec2 n(-e.y, e.x);
      if (glm::dot(n, raisedN) < 0.0f) n = -n;
      segDir.push_back(e);
      segN.push_back(n);
      segD.push_back(glm::dot(n, pts[k]));
    }
    for (const glm::vec2& p : pts) us.push_back(glm::dot(dir, p));
  }
  size_t Segments() const { return pts.size() - 1; }
  glm::vec2 SegDir(size_t k) const { return segDir[k]; }
  // Unit normal of segment k toward the raised side.
  glm::vec2 SegN(size_t k) const { return segN[k]; }
  float SegD(size_t k) const { return segD[k]; }
  // Segment whose stretch along the main axis holds `p`.
  size_t SegmentAt(glm::vec2 p) const {
    const float u = glm::dot(dir, p);
    size_t lo = 0, hi = pts.size() - 1;
    while (hi - lo > 1) {
      const size_t mid = (lo + hi) / 2;
      if (us[mid] <= u) lo = mid;
      else hi = mid;
    }
    return lo;
  }
  size_t SegmentAtArc(float s) const {
    size_t k = 0;
    while (k + 2 < pts.size() && arc[k + 1] <= s) ++k;
    return k;
  }
  glm::vec2 At(float s) const {
    const size_t k = SegmentAtArc(s);
    return pts[k] + SegDir(k) * (s - arc[k]);
  }
  glm::vec2 NormalAtArc(float s) const { return SegN(SegmentAtArc(s)); }
  glm::vec2 DirAtArc(float s) const { return SegDir(SegmentAtArc(s)); }
  // Signed offset along raisedN (> 0: raised side).
  float Offset(glm::vec2 p) const { return LevelEdgeOffset(pts, dir, raisedN, p); }
  // Signed distance to the line of the local segment (exact on a straight stretch).
  float LineDist(glm::vec2 p) const {
    const size_t k = SegmentAt(p);
    return glm::dot(SegN(k), p) - SegD(k);
  }
  // Signed Euclidean distance to the edge (> 0: raised side), and the
  // nearest segment.
  float Dist(glm::vec2 p, size_t* segment = nullptr) const {
    float best = std::numeric_limits<float>::infinity();
    size_t bestK = 0;
    const size_t last = Segments() - 1;
    for (size_t k = 0; k <= last; ++k) {
      const glm::vec2 a = pts[k], e = pts[k + 1] - pts[k];
      float t = glm::dot(p - a, e) / std::max(1e-12f, glm::dot(e, e));
      if (k > 0) t = std::max(t, 0.0f);
      if (k < last) t = std::min(t, 1.0f);
      const float d = glm::distance(p, a + e * t);
      if (d < best) {
        best = d;
        bestK = k;
      }
    }
    if (segment) *segment = bestK;
    return Offset(p) >= 0.0f ? best : -best;
  }
  // Arclength param of the edge point nearest `p`.
  float ArcOf(glm::vec2 p) const {
    float best = std::numeric_limits<float>::infinity(), bestS = 0.0f;
    const size_t last = Segments() - 1;
    for (size_t k = 0; k <= last; ++k) {
      const glm::vec2 a = pts[k], e = pts[k + 1] - pts[k];
      const float length = glm::length(e);
      float t = glm::dot(p - a, e) / std::max(1e-12f, length * length);
      if (k > 0) t = std::max(t, 0.0f);
      if (k < last) t = std::min(t, 1.0f);
      const float d = glm::distance(p, a + e * t);
      if (d < best) {
        best = d;
        bestS = arc[k] + t * length;
      }
    }
    return bestS;
  }
  // Arclength range of the edge inside the disc of `radius` about the origin.
  bool ArcRangeInDisc(float radius, float* s0, float* s1) const {
    *s0 = std::numeric_limits<float>::infinity();
    *s1 = -*s0;
    for (size_t k = 0; k < Segments(); ++k) {
      const glm::vec2 e = SegDir(k);
      const float length = glm::distance(pts[k], pts[k + 1]);
      const float b = glm::dot(pts[k], e), cq = glm::dot(pts[k], pts[k]) - radius * radius;
      const float disc = b * b - cq;
      if (disc <= 0.0f) continue;
      float t0 = -b - std::sqrt(disc), t1 = -b + std::sqrt(disc);
      if (k > 0) t0 = std::max(t0, 0.0f);
      if (k + 1 < Segments()) t1 = std::min(t1, length);
      if (t1 <= t0) continue;
      *s0 = std::min(*s0, arc[k] + t0);
      *s1 = std::max(*s1, arc[k] + t1);
    }
    return *s1 > *s0;
  }
  // Arclength range of the edge inside the square [-half, half]^2.
  bool ArcRangeInSquare(float half, float* s0, float* s1) const {
    *s0 = std::numeric_limits<float>::infinity();
    *s1 = -*s0;
    for (size_t k = 0; k < Segments(); ++k) {
      const float length = glm::distance(pts[k], pts[k + 1]);
      float t0 = k == 0 ? -1e6f : 0.0f, t1 = k + 1 == Segments() ? 1e6f : length;
      if (!ClipParamToSquare(pts[k], SegDir(k), half, &t0, &t1)) continue;
      *s0 = std::min(*s0, arc[k] + t0);
      *s1 = std::max(*s1, arc[k] + t1);
    }
    return *s1 > *s0;
  }
  // Every crossing of the line o + t*d with the edge.
  struct Hit {
    float t, s;
    size_t seg;
  };
  std::vector<Hit> Crossings(glm::vec2 o, glm::vec2 d) const {
    std::vector<Hit> hits;
    const size_t last = Segments() - 1;
    for (size_t k = 0; k <= last; ++k) {
      const glm::vec2 a = pts[k], e = pts[k + 1] - pts[k];
      const float denom = d.x * e.y - d.y * e.x;
      if (std::fabs(denom) < 1e-9f) continue;
      const glm::vec2 rel = a - o;
      const float t = (rel.x * e.y - rel.y * e.x) / denom;
      const float lambda = (rel.x * d.y - rel.y * d.x) / denom;
      if ((k > 0 && lambda < 0.0f) || (k < last && lambda >= 1.0f)) continue;
      hits.push_back({t, arc[k] + lambda * glm::length(e), k});
    }
    std::sort(hits.begin(), hits.end(), [](const Hit& x, const Hit& y) { return x.t < y.t; });
    return hits;
  }
  // The crossing nearest `tHint` along the line (a far param if none).
  Hit CrossingNear(glm::vec2 o, glm::vec2 d, float tHint = 0.0f) const {
    Hit best{1.0e7f, 0.0f, 0};
    for (const Hit& h : Crossings(o, d)) {
      if (std::fabs(h.t - tHint) < std::fabs(best.t - tHint)) best = h;
    }
    return best;
  }
  float CrossingParam(glm::vec2 o, glm::vec2 d, float tHint = 0.0f) const {
    return CrossingNear(o, d, tHint).t;
  }
  // Run of an at-grade ramp through segment k along `roadDir`.
  float RampRun(glm::vec2 roadDir, size_t k) const {
    return rise / kRampGrade / std::max(0.25f, std::fabs(glm::dot(SegN(k), roadDir)));
  }
  // The corridor a road ramping through segment k climbs in: the band of
  // `halfWidth` about its centerline (through `onLine`, a point on the
  // segment, along `along` toward the raised side) between the segment line
  // and the ramp's top, the parallel line rise/kRampGrade beyond it. A
  // parallelogram whose short sides run along the edge, so an oblique
  // crossing leaves no sliver of the level inside the road.
  std::vector<glm::vec2> RampZone(glm::vec2 onLine, glm::vec2 along, float halfWidth,
                                  size_t k) const {
    const glm::vec2 n = SegN(k);
    const float a = std::max(0.25f, glm::dot(n, along));
    const glm::vec2 across(-along.y, along.x);
    const float lateral = glm::dot(n, across);  // Step distance gained per unit across.
    const float run = rise / kRampGrade / a;
    const glm::vec2 l = onLine - across * halfWidth + along * (lateral * halfWidth / a);
    const glm::vec2 r = onLine + across * halfWidth - along * (lateral * halfWidth / a);
    return {l, r, r + along * run, l + along * run};
  }
  // The ramp corridor of a highway road (through `roadOrigin` along
  // `roadDir`) ramping through this wall at its crossing nearest `tHint`.
  std::vector<glm::vec2> RoadRampZone(glm::vec2 roadOrigin, glm::vec2 roadDir, float tHint,
                                      float halfWidth) const {
    const Hit hit = CrossingNear(roadOrigin, roadDir, tHint);
    const glm::vec2 foot = roadOrigin + roadDir * hit.t;
    const glm::vec2 along = roadDir * (glm::dot(SegN(hit.seg), roadDir) > 0.0f ? 1.0f : -1.0f);
    return RampZone(foot, along, halfWidth, hit.seg);
  }
  // True when the edge near every point of `zone` (and along its outline)
  // is segment k's straight stretch: the nearest edge point lies inside
  // segment k at least `margin` from its ends, so a climb measured from
  // that segment's line agrees with the edge itself.
  bool StraightAround(const std::vector<glm::vec2>& zone, size_t k, float margin) const {
    const glm::vec2 a = pts[k], e = SegDir(k);
    const float length = glm::distance(pts[k], pts[k + 1]);
    const float lo = k == 0 ? -1e9f : margin, hi = k + 1 == Segments() ? 1e9f : length - margin;
    for (size_t i = 0; i < zone.size(); ++i) {
      const glm::vec2 p0 = zone[i], p1 = zone[(i + 1) % zone.size()];
      for (int j = 0; j < 4; ++j) {
        const glm::vec2 p = glm::mix(p0, p1, j / 4.0f);
        const float t = glm::dot(p - a, e);
        if (t < lo || t > hi) return false;
        const float lineD = glm::dot(SegN(k), p) - SegD(k);
        if (std::fabs(std::fabs(Dist(p)) - std::fabs(lineD)) > 0.01f) return false;
      }
    }
    return true;
  }
  // Arclength intervals of the edge inside the band |dot(n, p) - d0| < hw.
  std::vector<std::pair<float, float>> BandIntervals(glm::vec2 n, float d0, float hw) const {
    std::vector<std::pair<float, float>> out;
    const size_t last = Segments() - 1;
    for (size_t k = 0; k <= last; ++k) {
      const glm::vec2 a = pts[k], e = SegDir(k);
      const float length = glm::distance(pts[k], pts[k + 1]);
      const float f = glm::dot(n, a) - d0, slope = glm::dot(n, e);
      float t0 = k == 0 ? -1e6f : 0.0f, t1 = k == last ? 1e6f : length;
      if (std::fabs(slope) < 1e-6f) {
        if (std::fabs(f) >= hw) continue;
      } else {
        float x = (-hw - f) / slope, y = (hw - f) / slope;
        if (x > y) std::swap(x, y);
        t0 = std::max(t0, x);
        t1 = std::min(t1, y);
      }
      if (t1 > t0) out.emplace_back(arc[k] + t0, arc[k] + t1);
    }
    MergeIntervals(&out);
    return out;
  }
  // Param intervals of the line o + t*d within `radius` of the edge.
  std::vector<std::pair<float, float>> LineNear(glm::vec2 o, glm::vec2 d, float radius) const {
    std::vector<std::pair<float, float>> out;
    for (size_t k = 0; k < Segments(); ++k) {
      glm::vec2 a = pts[k], b = pts[k + 1];
      // The end rays, as long stretches far past the map.
      if (k == 0) a -= SegDir(k) * 1.0e4f;
      if (k + 1 == Segments()) b += SegDir(k) * 1.0e4f;
      const auto i = LineCapsuleInterval(o, d, a, b, radius);
      if (i.second > i.first) out.push_back(i);
    }
    MergeIntervals(&out);
    return out;
  }
  // Every line across which this step's ground can change plane: each
  // segment's line, and the top of an at-grade climb through it (ramps and
  // channels share the run rise / kRampGrade off the segment line).
  std::vector<std::pair<glm::vec2, float>> GradeLines() const {
    std::vector<std::pair<glm::vec2, float>> out;
    for (size_t k = 0; k < Segments(); ++k) {
      out.emplace_back(SegN(k), SegD(k));
      out.emplace_back(SegN(k), SegD(k) + rise / kRampGrade);
    }
    return out;
  }
  float StepAt(glm::vec2 p) const {
    if (bank) return LineDist(p) >= 0.0f ? 1.0f : 0.0f;
    return SmoothStep01((LineDist(p) + kStepBlend) / kStepBlend);
  }
  // Height factor of this step at p: 0 on the low side, 1 on the raised
  // side, with the channels' and flights' climbs in between.
  float Factor(glm::vec2 p) const {
    for (const TerrainChannel& channel : channels) {
      const glm::vec2 rel = p - channel.foot;
      const float a = glm::dot(rel, channel.along);
      // The corridor's ends run along the edge: an oblique crossing skews
      // them by up to `skew` either way along the road.
      const glm::vec2 across(-channel.along.y, channel.along.x);
      const float skew = channel.width * 0.5f * std::fabs(glm::dot(channel.n, across)) /
                         std::max(0.25f, glm::dot(channel.n, channel.along));
      if (a < -skew - 2.0f || a > channel.length + skew + 2.0f) continue;
      if (std::fabs(rel.x * channel.along.y - rel.y * channel.along.x) <= channel.width * 0.5f) {
        const float d = glm::dot(channel.n, p) - channel.d0;
        return std::clamp(d / (rise / kRampGrade), 0.0f, 1.0f);  // One plane from the step line.
      }
    }
    for (const TerrainFlight& flight : flights) {
      const glm::vec2 rel = p - flight.foot;
      const float dn = glm::dot(rel, flight.n);
      if (dn >= 0.0f || dn < -kFlightWidth) continue;
      const float along = glm::dot(rel, flight.along);
      if (along < -1e-4f || along > flight.run + kLanding + 1e-4f) continue;
      return std::clamp(along / flight.run, 0.0f, 1.0f);  // The landing holds 1.
    }
    return StepAt(p);
  }
};

enum class TunnelRoad { Artery, Branch, Local };

// One paired-portal bore through the raised band between two terrain walls.
// The roof is the (flat) tier between the consecutive crossings. The floor
// matches both exterior levels: when they differ, the road holds the higher
// tunnel grade and uses a kRampGrade ramp beside the lower portal.
struct TerrainTunnelSpec {
  glm::vec2 origin{0.0f}, dir{1.0f, 0.0f};
  float width = 0.0f;
  float t0 = 0.0f, t1 = 0.0f;
  float floor0 = 0.0f, floor1 = 0.0f;
  float ceiling = 0.0f;
  size_t wall0 = 0, wall1 = 0;
  TunnelRoad road = TunnelRoad::Local;
  int streetCut = -1;
  // Bore() and FloorZone(), fixed once the tunnel is planned (the edges
  // never move afterwards); sampled per ground query, so kept.
  std::vector<glm::vec2> bore, floorZone;

  float FloorAt(float t) const {
    const float delta = floor1 - floor0;
    if (std::fabs(delta) < 1e-4f) return floor0;
    const float run = std::fabs(delta) / kRampGrade;
    if (delta > 0.0f) return glm::mix(floor0, floor1, std::clamp((t - t0) / run, 0.0f, 1.0f));
    return glm::mix(floor0, floor1,
                    std::clamp((t - (t1 - run)) / run, 0.0f, 1.0f));
  }

  float RampBreak() const {
    if (floor1 > floor0 + 1e-4f) return t0 + (floor1 - floor0) / kRampGrade;
    if (floor1 < floor0 - 1e-4f) return t1 - (floor0 - floor1) / kRampGrade;
    return 0.5f * (t0 + t1);
  }

  const std::vector<glm::vec2>& Bore(const std::vector<TerrainWallSpec>&) const { return bore; }
  const std::vector<glm::vec2>& FloorZone(const std::vector<TerrainWallSpec>&) const {
    return floorZone;
  }
  std::vector<glm::vec2> ComputeBore(const std::vector<TerrainWallSpec>& walls) const {
    const glm::vec2 across(-dir.y, dir.x);
    const float half = width * 0.5f;
    const auto corner = [&](size_t wall, float side, float hint) {
      const glm::vec2 edgeOrigin = origin + across * (side * half);
      return edgeOrigin + dir * walls[wall].CrossingParam(edgeOrigin, dir, hint);
    };
    std::vector<glm::vec2> out = {corner(wall0, -1.0f, t0), corner(wall1, -1.0f, t1),
                                  corner(wall1, 1.0f, t1), corner(wall0, 1.0f, t0)};
    if (PolygonSignedArea(out) < 0.0f) std::reverse(out.begin(), out.end());
    return out;
  }

  std::vector<glm::vec2> ComputeFloorZone(const std::vector<TerrainWallSpec>& walls) const {
    std::vector<glm::vec2> zone = ComputeBore(walls);
    // The sampled heightfield bilinearly blends one cell around a sharp
    // portal. Hold the road grade through that cell so a walkable sample
    // never lands halfway up the otherwise vertical portal edge.
    constexpr float apron = kGroundStep + 0.1f;
    zone[0] -= dir * apron;
    zone[3] -= dir * apron;
    zone[1] += dir * apron;
    zone[2] += dir * apron;
    return zone;
  }
};

struct TerrainPlan {
  bool enabled = false;
  float deckCruise = 0.0f;  // Absolute deck height at full overpass profile.
  std::vector<TerrainWallSpec> walls;
  std::vector<TerrainTunnelSpec> tunnels;
  // A single bank ends the artery. Two banks carry a bridge.
  int bankCount = 0;
  bool HasWater() const { return bankCount > 0; }
  bool HasBridge() const { return bankCount == 2; }
};

// Level height from the steps alone (sharp cliff edges), before road ramps,
// channels and flights.
float TierHeight(const TerrainPlan& terrain, glm::vec2 p) {
  float y = 0.0f;
  for (const TerrainWallSpec& w : terrain.walls) {
    y += w.rise * w.StepAt(p);
  }
  return y;
}

bool TunnelMatchesRoad(const TerrainTunnelSpec& tunnel, TunnelRoad road, int streetCut = -1) {
  return tunnel.road == road && (road != TunnelRoad::Local || tunnel.streetCut == streetCut);
}

const TerrainTunnelSpec* TunnelAt(const TerrainPlan& terrain, glm::vec2 p, TunnelRoad road,
                                  int streetCut = -1) {
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    if (!TunnelMatchesRoad(tunnel, road, streetCut)) continue;
    if (PointInConvexPolygon(p, tunnel.FloorZone(terrain.walls), 1e-3f)) return &tunnel;
  }
  return nullptr;
}

// Finds consecutive wall crossings that enclose a genuinely raised band.
// A low terrace is left to the existing ramp/stop planner; a bore needs a
// full figure's headroom plus its roof slab. The height-weighted seeded draw
// makes taller levels increasingly likely to get a tunnel. `forbidden` are
// param intervals of the road no bore may touch: stretches whose ground the
// model hands to someone else (a highway corridor, an earlier bore - see
// UrbanGroundAt's priorities), where the tier would stand at full height
// mid-tunnel and split the road in two.
bool PlanTunnelForRoad(TerrainPlan* terrain, glm::vec2 origin, glm::vec2 dir, float width,
                       float tMin, float tMax, TunnelRoad road, int streetCut, Rng* rng,
                       const std::vector<std::pair<float, float>>& forbidden = {}) {
  struct Crossing { size_t wall; float t; };
  std::vector<Crossing> crossings;
  // A crossing too oblique for a portal, or at a bend of the edge (the
  // bore's two sides would meet different stretches), spoils its span.
  std::vector<float> spoiled;
  const glm::vec2 across(-dir.y, dir.x);
  for (size_t i = 0; i < terrain->walls.size(); ++i) {
    const TerrainWallSpec& wall = terrain->walls[i];
    if (wall.bank) continue;
    for (const TerrainWallSpec::Hit& hit : wall.Crossings(origin, dir)) {
      if (hit.t <= tMin + 2.0f || hit.t >= tMax - 2.0f) continue;
      const glm::vec2 q = origin + dir * hit.t;
      const glm::vec2 n = wall.SegN(hit.seg);
      const float facing = glm::dot(n, dir);
      bool clean = std::fabs(facing) >= 0.2f;
      if (clean) {
        // The portal as the bore's two sides actually meet this segment's
        // line: an oblique crossing reaches it far along the road.
        const float reach = width * 0.5f + 1.0f;
        const float skew = reach * glm::dot(n, across) / facing;
        const glm::vec2 l = q - across * reach + dir * skew, r = q + across * reach - dir * skew;
        clean = wall.StraightAround({l - dir, r - dir, r + dir, l + dir}, hit.seg, 1.0f);
      }
      if (clean) crossings.push_back({i, hit.t});
      else spoiled.push_back(hit.t);
    }
  }
  std::sort(crossings.begin(), crossings.end(),
            [](const Crossing& a, const Crossing& b) { return a.t < b.t; });
  bool placed = false;
  for (size_t i = 0; i + 1 < crossings.size(); ++i) {
    const Crossing a = crossings[i], b = crossings[i + 1];
    if (b.t - a.t < 8.0f) continue;
    bool blockedSpan = false;
    for (const auto& f : forbidden) blockedSpan |= b.t > f.first && a.t < f.second;
    for (const float t : spoiled) blockedSpan |= t > a.t - 2.0f && t < b.t + 2.0f;
    if (blockedSpan) continue;
    constexpr float sample = 0.35f;
    const float lowA = TierHeight(*terrain, origin + dir * (a.t - sample));
    const float roof = TierHeight(*terrain, origin + dir * (0.5f * (a.t + b.t)));
    const float lowB = TierHeight(*terrain, origin + dir * (b.t + sample));
    const float rampRun = std::fabs(lowB - lowA) / kRampGrade;
    if (rampRun + 2.0f > b.t - a.t) continue;
    constexpr float slab = 0.45f;
    const float clearance = roof - std::max(lowA, lowB) - slab;
    if (clearance < constants::kMinDeckHeadroom + 0.15f) continue;
    const float chance = std::clamp(0.35f + 0.12f * (clearance - constants::kMinDeckHeadroom),
                                    0.35f, 0.90f);
    if (!rng->Chance(chance)) continue;
    terrain->tunnels.push_back({origin, dir, width, a.t, b.t, lowA, lowB, roof,
                                a.wall, b.wall, road, streetCut});
    TerrainTunnelSpec& placedTunnel = terrain->tunnels.back();
    placedTunnel.bore = placedTunnel.ComputeBore(terrain->walls);
    placedTunnel.floorZone = placedTunnel.ComputeFloorZone(terrain->walls);
    placed = true;
    ++i;  // Paired portals cannot also belong to an overlapping bore.
  }
  return placed;
}

// Ground grade under a highway road at point `p`: a wall crossed at grade
// becomes a kRampGrade ramp climbing into its raised side along the road,
// while a wall the deck flies over keeps its sharp step (the wall itself
// continues beneath the deck).
float HighwayGradeAt(const TerrainPlan& terrain, glm::vec2 p, glm::vec2 roadDir, bool branchRoad) {
  const TunnelRoad road = branchRoad ? TunnelRoad::Branch : TunnelRoad::Artery;
  if (const TerrainTunnelSpec* tunnel = TunnelAt(terrain, p, road)) {
    return tunnel->FloorAt(glm::dot(p - tunnel->origin, tunnel->dir));
  }
  float y = 0.0f;
  for (const TerrainWallSpec& w : terrain.walls) {
    if (branchRoad ? w.branchRamp : w.arteryRamp) {
      // Measured as the distance from the edge, so the climb stays within
      // the ramp grade even near a bend.
      size_t k = 0;
      const float d = w.Dist(p, &k);
      const float a = std::fabs(glm::dot(w.SegN(k), roadDir));
      y += w.rise * std::clamp(d / (w.RampRun(roadDir, k) * a), 0.0f, 1.0f);
    } else {
      y += w.rise * w.StepAt(p);
    }
  }
  return y;
}

float ArteryBand(const MapGeneratorConfig& c);
float RimWidth(const MapGeneratorConfig& c);

float SegmentSegmentDistance(glm::vec2 a0, glm::vec2 a1, glm::vec2 b0, glm::vec2 b1);

// The edge offset by `distance` toward `side` (+1 raised, -1 low): each
// segment's line moved along its normal, consecutive ones joined at their
// intersection (a miter on the outer side of a bend, the trimmed corner on
// the inner one). False when the offset is no longer a graph over the main
// axis with segments of at least `minRun` there (a stretch too short for
// its bends), so nothing set back from the edge folds over itself.
bool OffsetEdge(const TerrainWallSpec& w, float distance, float side, float minRun,
                std::vector<glm::vec2>* out) {
  out->clear();
  const size_t segments = w.Segments();
  const auto line = [&](size_t k, glm::vec2* p, glm::vec2* e) {
    *e = w.SegDir(k);
    *p = w.pts[k] + w.SegN(k) * (side * distance);
  };
  glm::vec2 p, e;
  line(0, &p, &e);
  out->push_back(p);
  for (size_t k = 1; k < segments; ++k) {
    glm::vec2 q, f;
    line(k, &q, &f);
    const float denom = e.x * f.y - e.y * f.x;
    if (std::fabs(denom) < 1e-5f) {
      out->push_back(q);
    } else {
      const glm::vec2 rel = q - p;
      const float t = (rel.x * f.y - rel.y * f.x) / denom;
      out->push_back(p + e * t);
    }
    p = q;
    e = f;
  }
  out->push_back(w.pts.back() + w.SegN(segments - 1) * (side * distance));
  for (size_t i = 1; i < out->size(); ++i) {
    const float run = glm::dot(w.dir, (*out)[i] - (*out)[i - 1]);
    // The far tails are long; only the bends' own stretches can fold.
    if (run < minRun) return false;
  }
  return true;
}

// Closest two level edges may run (edge to edge): room for both bands, the
// stairs either side, and a walkable strip of the tier between them.
constexpr float kMinEdgeGap = 2.0f * kLevelBand + 2.0f;

// The level steps, placed against the artery line alone: 1-3 per seed
// (terrainLevelCount pins the count), each crossing the artery at a spot
// that leaves room on the map for an at-grade ramp through it and a flat
// stretch between neighbouring climbs. Each level edge is a bent polyline
// (issue #517): a graph over one main axis shared by the seed's edges,
// roughly perpendicular to the artery, with 2-4 corners at any angle
// (gentle bends to acute ones). It runs straight across the artery's
// corridor (an at-grade climb there needs one plane), and its far ends
// continue parallel to the axis, so two edges whose corners keep
// kMinEdgeGap apart never cross, on the map or past it.
TerrainPlan BuildTerrainPlan(uint32_t seed, const MapGeneratorConfig& c, const ArterySpec& artery) {
  TerrainPlan terrain;
  if (!TerrainEnabled(seed, c)) return terrain;
  Rng rng(seed ^ kTerrainStream);
  const float half = UrbanMapHalfExtent(c);
  const float length = artery.sMax - artery.sMin;
  const int drawn = 1 + rng.Int(0, 2);
  const int wanted = c.terrainLevelCount < 0 ? drawn : c.terrainLevelCount;
  const glm::vec2 axis = Rotate(artery.normal, rng.Float(-0.18f, 0.18f));
  const glm::vec2 perp(-axis.y, axis.x);
  const float bendReach = 1.45f * half;  // Corners end here: off the map square.
  const float tailReach = 12.0f * half;  // Past every distant-city prism.
  const float window = ArteryBand(c) + 12.0f;  // Straight either side of the artery.
  constexpr float kMinStretch = 18.0f;
  // Steepest stretch off the main axis. Later attempts at a level that
  // will not fit beside the others bend it more gently, with fewer corners.
  float kMaxAngle = 1.1f;
  for (int i = 0; i < wanted; ++i) {
    bool placed = false;
    for (int attempt = 0; attempt < 160 && !placed; ++attempt) {
      kMaxAngle = std::max(0.55f, 1.1f - 0.012f * static_cast<float>(attempt));
      TerrainWallSpec w;
      // Later attempts reach further along the artery for room beside the
      // levels already placed (the ramp-fit check below still applies).
      const float reachOut = attempt < 32 ? 0.20f : 0.08f;
      const float sCross = artery.sMin + length * rng.Float(reachOut, 1.0f - reachOut);
      w.dir = axis;
      w.origin = artery.origin + artery.dir * sCross;
      const float side = rng.Chance(0.5f) ? 1.0f : -1.0f;
      w.raisedN = perp * side;
      w.rise = constants::kUnitHeight * rng.Float(1.0f, i == 0 ? 5.0f : 2.5f);
      // The level band is carved around the edge like a street.
      w.cutWidth = kLevelBand;
      w.arteryS = sCross;

      // Corners: main-axis positions, then each stretch's angle, walking
      // out from the straight one across the artery.
      const int bends = rng.Int(2, attempt < 32 ? 4 : 3);
      const int before = rng.Int(0, bends);  // Corners on the -u side.
      std::vector<float> us;
      for (const float heading : {-1.0f, 1.0f}) {
        const int count = heading < 0.0f ? before : bends - before;
        float u = window + rng.Float(0.0f, 20.0f);
        for (int b = 0; b < count && u < 0.95f * bendReach; ++b) {
          us.push_back(heading * u);
          u += kMinStretch + rng.Float(0.0f, 30.0f);
        }
      }
      std::sort(us.begin(), us.end());
      const bool spaced = us.size() >= 2;
      const float centerAngle = rng.Float(-0.25f, 0.25f);
      std::vector<float> turns(us.size() + 2);
      for (float& t : turns) t = rng.Float(0.45f, 2.2f) * (rng.Chance(0.5f) ? 1.0f : -1.0f);
      if (!spaced) continue;
      us.insert(us.begin(), -bendReach);
      us.push_back(bendReach);
      // Stretch j runs from us[j] to us[j + 1]; the center one holds u = 0.
      const size_t stretches = us.size() - 1;
      size_t center = 0;
      while (center + 1 < stretches && us[center + 1] < 0.0f) ++center;
      // Each turn's sign is drawn, but a stretch heading away from the
      // map's middle turns back toward it, so the edge stays on the map.
      std::vector<float> angle(stretches, centerAngle);
      std::vector<float> vs(us.size(), 0.0f);
      const float offset0 = glm::dot(perp, w.origin);  // The main-axis line through the map center is v = -offset0.
      const auto nextAngle = [&](float previous, float turn, float v, float heading) {
        // `heading` is +1 walking toward +u, -1 toward -u; v' = heading * tan(a).
        float a = previous + turn;
        const float drift = v + offset0;  // Offset from the map's middle line.
        if (std::fabs(drift) > 0.3f * half && heading * std::tan(a) * drift > 0.0f) a = previous - turn;
        if (std::fabs(a) > kMaxAngle) a = previous - turn;
        a = std::clamp(a, -kMaxAngle, kMaxAngle);
        if (std::fabs(a - previous) < 0.45f) a = previous + (previous > 0.0f ? -0.6f : 0.6f);
        return a;
      };
      vs[center] = std::tan(centerAngle) * us[center];
      vs[center + 1] = std::tan(centerAngle) * us[center + 1];
      for (size_t j = center + 1; j < stretches; ++j) {
        angle[j] = nextAngle(angle[j - 1], turns[j], vs[j], 1.0f);
        vs[j + 1] = vs[j] + std::tan(angle[j]) * (us[j + 1] - us[j]);
      }
      for (size_t j = center; j-- > 0;) {
        angle[j] = nextAngle(angle[j + 1], turns[j], vs[j + 1], -1.0f);
        vs[j] = vs[j + 1] - std::tan(angle[j]) * (us[j + 1] - us[j]);
      }
      bool inside = true;
      for (size_t j = 0; j < us.size(); ++j) {
        const float limit = (j == 0 || j + 1 == us.size()) ? 1.3f * half : 0.8f * half;
        inside &= std::fabs(vs[j] + offset0) <= limit;
      }
      if (!inside) continue;
      w.pts.push_back(w.origin + axis * -tailReach + perp * vs.front());
      for (size_t j = 0; j < us.size(); ++j) w.pts.push_back(w.origin + axis * us[j] + perp * vs[j]);
      w.pts.push_back(w.origin + axis * tailReach + perp * vs.back());
      w.Finish();
      // Nothing set back from the edge (the band, the stairs) folds.
      std::vector<glm::vec2> offset;
      bool clean = true;
      for (const float sideSign : {1.0f, -1.0f}) {
        clean &= OffsetEdge(w, kLevelBand * 0.5f + 1.5f, sideSign, 4.0f, &offset);
      }
      if (!clean) continue;
      // Enough of the edge on the playable disc for its stairs beside the
      // artery corridor (a level skimming the rim would get none).
      {
        float s0 = 0.0f, s1 = 0.0f;
        if (!w.ArcRangeInDisc(half - RimWidth(c) - 2.0f, &s0, &s1) || s1 - s0 < 70.0f) continue;
      }
      // The artery's at-grade climb through this wall, with a flat window
      // either side, must fit on the map.
      const TerrainWallSpec::Hit hit = w.CrossingNear(artery.origin, artery.dir, sCross);
      const float sStep = hit.t;
      const float runA = w.RampRun(artery.dir, hit.seg);
      const float toward = glm::dot(w.SegN(hit.seg), artery.dir) > 0.0f ? 1.0f : -1.0f;
      const float sA = std::min(sStep, sStep + runA * toward);
      const float sB = std::max(sStep, sStep + runA * toward);
      if (sA - 12.0f < artery.sMin + 4.0f || sB + 12.0f > artery.sMax - 4.0f) continue;
      // The whole climb corridor lies off one straight stretch, so the ramp
      // is one plane up to its top.
      if (!w.StraightAround(w.RoadRampZone(artery.origin, artery.dir, sCross, ArteryBand(c) + 1.0f),
                            hit.seg, 1.0f)) {
        continue;
      }
      // Keep level steps apart along the artery: between two climbs the
      // corridor needs a flat window at the local tier.
      bool separated = true;
      for (const TerrainWallSpec& other : terrain.walls) {
        const size_t otherSeg = other.CrossingNear(artery.origin, artery.dir, other.arteryS).seg;
        const float needed = 14.0f + runA + other.RampRun(artery.dir, otherSeg) * 1.1f;
        if (std::fabs(sCross - other.arteryS) < std::max(30.0f, needed)) separated = false;
        // Edges never cross and keep their gap everywhere (the rays past
        // their ends run parallel, at the gap of the end vertices).
        for (size_t x = 0; x < w.Segments() && separated; ++x) {
          for (size_t y = 0; y < other.Segments(); ++y) {
            if (SegmentSegmentDistance(w.pts[x], w.pts[x + 1], other.pts[y], other.pts[y + 1]) <
                kMinEdgeGap) {
              separated = false;
              break;
            }
          }
        }
      }
      if (!separated) continue;
      terrain.walls.push_back(std::move(w));
      placed = true;
    }
    if (!placed) break;
  }
  terrain.enabled = !terrain.walls.empty();
  return terrain;
}

// Turn the first level into a basin. Its signed steps descend from zero
// to a flat wading shelf and a flat bed, then rise in reverse order.
// All four lines use the same mitered offsets as the block setbacks.
void PlanWater(uint32_t seed, const MapGeneratorConfig& c, HighwayPlan* highway,
               TerrainPlan* terrain) {
  const FeatureToggle& water = c.features.water;
  if (!terrain->enabled || highway->hasBranch || water.mode == FeatureMode::Off) return;
  Rng rng(seed ^ 0x57544552u);
  const float draw = rng.Unit01();
  if (water.mode == FeatureMode::Auto && draw < 1.0f - water.chance) return;
  const bool river = rng.Chance(0.5f);
  ArterySpec& a = highway->artery;
  const float half = UrbanMapHalfExtent(c);
  TerrainWallSpec course = terrain->walls.front();
  if (glm::dot(course.raisedN, a.dir) < 0.0f) course.raisedN *= -1.0f;
  if (!river) {
    // A straight quay near the edge, perpendicular to the artery.
    course.dir = a.normal;
    course.raisedN = a.dir;
    course.arteryS = half * 0.68f;
    course.origin = a.origin + a.dir * course.arteryS;
    course.pts = {course.origin - course.dir * (12 * half),
                  course.origin + course.dir * (12 * half)};
  }
  course.Finish();
  constexpr float span = 5.5f, shelf = 2.75f, shallow = 0.85f, deep = 3.1f;
  std::vector<TerrainWallSpec> banks;
  const auto step = [&](float offset, float rise, bool outer) {
    TerrainWallSpec w;
    w.dir = course.dir;
    w.raisedN = course.raisedN;
    w.rise = rise;
    w.bank = true;
    w.cutWidth = outer ? kLevelBand : 0.0f;
    if (!OffsetEdge(course, std::abs(offset), offset < 0 ? -1 : 1, 2.0f, &w.pts)) return false;
    w.Finish();
    w.arteryS = w.CrossingParam(a.origin, a.dir, course.arteryS);
    w.origin = w.lineOrigin = a.origin + a.dir * w.arteryS;
    // The whole road width must meet a single straight stretch.
    if (w.Crossings(a.origin, a.dir).size() != 1 ||
        w.LineNear(a.origin, a.dir, c.arteryWidth * 0.5f).size() != 1) return false;
    banks.push_back(std::move(w));
    return true;
  };
  const float start = river ? -span : 0.0f;
  if (!step(start, -shallow, true) || !step(start + shelf, shallow - deep, false)) return;
  if (river && (!step(span - shelf, deep - shallow, false) || !step(span, shallow, true))) return;
  // Reject tight bends where even the dry setback would fold over itself.
  std::vector<glm::vec2> edge;
  for (float side : {-1.0f, 1.0f}) {
    if (!OffsetEdge(course, span + kLevelBand * 0.5f, side, 1.0f, &edge)) return;
  }
  // Keep other levels on dry land, rising away from the basin. A level
  // that would cut through the straight quay gives way to the shore.
  terrain->bankCount = river ? 2 : 1;
  if (!river) a.s1 = a.sMax = banks.front().arteryS - 0.5f;
  for (size_t i = 1; i < terrain->walls.size(); ++i) {
    TerrainWallSpec& w = terrain->walls[i];
    if (!river && std::any_of(w.pts.begin(), w.pts.end(), [&](glm::vec2 p) {
          return course.LineDist(p) > -kMinEdgeGap;
        })) continue;
    if (w.LineDist(course.origin) > 0) {
      w.raisedN *= -1.0f;
      w.Finish();
    }
    banks.push_back(std::move(w));
  }
  terrain->walls = std::move(banks);
}

// Second half of the highway plan, against the terrain levels. The deck
// profile is chosen among every layout the walls allow: the artery stays
// at grade and ramps through every wall (a main road cutting through the
// levels), or it climbs onto a deck before a contiguous run of walls,
// flies over them clear of the highest tier beneath and settles back onto
// the level beyond -- with either ramp optionally replaced by an elevated
// map edge, up to one tall deck above every level. One seeded draw picks
// among the feasible layouts. The branch then merges onto the deck (or the
// at-grade artery) and ramps through the walls it crosses at grade.
void FinishHighwayPlan(HighwayPlan* planOut, uint32_t seed, const MapGeneratorConfig& c,
                       TerrainPlan* terrainOut) {
  HighwayPlan& plan = *planOut;
  TerrainPlan& terrain = *terrainOut;
  ArterySpec& artery = plan.artery;
  const float half = UrbanMapHalfExtent(c);
  const float length = artery.sMax - artery.sMin;
  const float far = 100.0f * length;
  Rng rng(seed ^ kHighwayProfileStream);
  const float riseUnit = rng.Unit01(), fallUnit = rng.Unit01();
  const auto tierAt = [&](float s) {
    return TierHeight(terrain, artery.origin + artery.dir * s);
  };

  // Wall crossings along the artery, sorted, with each wall's at-grade
  // climb zone [lo, hi].
  struct Crossing {
    size_t wall;
    float sStep, lo, hi;
  };
  std::vector<Crossing> crossings;
  for (size_t i = 0; i < terrain.walls.size(); ++i) {
    const TerrainWallSpec& w = terrain.walls[i];
    if (w.bank) continue;
    const TerrainWallSpec::Hit hit = w.CrossingNear(artery.origin, artery.dir, w.arteryS);
    const float sStep = hit.t;
    const float run = w.RampRun(artery.dir, hit.seg);
    const float sign = glm::dot(w.SegN(hit.seg), artery.dir) > 0.0f ? 1.0f : -1.0f;
    crossings.push_back({i, sStep, std::min(sStep, sStep + sign * run),
                         std::max(sStep, sStep + sign * run)});
  }
  std::sort(crossings.begin(), crossings.end(),
            [](const Crossing& a, const Crossing& b) { return a.sStep < b.sStep; });
  const int k = static_cast<int>(crossings.size());
  for (TerrainWallSpec& w : terrain.walls) w.arteryRamp = !w.bank;
  terrain.deckCruise = c.highwayElevation;

  // Windows between the climb zones that may host a deck ramp: window i
  // lies between wall i-1 and wall i (0 = before the first, k = after the
  // last). A ramp's window edge keeps the flat margin past a wall ramped
  // through at grade, or the deck-clearance margin past a wall flown over.
  struct Option {
    int a, b;  // Rise ramp in window a (-1: elevated map edge), fall in window b (k+1: elevated edge).
    float loA, hiA, loB, hiB, lenA, lenB, cruise;
  };
  std::vector<Option> options;
  if (plan.elevated && k > 0) {
    const float minRamp = 24.0f;
    // Walls a..b-1 are flown over (a = -1 / b = k+1: from/to an elevated
    // map edge), so at least one real wall lies between the ramps.
    for (int a = -1; a < k; ++a) {
      for (int b = std::max(a + 1, 1); b <= k + 1; ++b) {
        Option o{a, b, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
        // Deck span bounds (conservative: the whole ramp windows).
        const float spanLo = a < 0 ? artery.sMin : (a == 0 ? artery.sMin + 3.0f : crossings[a - 1].hi + kFlatMargin);
        const float spanHi = b > k ? artery.sMax : (b == k ? artery.sMax - 3.0f : crossings[b].lo - kFlatMargin);
        float maxTier = 0.0f;
        for (float s = spanLo; s <= spanHi; s += 2.0f) maxTier = std::max(maxTier, tierAt(s));
        o.cruise = maxTier + c.highwayElevation;
        bool fits = true;
        if (a >= 0) {
          o.loA = spanLo;
          o.hiA = crossings[a].sStep - kDeckClearMargin;
          o.lenA = std::max(minRamp, (o.cruise - tierAt(o.loA + 1.0f)) / kDeckGrade);
          if (o.hiA - o.loA < o.lenA + 2.0f) fits = false;
        }
        if (b <= k) {
          o.loB = crossings[b - 1].sStep + kDeckClearMargin;
          o.hiB = spanHi;
          o.lenB = std::max(minRamp, (o.cruise - tierAt(o.hiB - 1.0f)) / kDeckGrade);
          if (o.hiB - o.loB < o.lenB + 2.0f) fits = false;
        }
        if (fits) options.push_back(o);
      }
    }
  }
  // Lays the artery profile for one layout option.
  const auto applyOption = [&](const Option& pick) {
    artery.s0 = artery.sMin;
    artery.s1 = artery.sMax;
    if (pick.a >= 0) {
      artery.rise0 = pick.loA + riseUnit * (pick.hiA - pick.loA - pick.lenA);
      artery.rise1 = artery.rise0 + pick.lenA;
    } else {
      artery.s0 = artery.sMin - kDeckOverhang;
      artery.rise0 = -far;
      artery.rise1 = -far + 1.0f;
    }
    if (pick.b <= k) {
      artery.fall1 = pick.hiB - fallUnit * (pick.hiB - pick.loB - pick.lenB);
      artery.fall0 = artery.fall1 - pick.lenB;
    } else {
      artery.s1 = artery.sMax + kDeckOverhang;
      artery.fall0 = far;
      artery.fall1 = far + 1.0f;
    }
    plan.layout = pick.a < 0 ? (pick.b > k ? OverpassLayout::Through : OverpassLayout::EnterRampDown)
                             : (pick.b > k ? OverpassLayout::EnterRampUp
                                           : OverpassLayout::RampUpRampDown);
    for (TerrainWallSpec& w : terrain.walls) w.arteryRamp = !w.bank;
    for (int i = std::max(pick.a, 0); i < pick.b && i < k; ++i) {
      terrain.walls[crossings[i].wall].arteryRamp = false;
    }
    terrain.deckCruise = pick.cruise;
  };

  // The branch: where it merges and how it turns. On a deck the merge must
  // land where the deck is at full height, so the branch genuinely ramps
  // between grade and deck. Its crossings of the walls must be clean --
  // ramped through on its at-grade stretch, with room either side, or
  // flown over on its junction stretch -- so the merge fraction and turn
  // are searched around their draws until every crossing works.
  BranchSpec& branch = plan.branch;
  branch.width = c.arteryWidth * 0.72f;
  Rng branchRng(seed ^ 0x5b2a9c47u);
  const bool drawnOffMap = branchRng.Chance(c.branchOffMapChance);
  const float rampFraction = branchRng.Float(0.30f, 0.75f);
  const float rampMax = branchRng.Float(30.0f, 70.0f);
  const auto mergeAt = [&](float t) {
    if (!plan.elevated) return artery.sMin + (0.30f + 0.14f * t) * length;
    if (k == 0) {
      switch (plan.layout) {
        case OverpassLayout::EnterRampUp: return artery.sMin + (0.62f + 0.12f * t) * length;
        case OverpassLayout::EnterRampDown: return artery.sMin + (0.26f + 0.12f * t) * length;
        default: return artery.sMin + (0.46f + 0.08f * t) * length;
      }
    }
    const float lo = std::max(artery.rise1, artery.sMin + 0.15f * length) + 10.0f;
    const float hi = std::min(artery.fall0, artery.sMax - 0.15f * length) - 10.0f;
    return glm::mix(lo, std::max(lo, hi), t);
  };
  // Lays the branch for one merge point and turn; false when a wall crossing
  // cannot be made clean. Fills the walls' branch ramps on success.
  const auto tryBranch = [&](float mergeS, int turnSign, bool offMap, bool strict) {
    BranchSpec b;
    b.width = branch.width;
    b.mergeS = mergeS;
    const glm::vec2 merge = artery.origin + artery.dir * mergeS;
    b.dir = Rotate(artery.dir, static_cast<float>(turnSign) * plan.turn);
    float tMin = 0.0f, tMax = 0.0f;
    ClipLineToSquare(merge, -b.dir, half, &tMin, &tMax);
    b.length = tMax;  // Distance back from the merge to the boundary.
    if (strict && b.length <= half * 0.75f) return false;
    b.start = merge - b.dir * b.length;
    b.side = glm::dot(artery.normal, b.start - artery.origin) > 0.0f ? 1 : -1;
    // The ramp tops out before the branch slab crosses the deck's edge, so
    // the whole junction sits at deck height and the branch only starts its
    // descent once clear of the artery (no wedge cutting under the deck).
    const float sinTurn =
        std::max(0.2f, std::fabs(artery.dir.x * b.dir.y - artery.dir.y * b.dir.x));
    const float junctionClear = (c.arteryWidth * 0.5f + b.width * 0.5f + 2.0f) / sinTurn;
    b.riseEnd = std::max(b.length * 0.5f, b.length - junctionClear);
    b.riseStart = b.riseEnd - std::min(b.riseEnd * rampFraction, rampMax);
    // Over terrain the deck can cruise well above the branch's own level:
    // the on-ramp is stretched to keep the deck grade, and a branch too
    // short for that climb is no on-ramp at all.
    if (plan.elevated && k > 0 && !offMap) {
      const glm::vec2 foot = b.start + b.dir * b.riseStart;
      const float needed = (terrain.deckCruise - TierHeight(terrain, foot)) / kDeckGrade;
      if (b.riseEnd - b.riseStart < needed) b.riseStart = b.riseEnd - needed;
      if (b.riseStart < 2.0f) return false;
    }
    b.offMap = offMap;
    if (offMap) {
      b.riseStart = 0.0f;
      b.riseEnd = 0.0f;
      b.u0 = -kDeckOverhang;
    } else {
      b.u0 = 0.0f;
    }
    // The branch deck (all of it off-map, else past the on-ramp) must clear
    // every tier it runs over: a branch starting on a level higher than
    // the deck would be buried in it.
    if (plan.elevated && k > 0) {
      for (float u = offMap ? 0.0f : b.riseEnd; u <= b.length + 1e-3f; u += 2.0f) {
        const glm::vec2 p = b.start + b.dir * std::min(u, b.length);
        if (TierHeight(terrain, p) + kDeckUnderClearance > terrain.deckCruise) return false;
      }
    }
    // At-grade zone of the branch: everything up to its on-ramp (the whole
    // branch when the artery stays at grade); nothing when it runs off-map.
    const float gradeEnd = !plan.elevated ? b.length : (offMap ? 0.0f : b.riseStart);
    std::vector<std::pair<bool, float>> ramps(terrain.walls.size(), {false, -1000.0f});
    std::vector<std::pair<float, float>> zones;
    for (size_t i = 0; i < terrain.walls.size(); ++i) {
      const TerrainWallSpec& w = terrain.walls[i];
      // A bent edge may meet the branch more than once; one crossing per
      // edge keeps each wall's ramp (or flyover) a single clean opening.
      std::vector<TerrainWallSpec::Hit> hits;
      for (const TerrainWallSpec::Hit& h : w.Crossings(b.start, b.dir)) {
        if (h.t > -8.0f && h.t < b.length + 8.0f) hits.push_back(h);
      }
      if (hits.empty()) continue;
      if (strict && hits.size() > 1) return false;
      const float denom = glm::dot(w.SegN(hits[0].seg), b.dir);
      const float u = hits[0].t;
      const float run = w.RampRun(b.dir, hits[0].seg);
      const float uA = std::min(u, u + run * (denom > 0.0f ? 1.0f : -1.0f));
      const float uB = std::max(u, u + run * (denom > 0.0f ? 1.0f : -1.0f));
      // A ramp needs one straight stretch of the edge under its corridor.
      const glm::vec2 bn(-b.dir.y, b.dir.x);
      const float hw = b.width * 0.5f + c.localStreetWidth * 0.4f + 1.0f;
      const glm::vec2 pA = b.start + b.dir * (uA - 1.0f), pB = b.start + b.dir * (uB + 1.0f);
      const bool straight =
          hits.size() == 1 &&
          w.StraightAround({pA - bn * hw, pB - bn * hw, pB + bn * hw, pA + bn * hw}, hits[0].seg, 1.0f);
      if (straight && uA - 6.0f >= 2.0f && uB + 6.0f <= gradeEnd - 2.0f) {
        for (const auto& z : zones) {
          if (std::min(uB, z.second) + 14.0f > std::max(uA, z.first)) return false;  // Two climbs need a flat window between them.
        }
        zones.emplace_back(uA, uB);
        ramps[i] = {true, u};
      } else if (plan.elevated && (offMap || u - 8.0f > b.riseEnd + 2.0f)) {
        ramps[i] = {false, u};  // The branch deck flies over this wall.
      } else {
        return false;  // Crossing lands on the on-ramp or too near an end.
      }
    }
    branch = b;
    for (size_t i = 0; i < terrain.walls.size(); ++i) {
      terrain.walls[i].branchRamp = ramps[i].first;
      terrain.walls[i].branchU = ramps[i].second;
    }
    return true;
  };
  // Searches merge fractions and turns around the draws for a clean branch.
  const auto planBranch = [&]() {
    const bool canOffMap = plan.elevated && plan.layout != OverpassLayout::Through;
    const bool wantOffMap = canOffMap && (c.branchEnd == BranchEnd::Auto ? drawnOffMap
                                                                         : c.branchEnd == BranchEnd::OffMap);
    std::vector<float> candidates = {plan.mergeUnit};
    for (float step = 0.12f; step <= 1.0f; step += 0.12f) {
      for (const float t : {plan.mergeUnit + step, plan.mergeUnit - step}) {
        if (t >= 0.0f && t <= 1.0f) candidates.push_back(t);
      }
    }
    for (const bool strict : {true, false}) {
      // A turn too short for the map is the last resort, the other turn first.
      for (const int turnSign : {strict ? plan.preferredTurn : -plan.preferredTurn,
                                 strict ? -plan.preferredTurn : plan.preferredTurn}) {
        for (const float t : candidates) {
          for (const bool offMap : {wantOffMap, !wantOffMap}) {
            if (offMap && !canOffMap) continue;
            if (tryBranch(mergeAt(t), turnSign, offMap, strict)) return true;
          }
          if (k == 0) break;  // A flat city keeps its drawn merge exactly.
        }
      }
    }
    return false;
  };

  if (!options.empty()) {
    // The draw picks a layout; one the branch cannot serve (its on-ramp
    // too steep or its wall crossings unclean) yields to the next, and
    // with every layout exhausted the artery stays at grade -- unless the
    // overpass was forced, which keeps the drawn layout regardless.
    const int first = rng.Int(0, static_cast<int>(options.size()) - 1);
    bool settled = false;
    for (size_t i = 0; i < options.size() && !settled; ++i) {
      applyOption(options[(first + i) % options.size()]);
      settled = !plan.hasBranch || planBranch();
    }
    if (settled) return;
    if (c.elevatedHighway != OverpassMode::On) {
      plan.elevated = false;
      plan.layout = OverpassLayout::RampUpRampDown;
      ApplyLegacyLayout(&artery, OverpassLayout::RampUpRampDown);
      for (TerrainWallSpec& w : terrain.walls) w.arteryRamp = !w.bank;
      terrain.deckCruise = c.highwayElevation;
      plan.hasBranch = c.arteryCount >= 2;
    } else {
      applyOption(options[static_cast<size_t>(first)]);
    }
  }
  if (!plan.hasBranch || planBranch()) return;
  // No clean crossing anywhere: an on-ramp the overpass itself asked for
  // is dropped; a requested second artery is laid at its draw regardless.
  if (c.arteryCount < 2) {
    plan.hasBranch = false;
    return;
  }
  for (TerrainWallSpec& w : terrain.walls) w.branchRamp = false;
  BranchSpec b;
  b.width = branch.width;
  b.mergeS = mergeAt(plan.mergeUnit);
  const glm::vec2 merge = artery.origin + artery.dir * b.mergeS;
  b.dir = Rotate(artery.dir, static_cast<float>(plan.preferredTurn) * plan.turn);
  float tMin = 0.0f, tMax = 0.0f;
  ClipLineToSquare(merge, -b.dir, half, &tMin, &tMax);
  b.length = tMax;
  b.start = merge - b.dir * b.length;
  b.side = glm::dot(artery.normal, b.start - artery.origin) > 0.0f ? 1 : -1;
  b.riseEnd = b.length * 0.5f;
  b.riseStart = b.riseEnd - std::min(b.riseEnd * rampFraction, rampMax);
  if (plan.elevated) {
    const float needed = (terrain.deckCruise - TierHeight(terrain, b.start)) / kDeckGrade;
    b.riseStart = std::max(0.0f, std::min(b.riseStart, b.riseEnd - needed));
  }
  branch = b;
  // Every wall it crosses short of the junction is ramped through, even
  // under the on-ramp: the deck's lift rides the ramped grade, so the slab
  // stays smooth instead of stepping with the wall beneath.
  for (TerrainWallSpec& w : terrain.walls) {
    const float u = w.CrossingParam(b.start, b.dir, b.length * 0.5f);
    if (u > -8.0f && u < b.length + 8.0f && (!plan.elevated || u - 8.0f <= b.riseEnd + 2.0f)) {
      w.branchRamp = true;
      w.branchU = u;
    }
  }
}

// The whole highway plan plus the terrain levels it was planned against.
HighwayPlan BuildHighwayPlan(uint32_t seed, const MapGeneratorConfig& c, TerrainPlan* terrainOut) {
  HighwayPlan plan = BeginHighwayPlan(seed, c);
  *terrainOut = BuildTerrainPlan(seed, c, plan.artery);
  PlanWater(seed, c, &plan, terrainOut);
  FinishHighwayPlan(&plan, seed, c, terrainOut);
  // An at-grade highway may hold its grade through a sufficiently tall
  // raised band instead of climbing both faces. Elevated spans retain the
  // established flyover planner and never become tunnels.
  if (!plan.elevated && terrainOut->enabled) {
    Rng rng(seed ^ kTunnelStream);
    PlanTunnelForRoad(terrainOut, plan.artery.origin, plan.artery.dir, c.arteryWidth,
                      plan.artery.sMin, plan.artery.sMax, TunnelRoad::Artery, -1, &rng);
    if (plan.hasBranch) {
      // The artery corridor's ground outranks the branch's (UrbanGroundAt),
      // so a branch bore must not touch it.
      std::vector<std::pair<float, float>> forbidden;
      const float denom = glm::dot(plan.artery.normal, plan.branch.dir);
      if (std::fabs(denom) > 1e-3f) {
        const float t = (glm::dot(plan.artery.normal, plan.artery.origin) -
                         glm::dot(plan.artery.normal, plan.branch.start)) /
                        denom;
        const float spread =
            (c.arteryWidth * 0.5f + plan.branch.width * 0.5f + 1.0f) / std::fabs(denom);
        forbidden.emplace_back(t - spread, t + spread);
      }
      PlanTunnelForRoad(terrainOut, plan.branch.start, plan.branch.dir, plan.branch.width,
                        0.0f, plan.branch.length, TunnelRoad::Branch, -1, &rng, forbidden);
    }
    for (const TerrainTunnelSpec& tunnel : terrainOut->tunnels) {
      if (tunnel.road == TunnelRoad::Artery) {
        terrainOut->walls[tunnel.wall0].arteryRamp = false;
        terrainOut->walls[tunnel.wall1].arteryRamp = false;
      } else if (tunnel.road == TunnelRoad::Branch) {
        terrainOut->walls[tunnel.wall0].branchRamp = false;
        terrainOut->walls[tunnel.wall1].branchRamp = false;
      }
    }
  }
  return plan;
}

// Overpass profile: between its rise and fall ramps the deck cruises flat
// at deckCruise (clear of every tier beneath); outside them it follows the
// local road grade, settling onto whatever level the artery ends in.
// Heights are relative lifts over the ground directly below (RibbonSide
// adds the terrain back), so at-grade stretches drape over the grade the
// ground keeps for them.
float ArteryElevationAt(const HighwayPlan& plan, const TerrainPlan& terrain,
                        const MapGeneratorConfig& c, float s) {
  if (!plan.elevated) return kGradeY;
  const ArterySpec& a = plan.artery;
  const float profile = SmoothStep01((s - a.rise0) / (a.rise1 - a.rise0)) -
                        SmoothStep01((s - a.fall0) / (a.fall1 - a.fall0));
  const float cruise = terrain.enabled ? terrain.deckCruise : c.highwayElevation;
  const float grade = HighwayGradeAt(terrain, a.origin + a.dir * s, a.dir, false);
  return kGradeY + (cruise - grade - kGradeY) * profile;
}

float BranchElevationAt(const HighwayPlan& plan, const TerrainPlan& terrain,
                        const MapGeneratorConfig& c, float u) {
  if (!plan.elevated) return kGradeY;
  // The on-ramp tops out at the deck's world height over the merge point
  // (grades there agree: level steps keep clear of the junction).
  const glm::vec2 merge = plan.artery.origin + plan.artery.dir * plan.branch.mergeS;
  const float topWorld = ArteryElevationAt(plan, terrain, c, plan.branch.mergeS) +
                         HighwayGradeAt(terrain, merge, plan.artery.dir, false);
  const glm::vec2 p = plan.branch.start + plan.branch.dir * u;
  const float grade = HighwayGradeAt(terrain, p, plan.branch.dir, true);
  if (plan.branch.offMap) return topWorld - grade;
  const float run = std::max(1.0f, plan.branch.riseEnd - plan.branch.riseStart);
  return kGradeY +
         (topWorld - grade - kGradeY) * SmoothStep01((u - plan.branch.riseStart) / run);
}

std::vector<float> SampleParams(float s0, float s1) {
  const int segments = std::max(1, static_cast<int>(std::ceil((s1 - s0) / kRoadSampleStep)));
  std::vector<float> params(segments + 1);
  for (int i = 0; i <= segments; ++i) {
    params[i] = s0 + (s1 - s0) * static_cast<float>(i) / static_cast<float>(segments);
  }
  return params;
}

std::vector<UrbanRoad> BuildUrbanRoads(uint32_t seed, const MapGeneratorConfig& c) {
  TerrainPlan terrain;
  const HighwayPlan plan = BuildHighwayPlan(seed, c, &terrain);
  std::vector<UrbanRoad> roads;
  UrbanRoad artery;
  artery.width = c.arteryWidth;
  artery.artery = true;
  artery.elevated = plan.elevated;
  for (const float s : SampleParams(plan.artery.s0, plan.artery.s1)) {
    const glm::vec2 p = plan.artery.origin + plan.artery.dir * s;
    artery.centerline.emplace_back(p.x, ArteryElevationAt(plan, terrain, c, s), p.y);
  }
  roads.push_back(std::move(artery));
  if (plan.hasBranch) {
    UrbanRoad branch;
    branch.width = plan.branch.width;
    branch.artery = true;
    branch.elevated = plan.elevated;
    for (const float u : SampleParams(plan.branch.u0, plan.branch.length)) {
      const glm::vec2 p = plan.branch.start + plan.branch.dir * u;
      branch.centerline.emplace_back(p.x, BranchElevationAt(plan, terrain, c, u), p.y);
    }
    roads.push_back(std::move(branch));
  }
  return roads;
}

// Sutherland-Hodgman against one half-plane: keeps {p : dot(n, p) >= dMin}.
std::vector<glm::vec2> KeepSide(const std::vector<glm::vec2>& polygon, glm::vec2 n, float dMin) {
  std::vector<glm::vec2> out;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i];
    const glm::vec2 b = polygon[(i + 1) % polygon.size()];
    const float da = glm::dot(n, a) - dMin;
    const float db = glm::dot(n, b) - dMin;
    if (da >= 0.0f) out.push_back(a);
    if ((da >= 0.0f) != (db >= 0.0f) && std::fabs(da - db) > 1e-7f) {
      out.push_back(a + (b - a) * (da / (da - db)));
    }
  }
  return out;
}

void SimplifyPolygon(std::vector<glm::vec2>* polygon) {
  std::vector<glm::vec2> clean;
  for (glm::vec2 p : *polygon) {
    if (clean.empty() || glm::distance(clean.back(), p) > 1e-4f) clean.push_back(p);
  }
  if (clean.size() > 1 && glm::distance(clean.front(), clean.back()) <= 1e-4f) clean.pop_back();
  bool changed = true;
  while (changed && clean.size() >= 3) {
    changed = false;
    for (size_t i = 0; i < clean.size(); ++i) {
      const glm::vec2 a = clean[(i + clean.size() - 1) % clean.size()];
      const glm::vec2 b = clean[i];
      const glm::vec2 c = clean[(i + 1) % clean.size()];
      const glm::vec2 ab = b - a, bc = c - b;
      if (std::fabs(ab.x * bc.y - ab.y * bc.x) <= 1e-5f) {
        clean.erase(clean.begin() + static_cast<std::ptrdiff_t>(i));
        changed = true;
        break;
      }
    }
  }
  *polygon = std::move(clean);
}

// Cuts an oriented convex model footprint cleanly at the map boundary.
// Keeping this independent of the model kind lets columns, footings and
// their connector beams share exactly the same edge treatment.
std::vector<glm::vec2> ClipModelToMap(std::vector<glm::vec2> polygon, float half) {
  polygon = KeepSide(polygon, {1.0f, 0.0f}, -half);
  polygon = KeepSide(polygon, {-1.0f, 0.0f}, -half);
  polygon = KeepSide(polygon, {0.0f, 1.0f}, -half);
  polygon = KeepSide(polygon, {0.0f, -1.0f}, -half);
  SimplifyPolygon(&polygon);
  if (polygon.size() < 3 || PolygonArea(polygon) < 1e-4f) return {};
  if (PolygonSignedArea(polygon) < 0.0f) std::reverse(polygon.begin(), polygon.end());
  return polygon;
}

// Carves a street band of `width` around the line origin + t*dir out of
// every region, keeping the convex pieces on both sides.
void CutStreet(std::vector<std::vector<glm::vec2>>* regions, glm::vec2 origin, glm::vec2 dir,
               float width) {
  const glm::vec2 n(-dir.y, dir.x);
  const float d = glm::dot(n, origin);
  std::vector<std::vector<glm::vec2>> next;
  for (const auto& region : *regions) {
    for (const auto& piece : {KeepSide(region, n, d + width * 0.5f),
                              KeepSide(region, -n, -(d - width * 0.5f))}) {
      if (piece.size() >= 3 && PolygonArea(piece) > 1.0f) next.push_back(piece);
    }
  }
  *regions = std::move(next);
}

// A street carved out of one side's blocks: a band of `width` around the
// line origin + t*dir. Recorded in the order drawn so the block pass replays
// exactly the cuts the street pass chose. A terrain wall strip is carved
// the same way but never paved (it holds the retaining wall, its stairs
// and a walkway); both artery sides get the same line (one entry per side).
struct StreetCut {
  glm::vec2 origin, dir;
  float width;
  int side;
  UrbanStreetClass cls;
  float pave = 0.0f;  // Pavement width; 0 means the full carve width.
  bool terrainBoundary = false;  // A wall strip: unpaved, not a street.
  // Param intervals of the line where the street does not exist: a level
  // cut it off, so it stops at the intersection before the wall (a T
  // there) and resumes at the first one beyond it. Sorted, disjoint.
  std::vector<std::pair<float, float>> gaps;
  // Param intervals its pavement may never cover: the level bands and ramp
  // corridors it would run into (what the gaps grew from). Sorted, disjoint.
  std::vector<std::pair<float, float>> blocked;
  // An avenue widened into an additional artery (MapGeneratorConfig::
  // extraArteries): ramps through every level it meets.
  bool secondaryArtery = false;
  // A short segment dividing a long block (its gaps are everything outside
  // the segment): junction tests use only that segment.
  bool blockSplit = false;
  // Param intervals where the street runs in a tunnel under a raised level.
  // The road stays paved, but nothing of it exists on the surface, so the
  // blocks above are laid out as if it were not there (BuildBlocks only).
  std::vector<std::pair<float, float>> tunnelSpans;

  bool InGap(float t, float tol = 0.0f) const {
    for (const auto& g : gaps) {
      if (t > g.first + tol && t < g.second - tol) return true;
    }
    return false;
  }
  // The street's stretches within [lo, hi] (gaps removed).
  std::vector<std::pair<float, float>> Kept(float lo, float hi) const {
    std::vector<std::pair<float, float>> out;
    float cursor = lo;
    for (const auto& g : gaps) {
      if (g.second <= cursor) continue;
      if (g.first > cursor) out.emplace_back(cursor, std::min(g.first, hi));
      cursor = std::max(cursor, g.second);
      if (cursor >= hi) break;
    }
    if (cursor < hi) out.emplace_back(cursor, hi);
    return out;
  }
  // As Kept, but the tunnelled stretches count as missing too: what a block
  // sees of the street on the surface.
  std::vector<std::pair<float, float>> SurfaceKept(float lo, float hi) const {
    std::vector<std::pair<float, float>> out;
    float cursor = lo;
    std::vector<std::pair<float, float>> all = gaps;
    all.insert(all.end(), tunnelSpans.begin(), tunnelSpans.end());
    std::sort(all.begin(), all.end());
    for (const auto& g : all) {
      if (g.second <= cursor) continue;
      if (g.first > cursor) out.emplace_back(cursor, std::min(g.first, hi));
      cursor = std::max(cursor, g.second);
      if (cursor >= hi) break;
    }
    if (cursor < hi) out.emplace_back(cursor, hi);
    return out;
  }
};

// Every street of the city: the highway roads plus the local cuts.
struct StreetGraph {
  std::vector<UrbanRoad> roads;
  std::vector<StreetCut> cuts;
};

// Everything the passes share. Built front to back: HighwayPlan ->
// TerrainPlan -> StreetGraph -> Blocks; Parcels and Scene emission consume
// it. The terrain emitter later fills the plan's channels/gaps in place.
struct CityPlan {
  HighwayPlan highway;
  TerrainPlan terrain;
  StreetGraph streets;
  std::vector<UrbanBlock> blocks;
};

// Exact urban ground model. The sampled HeightField is for movement and
// queries; emitters use this analytic form so a vertex next to a sheer edge
// never picks up the grid's half-cell interpolation.
float UrbanGroundAt(const HighwayPlan& plan, const TerrainPlan& terrain,
                    const MapGeneratorConfig& c, glm::vec2 p) {
  const ArterySpec& artery = plan.artery;
  // The corridor the road grade owns is exactly the pavement: beside it the
  // tier stands at full height, so a ramp through a level is a clean cut.
  const float bandA = c.arteryWidth * 0.5f;
  const float sA = glm::dot(p - artery.origin, artery.dir);
  if (std::fabs(glm::dot(p - artery.origin, artery.normal)) < bandA &&
      sA > artery.sMin - 2.0f && sA < artery.sMax + 2.0f) {
    return HighwayGradeAt(terrain, p, artery.dir, false);
  }
  if (plan.hasBranch) {
    const glm::vec2 branchN(-plan.branch.dir.y, plan.branch.dir.x);
    const float bandB = plan.branch.width * 0.5f;
    const float u = glm::dot(p - plan.branch.start, plan.branch.dir);
    if (u > -1.0f && u < plan.branch.length + 1.0f &&
        std::fabs(glm::dot(p - plan.branch.start, branchN)) < bandB) {
      return HighwayGradeAt(terrain, p, plan.branch.dir, true);
    }
  }
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    if (tunnel.road != TunnelRoad::Local ||
        !PointInConvexPolygon(p, tunnel.FloorZone(terrain.walls), 1e-3f)) {
      continue;
    }
    return tunnel.FloorAt(glm::dot(p - tunnel.origin, tunnel.dir));
  }
  float y = 0.0f;
  for (const TerrainWallSpec& wall : terrain.walls) y += wall.rise * wall.Factor(p);
  return y;
}

float UrbanGroundAt(const CityPlan& city, const MapGeneratorConfig& c, glm::vec2 p) {
  return UrbanGroundAt(city.highway, city.terrain, c, p);
}

// Ground model past the playable square (issues #397/#398): sharp tiers
// (the walls' factors continue outward) away from the highway, the road
// grade inside the artery/branch corridors -- UrbanGroundAt limits those
// corridors to the on-map stretch, but off-map the whole line is the
// road's. Spilled blocks, their buildings and the distant-city prisms all
// sample this, so they agree across the seam and with each other.
float ContinuedGroundAt(const HighwayPlan& plan, const TerrainPlan& terrain,
                        const MapGeneratorConfig& c, glm::vec2 p) {
  const ArterySpec& artery = plan.artery;
  const float bandA = c.arteryWidth * 0.5f + 0.5f;
  if (std::fabs(glm::dot(p - artery.origin, artery.normal)) < bandA) {
    return HighwayGradeAt(terrain, p, artery.dir, false);
  }
  if (plan.hasBranch) {
    const glm::vec2 bn(-plan.branch.dir.y, plan.branch.dir.x);
    if (std::fabs(glm::dot(p - plan.branch.start, bn)) < plan.branch.width * 0.5f + 0.5f) {
      return HighwayGradeAt(terrain, p, plan.branch.dir, true);
    }
  }
  float y = 0.0f;
  for (const TerrainWallSpec& wall : terrain.walls) y += wall.rise * wall.Factor(p);
  return y;
}

// The tunnel whose bore (portal to portal, the road's width) contains `p`,
// whichever road owns it.
const TerrainTunnelSpec* TunnelBoreAt(const TerrainPlan& terrain, glm::vec2 p) {
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    if (PointInConvexPolygon(p, tunnel.Bore(terrain.walls), 1e-3f)) return &tunnel;
  }
  return nullptr;
}

// Ground under local street `cutIndex` at `p`: inside a tunnel bore the
// street that owns the tunnel follows its floor, while any other street
// stays on the restored terrain roof and never acquires an accidental
// junction with the road in the bore below.
float StreetGroundAt(const CityPlan& city, const MapGeneratorConfig& c, int cutIndex,
                     glm::vec2 p) {
  if (const TerrainTunnelSpec* tunnel = TunnelBoreAt(city.terrain, p)) {
    if (tunnel->road == TunnelRoad::Local && tunnel->streetCut == cutIndex) {
      return tunnel->FloorAt(glm::dot(p - tunnel->origin, tunnel->dir));
    }
    return tunnel->ceiling;
  }
  return UrbanGroundAt(city, c, p);
}

float RimWidth(const MapGeneratorConfig& c) { return std::max(c.streetWidth, c.localStreetWidth); }
float ArteryBand(const MapGeneratorConfig& c) {
  return c.arteryWidth * 0.5f + c.localStreetWidth * 0.45f;
}

// --- Off-map continuation of the street families (issues #397/#398) --------

constexpr uint32_t kDistantStream = 0xd15741c7u;  // Off-map street extension draws.

// A street line past where its on-map family stops: blocks spill over the
// playable edge up to these, and the off-map city is cut by them.
struct ContinuationLine {
  glm::vec2 origin, dir;
  float width;
  int side;
};

// True when the carve band of width `width` around the infinite line through
// `origin` along `dir` stays clear of the square [-half, half]^2. Off-map
// continuation lines must never carve the playable map, so lines whose band
// would clip a corner are dropped (their blocks just grow instead).
bool LineClearOfSquare(glm::vec2 origin, glm::vec2 dir, float width, float half) {
  const glm::vec2 n(-dir.y, dir.x);
  const float support = half * (std::fabs(n.x) + std::fabs(n.y));
  return std::fabs(glm::dot(n, origin)) >= support + width * 0.5f + 0.1f;
}

// Streets continuing outward past where each on-map family stops: avenue
// spacing resumes from the farthest on-map avenue, cross-street spacing from
// either end of the artery-param range the on-map cross streets cover, per
// artery side, with the same spacing statistics from dedicated RNG streams
// (never the generator's own, so the on-map draws are untouched). A shorter
// `reach` yields an exact prefix of a longer one's lines, so the block pass
// (spill margin) and BuildDistantCity (outer square) agree line for line.
// Lines whose carve band would clip the playable square are dropped after
// their draws, keeping the stream stable.
std::vector<ContinuationLine> BuildContinuationLines(uint32_t seed, const MapGeneratorConfig& c,
                                                     const ArterySpec& artery,
                                                     const std::vector<StreetCut>& cuts,
                                                     float reach) {
  const float half = UrbanMapHalfExtent(c);
  std::vector<ContinuationLine> lines;
  float avenueEnd[2] = {ArteryBand(c), ArteryBand(c)};  // Farthest avenue offset per side.
  float crossLo[2] = {artery.sMax, artery.sMax};        // Cross-street param range per side.
  float crossHi[2] = {artery.sMin, artery.sMin};
  for (const StreetCut& cut : cuts) {
    if (cut.blockSplit || cut.terrainBoundary) continue;
    const int i = cut.side > 0 ? 0 : 1;
    if (cut.cls == UrbanStreetClass::Avenue) {
      avenueEnd[i] = std::max(avenueEnd[i],
                              std::fabs(glm::dot(cut.origin - artery.origin, artery.normal)));
    } else if (cut.cls == UrbanStreetClass::Cross) {
      const float s = glm::dot(cut.origin - artery.origin, artery.dir);
      crossLo[i] = std::min(crossLo[i], s);
      crossHi[i] = std::max(crossHi[i], s);
    }
  }
  for (const int side : {1, -1}) {
    const int i = side > 0 ? 0 : 1;
    Rng rng(seed ^ kDistantStream ^ (side > 0 ? 0x000515e1u : 0x00a0b1c2u));
    float offset = avenueEnd[i];
    while (offset < reach) {
      const glm::vec2 dir = Rotate(artery.dir, rng.Float(-0.09f, 0.09f));
      const float width = c.localStreetWidth * rng.Float(0.85f, 1.25f);
      offset += c.blockSize * rng.Float(0.85f, 1.25f) + width;
      const glm::vec2 origin = artery.origin + artery.normal * (static_cast<float>(side) * offset);
      if (!LineClearOfSquare(origin, dir, width, half)) continue;
      lines.push_back({origin, dir, width, side});
    }
    for (const float outward : {1.0f, -1.0f}) {
      float s = outward > 0.0f ? crossHi[i] : -crossLo[i];  // Distance grown outward.
      while (s < reach) {
        const glm::vec2 dir =
            Rotate(artery.normal, rng.Float(-c.localStreetSkew, c.localStreetSkew));
        const float width = c.localStreetWidth * rng.Float(0.85f, 1.25f);
        s += c.blockSize * rng.Float(0.9f, 1.35f) + width;
        const glm::vec2 origin = artery.origin + artery.dir * (outward * s);
        if (!LineClearOfSquare(origin, dir, width, half)) continue;
        lines.push_back({origin, dir, width, side});
      }
    }
  }
  return lines;
}

// How far past the playable edge a block may spill. Near a corner of an
// oblique artery every continuation line of one family can be dropped for
// clipping the square (see LineClearOfSquare), so the binding boundary can
// sit a good fraction of the map away; two generous spacings cover the rest.
float SpillMargin(const MapGeneratorConfig& c) {
  return 0.45f * UrbanMapHalfExtent(c) +
         2.0f * (c.blockSize * 1.35f + c.localStreetWidth * 1.25f);
}

// Param range of a cut's line inside its side's rim rectangle: where the
// street can exist at all (the artery corridor and the rim streets bound it).
bool CutChord(const StreetCut& cut, const HighwayPlan& plan, const MapGeneratorConfig& c,
              float* t0, float* t1) {
  const float hi = UrbanMapHalfExtent(c) - RimWidth(c);
  ClipLineToSquare(cut.origin, cut.dir, hi, t0, t1);
  const glm::vec2 ns = plan.artery.normal * static_cast<float>(cut.side);
  const float f0 = glm::dot(ns, cut.origin) -
                   (static_cast<float>(cut.side) * glm::dot(plan.artery.normal, plan.artery.origin) +
                    ArteryBand(c));
  const float slope = glm::dot(ns, cut.dir);
  if (std::fabs(slope) < 1e-6f) return f0 >= 0.0f && *t1 > *t0;
  const float t = -f0 / slope;
  if (slope > 0.0f) *t0 = std::max(*t0, t);
  else *t1 = std::min(*t1, t);
  return *t1 > *t0;
}

// Param range of a cut's line where its pavement exists: the map square,
// on the cut's own side of the artery corridor (the same clip the pavement
// band gets). Wider than CutChord by the rim streets.
bool CutPavedExtent(const StreetCut& cut, const HighwayPlan& plan, const MapGeneratorConfig& c,
                    float* t0, float* t1) {
  ClipLineToSquare(cut.origin, cut.dir, UrbanMapHalfExtent(c), t0, t1);
  const glm::vec2 ns = plan.artery.normal * static_cast<float>(cut.side);
  const float f0 = glm::dot(ns, cut.origin) -
                   (static_cast<float>(cut.side) * glm::dot(plan.artery.normal, plan.artery.origin) +
                    c.arteryWidth * 0.5f - 0.2f);
  const float slope = glm::dot(ns, cut.dir);
  if (std::fabs(slope) < 1e-6f) return f0 >= 0.0f && *t1 > *t0;
  const float t = -f0 / slope;
  if (slope > 0.0f) *t0 = std::max(*t0, t);
  else *t1 = std::min(*t1, t);
  return *t1 > *t0;
}

void ChooseTunnelRoutes(uint32_t seed, const MapGeneratorConfig& c, const HighwayPlan& plan,
                        TerrainPlan* terrain, const std::vector<StreetCut>& cuts) {
  Rng rng(seed ^ (kTunnelStream + 1u));
  for (size_t i = 0; i < cuts.size(); ++i) {
    const StreetCut& cut = cuts[i];
    if (cut.cls == UrbanStreetClass::Highway || cut.terrainBoundary || cut.blockSplit) continue;
    float t0 = 0.0f, t1 = 0.0f;
    if (!CutPavedExtent(cut, plan, c, &t0, &t1)) continue;
    const float width = cut.pave > 0.0f ? cut.pave : cut.width;
    // Stretches of this street no bore may touch (see PlanTunnelForRoad):
    // where it crosses a highway corridor or an already placed bore, whose
    // ground outranks a local tunnel floor in UrbanGroundAt.
    std::vector<std::pair<float, float>> forbidden;
    const auto forbidStrip = [&](glm::vec2 n, glm::vec2 stripOrigin, float halfWidth,
                                 glm::vec2 stripDir, float s0, float s1) {
      const float denom = glm::dot(n, cut.dir);
      if (std::fabs(denom) < 1e-3f) return;  // Runs along the strip.
      const float t =
          (glm::dot(n, stripOrigin) - glm::dot(n, cut.origin)) / denom;
      const float s = glm::dot(cut.origin + cut.dir * t - stripOrigin, stripDir);
      if (s < s0 || s > s1) return;  // Crosses the strip's line beyond its extent.
      const float spread = (halfWidth + width * 0.5f + 1.0f) / std::fabs(denom);
      forbidden.emplace_back(t - spread, t + spread);
    };
    forbidStrip(plan.artery.normal, plan.artery.origin, c.arteryWidth * 0.5f,
                plan.artery.dir, plan.artery.sMin - 2.0f, plan.artery.sMax + 2.0f);
    if (plan.hasBranch) {
      forbidStrip(glm::vec2(-plan.branch.dir.y, plan.branch.dir.x), plan.branch.start,
                  plan.branch.width * 0.5f, plan.branch.dir, -1.0f, plan.branch.length + 1.0f);
    }
    for (const TerrainTunnelSpec& other : terrain->tunnels) {
      forbidStrip(glm::vec2(-other.dir.y, other.dir.x), other.origin, other.width * 0.5f,
                  other.dir, other.t0, other.t1);
    }
    PlanTunnelForRoad(terrain, cut.origin, cut.dir, width, t0, t1,
                      TunnelRoad::Local, static_cast<int>(i), &rng, forbidden);
  }
}

glm::vec2 PolygonCenter(const std::vector<glm::vec2>& polygon);

bool PolygonsOverlap(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b);

bool TunnelUsesWall(const TerrainPlan& terrain, TunnelRoad road, int streetCut, size_t wall) {
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    if (TunnelMatchesRoad(tunnel, road, streetCut) &&
        (tunnel.wall0 == wall || tunnel.wall1 == wall)) {
      return true;
    }
  }
  return false;
}

// Picks, per wall and artery side, the avenue allowed to ramp through that
// level at road grade (see BuildUrbanTerrain, which carves the opening).
void ChooseRampChannels(uint32_t seed, const MapGeneratorConfig& c, const HighwayPlan& plan,
                        TerrainPlan* terrain, const std::vector<StreetCut>& cuts) {
  const ArterySpec& artery = plan.artery;
  const float half = UrbanMapHalfExtent(c);
  Rng rng(seed ^ kRampChannelStream);
  const glm::vec2 branchN(-plan.branch.dir.y, plan.branch.dir.x);
  for (size_t wallIndex = 0; wallIndex < terrain->walls.size(); ++wallIndex) {
    TerrainWallSpec& w = terrain->walls[wallIndex];
    if (w.bank) continue;
    for (const int side : {1, -1}) {
      const bool drawn = rng.Chance(0.6f);
      bool hasSecondary = false;
      for (const StreetCut& cut : cuts) hasSecondary |= cut.side == side && cut.secondaryArtery;
      if (!drawn && !hasSecondary) continue;
      // Additional arteries always claim the climb when one fits (they are
      // main roads: they should not dead-end at a level); other avenues only
      // on the usual draw.
      for (int pass = 0; pass < 2; ++pass) {
      if (pass == 1 && !drawn) break;
      bool placed = false;
      for (size_t cutIndex = 0; cutIndex < cuts.size(); ++cutIndex) {
        const StreetCut& cut = cuts[cutIndex];
        if (cut.side != side || cut.cls == UrbanStreetClass::Highway || cut.terrainBoundary) {
          continue;
        }
        if (TunnelUsesWall(*terrain, TunnelRoad::Local, static_cast<int>(cutIndex), wallIndex)) {
          continue;
        }
        if (pass == 0 && !cut.secondaryArtery) continue;
        // The crossing within the street's reach (a bent edge may meet a
        // street more than once; any other crossing it is trimmed at).
        float paved0 = 0.0f, paved1 = 0.0f;
        if (!CutPavedExtent(cut, plan, c, &paved0, &paved1)) continue;
        const TerrainWallSpec::Hit hit = w.CrossingNear(cut.origin, cut.dir, 0.5f * (paved0 + paved1));
        if (hit.t < paved0 || hit.t > paved1) continue;
        const float denom = glm::dot(w.SegN(hit.seg), cut.dir);
        if (std::fabs(denom) < 0.55f) continue;  // Too oblique for a straight climb.
        // The band stretch the climb passes holds no other crossing (a bend
        // turning back across the street right after the ramp): that one
        // would be left unpaved-for, as the street's own.
        {
          int nearby = 0;
          const auto hits = w.Crossings(cut.origin, cut.dir);
          for (const auto& band : w.LineNear(cut.origin, cut.dir, (w.cutWidth + cut.width) * 0.5f)) {
            if (hit.t <= band.first || hit.t >= band.second) continue;
            for (const auto& h : hits) nearby += h.t > band.first && h.t < band.second ? 1 : 0;
          }
          if (nearby != 1) continue;
        }
        const glm::vec2 q = cut.origin + cut.dir * hit.t;
        const float run = w.RampRun(cut.dir, hit.seg);
        const glm::vec2 along = cut.dir * (denom > 0.0f ? 1.0f : -1.0f);
        // The climb needs one straight stretch of the edge under it.
        {
          const glm::vec2 across(-along.y, along.x);
          const float hw = cut.width * 0.5f + 1.0f;
          const glm::vec2 a = q - along * 2.0f, b = q + along * (run + 2.0f);
          if (!w.StraightAround({a - across * hw, b - across * hw, b + across * hw, a + across * hw},
                                hit.seg, 1.0f)) {
            continue;
          }
        }
        bool fits = true;
        // Nor may the climb reach over a bore: a bent edge can bring
        // another street's tunnel right under this ramp's corridor.
        {
          std::vector<glm::vec2> zone = w.RampZone(q, along, cut.width * 0.5f + 1.5f, hit.seg);
          if (PolygonSignedArea(zone) < 0.0f) std::reverse(zone.begin(), zone.end());
          for (const TerrainTunnelSpec& tunnel : terrain->tunnels) {
            if (PolygonsOverlap(zone, tunnel.floorZone)) fits = false;
          }
        }
        for (const glm::vec2 e : {q - along * 6.0f, q, q + along * run, q + along * (run + 6.0f)}) {
          if (std::max(std::fabs(e.x), std::fabs(e.y)) > half - RimWidth(c) - 2.0f) fits = false;
          // The whole climb stays on this cut's side of the artery: the
          // avenue only exists as a street there.
          if (static_cast<float>(side) * glm::dot(e - artery.origin, artery.normal) <
              ArteryBand(c) + 1.0f) {
            fits = false;
          }
          if (plan.hasBranch) {
            const float u = glm::dot(e - plan.branch.start, plan.branch.dir);
            if (u > -4.0f && u < plan.branch.length + 4.0f &&
                std::fabs(glm::dot(e - plan.branch.start, branchN)) <
                    plan.branch.width * 0.5f + c.localStreetWidth * 0.4f + 4.0f) {
              fits = false;
            }
          }
          for (const TerrainWallSpec& other : terrain->walls) {
            if (&other == &w) continue;
            if (std::fabs(other.Dist(e)) < 6.0f) fits = false;
          }
        }
        if (!fits) continue;
        w.channels.push_back(
            TerrainChannel{q, along, cut.width, run, w.SegN(hit.seg), w.SegD(hit.seg), hit.seg});
        placed = true;
        break;
      }
      if (placed) break;
      }
    }
  }
}

// A local street never runs into a level, and never crosses a road that is
// ramping through one. Where a street's pavement would reach a level band
// (the avenue ramped through that level excepted) or a ramp corridor, the
// stretch is cut off: the street ends at the last junction before it (a T
// instead of an X) and resumes at the first one beyond it, so the blocks
// either side of the missing stretch stay one block. With no junction to
// stop at, the street gives way back to the rim.
void TrimStreetsAtWalls(const MapGeneratorConfig& c, const HighwayPlan& plan,
                        const TerrainPlan& terrain, std::vector<StreetCut>* cuts) {
  if (terrain.walls.empty()) return;
  constexpr float kInf = 1e9f;
  const ArterySpec& artery = plan.artery;
  struct Crossing {
    size_t cut;
    float lo, hi;  // Param range on the cut that the obstacle spans.
  };
  std::vector<Crossing> crossings;
  std::vector<std::pair<float, float>> chords(cuts->size());
  std::vector<bool> local(cuts->size(), false);
  // Param range of a cut's line through a convex polygon grown by the
  // street's half width: where its pavement, not just its centerline,
  // would enter the polygon.
  const auto through = [](const StreetCut& cut, const std::vector<glm::vec2>& polygon, float* lo,
                          float* hi) {
    const float orient = PolygonSignedArea(polygon) >= 0.0f ? 1.0f : -1.0f;
    *lo = -kInf;
    *hi = kInf;
    for (size_t i = 0; i < polygon.size(); ++i) {
      const glm::vec2 a = polygon[i], e = polygon[(i + 1) % polygon.size()] - a;
      const float length = glm::length(e);
      if (length < 1e-5f) continue;
      const glm::vec2 inward = glm::vec2(-e.y, e.x) / length * orient;
      const float f0 = glm::dot(inward, cut.origin - a) + cut.width * 0.5f;
      const float slope = glm::dot(inward, cut.dir);
      if (std::fabs(slope) < 1e-6f) {
        if (f0 < 0.0f) return false;
        continue;
      }
      const float t = -f0 / slope;
      if (slope > 0.0f) *lo = std::max(*lo, t);
      else *hi = std::min(*hi, t);
    }
    return *hi > *lo;
  };
  for (size_t i = 0; i < cuts->size(); ++i) {
    const StreetCut& cut = (*cuts)[i];
    if (cut.cls == UrbanStreetClass::Highway || cut.terrainBoundary) continue;
    // Obstacles are met anywhere the pavement runs, the rim stubs included;
    // junctions to stop at only lie within the chord. A street with no
    // chord at all (a stub in a rim corner) has no junction to stop at, so
    // an obstacle takes all of it.
    float paved0 = 0.0f, paved1 = 0.0f;
    if (!CutPavedExtent(cut, plan, c, &paved0, &paved1)) continue;
    if (!CutChord(cut, plan, c, &chords[i].first, &chords[i].second)) {
      chords[i] = {paved1, paved1};
    }
    local[i] = true;
    const auto add = [&](float lo, float hi) {
      if (hi <= paved0 || lo >= paved1) return;
      crossings.push_back({i, lo, hi});
    };
    // The wall bands alone would leave streets entirely on the bed
    // (particularly beyond a shore). Block every wet stretch as well.
    if (terrain.HasWater()) {
      std::vector<float> ends{paved0, paved1};
      for (const auto& w : terrain.walls) {
        if (!w.bank || w.cutWidth == 0) continue;
        for (const auto& hit : w.Crossings(cut.origin, cut.dir))
          if (hit.t > paved0 && hit.t < paved1) ends.push_back(hit.t);
      }
      std::sort(ends.begin(), ends.end());
      for (size_t j = 1; j < ends.size(); ++j) {
        const float mid = (ends[j - 1] + ends[j]) * 0.5f;
        if (TierHeight(terrain, cut.origin + cut.dir * mid) < 0) add(ends[j - 1], ends[j]);
      }
    }
    for (size_t wallIndex = 0; wallIndex < terrain.walls.size(); ++wallIndex) {
      const TerrainWallSpec& w = terrain.walls[wallIndex];
      const TerrainChannel* own = nullptr;  // This street's own ramp through the wall.
      for (const TerrainChannel& ch : w.channels) {
        const glm::vec2 rel = ch.foot - cut.origin;
        if (std::fabs(rel.x * cut.dir.y - rel.y * cut.dir.x) < 1e-2f &&
            std::fabs(glm::dot(ch.along, cut.dir)) > 0.999f) {
          own = &ch;
        }
      }
      // The level band, grown by the street's own width: a street brushing
      // the band at a shallow angle is cut off as well. A bent edge may
      // meet the street more than once; only the stretch the street's own
      // ramp (or bore) passes is left to it.
      std::vector<float> passes;
      if (own) passes.push_back(glm::dot(own->foot - cut.origin, cut.dir));
      for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
        if (!TunnelMatchesRoad(tunnel, TunnelRoad::Local, static_cast<int>(i))) continue;
        if (tunnel.wall0 == wallIndex) passes.push_back(tunnel.t0);
        if (tunnel.wall1 == wallIndex) passes.push_back(tunnel.t1);
      }
      for (const auto& band : w.LineNear(cut.origin, cut.dir, (w.cutWidth + cut.width) * 0.5f)) {
        bool passed = false;
        for (const float t : passes) passed |= t > band.first && t < band.second;
        if (!passed) add(band.first, band.second);
      }
      // Ramp corridors of the other roads through this wall.
      float lo = 0.0f, hi = 0.0f;
      for (const TerrainChannel& ch : w.channels) {
        if (&ch == own) continue;
        if (through(cut, w.RampZone(ch.foot, ch.along, ch.width * 0.5f, ch.seg), &lo, &hi)) {
          add(lo, hi);
        }
      }
      if (w.arteryRamp) {
        // Grown to the artery band, where cross streets end: one ending
        // above the ramp cut would face a cliff instead of the artery.
        if (through(cut, w.RoadRampZone(artery.origin, artery.dir, w.arteryS, ArteryBand(c) + 0.5f),
                    &lo, &hi)) {
          add(lo, hi);
        }
      }
      if (plan.hasBranch && w.branchRamp) {
        const BranchSpec& branch = plan.branch;
        if (through(cut,
                    w.RoadRampZone(branch.start, branch.dir, w.branchU,
                                   branch.width * 0.5f + c.localStreetWidth * 0.4f + 0.5f),
                    &lo, &hi)) {
          add(lo, hi);
        }
      }
    }
  }
  for (const Crossing& x : crossings) (*cuts)[x.cut].blocked.emplace_back(x.lo, x.hi);
  for (StreetCut& cut : *cuts) {
    std::sort(cut.blocked.begin(), cut.blocked.end());
    std::vector<std::pair<float, float>> merged;
    for (const auto& b : cut.blocked) {
      if (!merged.empty() && b.first <= merged.back().second) {
        merged.back().second = std::max(merged.back().second, b.second);
      } else {
        merged.push_back(b);
      }
    }
    cut.blocked = std::move(merged);
  }
  if (crossings.empty()) return;
  // A street stops only at a junction that still exists, so a street cut
  // short itself can lose the junctions others had picked: iterate until
  // the gaps settle (they only ever grow).
  for (int pass = 0; pass < 8; ++pass) {
    bool changed = false;
    for (size_t i = 0; i < cuts->size(); ++i) {
      if (!local[i]) continue;
      StreetCut& cut = (*cuts)[i];
      // Junctions with the other streets on this side: (param on cut).
      std::vector<float> stops;
      for (size_t j = 0; j < cuts->size(); ++j) {
        if (j == i || !local[j] || (*cuts)[j].side != cut.side) continue;
        const StreetCut& other = (*cuts)[j];
        const float cross = cut.dir.x * other.dir.y - cut.dir.y * other.dir.x;
        if (std::fabs(cross) < 0.2f) continue;
        const glm::vec2 rel = other.origin - cut.origin;
        const float t = (rel.x * other.dir.y - rel.y * other.dir.x) / cross;
        const float u = (rel.x * cut.dir.y - rel.y * cut.dir.x) / cross;  // On `other`.
        if (t <= chords[i].first || t >= chords[i].second) continue;
        if (u <= chords[j].first || u >= chords[j].second || other.InGap(u, 0.01f)) continue;
        stops.push_back(t);
      }
      std::vector<std::pair<float, float>> gaps;
      for (const Crossing& x : crossings) {
        if (x.cut != i) continue;
        float lo = chords[i].first, hi = chords[i].second;
        for (const float t : stops) {
          if (t <= x.lo) lo = std::max(lo, t);
          if (t >= x.hi) hi = std::min(hi, t);
        }
        // A gap reaching the street's own end takes the stub beyond it too.
        gaps.emplace_back(lo <= chords[i].first + 1e-3f ? -kInf : lo,
                          hi >= chords[i].second - 1e-3f ? kInf : hi);
      }
      std::sort(gaps.begin(), gaps.end());
      std::vector<std::pair<float, float>> merged;
      for (const auto& g : gaps) {
        if (!merged.empty() && g.first <= merged.back().second) {
          merged.back().second = std::max(merged.back().second, g.second);
        } else {
          merged.push_back(g);
        }
      }
      if (merged != cut.gaps) {
        cut.gaps = std::move(merged);
        changed = true;
      }
    }
    if (!changed) break;
  }
}

// Drops every channel whose avenue no longer runs over the ramp itself
// (cut short by a level or corridor further on and rolled back past it):
// a ramp with no road would be an empty cut in the level. True when any
// was dropped.
bool DropOrphanChannels(TerrainPlan* terrain, const std::vector<StreetCut>& cuts) {
  bool dropped = false;
  for (TerrainWallSpec& w : terrain->walls) {
    const auto orphan = [&](const TerrainChannel& channel) {
      for (const StreetCut& cut : cuts) {
        if (cut.cls == UrbanStreetClass::Highway || cut.terrainBoundary) continue;
        const glm::vec2 rel = channel.foot - cut.origin;
        if (std::fabs(rel.x * cut.dir.y - rel.y * cut.dir.x) >= 1e-2f ||
            std::fabs(glm::dot(channel.along, cut.dir)) <= 0.999f) {
          continue;
        }
        // Its avenue: the climb and a margin either side must be one stretch.
        const float t = glm::dot(rel, cut.dir);
        const float top = t + channel.length * (glm::dot(channel.along, cut.dir) > 0.0f ? 1.0f : -1.0f);
        const float lo = std::min(t, top) - 1.0f, hi = std::max(t, top) + 1.0f;
        const auto kept = cut.Kept(lo, hi);
        return kept.size() != 1 || kept[0].first > lo + 1e-3f || kept[0].second < hi - 1e-3f;
      }
      return true;  // No such street at all.
    };
    auto& channels = w.channels;
    const size_t before = channels.size();
    channels.erase(std::remove_if(channels.begin(), channels.end(), orphan), channels.end());
    dropped = dropped || channels.size() != before;
  }
  return dropped;
}

// Drops every local bore whose street no longer runs all through it (cut
// short by a corridor a bent edge brought next to a portal): a tunnel with
// no road would be an empty hole in the level. True when any was dropped.
bool DropOrphanTunnels(TerrainPlan* terrain, const std::vector<StreetCut>& cuts) {
  auto& tunnels = terrain->tunnels;
  const size_t before = tunnels.size();
  tunnels.erase(std::remove_if(tunnels.begin(), tunnels.end(),
                               [&](const TerrainTunnelSpec& tunnel) {
                                 if (tunnel.road != TunnelRoad::Local || tunnel.streetCut < 0) {
                                   return false;
                                 }
                                 const StreetCut& cut = cuts[static_cast<size_t>(tunnel.streetCut)];
                                 const float lo = tunnel.t0 - 1.0f, hi = tunnel.t1 + 1.0f;
                                 const auto kept = cut.Kept(lo, hi);
                                 return kept.size() != 1 || kept[0].first > lo + 1e-3f ||
                                        kept[0].second < hi - 1e-3f;
                               }),
                tunnels.end());
  return tunnels.size() != before;
}

// How many avenues become additional arteries: pinned by
// config.extraArteries, otherwise drawn per seed (half the seeds keep the
// single artery, 30% add one, 20% add two).
int ExtraArteryCount(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount <= 0) return 0;
  Rng rng(seed ^ kExtraArteryStream);
  const float roll = rng.Float(0.0f, 1.0f);
  if (c.extraArteries >= 0) return std::min(c.extraArteries, 2);
  return roll < 0.5f ? 0 : (roll < 0.8f ? 1 : 2);
}

// Street pass: the branch corridor, avenues roughly parallel to the artery
// and oblique cross streets for each side. Each side draws its own, so
// junctions don't line up across the artery and block shapes differ.
StreetGraph BuildStreetGraph(uint32_t seed, const MapGeneratorConfig& c, const HighwayPlan& plan,
                             TerrainPlan* terrainPlan) {
  const TerrainPlan& terrain = *terrainPlan;
  const ArterySpec& artery = plan.artery;
  Rng rng(seed ^ kStreetStream);
  const float half = UrbanMapHalfExtent(c);
  const float band = ArteryBand(c);
  StreetGraph graph;
  graph.roads = BuildUrbanRoads(seed, c);
  // The level bands are carved from the blocks by BuildBlocks
  // (CarveLevelBands): they follow the bent edges, not a street line.
  (void)terrain;
  for (const int side : {1, -1}) {
    if (plan.hasBranch && plan.branch.side == side) {
      graph.cuts.push_back({plan.branch.start, plan.branch.dir,
                            plan.branch.width + c.localStreetWidth * 0.8f, side,
                            UrbanStreetClass::Highway});
    }
    float offset = band + c.blockSize * rng.Float(0.8f, 1.1f);
    while (offset < half * 1.5f) {
      const glm::vec2 dir = Rotate(artery.dir, rng.Float(-0.09f, 0.09f));
      const float width = c.localStreetWidth * rng.Float(0.85f, 1.25f);
      graph.cuts.push_back(
          {artery.origin + artery.normal * (static_cast<float>(side) * offset), dir, width, side,
           UrbanStreetClass::Avenue});
      offset += c.blockSize * rng.Float(0.85f, 1.25f) + width;
    }
    float s = artery.sMin + c.blockSize * rng.Float(0.55f, 0.9f);
    while (s < artery.sMax - c.blockSize * 0.4f) {
      const glm::vec2 dir =
          Rotate(artery.normal, rng.Float(-c.localStreetSkew, c.localStreetSkew));
      const float width = c.localStreetWidth * rng.Float(0.85f, 1.25f);
      graph.cuts.push_back({artery.origin + artery.dir * s, dir, width, side,
                            UrbanStreetClass::Cross});
      s += c.blockSize * rng.Float(0.9f, 1.35f) + width;
    }
  }
  // Additional arteries: some seeds widen one or two avenues into wide
  // through roads beside the main one (two or three arteries in all). They
  // parallel the artery, so they never cross its deck; levels are handled by
  // ChooseRampChannels, which ramps them through every wall.
  if (const int extra = ExtraArteryCount(seed, c); extra > 0) {
    Rng extraRng(seed ^ kExtraArteryStream);
    extraRng.Float(0.0f, 1.0f);  // The count draw (ExtraArteryCount).
    std::vector<size_t> avenues;
    for (size_t i = 0; i < graph.cuts.size(); ++i) {
      const StreetCut& cut = graph.cuts[i];
      if (cut.cls != UrbanStreetClass::Avenue || cut.terrainBoundary) continue;
      const float offset = std::fabs(glm::dot(cut.origin - artery.origin, artery.normal));
      if (offset < half - RimWidth(c) - c.arteryWidth) avenues.push_back(i);
    }
    for (int k = 0; k < extra && !avenues.empty(); ++k) {
      const size_t pick = static_cast<size_t>(extraRng.Int(0, static_cast<int>(avenues.size()) - 1));
      StreetCut& cut = graph.cuts[avenues[pick]];
      cut.width = std::max(cut.width, c.arteryWidth * 0.75f);
      cut.secondaryArtery = true;
      avenues.erase(avenues.begin() + pick);
    }
  }
  ChooseTunnelRoutes(seed, c, plan, terrainPlan, graph.cuts);
  ChooseRampChannels(seed, c, plan, terrainPlan, graph.cuts);
  // Trimmed against the channels; a channel left without its avenue over
  // the ramp is dropped and the streets trimmed again without it, so the
  // avenue then stops short of the band like any other street.
  for (;;) {
    for (StreetCut& cut : graph.cuts) {
      cut.gaps.clear();
      cut.blocked.clear();
    }
    TrimStreetsAtWalls(c, plan, terrain, &graph.cuts);
    const bool droppedChannels = DropOrphanChannels(terrainPlan, graph.cuts);
    if (!DropOrphanTunnels(terrainPlan, graph.cuts) && !droppedChannels) break;
  }
  return graph;
}

// Carves every level band (cutWidth about each bent edge) out of the
// regions, keeping the convex pieces either side (issue #517): the region
// beyond each offset edge, split only at the offset's reflex corners, so a
// block never straddles an edge and keeps a street's setback from the
// cliff. Mitered offsets keep at least that setback at the bends.
void CarveLevelBands(std::vector<std::vector<glm::vec2>>* regions, const TerrainPlan& terrain) {
  for (const TerrainWallSpec& w : terrain.walls) {
    if (w.cutWidth == 0) continue;  // Submerged step.
    std::vector<std::vector<glm::vec2>> next;
    for (const float side : {1.0f, -1.0f}) {
      std::vector<glm::vec2> offset;
      OffsetEdge(w, w.cutWidth * 0.5f, side, -1e9f, &offset);
      for (const auto& region : *regions) {
        for (auto& piece : ClipToLevelEdgeSide(region, offset, w.dir, w.raisedN * side)) {
          if (piece.size() >= 3 && PolygonArea(piece) > 1.0f) next.push_back(std::move(piece));
        }
      }
    }
    *regions = std::move(next);
  }
  if (terrain.HasWater()) {
    regions->erase(std::remove_if(regions->begin(), regions->end(), [&](const auto& region) {
      return TierHeight(terrain, PolygonCenter(region)) < 0;
    }), regions->end());
  }
}

// Block pass. Convex polygon blocks: the map square extended by the spill
// margin is split by the artery corridor, every street cut, and the off-map
// continuation lines. Each surviving region that reaches onto the playable
// square is a block whose shape follows whatever angles the streets around
// it happen to make -- blocks at the boundary are not cut to fit the map
// edge but spill past it naturally (issue #398); regions wholly off-map are
// left to BuildDistantCity.
std::vector<UrbanBlock> BuildBlocks(uint32_t seed, const MapGeneratorConfig& c,
                                    const HighwayPlan& plan, const TerrainPlan& terrain,
                                    StreetGraph* graph) {
  const ArterySpec& artery = plan.artery;
  const float half = UrbanMapHalfExtent(c);
  const float ext = half + SpillMargin(c);
  const std::vector<glm::vec2> extRect = {{-ext, -ext}, {ext, -ext}, {ext, ext}, {-ext, ext}};
  const std::vector<ContinuationLine> continuation =
      BuildContinuationLines(seed, c, artery, graph->cuts, ext * 1.55f);
  const float arteryD = glm::dot(artery.normal, artery.origin);

  std::vector<UrbanBlock> blocks;
  // A street bored under a raised level leaves no trace on top of it.
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    if (tunnel.road != TunnelRoad::Local || tunnel.streetCut < 0 ||
        static_cast<size_t>(tunnel.streetCut) >= graph->cuts.size()) {
      continue;
    }
    graph->cuts[static_cast<size_t>(tunnel.streetCut)].tunnelSpans.emplace_back(tunnel.t0,
                                                                                 tunnel.t1);
  }
  // Chords a trimmed street was carved along beyond its existing stretch
  // (see the last pass below), paved back afterwards up to its obstacles.
  struct Ghost {
    size_t cut;
    float r0, r1;
  };
  std::vector<Ghost> ghosts;
  for (const int side : {1, -1}) {
    const glm::vec2 n = artery.normal * static_cast<float>(side);
    std::vector<std::vector<glm::vec2>> regions;
    std::vector<glm::vec2> base =
        KeepSide(extRect, n, static_cast<float>(side) * arteryD + ArteryBand(c));
    if (base.size() >= 3) regions.push_back(std::move(base));
    CarveLevelBands(&regions, terrain);
    // Through streets first, then the ones a level cut short (they stop at
    // junctions the first batch already made).
    std::vector<const StreetCut*> trimmed;
    for (const StreetCut& cut : graph->cuts) {
      if (cut.side != side) continue;
      if (cut.gaps.empty() && cut.tunnelSpans.empty()) {
        CutStreet(&regions, cut.origin, cut.dir, cut.width);
      } else {
        trimmed.push_back(&cut);
      }
    }
    // The off-map families bound the spilling edge blocks the way the next
    // street over would on-map.
    for (const ContinuationLine& line : continuation) {
      if (line.side != side) continue;
      CutStreet(&regions, line.origin, line.dir, line.width);
    }
    // A trimmed street splits only the regions its existing stretch spans;
    // a region over its gap stays one block. A region the stretch crosses
    // only partly waits for another street (itself trimmed) to split it
    // first. The last pass settles a stretch still dead-ending inside a
    // region: it stopped at a junction with a street that itself ends
    // there (an L, not a T), so nothing else will free it. The region is
    // split along the whole line and the street paved back over that chord
    // up to its obstacle -- a dead end just short of the level or ramp,
    // never a street poking into a block. Re-applying a street is
    // harmless: a split region lies off the band.
    for (int pass = 0; pass < 4; ++pass) {
      for (const StreetCut* cut : trimmed) {
        std::vector<std::vector<glm::vec2>> next;
        for (auto& region : regions) {
          const glm::vec2 n(-cut->dir.y, cut->dir.x);
          const float d = glm::dot(n, cut->origin);
          std::vector<glm::vec2> chord = KeepSide(region, n, d - cut->width * 0.5f);
          chord = KeepSide(chord, -n, -(d + cut->width * 0.5f));
          if (chord.size() < 3 || PolygonArea(chord) <= 1.0f) {
            next.push_back(std::move(region));
            continue;
          }
          float r0 = std::numeric_limits<float>::infinity(), r1 = -r0;
          for (const glm::vec2& p : chord) {
            const float t = glm::dot(p - cut->origin, cut->dir);
            r0 = std::min(r0, t);
            r1 = std::max(r1, t);
          }
          // Off the map every street simply continues (gaps and tunnels are
          // on-map constructs), so the chord's off-map stretches count as
          // kept; only the on-map clamp consults the cut's gap intervals.
          float mLo = 0.0f, mHi = 0.0f;
          ClipLineToSquare(cut->origin, cut->dir, half, &mLo, &mHi);
          const float onLo = std::max(r0, mLo), onHi = std::min(r1, mHi);
          const float offLength = (r1 - r0) - std::max(0.0f, onHi - onLo);
          float keptLength = offLength, realLength = offLength;
          if (onHi > onLo) {
            for (const auto& k : cut->SurfaceKept(onLo, onHi)) keptLength += k.second - k.first;
            for (const auto& k : cut->Kept(onLo, onHi)) realLength += k.second - k.first;
          }
          const float tol = 0.05f;
          const bool whole = keptLength >= (r1 - r0) - tol;
          // Only a dead end settles; a tunnel under the region is no reason
          // to carve its road through the blocks above.
          const bool settle = pass == 3 && keptLength >= 1.0f && realLength < (r1 - r0) - tol;
          if (whole || settle) {
            if (!whole) ghosts.push_back({static_cast<size_t>(cut - graph->cuts.data()), r0, r1});
            std::vector<std::vector<glm::vec2>> one;
            one.push_back(std::move(region));
            CutStreet(&one, cut->origin, cut->dir, cut->width);
            for (auto& piece : one) next.push_back(std::move(piece));
          } else {
            next.push_back(std::move(region));  // Over the gap, or waiting.
          }
        }
        regions = std::move(next);
      }
    }
    for (auto& region : regions) {
      if (PolygonArea(region) < c.minPolygonArea) continue;
      // Only blocks that reach onto the playable square belong to the scene;
      // the rest of the fabric is BuildDistantCity's (which re-cuts these
      // same regions and skips exactly the ones kept here).
      const std::vector<glm::vec2> onMap = ClipModelToMap(region, half);
      if (onMap.size() < 3 || PolygonArea(onMap) < 0.5f) continue;
      blocks.push_back(MakeUrbanBlock(std::move(region)));
    }
  }
  // The ghost chords, paved again outside the street's obstacles.
  for (const Ghost& g : ghosts) {
    StreetCut& cut = graph->cuts[g.cut];
    std::vector<std::pair<float, float>> paved;
    float from = g.r0;
    for (const auto& b : cut.blocked) {
      if (b.second <= from) continue;
      if (b.first >= g.r1) break;
      if (b.first > from) paved.emplace_back(from, b.first);
      from = std::max(from, b.second);
    }
    if (from < g.r1) paved.emplace_back(from, g.r1);
    for (const auto& p : paved) {
      std::vector<std::pair<float, float>> gaps;
      for (const auto& gap : cut.gaps) {
        if (gap.second <= p.first || gap.first >= p.second) {
          gaps.push_back(gap);
          continue;
        }
        if (gap.first < p.first) gaps.emplace_back(gap.first, p.first);
        if (gap.second > p.second) gaps.emplace_back(p.second, gap.second);
      }
      cut.gaps = std::move(gaps);
    }
  }

  // A local street trimmed by terrain can leave what would have been two or
  // three ordinary blocks joined into one long polygon. Half become rows of
  // apartment slabs; the rest are split back into 2-3 blocks along a short
  // local street segment (one StreetCut limited to the old block's extent).
  Rng longBlockRng(seed ^ kLongBlockStream);
  std::vector<UrbanBlock> refined;
  for (UrbanBlock& block : blocks) {
    BlockAxis shape;
    if (!IsLongBlock(block, c, &shape)) {
      refined.push_back(std::move(block));
      continue;
    }
    // A row needs room for at least three decent slabs; a block that can't
    // hold them is split or left ordinary.
    std::vector<glm::vec2> rowOuter = InsetConvexPolygon(block.vertices, c.sidewalkWidth);
    const bool rowViable =
        rowOuter.size() >= 3 && !ApartmentRowSlabs(rowOuter, c, 0).empty() &&
        !ApartmentRowSlabs(rowOuter, c, 1).empty();  // Either lean direction.
    const bool wantsRow = longBlockRng.Chance(0.5f);
    const bool apartmentRow = wantsRow && rowViable;
    // A row that was wanted but is too tight becomes two blocks: one left
    // empty, the other built up as an ordinary block.
    const bool tight = wantsRow && !rowViable;
    if (apartmentRow) {
      block.apartmentRow = rowViable;
      refined.push_back(std::move(block));
      continue;
    }

    const float length = shape.hi - shape.lo;
    const int count =
        tight ? 2 : std::clamp(static_cast<int>(std::lround(length / c.blockSize)), 2, 3);
    const size_t emptyPiece = tight ? (longBlockRng.Chance(0.5f) ? 0 : 1) : count;
    std::vector<std::vector<glm::vec2>> pieces = {block.vertices};
    const glm::vec2 cutDirection(-shape.direction.y, shape.direction.x);
    const float splitWidth = c.localStreetWidth;
    std::vector<glm::vec2> splitOrigins;
    // A street never runs into a level: a split whose ends would reach a
    // wall strip (a block lying along a level) keeps the apartment row.
    bool clear = true;
    for (int i = 1; i < count; ++i) {
      const float at = shape.lo + length * static_cast<float>(i) / static_cast<float>(count);
      const glm::vec2 origin = shape.direction * at;
      float t0 = std::numeric_limits<float>::infinity(), t1 = -t0;
      for (const glm::vec2& v : block.vertices) {
        const float t = glm::dot(v - origin, cutDirection);
        t0 = std::min(t0, t);
        t1 = std::max(t1, t);
      }
      for (const TerrainWallSpec& wall : terrain.walls) {
        for (const float t : {t0, t1}) {
          const float d = std::fabs(wall.Dist(origin + cutDirection * t));
          if (d < wall.cutWidth * 0.5f + splitWidth * 0.5f + 0.5f) clear = false;
        }
      }
      // ...and the road is level: both ends stand on one tier.
      // (sampled along it and a little past the block, where the street
      // meets its neighbours' corridors).
      const float groundMid = UrbanGroundAt(plan, terrain, c, origin + cutDirection * (0.5f * (t0 + t1)));
      for (const float t : {t0 - 4.0f, t0 - 1.0f, t0, t0 + 1.0f, t1 - 1.0f, t1, t1 + 1.0f, t1 + 4.0f}) {
        if (std::fabs(UrbanGroundAt(plan, terrain, c, origin + cutDirection * t) - groundMid) > 0.05f) {
          clear = false;
        }
      }
      splitOrigins.push_back(origin);
    }
    if (!clear) {
      block.apartmentRow = rowViable;
      refined.push_back(std::move(block));
      continue;
    }
    for (const glm::vec2& origin : splitOrigins) CutStreet(&pieces, origin, cutDirection, splitWidth);
    bool usable = static_cast<int>(pieces.size()) == count;
    for (const auto& piece : pieces) usable &= PolygonArea(piece) >= c.minPolygonArea;
    if (!usable) {
      block.apartmentRow = rowViable;
      refined.push_back(std::move(block));
      continue;
    }
    // Each split becomes one real street segment, spanning the old block
    // from one bounding street to the other (nothing paved beyond it).
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& v : block.vertices) centroid += v;
    centroid /= static_cast<float>(block.vertices.size());
    const int side = glm::dot(centroid - artery.origin, artery.normal) >= 0.0f ? 1 : -1;
    for (const glm::vec2& origin : splitOrigins) {
      float t0 = std::numeric_limits<float>::infinity(), t1 = -t0;
      for (const glm::vec2& v : block.vertices) {
        const float t = glm::dot(v - origin, cutDirection);
        t0 = std::min(t0, t);
        t1 = std::max(t1, t);
      }
      StreetCut split{origin, cutDirection, splitWidth, side, UrbanStreetClass::Cross};
      split.gaps = {{-1.0e6f, t0}, {t1, 1.0e6f}};
      split.blockSplit = true;
      graph->cuts.push_back(std::move(split));
    }
    for (size_t i = 0; i < pieces.size(); ++i) {
      refined.push_back(MakeUrbanBlock(std::move(pieces[i])));
      refined.back().empty = i == emptyPiece;
    }
  }
  return refined;
}

CityPlan BuildCityPlan(uint32_t seed, const MapGeneratorConfig& c) {
  CityPlan plan;
  plan.highway = BuildHighwayPlan(seed, c, &plan.terrain);
  plan.streets = BuildStreetGraph(seed, c, plan.highway, &plan.terrain);
  plan.blocks = BuildBlocks(seed, c, plan.highway, plan.terrain, &plan.streets);
  return plan;
}

std::vector<UrbanBlock> BuildCityBlocks(uint32_t seed, const MapGeneratorConfig& c) {
  TerrainPlan terrain;
  const HighwayPlan highway = BuildHighwayPlan(seed, c, &terrain);
  StreetGraph graph = BuildStreetGraph(seed, c, highway, &terrain);
  return BuildBlocks(seed, c, highway, terrain, &graph);
}

// Ribbon edge; an end vertex sitting exactly on the map boundary slides
// along the road direction onto it so the oblique road is cut off flush
// with the edge, elevated off-map deck ends included. A deck (lift above
// grade) rides the grade under its centerline rather than under each edge:
// where it flies over a wall the edges would otherwise straddle the sharp
// step and the slab would hump or dip across it. `deckGrade` is that grade
// (null: edges follow `groundY`).
std::vector<glm::vec3> RibbonSide(const UrbanRoad& road, bool left, float half,
                                  const GroundY& groundY, const GroundY* deckGrade = nullptr,
                                  const std::vector<float>* extraHalf = nullptr) {
  std::vector<glm::vec3> side;
  side.reserve(road.centerline.size());
  for (size_t i = 0; i < road.centerline.size(); ++i) {
    const glm::vec3& prev = road.centerline[i == 0 ? i : i - 1];
    const glm::vec3& next = road.centerline[i + 1 < road.centerline.size() ? i + 1 : i];
    glm::vec2 tangent(next.x - prev.x, next.z - prev.z);
    if (glm::length(tangent) < 1e-5f) tangent = glm::vec2(1.0f, 0.0f);
    tangent = glm::normalize(tangent);
    const glm::vec2 normal(-tangent.y, tangent.x);
    const float sign = left ? 1.0f : -1.0f;
    const glm::vec3& p = road.centerline[i];
    // `extraHalf` widens the ribbon per sample (the twin-column overpass
    // deck, issue #223): zero at grade, so at-grade pavement is untouched.
    const float halfWidth = road.width * 0.5f + (extraHalf ? (*extraHalf)[i] : 0.0f);
    glm::vec2 q(p.x + sign * normal.x * halfWidth, p.z + sign * normal.y * halfWidth);
    const bool first = i == 0, last = i + 1 == road.centerline.size();
    const bool onEdge = std::fabs(std::max(std::fabs(p.x), std::fabs(p.z)) - half) < 1e-2f;
    if ((first || last) && onEdge) {
      float tMin = 0.0f, tMax = 0.0f;
      ClipLineToSquare(q, tangent, half, &tMin, &tMax);
      q += tangent * (first ? tMin : tMax);
    }
    float grade = groundY(q.x, q.y);
    if (deckGrade && p.y > kGradeY + 0.01f) {
      // A raised slab has one cross-road grade. Blending edge samples into
      // it near the foot twists the first ramp quads into visible dips.
      grade = (*deckGrade)(p.x, p.z);
    }
    side.emplace_back(q.x, grade + p.y, q.y);
  }
  return side;
}

float DistanceToPolygonEdges(glm::vec2 p, const std::vector<glm::vec2>& poly);
float RimWidth(const MapGeneratorConfig& c);

// --- The round playable area (issue #398) -----------------------------------
//
// Generated cities play on the disc of radius Scene::mapRadius inside the
// map square. Everything is still generated on the square exactly as before;
// only the level of detail changes at the circle: inside it full detail
// (hollow buildings, doorways, windows, roof dressing, sidewalks, furniture,
// trees), outside it none (plain prisms and a flat block apron, like the
// distant-city backdrop). Blocks and buildings the circle crosses are cut in
// two along it.

// Segments of the inscribed polygon used where a cut must follow the circle
// over a long stretch (block sidewalks and aprons).
constexpr int kBoundarySegments = 256;

// `poly` (convex, CCW) split at the circle of radius `r` about the origin.
struct DiscSplit {
  std::vector<glm::vec2> inside;                // poly within the circle (convex; may be empty).
  std::vector<std::vector<glm::vec2>> outside;  // Convex pieces past it.
  // A chord cut (SplitAtDisc's `chord`): the inside piece is poly on the
  // dot(n, x) >= d side. `hasChord` false for the other cases.
  bool hasChord = false;
  glm::vec2 chordN{0.0f};
  float chordD = 0.0f;
};

// With `chord`, a polygon the circle crosses exactly twice (every building
// footprint: they are small next to the circle) is cut by the one straight
// line through those two crossings -- both halves stay convex, the inside
// one gains a single straight party wall, and neighbours sharing an edge
// meet at the same crossing point, so the cuts of a row of buildings join
// into one polyline inscribed in the circle (within a few cm of it).
// Otherwise the circle's inscribed kBoundarySegments-gon cuts it, the
// outside remainder decomposed into convex pieces.
DiscSplit SplitAtDisc(const std::vector<glm::vec2>& poly, float r, bool chord) {
  DiscSplit out;
  if (poly.size() < 3) return out;
  float maxD2 = 0.0f;
  for (const glm::vec2& v : poly) maxD2 = std::max(maxD2, glm::dot(v, v));
  if (maxD2 <= r * r) {
    out.inside = poly;
    return out;
  }
  bool reaches = PointInConvexPolygon(glm::vec2(0.0f), poly);
  for (size_t i = 0; i < poly.size() && !reaches; ++i) {
    reaches = PointSegmentDistance(glm::vec2(0.0f), poly[i], poly[(i + 1) % poly.size()]) < r;
  }
  if (!reaches) {
    out.outside.push_back(poly);
    return out;
  }
  if (chord) {
    std::vector<glm::vec2> hits;
    for (size_t i = 0; i < poly.size(); ++i) {
      const glm::vec2 a = poly[i], e = poly[(i + 1) % poly.size()] - a;
      const float qa = glm::dot(e, e);
      if (qa < 1e-10f) continue;
      const float qb = 2.0f * glm::dot(a, e), qc = glm::dot(a, a) - r * r;
      const float disc = qb * qb - 4.0f * qa * qc;
      if (disc < 0.0f) continue;
      const float root = std::sqrt(disc);
      for (const float t : {(-qb - root) / (2.0f * qa), (-qb + root) / (2.0f * qa)}) {
        if (t >= 0.0f && t < 1.0f) hits.push_back(a + e * t);
      }
    }
    if (hits.size() == 2 && glm::distance(hits[0], hits[1]) > 1e-3f) {
      const glm::vec2 dir = glm::normalize(hits[1] - hits[0]);
      glm::vec2 n(-dir.y, dir.x);
      if (glm::dot(n, hits[0]) > 0.0f) n = -n;  // Toward the origin.
      const float d = glm::dot(n, hits[0]);
      out.hasChord = true;
      out.chordN = n;
      out.chordD = d;
      out.inside = KeepSide(poly, n, d);
      std::vector<glm::vec2> rest = KeepSide(poly, -n, -d);
      if (rest.size() >= 3) out.outside.push_back(std::move(rest));
      if (out.inside.size() < 3) out.inside.clear();
      return out;
    }
  }
  const float step = 6.28318530718f / static_cast<float>(kBoundarySegments);
  const float apothem = r * std::cos(0.5f * step);
  std::vector<glm::vec2> remaining = poly;
  for (int i = 0; i < kBoundarySegments && remaining.size() >= 3; ++i) {
    const float mid = (static_cast<float>(i) + 0.5f) * step;
    const glm::vec2 m(std::cos(mid), std::sin(mid));
    bool past = false;
    for (const glm::vec2& v : remaining) past |= glm::dot(m, v) > apothem + 1e-5f;
    if (!past) continue;
    std::vector<glm::vec2> piece = KeepSide(remaining, m, apothem);
    if (piece.size() >= 3 && PolygonArea(piece) > 1e-3f) out.outside.push_back(std::move(piece));
    remaining = KeepSide(remaining, -m, -apothem);
  }
  if (remaining.size() >= 3 && PolygonArea(remaining) > 1e-3f) out.inside = std::move(remaining);
  return out;
}

// True when the axis-aligned rectangle [lo, hi] leaves the playable area
// shrunk by `margin` (the square, and the circle on a round map).
bool RectOffPlayable(const Scene& scene, glm::vec2 lo, glm::vec2 hi, float margin) {
  for (const glm::vec2 p : {lo, glm::vec2(hi.x, lo.y), hi, glm::vec2(lo.x, hi.y)}) {
    if (!InsidePlayableArea(scene, p.x, p.y, margin)) return true;
  }
  return false;
}

// A buildable lot of a block (issue #151, roadmap 3.1): the footprint plus
// where and what it fronts. Becomes one Building (and its Obstacle
// prism(s)), plus a no-detail one per piece the playable circle cuts off;
// see UrbanParcel for the public mirror.
struct Parcel {
  std::vector<glm::vec2> footprint;  // Counter-clockwise.
  int frontageEdge = 0;
  UrbanStreetClass street = UrbanStreetClass::Cross;
  float depth = 0.0f;
  bool corner = false;
  int block = -1;
  bool forceResidential = false;  // Detached slabs in a long apartment-row block.
  // Per-parcel draw from the layout rng (the same stream position the old
  // per-building height jitter used, so layouts never shift): picks the
  // BuildingKind from the weighted table.
  float kindRoll = -1.0f;  // Negative until drawn.
  // Issue #398: the footprint is not wholly inside the playable circle (its
  // block reaches past the boundary, or it belongs to the off-map
  // continuation). Informational: SplitParcelsAtCircle decides the detail.
  bool offMap = false;
  // Round map (issue #398), set by SplitParcelsAtCircle after the buildings
  // are planned on the whole footprints: `footprint` is then the full-detail
  // part inside the circle and `plainPieces` the no-detail rest past it;
  // `detailed` false means the whole parcel lies past the circle (and
  // `plainPieces` is all of it). `boundaryEdge` is the footprint edge on the
  // cut: a blank party wall against the plain piece (no windows or doors).
  bool detailed = true;
  int boundaryEdge = -1;
  std::vector<std::vector<glm::vec2>> plainPieces;
  std::vector<glm::vec2> wholeFootprint;  // Before the split; empty when unsplit.
  // The frontage doorway would open past the circle (or onto the cut): the
  // building keeps full detail as a solid one (painted door, windows, roof
  // dressing) instead of a hollow shell nobody can walk into.
  bool noDoor = false;
};

// Street class of the street a block edge `a -> b` fronts (`inward` points
// into the block). Probes just outside the building line and takes the
// street band it is nearest to: the artery and branch roads, or the local
// cuts of this side of the artery. (There is no rim street any more: blocks
// spill past the map edge, issue #398, so a frontage near the boundary
// fronts a real street like any other.)
UrbanStreetClass FrontageClass(const CityPlan& city, glm::vec2 a, glm::vec2 b, glm::vec2 inward,
                               const MapGeneratorConfig& c) {
  const glm::vec2 probe = (a + b) * 0.5f - inward * (c.sidewalkWidth + 0.5f);
  const glm::vec2 edgeDir = glm::normalize(b - a);
  constexpr float kParallel = 0.8f;  // |cos| between the edge and the street it fronts.
  float best = std::numeric_limits<float>::infinity();
  UrbanStreetClass cls = UrbanStreetClass::Cross;
  for (const UrbanRoad& road : city.streets.roads) {
    for (size_t i = 0; i + 1 < road.centerline.size(); ++i) {
      const glm::vec2 p(road.centerline[i].x, road.centerline[i].z);
      const glm::vec2 q(road.centerline[i + 1].x, road.centerline[i + 1].z);
      if (glm::length(q - p) < 1e-4f ||
          std::fabs(glm::dot(edgeDir, glm::normalize(q - p))) < kParallel) {
        continue;
      }
      const float d = PointSegmentDistance(probe, p, q) - road.width * 0.5f;
      if (d < best) {
        best = d;
        cls = UrbanStreetClass::Highway;
      }
    }
  }
  const ArterySpec& artery = city.highway.artery;
  const int side = glm::dot(probe - artery.origin, artery.normal) >= 0.0f ? 1 : -1;
  for (const StreetCut& cut : city.streets.cuts) {
    if (cut.cls == UrbanStreetClass::Highway || cut.side != side) continue;
    if (std::fabs(glm::dot(edgeDir, cut.dir)) < kParallel) continue;
    if (cut.InGap(glm::dot(probe - cut.origin, cut.dir))) continue;  // Not paved here.
    const glm::vec2 n(-cut.dir.y, cut.dir.x);
    const float d = std::fabs(glm::dot(probe - cut.origin, n)) - cut.width * 0.5f;
    if (d < best) {
      best = d;
      cls = cut.cls;
    }
  }
  // A level band fronts like a back street.
  for (const TerrainWallSpec& w : city.terrain.walls) {
    size_t k = 0;
    const float d = std::fabs(w.Dist(probe, &k)) - w.cutWidth * 0.5f;
    if (std::fabs(glm::dot(edgeDir, w.SegDir(k))) < kParallel) continue;
    if (d < best) {
      best = d;
      cls = UrbanStreetClass::Cross;
    }
  }
  return cls;
}

// Winds a parcel counter-clockwise (keeping `frontageEdge` on the same
// edge) and fills in `depth` as the footprint's extent behind the frontage.
// True when no two non-adjacent edges of `polygon` meet: a sliver block's
// collapsed inset can fold into a bowtie, no footprint for a building.
bool SimplePolygon(const std::vector<glm::vec2>& polygon) {
  const size_t n = polygon.size();
  const auto cross = [](glm::vec2 a, glm::vec2 b) { return a.x * b.y - a.y * b.x; };
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 a0 = polygon[i], a1 = polygon[(i + 1) % n];
    for (size_t j = i + 2; j < n; ++j) {
      if (i == 0 && j + 1 == n) continue;  // Adjacent through the wrap.
      const glm::vec2 b0 = polygon[j], b1 = polygon[(j + 1) % n];
      const float d1 = cross(a1 - a0, b0 - a0), d2 = cross(a1 - a0, b1 - a0);
      const float d3 = cross(b1 - b0, a0 - b0), d4 = cross(b1 - b0, a1 - b0);
      if (((d1 > 0.0f) != (d2 > 0.0f)) && ((d3 > 0.0f) != (d4 > 0.0f))) return false;
    }
  }
  return true;
}

void FinishParcel(Parcel* parcel) {
  std::vector<glm::vec2>& fp = parcel->footprint;
  const int n = static_cast<int>(fp.size());
  parcel->frontageEdge = ((parcel->frontageEdge % n) + n) % n;
  if (PolygonSignedArea(fp) < 0.0f) {
    std::reverse(fp.begin(), fp.end());
    // Edge i (v_i -> v_i+1) runs backwards as edge n - 2 - i, the last
    // one (v_n-1 -> v_0) wrapping round to n - 1.
    parcel->frontageEdge = (((n - 2 - parcel->frontageEdge) % n) + n) % n;
  }
  const glm::vec2 a = fp[parcel->frontageEdge];
  const glm::vec2 b = fp[(parcel->frontageEdge + 1) % fp.size()];
  const glm::vec2 inward = glm::normalize(glm::vec2(-(b - a).y, (b - a).x));  // Left of a->b.
  float depth = 0.0f;
  for (const glm::vec2& v : fp) depth = std::max(depth, glm::dot(v - a, inward));
  parcel->depth = depth;
}

UrbanParcel ToPublicParcel(const Parcel& parcel) {
  return UrbanParcel{parcel.footprint, parcel.frontageEdge, parcel.street, parcel.depth,
                     parcel.corner,    parcel.block,        parcel.offMap, parcel.detailed};
}

// Smaller footprints than this never become buildings.
constexpr float kMinBuildingArea = 1.0f;

// Appends a prism over `footprint` from the ground (plus `baseLift`) up
// `height`, tagged with its Building index; returns the obstacle index, or
// -1 when the footprint is smaller than `minArea`.
int AddPolygonBuilding(Scene* scene, std::vector<glm::vec2> footprint, float baseLift,
                       float height, int building, const GroundY& groundY,
                       float minArea = kMinBuildingArea) {
  if (footprint.size() < 3 || PolygonArea(footprint) < minArea) return -1;
  if (PolygonSignedArea(footprint) < 0.0f) std::reverse(footprint.begin(), footprint.end());
  AABB bounds;
  bounds.min = glm::vec3(std::numeric_limits<float>::infinity(), 0.0f,
                         std::numeric_limits<float>::infinity());
  bounds.max = glm::vec3(-std::numeric_limits<float>::infinity(), height,
                         -std::numeric_limits<float>::infinity());
  glm::vec2 center(0.0f);
  for (const glm::vec2& p : footprint) {
    center += p;
    bounds.min.x = std::min(bounds.min.x, p.x);
    bounds.max.x = std::max(bounds.max.x, p.x);
    bounds.min.z = std::min(bounds.min.z, p.y);
    bounds.max.z = std::max(bounds.max.z, p.y);
  }
  center /= static_cast<float>(footprint.size());
  const float baseY = groundY(center.x, center.y) + baseLift;
  bounds.min.y = baseY;
  bounds.max.y = baseY + height;
  scene->obstacles.push_back(Obstacle{bounds, std::move(footprint), ObstacleKind::Generic, building});
  return static_cast<int>(scene->obstacles.size()) - 1;
}

bool PolygonClearOfRoads(const std::vector<glm::vec2>& polygon,
                         const std::vector<UrbanRoad>& roads, float extra) {
  for (const UrbanRoad& road : roads) {
    const float clearance = road.width * 0.5f + extra;
    for (size_t i = 0; i + 1 < road.centerline.size(); ++i) {
      const glm::vec2 a(road.centerline[i].x, road.centerline[i].z);
      const glm::vec2 b(road.centerline[i + 1].x, road.centerline[i + 1].z);
      if (PointInConvexPolygon(a, polygon) || PointInConvexPolygon(b, polygon)) return false;
      for (size_t edge = 0; edge < polygon.size(); ++edge) {
        if (PointSegmentDistance(polygon[edge], a, b) < clearance) return false;
        const glm::vec2 midpoint = (polygon[edge] + polygon[(edge + 1) % polygon.size()]) * 0.5f;
        if (PointSegmentDistance(midpoint, a, b) < clearance) return false;
      }
    }
  }
  return true;
}

// Frontage-following building rows: each block edge gets one or more
// parcels whose outer walls lie on the (possibly angled) frontage, with
// wall-to-wall junctions, seeded alley gaps and at least one opening into
// the courtyard. Acute wedge blocks whose inner ring collapses become one
// real angled parcel; blocks whose first inset collapses stay open. Appends
// to `out`; `characterRoll` receives the block's neighbourhood draw.
void PlanBlockParcels(const CityPlan& city, const UrbanBlock& block, size_t blockIndex,
                      const MapGeneratorConfig& c, Rng* rng, std::vector<Parcel>* out,
                      float* characterRoll) {
  const bool park = rng->Chance(0.10f);  // Pocket park/open lot.
  *characterRoll = rng->Unit01();
  if (block.empty || (park && !block.apartmentRow)) return;
  std::vector<glm::vec2> outer = InsetConvexPolygon(block.vertices, c.sidewalkWidth);
  if (outer.size() < 3 || PolygonArea(outer) < c.minPolygonArea ||
      !PolygonClearOfRoads(outer, city.streets.roads, c.sidewalkWidth)) {
    return;
  }
  glm::vec2 blockCentroid(0.0f);
  for (const glm::vec2& p : outer) blockCentroid += p;
  blockCentroid /= static_cast<float>(outer.size());
  auto inwardOf = [&](glm::vec2 a, glm::vec2 b) {
    glm::vec2 inward = glm::normalize(glm::vec2(-(b - a).y, (b - a).x));
    if (glm::dot(inward, blockCentroid - a) < 0.0f) inward = -inward;
    return inward;
  };
  const float mapHalf = UrbanMapHalfExtent(c);
  auto emit = [&](Parcel parcel) {
    if (parcel.footprint.size() < 3 || PolygonArea(parcel.footprint) < kMinBuildingArea) return;
    parcel.block = static_cast<int>(blockIndex);
    if (parcel.kindRoll < 0.0f) parcel.kindRoll = rng->Unit01();
    // After its draw, so the stream stays put. (Flat cities keep their
    // pinned layouts; the bent level bands are what carve such slivers.)
    if (city.terrain.enabled && !SimplePolygon(parcel.footprint)) return;
    FinishParcel(&parcel);
    for (const glm::vec2& v : parcel.footprint) {
      parcel.offMap |= glm::length(v) > mapHalf - 1e-3f;  // Past the playable circle.
    }
    out->push_back(std::move(parcel));
  };
  // Sets the parcel's frontage edge and street: the longest edge lying on the
  // building line (edges on it beat any chord), fronting the street beyond it.
  auto placeFrontage = [&](Parcel* parcel) {
    const std::vector<glm::vec2>& fp = parcel->footprint;
    float best = -1.0f;
    bool bestOnLine = false;
    for (size_t i = 0; i < fp.size(); ++i) {
      const glm::vec2 a = fp[i], b = fp[(i + 1) % fp.size()];
      const float length = glm::length(b - a);
      const bool onLine = DistanceToPolygonEdges(a, outer) < 1e-3f &&
                          DistanceToPolygonEdges(b, outer) < 1e-3f &&
                          DistanceToPolygonEdges((a + b) * 0.5f, outer) < 1e-3f;
      if (onLine && !bestOnLine) best = -1.0f;
      if ((onLine || !bestOnLine) && length > best) {
        best = length;
        bestOnLine = onLine;
        parcel->frontageEdge = static_cast<int>(i);
      }
    }
    const glm::vec2 fa = fp[parcel->frontageEdge];
    const glm::vec2 fb = fp[(parcel->frontageEdge + 1) % fp.size()];
    parcel->street = FrontageClass(city, fa, fb, inwardOf(fa, fb), c);
  };

  if (block.apartmentRow) {
    // Freestanding apartment slabs lean across the short dimension, matching
    // the long-block schematic. They sit well inside the block instead of
    // consuming its full depth, and their wide lawns/courts keep the row from
    // reading as one partitioned warehouse.
    bool any = false;
    for (std::vector<glm::vec2>& slab : ApartmentRowSlabs(outer, c, blockIndex)) {
      Parcel parcel;
      parcel.footprint = std::move(slab);
      parcel.forceResidential = true;
      placeFrontage(&parcel);
      emit(std::move(parcel));
      any = true;
    }
    if (any) return;
  }

  std::vector<glm::vec2> inner = InsetConvexPolygon(outer, c.buildingDepth);
  const std::vector<glm::vec2> courtyard = InsetConvexPolygon(outer, c.buildingDepth + 1.2f);
  // A deep inset can collapse an edge into a self-crossing "bowtie" while
  // keeping the vertex count; a usable ring needs every inner edge to still
  // run alongside its frontage and the courtyard to stay convex.
  auto ringUsable = [&]() {
    if (inner.size() != outer.size() || courtyard.size() < 3 ||
        PolygonArea(courtyard) < c.minPolygonArea * 0.5f) {
      return false;
    }
    for (size_t e = 0; e < outer.size(); ++e) {
      const size_t next = (e + 1) % outer.size();
      if (glm::dot(outer[next] - outer[e], inner[next] - inner[e]) <= 0.0f) return false;
      const glm::vec2 a = inner[e] - inner[(e + outer.size() - 1) % outer.size()];
      const glm::vec2 b = inner[next] - inner[e];
      if (a.x * b.y - a.y * b.x <= 0.0f) return false;
    }
    return true;
  };
  if (!ringUsable()) {
    // Too shallow for a courtyard ring (opposite frontages would overlap):
    // a row of slab parcels along the block's longest frontage instead.
    // An acute wedge block keeps its sharp corner in the end slab.
    glm::vec2 axis(1.0f, 0.0f);
    float longest = 0.0f;
    for (size_t e = 0; e < outer.size(); ++e) {
      const glm::vec2 d = outer[(e + 1) % outer.size()] - outer[e];
      const float length = glm::length(d);
      if (length > longest) {
        longest = length;
        axis = d / length;
      }
    }
    float lo = std::numeric_limits<float>::infinity(), hi = -lo;
    for (const glm::vec2& p : outer) {
      lo = std::min(lo, glm::dot(axis, p));
      hi = std::max(hi, glm::dot(axis, p));
    }
    const int count = std::clamp(static_cast<int>(std::lround((hi - lo) / 14.0f)), 1, 4);
    std::vector<std::vector<glm::vec2>> slabs = {outer};
    for (int i = 1; i < count; ++i) {
      CutStreet(&slabs, axis * (lo + (hi - lo) * static_cast<float>(i) / count),
                glm::vec2(-axis.y, axis.x), c.gapWidth);
    }
    for (auto& slab : slabs) {
      if (PolygonArea(slab) < c.minPolygonArea * 0.35f) continue;
      // The slab fronts the longest of its edges that lie on the building
      // line; it is a corner piece when it keeps one of the block's corners.
      Parcel parcel;
      parcel.footprint = std::move(slab);
      for (const glm::vec2& v : parcel.footprint) {
        for (const glm::vec2& o : outer) parcel.corner |= glm::distance(v, o) < 1e-3f;
      }
      placeFrontage(&parcel);
      emit(std::move(parcel));
    }
    return;
  }

  // Plan every junction first so the block is guaranteed an opening.
  const size_t edges = outer.size();
  std::vector<bool> cornerGap(edges);
  std::vector<std::vector<bool>> innerGap(edges);
  std::vector<int> pieces(edges);
  bool anyGap = false;
  for (size_t e = 0; e < edges; ++e) {
    const float length = glm::distance(outer[e], outer[(e + 1) % edges]);
    const int count = std::clamp(static_cast<int>(std::lround(length / 12.0f)), 1, 5);
    pieces[e] = length < c.gapWidth + 2.5f ? 0 : count;
    innerGap[e].assign(static_cast<size_t>(std::max(0, count - 1)), false);
    for (size_t j = 0; j < innerGap[e].size(); ++j) {
      innerGap[e][j] = rng->Chance(c.gapProbability);
      anyGap |= innerGap[e][j];
    }
    cornerGap[e] = rng->Chance(c.gapProbability * 0.6f);
    anyGap |= cornerGap[e];
  }
  if (!anyGap) cornerGap[blockIndex % edges] = true;
  // A lone piece between two merged corners would chain them into one fat
  // building; split it along the street instead so each corner gets its own.
  for (size_t e = 0; e < edges; ++e) {
    const float length = glm::distance(outer[e], outer[(e + 1) % edges]);
    if (pieces[e] == 1 && !cornerGap[e] && !cornerGap[(e + 1) % edges] && length >= 8.0f) {
      pieces[e] = 2;
      innerGap[e].assign(1, false);
    }
  }

  struct Piece {
    std::vector<glm::vec2> footprint;
    bool atStart, atEnd;  // Touches the corner at the edge's start/end.
  };
  std::vector<std::vector<Piece>> rows(edges);
  std::vector<bool> lateSplit(edges, false);
  for (size_t e = 0; e < edges; ++e) {
    if (!pieces[e]) continue;
    const size_t next = (e + 1) % edges;
    const float length = glm::distance(outer[e], outer[next]);
    const int count = pieces[e];
    std::vector<float> bounds(count + 1);
    for (int i = 0; i <= count; ++i) {
      bounds[i] = static_cast<float>(i) / static_cast<float>(count);
    }
    for (int i = 1; i < count; ++i) {
      bounds[i] += rng->Float(-0.12f, 0.12f) / static_cast<float>(count);
    }
    const float halfGapT = c.gapWidth * 0.5f / length;
    // Party walls drop perpendicularly from the frontage onto the inner ring
    // (instead of converging on the block centroid); an occasional wall gets
    // a lateral skew, shared across the junction so alleys keep parallel
    // walls. Corner pieces still clamp onto the inner ring's miter.
    const glm::vec2 innerDelta = inner[next] - inner[e];
    const float innerLen = glm::length(innerDelta);
    const glm::vec2 innerDir = innerDelta / innerLen;
    std::vector<float> wallSkew(count + 1, 0.0f);
    for (int i = 1; i < count; ++i) {
      if (rng->Chance(0.2f)) wallSkew[i] = rng->Float(-0.5f, 0.5f) * c.buildingDepth;
    }
    // Walls beside a merged corner stay square so the corner building's hull
    // never reaches into its neighbor.
    if (!cornerGap[e]) wallSkew[1] = 0.0f;
    if (!cornerGap[next]) wallSkew[count - 1] = 0.0f;
    auto innerU = [&](float t, float skew) {
      const glm::vec2 foot = glm::mix(outer[e], outer[next], t);
      return std::clamp(glm::dot(foot - inner[e], innerDir) + skew, 0.0f, innerLen);
    };
    for (int i = 0; i < count; ++i) {
      float ta = bounds[i], tb = bounds[i + 1];
      // Corner alleys are cut square to a street below, not by trimming ends.
      if (i > 0 && innerGap[e][i - 1]) ta += halfGapT;
      if (i < count - 1 && innerGap[e][i]) tb -= halfGapT;
      if (tb - ta < 0.04f) continue;
      // A hair's width of separation at the corners (invisible at render
      // scale) keeps adjacent quads' radial sides from running exactly
      // along one another, which exact-collinearity tests can't classify.
      ta = std::max(ta, 0.0005f);
      tb = std::min(tb, 0.9995f);
      float ua = innerU(ta, wallSkew[i]), ub = innerU(tb, wallSkew[i + 1]);
      if (ub < ua) ua = ub = (ua + ub) * 0.5f;
      std::vector<glm::vec2> footprint = {
          glm::mix(outer[e], outer[next], ta), glm::mix(outer[e], outer[next], tb),
          inner[e] + innerDir * ub, inner[e] + innerDir * ua};
      // A back wall pinched to a point becomes a (still convex) triangle.
      if (ub - ua < 0.05f) footprint.pop_back();
      if (PolygonArea(footprint) < c.minPolygonArea * 0.18f) continue;
      rows[e].push_back({std::move(footprint), i == 0, i == count - 1});
    }
  }

  // Keep the part of `poly` on the side of the line (point, dir) that `keep` is on.
  auto clipToSide = [](const std::vector<glm::vec2>& poly, glm::vec2 point, glm::vec2 dir,
                       glm::vec2 keep) {
    glm::vec2 n(-dir.y, dir.x);
    if (glm::dot(keep - point, n) < 0.0f) n = -n;
    // A hair's width of separation keeps the seam from reading as overlap to
    // exact-collinearity tests.
    point += n * 0.002f;
    std::vector<glm::vec2> result;
    for (size_t k = 0; k < poly.size(); ++k) {
      const glm::vec2 a = poly[k], b = poly[(k + 1) % poly.size()];
      const float da = glm::dot(a - point, n), db = glm::dot(b - point, n);
      if (da >= 0.0f) result.push_back(a);
      if ((da >= 0.0f) != (db >= 0.0f)) result.push_back(glm::mix(a, b, da / (da - db)));
    }
    return result;
  };
  const float minArea = c.minPolygonArea * 0.18f;
  // Corner alleys: both walls are cut square to one of the two streets, so
  // they run parallel and the passage keeps its full width. (Cutting each
  // piece square to its own street leaves a wedge at non-right corners.) If
  // neither orientation leaves usable pieces, the corner merges instead.
  auto cutAlley = [&](size_t e, size_t next, bool randomFirst) {
    if (next == e || rows[e].empty() || rows[next].empty()) return false;
    if (!rows[e].back().atEnd || !rows[next].front().atStart) return false;
    std::vector<glm::vec2>& pf = rows[e].back().footprint;
    std::vector<glm::vec2>& qf = rows[next].front().footprint;
    const glm::vec2 dirs[2] = {glm::normalize(outer[next] - outer[e]),
                               glm::normalize(outer[(next + 1) % edges] - outer[next])};
    const int first = randomFirst && rng->Chance(0.5f) ? 1 : 0;
    for (int attempt = 0; attempt < 2; ++attempt) {
      const int axis = (first + attempt) % 2;
      const glm::vec2 n = dirs[axis];
      const glm::vec2 along(-n.y, n.x);
      // The piece running along `n` backs off by the alley width; the other
      // piece is only trimmed where it would reach back past the corner (an
      // acute one), so at a right angle its wall stays flush with the street.
      const float pOff = axis == 0 ? -(c.gapWidth + 0.01f) : 0.01f;
      const float qOff = axis == 0 ? -0.01f : c.gapWidth + 0.01f;
      const glm::vec2 a = outer[next] + n * pOff;
      const glm::vec2 b = outer[next] + n * qOff;
      std::vector<glm::vec2> pt = clipToSide(pf, a, along, a - n * 1000.0f);
      std::vector<glm::vec2> qt = clipToSide(qf, b, along, b + n * 1000.0f);
      if (pt.size() < 3 || qt.size() < 3 || PolygonArea(pt) < minArea ||
          PolygonArea(qt) < minArea) {
        continue;
      }
      pf = std::move(pt);
      qf = std::move(qt);
      return true;
    }
    return false;
  };
  for (size_t e = 0; e < edges; ++e) {
    const size_t next = (e + 1) % edges;
    if (cornerGap[next] && !cutAlley(e, next, true)) cornerGap[next] = false;
  }

  // A corner alley can be planned but prove too short to cut, turning into a
  // merge above. If that leaves one piece spanning two merged corners, split
  // it now so two corner buildings cannot chain into a three-sided block.
  for (size_t e = 0; e < edges; ++e) {
    const size_t next = (e + 1) % edges;
    if (cornerGap[e] || cornerGap[next] || rows[e].size() != 1 ||
        !rows[e][0].atStart || !rows[e][0].atEnd) {
      continue;
    }
    const std::vector<glm::vec2>& footprint = rows[e][0].footprint;
    const glm::vec2 frontDir = glm::normalize(outer[next] - outer[e]);
    const glm::vec2 cutDir(-frontDir.y, frontDir.x);
    const glm::vec2 cutPoint = (footprint[0] + footprint[1]) * 0.5f;
    std::vector<glm::vec2> first = clipToSide(footprint, cutPoint, cutDir, footprint[0]);
    std::vector<glm::vec2> second = clipToSide(footprint, cutPoint, cutDir, footprint[1]);
    if (first.size() < 3 || second.size() < 3 || PolygonArea(first) < minArea ||
        PolygonArea(second) < minArea) {
      continue;
    }
    rows[e].clear();
    rows[e].push_back({std::move(first), true, false});
    rows[e].push_back({std::move(second), false, true});
    lateSplit[e] = true;
  }

  // Corners without an alley are one L-shaped building wrapping the corner,
  // not two buildings meeting on the miter line. Footprints must stay convex,
  // so the L is two pieces whose seam sits on the inner wall line of the
  // corner-owning piece, away from the frontage corner: the owner grows to
  // cover the whole corner and its neighbor is trimmed back to meet it.
  std::vector<std::pair<size_t, size_t>> order;  // (edge, index) per piece.
  std::vector<std::vector<size_t>> pieceId(edges);
  for (size_t e = 0; e < edges; ++e) {
    for (size_t i = 0; i < rows[e].size(); ++i) {
      pieceId[e].push_back(order.size());
      order.push_back({e, i});
    }
  }
  std::vector<bool> trimmedStart(order.size(), false);
  std::vector<float> rolls(order.size(), -1.0f);
  // A late split replaces one RNG-planned piece, so its halves share one
  // kind draw to keep every later block on the same RNG stream. Offset the
  // second half deterministically so the neighboring Ls do not read as one.
  std::vector<int> splitGroup(order.size(), -1);
  std::vector<float> splitBaseRoll;
  std::vector<size_t> splitBasePiece;
  for (size_t e = 0; e < edges; ++e) {
    if (!lateSplit[e]) continue;
    const int group = static_cast<int>(splitBaseRoll.size());
    splitGroup[pieceId[e][0]] = group;
    splitGroup[pieceId[e][1]] = group;
    splitBaseRoll.push_back(-1.0f);
    splitBasePiece.push_back(order.size());
  }
  auto variedRoll = [](float roll) { return std::fmod(roll + 0.5f, 1.0f); };
  auto rememberSplitRoll = [&](size_t p, float h) {
    const int group = splitGroup[p];
    if (group >= 0 && splitBaseRoll[static_cast<size_t>(group)] < 0.0f) {
      splitBaseRoll[static_cast<size_t>(group)] = h;
      splitBasePiece[static_cast<size_t>(group)] = p;
    }
  };
  auto ensureRoll = [&](size_t p) {
    if (rolls[p] >= 0.0f) return;
    const int group = splitGroup[p];
    if (group < 0) {
      rolls[p] = rng->Unit01();
      return;
    }
    const size_t g = static_cast<size_t>(group);
    if (splitBaseRoll[g] < 0.0f) {
      splitBaseRoll[g] = rng->Unit01();
      splitBasePiece[g] = p;
      rolls[p] = splitBaseRoll[g];
    } else {
      rolls[p] = p == splitBasePiece[g] ? splitBaseRoll[g] : variedRoll(splitBaseRoll[g]);
    }
  };
  // Intersection parameter along `d1` from `p1` with the line (p2, d2).
  auto lineHit = [](glm::vec2 p1, glm::vec2 d1, glm::vec2 p2, glm::vec2 d2, float* t) {
    const float den = d1.x * d2.y - d1.y * d2.x;
    if (std::abs(den) < 1.0e-4f) return false;
    const glm::vec2 w = p2 - p1;
    *t = (w.x * d2.y - w.y * d2.x) / den;
    return true;
  };
  auto minimumWidth = [](const std::vector<glm::vec2>& poly) {
    float result = std::numeric_limits<float>::infinity();
    for (size_t i = 0; i < poly.size(); ++i) {
      const glm::vec2 edge = poly[(i + 1) % poly.size()] - poly[i];
      const float length = glm::length(edge);
      if (length < 1.0e-4f) continue;
      const glm::vec2 normal(-edge.y / length, edge.x / length);
      float lo = std::numeric_limits<float>::infinity();
      float hi = -lo;
      for (const glm::vec2& point : poly) {
        const float projection = glm::dot(point, normal);
        lo = std::min(lo, projection);
        hi = std::max(hi, projection);
      }
      result = std::min(result, hi - lo);
    }
    return result;
  };
  for (size_t e = 0; e < edges; ++e) {
    const size_t next = (e + 1) % edges;
    if (cornerGap[next] || next == e || rows[e].empty() || rows[next].empty()) continue;
    if (!rows[e].back().atEnd || !rows[next].front().atStart) continue;
    const size_t pid = pieceId[e].back(), qid = pieceId[next].front();
    if (pid == qid) continue;
    std::vector<glm::vec2>& pf = rows[e].back().footprint;
    std::vector<glm::vec2>& qf = rows[next].front().footprint;
    const size_t next2 = (next + 1) % edges;
    const glm::vec2 dirE = glm::normalize(inner[next] - inner[e]);
    const glm::vec2 dirN = glm::normalize(inner[next2] - inner[next]);
    const glm::vec2 frontE = glm::normalize(outer[next] - outer[e]);
    const glm::vec2 frontN = glm::normalize(outer[next2] - outer[next]);
    // The first piece owns the corner unless its far end is already trimmed
    // or the second piece is too short to give up the corner's depth.
    bool joined = false;
    for (int attempt = 0; attempt < 2 && !joined; ++attempt) {
      const bool pOwns = (attempt == 0) == !trimmedStart[pid];
      float t = 0.0f;
      if (pOwns) {
        // P's wall line runs on into the next street's frontage at G.
        if (!lineHit(outer[next], frontN, inner[e], dirE, &t) || t <= 0.0f) continue;
        if (glm::dot(qf[1] - outer[next], frontN) <= t + 0.5f) continue;
        const glm::vec2 g = outer[next] + frontN * t;
        std::vector<glm::vec2> trimmed = clipToSide(qf, inner[next], dirE, qf[1]);
        if (trimmed.size() < 3 || PolygonArea(trimmed) < minArea) continue;
        pf = {pf[0], pf[1], g, pf.back()};
        qf = std::move(trimmed);
        trimmedStart[qid] = true;
      } else {
        // Q's wall line runs back into the previous street's frontage at G.
        if (!lineHit(outer[next], -frontE, inner[next], dirN, &t) || t <= 0.0f) continue;
        if (glm::dot(outer[next] - pf[0], frontE) <= t + 0.5f) continue;
        const glm::vec2 g = outer[next] - frontE * t;
        std::vector<glm::vec2> trimmed = clipToSide(pf, inner[next], dirN, pf[0]);
        if (trimmed.size() < 3 || PolygonArea(trimmed) < minArea) continue;
        qf = {g, qf[0], qf[1], qf[2]};
        pf = std::move(trimmed);
      }
      joined = true;
    }
    if (!joined) {
      // Neither piece can give up the corner; open an alley instead of
      // leaving the two meeting at a point.
      cutAlley(e, next, false);
      continue;
    }
    // One building: the L's two halves share a kind draw.
    ensureRoll(pid);
    rolls[qid] = rolls[pid];
    rememberSplitRoll(qid, rolls[qid]);
  }
  for (size_t p = 0; p < order.size(); ++p) {
    ensureRoll(p);
    const size_t e = order[p].first;
    std::vector<glm::vec2>& footprint = rows[e][order[p].second].footprint;
    // Keep narrow temporary pieces available while resolving alleys and
    // corner merges, but do not emit the tapered slivers that can remain at
    // acute corners. Drawing their kind rolls above preserves the seeded RNG
    // stream for every later block.
    if (minimumWidth(footprint) < c.buildingDepth * 0.25f) continue;
    Parcel parcel;
    parcel.footprint = std::move(footprint);
    parcel.kindRoll = rolls[p];
    parcel.corner = (rows[e][order[p].second].atStart && !cornerGap[e]) ||
                    (rows[e][order[p].second].atEnd && !cornerGap[(e + 1) % edges]);
    placeFrontage(&parcel);
    emit(std::move(parcel));
  }
}

// Parcel pass over every block, in block order (the layout rng's draws
// here are the only ones the building fabric makes, so UrbanParcels can
// replay them). `characterRolls` gets one draw per block.
std::vector<Parcel> PlanParcels(const CityPlan& city, const MapGeneratorConfig& c, Rng* rng,
                                std::vector<float>* characterRolls) {
  std::vector<Parcel> parcels;
  characterRolls->assign(city.blocks.size(), 0.0f);
  for (size_t blockIndex = 0; blockIndex < city.blocks.size(); ++blockIndex) {
    PlanBlockParcels(city, city.blocks[blockIndex], blockIndex, c, rng, &parcels,
                     &(*characterRolls)[blockIndex]);
  }
  return parcels;
}

// --- Building archetypes (issue #151, roadmap 3.2) -------------------------

constexpr uint32_t kArchetypeStream = 0xa5c47e75u;  // Floors, variants.
constexpr uint32_t kEnterableStream = 0x7d1f0b2du;   // Which parcels are hollow.
constexpr uint32_t kRoofStream = 0x61c88647u;        // Roof access draws (issue #160).
constexpr uint32_t kMassingStream = 0x3a55196eu;    // Parapets, roof furniture, awnings.
constexpr uint32_t kTankStream = 0xcda412b7u;

// Street-class-weighted kind table, Residential/MixedUse/Office/Commercial/
// Garage (Civic is reserved for the landmark towers). Artery frontage leans
// office/mixed-use, back streets residential/warehouse.
const float kKindWeights[3][kBuildingKindCount] = {
    /* Highway */ {0.08f, 0.34f, 0.40f, 0.10f, 0.0f, 0.08f},
    /* Avenue  */ {0.26f, 0.30f, 0.24f, 0.12f, 0.0f, 0.08f},
    /* Cross   */ {0.42f, 0.15f, 0.09f, 0.20f, 0.0f, 0.14f},
};
// Per-character multipliers on the table above (Mixed/Downtown/Residential/
// Industrial), so a block's buildings agree with their neighbours.
const float kCharacterBias[4][kBuildingKindCount] = {
    /* Mixed       */ {1.0f, 1.0f, 1.0f, 1.0f, 0.0f, 1.0f},
    /* Downtown    */ {0.5f, 1.6f, 3.0f, 0.7f, 0.0f, 1.2f},
    /* Residential */ {2.5f, 1.3f, 0.3f, 0.5f, 0.0f, 0.6f},
    /* Industrial  */ {0.4f, 0.5f, 0.6f, 2.5f, 0.0f, 2.0f},
};

int CharacterIndex(BlockCharacter character) {
  switch (character) {
    case BlockCharacter::Downtown: return 1;
    case BlockCharacter::Residential: return 2;
    case BlockCharacter::Industrial: return 3;
    default: return 0;
  }
}

// A block's character from its roll: blocks with artery frontage are mostly
// downtown, the rest mostly residential, unless the config forces one.
BlockCharacter DrawCharacter(float roll, bool highwayFrontage, const MapGeneratorConfig& c) {
  if (c.character != BlockCharacter::Auto) return c.character;
  const BlockCharacter order[4] = {BlockCharacter::Downtown, BlockCharacter::Mixed,
                                   BlockCharacter::Residential, BlockCharacter::Industrial};
  const float downtownWeights[4] = {0.45f, 0.30f, 0.10f, 0.15f};
  const float outskirtWeights[4] = {0.10f, 0.30f, 0.40f, 0.20f};
  const float* weights = highwayFrontage ? downtownWeights : outskirtWeights;
  float acc = 0.0f;
  for (int i = 0; i < 4; ++i) {
    acc += weights[i];
    if (roll < acc) return order[i];
  }
  return order[3];
}

BuildingKind DrawKind(float roll, UrbanStreetClass street, BlockCharacter character) {
  const float* base = kKindWeights[static_cast<int>(street)];
  const float* bias = kCharacterBias[CharacterIndex(character)];
  float total = 0.0f;
  for (int k = 0; k < kBuildingKindCount; ++k) total += base[k] * bias[k];
  float acc = 0.0f;
  for (int k = 0; k < kBuildingKindCount; ++k) {
    acc += base[k] * bias[k] / total;
    if (roll < acc) return static_cast<BuildingKind>(k);
  }
  return BuildingKind::Residential;
}

// Floor count/height per kind; the building's height follows from them
// (replacing the old cluster +-1.2 draw), kept within the config's ordinary
// height range by trimming/adding floors.
void DrawFloors(Building* b, const MapGeneratorConfig& c, Rng* rng) {
  // Storey heights trimmed (issue #370 review): a slice of wall is shaved
  // off both above and below each window band, so windows sit lower --
  // centred in the wall, sill at a lean-friendly height -- and upper storeys
  // stack closer to the ground. WindowSpecFor's sills centre each kind's
  // panes within these heights; keep them in sync.
  switch (b->kind) {
    case BuildingKind::Residential:
      b->groundFloorHeight = b->floorHeight = 2.7f;
      b->floorCount = rng->Int(2, 3);
      break;
    case BuildingKind::MixedUse:
      b->groundFloorHeight = 4.0f;  // Shopfront floor.
      b->floorHeight = 2.7f;
      b->floorCount = rng->Int(2, 3);
      break;
    case BuildingKind::Office:
      b->groundFloorHeight = b->floorHeight = 3.2f;
      b->floorCount = rng->Int(2, 3);
      break;
    case BuildingKind::Commercial:
      b->groundFloorHeight = b->floorHeight = rng->Float(4.5f, 5.5f);  // One tall hall.
      b->floorCount = 1;
      break;
    case BuildingKind::Garage:
      b->groundFloorHeight = b->floorHeight = 2.6f;  // Parking decks.
      b->floorCount = rng->Int(2, 3);
      break;
    case BuildingKind::Civic:
      b->groundFloorHeight = b->floorHeight = 3.2f;
      b->floorCount = 4;
      break;
  }
  while (b->floorCount > 1 && b->Height() > c.maxBuildingHeight + 1e-3f) --b->floorCount;
  while (b->Height() < c.minBuildingHeight - 1e-3f) ++b->floorCount;
}

// A smooth city-wide height field in [0, 1]: two crossing low-frequency waves
// with seeded direction, wavelength and phase, so neighbouring parcels land
// at similar heights and the skyline rises and falls in broad clusters.
struct SkylineField {
  glm::vec2 dir[2];
  float freq[2], phase[2];
  explicit SkylineField(Rng* rng) {
    for (int i = 0; i < 2; ++i) {
      const float angle = rng->Float(0.0f, kPi);
      dir[i] = glm::vec2(std::cos(angle), std::sin(angle));
      freq[i] = 2.0f * kPi / rng->Float(70.0f, 130.0f);
      phase[i] = rng->Float(0.0f, 2.0f * kPi);
    }
  }
  float At(glm::vec2 p) const {
    float v = 0.5f;
    for (int i = 0; i < 2; ++i) v += 0.25f * std::sin(glm::dot(dir[i], p) * freq[i] + phase[i]);
    return v;
  }
};

// Kind, floors, facade variant per parcel, then the landmark
// towers (Civic, from the layout rng exactly where the old tower pick drew).
std::vector<Building> PlanBuildings(const std::vector<Parcel>& parcels,
                                    const std::vector<float>& characterRolls, uint32_t seed,
                                    const MapGeneratorConfig& c, Rng* layoutRng) {
  Rng rng(seed ^ kArchetypeStream);
  Rng skylineRng(seed ^ kSkylineStream);
  const SkylineField skyline(&skylineRng);
  std::vector<bool> highwayFrontage(characterRolls.size(), false);
  for (const Parcel& parcel : parcels) {
    if (parcel.street == UrbanStreetClass::Highway) highwayFrontage[parcel.block] = true;
  }
  std::vector<glm::vec2> blockCenter(characterRolls.size(), glm::vec2(0.0f));
  std::vector<int> blockParcels(characterRolls.size(), 0);
  for (const Parcel& parcel : parcels) {
    glm::vec2 center(0.0f);
    for (const glm::vec2& v : parcel.footprint) center += v;
    blockCenter[parcel.block] += center / static_cast<float>(parcel.footprint.size());
    ++blockParcels[parcel.block];
  }
  for (size_t i = 0; i < blockCenter.size(); ++i) {
    if (blockParcels[i] > 0) blockCenter[i] /= static_cast<float>(blockParcels[i]);
  }
  std::vector<Building> buildings;
  buildings.reserve(parcels.size());
  for (size_t i = 0; i < parcels.size(); ++i) {
    const Parcel& parcel = parcels[i];
    const BlockCharacter character =
        DrawCharacter(characterRolls[parcel.block], highwayFrontage[parcel.block], c);
    Building b;
    b.kind = parcel.forceResidential
                 ? BuildingKind::Residential
                 : DrawKind(parcel.kindRoll, parcel.street, character);
    b.parcel = static_cast<int>(i);
    b.block = parcel.block;
    DrawFloors(&b, c, &rng);
    // Residential/mixed/office parcels follow the skyline field up to the
    // config's skyline cap: low districts keep the old 2-3 floors, tall ones
    // reach 6-8, with at most a floor of jitter inside a cluster.
    if (b.kind == BuildingKind::Residential || b.kind == BuildingKind::MixedUse ||
        b.kind == BuildingKind::Office) {
      // One field sample per block (the mean of its parcels' centres), so a
      // block's buildings share a height band and neighbours stay close.
      const glm::vec2 center = blockCenter[parcel.block];
      float v = skyline.At(center) + (characterRolls[parcel.block] - 0.5f) * 0.16f;
      const BlockCharacter character =
          DrawCharacter(characterRolls[parcel.block], highwayFrontage[parcel.block], c);
      if (character == BlockCharacter::Downtown) v += 0.2f;
      if (character == BlockCharacter::Industrial) v -= 0.2f;
      v = std::clamp(v, 0.0f, 1.0f);
      const float target = c.minBuildingHeight + (c.skylineMaxHeight - c.minBuildingHeight) * v * v;
      int floors = static_cast<int>(
                       std::lround((target - b.groundFloorHeight) / b.floorHeight)) + 1;
      const float jitter = skylineRng.Float(0.0f, 1.0f);
      if (jitter < 0.2f) --floors;
      else if (jitter > 0.8f) ++floors;
      b.floorCount = std::max(2, floors);
      while (b.floorCount > 2 && b.Height() > c.skylineMaxHeight + 1e-3f) --b.floorCount;
    }
    b.style = static_cast<int>(b.kind) * 2 + (rng.Chance(0.5f) ? 1 : 0);
    // Draw kept so the stream stays as it was while top-floor setbacks are off.
    (void)rng.Chance(0.6f);
    buildings.push_back(b);
  }

  // Landmark towers: the same two picks the old generator made.
  std::vector<size_t> candidates;
  for (size_t i = 0; i < buildings.size(); ++i) {
    if (!parcels[i].forceResidential) candidates.push_back(i);
  }
  const int towers = std::min<int>(c.towerCount, static_cast<int>(candidates.size()));
  for (int i = 0; i < towers && !candidates.empty(); ++i) {
    const size_t pick =
        static_cast<size_t>(layoutRng->Int(0, static_cast<int>(candidates.size()) - 1));
    Building& b = buildings[candidates[pick]];
    const float height = layoutRng->Float(c.towerMinHeight, c.towerMaxHeight);
    b.kind = BuildingKind::Civic;
    b.style = static_cast<int>(b.kind) * 2 + (b.style & 1);
    b.floorHeight = 3.2f;  // Matches DrawFloors' Civic storey.
    b.floorCount = std::max(2, static_cast<int>(std::lround(height / b.floorHeight)));
    // Uniform storeys (the drawn height rounds to whole floors): a remainder
    // folded into the ground floor either left a sliver too low to walk
    // under its ceiling slab, or a lobby so tall the stair flight no longer
    // fit an interior wall and the tower lost its upper floors.
    b.groundFloorHeight = b.floorHeight;
    candidates.erase(candidates.begin() + pick);
  }
  return buildings;
}

// True when two deck spans overlap in plan at matching height, i.e. a figure
// standing on either could step straight onto the other. The height check
// runs at a representative overlap point so a span crossing beneath an
// elevated one never counts as touching it.
bool SpansTouchAtSameHeight(const WalkSurface& a, const WalkSurface& b) {
  std::vector<glm::vec2> fa, fb;
  fa.reserve(a.vertices.size());
  fb.reserve(b.vertices.size());
  for (const glm::vec3& v : a.vertices) fa.emplace_back(v.x, v.z);
  for (const glm::vec3& v : b.vertices) fb.emplace_back(v.x, v.z);
  glm::vec2 probe(0.0f);
  int contained = 0;
  for (const glm::vec2& v : fa) {
    if (PointInConvexPolygon(v, fb)) {
      probe += v;
      ++contained;
    }
  }
  for (const glm::vec2& v : fb) {
    if (PointInConvexPolygon(v, fa)) {
      probe += v;
      ++contained;
    }
  }
  if (contained) {
    probe /= static_cast<float>(contained);
  } else {
    // Quads can also cross edge-through-edge with no corner contained.
    bool crosses = false;
    for (size_t i = 0; i < fa.size() && !crosses; ++i) {
      crosses = SegmentEntersConvexPolygon(fa[i], fa[(i + 1) % fa.size()], fb);
    }
    if (!crosses) return false;
    const glm::vec3 ca = SurfaceCenter(a), cb = SurfaceCenter(b);
    probe = glm::vec2((ca.x + cb.x) * 0.5f, (ca.z + cb.z) * 0.5f);
  }
  return std::fabs(SurfaceHeightAt(a, probe.x, probe.y) -
                   SurfaceHeightAt(b, probe.x, probe.y)) < 0.6f;
}

}  // namespace

// --- Ziplines (issue #166) -------------------------------------------------

// Declared in MapGenerator.h (exposed for tests).
float DistanceToPolygon(glm::vec2 p, const std::vector<glm::vec2>& poly) {
  bool allLeft = true, allRight = true;
  float best = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < poly.size(); ++i) {
    const glm::vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const glm::vec2 e = b - a, r = p - a;
    const float cross = e.x * r.y - e.y * r.x;
    allLeft &= cross >= 0.0f;
    allRight &= cross <= 0.0f;
    best = std::min(best, PointSegmentDistance(p, a, b));
  }
  return allLeft || allRight ? 0.0f : best;
}

PolygonBounds BoundsOf(const std::vector<glm::vec2>& poly) {
  PolygonBounds bounds;
  for (const glm::vec2& v : poly) {
    bounds.finite &= std::isfinite(v.x) && std::isfinite(v.y);
    bounds.lo = glm::min(bounds.lo, v);
    bounds.hi = glm::max(bounds.hi, v);
  }
  return bounds;
}

bool PolygonCertainlyFartherThan(glm::vec2 p, const std::vector<glm::vec2>& poly,
                                 const PolygonBounds& bounds, float m) {
  if (!bounds.finite) return false;
  const float pad = m + 0.01f;
  if (p.x > bounds.lo.x - pad && p.x < bounds.hi.x + pad && p.y > bounds.lo.y - pad &&
      p.y < bounds.hi.y + pad) {
    return false;
  }
  bool someNegative = false, somePositive = false;
  for (size_t i = 0; i < poly.size(); ++i) {
    const glm::vec2 a = poly[i], b = poly[(i + 1) % poly.size()];
    const glm::vec2 e = b - a, r = p - a;
    const float cross = e.x * r.y - e.y * r.x;
    someNegative |= cross < 0.0f;  // DistanceToPolygon's allLeft is then false.
    somePositive |= cross > 0.0f;  // ... and its allRight.
    if (someNegative && somePositive) return true;
  }
  return false;
}

namespace {

// Closest approach of two XZ segments (0 if they cross).
float SegmentSegmentDistance(glm::vec2 a0, glm::vec2 a1, glm::vec2 b0, glm::vec2 b1) {
  auto side = [](glm::vec2 p, glm::vec2 q, glm::vec2 r) {
    return (q.x - p.x) * (r.y - p.y) - (q.y - p.y) * (r.x - p.x);
  };
  if (side(a0, a1, b0) * side(a0, a1, b1) < 0.0f && side(b0, b1, a0) * side(b0, b1, a1) < 0.0f) {
    return 0.0f;
  }
  return std::min({PointSegmentDistance(a0, b0, b1), PointSegmentDistance(a1, b0, b1),
                   PointSegmentDistance(b0, a0, a1), PointSegmentDistance(b1, a0, a1)});
}

// Distance from `p` to the nearest edge of a polygon (any winding).
float DistanceToPolygonEdges(glm::vec2 p, const std::vector<glm::vec2>& poly) {
  float best = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < poly.size(); ++i) {
    best = std::min(best, PointSegmentDistance(p, poly[i], poly[(i + 1) % poly.size()]));
  }
  return best;
}

// Draws each block's ziplines: a short post on the street and a post on the
// roof of one of the block's buildings, so the line is how a figure gets up
// onto (and back down from) that roof. The roof gets a flat walkable slab
// (a WalkSurface joined to nothing, so the line is its only access). The
// street end must be ordinary walkable ground, and the cable (post top to
// post top) must clear every obstacle, other ziplines, and the spawn points.
// Uses its own RNG stream (seed-derived), so adding or removing ziplines
// never changes the rest of a seed's map (apart from the roof slabs).
void PlaceZiplines(Scene* scene, const std::vector<UrbanBlock>& blocks, uint32_t seed,
                   const MapGeneratorConfig& c, size_t roofCount = std::numeric_limits<size_t>::max()) {
  if (c.maxZiplinesPerBlock <= 0) return;
  Rng rng(seed ^ 0x21b1e5a7u);
  constexpr float kClearance = 0.7f;     // Street anchor stays this far from any obstacle.
  constexpr float kCableClearance = 0.5f;  // Cable passes this far (XZ) / above (Y) obstacles.
  constexpr float kRoofAnchorInset = 0.3f;  // Roof anchor's distance in from the footprint edge.
  // The street anchor stands on the sidewalk strip: mid-strip, never nearer
  // the block edge (the road) than kSidewalkMin nor farther than kSidewalkMax.
  constexpr float kSidewalkMid = 0.75f;
  constexpr float kSidewalkMin = 0.3f;
  constexpr float kSidewalkMax = 1.2f;
  constexpr float kMinRoofHeight = 2.5f;
  constexpr float kLineSpacing = 2.5f;  // Min gap between two ziplines (and from a spawn).
  constexpr int kAttempts = 60;

  std::vector<std::vector<glm::vec2>> footprints;
  std::vector<glm::vec4> footprintBounds;  // minX, minZ, maxX, maxZ.
  for (const Obstacle& o : scene->obstacles) {
    footprints.push_back(ObstacleFootprint(o));
    footprintBounds.emplace_back(o.bounds.min.x, o.bounds.min.z, o.bounds.max.x, o.bounds.max.z);
  }
  // The street anchor must be ordinary walkable ground in the real (padded) navmesh.
  NavMesh nav;
  nav.Build(scene->obstacles, scene->mapHalfExtent, constants::kAgentRadius);
  const float post = constants::kZiplinePostHeight;
  // Existing decks and ramps (the roof slabs added below come after): the
  // cable and street anchor must stay clear of them.
  const size_t deckCount = scene->walkSurfaces.size();
  // Their XZ outlines, built once: every candidate line tests every deck.
  std::vector<std::vector<glm::vec2>> deckOutlines(deckCount);
  std::vector<PolygonBounds> deckBounds(deckCount);
  for (size_t i = 0; i < deckCount; ++i) {
    for (const glm::vec3& v : scene->walkSurfaces[i].vertices) deckOutlines[i].emplace_back(v.x, v.z);
    deckBounds[i] = BoundsOf(deckOutlines[i]);
  }

  // The street anchor keeps clear of every obstacle; the cable (post tops)
  // stays out of every obstacle's footprint+margin unless it is above it.
  auto clear = [&](glm::vec3 roof, glm::vec3 ground, size_t owner) {
    if (!nav.IsWalkable(ground.x, ground.z)) return false;
    const glm::vec2 g(ground.x, ground.z);
    for (size_t i = 0; i < deckCount; ++i) {
      const WalkSurface& deck = scene->walkSurfaces[i];
      const std::vector<glm::vec2>& deckXZ = deckOutlines[i];
      // Most decks are far away: the certain-distance test settles them
      // without the full distance (same answers, see PolygonCertainlyFartherThan).
      if (!PolygonCertainlyFartherThan(g, deckXZ, deckBounds[i], kClearance) &&
          DistanceToPolygon(g, deckXZ) < kClearance) {
        return false;
      }
      const glm::vec3 t0 = roof + glm::vec3(0.0f, post, 0.0f);
      const glm::vec3 t1 = ground + glm::vec3(0.0f, post, 0.0f);
      for (int s = 0; s <= 40; ++s) {
        const glm::vec3 p = glm::mix(t0, t1, static_cast<float>(s) / 40.0f);
        const glm::vec2 pxz(p.x, p.z);
        if (PolygonCertainlyFartherThan(pxz, deckXZ, deckBounds[i], kCableClearance) ||
            DistanceToPolygon(pxz, deckXZ) >= kCableClearance) {
          continue;
        }
        const float deckY = SurfaceHeightAt(deck, p.x, p.z);
        // Fine only if it passes beneath the slab's underside.
        if (p.y > deckY - c.highwayThickness - 0.2f) return false;
      }
    }
    for (size_t i = 0; i < footprints.size(); ++i) {
      const glm::vec4& bb = footprintBounds[i];
      if (g.x < bb.x - kClearance || g.x > bb.z + kClearance || g.y < bb.y - kClearance ||
          g.y > bb.w + kClearance) {
        continue;
      }
      if (DistanceToPolygon(g, footprints[i]) < kClearance) return false;
    }
    const glm::vec3 top0 = roof + glm::vec3(0.0f, post, 0.0f);
    const glm::vec3 top1 = ground + glm::vec3(0.0f, post, 0.0f);
    const int steps = std::max(2, static_cast<int>(glm::distance(top0, top1) / 0.25f));
    if (!scene->ground.Empty()) {
      for (int s = 0; s <= steps; ++s) {
        const glm::vec3 p = glm::mix(top0, top1, static_cast<float>(s) / steps);
        if (p.y < scene->ground.MeshHeightAt(p.x, p.z) + kCableClearance) return false;
      }
    }
    for (size_t i = 0; i < footprints.size(); ++i) {
      const glm::vec4& bb = footprintBounds[i];
      const float roofTop = scene->obstacles[i].bounds.max.y;
      // The cable leaves its own building at the roof edge, so it only has
      // to clear the roof itself; every other obstacle also gets a margin.
      const float margin = i == owner ? 0.0f : kCableClearance;
      for (int s = 0; s <= steps; ++s) {
        const glm::vec3 p = glm::mix(top0, top1, static_cast<float>(s) / steps);
        if (p.x < bb.x - margin || p.x > bb.z + margin || p.z < bb.y - margin ||
            p.z > bb.w + margin) {
          continue;
        }
        if (DistanceToPolygon(glm::vec2(p.x, p.z), footprints[i]) <= margin &&
            p.y < roofTop + 0.3f) {
          return false;
        }
      }
    }
    return true;
  };

  std::vector<char> hasLine(scene->obstacles.size(), 0);
  for (const UrbanBlock& block : blocks) {
    std::vector<glm::vec2> poly = block.vertices;
    if (poly.empty()) {
      poly = {{block.x0, block.z0}, {block.x1, block.z0}, {block.x1, block.z1}, {block.x0, block.z1}};
    }
    if (poly.size() < 3) continue;
    // The block's roofs: tall enough obstacles whose footprint centre is in the block.
    std::vector<size_t> roofs;
    for (size_t i = 0; i < std::min(roofCount, footprints.size()); ++i) {
      glm::vec2 centre(0.0f);
      for (const glm::vec2& v : footprints[i]) centre += v;
      centre /= static_cast<float>(footprints[i].size());
      // A no-detail building past the playable circle (issue #398) never
      // grows a zipline; nor does a roof-access building (issue #160), which
      // is reached up its own stair: its split slab, bulkhead walls and cap
      // all stay line-free.
      const int building = scene->obstacles[i].building;
      const bool covered = building >= 0 && (!scene->buildings[building].roofSurfaces.empty() ||
                                             scene->buildings[building].simplified);
      if (!covered && scene->obstacles[i].bounds.max.y >= kMinRoofHeight &&
          PointInConvexPolygon(centre, poly)) {
        roofs.push_back(i);
      }
    }
    if (roofs.empty()) continue;

    const int want = rng.Int(0, c.maxZiplinesPerBlock);
    int placed = 0;
    for (int attempt = 0; attempt < kAttempts * want && placed < want; ++attempt) {
      const size_t building = roofs[static_cast<size_t>(rng.Int(0, static_cast<int>(roofs.size()) - 1))];
      const float edgePick = rng.Unit01();
      const float bearing = rng.Float(-1.0f, 1.0f) * 1.0472f;  // +-60 deg off the edge's outward normal.
      if (hasLine[building]) continue;

      // Roof anchor: right at a footprint edge, the cable heading out over it.
      const std::vector<glm::vec2>& fp = footprints[building];
      const size_t edge = std::min(fp.size() - 1, static_cast<size_t>(edgePick * fp.size()));
      const glm::vec2 e0 = fp[edge], e1 = fp[(edge + 1) % fp.size()];
      const float edgeLen = glm::length(e1 - e0);
      if (edgeLen < 2.0f) continue;
      const glm::vec2 dir = (e1 - e0) / edgeLen;
      glm::vec2 centre(0.0f);
      for (const glm::vec2& v : fp) centre += v;
      centre /= static_cast<float>(fp.size());
      glm::vec2 outward(dir.y, -dir.x);
      if (glm::dot(outward, e0 - centre) < 0.0f) outward = -outward;
      const float along = rng.Float(0.3f, edgeLen - 0.3f);
      const glm::vec2 anchor = e0 + dir * along - outward * kRoofAnchorInset;
      if (!PointInConvexPolygon(anchor, fp) ||
          DistanceToPolygonEdges(anchor, fp) < kRoofAnchorInset - 0.05f) {
        continue;
      }
      const float roofY = scene->obstacles[building].bounds.max.y + 0.05f;

      const float cs = std::cos(bearing), sn = std::sin(bearing);
      const glm::vec2 heading(outward.x * cs - outward.y * sn, outward.x * sn + outward.y * cs);
      // Street anchor: on the block's sidewalk strip, where the ray from the
      // roof anchor leaves the block (pulled back to mid-sidewalk).
      float exitT = std::numeric_limits<float>::infinity();
      for (size_t i = 0; i < poly.size(); ++i) {
        const glm::vec2 p0 = poly[i], p1 = poly[(i + 1) % poly.size()];
        const glm::vec2 seg = p1 - p0;
        const float denom = heading.x * seg.y - heading.y * seg.x;
        if (std::fabs(denom) < 1e-5f) continue;
        const glm::vec2 rel = p0 - anchor;
        const float t = (rel.x * seg.y - rel.y * seg.x) / denom;
        const float u = (rel.x * heading.y - rel.y * heading.x) / denom;
        if (t > 0.0f && u >= 0.0f && u <= 1.0f) exitT = std::min(exitT, t);
      }
      if (!std::isfinite(exitT)) continue;
      const glm::vec2 street2 = anchor + heading * (exitT - kSidewalkMid);
      const float edgeDist = DistanceToPolygonEdges(street2, poly);
      if (!PointInConvexPolygon(street2, poly) || edgeDist < kSidewalkMin ||
          edgeDist > kSidewalkMax) {
        continue;
      }
      if (!InsidePlayableArea(*scene, street2.x, street2.y, 1.0f)) continue;
      const glm::vec3 roofFoot(anchor.x, roofY, anchor.y);
      const glm::vec3 streetFoot(street2.x, scene->ground.HeightAt(street2.x, street2.y), street2.y);
      if (!clear(roofFoot, streetFoot, building)) continue;
      const float actual = glm::distance(roofFoot, streetFoot);
      if (actual < c.ziplineMinLength || actual > c.ziplineMaxLength) continue;

      bool ok = true;
      for (const Zipline& other : scene->ziplines) {
        ok &= SegmentSegmentDistance(anchor, street2, glm::vec2(other.a.x, other.a.z),
                                     glm::vec2(other.b.x, other.b.z)) >= kLineSpacing;
      }
      for (const Unit& unit : scene->units) {
        ok &= PointSegmentDistance(glm::vec2(unit.position.x, unit.position.z), anchor, street2) >=
              kLineSpacing;
      }
      if (!ok) continue;

      // Roof slab: the footprint, wound counter-clockwise seen from above,
      // at the anchor's height (flush with the roof top).
      WalkSurface slab;
      for (const glm::vec2& v : fp) slab.vertices.emplace_back(v.x, roofY, v.y);
      const glm::vec3 n = glm::cross(slab.vertices[1] - slab.vertices[0],
                                     slab.vertices[2] - slab.vertices[0]);
      if (n.y < 0.0f) std::reverse(slab.vertices.begin(), slab.vertices.end());
      scene->walkSurfaces.push_back(std::move(slab));
      hasLine[building] = 1;

      // The street end is `a` (a figure that walked up to the line starts there).
      scene->ziplines.push_back(Zipline{streetFoot, roofFoot});
      ++placed;
    }
  }
}

// Scene emission, one emitter per feature family. Obstacles are appended in
// emitter order (piers, then buildings), which the tower pick depends on.

glm::vec2 PolygonCenter(const std::vector<glm::vec2>& polygon) {
  glm::vec2 center(0.0f);
  for (glm::vec2 p : polygon) center += p;
  return center / static_cast<float>(polygon.size());
}

std::vector<glm::vec2> AccessFootprint(const TerrainAccess& access, float margin = 0.0f) {
  const glm::vec2 a(access.bottom.x, access.bottom.z), b(access.top.x, access.top.z);
  const glm::vec2 along = glm::normalize(b - a);
  const glm::vec2 across(-along.y, along.x);
  const glm::vec2 w = across * (access.width * 0.5f + margin);
  return {a - along * margin - w, b + along * margin - w,
          b + along * margin + w, a - along * margin + w};
}

bool PolygonsOverlap(const std::vector<glm::vec2>& a, const std::vector<glm::vec2>& b) {
  auto intersection = a;
  for (size_t i = 0; i < b.size(); ++i) {
    const glm::vec2 edge = b[(i + 1) % b.size()] - b[i];
    const glm::vec2 n(-edge.y, edge.x);
    intersection = KeepSide(intersection, n, glm::dot(n, b[i]));
  }
  return intersection.size() >= 3 && PolygonArea(intersection) > 1e-4f;
}

// Merge blocked param intervals and return the free runs of [lo, hi].
std::vector<std::pair<float, float>> FreeIntervals(float lo, float hi,
                                                   std::vector<std::pair<float, float>> blocked) {
  std::sort(blocked.begin(), blocked.end());
  std::vector<std::pair<float, float>> free;
  float cursor = lo;
  for (const auto& b : blocked) {
    if (b.second <= cursor) continue;
    if (b.first > cursor) free.emplace_back(cursor, std::min(b.first, hi));
    cursor = std::max(cursor, b.second);
    if (cursor >= hi) break;
  }
  if (cursor < hi) free.emplace_back(cursor, hi);
  return free;
}

// Fills the ground heightfield and Scene::terrainWalls, and completes the
// terrain plan in place: avenue ramp-throughs, the along-wall stair flights
// and the wall gaps they need. Levels come from the plan's map-spanning
// steps (sharp tiers, no noise); the ground under the highway corridors
// keeps the road's own grade (ramping through a wall met at grade, stepping
// sharply under a deck that flies over).
void BuildUrbanTerrain(Scene* scene, CityPlan* cityPlan, uint32_t seed,
                       const MapGeneratorConfig& c) {
  CityPlan& city = *cityPlan;
  TerrainPlan& terrain = city.terrain;
  if (!terrain.enabled) return;
  const HighwayPlan& plan = city.highway;
  const ArterySpec& artery = plan.artery;
  const float half = scene->mapHalfExtent;
  // Accesses draw from their own stream: the level steps never reshuffle.
  Rng rng(seed ^ 0x1eae1007u);
  const glm::vec2 branchN(-plan.branch.dir.y, plan.branch.dir.x);

  for (size_t wallIndex = 0; wallIndex < terrain.walls.size(); ++wallIndex) {
    TerrainWallSpec& w = terrain.walls[wallIndex];
    TerrainWall wall;
    wall.origin = w.origin;
    wall.dir = w.dir;
    wall.raisedNormal = w.raisedN;
    wall.lineOrigin = w.lineOrigin;
    wall.rise = w.rise;
    wall.points = w.pts;
    // Positions along the edge are arclength params (see TerrainWallSpec).
    const auto lineAt = [&](float t) { return w.At(t); };
    // The playable disc (Scene::mapRadius: terrain cities are arterial,
    // so round) bounds where stairs may stand.
    float tMin = 0.0f, tMax = 0.0f;
    if (w.bank || !w.ArcRangeInDisc(half, &tMin, &tMax)) {
      scene->terrainWalls.push_back(std::move(wall));
      continue;
    }
    // The one interval of `intervals` holding `t` (an inverted pair if none).
    const auto containing = [](const std::vector<std::pair<float, float>>& intervals, float t) {
      for (const auto& i : intervals) {
        if (t >= i.first - 1e-3f && t <= i.second + 1e-3f) return i;
      }
      return std::make_pair(1.0f, -1.0f);
    };
    const auto branchBands = [&](float extra) {
      std::vector<std::pair<float, float>> out;
      if (!plan.hasBranch) return out;
      for (const auto& band : w.BandIntervals(branchN, glm::dot(branchN, plan.branch.start),
                                              plan.branch.width * 0.5f +
                                                  c.localStreetWidth * 0.4f + extra)) {
        const glm::vec2 q = lineAt(0.5f * (band.first + band.second));
        const float u = glm::dot(q - plan.branch.start, plan.branch.dir);
        if (u > -8.0f && u < plan.branch.length + 8.0f) out.push_back(band);
      }
      return out;
    };
    std::vector<std::pair<float, float>> tunnelPortals;
    for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
      for (const bool first : {true, false}) {
        if ((first ? tunnel.wall0 : tunnel.wall1) != wallIndex) continue;
        const std::vector<glm::vec2> bore = tunnel.Bore(terrain.walls);
        const glm::vec2 a = first ? bore[0] : bore[1];
        const glm::vec2 b = first ? bore[3] : bore[2];
        const float ta = w.ArcOf(a), tb = w.ArcOf(b);
        tunnelPortals.emplace_back(std::min(ta, tb) - 0.6f, std::max(ta, tb) + 0.6f);
      }
    }

    // Stretches of the edge where nothing may be placed: the rim streets,
    // the highway corridors, every street crossing and the edge's corners
    // (a flight hugs one straight stretch). `hard` holds just the rim,
    // corridors and corners, for a last-resort flight across a dead-ending
    // street's mouth.
    std::vector<std::pair<float, float>> blocked, hard;
    const float rim = RimWidth(c) + 2.0f;
    hard.emplace_back(tMin - 1.0f, tMin + rim);
    hard.emplace_back(tMax - rim, tMax + 1.0f);
    const std::vector<std::pair<float, float>> arteryBands =
        w.BandIntervals(artery.normal, glm::dot(artery.normal, artery.origin),
                        c.arteryWidth * 0.5f + 6.0f);
    for (const auto& band : arteryBands) hard.push_back(band);
    for (const auto& band : branchBands(5.0f)) hard.push_back(band);
    for (const auto& portal : tunnelPortals) {
      hard.emplace_back(portal.first - 4.0f, portal.second + 4.0f);
    }
    for (size_t k = 1; k + 1 < w.pts.size(); ++k) {
      // Inside a bend of angle `inner`, a strip `reach` deep along one
      // stretch meets the other one this far from the corner.
      const float turn = std::acos(std::clamp(glm::dot(w.SegDir(k - 1), w.SegDir(k)), -1.0f, 1.0f));
      const float inner = std::max(0.2f, 3.14159265f - turn);
      const float reach = kFlightWidth + 1.5f;
      const float margin = 1.0f + reach / std::tan(inner * 0.5f);
      hard.emplace_back(w.arc[k] - margin, w.arc[k] + margin);
    }
    blocked = hard;
    for (const StreetCut& cut : city.streets.cuts) {
      const glm::vec2 n(-cut.dir.y, cut.dir.x);
      for (const auto& band : w.BandIntervals(n, glm::dot(n, cut.origin), cut.width * 0.5f + 3.0f)) {
        // A street cut short before this crossing leaves its stretch free.
        const float t = glm::dot(lineAt(0.5f * (band.first + band.second)) - cut.origin, cut.dir);
        if (!cut.gaps.empty() && cut.InGap(t)) continue;
        blocked.push_back(band);
      }
    }

    // Wall gaps where a road ramps through at grade.
    if (w.arteryRamp) {
      const glm::vec2 q = artery.origin + artery.dir * w.CrossingParam(artery.origin, artery.dir, w.arteryS);
      const auto gap = containing(w.BandIntervals(artery.normal, glm::dot(artery.normal, artery.origin),
                                                  c.arteryWidth * 0.5f + 0.6f),
                                  w.ArcOf(q));
      if (gap.first < gap.second) w.gaps.push_back(gap);
    }
    if (plan.hasBranch && w.branchRamp) {
      const glm::vec2 q = plan.branch.start + plan.branch.dir * w.CrossingParam(plan.branch.start, plan.branch.dir, w.branchU);
      const auto gap = containing(
          w.BandIntervals(branchN, glm::dot(branchN, plan.branch.start),
                          plan.branch.width * 0.5f + c.localStreetWidth * 0.4f + 0.6f),
          w.ArcOf(q));
      if (gap.first < gap.second) w.gaps.push_back(gap);
    }
    for (const auto& portal : tunnelPortals) w.gaps.push_back(portal);

    // Avenue ramp-throughs were chosen with the street graph: their gaps.
    for (const TerrainChannel& channel : w.channels) {
      const glm::vec2 n(-channel.along.y, channel.along.x);
      const auto gap = containing(
          w.BandIntervals(n, glm::dot(n, channel.foot), channel.width * 0.5f + 0.6f),
          w.ArcOf(channel.foot));
      if (!(gap.first < gap.second)) continue;
      w.gaps.push_back(gap);
      blocked.emplace_back(gap.first - 4.0f, gap.second + 4.0f);
      hard.emplace_back(gap.first - 4.0f, gap.second + 4.0f);
    }

    // Sections of the edge between the splitters that fragment the raised
    // level: the highway corridors and ramped avenues (their flank walls
    // seal the climb's sides). Each gets its own flight, so no fragment
    // strands. (Other edges keep kMinEdgeGap away, so their bands never
    // reach this one.)
    std::vector<std::pair<float, float>> splitters;
    splitters.emplace_back(tMin - 1.0f, tMin + rim);
    splitters.emplace_back(tMax - rim, tMax + 1.0f);
    for (const auto& band : arteryBands) splitters.emplace_back(band.first - 2.0f, band.second + 2.0f);
    for (const auto& band : branchBands(6.0f)) splitters.push_back(band);
    for (const auto& gap : w.gaps) splitters.emplace_back(gap.first - 2.0f, gap.second + 2.0f);
    const auto sections = FreeIntervals(tMin, tMax, splitters);

    // Stairs along the cliff face: a straight flight on the low side climbs
    // parallel to the cliff, then a flat landing at the level's height. A
    // stair needs its whole stretch of the edge free and straight, with its
    // foot and head on usable ground: on the map, outside the highway
    // corridors and clear of every other wall's step.
    const float run = w.rise / kStairGrade;
    const float need = run + kLanding + 2.0f * kFlightMargin;
    const auto usableSpot = [&](glm::vec2 e) {
      if (glm::length(e) > half - RimWidth(c) - 1.5f) return false;
      if (std::fabs(glm::dot(e - artery.origin, artery.normal)) < c.arteryWidth * 0.5f + 3.0f) {
        return false;
      }
      if (plan.hasBranch) {
        const float u = glm::dot(e - plan.branch.start, plan.branch.dir);
        if (u > -4.0f && u < plan.branch.length + 4.0f &&
            std::fabs(glm::dot(e - plan.branch.start, branchN)) <
                plan.branch.width * 0.5f + c.localStreetWidth * 0.4f + 2.0f) {
          return false;
        }
      }
      for (const TerrainWallSpec& other : terrain.walls) {
        if (&other != &w && std::fabs(other.Dist(e)) < 3.5f) return false;
      }
      return true;
    };
    // Stretches of the edge already taken by a flight, so two never collide.
    std::vector<std::pair<float, float>> used;
    const auto clear = [&](float lo, float hi, const std::vector<std::pair<float, float>>& taken) {
      for (const auto& u : taken) {
        if (lo < u.second && hi > u.first) return false;
      }
      return true;
    };
    // A flight occupying [t0, t0 + need] of the edge, climbing in `dir`.
    const auto placeFlight = [&](float t0, float dir, bool lenient) {
      if (!clear(t0, t0 + need, used) || !clear(t0, t0 + need, lenient ? hard : blocked)) {
        return false;
      }
      const size_t k = w.SegmentAtArc(t0);
      if (w.SegmentAtArc(t0 + need) != k) return false;  // One straight stretch.
      const glm::vec2 n = w.SegN(k), e = w.SegDir(k);
      const float tFoot = dir > 0.0f ? t0 + kFlightMargin : t0 + need - kFlightMargin;
      const float tHead = tFoot + dir * (run + kLanding * 0.5f);  // Landing center.
      const glm::vec2 foot = lineAt(tFoot) - n * (kFlightWidth * 0.5f);
      const glm::vec2 top = lineAt(tHead) + n * 1.2f;
      if (!usableSpot(foot) || !usableSpot(top)) return false;
      // Nothing else of this edge comes near the stair (a bend's far stretch).
      if (std::fabs(w.Dist(foot) + kFlightWidth * 0.5f) > 0.02f ||
          std::fabs(w.Dist(top) - 1.2f) > 0.02f) {
        return false;
      }
      used.emplace_back(t0, t0 + need);
      w.flights.push_back(TerrainFlight{tFoot, dir, run, lineAt(tFoot), e * dir, n});
      // The cliff opens over the landing so the stair lets onto the level.
      const float tLand0 = tFoot + dir * run, tLand1 = tFoot + dir * (run + kLanding);
      w.gaps.emplace_back(std::min(tLand0, tLand1) - 0.3f, std::max(tLand0, tLand1) + 0.3f);
      TerrainAccess access;
      access.width = kFlightWidth;
      access.bottom = glm::vec3(foot.x, 0.0f, foot.y);
      access.top = glm::vec3(top.x, 0.0f, top.y);
      wall.accesses.push_back(access);
      return true;
    };
    // Fragment guarantee first: every section long enough gets a flight,
    // climbing either way; a section with no clear stretch may still take
    // one across a dead-ending street's mouth (never a corridor).
    for (const auto& section : sections) {
      if (section.second - section.first < need + 1.0f) continue;
      const float firstDir = rng.Chance(0.5f) ? 1.0f : -1.0f;
      bool has = false;
      for (const bool lenient : {false, true}) {
        for (const float at : {0.5f, 0.3f, 0.7f, 0.15f, 0.85f, 0.0f, 1.0f}) {
          for (const float dir : {firstDir, -firstDir}) {
            if (has) break;
            has = placeFlight(glm::mix(section.first + 0.5f, section.second - need - 0.5f, at), dir,
                              lenient);
          }
        }
        // A bent edge's stretches are shorter: try every free run of the
        // section before giving up on it.
        if (!has) {
          for (const auto& free : FreeIntervals(section.first, section.second, lenient ? hard : blocked)) {
            if (free.second - free.first < need + 1.0f) continue;
            for (const float dir : {firstDir, -firstDir}) {
              if (!has) has = placeFlight(0.5f * (free.first + free.second - need), dir, lenient);
            }
          }
        }
      }
    }
    // Flavor flights on the free stretches between streets, up to two per
    // artery side.
    const float tArtery = arteryBands.empty()
                              ? w.ArcOf(w.origin)
                              : 0.5f * (arteryBands.front().first + arteryBands.back().second);
    int placedCount[2] = {0, 0};
    for (const auto& freeRun : FreeIntervals(tMin, tMax, blocked)) {
      const float length = freeRun.second - freeRun.first;
      const int sideIndex = 0.5f * (freeRun.first + freeRun.second) < tArtery ? 0 : 1;
      const bool wanted = rng.Chance(placedCount[sideIndex] ? 0.5f : 0.8f);
      const float dir = rng.Chance(0.5f) ? 1.0f : -1.0f;
      if (!wanted || placedCount[sideIndex] >= 2 || length < need + 1.0f) continue;
      const float t0 = freeRun.first + rng.Float(0.5f, length - need - 0.5f);
      if (placeFlight(t0, dir, false)) ++placedCount[sideIndex];
    }
    scene->terrainWalls.push_back(std::move(wall));
  }

  // The assembled ground: the level steps with their channels' and
  // flights' climbs, and the highway corridors' exact road grade.
  HeightField& ground = scene->ground;
  ground.minX = ground.minZ = -half;
  ground.nx = ground.nz = static_cast<int>(std::ceil(2.0f * half / kGroundStep)) + 1;
  ground.step = 2.0f * half / (ground.nx - 1);
  ground.heights.resize(static_cast<size_t>(ground.nx) * ground.nz);
  for (int iz = 0; iz < ground.nz; ++iz) {
    for (int ix = 0; ix < ground.nx; ++ix) {
      ground.heights[static_cast<size_t>(iz) * ground.nx + ix] =
          UrbanGroundAt(city, c,
                        {ground.minX + ix * ground.step, ground.minZ + iz * ground.step});
    }
  }
  if (terrain.HasWater()) {
    // Fill the actual columns to a nominal freeboard of 30 cm.
    double volume = 0;
    for (float h : ground.heights) volume += std::max(0.0f, -0.3f - h);
    ground.waterLevel = SettleWater(ground, volume * ground.step * ground.step);
  }
  for (TerrainWall& wall : scene->terrainWalls) {
    for (TerrainAccess& access : wall.accesses) {
      access.bottom.y = ground.HeightAt(access.bottom.x, access.bottom.z);
      access.top.y = ground.HeightAt(access.top.x, access.top.z);
    }
  }
  // One stair per flight: the sloped flight quad and the flat landing quad
  // at the level's height, hugging the cliff a hair off its face. The
  // renderer extrudes both down to the low ground as one wedge; movement
  // follows the same grades in the heightfield.
  for (const TerrainWallSpec& w : terrain.walls) {
    const auto lineAt = [&](float t) { return w.At(t); };
    for (const TerrainFlight& flight : w.flights) {
      const glm::vec2 inner = -flight.n * 0.02f, outer = -flight.n * kFlightWidth;
      const float tHead = flight.tFoot + flight.dir * flight.run;
      const float tEnd = tHead + flight.dir * kLanding;
      const float lowY = UrbanGroundAt(city, c, lineAt(flight.tFoot) + outer * 0.5f);
      const float highY = UrbanGroundAt(city, c, lineAt(0.5f * (tHead + tEnd)) + outer * 0.5f);
      const auto at = [&](float t, glm::vec2 off, float y) {
        const glm::vec2 q = lineAt(t) + off;
        return glm::vec3(q.x, y, q.y);
      };
      TerrainStair stair;
      stair.flight = {at(flight.tFoot, inner, lowY), at(flight.tFoot, outer, lowY),
                      at(tHead, outer, highY), at(tHead, inner, highY)};
      stair.landing = {at(tHead, inner, highY), at(tHead, outer, highY),
                       at(tEnd, outer, highY), at(tEnd, inner, highY)};
      stair.base = lowY;
      scene->terrainStairs.push_back(std::move(stair));
    }
  }
}

// Level edges for movement and LOS, and the openings the roads need in the
// tier tops. Every cliff line (the step lines, gapped where roads ramp
// through and at the stair landings; the sides of the ramp corridors; a
// stair's outer edge and landing end) gets an unseen nav-only wall so
// nothing walks off the edge and the cliff blocks LOS like the terrain
// does. Each ramp corridor is cut out of the tier tops, exactly the width
// of its pavement, so a level never covers a road as it climbs. The visible
// cliff faces are the sides of the tier prisms the renderer extrudes.
void EmitTerrainCliffs(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c) {
  const TerrainPlan& terrain = city.terrain;
  if (!terrain.enabled) return;
  const HighwayPlan& plan = city.highway;
  const ArterySpec& artery = plan.artery;
  const float half = scene->mapHalfExtent;
  const auto groundY = [&](glm::vec2 p) { return UrbanGroundAt(city, c, p); };

  // An unseen wall from a to b: `lowOff` points to the lower side, `highOff`
  // to the upper one (both clear of the heightfield's one-cell smear). Short
  // pieces follow the ground on each side; a stretch with no drop (a ramp or
  // landing meeting the level) gets none.
  const auto navWall = [&](glm::vec2 a, glm::vec2 b, glm::vec2 lowOff, glm::vec2 highOff) {
    if (glm::distance(a, b) < 0.3f) return;
    constexpr float kNavHalfWidth = 0.15f;
    // Walls meet at corners (main line to a ramp corridor's or stair's side
    // piece); grown by their half-width they overlap there instead of
    // leaving a pinhole a ray or a figure slips through.
    const glm::vec2 grow = glm::normalize(b - a) * kNavHalfWidth;
    a -= grow;
    b += grow;
    const float length = glm::distance(a, b);
    const glm::vec2 dir = (b - a) / length;
    const glm::vec2 n(-dir.y, dir.x);
    const int pieces = std::max(1, static_cast<int>(std::ceil(length / 4.0f)));
    for (int i = 0; i < pieces; ++i) {
      const glm::vec2 p0 = a + dir * (length * i / pieces);
      const glm::vec2 p1 = a + dir * (length * (i + 1) / pieces);
      const glm::vec2 mid = 0.5f * (p0 + p1);
      const float base =
          std::min({groundY(p0 + lowOff), groundY(mid + lowOff), groundY(p1 + lowOff)}) - 0.15f;
      const float top = std::max({groundY(p0 + highOff), groundY(mid + highOff), groundY(p1 + highOff)});
      if (top - base < 0.45f) continue;
      std::vector<glm::vec2> footprint = {p0 - n * kNavHalfWidth, p1 - n * kNavHalfWidth,
                                          p1 + n * kNavHalfWidth, p0 + n * kNavHalfWidth};
      // Thin by design: no minimum area, or short pieces vanish and leave
      // holes in the cliff line (and the flag lands on the wrong obstacle).
      const int wall = AddPolygonBuilding(scene, footprint, 0.0f, top - base, -1,
                                          [base](float, float) { return base; }, 1e-4f);
      if (wall >= 0) scene->obstacles[wall].navOnly = true;
    }
  };

  for (size_t wallIndex = 0; wallIndex < terrain.walls.size(); ++wallIndex) {
    const TerrainWallSpec& w = terrain.walls[wallIndex];
    const auto lineAt = [&](float t) { return w.At(t); };
    float tMin = 0.0f, tMax = 0.0f;
    if (!w.ArcRangeInSquare(half - 0.25f, &tMin, &tMax)) continue;
    // The edge is open only where a ramp zone or a stair landing lets onto
    // the level. `w.gaps` also holds the margins that keep other things
    // clear of a ramp; those stretches are still cliffs, so they get a wall.
    std::vector<std::pair<float, float>> open;
    if (w.bank && terrain.HasBridge()) {
      // The flat deck is the walkable ground between its abutments.
      open = w.BandIntervals(artery.normal, glm::dot(artery.normal, artery.origin),
                             c.arteryWidth * 0.5f);
    }
    // The cliff over [t0, t1] of the edge: one wall per straight stretch
    // (they overlap at the corners), clipped to the map.
    const auto emit = [&](float t0, float t1) {
      if (t1 - t0 < 0.1f) return;
      for (size_t k = 0; k < w.Segments(); ++k) {
        float a = k == 0 ? t0 : std::max(t0, w.arc[k]);
        float b = k + 1 == w.Segments() ? t1 : std::min(t1, w.arc[k + 1]);
        if (b - a < 0.1f) continue;
        const glm::vec2 e = w.SegDir(k), n = w.SegN(k);
        float c0 = a - w.arc[k], c1 = b - w.arc[k];
        if (!ClipParamToSquare(w.pts[k], e, half - 0.25f, &c0, &c1)) continue;
        const glm::vec2 high = n * (w.rise < 0 ? -0.6f : 0.6f);
        navWall(w.pts[k] + e * c0, w.pts[k] + e * c1, -high, high);
      }
    };

    // A ramp corridor through this wall (an avenue's or a highway's): the
    // zone is cut out of the tier, and its two long sides are cliffs
    // between the ramp and the level beside it.
    const auto rampCut = [&](const std::vector<glm::vec2>& zone) {
      scene->terrainCutouts.push_back(zone);
      const float t0 = w.ArcOf(zone[0]);
      const float t1 = w.ArcOf(zone[1]);
      open.emplace_back(std::min(t0, t1), std::max(t0, t1));
      const glm::vec2 along = glm::normalize(zone[3] - zone[0]);
      const glm::vec2 across(-along.y, along.x);
      navWall(zone[0], zone[3], across * 0.6f, -across * 0.6f);
      navWall(zone[1], zone[2], -across * 0.6f, across * 0.6f);
    };
    for (const TerrainChannel& channel : w.channels) {
      rampCut(w.RampZone(channel.foot, channel.along, channel.width * 0.5f, channel.seg));
    }
    if (w.arteryRamp) {
      rampCut(w.RoadRampZone(artery.origin, artery.dir, w.arteryS, c.arteryWidth * 0.5f));
    }
    if (plan.hasBranch && w.branchRamp) {
      rampCut(w.RoadRampZone(plan.branch.start, plan.branch.dir, w.branchU,
                             plan.branch.width * 0.5f));
    }
    // A tunnel opens the cliff at each portal but, unlike a ramp, does not
    // cut away the raised band beyond that face.
    for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
      for (const bool first : {true, false}) {
        if ((first ? tunnel.wall0 : tunnel.wall1) != wallIndex) continue;
        const std::vector<glm::vec2> bore = tunnel.Bore(terrain.walls);
        const glm::vec2 a = first ? bore[0] : bore[1];
        const glm::vec2 b = first ? bore[3] : bore[2];
        const float ta = w.ArcOf(a), tb = w.ArcOf(b);
        open.emplace_back(std::min(ta, tb) - 0.15f, std::max(ta, tb) + 0.15f);
      }
    }
    for (const TerrainFlight& flight : w.flights) {
      const float tLand0 = flight.tFoot + flight.dir * flight.run;
      const float tLand1 = flight.tFoot + flight.dir * (flight.run + kLanding);
      open.emplace_back(std::min(tLand0, tLand1) - 0.3f, std::max(tLand0, tLand1) + 0.3f);
    }
    std::sort(open.begin(), open.end());
    float from = tMin;
    for (const auto& span : open) {
      emit(from, std::min(span.first, tMax));
      from = std::max(from, span.second);
    }
    emit(from, tMax);

    // Stairs: the flight's outer edge over its climb and landing, and the
    // landing's far end, so the stair only lets off onto the level.
    for (const TerrainFlight& flight : w.flights) {
      const float tEnd = flight.tFoot + flight.dir * (flight.run + kLanding);
      const glm::vec2 n = flight.n;
      navWall(lineAt(flight.tFoot) - n * kFlightWidth, lineAt(tEnd) - n * kFlightWidth,
              -n * 0.6f, n * 0.6f);
      navWall(lineAt(tEnd) - n * kFlightWidth, lineAt(tEnd), flight.along * 0.6f,
              -flight.along * 0.6f);
    }
  }

  // Bores are visual holes in the tier prisms. Their long tier faces become
  // the tunnel walls; a terrain-coloured slab restores the walkable roof.
  // Thin unseen walls along both sides give collision/LOS the same shell.
  for (const TerrainTunnelSpec& tunnel : terrain.tunnels) {
    const std::vector<glm::vec2> bore = tunnel.Bore(terrain.walls);
    const std::vector<glm::vec2> floorZone = tunnel.FloorZone(terrain.walls);
    if (bore.size() != 4) continue;
    scene->terrainCutouts.push_back(bore);
    const glm::vec2 across(-tunnel.dir.y, tunnel.dir.x);
    navWall(floorZone[0], floorZone[1], across * 0.6f, -across * 0.6f);
    navWall(floorZone[3], floorZone[2], -across * 0.6f, across * 0.6f);

    TerrainTunnel out;
    out.bore = bore;
    out.width = tunnel.width;
    out.highway = tunnel.road != TunnelRoad::Local;
    for (const glm::vec2& p : bore) out.roof.emplace_back(p.x, tunnel.ceiling, p.y);
    const glm::vec2 entrance = tunnel.origin + tunnel.dir * tunnel.t0;
    const glm::vec2 exit = tunnel.origin + tunnel.dir * tunnel.t1;
    out.entrance = {entrance.x, tunnel.floor0 + kGradeY, entrance.y};
    out.exit = {exit.x, tunnel.floor1 + kGradeY, exit.y};

    // The gameplay roof overhangs the intact tier on both sides, past the
    // unseen cliff wall above (0.15 half-width) grown by the agent radius,
    // so a figure on the tier can reach its edge. Those two outer edges are
    // explicit ground transitions; using the roof centre would incorrectly
    // connect it to the road below.
    TerrainTunnelSpec walkRoof = tunnel;
    walkRoof.width += 2.0f * (0.15f + constants::kAgentRadius + 0.35f);
    const std::vector<glm::vec2> footprint = walkRoof.ComputeBore(terrain.walls);
    WalkSurface roof;
    for (const glm::vec2& p : footprint) roof.vertices.emplace_back(p.x, tunnel.ceiling, p.y);
    roof.terrain = true;
    roof.groundConnections = {
        glm::vec3(0.5f * (footprint[0].x + footprint[1].x), tunnel.ceiling,
                  0.5f * (footprint[0].y + footprint[1].y)),
        glm::vec3(0.5f * (footprint[2].x + footprint[3].x), tunnel.ceiling,
                  0.5f * (footprint[2].y + footprint[3].y))};
    // A street crossing the roof above enters it where its centerline meets
    // each long edge, so a figure following that street steps on and off
    // the roof in line instead of detouring to the edge midpoints.
    for (size_t cutIndex = 0; cutIndex < city.streets.cuts.size(); ++cutIndex) {
      const StreetCut& cut = city.streets.cuts[cutIndex];
      if (cut.cls == UrbanStreetClass::Highway || cut.terrainBoundary) continue;
      if (tunnel.road == TunnelRoad::Local && tunnel.streetCut == static_cast<int>(cutIndex)) {
        continue;
      }
      if (std::fabs(glm::dot(cut.dir, tunnel.dir)) > 0.9f) continue;  // Runs along the bore.
      float paved0 = 0.0f, paved1 = 0.0f;
      if (!CutPavedExtent(cut, plan, c, &paved0, &paved1)) continue;
      // A street ending on the tunnelled road (a T onto the artery) stops
      // just inside its pavement; the roof edge lies the overhang beyond.
      const float overhang = 0.5f * (walkRoof.width - tunnel.width) + 0.25f;
      for (const auto& edge : {std::pair<size_t, size_t>{0, 1}, std::pair<size_t, size_t>{2, 3}}) {
        const glm::vec2 p = footprint[edge.first], q = footprint[edge.second];
        const glm::vec2 e = q - p;
        const float denom = e.x * cut.dir.y - e.y * cut.dir.x;
        if (std::fabs(denom) < 1e-5f) continue;
        const glm::vec2 rel = cut.origin - p;
        const float s = (rel.x * cut.dir.y - rel.y * cut.dir.x) / denom;
        const float u = (rel.x * e.y - rel.y * e.x) / denom;
        if (s <= 0.02f || s >= 0.98f) continue;
        if (u < paved0 - overhang || u > paved1 + overhang) continue;
        if (cut.InGap(std::clamp(u, paved0, paved1))) continue;
        const glm::vec2 hit = p + e * s;
        roof.groundConnections.emplace_back(hit.x, tunnel.ceiling, hit.y);
      }
    }
    out.roofSurface = static_cast<int>(scene->walkSurfaces.size());
    scene->walkSurfaces.push_back(std::move(roof));
    scene->terrainTunnels.push_back(std::move(out));
  }
}

// Pavement for a convex piece lying on one planar stretch of the ground:
// the ground at the piece's centroid and its gradient there, extrapolated
// to each vertex. A vertex on a step or ramp edge then takes this piece's
// plane rather than the neighbour's, and the patch sits exactly on the
// tier or ramp beneath it. Slivers too thin to probe inside are dropped.
template <typename Ground>
bool PlanarPatch(const std::vector<glm::vec2>& piece, const Ground& ground, RoadSurface* out) {
  if (piece.size() < 3 || PolygonArea(piece) < 1e-3f) return false;
  float width = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < piece.size(); ++i) {
    const glm::vec2 a = piece[i], e = piece[(i + 1) % piece.size()] - a;
    const float length = glm::length(e);
    if (length < 1e-5f) continue;
    float farthest = 0.0f;
    for (const glm::vec2& p : piece) {
      farthest = std::max(farthest, std::fabs(e.x * (p.y - a.y) - e.y * (p.x - a.x)) / length);
    }
    width = std::min(width, farthest);
  }
  if (width < 0.1f) return false;
  glm::vec2 center(0.0f);
  for (const glm::vec2& p : piece) center += p;
  center /= static_cast<float>(piece.size());
  constexpr float h = 0.02f;
  const float y0 = ground(center);
  const float gx = (ground(center + glm::vec2(h, 0.0f)) - ground(center - glm::vec2(h, 0.0f))) / (2.0f * h);
  const float gz = (ground(center + glm::vec2(0.0f, h)) - ground(center - glm::vec2(0.0f, h))) / (2.0f * h);
  out->vertices.clear();
  for (const glm::vec2& p : piece) {
    out->vertices.emplace_back(p.x, y0 + gx * (p.x - center.x) + gz * (p.y - center.y), p.y);
  }
  return true;
}

constexpr float kDeckRailThickness = 0.3f;

struct HighwayRibbon {
  std::vector<glm::vec3> left, right;
};

struct DeckRailJoin {
  glm::vec2 outer{0.0f};
  glm::vec2 inner{0.0f};
};

struct DeckRailJunction {
  bool valid = false;
  int arterySide = 0;
  std::array<DeckRailJoin, 2> branch;  // Left/right branch edges.
};

float Cross2(glm::vec2 a, glm::vec2 b) { return a.x * b.y - a.y * b.x; }

// Intersect the actual ribbon edges, including their height-dependent
// widening. Nominal road widths put the join off the deck over terrain.
// Offsetting both polylines also finds where the inner rail faces meet.
bool IntersectRibbonEdges(const std::vector<glm::vec3>& a, glm::vec2 aOffset,
                          const std::vector<glm::vec3>& b, glm::vec2 bOffset,
                          glm::vec2* intersection) {
  for (size_t i = 0; i + 1 < a.size(); ++i) {
    const glm::vec2 p = glm::vec2(a[i].x, a[i].z) + aOffset;
    const glm::vec2 r(a[i + 1].x - a[i].x, a[i + 1].z - a[i].z);
    for (size_t j = 0; j + 1 < b.size(); ++j) {
      const glm::vec2 q = glm::vec2(b[j].x, b[j].z) + bOffset;
      const glm::vec2 t(b[j + 1].x - b[j].x, b[j + 1].z - b[j].z);
      const float denominator = Cross2(r, t);
      if (std::fabs(denominator) < 1e-5f) continue;
      const float u = Cross2(q - p, t) / denominator;
      const float v = Cross2(q - p, r) / denominator;
      if (u < -1e-5f || u > 1.0f + 1e-5f || v < -1e-5f || v > 1.0f + 1e-5f) continue;
      *intersection = p + r * u;
      return true;
    }
  }
  return false;
}

DeckRailJunction BuildDeckRailJunction(const HighwayPlan& plan,
                                       const std::vector<HighwayRibbon>& ribbons) {
  DeckRailJunction junction;
  if (!plan.hasBranch) return junction;
  junction.arterySide = plan.branch.side;
  const auto& artery = junction.arterySide > 0 ? ribbons[0].left : ribbons[0].right;
  const glm::vec2 arteryInward = -static_cast<float>(junction.arterySide) * plan.artery.normal;
  const glm::vec2 branchNormal(-plan.branch.dir.y, plan.branch.dir.x);
  for (size_t i = 0; i < junction.branch.size(); ++i) {
    const auto& branch = i == 0 ? ribbons[1].left : ribbons[1].right;
    const glm::vec2 branchInward = (i == 0 ? -1.0f : 1.0f) * branchNormal;
    DeckRailJoin& join = junction.branch[i];
    if (!IntersectRibbonEdges(artery, glm::vec2(0.0f), branch, glm::vec2(0.0f), &join.outer) ||
        !IntersectRibbonEdges(artery, arteryInward * kDeckRailThickness,
                              branch, branchInward * kDeckRailThickness, &join.inner)) {
      return DeckRailJunction{};
    }
  }
  junction.valid = true;
  return junction;
}

// A rail stays on the span's edge. At a fork, clip its strip at the shared
// miter instead of moving an endpoint sideways to the join. Clipping also
// handles a miter crossing a sample station without folding a short quad
// back over the preceding rail. Drawing, LOS and walking use this polygon.
void EmitDeckRail(Scene* scene, WalkSurface* span, const HighwayPlan& plan,
                  const MapGeneratorConfig& c, const DeckRailJunction& junction,
                  size_t roadIndex, int edgeSide, glm::vec3 a, glm::vec3 b,
                  glm::vec2 inward) {
  const glm::vec2 outerA(a.x, a.z), outerB(b.x, b.z);
  const glm::vec2 roadDir = roadIndex == 0 ? plan.artery.dir : plan.branch.dir;
  const float length = glm::dot(outerB - outerA, roadDir);
  if (length < 1e-4f) return;
  const std::vector<glm::vec2> strip = {outerA, outerB,
                                      outerB + inward * kDeckRailThickness,
                                      outerA + inward * kDeckRailThickness};
  const auto emit = [&](std::vector<glm::vec2> footprint) {
    SimplifyPolygon(&footprint);
    if (footprint.size() < 3 || PolygonArea(footprint) < 1e-5f) return;
    if (PolygonSignedArea(footprint) < 0.0f) std::reverse(footprint.begin(), footprint.end());
    std::vector<glm::vec3> top;
    float yLo = std::numeric_limits<float>::infinity(), yHi = -yLo;
    for (const glm::vec2 corner : footprint) {
      const float y = glm::mix(a.y, b.y, glm::dot(corner - outerA, roadDir) / length);
      top.emplace_back(corner.x, y + c.deckRailHeight, corner.y);
      yLo = std::min(yLo, y);
      yHi = std::max(yHi, y);
    }
    MassingDetail rail;
    rail.kind = MassingDetail::Kind::DeckRail;
    rail.footprint = footprint;
    rail.depth = c.deckRailHeight + 0.25f;
    rail.y0 = yLo - 0.25f;
    rail.y1 = yHi + c.deckRailHeight;
    rail.top = std::move(top);
    span->blockers.push_back(footprint);
    scene->massing.push_back(std::move(rail));
  };
  const auto trim = [&](const DeckRailJoin& join, float keepDirection) {
    const glm::vec2 cap = join.inner - join.outer;
    glm::vec2 n = glm::normalize(glm::vec2(-cap.y, cap.x));
    if (glm::dot(n, roadDir) * keepDirection < 0.0f) n = -n;
    return KeepSide(strip, n, glm::dot(n, join.outer));
  };
  if (!junction.valid || (roadIndex == 0 && edgeSide != junction.arterySide)) {
    emit(strip);
  } else if (roadIndex == 1) {
    emit(trim(junction.branch[edgeSide > 0 ? 0 : 1], -1.0f));
  } else {
    const DeckRailJoin* lo = &junction.branch[0];
    const DeckRailJoin* hi = &junction.branch[1];
    if (glm::dot(lo->outer - hi->outer, roadDir) > 0.0f) std::swap(lo, hi);
    emit(trim(*lo, -1.0f));
    emit(trim(*hi, 1.0f));
  }
}

// Road pavement, elevated deck chains and their ground/branch links.
void EmitHighwaySurfaces(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                         PierForm pierForm, const GroundY& groundY) {
  const HighwayPlan& plan = city.highway;
  const std::vector<UrbanRoad>& roads = city.streets.roads;
  if (city.terrain.HasBridge()) {
    // A single destructible slab. Its two ends follow the oblique
    // banks and overlap dry land so the deck meets the ground mesh.
    const auto& a = plan.artery;
    WalkSurface deck;
    deck.overpass = true;
    for (const auto& w : city.terrain.walls) {
      if (!w.bank || w.cutWidth == 0) continue;
      const float sign = w.rise < 0 ? -1.0f : 1.0f;
      const auto end = [&](float lane) {
        const glm::vec2 o = a.origin + a.normal * lane;
        const float t = w.CrossingParam(o, a.dir, w.arteryS) + sign * 0.6f;
        const glm::vec2 p = o + a.dir * t;
        return glm::vec3(p.x, 0, p.y);
      };
      deck.vertices.push_back(end(sign * c.arteryWidth * 0.5f));
      deck.vertices.push_back(end(-sign * c.arteryWidth * 0.5f));
      deck.groundConnections.push_back(end(0));
    }
    scene->walkSurfaces.push_back(std::move(deck));
  }
  // Pavement and deck layers come from the same mitered ribbons. At-grade
  // stretches stay ordinary ground roads; everything above grade becomes an
  // explicit WalkSurface chain so the deck never erases the ground beneath.
  struct Chain {
    int first = -1, last = -1;
    std::vector<float> loS, hiS;  // Centerline param range per chain surface.
  };
  const auto splitAt = [](std::vector<std::vector<glm::vec2>>* polygons, glm::vec2 n, float d) {
    std::vector<std::vector<glm::vec2>> split;
    for (const auto& polygon : *polygons) {
      for (float side : {-1.0f, 1.0f}) {
        auto piece = KeepSide(polygon, n * side, d * side);
        if (piece.size() >= 3 && PolygonArea(piece) > 1e-4f) split.push_back(std::move(piece));
      }
    }
    *polygons = std::move(split);
  };
  std::vector<Chain> chains(roads.size());
  std::vector<HighwayRibbon> ribbons;
  for (size_t roadIndex = 0; roadIndex < roads.size(); ++roadIndex) {
    const UrbanRoad& road = roads[roadIndex];
    // Over terrain the ribbon rides the road's exact grade, not the sampled
    // heightfield: a deck flying over a wall would otherwise kink by the
    // step height where the samples smear the sharp step.
    const glm::vec2 roadDir = roadIndex == 0 ? plan.artery.dir : plan.branch.dir;
    const GroundY roadGrade = [&](float x, float z) {
      return HighwayGradeAt(city.terrain, {x, z}, roadDir, roadIndex != 0);
    };
    const GroundY& base = city.terrain.enabled ? roadGrade : groundY;
    const GroundY* deckGrade = city.terrain.enabled ? &roadGrade : nullptr;
    // Twin-column seeds (issue #223) widen the elevated deck so the paired
    // columns sit visibly under its edges. The widening scales with the
    // lift, so at-grade pavement keeps the corridor width exactly.
    std::vector<float> extraHalf;
    if (plan.elevated && pierForm == PierForm::Twin && c.twinDeckExtraWidth > 0.0f) {
      const float cruise =
          (city.terrain.enabled ? city.terrain.deckCruise : c.highwayElevation) - kGradeY;
      extraHalf.resize(road.centerline.size());
      for (size_t i = 0; i < road.centerline.size(); ++i) {
        const float f = std::min(1.0f, std::max(0.0f, (road.centerline[i].y - kGradeY) /
                                                          std::max(1.0f, cruise)));
        extraHalf[i] = 0.5f * c.twinDeckExtraWidth * f;
      }
    }
    const std::vector<float>* widen = extraHalf.empty() ? nullptr : &extraHalf;
    ribbons.push_back({RibbonSide(road, true, scene->mapHalfExtent, base, deckGrade, widen),
                       RibbonSide(road, false, scene->mapHalfExtent, base, deckGrade, widen)});
  }
  const DeckRailJunction railJunction = BuildDeckRailJunction(plan, ribbons);
  for (size_t roadIndex = 0; roadIndex < roads.size(); ++roadIndex) {
    const UrbanRoad& road = roads[roadIndex];
    const auto& left = ribbons[roadIndex].left;
    const auto& right = ribbons[roadIndex].right;
    const glm::vec2 roadDir = roadIndex == 0 ? plan.artery.dir : plan.branch.dir;
    const std::vector<float> params = roadIndex == 0
                                          ? SampleParams(plan.artery.s0, plan.artery.s1)
                                          : SampleParams(plan.branch.u0, plan.branch.length);
    Chain& chain = chains[roadIndex];
    for (size_t i = 0; i + 1 < road.centerline.size(); ++i) {
      const bool deck =
          plan.elevated &&
          std::max(road.centerline[i].y, road.centerline[i + 1].y) > kGradeY + 0.05f;
      if (!deck) {
        std::vector<std::vector<glm::vec2>> pieces = {{{left[i].x, left[i].z},
                                                        {right[i].x, right[i].z},
                                                        {right[i + 1].x, right[i + 1].z},
                                                        {left[i + 1].x, left[i + 1].z}}};
        // Split at every analytic grade boundary. Each resulting pavement
        // patch is one plane, including an oblique crossing of a level.
        for (const TerrainWallSpec& wall : city.terrain.walls) {
          const bool ramp = roadIndex == 0 ? wall.arteryRamp : wall.branchRamp;
          const auto grades = wall.GradeLines();
          for (size_t g = 0; g < grades.size(); ++g) {
            if (g % 2 == 1 && !ramp) continue;  // A ramp top.
            splitAt(&pieces, grades[g].first, grades[g].second);
          }
        }
        const glm::vec2 origin = roadIndex == 0 ? plan.artery.origin : plan.branch.start;
        const TunnelRoad tunnelRoad = roadIndex == 0 ? TunnelRoad::Artery : TunnelRoad::Branch;
        for (const TerrainTunnelSpec& tunnel : city.terrain.tunnels) {
          if (tunnel.road != tunnelRoad) continue;
          const float base = glm::dot(tunnel.dir, tunnel.origin);
          for (const float t : {tunnel.t0, tunnel.RampBreak(), tunnel.t1}) {
            splitAt(&pieces, tunnel.dir, base + t);
          }
          // The floor zone's outline: a bent edge's portal may sit oblique
          // to the road, and the floor holds its own plane inside it.
          const std::vector<glm::vec2>& zone = tunnel.floorZone;
          for (size_t z = 0; z < zone.size(); ++z) {
            const glm::vec2 e = zone[(z + 1) % zone.size()] - zone[z];
            if (glm::length(e) < 1e-4f) continue;
            const glm::vec2 n = glm::normalize(glm::vec2(-e.y, e.x));
            splitAt(&pieces, n, glm::dot(n, zone[z]));
          }
        }
        if (plan.elevated) {
          const std::vector<float> profileBreaks =
              roadIndex == 0
                  ? std::vector<float>{plan.artery.rise0, plan.artery.rise1,
                                       plan.artery.fall0, plan.artery.fall1}
                  : std::vector<float>{plan.branch.riseStart, plan.branch.riseEnd};
          for (float at : profileBreaks) {
            splitAt(&pieces, roadDir, glm::dot(roadDir, origin) + at);
          }
        }
        const auto ground = [&](glm::vec2 p) {
          const float param = glm::dot(p - origin, roadDir);
          const float lift = roadIndex == 0 ? ArteryElevationAt(plan, city.terrain, c, param)
                                            : BranchElevationAt(plan, city.terrain, c, param);
          return HighwayGradeAt(city.terrain, p, roadDir, roadIndex != 0) + lift;
        };
        for (auto piece : pieces) {
          SimplifyPolygon(&piece);
          RoadSurface surface;
          if (city.terrain.HasBridge() && !piece.empty() && ground(PolygonCenter(piece)) < 0) continue;
          if (PlanarPatch(piece, ground, &surface)) scene->roads.push_back(std::move(surface));
        }
        continue;
      }
      WalkSurface surface;
      surface.vertices = {left[i], right[i], right[i + 1], left[i + 1]};
      surface.overpass = true;
      // Raised deck sides (issue #223): guard parapets along both edges of
      // every genuinely lifted span, open across the merge junction. The
      // last half-meter of a ramp stays rail-free at its foot.
      if (c.deckRailHeight > 0.0f &&
          std::max(road.centerline[i].y, road.centerline[i + 1].y) > 0.5f) {
        const glm::vec2 inward(roadDir.y, -roadDir.x);
        EmitDeckRail(scene, &surface, plan, c, railJunction, roadIndex, 1, left[i],
                     left[i + 1], inward);
        EmitDeckRail(scene, &surface, plan, c, railJunction, roadIndex, -1, right[i],
                     right[i + 1], -inward);
      }
      const int index = static_cast<int>(scene->walkSurfaces.size());
      if (chain.first < 0) chain.first = index;
      if (chain.last >= 0) {
        surface.neighbors.push_back(chain.last);
        scene->walkSurfaces[chain.last].neighbors.push_back(index);
      }
      chain.last = index;
      chain.loS.push_back(params[i]);
      chain.hiS.push_back(params[i + 1]);
      scene->walkSurfaces.push_back(std::move(surface));
    }
  }
  if (plan.elevated && chains[0].first >= 0) {
    // A deck chain end is a legal ground transition only where the profile
    // actually returns to grade on-map (an off-map elevated end never does);
    // the connecting ramp's foot always starts at grade.
    if (ArteryElevationAt(plan, city.terrain, c, plan.artery.s0) < kGradeY + 0.05f) {
      scene->walkSurfaces[chains[0].first].connectsToGround = true;
    }
    if (ArteryElevationAt(plan, city.terrain, c, plan.artery.s1) < kGradeY + 0.05f) {
      scene->walkSurfaces[chains[0].last].connectsToGround = true;
    }
    if (roads.size() > 1 && chains[1].first >= 0) {
      if (!plan.branch.offMap) scene->walkSurfaces[chains[1].first].connectsToGround = true;
      // The on-ramp rides level with the deck across the whole junction
      // overlap (its profile only starts descending once clear of the
      // artery), so every overlapping same-height deck/branch span pair is a
      // legal crossing. A single link at the merge span would funnel every
      // deck<->branch route through that one waypoint, pricing branch cells
      // right next to a mover out of its move budget (issue #135).
      bool linked = false;
      for (int bi = chains[1].first; bi <= chains[1].last; ++bi) {
        for (int di = chains[0].first; di <= chains[0].last; ++di) {
          if (!SpansTouchAtSameHeight(scene->walkSurfaces[di], scene->walkSurfaces[bi])) continue;
          scene->walkSurfaces[bi].neighbors.push_back(di);
          scene->walkSurfaces[di].neighbors.push_back(bi);
          linked = true;
        }
      }
      if (!linked) {
        // Degenerate junction (no detectable overlap): fall back to linking
        // the on-ramp's top to the deck span holding its merge point.
        int deckAtMerge = -1;
        for (size_t i = 0; i < chains[0].loS.size(); ++i) {
          if (plan.branch.mergeS >= chains[0].loS[i] - 1e-3f &&
              plan.branch.mergeS <= chains[0].hiS[i] + 1e-3f) {
            deckAtMerge = chains[0].first + static_cast<int>(i);
          }
        }
        if (deckAtMerge >= 0) {
          scene->walkSurfaces[chains[1].last].neighbors.push_back(deckAtMerge);
          scene->walkSurfaces[deckAtMerge].neighbors.push_back(chains[1].last);
        }
      }
    }
  }
}

// Asphalt for every local street (avenues and cross streets): the cut's
// band clipped to the map and to its side of the artery corridor, on its
// existing stretches only (a level cut the rest off). Neighbouring bands
// overlap coplanar at junctions, so the crossing is paved by both. Each
// stretch is split along every line where the ground's plane can change
// (the level steps and ramp tops, the ramp corridors' sides, the highway
// corridors' edges) and each piece is one planar patch on the exact
// ground: a ramped avenue is flat, one straight grade, flat again.
void EmitStreetSurfaces(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c) {
  const ArterySpec& artery = city.highway.artery;
  const float arteryD = glm::dot(artery.normal, artery.origin);
  const float half = scene->mapHalfExtent;
  const auto splitAt = [](std::vector<std::vector<glm::vec2>>* polygons, glm::vec2 n, float d) {
    std::vector<std::vector<glm::vec2>> split;
    for (const auto& polygon : *polygons) {
      for (float side : {-1.0f, 1.0f}) {
        auto piece = KeepSide(polygon, n * side, d * side);
        if (piece.size() >= 3 && PolygonArea(piece) > 1e-4f) split.push_back(std::move(piece));
      }
    }
    *polygons = std::move(split);
  };
  struct Line {
    glm::vec2 n;
    float d;
  };
  std::vector<Line> lines;
  for (const TerrainWallSpec& wall : city.terrain.walls) {
    for (const auto& grade : wall.GradeLines()) lines.push_back({grade.first, grade.second});
    for (const TerrainChannel& channel : wall.channels) {
      const glm::vec2 across(-channel.along.y, channel.along.x);
      const float sideD = glm::dot(across, channel.foot);
      lines.push_back({across, sideD - channel.width * 0.5f});
      lines.push_back({across, sideD + channel.width * 0.5f});
    }
  }
  for (const TerrainTunnelSpec& tunnel : city.terrain.tunnels) {
    lines.push_back({tunnel.dir,
                     glm::dot(tunnel.dir, tunnel.origin) + tunnel.RampBreak()});
  }
  if (city.terrain.enabled) {
    lines.push_back({artery.normal, arteryD - c.arteryWidth * 0.5f});
    lines.push_back({artery.normal, arteryD + c.arteryWidth * 0.5f});
    const float s0 = glm::dot(artery.dir, artery.origin);
    lines.push_back({artery.dir, s0 + artery.sMin - 2.0f});
    lines.push_back({artery.dir, s0 + artery.sMax + 2.0f});
    if (city.highway.hasBranch) {
      const BranchSpec& branch = city.highway.branch;
      const glm::vec2 branchN(-branch.dir.y, branch.dir.x);
      const float branchD = glm::dot(branchN, branch.start);
      lines.push_back({branchN, branchD - branch.width * 0.5f});
      lines.push_back({branchN, branchD + branch.width * 0.5f});
      const float u0 = glm::dot(branch.dir, branch.start);
      lines.push_back({branch.dir, u0 - 1.0f});
      lines.push_back({branch.dir, u0 + branch.length + 1.0f});
    }
  }
  for (size_t cutIndex = 0; cutIndex < city.streets.cuts.size(); ++cutIndex) {
    const StreetCut& cut = city.streets.cuts[cutIndex];
    if (cut.cls == UrbanStreetClass::Highway) continue;  // A highway road already.
    if (cut.terrainBoundary) continue;                   // A level band: unpaved.
    float t0, t1;
    ClipLineToSquare(cut.origin, cut.dir, half, &t0, &t1);
    if (!(t1 > t0)) continue;
    const glm::vec2 n(-cut.dir.y, cut.dir.x);
    const float hw = (cut.pave > 0.0f ? cut.pave : cut.width) * 0.5f;
    const float d = glm::dot(n, cut.origin);
    // Clip an infinite street band out of the map square. Starting with a
    // centerline clipped to the square would leave only half the pavement at
    // an oblique boundary crossing: one corner lies outside the map while its
    // opposite corner still stops short of the edge.
    std::vector<glm::vec2> band = {{-half, half}, {half, half}, {half, -half}, {-half, -half}};
    band = KeepSide(band, n, d - hw);
    band = KeepSide(band, -n, -(d + hw));
    band = KeepSide(band, artery.normal * static_cast<float>(cut.side),
                    static_cast<float>(cut.side) * arteryD + c.arteryWidth * 0.5f - 0.2f);
    const float base = glm::dot(cut.dir, cut.origin);
    const auto ground = [&](glm::vec2 p) {
      return StreetGroundAt(city, c, static_cast<int>(cutIndex), p) + kGradeY;
    };
    for (const auto& kept : cut.Kept(-1e9f, 1e9f)) {
      std::vector<glm::vec2> piece = band;
      if (kept.first > -1e8f) piece = KeepSide(piece, cut.dir, base + kept.first);
      if (kept.second < 1e8f) piece = KeepSide(piece, -cut.dir, -(base + kept.second));
      if (piece.size() < 3 || PolygonArea(piece) < 1.0f) continue;
      std::vector<std::vector<glm::vec2>> surfaces = {std::move(piece)};
      for (const Line& line : lines) splitAt(&surfaces, line.n, line.d);
      for (auto surface : surfaces) {
        SimplifyPolygon(&surface);
        RoadSurface road;
        if (city.terrain.HasWater() && !surface.empty() && ground(PolygonCenter(surface)) < 0) continue;
        if (PlanarPatch(surface, ground, &road)) scene->roads.push_back(std::move(road));
      }
    }
  }
}

// Bridge bents under the elevated spans (issue #223). Per the seed's drawn
// form, a bent is either one thick central column flaring into a hammerhead
// cap (TBent), or twin columns under the deck edges joined by a crossbeam
// cap (Twin). Columns and their stepped footings are real obstacles
// (navmesh, collision, LOS, cover); the cap wrapping the underside of the
// deck is overhead massing, so the ground between bents -- and between twin
// columns -- stays navigable.
//
// A column never stands on a street (the `streetBegin..streetEnd` range of
// scene->roads). Should that leave a deck span longer than
// kMaxUnsupportedSpan bent steps (more than one bent missing in a row), the
// bent nearest the middle of the gap is restored instead and the street
// under it is cut across the deck's width, so the column stands on bare
// ground. Both decisions follow only the plan, so they are per map/seed.
void EmitPiers(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c, PierForm form,
               const GroundY& groundY, size_t streetBegin, size_t streetEnd) {
  const HighwayPlan& plan = city.highway;
  // The street asphalt, taken out of scene->roads while piers are placed
  // (cuts rewrite it) and put back at the end in the same position.
  std::vector<RoadSurface> streets(
      std::make_move_iterator(scene->roads.begin() + static_cast<std::ptrdiff_t>(streetBegin)),
      std::make_move_iterator(scene->roads.begin() + static_cast<std::ptrdiff_t>(streetEnd)));
  scene->roads.erase(scene->roads.begin() + static_cast<std::ptrdiff_t>(streetBegin),
                     scene->roads.begin() + static_cast<std::ptrdiff_t>(streetEnd));
  const auto restoreStreets = [&] {
    scene->roads.insert(scene->roads.begin() + static_cast<std::ptrdiff_t>(streetBegin),
                        std::make_move_iterator(streets.begin()),
                        std::make_move_iterator(streets.end()));
  };
  const auto onStreet = [&](const std::vector<glm::vec2>& footprint) {
    for (const RoadSurface& road : streets) {
      std::vector<glm::vec2> poly;
      for (const glm::vec3& v : road.vertices) poly.emplace_back(v.x, v.z);
      if (poly.size() < 3) continue;
      if (PolygonSignedArea(poly) < 0.0f) std::reverse(poly.begin(), poly.end());
      if (PolygonsOverlap(footprint, poly)) return true;
    }
    return false;
  };
  // Removes the street asphalt inside `cutter` (convex, counter-clockwise).
  // Each street patch is planar, so the pieces keep its plane.
  const auto cutStreets = [&](const std::vector<glm::vec2>& cutter) {
    std::vector<RoadSurface> out;
    for (RoadSurface& road : streets) {
      std::vector<glm::vec2> poly;
      for (const glm::vec3& v : road.vertices) poly.emplace_back(v.x, v.z);
      if (poly.size() >= 3 && PolygonSignedArea(poly) < 0.0f) std::reverse(poly.begin(), poly.end());
      if (poly.size() < 3 || !PolygonsOverlap(cutter, poly)) {
        out.push_back(std::move(road));
        continue;
      }
      // y = a + bx*x + bz*z through the patch's first non-degenerate corner triple.
      float a = road.vertices[0].y, bx = 0.0f, bz = 0.0f;
      for (size_t i = 1; i + 1 < road.vertices.size(); ++i) {
        const glm::vec3 &p0 = road.vertices[0], &p1 = road.vertices[i], &p2 = road.vertices[i + 1];
        const float det = (p1.x - p0.x) * (p2.z - p0.z) - (p2.x - p0.x) * (p1.z - p0.z);
        if (std::fabs(det) < 1e-6f) continue;
        bx = ((p1.y - p0.y) * (p2.z - p0.z) - (p2.y - p0.y) * (p1.z - p0.z)) / det;
        bz = ((p2.y - p0.y) * (p1.x - p0.x) - (p1.y - p0.y) * (p2.x - p0.x)) / det;
        a = p0.y - bx * p0.x - bz * p0.z;
        break;
      }
      // Whatever lies outside any one cutter edge survives; peel the
      // cutter off edge by edge.
      std::vector<glm::vec2> rest = poly;
      for (size_t i = 0; i < cutter.size() && rest.size() >= 3; ++i) {
        const glm::vec2 edge = cutter[(i + 1) % cutter.size()] - cutter[i];
        const glm::vec2 n(-edge.y, edge.x);
        const float d = glm::dot(n, cutter[i]);
        std::vector<glm::vec2> outside = KeepSide(rest, -n, -d);
        SimplifyPolygon(&outside);
        if (outside.size() >= 3 && PolygonArea(outside) > 1e-3f) {
          RoadSurface piece;
          for (const glm::vec2& q : outside) piece.vertices.emplace_back(q.x, a + bx * q.x + bz * q.y, q.y);
          out.push_back(std::move(piece));
        }
        rest = KeepSide(rest, n, d);
      }
    }
    streets = std::move(out);
  };
  // Bridge stands march under the high spans, leaving broad navigable
  // ground between bents. None near the on-ramp's merge, where the two
  // slabs overlap.
  if (plan.elevated) {
    // A column may only stand where it stays below every slab crossing it
    // (and never on at-grade pavement, whose slab sits at ground level).
    auto columnFits = [&](glm::vec2 foot, float relativeTop) {
      const float sA = glm::dot(foot - plan.artery.origin, plan.artery.dir);
      const float dA = std::fabs(glm::dot(foot - plan.artery.origin, plan.artery.normal));
      if (dA < c.arteryWidth * 0.5f + 0.8f &&
          relativeTop > ArteryElevationAt(plan, city.terrain, c, sA) - c.highwayThickness - 0.049f) {
        return false;
      }
      if (plan.hasBranch) {
        const glm::vec2 rel = foot - plan.branch.start;
        const float u = glm::dot(rel, plan.branch.dir);
        const glm::vec2 bn(-plan.branch.dir.y, plan.branch.dir.x);
        if (u > -0.5f && u < plan.branch.length + 0.5f &&
            std::fabs(glm::dot(rel, bn)) < plan.branch.width * 0.5f + 0.8f &&
            relativeTop > BranchElevationAt(plan, city.terrain, c, u) - c.highwayThickness -
                              0.049f) {
          return false;
        }
      }
      return true;
    };
    // Oriented convex rectangle, counter-clockwise, aligned to the road.
    const auto rect = [](glm::vec2 center, glm::vec2 along, float halfAlong, float halfAcross) {
      const glm::vec2 across(-along.y, along.x);
      std::vector<glm::vec2> r = {center - along * halfAlong - across * halfAcross,
                                  center + along * halfAlong - across * halfAcross,
                                  center + along * halfAlong + across * halfAcross,
                                  center - along * halfAlong + across * halfAcross};
      if (PolygonSignedArea(r) < 0.0f) std::reverse(r.begin(), r.end());
      return r;
    };
    auto pushPier = [&](std::vector<glm::vec2> footprint, float y0, float y1) {
      if (footprint.size() < 3 || PolygonArea(footprint) < 1e-4f) return;
      AABB bounds{glm::vec3(1e9f, y0, 1e9f), glm::vec3(-1e9f, y1, -1e9f)};
      for (const glm::vec2& p : footprint) {
        bounds.min.x = std::min(bounds.min.x, p.x);
        bounds.max.x = std::max(bounds.max.x, p.x);
        bounds.min.z = std::min(bounds.min.z, p.y);
        bounds.max.z = std::max(bounds.max.z, p.y);
      }
      scene->obstacles.push_back(
          Obstacle{bounds, std::move(footprint), ObstacleKind::Pier});
    };
    // One bent at `center`: `deckHalf` is the road's half width, `along` its
    // direction, `deckY` the relative deck lift there.
    // `bare` restores a bent over a street: the street is cut away first.
    auto addBent = [&](glm::vec2 center, glm::vec2 along, float deckHalf, float deckY,
                       bool bare) {
      const float height = deckY - c.highwayThickness - 0.05f;
      const float shaftHalf = 0.5f * c.pierColumnWidth;
      // Footing + shaft; false where the column can't stand.
      auto addColumn = [&](glm::vec2 foot, float halfAlong, float halfAcross) {
        // Stepped footing: a plinth wider than the shaft wrapping its base.
        // Never inside a retaining wall where the deck crosses a level step.
        for (const TerrainWallSpec& w : city.terrain.walls) {
          if (std::fabs(w.Dist(foot)) < 3.4f) return false;
        }
        if (!columnFits(foot, height)) return false;
        std::vector<glm::vec2> footing = ClipModelToMap(
            rect(foot, along, halfAlong + c.pierBaseExtra, halfAcross + c.pierBaseExtra),
            scene->mapHalfExtent);
        if (!bare && onStreet(footing)) return false;
        std::vector<glm::vec2> shaft = ClipModelToMap(
            rect(foot, along, halfAlong, halfAcross), scene->mapHalfExtent);
        if (shaft.empty()) return false;
        const float baseY = groundY(foot.x, foot.y);
        pushPier(std::move(footing), baseY,
                 baseY + std::min(c.pierBaseHeight, 0.4f * height));
        pushPier(std::move(shaft), baseY, baseY + height);
        return true;
      };
      const glm::vec2 across(-along.y, along.x);
      bool stood = false;
      float capHalfSpan = deckHalf - 0.8f;  // The T-bent hammerhead wraps most of the deck.
      if (form == PierForm::Twin) {
        const float columnSpan = deckHalf - 0.7f;
        for (const float lat : {1.0f, -1.0f}) {
          stood |= addColumn(center + across * (lat * columnSpan), shaftHalf, shaftHalf);
        }
        capHalfSpan = columnSpan + 2.0f * shaftHalf;
      } else {
        stood = addColumn(center, shaftHalf, 2.0f * shaftHalf);
      }
      if (!stood) return false;
      if (bare) {
        // The street under the bent, across the whole deck width.
        cutStreets(rect(center, along, 1.0f + c.pierBaseExtra + c.pierColumnWidth,
                        deckHalf + 1.0f));
      }
      // The cap joining the column(s) to the deck's underside: overhead
      // massing (drawn, blocks LOS), never a ground obstacle.
      const float underside = groundY(center.x, center.y) + deckY - c.highwayThickness;
      MassingDetail cap;
      cap.kind = MassingDetail::Kind::PierCap;
      cap.footprint = ClipModelToMap(
          rect(center, along, form == PierForm::Twin ? 0.7f : 1.0f, capHalfSpan),
          scene->mapHalfExtent);
      if (cap.footprint.empty()) return true;
      cap.y0 = underside - c.pierCapDepth;
      cap.y1 = underside - 0.02f;
      scene->massing.push_back(std::move(cap));
      return true;
    };
    // Bents march outward from the map-spanning corridor's midpoint and
    // continue down any ramps while there is still head clearance below the
    // slab. Always on-map, even when the deck itself runs past the boundary.
    constexpr float kMinClearance = 2.2f;
    // The longest deck span left between standing bents, in bent steps: one
    // bent may go missing (a street under it), two in a row may not.
    constexpr float kMaxUnsupportedSpan = 2.05f;
    struct Bent {
      glm::vec2 center, along;
      float deckHalf, deckY, u;  // u: arc-length along the line.
      bool stood = false;
      bool retried = false;  // Already attempted over a street.
    };
    // Places one line's bents, then restores any that leave too long a span.
    const auto placeLine = [&](std::vector<Bent> bents, float step) {
      for (Bent& b : bents) {
        b.stood = addBent(b.center, b.along, b.deckHalf, b.deckY, false);
      }
      if (bents.empty()) return;
      // Gaps between standing bents; the ramp ends count as supported, one
      // step beyond the first and last bent.
      std::vector<float> supports = {bents.front().u - step};
      for (const Bent& b : bents) {
        if (b.stood) supports.push_back(b.u);
      }
      supports.push_back(bents.back().u + step);
      // Restores bents inside (lo, hi) until no span exceeds the maximum.
      std::function<void(float, float)> resolve = [&](float lo, float hi) {
        while (hi - lo > kMaxUnsupportedSpan * step) {
          // The untried bent nearest the middle of the gap.
          Bent* best = nullptr;
          for (Bent& b : bents) {
            if (b.stood || b.retried || b.u <= lo + 1e-3f || b.u >= hi - 1e-3f) continue;
            if (!best || std::fabs(b.u - 0.5f * (lo + hi)) < std::fabs(best->u - 0.5f * (lo + hi))) {
              best = &b;
            }
          }
          if (!best) return;
          best->retried = true;
          best->stood = true;  // Provisional; cleared if it cannot stand.
          if (!addBent(best->center, best->along, best->deckHalf, best->deckY, true)) {
            best->stood = false;
            continue;
          }
          resolve(lo, best->u);
          resolve(best->u, hi);
          return;
        }
      };
      for (size_t k = 0; k + 1 < supports.size(); ++k) resolve(supports[k], supports[k + 1]);
    };
    std::vector<Bent> arteryBents;
    const float pierLo = plan.artery.sMin + 1.5f;
    const float pierHi = plan.artery.sMax - 1.5f;
    const float mid = 0.5f * (pierLo + pierHi);
    for (float s = mid - std::floor((mid - pierLo) / c.supportSpacing) * c.supportSpacing;
         s <= pierHi; s += c.supportSpacing) {
      const float deckY = ArteryElevationAt(plan, city.terrain, c, s);
      if (deckY < kMinClearance) continue;
      if (plan.hasBranch && std::fabs(s - plan.branch.mergeS) < c.supportSpacing * 0.6f) continue;
      arteryBents.push_back({plan.artery.origin + plan.artery.dir * s, plan.artery.dir,
                             c.arteryWidth * 0.5f, deckY, s});
    }
    placeLine(std::move(arteryBents), c.supportSpacing);
    if (plan.hasBranch) {
      std::vector<Bent> branchBents;
      const float step = c.supportSpacing * 0.75f;
      for (float u = std::max(0.0f, plan.branch.riseStart); u < plan.branch.length - 8.0f;
           u += step) {
        const float deckY = BranchElevationAt(plan, city.terrain, c, u);
        if (deckY < kMinClearance) continue;
        branchBents.push_back({plan.branch.start + plan.branch.dir * u, plan.branch.dir,
                               plan.branch.width * 0.5f, deckY, u});
      }
      placeLine(std::move(branchBents), step);
    }
  }
  restoreStreets();
}

// Street entrance per kind: door size, the chance the entrance gets a raised
// stoop walk-up (instead of opening straight off the ground), and the chance
// of a rear door onto the courtyard.
struct DoorSpec {
  float width, height, walkUpChance, rearChance;
};
DoorSpec DoorSpecFor(BuildingKind kind) {
  switch (kind) {
    case BuildingKind::Residential: return {1.2f, 2.2f, 0.55f, 0.60f};
    case BuildingKind::MixedUse: return {1.6f, 2.6f, 0.10f, 0.70f};
    case BuildingKind::Office: return {1.8f, 2.6f, 0.35f, 0.40f};
    case BuildingKind::Commercial: return {5.0f, 4.2f, 0.00f, 0.55f};  // Warehouse loading bay.
    case BuildingKind::Civic: return {1.8f, 2.8f, 0.50f, 0.30f};
    case BuildingKind::Garage: return {2.6f, 2.4f, 0.00f, 0.35f};
  }
  return {1.2f, 2.2f, 0.3f, 0.5f};
}

// Per-building roof-access draws (issue #160), taken from their own seed
// stream in EmitBuildings for every parcel whether or not it builds, so the
// stream never depends on eligibility and toggling roof access never moves a
// wall.
struct RoofAccessDraw {
  bool enabled = false;    // MapGeneratorConfig::roofAccess, gated per kind below.
  bool preferFree = false; // Free-standing flight when one fits (else anchored).
  bool bulkhead = false;   // Hatch under a bulkhead (vs open to the sky).
  float edgePick = 0.0f;   // Picks among the free flight's candidate walls.
};
// Narrowest extent of a convex polygon across any of its edges.
float ConvexMinWidth(const std::vector<glm::vec2>& poly) {
  float width = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < poly.size(); ++i) {
    const glm::vec2 e = poly[(i + 1) % poly.size()] - poly[i];
    const float len = glm::length(e);
    if (len < 1e-4f) continue;
    const glm::vec2 n(-e.y / len, e.x / len);
    float lo = std::numeric_limits<float>::infinity(), hi = -lo;
    for (const glm::vec2& p : poly) {
      lo = std::min(lo, glm::dot(p, n));
      hi = std::max(hi, glm::dot(p, n));
    }
    width = std::min(width, hi - lo);
  }
  return width;
}

// Round map (issue #398): cuts every parcel the playable circle crosses into
// its full-detail part inside (the parcel's new footprint, frontage kept on
// the same street edge) and its no-detail part past it (`plainPieces`).
// Runs after PlanBuildings, so heights, kinds and every rng draw still come
// from the whole footprints: the city is generated exactly as before.
void SplitParcelsAtCircle(std::vector<Parcel>* parcels, float r) {
  constexpr float kMinDetailArea = 4.0f;  // Smaller inside slivers go plain whole.
  constexpr float kMinPlainArea = 0.5f;   // Smaller outside slivers stay detailed.
  // Thinner pieces are slivers too: no building that narrow, and an inside
  // part narrower than a room is no detailed (enterable) building.
  constexpr float kMinPieceWidth = 1.5f;
  constexpr float kMinDetailWidth = 3.5f;
  constexpr float kDoorApproach = 2.0f;   // Street in front of a doorway that must be on the disc.
  // Whether the doorway on the frontage opens onto the playable disc.
  const auto doorOnDisc = [r](const Parcel& parcel) {
    const size_t n = parcel.footprint.size();
    const glm::vec2 a = parcel.footprint[static_cast<size_t>(parcel.frontageEdge) % n];
    const glm::vec2 b = parcel.footprint[(static_cast<size_t>(parcel.frontageEdge) + 1) % n];
    if (glm::distance(a, b) < 1e-3f) return false;
    const glm::vec2 d = glm::normalize(b - a);
    const glm::vec2 front = (a + b) * 0.5f + glm::vec2(d.y, -d.x) * kDoorApproach;
    return glm::length(front) < r - 1.0f;
  };
  // When the street doorway would open past the circle, the door moves to
  // the longest other wall (never the cut) whose doorway opens onto the disc
  // with open ground in front -- the part inside stays a real, enterable
  // building rather than a solid prism with painted windows. False (and
  // the frontage unchanged) when no wall qualifies.
  constexpr float kMinDoorWall = 3.5f;
  const auto relocateDoor = [&](Parcel& parcel) {
    const std::vector<glm::vec2>& fp = parcel.footprint;
    const size_t n = fp.size();
    int best = -1;
    float bestLen = 0.0f;
    for (size_t e = 0; e < n; ++e) {
      if (static_cast<int>(e) == parcel.boundaryEdge) continue;
      const glm::vec2 a = fp[e], b = fp[(e + 1) % n];
      const float len = glm::distance(a, b);
      if (len < kMinDoorWall || len <= bestLen) continue;
      const glm::vec2 d = (b - a) / len;
      const glm::vec2 out(d.y, -d.x);
      if (glm::length((a + b) * 0.5f + out * kDoorApproach) >= r - 1.0f) continue;
      const glm::vec2 s0 = a + d * 0.8f + out * 0.05f, s1 = b - d * 0.8f + out * 0.05f;
      const std::vector<glm::vec2> strip = {s0, s1, s1 + out * kDoorApproach,
                                            s0 + out * kDoorApproach};
      bool open = true;
      for (const Parcel& other : *parcels) {
        if (&other == &parcel) continue;
        const auto& otherFp = other.wholeFootprint.empty() ? other.footprint : other.wholeFootprint;
        if (otherFp.size() >= 3 && PolygonsOverlap(strip, otherFp)) {
          open = false;
          break;
        }
      }
      if (!open) continue;
      best = static_cast<int>(e);
      bestLen = len;
    }
    if (best < 0) return false;
    parcel.frontageEdge = best;
    return true;
  };
  for (Parcel& parcel : *parcels) {
    const DiscSplit split = SplitAtDisc(parcel.footprint, r, /*chord=*/true);
    float outsideArea = 0.0f;
    std::vector<std::vector<glm::vec2>> plain;  // The outside pieces worth a building.
    for (const auto& piece : split.outside) {
      outsideArea += PolygonArea(piece);
      if (ConvexMinWidth(piece) >= kMinPieceWidth) plain.push_back(piece);
    }
    if (outsideArea < kMinPlainArea) {
      parcel.noDoor = !doorOnDisc(parcel) && !relocateDoor(parcel);
      continue;
    }
    if (split.inside.size() < 3 || PolygonArea(split.inside) < kMinDetailArea ||
        ConvexMinWidth(split.inside) < kMinDetailWidth) {
      parcel.detailed = false;
      parcel.plainPieces = {parcel.footprint};
      continue;
    }
    const std::vector<glm::vec2>& whole = parcel.footprint;
    const size_t n = whole.size();
    const glm::vec2 fa = whole[static_cast<size_t>(parcel.frontageEdge) % n];
    const glm::vec2 fb = whole[(static_cast<size_t>(parcel.frontageEdge) + 1) % n];
    const glm::vec2 fd = glm::normalize(fb - fa);
    const auto onFrontLine = [&](glm::vec2 p) {
      const glm::vec2 d = p - fa;
      return std::fabs(d.x * fd.y - d.y * fd.x) < 1e-3f;
    };
    std::vector<glm::vec2> inside = split.inside;
    if (PolygonSignedArea(inside) < 0.0f) std::reverse(inside.begin(), inside.end());
    const size_t m = inside.size();
    int boundary = -1, frontage = -1, longest = -1;
    float longestLen = 0.0f;
    for (size_t e = 0; e < m; ++e) {
      const glm::vec2 a = inside[e], b = inside[(e + 1) % m];
      const float len = glm::distance(a, b);
      if (split.hasChord && std::fabs(glm::dot(split.chordN, a) - split.chordD) < 1e-3f &&
          std::fabs(glm::dot(split.chordN, b) - split.chordD) < 1e-3f) {
        boundary = static_cast<int>(e);
        continue;
      }
      if (len > 0.3f && onFrontLine(a) && onFrontLine(b)) frontage = static_cast<int>(e);
      if (len > longestLen) {
        longestLen = len;
        longest = static_cast<int>(e);
      }
    }
    // The street frontage lies wholly past the circle: front onto the
    // longest remaining (non-cut) wall instead; relocateDoor below then
    // picks the wall that gets the doorway.
    const bool frontageLost = frontage < 0;
    if (frontageLost) frontage = std::max(longest, 0);
    parcel.wholeFootprint = parcel.footprint;
    parcel.footprint = std::move(inside);
    parcel.frontageEdge = frontage;
    parcel.boundaryEdge = boundary;
    parcel.plainPieces = std::move(plain);  // A thin wedge past the cut is left open.
    parcel.noDoor = (frontageLost || !doorOnDisc(parcel)) && !relocateDoor(parcel);
  }
}

constexpr float kWallThickness = 0.3f;  // Thin walls of hollow buildings.

// The stretch [lo, hi] of footprint edge `e` (distances from fp[e]) where a
// kWallThickness-deep wall rectangle stays inside the convex, CCW footprint.
// At an acute corner a rectangle running all the way to the corner would
// stick out through the neighbouring wall's face. `loEdge` / `hiEdge` (-1 when
// that end is untrimmed) name the edge it would have stuck out through.
struct WallSpan {
  float lo, hi;
  int loEdge = -1, hiEdge = -1;
};
WallSpan WallSpanOf(const std::vector<glm::vec2>& fp, size_t e) {
  constexpr float kMinTrim = 0.01f;  // Near-right corners keep the full wall.
  const size_t n = fp.size();
  const float len = glm::distance(fp[e], fp[(e + 1) % n]);
  const glm::vec2 d = (fp[(e + 1) % n] - fp[e]) / len;
  const glm::vec2 inner = fp[e] + glm::vec2(-d.y, d.x) * kWallThickness;
  WallSpan span{0.0f, len};
  float lo = kMinTrim, hi = len - kMinTrim;
  for (size_t g = 0; g < n; ++g) {
    if (g == e) continue;
    const glm::vec2 gd = glm::normalize(fp[(g + 1) % n] - fp[g]);
    const glm::vec2 gin(-gd.y, gd.x);
    const float k = glm::dot(gin, d);
    if (std::fabs(k) < 1e-4f) continue;
    const float s = -glm::dot(gin, inner - fp[g]) / k;  // Inner face meets edge g.
    if (k > 0.0f && s > lo) {
      lo = span.lo = s;
      span.loEdge = static_cast<int>(g);
    } else if (k < 0.0f && s < hi) {
      hi = span.hi = s;
      span.hiEdge = static_cast<int>(g);
    }
  }
  return span;
}

// The corners the trimmed wall rectangles leave open: the footprint beyond the
// ends of both walls meeting there, one convex polygon per corner. Not split
// into triangles: the navmesh pads footprints outwards, and slivers spike.
std::vector<std::vector<glm::vec2>> CornerFills(const std::vector<glm::vec2>& fp) {
  const size_t n = fp.size();
  std::vector<WallSpan> spans;
  for (size_t e = 0; e < n; ++e) spans.push_back(WallSpanOf(fp, e));
  // The part of `poly` past the trimmed end of wall `e`.
  const auto past = [&](const std::vector<glm::vec2>& poly, size_t e, bool atLo) {
    const glm::vec2 d = glm::normalize(fp[(e + 1) % n] - fp[e]);
    const float u = glm::dot(d, fp[e]) + (atLo ? spans[e].lo : spans[e].hi);
    return atLo ? KeepSide(poly, -d, -u) : KeepSide(poly, d, u);
  };
  std::vector<std::vector<glm::vec2>> fills;
  std::vector<std::pair<size_t, size_t>> done;
  for (size_t e = 0; e < n; ++e) {
    if (spans[e].lo >= spans[e].hi) continue;  // No wall here to close up to.
    for (const bool atLo : {true, false}) {
      const int g = atLo ? spans[e].loEdge : spans[e].hiEdge;
      if (g < 0) continue;
      const size_t other = static_cast<size_t>(g);
      const std::pair<size_t, size_t> key = std::minmax(e, other);
      if (std::find(done.begin(), done.end(), key) != done.end()) continue;
      done.push_back(key);
      std::vector<glm::vec2> corner = past(fp, e, atLo);
      if (spans[other].lo < spans[other].hi) {
        if (spans[other].loEdge == static_cast<int>(e)) corner = past(corner, other, true);
        if (spans[other].hiEdge == static_cast<int>(e)) corner = past(corner, other, false);
      }
      SimplifyPolygon(&corner);
      fills.push_back(std::move(corner));
    }
  }
  return fills;
}

// Hollow building (issue #157): one thin wall Obstacle per footprint edge,
// the frontage wall split around a doorway (like SplitRun's alleys) with the
// lintel as a wall piece starting at kDoorHeight, plus a roof slab over the
// whole footprint (Building::obstacle). Multi-storey buildings (roadmap
// 5.4/5.5) get every upper floor as convex WalkSurfaces at the storey's
// height over the interior (the footprint inset by the wall and a figure's
// clearance), a ceiling slab Obstacle under each (sight occluder and visual
// soffit over the ring the walkable floor leaves at the walls), and one
// straight stair: a steep flight WalkSurface per storey gap, all stacked in
// one stairwell against an interior wall, each floor above the ground one
// notched around the stairwell and decomposed back into convex pieces
// (DecomposeToConvex) linked as neighbours.
//
// Roof access (issue #160, roadmap 5.6/5.7): a multi-storey building also
// gets one more flight from its top floor through a hatch in the roof slab
// onto a walkable roof -- the slab is then emitted in pieces around the
// hatch, the roof is walkable up to the interior inset (never the parapet
// rim), and the hatch is either open or roofed by a 3-walled bulkhead with a
// cap, its doorway at the high end of the climb. The flight either continues
// the main stairwell (anchored) or stands on another interior wall (free, a
// per-seed draw), which notches the top floor around its own well too.
//
// False (nothing emitted) when the frontage is too short for a doorway, the
// footprint is not usable, or no wall is long enough for the stair.
bool EmitHollowBuilding(Scene* scene, const Parcel& parcel, const std::vector<Parcel>& parcels,
                        float height, int index, const GroundY& groundY, bool halfClosed,
                        bool rearOpen, const RoofAccessDraw& roofDraw, Building* b) {
  constexpr float kRoofThickness = 0.3f;
  constexpr float kCeilingThickness = 0.5f;  // Slab under an upper floor (the walk surface's 0.45 sits inside it).
  constexpr float kCeilingGap = 0.01f;       // Ceiling top just under the walkable floor: no coplanar faces.
  constexpr float kFloorInset = 0.25f;       // Walkable floor edge back from the wall's inner face.
  constexpr float kEndMargin = 0.8f;  // Wall left either side of the door.
  constexpr float kStairWidth = 1.0f;
  constexpr float kStairEndMargin = 0.4f;    // Flight ends clear of the interior's corners.
  constexpr float kStairMinSlope = 0.75f;    // Gentlest flight (rise over run) when the wall allows.
  constexpr float kStairMaxSlope = 1.1f;     // Steepest; still under kMaxWalkSlope.
  constexpr float kStairPassage = 2.0f * constants::kAgentRadius + 0.6f;  // Floor left beside the flight.
  constexpr float kStairAreaPer = 100.0f;    // Footprint area (m^2) per stair of a very large building.
  constexpr int kMaxStairs = 4;
  constexpr float kRoofWalkLift = 0.05f;   // Roof walk pieces float over the slab (cf. zipline slabs).
  constexpr float kRoofExitRoom = 0.8f;    // Clear roof wanted beyond a free flight's head.
  constexpr float kBulkheadWall = 0.25f;   // Bulkhead wall thickness (issue #160).
  constexpr float kBulkheadHeadroom = 2.05f;  // Cap underside over the roof walk level.
  constexpr float kBulkheadCap = 0.2f;     // Cap slab thickness.
  std::vector<glm::vec2> fp = parcel.footprint;
  if (fp.size() < 3 || PolygonArea(fp) < kMinBuildingArea) return false;
  if (PolygonSignedArea(fp) < 0.0f) return false;  // Parcels are CCW; don't guess.
  const size_t n = fp.size();
  const size_t door = static_cast<size_t>(parcel.frontageEdge) % n;
  const float doorEdgeLen = glm::distance(fp[door], fp[(door + 1) % n]);
  // Same per-kind doorway as the solid buildings' painted entrance
  // (warehouse loading bays stay wide), narrowed to fit short frontages.
  const DoorSpec spec = DoorSpecFor(b->kind);
  const float doorWidth = std::min(spec.width, doorEdgeLen - 2.0f * kEndMargin);
  if (doorWidth < 0.9f) return false;
  float doorHeight = std::min(spec.height, b->groundFloorHeight - 0.15f);
  if (doorHeight < constants::kUnitHeight) return false;
  // A half-shuttered warehouse bay: the roll-up door sits half down, still
  // passable (never below head height). The lintel comes down with it, flush
  // with the facade — no recessed shutter panel (wall setbacks are out, like
  // the office top-floor ones).
  const bool shuttered = halfClosed && b->kind == BuildingKind::Commercial;
  if (shuttered) doorHeight = std::max(constants::kUnitHeight, 0.5f * doorHeight);
  for (size_t e = 0; e < n; ++e) {
    if (glm::distance(fp[e], fp[(e + 1) % n]) < 1e-3f) return false;
  }
  // The doorway must lie in the wall, not in a solid sharp corner.
  const WallSpan doorSpan = WallSpanOf(fp, door);
  if (0.5f * (doorEdgeLen - doorWidth) < doorSpan.lo ||
      0.5f * (doorEdgeLen + doorWidth) > doorSpan.hi) {
    return false;
  }

  // Frame along footprint edge e: P(u, v) = fp[e] + d * u + in * v, `in` the
  // inward normal (left of a CCW edge).
  const auto frame = [&](size_t e, glm::vec2* d, glm::vec2* in) {
    *d = glm::normalize(fp[(e + 1) % n] - fp[e]);
    *in = glm::vec2(-d->y, d->x);
  };

  // Stair plan for multi-storey buildings: the interior wall (never the
  // frontage) whose length allows the gentlest flight for the tallest storey,
  // with the flight centered along it and room beside it to walk past.
  const int storeys = static_cast<int>(b->floors.size());
  const std::vector<glm::vec2> interior = InsetConvexPolygon(fp, kWallThickness + kFloorInset);
  int stairEdge = -1;
  float stairU0 = 0.0f, stairU1 = 0.0f, stairV = 0.0f;
  if (storeys >= 2) {
    if (interior.size() != n) return false;
    float maxRise = 0.0f;
    for (int f = 0; f + 1 < storeys; ++f) {
      maxRise = std::max(maxRise, b->floors[f + 1].y0 - b->floors[f].y0);
    }
    float bestRun = 0.0f;
    for (size_t e = 0; e < n; ++e) {
      if (e == door) continue;
      glm::vec2 d, in;
      frame(e, &d, &in);
      const float uA = glm::dot(interior[e] - fp[e], d);
      const float uB = glm::dot(interior[(e + 1) % n] - fp[e], d);
      const float v = glm::dot(interior[e] - fp[e], in);
      const float avail = uB - uA - 2.0f * kStairEndMargin;
      float run = std::min(maxRise / kStairMinSlope, avail);
      if (run < maxRise / kStairMaxSlope) continue;
      const float u0 = 0.5f * (uA + uB) - 0.5f * run, u1 = u0 + run;
      const auto at = [&](float u, float depth) { return fp[e] + d * u + in * depth; };
      bool fits = true;
      for (const glm::vec2& q : {at(u0, v), at(u1, v), at(u1, v + kStairWidth),
                                 at(u0, v + kStairWidth), at(u0, v + kStairWidth + kStairPassage),
                                 at(u1, v + kStairWidth + kStairPassage)}) {
        fits &= PointInConvexPolygon(q, interior, 1e-3f);
      }
      if (!fits || run <= bestRun) continue;
      bestRun = run;
      stairEdge = static_cast<int>(e);
      stairU0 = u0;
      stairU1 = u1;
      stairV = v;
    }
    if (stairEdge < 0) return false;
  }

  // Extra stairs for very large buildings (deterministic, no draws): one more
  // per kStairAreaPer of footprint (up to kMaxStairs in all), each on its own
  // interior wall, chosen greedily to be as far from the stairs already
  // placed as the walls allow. Small and medium buildings are unchanged.
  struct StairPlan {
    size_t edge;
    float u0, u1, v;
  };
  std::vector<StairPlan> extraPlans;
  if (storeys >= 2) {
    const int wanted = std::min(kMaxStairs, static_cast<int>(PolygonArea(fp) / kStairAreaPer));
    float maxRise = 0.0f;
    for (int f = 0; f + 1 < storeys; ++f) {
      maxRise = std::max(maxRise, b->floors[f + 1].y0 - b->floors[f].y0);
    }
    const auto centreOf = [&](size_t e, float u0, float u1, float v) {
      glm::vec2 d, in;
      frame(e, &d, &in);
      return fp[e] + d * (0.5f * (u0 + u1)) + in * (v + 0.5f * kStairWidth);
    };
    std::vector<glm::vec2> placed = {
        centreOf(static_cast<size_t>(stairEdge), stairU0, stairU1, stairV)};
    // The well plus its walking room, padded: a new stair never crowds one
    // already placed (matters at corners where two walls' stairs meet).
    const auto zoneOf = [&](size_t e, float u0, float u1, float v) {
      glm::vec2 d, in;
      frame(e, &d, &in);
      const auto at = [&](float u, float depth) { return fp[e] + d * u + in * depth; };
      return std::vector<glm::vec2>{at(u0 - 0.3f, v - 0.3f), at(u1 + 0.3f, v - 0.3f),
                                    at(u1 + 0.3f, v + kStairWidth + kStairPassage + 0.3f),
                                    at(u0 - 0.3f, v + kStairWidth + kStairPassage + 0.3f)};
    };
    std::vector<std::vector<glm::vec2>> zones = {
        zoneOf(static_cast<size_t>(stairEdge), stairU0, stairU1, stairV)};
    while (static_cast<int>(placed.size()) < wanted) {
      float bestSep = 0.0f;
      StairPlan best{};
      bool found = false;
      for (size_t e = 0; e < n; ++e) {
        if (e == door || static_cast<int>(e) == stairEdge) continue;
        bool used = false;
        for (const StairPlan& x : extraPlans) used |= x.edge == e;
        if (used) continue;
        glm::vec2 d, in;
        frame(e, &d, &in);
        const float uA = glm::dot(interior[e] - fp[e], d);
        const float uB = glm::dot(interior[(e + 1) % n] - fp[e], d);
        const float v = glm::dot(interior[e] - fp[e], in);
        const float avail = uB - uA - 2.0f * kStairEndMargin;
        const float run = std::min(maxRise / kStairMinSlope, avail);
        if (run < maxRise / kStairMaxSlope) continue;
        const float u0 = 0.5f * (uA + uB) - 0.5f * run, u1 = u0 + run;
        const auto at = [&](float u, float depth) { return fp[e] + d * u + in * depth; };
        bool fits = true;
        for (const glm::vec2& q : {at(u0, v), at(u1, v), at(u1, v + kStairWidth),
                                   at(u0, v + kStairWidth), at(u0, v + kStairWidth + kStairPassage),
                                   at(u1, v + kStairWidth + kStairPassage)}) {
          fits &= PointInConvexPolygon(q, interior, 1e-3f);
        }
        if (!fits) continue;
        const std::vector<glm::vec2> zone = zoneOf(e, u0, u1, v);
        bool crowded = false;
        for (const std::vector<glm::vec2>& other : zones) crowded |= PolygonsOverlap(zone, other);
        if (crowded) continue;
        const glm::vec2 c = centreOf(e, u0, u1, v);
        float sep = 1e9f;
        for (const glm::vec2& p : placed) sep = std::min(sep, glm::distance(c, p));
        if (sep > bestSep) {
          bestSep = sep;
          best = {e, u0, u1, v};
          found = true;
        }
      }
      if (!found) break;
      extraPlans.push_back(best);
      placed.push_back(centreOf(best.edge, best.u0, best.u1, best.v));
      zones.push_back(zoneOf(best.edge, best.u0, best.u1, best.v));
    }
  }

  // Rear doorway (50/50 via `rearOpen`): the longest edge facing away from the
  // frontage with open ground behind it (back-to-back parcels share walls),
  // never the stair wall.
  constexpr float kRearDoorWidth = 1.2f, kRearDoorHeight = 2.2f;
  int rearEdge = -1;
  float rearScore = 0.0f;
  if (rearOpen) {
    const glm::vec2 fd = glm::normalize(fp[(door + 1) % n] - fp[door]);
    const glm::vec2 frontOut(fd.y, -fd.x);
    for (size_t e = 0; e < n; ++e) {
      if (e == door || static_cast<int>(e) == stairEdge) continue;
      bool extraWall = false;
      for (const StairPlan& x : extraPlans) extraWall |= x.edge == e;
      if (extraWall) continue;
      if (static_cast<int>(e) == parcel.boundaryEdge) continue;  // Against the plain piece.
      const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
      const float len = glm::distance(a, q);
      if (len < kRearDoorWidth + 2.0f * kEndMargin) continue;
      const WallSpan span = WallSpanOf(fp, e);
      if (0.5f * (len - kRearDoorWidth) < span.lo || 0.5f * (len + kRearDoorWidth) > span.hi) {
        continue;
      }
      const glm::vec2 d = (q - a) / len;
      const glm::vec2 out(d.y, -d.x);
      const float facing = -glm::dot(out, frontOut);
      if (facing < 0.3f) continue;
      const glm::vec2 s0 = a + d * kEndMargin + out * 0.05f;
      const glm::vec2 s1 = q - d * kEndMargin + out * 0.05f;
      const std::vector<glm::vec2> strip = {s0, s1, s1 + out * 0.8f, s0 + out * 0.8f};
      bool open = true;
      for (const Parcel& other : parcels) {
        if (&other == &parcel) continue;
        if (PolygonsOverlap(strip, other.footprint)) {
          open = false;
          break;
        }
      }
      if (open && facing * len > rearScore) {
        rearScore = facing * len;
        rearEdge = static_cast<int>(e);
      }
    }
  }
  constexpr float kMinPiece = 0.01f;
  const auto addWall = [&](size_t e, float u0, float u1, float lift, float h) {
    const WallSpan span = WallSpanOf(fp, e);
    u0 = std::max(u0, span.lo);
    u1 = std::min(u1, span.hi);
    if (u1 - u0 < kMinPiece) return;
    const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
    const glm::vec2 d = glm::normalize(q - a);
    const glm::vec2 in(-d.y, d.x);
    const glm::vec2 p0 = a + d * u0, p1 = a + d * u1;
    const int piece = AddPolygonBuilding(
        scene, {p0, p1, p1 + in * kWallThickness, p0 + in * kWallThickness}, lift, h, index,
        groundY, kMinPiece);
    if (piece >= 0) scene->obstacles[piece].kind = ObstacleKind::Wall;
  };
  for (size_t e = 0; e < n; ++e) {
    const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
    const float len = glm::distance(a, q);
    if (static_cast<int>(e) == rearEdge) {
      const float rearHeight = std::min(kRearDoorHeight, b->groundFloorHeight - 0.15f);
      const float r0 = 0.5f * (len - kRearDoorWidth), r1 = r0 + kRearDoorWidth;
      addWall(e, 0.0f, r0, 0.0f, height);
      addWall(e, r1, len, 0.0f, height);
      addWall(e, r0, r1, rearHeight, height - rearHeight);
      b->rearEdge = rearEdge;
      b->rearU0 = r0;
      b->rearU1 = r1;
      continue;
    }
    if (e != door) {
      addWall(e, 0.0f, len, 0.0f, height);
      continue;
    }
    const float u0 = 0.5f * (len - doorWidth), u1 = u0 + doorWidth;
    addWall(e, 0.0f, u0, 0.0f, height);
    addWall(e, u1, len, 0.0f, height);
    addWall(e, u0, u1, doorHeight, height - doorHeight);  // Lintel.
  }
  // Solid sharp corners, after the walls: the first wall piece of a building
  // must be a rectangle (the renderer reads the wall thickness off it).
  for (std::vector<glm::vec2>& fill : CornerFills(fp)) {
    const int piece = AddPolygonBuilding(scene, std::move(fill), 0.0f, height, index, groundY, 1e-4f);
    if (piece >= 0) scene->obstacles[piece].kind = ObstacleKind::Wall;
  }

  // Upper floors and the stair (roadmap 5.4/5.5).
  b->floorSurfaces.clear();
  b->stairSurfaces.clear();
  b->extraStairs.clear();
  b->roofSurfaces.clear();
  b->roofStair = -1;
  b->roofStairEdge = -1;
  b->roofU0 = b->roofU1 = 0.0f;
  b->roofBulkhead = false;
  b->stairEdge = stairEdge;
  b->stairU0 = stairU0;
  b->stairU1 = stairU1;
  // Roof slab pieces around the hatch (issue #160); empty keeps the one-piece
  // slab over the whole footprint.
  std::vector<std::vector<glm::vec2>> roofSlabPieces;
  if (storeys >= 2) {
    glm::vec2 d, in;
    frame(static_cast<size_t>(stairEdge), &d, &in);
    const size_t se = static_cast<size_t>(stairEdge);
    const auto at = [&](float u, float depth) { return fp[se] + d * u + in * depth; };
    // The stairwell's four corners (shared, bit for bit, by the notched
    // floors and the flights, so the navmesh sees full seams).
    const glm::vec2 wellLo0 = at(stairU0, stairV), wellLo1 = at(stairU0, stairV + kStairWidth);
    const glm::vec2 wellHi0 = at(stairU1, stairV), wellHi1 = at(stairU1, stairV + kStairWidth);
    // Appends the four corners of a well notch cut out of footprint edge
    // `edge`: from the polygon's edge (at `edgeDepth` from the footprint
    // line) in to `innerDepth`, spanning u0..u1 along it. The corners are the
    // same `fp[edge] + d*u + in*v` values the flights use, bit for bit, so
    // the navmesh sees full seams.
    const auto wellNotch = [&](std::vector<glm::vec2>* out, size_t edge, float edgeDepth,
                               float u0, float u1, float innerDepth) {
      glm::vec2 ed, ein;
      frame(edge, &ed, &ein);
      const auto p = [&](float u, float v) { return fp[edge] + ed * u + ein * v; };
      out->push_back(p(u0, edgeDepth));
      out->push_back(p(u0, innerDepth));
      out->push_back(p(u1, innerDepth));
      out->push_back(p(u1, edgeDepth));
    };
    // `polygon` with the stairwell notched out of edge `se` (the notch runs
    // from the polygon's edge in to the stairwell's inner side).
    // `atFootprint`: the polygon is the footprint itself (notches start on
    // its line) rather than the interior inset (they start at each well's v).
    const auto notched = [&](const std::vector<glm::vec2>& polygon, bool atFootprint) {
      std::vector<glm::vec2> out;
      for (size_t i = 0; i < n; ++i) {
        out.push_back(polygon[i]);
        if (i == se) {
          wellNotch(&out, se, atFootprint ? 0.0f : stairV, stairU0, stairU1, stairV + kStairWidth);
        }
        for (const StairPlan& x : extraPlans) {
          if (x.edge == i) {
            wellNotch(&out, i, atFootprint ? 0.0f : x.v, x.u0, x.u1, x.v + kStairWidth);
          }
        }
      }
      return out;
    };
    // Counter-clockwise from above, as every WalkSurface consumer expects.
    const auto pushSurface = [&](std::vector<glm::vec3> vertices, bool connectsToGround,
                                 bool stair) {
      float area = 0.0f;
      for (size_t i = 0; i < vertices.size(); ++i) {
        const glm::vec3& p = vertices[i];
        const glm::vec3& q = vertices[(i + 1) % vertices.size()];
        area += p.x * q.z - q.x * p.z;
      }
      if (area < 0.0f) std::reverse(vertices.begin(), vertices.end());
      WalkSurface surface;
      surface.vertices = std::move(vertices);
      surface.connectsToGround = connectsToGround;
      surface.stair = stair;
      surface.building = index;
      scene->walkSurfaces.push_back(std::move(surface));
      return static_cast<int>(scene->walkSurfaces.size()) - 1;
    };
    const auto link = [&](int a, int q) {
      scene->walkSurfaces[a].neighbors.push_back(q);
      scene->walkSurfaces[q].neighbors.push_back(a);
    };
    // Surface among `pieces` holding both corners (the one owning that notch edge).
    const auto pieceWithEdge = [&](const std::vector<int>& pieces, glm::vec2 p, glm::vec2 q) {
      for (int piece : pieces) {
        int hits = 0;
        for (const glm::vec3& v : scene->walkSurfaces[piece].vertices) {
          hits += glm::distance(glm::vec2(v.x, v.z), p) < 1e-4f;
          hits += glm::distance(glm::vec2(v.x, v.z), q) < 1e-4f;
        }
        if (hits == 2) return piece;
      }
      return -1;
    };
    std::vector<std::vector<int>> floorPieces(storeys);  // Per storey (ground: none).
    const ConvexDecomposition floorPlan = DecomposeToConvex(notched(interior, false));
    const ConvexDecomposition ceilingPlan = DecomposeToConvex(notched(fp, true));

    // --- Roof access plan (issue #160), settled before the floors are laid
    // so a free-standing roof flight can notch the top floor around its own
    // well. The flight climbs from the top floor (low end at roofU0) through
    // the hatch onto the roof (head at roofU1) along footprint edge roofEdge.
    const float roofWalkY = b->baseY + height + kRoofWalkLift;
    const float roofRise = roofWalkY - b->floors.back().y0;
    const float wallMargin = roofDraw.bulkhead ? kBulkheadWall : 0.0f;
    int roofEdge = -1;
    float roofU0 = 0.0f, roofU1 = 0.0f, roofV = 0.0f;
    bool roofFree = false;
    // Walkable roof pieces around the hatch ([behind it, left of it (maybe),
    // the exit at the flight's head]) and the exit's index among them.
    std::vector<std::vector<glm::vec2>> roofWalkPieces;
    int roofExit = -1;
    if (roofDraw.enabled) {
      const std::vector<glm::vec2> mainWell = {wellLo0, wellLo1, wellHi1, wellHi0};
      // A free flight on wall `e`, biased toward the wall's start so the roof
      // beyond its head keeps kRoofExitRoom of clear exit, with walking room
      // past the hatch and (for a bulkhead) its wall strips inside the roof.
      const auto planFree = [&](size_t e, float* u0, float* u1, float* v) {
        if (e == door || static_cast<int>(e) == stairEdge) return false;
        for (const StairPlan& x : extraPlans) {
          if (x.edge == e) return false;
        }
        glm::vec2 ed, ein;
        frame(e, &ed, &ein);
        const float uA = glm::dot(interior[e] - fp[e], ed);
        const float uB = glm::dot(interior[(e + 1) % n] - fp[e], ed);
        const float depth = glm::dot(interior[e] - fp[e], ein);
        const float avail = uB - uA - 2.0f * kStairEndMargin - kRoofExitRoom - wallMargin;
        const float run = std::min(roofRise / kStairMinSlope, avail);
        if (run < roofRise / kStairMaxSlope) return false;
        *u0 = uA + kStairEndMargin + wallMargin;
        *u1 = *u0 + run;
        *v = depth;
        const auto p = [&](float u, float dv) { return fp[e] + ed * u + ein * dv; };
        const float inner = *v + kStairWidth + wallMargin + kStairPassage;
        bool fits = true;
        for (const glm::vec2& q : {p(*u0 - wallMargin, *v), p(*u1 + kRoofExitRoom, *v),
                                   p(*u1 + kRoofExitRoom, inner), p(*u0 - wallMargin, inner)}) {
          fits &= PointInConvexPolygon(q, interior, 1e-3f);
        }
        if (!fits) return false;
        // The top floor is notched around this well and the main stairwell
        // both; the two must stay apart.
        const std::vector<glm::vec2> hole = {p(*u0 - 0.1f, *v - 0.1f), p(*u1 + 0.1f, *v - 0.1f),
                                             p(*u1 + 0.1f, *v + kStairWidth + 0.1f),
                                             p(*u0 - 0.1f, *v + kStairWidth + 0.1f)};
        if (PolygonsOverlap(hole, mainWell)) return false;
        for (const StairPlan& x : extraPlans) {
          glm::vec2 xd, xin;
          frame(x.edge, &xd, &xin);
          const auto xp = [&](float u, float dv) { return fp[x.edge] + xd * u + xin * dv; };
          const std::vector<glm::vec2> xwell = {xp(x.u0, x.v), xp(x.u1, x.v),
                                                xp(x.u1, x.v + kStairWidth),
                                                xp(x.u0, x.v + kStairWidth)};
          if (PolygonsOverlap(hole, xwell)) return false;
        }
        return true;
      };
      std::vector<std::array<float, 4>> candidates;  // (edge, u0, u1, v).
      for (size_t e = 0; e < n; ++e) {
        float u0 = 0.0f, u1 = 0.0f, v = 0.0f;
        if (planFree(e, &u0, &u1, &v)) candidates.push_back({static_cast<float>(e), u0, u1, v});
      }
      // Anchored: one more flight stacked in the main well, so its run must
      // still climb the top storey plus the slab within the stair slope.
      const bool anchoredOk = roofRise <= (stairU1 - stairU0) * kStairMaxSlope + 1e-3f;
      const auto choose = [&](bool anchored) {
        if (anchored) {
          roofEdge = stairEdge;
          roofU0 = stairU0;
          roofU1 = stairU1;
          roofV = stairV;
          roofFree = false;
        } else {
          const auto& pick = candidates[std::min(
              candidates.size() - 1, static_cast<size_t>(roofDraw.edgePick * candidates.size()))];
          roofEdge = static_cast<int>(pick[0]);
          roofU0 = pick[1];
          roofU1 = pick[2];
          roofV = pick[3];
          roofFree = true;
        }
      };
      if (roofDraw.preferFree && !candidates.empty()) choose(false);
      else if (anchoredOk) choose(true);
      else if (!candidates.empty()) choose(false);

      // The walkable roof around the hatch, cut from the interior inset (the
      // perimeter ring under the parapet is never walkable): the hatch hole
      // spans the flight's well plus, under a bulkhead, the wall strips
      // behind its foot and along its inner side. Every seam corner is
      // welded to its exact value so flight <-> roof and piece <-> piece
      // crossings are full funnel seams.
      if (roofEdge >= 0) {
        glm::vec2 rd, rin;
        frame(static_cast<size_t>(roofEdge), &rd, &rin);
        const auto rat = [&](float u, float v) { return fp[roofEdge] + rd * u + rin * v; };
        const float holeU0 = roofU0 - wallMargin;
        const float holeV1 = roofV + kStairWidth + wallMargin;
        const float cu = glm::dot(rd, fp[static_cast<size_t>(roofEdge)]);
        const float cv = glm::dot(rin, fp[static_cast<size_t>(roofEdge)]);
        const glm::vec2 seamL = rat(holeU0, holeV1);
        const glm::vec2 seamR = rat(roofU1, holeV1);
        const glm::vec2 exit0 = rat(roofU1, roofV);
        const glm::vec2 exit1 = rat(roofU1, roofV + kStairWidth);
        const auto weld = [](std::vector<glm::vec2>* piece, glm::vec2 q) {
          for (glm::vec2& p : *piece) {
            if (glm::distance(p, q) < 1e-3f) {
              p = q;
              return;
            }
          }
          for (size_t i = 0; i < piece->size(); ++i) {
            const glm::vec2 a = (*piece)[i], c = (*piece)[(i + 1) % piece->size()];
            const float len = glm::distance(a, c);
            if (len < 1e-4f) continue;
            const float t = glm::dot(q - a, (c - a) / len);
            if (t < 1e-3f || t > len - 1e-3f) continue;
            if (glm::distance(a + (c - a) * (t / len), q) >= 1e-3f) continue;
            piece->insert(piece->begin() + static_cast<long>(i) + 1, q);
            return;
          }
        };
        std::vector<glm::vec2> behind = KeepSide(
            KeepSide(KeepSide(interior, rd, cu + holeU0), -rd, -(cu + roofU1)), rin, cv + holeV1);
        std::vector<glm::vec2> left = KeepSide(interior, -rd, -(cu + holeU0));
        std::vector<glm::vec2> exit = KeepSide(interior, rd, cu + roofU1);
        for (std::vector<glm::vec2>* piece : {&behind, &left, &exit}) {
          for (const glm::vec2& q : {seamL, seamR, exit0, exit1}) weld(piece, q);
        }
        const auto usable = [](const std::vector<glm::vec2>& piece, float minArea) {
          return piece.size() >= 3 && PolygonArea(piece) >= minArea;
        };
        if (usable(exit, 0.25f) && usable(behind, 0.25f)) {
          roofWalkPieces.push_back(std::move(behind));
          if (usable(left, 0.1f)) roofWalkPieces.push_back(std::move(left));
          roofExit = static_cast<int>(roofWalkPieces.size());
          roofWalkPieces.push_back(std::move(exit));
          // The slab splits around the hatch; the strip between the hatch
          // and the roof edge (over the perimeter wall and the floor inset)
          // stays solid, so the hatch is exactly the flight's well.
          std::vector<glm::vec2> slabOutline;
          for (size_t i = 0; i < n; ++i) {
            slabOutline.push_back(fp[i]);
            if (i == static_cast<size_t>(roofEdge)) {
              wellNotch(&slabOutline, i, 0.0f, roofU0, roofU1, roofV + kStairWidth);
            }
          }
          roofSlabPieces = DecomposeToConvex(slabOutline).pieces;
          roofSlabPieces.push_back(
              {rat(roofU0, 0.0f), rat(roofU1, 0.0f), rat(roofU1, roofV), rat(roofU0, roofV)});
        } else {
          roofEdge = -1;  // No room to step off: the roof stays sealed.
        }
      }
    }

    // The top floor is additionally notched around a free roof flight's well.
    ConvexDecomposition topPlan;
    if (roofEdge >= 0 && roofFree) {
      std::vector<glm::vec2> outline;
      for (size_t i = 0; i < n; ++i) {
        outline.push_back(interior[i]);
        if (i == se) wellNotch(&outline, se, stairV, stairU0, stairU1, stairV + kStairWidth);
        for (const StairPlan& x : extraPlans) {
          if (x.edge == i) wellNotch(&outline, i, x.v, x.u0, x.u1, x.v + kStairWidth);
        }
        if (i == static_cast<size_t>(roofEdge)) {
          wellNotch(&outline, i, roofV, roofU0, roofU1, roofV + kStairWidth);
        }
      }
      topPlan = DecomposeToConvex(outline);
    }
    for (int f = 1; f < storeys; ++f) {
      const bool top = roofEdge >= 0 && roofFree && f + 1 == storeys;
      const ConvexDecomposition& plan = top ? topPlan : floorPlan;
      const float y = b->floors[f].y0;
      const int first = static_cast<int>(scene->walkSurfaces.size());
      for (const std::vector<glm::vec2>& piece : plan.pieces) {
        std::vector<glm::vec3> vertices;
        for (const glm::vec2& p : piece) vertices.emplace_back(p.x, y, p.y);
        floorPieces[f].push_back(pushSurface(std::move(vertices), false, false));
      }
      for (const auto& [p, q] : plan.links) link(first + p, first + q);
      b->floorSurfaces.insert(b->floorSurfaces.end(), floorPieces[f].begin(),
                              floorPieces[f].end());
      for (const std::vector<glm::vec2>& piece : ceilingPlan.pieces) {
        AddPolygonBuilding(scene, piece, y - kCeilingThickness - b->baseY,
                           kCeilingThickness - kCeilingGap, index, groundY, kMinPiece);
      }
    }
    for (int f = 0; f + 1 < storeys; ++f) {
      const float y0 = b->floors[f].y0, y1 = b->floors[f + 1].y0;
      const int flight = pushSurface({{wellLo0.x, y0, wellLo0.y}, {wellHi0.x, y1, wellHi0.y},
                                      {wellHi1.x, y1, wellHi1.y}, {wellLo1.x, y0, wellLo1.y}},
                                     /*connectsToGround=*/f == 0, /*stair=*/true);
      b->stairSurfaces.push_back(flight);
      const int above = pieceWithEdge(floorPieces[f + 1], wellHi0, wellHi1);
      if (above >= 0) link(flight, above);
      if (f > 0) {
        const int below = pieceWithEdge(floorPieces[f], wellLo0, wellLo1);
        if (below >= 0) link(flight, below);
      }
    }

    // Extra stairs: the same stacked flights in each extra well.
    for (const StairPlan& x : extraPlans) {
      glm::vec2 xd, xin;
      frame(x.edge, &xd, &xin);
      const auto xat = [&](float u, float v) { return fp[x.edge] + xd * u + xin * v; };
      const glm::vec2 lo0 = xat(x.u0, x.v), lo1 = xat(x.u0, x.v + kStairWidth);
      const glm::vec2 hi0 = xat(x.u1, x.v), hi1 = xat(x.u1, x.v + kStairWidth);
      Building::ExtraStair extra;
      extra.edge = static_cast<int>(x.edge);
      extra.u0 = x.u0;
      extra.u1 = x.u1;
      for (int f = 0; f + 1 < storeys; ++f) {
        const float y0 = b->floors[f].y0, y1 = b->floors[f + 1].y0;
        const int flight = pushSurface({{lo0.x, y0, lo0.y}, {hi0.x, y1, hi0.y},
                                        {hi1.x, y1, hi1.y}, {lo1.x, y0, lo1.y}},
                                       /*connectsToGround=*/f == 0, /*stair=*/true);
        extra.surfaces.push_back(flight);
        const int above = pieceWithEdge(floorPieces[f + 1], hi0, hi1);
        if (above >= 0) link(flight, above);
        if (f > 0) {
          const int below = pieceWithEdge(floorPieces[f], lo0, lo1);
          if (below >= 0) link(flight, below);
        }
      }
      b->extraStairs.push_back(std::move(extra));
    }

    // --- Roof access emission (issue #160): the flight through the hatch,
    // the walkable roof pieces, and (under a bulkhead draw) the three walls
    // and cap around the hatch, the doorway at the head of the climb.
    if (roofEdge >= 0) {
      glm::vec2 rd, rin;
      frame(static_cast<size_t>(roofEdge), &rd, &rin);
      const auto rat = [&](float u, float v) { return fp[roofEdge] + rd * u + rin * v; };
      const glm::vec2 lo0 = rat(roofU0, roofV), lo1 = rat(roofU0, roofV + kStairWidth);
      const glm::vec2 hi0 = rat(roofU1, roofV), hi1 = rat(roofU1, roofV + kStairWidth);
      const float yLo = b->floors.back().y0;
      const int flight = pushSurface({{lo0.x, yLo, lo0.y}, {hi0.x, roofWalkY, hi0.y},
                                      {hi1.x, roofWalkY, hi1.y}, {lo1.x, yLo, lo1.y}},
                                     /*connectsToGround=*/false, /*stair=*/true);
      b->roofStair = flight;
      b->roofStairEdge = roofEdge;
      b->roofU0 = roofU0;
      b->roofU1 = roofU1;
      b->roofBulkhead = roofDraw.bulkhead;
      const int below = pieceWithEdge(floorPieces[storeys - 1], lo0, lo1);
      if (below >= 0) link(flight, below);
      const int firstRoof = static_cast<int>(scene->walkSurfaces.size());
      for (const std::vector<glm::vec2>& piece : roofWalkPieces) {
        std::vector<glm::vec3> vertices;
        for (const glm::vec2& p : piece) vertices.emplace_back(p.x, roofWalkY, p.y);
        b->roofSurfaces.push_back(pushSurface(std::move(vertices), false, false));
      }
      link(flight, firstRoof + roofExit);
      link(firstRoof, firstRoof + roofExit);                   // Behind <-> exit strip.
      if (roofExit == 2) link(firstRoof, firstRoof + 1);       // Behind <-> left of the hatch.
      if (roofDraw.bulkhead) {
        const float holeU0 = roofU0 - kBulkheadWall;
        const float innerV = roofV + kStairWidth;
        const auto addRoofWall = [&](std::vector<glm::vec2> outline) {
          const int piece = AddPolygonBuilding(scene, std::move(outline), height,
                                               kBulkheadHeadroom + kRoofWalkLift, index, groundY,
                                               kMinPiece);
          if (piece >= 0) scene->obstacles[piece].kind = ObstacleKind::Wall;
        };
        // Outer side (over the slab strip at the roof edge), inner side (just
        // past the hatch) and the back over the flight's foot; all stand on
        // the slab. The u1 end stays open.
        addRoofWall({rat(holeU0, roofV - kBulkheadWall), rat(roofU1, roofV - kBulkheadWall),
                     rat(roofU1, roofV), rat(holeU0, roofV)});
        addRoofWall({rat(holeU0, innerV), rat(roofU1, innerV),
                     rat(roofU1, innerV + kBulkheadWall), rat(holeU0, innerV + kBulkheadWall)});
        addRoofWall({rat(holeU0, roofV - kBulkheadWall), rat(holeU0, innerV + kBulkheadWall),
                     rat(roofU0, innerV + kBulkheadWall), rat(roofU0, roofV - kBulkheadWall)});
        // The cap rides the three walls as a massing detail, like the roof
        // furniture: the support solver carries obstacles only through
        // column stacks from the ground, which the free-standing bulkhead
        // walls are not part of, while massing rests on whatever it touches.
        MassingDetail cap;
        cap.kind = MassingDetail::Kind::Bulkhead;
        cap.footprint = {rat(holeU0, roofV - kBulkheadWall), rat(roofU1, roofV - kBulkheadWall),
                         rat(roofU1, innerV + kBulkheadWall), rat(holeU0, innerV + kBulkheadWall)};
        if (PolygonSignedArea(cap.footprint) < 0.0f) {
          std::reverse(cap.footprint.begin(), cap.footprint.end());
        }
        glm::vec2 capCenter(0.0f);
        for (const glm::vec2& p : cap.footprint) capCenter += p;
        capCenter /= static_cast<float>(cap.footprint.size());
        cap.y0 = groundY(capCenter.x, capCenter.y) + height + kBulkheadHeadroom + kRoofWalkLift;
        cap.y1 = cap.y0 + kBulkheadCap;
        cap.building = index;
        scene->massing.push_back(std::move(cap));
      }
    }
  }
  b->enterable = true;
  b->doorWidth = doorWidth;
  b->doorHeight = doorHeight;
  b->footprint = fp;
  if (!roofSlabPieces.empty()) {
    // Roof access: the slab goes up in pieces around the hatch. `obstacle`
    // names the first piece; Building::footprint keeps the whole outline.
    b->obstacle = -1;
    for (std::vector<glm::vec2>& piece : roofSlabPieces) {
      const int idx = AddPolygonBuilding(scene, std::move(piece), height - kRoofThickness,
                                         kRoofThickness, index, groundY, kMinPiece);
      if (b->obstacle < 0) b->obstacle = idx;
    }
    return b->obstacle >= 0;
  }
  b->obstacle = AddPolygonBuilding(scene, fp, height - kRoofThickness, kRoofThickness, index,
                                   groundY);
  return b->obstacle >= 0;
}

// Sidewalk rings, then one Building per parcel: a single prism over the
// whole footprint (tagged with the Building index), or thin walls and a
// roof slab for an enterable one.
void EmitBuildings(Scene* scene, const CityPlan& city, const std::vector<Parcel>& parcels,
                   std::vector<Building> buildings, const MapGeneratorConfig& c,
                   const GroundY& groundY, uint32_t seed) {
  Rng enterRng(seed ^ kEnterableStream);
  Rng roofRng(seed ^ kRoofStream);
  const float radius = scene->mapRadius;
  // One sidewalk slab over convex `poly`, on its block's tier.
  const auto emitSidewalk = [&](const std::vector<glm::vec2>& poly) {
    RoadSurface sidewalk;
    if (city.terrain.enabled) {
      // One plane per strip, probed inside it: a block never straddles a
      // level or a ramp, so the strip lies on one tier top. A ring vertex
      // exactly on a ramp corridor's edge then takes the tier's height,
      // not the ramp's below, and the strip stays flat beside the
      // corridor's cliff instead of twisting down into it.
      const auto ground = [&](glm::vec2 q) {
        return StreetGroundAt(city, c, -1, q) + kSidewalkHeight;  // On the roof over a bore.
      };
      if (!PlanarPatch(poly, ground, &sidewalk)) return;
    } else {
      for (const glm::vec2& p : poly) {
        sidewalk.vertices.emplace_back(p.x, groundY(p.x, p.y) + kSidewalkHeight, p.y);
      }
    }
    scene->sidewalkSurfaces.push_back(std::move(sidewalk));
  };
  for (const UrbanBlock& block : city.blocks) {
    // Sidewalk ring only: the parcel interior stays at grade. Each block
    // edge owns the convex strip of the block within `sidewalkWidth` of it;
    // strips overlap coplanar at the corners. On a round map the ring stops
    // at the circle; past it the block is one flat no-detail apron.
    const std::vector<glm::vec2>& outline = block.vertices;
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : outline) centroid += p;
    centroid /= static_cast<float>(outline.size());
    for (size_t e = 0; e < outline.size(); ++e) {
      const glm::vec2 a = outline[e], b = outline[(e + 1) % outline.size()];
      if (glm::length(b - a) < 1e-4f) continue;
      glm::vec2 inward = glm::normalize(glm::vec2(-(b - a).y, (b - a).x));
      if (glm::dot(inward, centroid - a) < 0.0f) inward = -inward;
      const std::vector<glm::vec2> strip =
          KeepSide(outline, -inward, -(glm::dot(inward, a) + c.sidewalkWidth));
      if (strip.size() < 3 || PolygonArea(strip) < 0.5f) continue;
      if (radius <= 0.0f) {
        emitSidewalk(strip);
        continue;
      }
      const std::vector<glm::vec2> inside = SplitAtDisc(strip, radius, false).inside;
      if (inside.size() >= 3 && PolygonArea(inside) >= 0.5f) emitSidewalk(inside);
    }
    if (radius > 0.0f) {
      for (const auto& apron : SplitAtDisc(outline, radius, false).outside) {
        if (PolygonArea(apron) >= 0.5f) emitSidewalk(apron);
      }
    }
  }
  // Parcels make way for the stairs climbing a terrain level: any parcel
  // overlapping an access (plus clearance) is dropped.
  std::vector<std::vector<glm::vec2>> accessClearances;
  for (const TerrainWall& wall : scene->terrainWalls) {
    for (const TerrainAccess& access : wall.accesses) {
      accessClearances.push_back(AccessFootprint(access, 1.8f));
    }
  }
  // A building needs a level foundation. Parcels keep the sidewalk inset
  // from their frontage, except that a sliver block's mitered inset can
  // leave a corner nearly on the block edge, where terrain ground already
  // steps toward a level wall or ramp channel. Such a parcel is dropped
  // rather than built on a slope. Flat cities are untouched.
  // (A parcel the playable circle cut is judged whole, as it was planned.)
  const auto dropped = [&](const Parcel& parcel) {
    const std::vector<glm::vec2>& footprint =
        parcel.wholeFootprint.empty() ? parcel.footprint : parcel.wholeFootprint;
    for (const auto& clearance : accessClearances) {
      if (PolygonsOverlap(footprint, clearance)) return true;
    }
    if (scene->ground.Empty()) return false;
    const glm::vec2 center = PolygonCenter(footprint);
    const float base = groundY(center.x, center.y);
    for (const glm::vec2& p : footprint) {
      if (std::fabs(groundY(p.x, p.y) - base) > 0.02f) return true;
    }
    return false;
  };
  struct PlainPiece {
    Building building;
    std::vector<glm::vec2> footprint;
  };
  std::vector<PlainPiece> cutPieces;
  const auto addPlain = [&](Building plain, const std::vector<glm::vec2>& piece) {
    const glm::vec2 center = PolygonCenter(piece);
    const int plainIndex = static_cast<int>(scene->buildings.size());
    plain.obstacle = AddPolygonBuilding(scene, piece, plain.baseY - groundY(center.x, center.y),
                                        plain.floors.back().y1 - plain.baseY, plainIndex,
                                        groundY, 0.05f);
    if (plain.obstacle >= 0) scene->buildings.push_back(std::move(plain));
  };
  for (size_t i = 0; i < parcels.size(); ++i) {
    if (dropped(parcels[i])) continue;
    Building& b = buildings[i];
    // Round map (issue #398): the parcel's no-detail part past the circle --
    // one plain solid prism per piece at the building's full height, each
    // its own simplified Building (no floors, openings, dressing or zipline
    // roof), standing on the same base as the detailed part it abuts. A
    // parcel wholly past the circle is one in its own slot; the pieces cut
    // off a detailed part go after every parcel's building, so the first
    // buildings stay one per (unskipped) parcel.
    const auto emitPlainPieces = [&](float baseY, float height) {
      for (const std::vector<glm::vec2>& piece : parcels[i].plainPieces) {
        Building plain = b;
        plain.simplified = true;
        plain.enterable = false;
        plain.baseY = baseY;
        plain.floorSurfaces.clear();
        plain.stairSurfaces.clear();
        plain.roofSurfaces.clear();  // Roof access belongs to the detailed part.
        plain.roofStair = plain.roofStairEdge = -1;
        plain.roofU0 = plain.roofU1 = 0.0f;
        plain.roofBulkhead = false;
        plain.rearEdge = -1;
        plain.obstacle = -1;
        plain.floors.clear();
        plain.floors.push_back({baseY, baseY + height});
        cutPieces.push_back({std::move(plain), piece});
      }
    };
    const int index = static_cast<int>(scene->buildings.size());
    const float height = b.Height();
    // Drawn for every parcel so the stream never depends on eligibility.
    const bool wantEnterable = enterRng.Chance(c.enterableChance);
    const bool halfClosed = enterRng.Chance(c.bayHalfClosedChance);
    const bool rearOpen = enterRng.Chance(c.rearDoorOpenChance);
    // Roof access (issue #160): its own stream, drawn for every parcel, so
    // toggling it (or a building failing the multi-storey stair) never
    // reshuffles another building's roof.
    RoofAccessDraw roofDraw;
    roofDraw.preferFree = roofRng.Chance(c.roofStairFreeChance);
    roofDraw.bulkhead = roofRng.Chance(c.roofBulkheadChance);
    roofDraw.edgePick = roofRng.Unit01();
    roofDraw.enabled = c.roofAccess;
    b.baseY = groundY(PolygonCenter(parcels[i].footprint).x, PolygonCenter(parcels[i].footprint).y);
    b.floors.clear();
    for (int f = 0; f < b.floorCount; ++f) {
      const float y0 = b.baseY + (f == 0 ? 0.0f : b.groundFloorHeight + (f - 1) * b.floorHeight);
      b.floors.push_back({y0, b.baseY + b.groundFloorHeight + f * b.floorHeight});
    }
    b.floors.back().y1 = b.baseY + height;
    if (!parcels[i].detailed) {
      const size_t mark = cutPieces.size();
      emitPlainPieces(b.baseY, height);
      for (size_t k = mark; k < cutPieces.size(); ++k) {
        addPlain(std::move(cutPieces[k].building), cutPieces[k].footprint);
      }
      cutPieces.resize(mark);
      continue;
    }
    if (wantEnterable && !b.simplified && !parcels[i].noDoor) {
      // Issue #321: every building must be enterable (the round map's
      // boundary is the exception, issue #398: no-detail buildings past the
      // circle, and detailed ones with no wall whose doorway could open onto
      // the disc, stay solid). A set-back office is built as a plain hollow shell (no inset
      // top floor); a footprint that cannot hold the stair retries as a
      // single storey, and one that still cannot hold a doorway is dropped
      // rather than left as a solid, un-enterable prism.
      bool built = EmitHollowBuilding(scene, parcels[i], parcels, height, index, groundY,
                                      halfClosed, rearOpen, roofDraw, &b);
      if (!built && b.floors.size() > 1) {
        b.floorCount = 1;
        b.floors.resize(1);
        b.floors[0].y1 = b.baseY + b.Height();
        built = EmitHollowBuilding(scene, parcels[i], parcels, b.Height(), index, groundY,
                                   halfClosed, rearOpen, roofDraw, &b);
      }
      if (built) {
        scene->buildings.push_back(b);
        emitPlainPieces(b.baseY, b.Height());
        continue;
      }
      // A cut part too small or oddly shaped for a doorway and stair keeps
      // full detail as a solid building (painted door, windows, roof
      // dressing) rather than leaving a hole beside its plain half.
      if (parcels[i].plainPieces.empty()) continue;
      b.enterable = false;
      b.floorSurfaces.clear();
      b.stairSurfaces.clear();
      b.rearEdge = -1;
      b.obstacle = -1;
    }
    b.footprint = parcels[i].footprint;
    b.obstacle = AddPolygonBuilding(scene, parcels[i].footprint, 0.0f, height, index, groundY);
    scene->buildings.push_back(b);
    emitPlainPieces(b.baseY, height);
  }
  for (PlainPiece& piece : cutPieces) addPlain(std::move(piece.building), piece.footprint);
}

// Jump-only roofs: every roof without stairs up to it (single-storey and
// solid buildings, roof access off) gets a lone walk slab, like a zipline
// roof's, so figures can jump, climb or drop onto it from a neighbouring
// roof (NavMesh::GenerateLinks). Runs after the ziplines, which pick their
// roofs first and lay their own slabs, and before the massing, whose
// parapets and furniture become the slab's blockers.
void EmitRoofSlabs(Scene* scene, size_t firstBuilding = 0) {
  for (size_t bi = firstBuilding; bi < scene->buildings.size(); ++bi) {
    const Building& b = scene->buildings[bi];
    if (b.simplified || b.dead || !b.roofSurfaces.empty()) continue;
    const int prism = b.obstacle;
    if (prism < 0 || prism >= static_cast<int>(scene->obstacles.size())) continue;
    const Obstacle& roof = scene->obstacles[prism];
    if (roof.dead || roof.footprint.size() < 3) continue;
    const float y = roof.bounds.max.y + 0.05f;
    glm::vec2 centre(0.0f);
    for (const glm::vec2& v : roof.footprint) centre += v / static_cast<float>(roof.footprint.size());
    const bool slabbed = std::any_of(
        scene->walkSurfaces.begin(), scene->walkSurfaces.end(), [&](const WalkSurface& w) {
          return !w.vertices.empty() && std::fabs(w.vertices.front().y - y) < 0.1f &&
                 SurfaceContainsXZ(w, centre.x, centre.y);
        });
    if (slabbed) continue;
    WalkSurface slab;
    for (const glm::vec2& v : roof.footprint) slab.vertices.emplace_back(v.x, y, v.y);
    if (PolygonSignedArea(roof.footprint) < 0.0f) {
      std::reverse(slab.vertices.begin(), slab.vertices.end());
    }
    slab.building = static_cast<int>(bi);
    scene->walkSurfaces.push_back(std::move(slab));
  }
}

// --- Massing details (issue #151, roadmap 3.3) ------------------------------

// Parapets, roof furniture and awnings (sight-blocking, not collision). Every
// roof gets them, zipline roofs included: a parapet is skipped at random
// (the furniture stays), and furniture keeps clear of zipline landings.
// Awnings hang over the sidewalk well above head height. Own rng stream, so
// the buildings never move when the dressing changes.
void EmitMassing(Scene* scene, const std::vector<Parcel>& parcels, uint32_t seed,
                 size_t firstBuilding = 0) {
  Rng rng(seed ^ kMassingStream);
  Rng tanks(seed ^ kTankStream);
  constexpr float kParapetThickness = 0.25f;
  // Elbow height over the roof walk: inside kAttackMinHeight..kAttackMaxHeight
  // and below constants::kMuzzleHeight, so a figure leaning on it really can
  // fire over it (a taller wall would swallow the gun, like a deck guard
  // wall does; the deck rail is 0.9 for the same reason).
  constexpr float kWalkableRoofParapet = 0.9f;
  constexpr float kAwningDepth = 1.1f;  // Over the 1.5 sidewalk, short of the curb.
  constexpr float kAwningThickness = 0.15f;
  struct Fixture { float along, across, height; };
  const Fixture kTank{1.2f, 1.2f, 1.6f}, kAc{0.9f, 0.6f, 0.6f}, kBulkhead{2.2f, 1.6f, 1.3f};

  for (size_t bi = firstBuilding; bi < scene->buildings.size(); ++bi) {
    const Building& b = scene->buildings[bi];
    // No-detail buildings past the playable circle (issue #398) are bare
    // boxes: no parapet, roof furniture or awning.
    if (b.simplified) continue;
    const Parcel& parcel = parcels[b.parcel];
    const Obstacle& roofPrism =
        scene->obstacles[b.obstacle];
    // A roof-access building's `obstacle` is one piece of its split slab
    // (issue #160): the parapet ring follows the full outline instead.
    const std::vector<glm::vec2>& roof =
        !b.footprint.empty() ? b.footprint : roofPrism.footprint;
    const float roofTop = roofPrism.bounds.max.y;
    const glm::vec2 fa = parcel.footprint[parcel.frontageEdge];
    const glm::vec2 fb = parcel.footprint[(parcel.frontageEdge + 1) % parcel.footprint.size()];
    const glm::vec2 along = glm::normalize(fb - fa);
    const glm::vec2 outward(along.y, -along.x);  // Right of a CCW edge: the street side.

    std::vector<glm::vec2> landings;  // Zipline feet on this roof.
    for (const Zipline& line : scene->ziplines) {
      for (const glm::vec3& foot : {line.a, line.b}) {
        if (std::fabs(foot.y - roofTop) < 0.2f &&
            PointInConvexPolygon(glm::vec2(foot.x, foot.z), roof)) {
          landings.emplace_back(foot.x, foot.z);
        }
      }
    }
    constexpr float kLandingClearance = 1.5f;
    const bool wrapAround = rng.Float(0.0f, 1.0f) < 0.75f;
    // The footprint wall the playable circle cut along, if any.
    const auto onCut = [&](glm::vec2 p) {
      if (parcel.boundaryEdge < 0) return false;
      const size_t n = parcel.footprint.size();
      const glm::vec2 a = parcel.footprint[static_cast<size_t>(parcel.boundaryEdge) % n];
      const glm::vec2 b = parcel.footprint[(static_cast<size_t>(parcel.boundaryEdge) + 1) % n];
      const float len = glm::distance(a, b);
      if (len < 1e-4f) return false;
      const glm::vec2 d = (b - a) / len, q = p - a;
      return std::fabs(q.x * d.y - q.y * d.x) < 0.05f;
    };
    auto push = [&](MassingDetail::Kind kind, std::vector<glm::vec2> footprint, float y0,
                    float y1) {
      if (PolygonSignedArea(footprint) < 0.0f) std::reverse(footprint.begin(), footprint.end());
      // Parapets and furniture also stop figures walking on the roof slab.
      if (kind != MassingDetail::Kind::Awning) {
        for (WalkSurface& slab : scene->walkSurfaces) {
          if (slab.vertices.empty() || !slab.neighbors.empty() || slab.connectsToGround ||
              std::fabs(slab.vertices[0].y - y0) > 0.1f) {
            continue;
          }
          glm::vec2 mid(0.0f);
          for (const glm::vec2& v : footprint) mid += v / static_cast<float>(footprint.size());
          if (SurfaceContainsXZ(slab, mid.x, mid.y)) {
            slab.blockers.push_back(footprint);
            break;
          }
        }
      }
      scene->massing.push_back(
          MassingDetail{kind, std::move(footprint), y0, y1, static_cast<int>(bi)});
    };

    {
      // Parapet: a low wall along every roof edge (most roofs).
      float parapet = 0.6f;
      switch (b.kind) {
        case BuildingKind::Residential: parapet = 0.6f; break;
        case BuildingKind::MixedUse: parapet = 0.7f; break;
        case BuildingKind::Office: parapet = 0.9f; break;
        case BuildingKind::Commercial: parapet = 0.5f; break;
        case BuildingKind::Civic: parapet = 1.0f; break;
        case BuildingKind::Garage: parapet = 1.1f; break;  // Deck guard wall.
      }
      // A walkable roof (issue #160) is always wrapped, by a parapet tall
      // enough to lean on and fire over (an attack position, issue #369):
      // the 0.5-0.7 dressing kerbs sit below tactics::kAttackMinHeight.
      // Taller dressing (garage guard wall) is cut down to the rest height.
      const bool walkableRoof = !b.roofSurfaces.empty();
      if (walkableRoof) parapet = kWalkableRoofParapet;
      // Exact miters from the inset outline; a roof too small or too sharp
      // for a valid inset (collapsed or flipped edges) gets no parapet.
      const std::vector<glm::vec2> coping = InsetConvexPolygon(roof, kParapetThickness);
      bool copingUsable = coping.size() == roof.size() && PolygonSignedArea(coping) > 0.1f;
      for (size_t e = 0; copingUsable && e < roof.size(); ++e) {
        const size_t next = (e + 1) % roof.size();
        copingUsable = glm::dot(roof[next] - roof[e], coping[next] - coping[e]) > 0.0f &&
                       PointInConvexPolygon(coping[e], roof);
      }
      for (size_t e = 0; (wrapAround || walkableRoof) && copingUsable && e < roof.size(); ++e) {
        const size_t next = (e + 1) % roof.size();
        if (glm::distance(roof[e], roof[next]) < 2.0f * kParapetThickness) continue;
        // Leave a gap where a zipline leaves the roof.
        bool landingEdge = false;
        for (const glm::vec2& landing : landings) {
          landingEdge |= PointSegmentDistance(landing, roof[e], roof[next]) < 0.6f;
        }
        if (landingEdge) continue;
        // Cut by the playable circle (issue #398): the parapet stops open at
        // the cut instead of running along it.
        if (onCut(roof[e]) && onCut(roof[next])) continue;
        push(MassingDetail::Kind::Parapet, {roof[e], roof[next], coping[next], coping[e]},
             roofTop, roofTop + parapet);
      }

      // Roof furniture: water tanks, AC units, stair bulkheads, placed inside
      // the roof clear of the parapet and of one another. A walkable
      // roof-access roof (issue #160) gets none: figures cross it as several
      // patches and multi-patch routes do not honour surface blockers; its
      // real stair bulkhead comes from EmitHollowBuilding instead.
      int want = 0;
      std::vector<const Fixture*> menu;
      if (b.roofSurfaces.empty()) {
        switch (b.kind) {
          case BuildingKind::Residential: want = rng.Int(1, 2); menu = {&kTank, &kAc}; break;
          case BuildingKind::MixedUse: want = rng.Int(1, 2); menu = {&kTank, &kAc, &kBulkhead}; break;
          case BuildingKind::Office: want = rng.Int(1, 3); menu = {&kAc, &kBulkhead}; break;
          case BuildingKind::Commercial: want = rng.Int(2, 4); menu = {&kAc}; break;
          case BuildingKind::Civic: want = 1; menu = {&kBulkhead}; break;
          case BuildingKind::Garage: want = rng.Int(0, 1); menu = {&kBulkhead}; break;
        }
      }
      std::vector<std::pair<glm::vec2, float>> placed;  // Centre, half-diagonal.
      for (int n = 0; n < want; ++n) {
        const Fixture& f = *menu[static_cast<size_t>(rng.Int(0, static_cast<int>(menu.size()) - 1))];
        const float halfDiag = 0.5f * std::hypot(f.along, f.across);
        const float margin = kParapetThickness + 0.4f;  // Clear of the parapet.
        glm::vec2 lo(std::numeric_limits<float>::infinity()), hi(-lo);
        for (const glm::vec2& v : roof) {
          lo = glm::min(lo, v);
          hi = glm::max(hi, v);
        }
        if (PolygonArea(roof) < 4.0f * (halfDiag + margin) * (halfDiag + margin)) break;
        for (int attempt = 0; attempt < 12; ++attempt) {
          // One draw per statement (z first, as the server has always built
          // it): the order of two draws in one expression is up to the
          // compiler, and the web client's roofs came out different from the
          // server's -- so a parapet cut named a detail the client never had.
          const float centreZ = rng.Float(lo.y, hi.y);
          const float centreX = rng.Float(lo.x, hi.x);
          const glm::vec2 centre(centreX, centreZ);
          // Every corner on the roof and clear of its edge (checked against
          // the roof itself: a deep inset of a sharp roof isn't trustworthy).
          const glm::vec2 u = along * (0.5f * f.along), v = outward * (0.5f * f.across);
          const glm::vec2 corners[4] = {centre - u - v, centre + u - v, centre + u + v,
                                        centre - u + v};
          bool fits = true;
          for (const glm::vec2& corner : corners) {
            fits &= PointInConvexPolygon(corner, roof) &&
                    DistanceToPolygonEdges(corner, roof) >= margin;
          }
          for (const glm::vec2& landing : landings) {
            fits &= glm::distance(centre, landing) >= halfDiag + kLandingClearance;
          }
          if (!fits) continue;
          bool overlaps = false;
          for (const auto& [other, r] : placed) {
            overlaps |= glm::distance(centre, other) < r + halfDiag + 0.3f;
          }
          if (overlaps) continue;
          if (&f == &kTank) {
            // Keep the square placement test and its reserved disc so the
            // rest of the roof (and every subsequent roof) rolls as before.
            // A round drum can use the corners' spare room on a wide roof.
            const float radius = std::min(tanks.Float(0.65f, halfDiag),
                                          DistanceToPolygonEdges(centre, roof) - margin);
            const float height = std::min(f.height, radius * tanks.Float(1.9f, 2.3f));
            std::vector<glm::vec2> ring;
            constexpr int kSides = 12;
            for (int i = 0; i < kSides; ++i) {
              ring.push_back(centre + radius * Rotate(along, 2.0f * kPi * i / kSides));
            }
            push(MassingDetail::Kind::RoofFixture, std::move(ring), roofTop, roofTop + height);
            scene->massing.back().tankRoofRise = radius * tanks.Float(0.42f, 0.72f);
          } else {
            push(MassingDetail::Kind::RoofFixture, {corners[0], corners[1], corners[2], corners[3]},
                 roofTop, roofTop + f.height);
          }
          placed.emplace_back(centre, halfDiag);
          break;
        }
      }
    }

    // Awning/canopy over mixed-use shopfronts. Commercial halls are warehouses
    // with a large loading door, which an awning would cut across.
    if (b.kind == BuildingKind::MixedUse) {
      const float frontage = glm::distance(fa, fb);
      if (frontage > 2.0f) {
        const float trim = 0.4f;
        const glm::vec2 a = fa + along * trim, d = fb - along * trim;
        const float base = b.baseY;
        const float y0 = base + std::min(b.groundFloorHeight - 0.9f, 3.4f);
        push(MassingDetail::Kind::Awning,
             {a, d, d + outward * kAwningDepth, a + outward * kAwningDepth}, y0,
             y0 + kAwningThickness);
      }
    }
  }
}

// --- Facade openings (issue #152, roadmap 3.4) -------------------------------

constexpr uint32_t kExteriorStream = 0x732fc581u;
constexpr uint32_t kFacadeStream = 0x51f0a3c9u;  // Doors, stoops, platforms, window grids.

// Per-kind window pane proportions: sill above the floor, pane height, pane
// width, and the gap between panes along the facade. Sills centre each pane
// vertically within its kind's storey height (DrawFloors): sill ==
// (floorHeight - paneHeight) / 2, the same slice of wall above and below.
struct WindowSpec {
  float sill, height, width, gap;
};
WindowSpec WindowSpecFor(BuildingKind kind) {
  switch (kind) {
    case BuildingKind::Residential: return {0.75f, 1.2f, 1.1f, 1.0f};
    case BuildingKind::MixedUse: return {0.75f, 1.2f, 1.1f, 1.0f};  // Upper floors.
    case BuildingKind::Office: return {0.4f, 2.4f, 2.6f, 0.45f};    // Full-floor ribbon glazing.
    case BuildingKind::Commercial: return {1.2f, 1.9f, 2.6f, 0.9f};  // Large factory windows.
    case BuildingKind::Civic: return {0.8f, 1.6f, 1.4f, 0.9f};
    case BuildingKind::Garage: return {0.9f, 0.8f, 2.2f, 1.6f};  // Open deck slots.
  }
  return {0.75f, 1.2f, 1.1f, 1.0f};
}

// Evenly spaced pane u-ranges along an edge of length `len`, centered within
// the end margins. Empty when even a 0.8-width pane does not fit.
std::vector<std::pair<float, float>> FacadeColumns(float len, float w, float gap, float margin) {
  std::vector<std::pair<float, float>> columns;
  const float usable = len - 2.0f * margin;
  if (usable < 0.8f * w) return columns;
  const int count = std::max(1, static_cast<int>(std::floor((usable + gap) / (w + gap))));
  const float width = std::min(w, usable);
  const float total = count * width + (count - 1) * gap;
  float u = 0.5f * (len - total);
  for (int i = 0; i < count; ++i) {
    columns.emplace_back(u, u + width);
    u += width + gap;
  }
  return columns;
}

// A window rectangle to cut out of an enterable building's wall pieces
// (roadmap 5.3): along footprint edge a->q, (u0,u1) x (y0,y1) world height.
struct WindowCut {
  int building;
  glm::vec2 a, q;
  float u0, u1, y0, y1;
};

// Cuts each window out of the wall pieces it overlaps, replacing a piece by
// up to four plain Obstacles: the left/right jambs, the sill below and the
// head above. Nothing downstream needs to know: rays pass through the gap,
// the sill blocks movement, the prism renderer draws from min.y to max.y.
void CutWindows(Scene* scene, const std::vector<WindowCut>& cuts) {
  constexpr float kMinSide = 0.02f;
  std::unordered_map<int, std::vector<int>> pieces;
  for (size_t i = 0; i < scene->obstacles.size(); ++i) {
    const Obstacle& o = scene->obstacles[i];
    if (o.building >= 0 && o.footprint.size() == 4) pieces[o.building].push_back(static_cast<int>(i));
  }
  for (const WindowCut& w : cuts) {
    const float len = glm::distance(w.a, w.q);
    if (len < 1e-3f) continue;
    const glm::vec2 d = (w.q - w.a) / len;
    const glm::vec2 in(-d.y, d.x);
    const auto it = pieces.find(w.building);
    if (it == pieces.end()) continue;
    const std::vector<int> candidates = it->second;  // Copy: we append below.
    for (int idx : candidates) {
      const Obstacle piece = scene->obstacles[idx];
      const auto& f = piece.footprint;
      const glm::vec2 along = f[1] - f[0];
      const float pieceLen = glm::length(along);
      if (pieceLen < 1e-3f) continue;
      // Only wall pieces lying on this edge, with the same orientation.
      if (glm::dot(along / pieceLen, d) < 0.999f) continue;
      if (std::fabs(glm::dot(f[0] - w.a, in)) > 1e-3f) continue;
      const float thickness = glm::dot(f[3] - f[0], in);
      if (thickness < 1e-3f || thickness > 0.5f) continue;  // Walls only, not slabs.
      const float p0 = glm::dot(f[0] - w.a, d), p1 = glm::dot(f[1] - w.a, d);
      const float ylo = piece.bounds.min.y, yhi = piece.bounds.max.y;
      const float ou0 = std::max(p0, w.u0), ou1 = std::min(p1, w.u1);
      const float oy0 = std::max(ylo, w.y0), oy1 = std::min(yhi, w.y1);
      if (ou1 - ou0 < kMinSide || oy1 - oy0 < kMinSide) continue;
      bool reused = false;
      const auto emit = [&](float u0, float u1, float y0, float y1, bool leanable = false) {
        if (u1 - u0 < kMinSide || y1 - y0 < kMinSide) return;
        const glm::vec2 s0 = w.a + d * u0, s1 = w.a + d * u1;
        Obstacle o = piece;
        o.leanable = leanable;  // Only the sill: a place to rest elbows (issue #369).
        o.footprint = {s0, s1, s1 + in * thickness, s0 + in * thickness};
        o.bounds.min = glm::vec3(1e30f, y0, 1e30f);
        o.bounds.max = glm::vec3(-1e30f, y1, -1e30f);
        for (const glm::vec2& v : o.footprint) {
          o.bounds.min.x = std::min(o.bounds.min.x, v.x);
          o.bounds.max.x = std::max(o.bounds.max.x, v.x);
          o.bounds.min.z = std::min(o.bounds.min.z, v.y);
          o.bounds.max.z = std::max(o.bounds.max.z, v.y);
        }
        if (!reused) {
          scene->obstacles[idx] = std::move(o);
          reused = true;
        } else {
          scene->obstacles.push_back(std::move(o));
          it->second.push_back(static_cast<int>(scene->obstacles.size()) - 1);
        }
      };
      emit(p0, ou0, ylo, yhi);   // Left jamb.
      emit(ou1, p1, ylo, yhi);   // Right jamb.
      emit(ou0, ou1, ylo, oy0, true);  // Sill.
      emit(ou0, ou1, oy1, yhi);  // Head.
      if (!reused) {
        // Whole piece is the opening (cannot happen for real windows): keep
        // a degenerate-free scene by dropping it to a zero-height sliver.
        scene->obstacles[idx].bounds.max.y = scene->obstacles[idx].bounds.min.y;
      }
    }
  }
}

// Windows and doors per building, recorded as FacadeOpening data and drawn
// as pane extrusions (roadmap 3.4): a window grid per floor on every street
// facade, one entrance door on the frontage, and a rear/courtyard door for
// some (warehouses get a wide loading bay and no windows). Entrances draw a short stoop ramp walk-up for some kinds; rear doors
// are usually raised on a little platform whose access ramp sits on any of
// its three free sides (both as WalkSurfaces, so figures use them). Own rng
// stream: openings never move a wall or a zipline draw.
void EmitFacades(Scene* scene, const CityPlan& city, const std::vector<Parcel>& parcels,
                 uint32_t seed, const MapGeneratorConfig& c, const GroundY& groundY,
                 size_t firstBuilding = 0) {
  if (scene->buildings.empty()) return;
  if (c.features.facades.mode == FeatureMode::Off) return;
  Rng rng(seed ^ kFacadeStream);
  Rng exterior(seed ^ kExteriorStream);
  if (c.features.facades.mode == FeatureMode::Auto && !rng.Chance(c.features.facades.chance)) {
    return;
  }
  constexpr float kEndMargin = 0.7f;      // Openings keep clear of footprint corners.
  constexpr float kDoorClearance = 0.35f; // Gap between a door and its flanking windows.
  constexpr float kStoopGrade = 0.4f;     // Rise/run of stoop and platform ramps.
  constexpr float kPlatformDepth = 1.4f;
  constexpr float kPlatformChance = 0.8f; // Rear doors are usually raised.
  constexpr float kRearDoorWidth = 1.2f, kRearDoorHeight = 2.2f;
  constexpr float kWallGap = 0.03f;       // Walk surfaces stand just off the wall face.
  constexpr float kSpawnClearance = 1.5f;
  std::vector<WindowCut> windowCuts;  // Enterable walls' windows, cut out at the end.

  std::vector<std::vector<glm::vec2>> footprints;
  footprints.reserve(scene->obstacles.size());
  for (const Obstacle& o : scene->obstacles) footprints.push_back(ObstacleFootprint(o));
  // The building line (block outline inset by the sidewalk) per block: a
  // footprint edge lying on it faces a street and gets the window grid.
  std::vector<std::vector<glm::vec2>> buildingLines(city.blocks.size());
  for (size_t i = 0; i < city.blocks.size(); ++i) {
    buildingLines[i] = InsetConvexPolygon(city.blocks[i].vertices, c.sidewalkWidth);
  }
  const auto onLine = [](const std::vector<glm::vec2>& line, glm::vec2 p) {
    float best = std::numeric_limits<float>::infinity();
    for (size_t e = 0; e < line.size(); ++e) {
      best = std::min(best, PointSegmentDistance(p, line[e], line[(e + 1) % line.size()]));
    }
    return best < 0.03f;
  };

  // A stoop/platform/ramp footprint must sit on flat ground at the wall's
  // base, inside the map, clear of every obstacle, every walk surface that
  // is not far overhead (other stoops and platforms included), and the
  // spawn points.
  const auto clearFor = [&](const std::vector<glm::vec2>& poly, float baseY) {
    for (const glm::vec2& p : poly) {
      if (!InsidePlayableArea(*scene, p.x, p.y, 0.2f)) return false;
      if (std::fabs(groundY(p.x, p.y) - baseY) > 0.05f) return false;
    }
    const glm::vec2 center = PolygonCenter(poly);
    if (std::fabs(groundY(center.x, center.y) - baseY) > 0.05f) return false;
    for (const auto& footprint : footprints) {
      if (PolygonsOverlap(poly, footprint)) return false;
    }
    for (const WalkSurface& surface : scene->walkSurfaces) {
      if (surface.vertices.size() < 3) continue;
      float lowest = surface.vertices.front().y;
      for (const glm::vec3& v : surface.vertices) lowest = std::min(lowest, v.y);
      if (lowest > baseY + constants::kMinDeckHeadroom) continue;
      std::vector<glm::vec2> xz;
      for (const glm::vec3& v : surface.vertices) xz.emplace_back(v.x, v.z);
      if (PolygonsOverlap(poly, xz)) return false;
    }
    for (const Unit& unit : scene->units) {
      if (DistanceToPolygon(glm::vec2(unit.position.x, unit.position.z), poly) <
          kSpawnClearance) {
        return false;
      }
    }
    return true;
  };
  // Counter-clockwise from above, as every WalkSurface consumer expects.
  const auto pushSurface = [&](std::vector<glm::vec3> vertices, bool connectsToGround) {
    float area = 0.0f;
    for (size_t i = 0; i < vertices.size(); ++i) {
      const glm::vec3& p = vertices[i];
      const glm::vec3& q = vertices[(i + 1) % vertices.size()];
      area += p.x * q.z - q.x * p.z;
    }
    if (area < 0.0f) std::reverse(vertices.begin(), vertices.end());
    WalkSurface surface;
    surface.vertices = std::move(vertices);
    surface.connectsToGround = connectsToGround;
    scene->walkSurfaces.push_back(std::move(surface));
    return static_cast<int>(scene->walkSurfaces.size()) - 1;
  };

  for (size_t bi = firstBuilding; bi < scene->buildings.size(); ++bi) {
    Building& b = scene->buildings[bi];
    // No-detail buildings past the playable circle (issue #398): bare
    // walls, no windows, doors, stoops or platforms.
    if (b.simplified) continue;
    // Enterable buildings have a real doorway (no painted door, stoop or rear
    // platform) but still get window panes on their walls.
    const Parcel& parcel = parcels[b.parcel];
    const Obstacle& base = scene->obstacles[b.obstacle];
    // A roof-access building's `obstacle` is one piece of its split slab
    // (issue #160): the facade grid walks the full outline.
    const std::vector<glm::vec2>& fp = b.footprint.size() >= 3 ? b.footprint : base.footprint;
    const size_t n = fp.size();
    // Enterable: `base` is the roof slab, so take the ground and top from the storeys.
    const float baseY = b.enterable ? b.baseY : base.bounds.min.y;
    const float baseTop = b.enterable ? b.floors.back().y1 : base.bounds.max.y;
    const std::vector<glm::vec2>& line = buildingLines[b.block];

    // Street facades: edges on the block's building line. The frontage is
    // one of them; corner parcels have two or more.
    std::vector<char> street(n, 0);
    for (size_t e = 0; e < n; ++e) {
      const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
      street[e] = onLine(line, a) && onLine(line, q) && onLine(line, (a + q) * 0.5f);
    }
    const int frontage = parcel.frontageEdge;
    // Detached apartment rows have no wall on the street building line;
    // their selected long edge is still the principal, windowed facade.
    if (parcel.forceResidential) street[frontage] = true;
    // ...and so is the opposite long face: slabs are glazed on both sides.
    int backEdge = parcel.forceResidential ? static_cast<int>((frontage + 2) % n) : -1;
    if (backEdge == parcel.boundaryEdge) backEdge = -1;  // The cut wall stays blank.
    if (parcel.boundaryEdge >= 0 && parcel.boundaryEdge < static_cast<int>(n)) {
      street[parcel.boundaryEdge] = 0;
    }
    // Rear edge: the longest non-street edge facing away from the frontage.
    const glm::vec2 fa = fp[frontage], fb = fp[(frontage + 1) % n];
    const glm::vec2 frontDir = glm::normalize(fb - fa);
    const glm::vec2 frontOut(frontDir.y, -frontDir.x);
    int rearEdge = -1;
    float rearScore = 0.0f;
    for (size_t e = 0; e < n; ++e) {
      if (street[e] || static_cast<int>(e) == frontage) continue;
      const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
      const float len = glm::distance(a, q);
      if (len < kRearDoorWidth + 2.0f * kEndMargin) continue;
      const glm::vec2 d = (q - a) / len;
      const glm::vec2 out(d.y, -d.x);
      const float facing = -glm::dot(out, frontOut);
      if (facing < 0.3f) continue;
      // The wall must actually face open ground: back-to-back slab parcels
      // touch rear walls, where a door would open straight into the
      // neighbour. Probe a thin strip just outside the edge.
      const glm::vec2 s0 = a + d * kEndMargin + out * 0.05f;
      const glm::vec2 s1 = q - d * kEndMargin + out * 0.05f;
      const std::vector<glm::vec2> strip = {s0, s1, s1 + out * 0.8f, s0 + out * 0.8f};
      bool open = true;
      for (const auto& footprint : footprints) {
        if (PolygonsOverlap(strip, footprint)) {
          open = false;
          break;
        }
      }
      if (!open) continue;
      const float score = facing * len;
      if (score > rearScore) {
        rearScore = score;
        rearEdge = static_cast<int>(e);
      }
    }

    b.frontageEdge = frontage;
    b.courtyardEdge = rearEdge;
    b.exteriorSeed = exterior.Int(0, 0x7ffffffe);
    const DoorSpec door = DoorSpecFor(b.kind);
    // Door u-ranges per edge, so the ground-floor window grid skips them.
    std::vector<glm::vec2> doorSpans(n, glm::vec2(0.0f, -1.0f));

    if (b.enterable) {
      // The doorway EmitHollowBuilding cut (centred); keep its bay clear.
      const float len = glm::distance(fp[frontage], fp[(frontage + 1) % n]);
      doorSpans[frontage] = glm::vec2(0.5f * (len - b.doorWidth), 0.5f * (len + b.doorWidth));
      if (b.rearEdge >= 0) doorSpans[b.rearEdge] = glm::vec2(b.rearU0, b.rearU1);
      // Record the real doorways as FacadeOpening data too, so the
      // see-through pass can outline them like the windows. They get no
      // pane geometry or recessed niche (the gap already exists in the
      // walls): the renderer treats an enterable building's Door record
      // as outline-only.
      scene->facadeOpenings.push_back(FacadeOpening{
          FacadeOpening::Kind::Door, static_cast<int>(bi), b.obstacle, frontage,
          doorSpans[frontage].x, doorSpans[frontage].y, baseY, baseY + b.doorHeight, 0});
      if (b.rearEdge >= 0) {
        // Same height EmitHollowBuilding gave the rear gap.
        const float rearHead =
            baseY + std::min(kRearDoorHeight, b.groundFloorHeight - 0.15f);
        scene->facadeOpenings.push_back(FacadeOpening{
            FacadeOpening::Kind::Door, static_cast<int>(bi), b.obstacle, b.rearEdge,
            b.rearU0, b.rearU1, baseY, rearHead, 0});
      }
    } else {
    // Street entrance on the frontage, with a stoop walk-up for some
    // buildings and straight off the ground for the rest.
    {
      const glm::vec2 a = fp[frontage], q = fp[(frontage + 1) % n];
      const float len = glm::distance(a, q);
      const glm::vec2 dir = (q - a) / len;
      const glm::vec2 out(dir.y, -dir.x);
      const float width = std::min(door.width, len - 2.0f * kEndMargin);
      if (width >= 0.9f) {
        const float center = rng.Float(kEndMargin + width * 0.5f, len - kEndMargin - width * 0.5f);
        const bool wantStoop = rng.Chance(door.walkUpChance);
        const float stoopHeight = rng.Float(0.3f, 0.45f);
        float doorBase = baseY;
        if (wantStoop) {
          const float run =
              std::clamp(stoopHeight / kStoopGrade, 0.9f, std::max(0.9f, c.sidewalkWidth - 0.2f));
          const float half = std::min(width * 0.5f + 0.5f,
                                      std::min(center, len - center) - 0.15f);
          const glm::vec2 s0 = a + dir * (center - half) + out * kWallGap;
          const glm::vec2 s1 = a + dir * (center + half) + out * kWallGap;
          const std::vector<glm::vec2> poly = {s0, s1, s1 + out * run, s0 + out * run};
          if (clearFor(poly, baseY) &&
              baseY + stoopHeight + 1.4f <= baseY + b.groundFloorHeight - 0.15f) {
            pushSurface({{s0.x, baseY + stoopHeight, s0.y},
                         {s1.x, baseY + stoopHeight, s1.y},
                         {poly[2].x, baseY, poly[2].y},
                         {poly[3].x, baseY, poly[3].y}},
                        /*connectsToGround=*/true);
            doorBase = baseY + stoopHeight;
          }
        }
        const float head = std::min(doorBase + door.height, baseY + b.groundFloorHeight - 0.15f);
        if (head - doorBase >= 1.4f) {
          scene->facadeOpenings.push_back(FacadeOpening{
              FacadeOpening::Kind::Door, static_cast<int>(bi), b.obstacle, frontage,
              center - width * 0.5f, center + width * 0.5f, doorBase, head, 0});
          doorSpans[frontage] = glm::vec2(center - width * 0.5f, center + width * 0.5f);
        }
      }
    }

    // Rear/courtyard door for some buildings: usually raised on a little
    // platform with a ramp on one of its three free sides, otherwise (or
    // when nothing fits) straight off the ground.
    if (rearEdge >= 0 && rng.Chance(door.rearChance)) {
      const glm::vec2 a = fp[rearEdge], q = fp[(rearEdge + 1) % n];
      const float len = glm::distance(a, q);
      const glm::vec2 dir = (q - a) / len;
      const glm::vec2 out(dir.y, -dir.x);
      const float center =
          rng.Float(kEndMargin + kRearDoorWidth * 0.5f, len - kEndMargin - kRearDoorWidth * 0.5f);
      const bool wantPlatform = rng.Chance(kPlatformChance);
      const float platformHeight = rng.Float(0.4f, 0.5f);
      const int sidePick = rng.Int(0, 2);  // 0: toward fp[e], 1: away, 2: front.
      float doorBase = baseY;
      if (wantPlatform) {
        // Full-size first; a cramped courtyard (slab-row blocks, deep
        // neighbours) gets a second, compact attempt before giving up.
        const float fullHalf = std::min(kRearDoorWidth * 0.5f + 0.6f,
                                        std::min(center, len - center) - 0.15f);
        const float fullRun = std::clamp(platformHeight / kStoopGrade, 1.0f, 1.6f);
        const struct { float half, depth, run; } sizes[] = {
            {fullHalf, kPlatformDepth, fullRun},
            {std::min(fullHalf, kRearDoorWidth * 0.5f + 0.3f), 1.0f, 0.9f},
        };
        for (const auto& size : sizes) {
          const glm::vec2 p0 = a + dir * (center - size.half) + out * kWallGap;
          const glm::vec2 p1 = a + dir * (center + size.half) + out * kWallGap;
          const glm::vec2 p2 = p1 + out * size.depth;
          const glm::vec2 p3 = p0 + out * size.depth;
          const std::vector<glm::vec2> platform = {p0, p1, p2, p3};
          for (int attempt = 0; attempt < 3 && doorBase == baseY; ++attempt) {
            const int side = (sidePick + attempt) % 3;
            std::vector<glm::vec2> ramp;
            glm::vec2 top0, top1;  // The platform edge the ramp hangs off.
            if (side == 0) {
              top0 = p0, top1 = p3;
              ramp = {p0, p3, p3 - dir * size.run, p0 - dir * size.run};
            } else if (side == 1) {
              top0 = p1, top1 = p2;
              ramp = {p1, p2, p2 + dir * size.run, p1 + dir * size.run};
            } else {
              top0 = p2, top1 = p3;
              ramp = {p2, p3, p3 + out * size.run, p2 + out * size.run};
            }
            if (!clearFor(platform, baseY) || !clearFor(ramp, baseY)) continue;
            const float top = baseY + platformHeight;
            const int platformIndex = pushSurface({{p0.x, top, p0.y},
                                                   {p1.x, top, p1.y},
                                                   {p2.x, top, p2.y},
                                                   {p3.x, top, p3.y}},
                                                  /*connectsToGround=*/false);
            const int rampIndex = pushSurface({{top0.x, top, top0.y},
                                               {top1.x, top, top1.y},
                                               {ramp[2].x, baseY, ramp[2].y},
                                               {ramp[3].x, baseY, ramp[3].y}},
                                              /*connectsToGround=*/true);
            scene->walkSurfaces[platformIndex].neighbors.push_back(rampIndex);
            scene->walkSurfaces[rampIndex].neighbors.push_back(platformIndex);
            doorBase = top;
          }
          if (doorBase > baseY) break;
        }
      }
      const float head = std::min(doorBase + kRearDoorHeight, baseY + b.groundFloorHeight - 0.15f);
      if (head - doorBase >= 1.4f) {
        scene->facadeOpenings.push_back(FacadeOpening{
            FacadeOpening::Kind::Door, static_cast<int>(bi), b.obstacle, rearEdge,
            center - kRearDoorWidth * 0.5f, center + kRearDoorWidth * 0.5f, doorBase, head, 0});
        doorSpans[rearEdge] = glm::vec2(center - kRearDoorWidth * 0.5f,
                                        center + kRearDoorWidth * 0.5f);
      }
    }
    }

    // Window grids: floorCount x facade length on every street facade, plus
    // a sparser grid on the rear wall's upper floors. Floors above the base
    // prism (a set-back office top) keep their walls blank.
    const WindowSpec spec = WindowSpecFor(b.kind);
    // Commercial halls are warehouses: no windows, just the wide loading
    // entrance on the frontage. Mixed-use shops stay glazed.
    if (b.kind == BuildingKind::Commercial) continue;
    const bool shopfront = b.kind == BuildingKind::MixedUse;
    const bool rearWindows =
        b.kind == BuildingKind::Residential || b.kind == BuildingKind::MixedUse ||
        b.kind == BuildingKind::Office || b.kind == BuildingKind::Civic;
    for (size_t e = 0; e < n; ++e) {
      const bool rear = static_cast<int>(e) == rearEdge && rearWindows;
      const bool back = static_cast<int>(e) == backEdge && rearWindows;
      if (!street[e] && !rear && !back) continue;
      const glm::vec2 a = fp[e], q = fp[(e + 1) % n];
      const float len = glm::distance(a, q);
      const glm::vec2 doorSpan = doorSpans[e];
      for (int floor = 0; floor < b.floorCount; ++floor) {
        const float floorBase =
            floor == 0 ? baseY : baseY + b.groundFloorHeight + (floor - 1) * b.floorHeight;
        const float floorTop = floorBase + (floor == 0 ? b.groundFloorHeight : b.floorHeight);
        if (floorTop > baseTop + 0.01f) break;
        if (rear && floor == 0) continue;  // Courtyard ground floors stay blank.
        float sill = spec.sill, head = spec.sill + spec.height, w = spec.width, gap = spec.gap;
        if (floor == 0 && shopfront && street[e]) {
          // Shopfront glazing: sill near the floor, panes nearly full height.
          sill = 0.4f;
          head = std::min(b.groundFloorHeight - 0.7f, 3.2f);
          w = 2.0f;
          gap = 0.35f;
        }
        if (rear && !back) gap *= 2.0f;  // Sparser on the courtyard side.
        const float y0 = floorBase + sill;
        const float y1 = std::min(floorBase + head, floorTop - 0.2f);
        if (y1 - y0 < 0.4f) continue;
        bool balconyDone = false;
        for (const auto& [u0, u1] : FacadeColumns(len, w, gap, kEndMargin)) {
          if (floor == 0 && doorSpan.y > doorSpan.x && u1 > doorSpan.x - kDoorClearance &&
              u0 < doorSpan.y + kDoorClearance) {
            continue;  // The entrance takes this bay.
          }
          if (b.enterable) {
            const WallSpan span = WallSpanOf(fp, e);
            if (u0 < span.lo || u1 > span.hi) continue;  // Solid sharp corner.
          }
          // Enterable apartments: one bay per upper floor on the frontage
          // (the one the renderer would dress with a balcony) is a real
          // walkable doorway onto a balcony slab linked to that floor.
          if (b.enterable && !balconyDone && static_cast<int>(e) == frontage && floor >= 1 &&
              floor >= (shopfront ? 2 : 1) && len > 4.0f && u1 - u0 >= 0.9f &&
              (b.kind == BuildingKind::Residential || shopfront) &&
              (u0 < len * 0.5f) == (b.exteriorSeed % 2 == 0) &&
              floor < static_cast<int>(b.floors.size())) {
            const float floorY = b.floors[floor].y0;
            const float head = std::min(floorY + 2.1f, floorTop - 0.2f);
            const glm::vec2 dir = (q - a) / len;
            const glm::vec2 out(dir.y, -dir.x);
            constexpr float kInnerFace = 0.3f + 0.25f;  // Wall thickness + floor inset.
            constexpr float kBalconyDepth = 0.95f;
            const glm::vec2 i0 = a + dir * u0 - out * kInnerFace;
            const glm::vec2 i1 = a + dir * u1 - out * kInnerFace;
            const glm::vec2 o0 = a + dir * u0 + out * kBalconyDepth;
            const glm::vec2 o1 = a + dir * u1 + out * kBalconyDepth;
            const glm::vec2 probe = a + dir * (0.5f * (u0 + u1)) - out * (kInnerFace + 0.05f);
            int floorPiece = -1;
            for (int s : b.floorSurfaces) {
              const WalkSurface& surf = scene->walkSurfaces[s];
              if (surf.vertices.empty() || std::fabs(surf.vertices[0].y - floorY) > 0.01f) continue;
              std::vector<glm::vec2> xz;
              for (const glm::vec3& v : surf.vertices) xz.emplace_back(v.x, v.z);
              if (PointInConvexPolygon(probe, xz, 1e-3f)) floorPiece = s;
            }
            const std::vector<glm::vec2> slab = {o0, o1, i1, i0};
            bool free = floorPiece >= 0 && head - floorY >= 1.7f && InsidePlayableArea(*scene, o0.x, o0.y, 0.2f) &&
                        InsidePlayableArea(*scene, o1.x, o1.y, 0.2f);
            for (size_t k = 0; free && k < footprints.size(); ++k) {
              if (scene->obstacles[k].building != static_cast<int>(bi) && PolygonsOverlap({o0, o1, a + dir * u1 + out * 0.05f,
                                              a + dir * u0 + out * 0.05f}, footprints[k])) {
                free = false;
              }
            }
            if (free) {
              const int balcony = pushSurface({{o0.x, floorY, o0.y}, {o1.x, floorY, o1.y},
                                               {i1.x, floorY, i1.y}, {i0.x, floorY, i0.y}},
                                              /*connectsToGround=*/false);
              scene->walkSurfaces[balcony].building = static_cast<int>(bi);
              scene->walkSurfaces[balcony].facadeDrawn = true;  // The Landing slab.
              scene->walkSurfaces[balcony].neighbors.push_back(floorPiece);
              scene->walkSurfaces[floorPiece].neighbors.push_back(balcony);
              scene->facadeOpenings.push_back(FacadeOpening{
                  FacadeOpening::Kind::Door, static_cast<int>(bi), b.obstacle,
                  static_cast<int>(e), u0, u1, floorY, head, floor});
              windowCuts.push_back(WindowCut{static_cast<int>(bi), a, q, u0, u1, floorY, head});
              balconyDone = true;
              continue;
            }
          }
          scene->facadeOpenings.push_back(FacadeOpening{
              FacadeOpening::Kind::Window, static_cast<int>(bi), b.obstacle,
              static_cast<int>(e), u0, u1, y0, y1, floor});
          // Every floor of an enterable building: its upper floors are
          // walkable (roadmap 5.4), so a figure up there peeps out (and is
          // seen) through the same holes as on the ground floor.
          if (b.enterable) {
            windowCuts.push_back(WindowCut{static_cast<int>(bi), a, q, u0, u1, y0, y1});
          }
        }
      }
    }
  }
  CutWindows(scene, windowCuts);
}

// Squads at the artery's ends.
void EmitSpawns(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                const GroundY& groundY) {
  const HighwayPlan& plan = city.highway;
  // Squads spawn at ground level on the artery's ends (beneath the deck
  // where an elevated layout runs off-map), facing each other down it.
  const float spawnInset = std::max(c.streetWidth, c.localStreetWidth) * 0.8f;
  const float yawBlue = std::atan2(plan.artery.dir.y, plan.artery.dir.x);
  // On a round map the artery's ends are where it meets the circle (the
  // outer lanes, 4 m either side of the centre line, too).
  float sMin = plan.artery.sMin, sMax = plan.artery.sMax;
  if (scene->mapRadius > 0.0f) {
    const float r = scene->mapRadius - 1.0f;
    const float off = std::fabs(glm::dot(plan.artery.origin, plan.artery.normal)) + 4.0f;
    if (r > off) {
      const float mid = -glm::dot(plan.artery.origin, plan.artery.dir);
      const float halfChord = std::sqrt(r * r - off * off);
      sMin = std::max(sMin, mid - halfChord);
      sMax = std::min(sMax, mid + halfChord);
    }
  }
  for (int i = 0; i < 6; ++i) {
    const bool blueTeam = i < 3;
    const float s = blueTeam ? sMin + spawnInset : sMax - spawnInset;
    const float lane = static_cast<float>(i % 3 - 1) * 4.0f;
    const glm::vec2 p = plan.artery.origin + plan.artery.dir * s + plan.artery.normal * lane;
    Unit unit;
    unit.id = i;
    unit.team = blueTeam ? Team::Blue : Team::Red;
    unit.position = glm::vec3(p.x, groundY(p.x, p.y), p.y);
    unit.facingYaw = blueTeam ? yawBlue : yawBlue + kPi;
    scene->units.push_back(unit);
  }
}

// Presence of the furniture layer (issue #150): unconditional unless the
// feature is forced Off; the seed never decides (Auto behaves like On).
bool FurnitureEnabled(const MapGeneratorConfig& c) {
  return c.features.furniture.mode != FeatureMode::Off;
}

// Curb-side furniture items (issue #150, roadmap 2.4). Footprints stay small
// enough that the sidewalk keeps 2 * kAgentRadius of clear width behind every
// item: sidewalkWidth 1.5 - curb inset 0.1 - depth <= 0.36 leaves >= 1.0.
struct FurnitureSpec {
  StreetFixtureModel model;
  glm::vec3 boxExtent{};  // Only for items without a fixture model.
};
enum FurnitureKind { kTrashBin, kBollard, kFireHydrant, kSignPost, kLampPost, kMailbox };
constexpr FurnitureSpec kFurnitureSpecs[] = {
    {StreetFixtureModel::TrashBin},
    {StreetFixtureModel::None, {0.14f, 0.75f, 0.14f}},  // Bollard.
    {StreetFixtureModel::FireHydrant},
    {StreetFixtureModel::None, {0.12f, 2.40f, 0.12f}},  // Street sign post.
    {StreetFixtureModel::None, {0.16f, 5.40f, 0.16f}},  // Lamp post.
    {StreetFixtureModel::Mailbox},
};
constexpr FurnitureSpec kParkingMeter{StreetFixtureModel::ParkingMeter};
constexpr int kFurnitureKinds = static_cast<int>(sizeof(kFurnitureSpecs) / sizeof(FurnitureSpec));

// Street furniture, first batch (issue #150, roadmap 2.4): small obstacles
// hugging the sidewalk's curb edge. Items only stand where a building fronts
// the sidewalk (so alleys, block openings and park blocks stay clear), keep
// 2 * kAgentRadius of clear sidewalk behind them, and stay off the spawn
// rows. Axis-aligned boxes with no polygon footprint, so the tower pick and
// the building-height expectations never see them. Posts are thinner than
// the agent radius, so they block LOS only trivially.
void EmitStreetFurniture(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                         uint32_t seed, const GroundY& groundY) {
  Rng rng(seed ^ kFurnitureStream);
  rng.Chance(0.5f);  // Legacy presence draw, kept so the item layout stays stable.
  if (!FurnitureEnabled(c)) return;
  Rng meters(seed ^ kParkingMeterStream);

  // Copies, not pointers: appending furniture reallocates scene->obstacles.
  // A generated building counts as its full outline (one entry per building):
  // its pieces all lie within it, and a roof-access building's split slab
  // (issue #160) must not open "not fronted" gaps at the hatch.
  std::vector<std::vector<glm::vec2>> buildings;
  std::vector<char> outlined(scene->buildings.size(), 0);
  for (const Obstacle& o : scene->obstacles) {
    if (o.footprint.empty()) continue;
    if (o.building >= 0 && !scene->buildings[o.building].footprint.empty()) {
      if (!outlined[o.building]) {
        outlined[o.building] = 1;
        buildings.push_back(scene->buildings[o.building].footprint);
      }
      continue;
    }
    buildings.push_back(o.footprint);
  }

  constexpr float kCornerMargin = 2.2f;  // Corners stay free for the signage pass.
  constexpr float kEdgeInset = 0.10f;    // Outer face sits just inside the curb line.
  constexpr float kItemSpacing = 1.6f;
  constexpr float kSpawnClearance = 3.0f;
  const float clearBehind = 2.0f * constants::kAgentRadius;

  std::vector<glm::vec2> placed;
  for (const UrbanBlock& block : city.blocks) {
    const std::vector<glm::vec2>& poly = block.vertices;
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : poly) centroid += p;
    centroid /= static_cast<float>(poly.size());
    for (size_t e = 0; e < poly.size(); ++e) {
      const glm::vec2 a = poly[e], b = poly[(e + 1) % poly.size()];
      const float length = glm::distance(a, b);
      if (length < 2.0f * kCornerMargin + 1.0f) continue;
      const glm::vec2 dir = (b - a) / length;
      glm::vec2 inward(-dir.y, dir.x);
      if (glm::dot(inward, centroid - a) < 0.0f) inward = -inward;
      // Meter a whole frontage at a time. Only plain post stations change
      // type, so other furniture keeps its original draws and spacing.
      const bool metered = meters.Chance(0.5f);
      // Seeded stations along the curb. Every draw happens whether or not the
      // station passes its checks, so a rejected item never reshuffles the
      // rest of the seed's furniture.
      float along = kCornerMargin + rng.Float(0.0f, 4.0f);
      while (along < length - kCornerMargin) {
        const glm::vec2 curb = a + dir * along;
        const int kind = rng.Int(0, kFurnitureKinds - 1);
        const bool skip = rng.Chance(0.35f);  // Density: some stretches stay bare.
        along += rng.Float(4.5f, 9.0f);
        if (skip) continue;
        const FurnitureSpec& spec = metered && kind == kSignPost ? kParkingMeter : kFurnitureSpecs[kind];
        const glm::vec3 size = spec.model == StreetFixtureModel::None
                                   ? spec.boxExtent : StreetFixtureExtent(spec.model);
        const float halfOut = 0.5f * std::max(size.x, size.z);
        const glm::vec2 center = curb + inward * (kEdgeInset + halfOut);
        if (!InsidePlayableArea(*scene, center.x, center.y, 0.6f)) continue;
        // Only in front of a building, with the clear-sidewalk gap behind:
        // alleys, courtyard openings and park blocks keep their full width.
        const glm::vec2 probe = curb + inward * (c.sidewalkWidth + 0.5f * c.buildingDepth);
        bool fronted = false;
        bool clear = true;
        for (const std::vector<glm::vec2>& footprint : buildings) {
          fronted |= PointInConvexPolygon(probe, footprint);
          clear &= DistanceToPolygon(center, footprint) >= halfOut + clearBehind + 0.05f;
        }
        for (const Unit& unit : scene->units) {
          clear &= glm::distance(glm::vec2(unit.position.x, unit.position.z), center) >=
                   kSpawnClearance;
        }
        for (const glm::vec2& q : placed) clear &= glm::distance(q, center) >= kItemSpacing;
        if (!fronted || !clear) continue;
        // The sampled ground inside a tunnel bore is the road below.
        if (TunnelBoreAt(city.terrain, center)) continue;
        const float baseY = groundY(center.x, center.y);
        scene->obstacles.push_back(Obstacle{
            AABB{glm::vec3(center.x - size.x * 0.5f, baseY, center.y - size.z * 0.5f),
                 glm::vec3(center.x + size.x * 0.5f, baseY + kSidewalkHeight + size.y,
                           center.y + size.z * 0.5f)},
            /*footprint=*/{},
            ObstacleKind::StreetFurniture});
        if (spec.model != StreetFixtureModel::None) {
          scene->obstacles.back().fixtureModel = spec.model;
          scene->obstacles.back().fixtureYaw = std::atan2(-inward.x, inward.y);
          scene->obstacles.back().fixtureBaseY = baseY + kSidewalkHeight;
        }
        if (kind == kLampPost) {
          // The thin obstacle is the physical pole. Its visible arm is a
          // fixture aimed out from the curb so the lamp hangs over the road.
          const glm::vec2 outward = -inward;
          const float yaw = std::atan2(outward.y, outward.x);
          scene->props.push_back(StreetProp{StreetPropKind::LampPost,
                                            glm::vec3(center.x, baseY + kSidewalkHeight, center.y),
                                            yaw, yaw});
        }
        placed.push_back(center);
      }
    }
  }
}

// Cover-sized street items (issue #153, roadmap 2.5): parked vehicles (sedans,
// SUVs and pickups) along the curb; on the sidewalk bus-stop benches,
// newsstands and planters; dumpsters tucked into alleys; and now and then a
// coach bus stopped in the middle of a street. Collision uses axis-aligned
// boxes between knee and head height: lower than kEyeHeight so a standing eye
// sees over them, taller than a foot probe so they still hide a low target.
// The bus is the exception: a full wall of a vehicle that blocks sight
// entirely. Tagged ObstacleKind::Cover, with no footprint (like the furniture).
// `climbable` vehicles get a walkable top and a ramp off one bumper (issue
// #40, AddClimbRamp) when the road beyond the bumper is clear.
struct CoverSpec {
  StreetFixtureModel model;
  bool climbable;
  // Extent along the curb, away from it, and tall (see StreetFixtureExtent).
  float Along() const { return StreetFixtureExtent(model).x; }
  float Depth() const { return StreetFixtureExtent(model).z; }
  float Height() const { return StreetFixtureExtent(model).y; }
};
enum CoverKind { kParkedCar, kBusStop, kNewsstand, kPlanter, kDumpster, kSuv, kPickup, kCoachBus };
constexpr CoverSpec kCoverSpecs[] = {
    {StreetFixtureModel::ParkedCar, true},
    {StreetFixtureModel::Bench, false},
    {StreetFixtureModel::Newsstand, false},
    {StreetFixtureModel::Planter, false},
    {StreetFixtureModel::Dumpster, false},
    {StreetFixtureModel::Suv, true},
    {StreetFixtureModel::Pickup, true},
    {StreetFixtureModel::CoachBus, false},
};
constexpr uint32_t kBusStream = 0x2b7a9c31u;

// Gap between an axis-aligned rect (XZ) and a convex polygon; 0 on overlap.
float RectPolygonGap(glm::vec2 lo, glm::vec2 hi, const std::vector<glm::vec2>& poly) {
  float best = std::numeric_limits<float>::infinity();
  const glm::vec2 mid = (lo + hi) * 0.5f;
  const glm::vec2 samples[] = {lo, hi, {lo.x, hi.y}, {hi.x, lo.y}, mid,
                               {mid.x, lo.y}, {mid.x, hi.y}, {lo.x, mid.y}, {hi.x, mid.y}};
  for (const glm::vec2& q : samples) best = std::min(best, DistanceToPolygon(q, poly));
  for (const glm::vec2& v : poly) {
    const glm::vec2 d = glm::max(glm::max(lo - v, v - hi), glm::vec2(0.0f));
    best = std::min(best, glm::length(d));
  }
  return best;
}

// A coach bus stopped in the middle of a local street: a seeded rarity (most
// maps have none, some one, a few two) on its own random stream, so a map
// with or without a bus keeps the same curb-side furniture except where the
// bus itself displaces a car. Candidates are every axis-aligned curb station
// whose street is a plain two-sided local street (a block or the map edge on
// the far side, no artery, no ramp), and the bus is centered on it with a
// walkable lane left on both sides and clear approaches at both ends. All
// candidates are collected first, then drawn from, so the choice does not
// depend on block order.
void EmitCoachBuses(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                    uint32_t seed, const GroundY& groundY,
                    const std::vector<std::vector<glm::vec2>>& buildings, float maxTilt,
                    float clearBehind, std::vector<glm::vec2>* placed) {
  Rng rng(seed ^ kBusStream);
  const float presence = rng.Float(0.0f, 1.0f);
  const int wanted = presence < 0.45f ? 0 : presence < 0.85f ? 1 : 2;
  if (wanted == 0) return;

  const CoverSpec& spec = kCoverSpecs[kCoachBus];
  const float half = scene->mapHalfExtent;
  const float lane = clearBehind + 0.2f;  // Walkable gap kept between bus and curb.
  const float minStreet = spec.Depth() + 2.0f * lane;
  const float maxStreet = c.streetWidth * c.streetWidthMax + 1.0f;  // Wider: a plaza or the artery.
  constexpr float kEndClearance = 3.0f;    // Open road beyond both bumpers.
  constexpr float kSpawnClearance = 5.0f;
  constexpr float kStationStep = 4.0f;

  struct Candidate {
    glm::vec2 lo, hi, center;
    bool alongX;
    glm::vec2 axisIn;
    float baseY;
  };
  std::vector<Candidate> candidates;
  for (const UrbanBlock& block : city.blocks) {
    const std::vector<glm::vec2>& poly = block.vertices;
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : poly) centroid += p;
    centroid /= static_cast<float>(poly.size());
    for (size_t e = 0; e < poly.size(); ++e) {
      const glm::vec2 a = poly[e], b = poly[(e + 1) % poly.size()];
      const float length = glm::distance(a, b);
      if (length < spec.Along() + 2.0f * kEndClearance) continue;
      const glm::vec2 dir = (b - a) / length;
      const bool alongX = std::fabs(dir.x) >= std::fabs(dir.y);
      const float tilt = alongX ? std::fabs(dir.y / dir.x) : std::fabs(dir.x / dir.y);
      if (tilt > maxTilt) continue;
      glm::vec2 inward(-dir.y, dir.x);
      if (glm::dot(inward, centroid - a) < 0.0f) inward = -inward;
      const glm::vec2 axisDir = alongX ? glm::vec2(dir.x < 0.0f ? -1.0f : 1.0f, 0.0f)
                                       : glm::vec2(0.0f, dir.y < 0.0f ? -1.0f : 1.0f);
      const glm::vec2 axisIn = alongX ? glm::vec2(0.0f, inward.y < 0.0f ? -1.0f : 1.0f)
                                      : glm::vec2(inward.x < 0.0f ? -1.0f : 1.0f, 0.0f);
      for (float along = spec.Along() * 0.5f + kEndClearance;
           along <= length - spec.Along() * 0.5f - kEndClearance; along += kStationStep) {
        const glm::vec2 curb = a + dir * along;
        // Street width: march out from the curb to the facing block. A rim
        // street (map edge opposite) or anything wider than a local street
        // is not a two-sided street.
        float width = 0.0f;
        bool facing = false;
        for (float d = 0.5f; d <= maxStreet; d += 0.25f) {
          const glm::vec2 q = curb - axisIn * d;
          if (!InsidePlayableArea(*scene, q.x, q.y)) break;
          bool inBlock = false;
          for (const UrbanBlock& other : city.blocks) {
            inBlock |= PointInConvexPolygon(q, other.vertices);
          }
          if (inBlock) {
            width = d;
            facing = true;
            break;
          }
        }
        if (!facing || width < minStreet) continue;
        const glm::vec2 center = curb - axisIn * (width * 0.5f);
        const glm::vec2 size = alongX ? glm::vec2(spec.Along(), spec.Depth())
                                      : glm::vec2(spec.Depth(), spec.Along());
        const glm::vec2 lo = center - size * 0.5f, hi = center + size * 0.5f;
        // The lane on both sides and the open road at both ends must also be
        // clear, so test the inflated rectangle against blocks and the highway.
        const glm::vec2 pad = alongX ? glm::vec2(kEndClearance, lane) : glm::vec2(lane, kEndClearance);
        const glm::vec2 plo = lo - pad, phi = hi + pad;
        if (std::max(std::max(std::fabs(plo.x), std::fabs(phi.x)),
                     std::max(std::fabs(plo.y), std::fabs(phi.y))) > half + 0.01f ||
            RectOffPlayable(*scene, plo, phi, -0.01f)) {
          continue;
        }
        const std::vector<glm::vec2> padded = {plo, {phi.x, plo.y}, phi, {plo.x, phi.y}};
        bool ok = true;
        for (const UrbanBlock& other : city.blocks) {
          ok &= !PolygonsOverlap(padded, other.vertices);
        }
        ok = ok && PolygonClearOfRoads(padded, city.streets.roads, 0.0f);
        // The sampled ground inside a tunnel bore is the road below; a car
        // on a street crossing the roof would drop into the tunnel.
        for (const TerrainTunnelSpec& tunnel : city.terrain.tunnels) {
          ok &= !PolygonsOverlap(padded, tunnel.Bore(city.terrain.walls));
        }
        if (!ok) continue;
        // Level ground under the whole footprint.
        const float baseY = groundY(center.x, center.y);
        const glm::vec2 pts[] = {lo, hi, {lo.x, hi.y}, {hi.x, lo.y}, center,
                                 {center.x, lo.y}, {center.x, hi.y}, {lo.x, center.y}, {hi.x, center.y}};
        for (const glm::vec2& q : pts) ok &= std::fabs(groundY(q.x, q.y) - baseY) < 0.05f;
        if (!ok) continue;
        for (const std::vector<glm::vec2>& footprint : buildings) {
          ok &= RectPolygonGap(lo, hi, footprint) >= lane;
        }
        for (const Obstacle& o : scene->obstacles) {
          if (!o.footprint.empty()) continue;
          const glm::vec2 olo(o.bounds.min.x, o.bounds.min.z), ohi(o.bounds.max.x, o.bounds.max.z);
          const std::vector<glm::vec2> rect = {olo, {ohi.x, olo.y}, ohi, {olo.x, ohi.y}};
          ok &= RectPolygonGap(lo, hi, rect) >= lane;
        }
        for (const Unit& unit : scene->units) {
          const glm::vec2 u(unit.position.x, unit.position.z);
          const glm::vec2 d = glm::max(glm::max(lo - u, u - hi), glm::vec2(0.0f));
          ok &= glm::length(d) >= kSpawnClearance;
        }
        for (const TerrainWall& wall : scene->terrainWalls) {
          for (const TerrainAccess& access : wall.accesses) {
            for (const glm::vec3& end : {access.bottom, access.top}) {
              const glm::vec2 d = glm::max(glm::max(lo - glm::vec2(end.x, end.z),
                                                    glm::vec2(end.x, end.z) - hi),
                                           glm::vec2(0.0f));
              ok &= glm::length(d) >= 2.5f;
            }
          }
        }
        if (!ok) continue;
        candidates.push_back({lo, hi, center, alongX, axisIn, baseY});
      }
    }
  }
  if (candidates.empty()) return;

  // Two buses never share a street stretch; a few deterministic re-draws
  // then give up rather than cram them together.
  std::vector<glm::vec2> chosen;
  for (int bus = 0; bus < wanted; ++bus) {
    for (int attempt = 0; attempt < 6; ++attempt) {
      const Candidate& pick = candidates[rng.Int(0, static_cast<int>(candidates.size()) - 1)];
      bool apart = true;
      for (const glm::vec2& q : chosen) apart &= glm::distance(q, pick.center) >= 2.0f * spec.Along();
      if (!apart) continue;
      scene->obstacles.push_back(Obstacle{
          AABB{glm::vec3(pick.lo.x, pick.baseY, pick.lo.y),
               glm::vec3(pick.hi.x, pick.baseY + kGradeY + spec.Height(), pick.hi.y)},
          /*footprint=*/{},
          ObstacleKind::Cover});
      Obstacle& item = scene->obstacles.back();
      item.fixtureModel = spec.model;
      item.fixtureYaw = std::atan2(-pick.axisIn.x, pick.axisIn.y);
      item.fixtureBaseY = pick.baseY + kGradeY;
      chosen.push_back(pick.center);
      placed->push_back(pick.center);
      break;
    }
  }
}

constexpr uint32_t kWreckStream = 0x9e41c7b3u;

// Vehicles abandoned on the arteries (issue #153 follow-up): the main artery
// and its branching avenue carry a coach bus now and then (more often than a
// local street does) and clusters of cars in disarray: any heading, upright,
// overturned on the roof or lying on a side. Own random stream, so the curb
// furniture of a seed is untouched. Only pavement at road grade qualifies
// (a flat stretch of the overpass deck counts too, never a ramp), and every
// wreck is an arbitrarily rotated convex footprint with bounds that follow the
// rolled body. Each wreck keeps the free-standing rules of the other cover:
// level ground, a gap to every obstacle and wreck, clear of the spawn rows
// and of stair flights; a bus also leaves a walkable lane beside it to both
// curbs. Draws are made per attempt whether or not it is accepted.
void EmitArteryWrecks(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                      uint32_t seed, const GroundY& groundY, float clearBehind,
                      std::vector<glm::vec2>* placed) {
  Rng rng(seed ^ kWreckStream);
  const HighwayPlan& plan = city.highway;
  const float half = scene->mapHalfExtent;
  const float lane = clearBehind + 0.2f;

  struct Road {
    glm::vec2 origin, dir, normal;
    float s0, s1, width;
    bool branch;
  };
  std::vector<Road> roads;
  roads.push_back({plan.artery.origin, plan.artery.dir, plan.artery.normal, plan.artery.sMin,
                   plan.artery.sMax, c.arteryWidth, false});
  if (plan.hasBranch) {
    roads.push_back({plan.branch.start, plan.branch.dir,
                     glm::vec2(-plan.branch.dir.y, plan.branch.dir.x), 0.0f, plan.branch.length,
                     plan.branch.width, true});
  }
  const auto liftAt = [&](const Road& road, glm::vec2 p) {
    const float s = glm::dot(p - road.origin, road.dir);
    if (s < road.s0 || s > road.s1) return -1.0f;
    return road.branch ? BranchElevationAt(plan, city.terrain, c, s)
                       : ArteryElevationAt(plan, city.terrain, c, s);
  };
  // World height of the road surface at `p` (the deck when lifted).
  const auto surfaceY = [&](const Road& road, glm::vec2 p) {
    return HighwayGradeAt(city.terrain, p, road.dir, road.branch) + liftAt(road, p);
  };

  // Accepts or rejects one vehicle laid on `road`; pushes it when accepted.
  const auto place = [&](const Road& road, StreetFixtureModel model, float s, float lateral,
                         float yaw, float roll, bool bus) {
    const glm::vec3 extent = StreetFixtureExtent(model);
    const bool onSide = std::fabs(std::sin(roll)) > 0.5f;
    const float length = extent.x;
    const float width = onSide ? extent.y : extent.z;
    const float height = onSide ? extent.z : extent.y;
    const glm::vec2 center = road.origin + road.dir * s + road.normal * lateral;
    const glm::vec2 heading(std::cos(yaw), std::sin(yaw));
    const glm::vec2 side(-heading.y, heading.x);
    std::vector<glm::vec2> poly = {center - heading * (length * 0.5f) - side * (width * 0.5f),
                                   center + heading * (length * 0.5f) - side * (width * 0.5f),
                                   center + heading * (length * 0.5f) + side * (width * 0.5f),
                                   center - heading * (length * 0.5f) + side * (width * 0.5f)};
    if (PolygonSignedArea(poly) < 0.0f) std::reverse(poly.begin(), poly.end());

    // Wholly on at-grade pavement; a bus also keeps a lane to both curbs.
    const float edge = road.width * 0.5f - (bus ? lane : 0.3f);
    glm::vec2 lo(1e9f), hi(-1e9f);
    bool onGround = false, onDeck = false;
    for (const glm::vec2& p : poly) {
      if (std::fabs(glm::dot(p - road.origin, road.normal)) > edge) return false;
      const float lift = liftAt(road, p);
      if (lift < 0.0f) return false;
      if (lift < kGradeY + 0.02f) {
        onGround = true;
      } else {
        onDeck = true;
      }
      lo = glm::min(lo, p);
      hi = glm::max(hi, p);
    }
    if (std::max(std::max(std::fabs(lo.x), std::fabs(hi.x)),
                 std::max(std::fabs(lo.y), std::fabs(hi.y))) > half - 0.6f ||
        RectOffPlayable(*scene, lo, hi, 0.6f)) {
      return false;
    }
    // Level ground under the footprint, or a flat stretch of deck: wholly on
    // one or the other, never straddling a ramp foot.
    if (onGround && onDeck) return false;
    if (onDeck) {
      // Keep the narrow on-ramp, and the deck where it merges, passable.
      if (road.branch) return false;
      if (plan.hasBranch) {
        for (const glm::vec2& p : poly) {
          const float along = std::clamp(glm::dot(p - plan.branch.start, plan.branch.dir), 0.0f,
                                         plan.branch.length);
          const glm::vec2 nearest = plan.branch.start + plan.branch.dir * along;
          if (glm::distance(p, nearest) < plan.branch.width * 0.5f + 6.0f) return false;
        }
      }
    }
    const auto levelAt = [&](glm::vec2 q) {
      return onDeck ? surfaceY(road, q) - kGradeY : groundY(q.x, q.y);
    };
    const float baseY = levelAt(center);
    if (baseY < scene->ground.waterLevel) return false;
    std::vector<glm::vec2> pts = poly;
    pts.push_back(center);
    for (size_t i = 0; i < poly.size(); ++i) pts.push_back((poly[i] + poly[(i + 1) % 4]) * 0.5f);
    for (const glm::vec2& q : pts) {
      if (std::fabs(levelAt(q) - baseY) >= 0.05f) return false;
    }

    const auto gap = [&](const std::vector<glm::vec2>& other) {
      if (PolygonsOverlap(poly, other)) return 0.0f;
      float best = std::numeric_limits<float>::infinity();
      for (const glm::vec2& p : poly) best = std::min(best, DistanceToPolygon(p, other));
      for (const glm::vec2& p : other) best = std::min(best, DistanceToPolygon(p, poly));
      return best;
    };
    for (const Obstacle& o : scene->obstacles) {
      const bool wreckOrBus = o.kind == ObstacleKind::Cover && !o.footprint.empty();
      const float need = !IsStreetFixture(o.kind) ? 0.05f
                         : bus || o.fixtureModel == StreetFixtureModel::CoachBus ? lane
                         : wreckOrBus                                           ? 0.3f
                                                                                : 0.9f;
      if (gap(ObstacleFootprint(o)) < need) return false;
    }
    for (const Unit& unit : scene->units) {
      if (DistanceToPolygon(glm::vec2(unit.position.x, unit.position.z), poly) < 5.0f) return false;
    }
    for (const TerrainWall& wall : scene->terrainWalls) {
      for (const TerrainAccess& access : wall.accesses) {
        for (const glm::vec3& end : {access.bottom, access.top}) {
          if (DistanceToPolygon(glm::vec2(end.x, end.z), poly) < 2.5f) return false;
        }
      }
    }

    scene->obstacles.push_back(Obstacle{
        AABB{glm::vec3(lo.x, baseY, lo.y), glm::vec3(hi.x, baseY + kGradeY + height, hi.y)},
        poly, ObstacleKind::Cover});
    Obstacle& item = scene->obstacles.back();
    item.fixtureModel = model;
    item.fixtureYaw = yaw;
    item.fixtureBaseY = baseY + kGradeY;
    item.fixtureRoll = roll;
    // On the deck the car also stops figures walking through it, on every
    // deck patch it overlaps.
    if (onDeck) {
      for (WalkSurface& span : scene->walkSurfaces) {
        if (!span.overpass) continue;
        std::vector<glm::vec2> patch;
        for (const glm::vec3& v : span.vertices) patch.emplace_back(v.x, v.z);
        if (PolygonSignedArea(patch) < 0.0f) std::reverse(patch.begin(), patch.end());
        if (PolygonsOverlap(poly, patch)) span.blockers.push_back(poly);
      }
    }
    placed->push_back(center);
    return true;
  };

  // The artery bus: a coach jackknifed across the lanes, askew but never so
  // far round that it closes the road to the curbs. Likelier than on a local
  // street (those draw 55% for at least one).
  {
    const bool wanted = rng.Float(0.0f, 1.0f) < 0.7f;
    const Road& road = roads[0];
    const float slack = road.width * 0.5f;
    for (int attempt = 0; attempt < 24; ++attempt) {
      const float s = rng.Float(road.s0 + 10.0f, road.s1 - 10.0f);
      const float lateral = rng.Float(-slack * 0.4f, slack * 0.4f);
      const float turn = rng.Float(-0.9f, 0.9f);
      const bool flip = rng.Chance(0.5f);
      if (!wanted) continue;
      const float yaw = std::atan2(road.dir.y, road.dir.x) + turn + (flip ? kPi : 0.0f);
      if (place(road, StreetFixtureModel::CoachBus, s, lateral, yaw, 0.0f, true)) break;
    }
  }

  // Car clusters: a pile-up of one to four vehicles around an anchor.
  for (const Road& road : roads) {
    const int clusters = road.branch ? 2 : 4;
    for (int cluster = 0; cluster < clusters; ++cluster) {
      const float anchor = rng.Float(road.s0 + 6.0f, road.s1 - 6.0f);
      const float anchorLateral = rng.Float(-1.0f, 1.0f) * (road.width * 0.5f - 2.5f);
      const int count = rng.Int(1, 4);
      for (int i = 0; i < count; ++i) {
        const float s = anchor + rng.Float(-5.0f, 5.0f);
        const float lateral = anchorLateral + rng.Float(-2.5f, 2.5f);
        const float modelRoll = rng.Float(0.0f, 1.0f);
        const float rollRoll = rng.Float(0.0f, 1.0f);
        const float headingRoll = rng.Float(0.0f, 1.0f);
        const float headingFree = rng.Float(0.0f, 2.0f * kPi);
        const float headingJitter = rng.Float(-0.35f, 0.35f);
        const bool flip = rng.Chance(0.5f);
        const StreetFixtureModel model = modelRoll < 0.5f   ? StreetFixtureModel::ParkedCar
                                         : modelRoll < 0.75f ? StreetFixtureModel::Suv
                                                             : StreetFixtureModel::Pickup;
        const float roll = rollRoll < 0.55f ? 0.0f
                           : rollRoll < 0.75f ? kPi
                           : rollRoll < 0.875f ? 0.5f * kPi
                                               : -0.5f * kPi;
        // Mostly roughly along the lanes, the rest at any angle.
        const float yaw = headingRoll < 0.5f
                              ? std::atan2(road.dir.y, road.dir.x) + headingJitter + (flip ? kPi : 0.0f)
                              : headingFree;
        place(road, model, s, lateral, yaw, roll, false);
      }
    }
  }
}

// Placement keeps every walkable thing walkable: sidewalk items leave
// 2 * kAgentRadius behind them, dumpsters leave a lane beside them, cars sit
// in the street outside every block and off the highway, and nothing lands
// on sloped ground, another obstacle or the spawn rows. Every random draw
// happens per station whether or not it is accepted.
void EmitCoverItems(Scene* scene, const CityPlan& city, const std::vector<Parcel>& parcels,
                    const MapGeneratorConfig& c, uint32_t seed, const GroundY& groundY) {
  Rng rng(seed ^ kCoverStream);
  if (!FurnitureEnabled(c)) return;

  // The approach to every enterable building's front and rear doorway: a
  // bench or newsstand squeezed against the wall in front of a door would
  // leave less than a body width to get in, sealing the building.
  std::vector<std::vector<glm::vec2>> doorBays;
  for (const Building& b : scene->buildings) {
    if (!b.enterable) continue;
    // Full outline (b.obstacle is one slab piece on a roof-access building).
    const std::vector<glm::vec2>& fp =
        b.footprint.size() >= 3 ? b.footprint : scene->obstacles[b.obstacle].footprint;
    const auto addBay = [&](int edge, float u0, float u1) {
      if (edge < 0 || fp.size() < 3) return;
      const size_t e = static_cast<size_t>(edge) % fp.size();
      const glm::vec2 a = fp[e], q = fp[(e + 1) % fp.size()];
      const float len = glm::distance(a, q);
      if (len < 1e-3f) return;
      const glm::vec2 dir = (q - a) / len;
      const glm::vec2 out(dir.y, -dir.x);
      const float margin = 2.0f * constants::kAgentRadius;
      const float depth = 4.0f * constants::kAgentRadius;
      const glm::vec2 p0 = a + dir * (u0 - margin), p1 = a + dir * (u1 + margin);
      doorBays.push_back({p0, p0 + out * depth, p1 + out * depth, p1});  // Counter-clockwise.
    };
    if (fp.size() >= 3) {
      const int front = parcels[b.parcel].frontageEdge;
      const float len = glm::distance(fp[static_cast<size_t>(front) % fp.size()],
                                      fp[(static_cast<size_t>(front) + 1) % fp.size()]);
      addBay(front, 0.5f * (len - b.doorWidth), 0.5f * (len + b.doorWidth));
    }
    addBay(b.rearEdge, b.rearU0, b.rearU1);
  }

  // One full outline per generated building (see EmitStreetFurniture: the
  // split roof slab must not change the fronted/clearance probes).
  std::vector<std::vector<glm::vec2>> buildings;
  std::vector<char> outlined(scene->buildings.size(), 0);
  for (const Obstacle& o : scene->obstacles) {
    if (o.footprint.empty()) continue;
    if (o.building >= 0 && !scene->buildings[o.building].footprint.empty()) {
      if (!outlined[o.building]) {
        outlined[o.building] = 1;
        buildings.push_back(scene->buildings[o.building].footprint);
      }
      continue;
    }
    buildings.push_back(o.footprint);
  }
  const float half = scene->mapHalfExtent;
  constexpr float kCornerMargin = 4.8f;  // Past the crossing: clear of signals and a car's length.
  constexpr float kCurbGap = 0.30f;      // Parked cars stand a little off the curb.
  constexpr float kEdgeInset = 0.10f;
  constexpr float kMaxTilt = 0.12f;      // Curb-aligned items skip skewed edges; dumpsters need only fit.
  constexpr float kSpawnClearance = 4.0f;
  constexpr float kItemSpacing = 3.0f;
  const float clearBehind = 2.0f * constants::kAgentRadius;

  std::vector<glm::vec2> placed;
  EmitCoachBuses(scene, city, c, seed, groundY, buildings, kMaxTilt, clearBehind, &placed);
  for (const UrbanBlock& block : city.blocks) {
    const std::vector<glm::vec2>& poly = block.vertices;
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : poly) centroid += p;
    centroid /= static_cast<float>(poly.size());
    for (size_t e = 0; e < poly.size(); ++e) {
      const glm::vec2 a = poly[e], b = poly[(e + 1) % poly.size()];
      const float length = glm::distance(a, b);
      if (length < 2.0f * kCornerMargin) continue;
      const glm::vec2 dir = (b - a) / length;
      const bool alongX = std::fabs(dir.x) >= std::fabs(dir.y);
      const float tilt = alongX ? std::fabs(dir.y / dir.x) : std::fabs(dir.x / dir.y);
      glm::vec2 inward(-dir.y, dir.x);
      if (glm::dot(inward, centroid - a) < 0.0f) inward = -inward;
      // The edge's exact axes, so the boxes sit square to the street.
      const glm::vec2 axisDir = alongX ? glm::vec2(dir.x < 0.0f ? -1.0f : 1.0f, 0.0f)
                                       : glm::vec2(0.0f, dir.y < 0.0f ? -1.0f : 1.0f);
      const glm::vec2 axisIn = alongX ? glm::vec2(0.0f, inward.y < 0.0f ? -1.0f : 1.0f)
                                      : glm::vec2(inward.x < 0.0f ? -1.0f : 1.0f, 0.0f);

      float along = kCornerMargin + rng.Float(0.0f, 3.0f);
      while (along < length - kCornerMargin) {
        const glm::vec2 curb = a + dir * along;
        const float roll = rng.Float(0.0f, 1.0f);
        const float lateralSign = rng.Chance(0.5f) ? 1.0f : -1.0f;
        // More candidates than final items: clearance rejects most busy
        // sidewalk sites. A sparse scan often left a whole city benchless.
        along += rng.Float(3.0f, 5.0f);

        const glm::vec2 probe = curb + inward * (c.sidewalkWidth + 0.5f * c.buildingDepth);
        bool fronted = false;
        for (const std::vector<glm::vec2>& footprint : buildings) {
          fronted |= PointInConvexPolygon(probe, footprint);
        }
        int kind;
        if (fronted) {
          // The vehicle band splits by model, so adding SUVs and pickups left
          // every non-vehicle station exactly where it was.
          if (roll < 0.20f) kind = kParkedCar;
          else if (roll < 0.29f) kind = kSuv;
          else if (roll < 0.35f) kind = kPickup;
          else if (roll < 0.50f) kind = kPlanter;
          else if (roll < 0.80f) kind = kBusStop;
          else if (roll < 0.95f) kind = kNewsstand;
          else continue;
        } else if (roll < 0.6f) {
          kind = kDumpster;
        } else {
          continue;
        }
        // Cars and benches sit square to a curb. Dumpsters can stand square
        // inside a skewed alley too, provided the footprint and lane fit.
        if (kind != kDumpster && tilt > kMaxTilt) continue;
        const CoverSpec& spec = kCoverSpecs[kind];
        const bool vehicle = IsCurbVehicle(spec.model);
        // Alley mouths rarely line up with a random station. Search either
        // side of it deterministically before discarding a dumpster; every
        // candidate still passes the same wall, lane and obstacle checks.
        const float offsets[] = {lateralSign, 0.0f, -lateralSign,
                                  2.0f * lateralSign, -2.0f * lateralSign};
        for (int attempt = 0; attempt < (kind == kDumpster ? 5 : 1); ++attempt) {
          glm::vec2 center;
          float surface = kSidewalkHeight;
          if (vehicle) {
            center = curb - axisIn * (kCurbGap + spec.Depth() * 0.5f);
            surface = kGradeY;
          } else if (kind == kDumpster) {
            center = curb + axisIn * (c.sidewalkWidth + 0.3f + spec.Depth() * 0.5f) +
                     axisDir * offsets[attempt];
          } else {
            center = curb + axisIn * (kEdgeInset + spec.Depth() * 0.5f);
          }
          const glm::vec2 size = alongX ? glm::vec2(spec.Along(), spec.Depth())
                                        : glm::vec2(spec.Depth(), spec.Along());
          const glm::vec2 lo = center - size * 0.5f, hi = center + size * 0.5f;
          if (std::max(std::max(std::fabs(lo.x), std::fabs(hi.x)),
                       std::max(std::fabs(lo.y), std::fabs(hi.y))) > half - 0.6f ||
              RectOffPlayable(*scene, lo, hi, 0.6f)) {
            continue;
          }

          // Level ground only: no ramps, steps or retaining walls underfoot.
          const glm::vec2 pts[] = {lo, hi, {lo.x, hi.y}, {hi.x, lo.y}, center};
          const float baseY = groundY(center.x, center.y);
          bool ok = true;
          for (const glm::vec2& q : pts) ok &= std::fabs(groundY(q.x, q.y) - baseY) < 0.05f;
          if (!ok) continue;

          if (vehicle) {
            for (const glm::vec2& q : pts) {
              for (const UrbanBlock& other : city.blocks) {
                ok &= !PointInConvexPolygon(q, other.vertices, 0.05f);
              }
            }
            const std::vector<glm::vec2> rect = {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
            ok = ok && PolygonClearOfRoads(rect, city.streets.roads, 0.0f);
          } else {
            for (const std::vector<glm::vec2>& footprint : buildings) {
              const float gap = RectPolygonGap(lo, hi, footprint);
              ok &= kind == kDumpster ? gap >= 0.05f : gap >= clearBehind - 0.001f;
            }
          }
          if (!ok) continue;
          if (kind == kDumpster) {
            // An alley, not an open lot: a wall within reach, and a lane of
            // 2 * kAgentRadius (+ margin) left beside the dumpster on one side.
            float wall = std::numeric_limits<float>::infinity();
            for (const std::vector<glm::vec2>& footprint : buildings) {
              wall = std::min(wall, DistanceToPolygon(center, footprint));
            }
            if (wall > 2.2f) continue;
            bool lane = false;
            const float laneWidth = clearBehind + 0.2f;
            const glm::vec2 laneSize = alongX
                ? glm::vec2(laneWidth, spec.Depth() + 2.0f * clearBehind)
                : glm::vec2(spec.Depth() + 2.0f * clearBehind, laneWidth);
            for (const float side : {-1.0f, 1.0f}) {
              const glm::vec2 beside = center + axisDir *
                  (side * (spec.Along() * 0.5f + laneWidth * 0.5f + 0.05f));
              const glm::vec2 laneLo = beside - laneSize * 0.5f;
              const glm::vec2 laneHi = beside + laneSize * 0.5f;
              const std::vector<glm::vec2> corridor = {
                  laneLo, {laneHi.x, laneLo.y}, laneHi, {laneLo.x, laneHi.y}};
              bool laneClear = true;
              // Check the entire lane, including a body length beyond both
              // ends. Three probes alongside the bin miss diagonal walls
              // that close its exit, and poles can obstruct the lane too.
              for (const Obstacle& other : scene->obstacles) {
                laneClear &= !PolygonsOverlap(corridor, ObstacleFootprint(other));
              }
              lane |= laneClear;
            }
            if (!lane) continue;
          }
          // Never on a stoop, platform or a parked car's ramp: clear of every
          // walk surface that is not far overhead, nor in a doorway's approach.
          {
            const std::vector<glm::vec2> rect = {lo, {hi.x, lo.y}, hi, {lo.x, hi.y}};
            for (const std::vector<glm::vec2>& bay : doorBays) ok &= !PolygonsOverlap(rect, bay);
            for (const WalkSurface& surface : scene->walkSurfaces) {
              if (surface.vertices.size() < 3) continue;
              float lowest = surface.vertices.front().y;
              float highest = lowest;
              for (const glm::vec3& v : surface.vertices) {
                lowest = std::min(lowest, v.y);
                highest = std::max(highest, v.y);
              }
              if (lowest > baseY + constants::kMinDeckHeadroom) continue;
              // A flat surface level with the item's base (a tunnel roof) is
              // what it stands on, not something to keep clear of.
              if (highest - lowest < 0.05f && std::fabs(lowest - baseY) < 0.05f) continue;
              std::vector<glm::vec2> xz;
              for (const glm::vec3& v : surface.vertices) xz.emplace_back(v.x, v.z);
              ok &= RectPolygonGap(lo, hi, xz) >= 0.05f;
            }
            if (!ok) continue;
          }
          // Against everything else already placed (terrain walls, stairs,
          // furniture, signal poles, a stopped bus): no overlap, a body width
          // from the small fixtures so they never pinch the sidewalk, and a
          // walkable lane between a parked vehicle and the bus beside it.
          for (const Obstacle& o : scene->obstacles) {
            if (!o.footprint.empty()) continue;  // Buildings: handled above.
            const glm::vec2 olo(o.bounds.min.x, o.bounds.min.z), ohi(o.bounds.max.x, o.bounds.max.z);
            const bool fixture = IsStreetFixture(o.kind);
            const float gap = !fixture ? 0.05f
                              : !vehicle ? 0.9f
                              : o.fixtureModel == StreetFixtureModel::CoachBus ? clearBehind + 0.2f
                                                                               : 0.2f;
            const std::vector<glm::vec2> rect = {olo, {ohi.x, olo.y}, ohi, {olo.x, ohi.y}};
            ok &= RectPolygonGap(lo, hi, rect) >= gap;
          }
          for (const Unit& unit : scene->units) {
            ok &= glm::distance(glm::vec2(unit.position.x, unit.position.z), center) >=
                  kSpawnClearance;
          }
          for (const glm::vec2& q : placed) ok &= glm::distance(q, center) >= kItemSpacing;
          // Stair flights up the terrain walls keep their approach open.
          for (const TerrainWall& wall : scene->terrainWalls) {
            for (const TerrainAccess& access : wall.accesses) {
              for (const glm::vec3& end : {access.bottom, access.top}) {
                const glm::vec2 d = glm::max(glm::max(lo - glm::vec2(end.x, end.z),
                                                      glm::vec2(end.x, end.z) - hi),
                                             glm::vec2(0.0f));
                ok &= glm::length(d) >= 2.5f;
              }
            }
          }
          if (!ok) continue;

          scene->obstacles.push_back(Obstacle{
              AABB{glm::vec3(lo.x, baseY, lo.y),
                   glm::vec3(hi.x, baseY + surface + spec.Height(), hi.y)},
              /*footprint=*/{},
              ObstacleKind::Cover});
          Obstacle& item = scene->obstacles.back();
          item.fixtureModel = spec.model;
          item.fixtureYaw = std::atan2(-axisIn.x, axisIn.y);
          item.fixtureBaseY = baseY + surface;
          placed.push_back(center);
          if (spec.climbable) {
            // Ramp off whichever bumper has level, open road beyond it (the
            // first that fits, in the curb's direction first); none if neither.
            const float run = (surface + spec.Height()) / kClimbRampSlope;
            for (const glm::vec2 end : {axisDir, -axisDir}) {
              glm::vec2 rlo = lo, rhi = hi;
              if (end.x > 0.0f) { rlo.x = hi.x; rhi.x = hi.x + run; }
              if (end.x < 0.0f) { rhi.x = lo.x; rlo.x = lo.x - run; }
              if (end.y > 0.0f) { rlo.y = hi.y; rhi.y = hi.y + run; }
              if (end.y < 0.0f) { rhi.y = lo.y; rlo.y = lo.y - run; }
              if (std::max(std::max(std::fabs(rlo.x), std::fabs(rhi.x)),
                           std::max(std::fabs(rlo.y), std::fabs(rhi.y))) > half - 0.6f ||
                  RectOffPlayable(*scene, rlo, rhi, 0.6f)) {
                continue;
              }
              const std::vector<glm::vec2> rect = {rlo, {rhi.x, rlo.y}, rhi, {rlo.x, rhi.y}};
              bool fits = true;
              for (const glm::vec2& q : rect) {
                fits &= std::fabs(groundY(q.x, q.y) - baseY) < 0.05f;
                for (const UrbanBlock& other : city.blocks) {
                  fits &= !PointInConvexPolygon(q, other.vertices, 0.05f);
                }
              }
              fits = fits && PolygonClearOfRoads(rect, city.streets.roads, 0.0f);
              for (size_t oi = 0; oi + 1 < scene->obstacles.size() && fits; ++oi) {
                fits &= RectPolygonGap(rlo, rhi, ObstacleFootprint(scene->obstacles[oi])) >= 0.05f;
              }
              for (const WalkSurface& other : scene->walkSurfaces) {
                if (!fits) break;
                if (other.vertices.size() < 3) continue;
                float lowest = other.vertices.front().y;
                float highest = lowest;
                for (const glm::vec3& v : other.vertices) {
                  lowest = std::min(lowest, v.y);
                  highest = std::max(highest, v.y);
                }
                if (lowest > baseY + constants::kMinDeckHeadroom) continue;
                if (highest - lowest < 0.05f && std::fabs(lowest - baseY) < 0.05f) continue;
                std::vector<glm::vec2> xz;
                for (const glm::vec3& v : other.vertices) xz.emplace_back(v.x, v.z);
                fits &= RectPolygonGap(rlo, rhi, xz) >= 0.05f;
              }
              for (const Unit& unit : scene->units) {
                const glm::vec2 u(unit.position.x, unit.position.z);
                fits &= glm::length(glm::max(glm::max(rlo - u, u - rhi), glm::vec2(0.0f))) >=
                        kSpawnClearance;
              }
              if (!fits) continue;
              AddClimbRamp(scene, static_cast<int>(scene->obstacles.size()) - 1, end);
              break;
            }
          }
          break;
        }
      }
    }
  }
  EmitArteryWrecks(scene, city, c, seed, groundY, clearBehind, &placed);
}

// Centerline param range of a local street cut: clipped to the map square
// and to its side of the artery corridor (the same clips the street-surface
// emitter makes), so junction tests run against the street's real extent.
bool CutParamRange(const StreetCut& cut, const ArterySpec& artery, const MapGeneratorConfig& c,
                   float half, float* t0, float* t1) {
  ClipLineToSquare(cut.origin, cut.dir, half, t0, t1);
  if (cut.blockSplit && cut.gaps.size() == 2) {
    *t0 = std::max(*t0, cut.gaps[0].second);
    *t1 = std::min(*t1, cut.gaps[1].first);
  }
  const glm::vec2 n = artery.normal * static_cast<float>(cut.side);
  const float dMin = static_cast<float>(cut.side) * glm::dot(artery.normal, artery.origin) +
                     c.arteryWidth * 0.5f - 0.2f;
  const float originD = glm::dot(n, cut.origin);
  const float dirD = glm::dot(n, cut.dir);
  if (std::fabs(dirD) < 1e-6f) {
    if (originD < dMin) return false;
  } else {
    const float tCross = (dMin - originD) / dirD;
    if (dirD > 0.0f) {
      *t0 = std::max(*t0, tCross);
    } else {
      *t1 = std::min(*t1, tCross);
    }
  }
  return *t1 > *t0;
}

// Traffic lights and signage (issue #150, roadmap 2.6), all visual-only
// Scene::props: traffic lights on the corners of four-arm local crossings,
// a per-junction draw of lights vs. stop/yield signs where a street tees
// into the artery corridor, and street-name signs on block corners.
void EmitTrafficControl(Scene* scene, const CityPlan& city, const MapGeneratorConfig& c,
                        uint32_t seed, const GroundY& groundY) {
  if (!FurnitureEnabled(c)) return;
  Rng rng(seed ^ kTrafficStream);
  const ArterySpec& artery = city.highway.artery;
  const float half = scene->mapHalfExtent;

  // Validity checks consume no rng, so a rejected corner (off-map, inside a
  // building, crowding another prop) never reshuffles later draws.
  std::vector<glm::vec2> placed;
  auto propY = [&](glm::vec2 p) {
    for (const UrbanBlock& block : city.blocks) {
      if (PointInConvexPolygon(p, block.vertices)) return groundY(p.x, p.y) + kSidewalkHeight;
    }
    return groundY(p.x, p.y) + kGradeY;
  };
  // Signals and signs stand on the sidewalk corner, not where the street
  // geometry estimates it: snap to the nearest block corner, nudged inward.
  auto snapToCorner = [&](glm::vec2 p, glm::vec2* out) {
    float best = 3.5f;
    bool found = false;
    for (const UrbanBlock& block : city.blocks) {
      glm::vec2 centroid(0.0f);
      for (const glm::vec2& v : block.vertices) centroid += v;
      centroid /= static_cast<float>(block.vertices.size());
      for (const glm::vec2& v : block.vertices) {
        const float d = glm::distance(p, v);
        if (d >= best) continue;
        best = d;
        *out = v + glm::normalize(centroid - v) * 0.5f;
        found = true;
      }
    }
    return found;
  };
  auto add = [&](StreetPropKind kind, glm::vec2 p, float yaw, float secondaryYaw) {
    if (kind != StreetPropKind::StreetNameSign && !snapToCorner(p, &p)) return;
    if (!InsidePlayableArea(*scene, p.x, p.y, 0.5f)) return;
    if (scene->ground.Depth(p.x, p.y) > 0) return;
    if (TunnelBoreAt(city.terrain, p)) return;  // The sampled ground there is the road below.
    for (const Obstacle& o : scene->obstacles) {
      if (p.x < o.bounds.min.x - 0.4f || p.x > o.bounds.max.x + 0.4f ||
          p.y < o.bounds.min.z - 0.4f || p.y > o.bounds.max.z + 0.4f) {
        continue;
      }
      if (DistanceToPolygon(p, ObstacleFootprint(o)) < 0.4f) return;
    }
    for (const glm::vec2& q : placed) {
      if (glm::distance(p, q) < 1.0f) return;
    }
    const float y = propY(p);
    scene->props.push_back(StreetProp{kind, glm::vec3(p.x, y, p.y), yaw, secondaryYaw});
    // The pole is solid: a thin obstacle hidden inside the rendered pole
    // (heights match BuildStreetPropParts) so units can't walk through it.
    const float post = 0.06f;
    const float height = kind == StreetPropKind::TrafficLight   ? 3.1f
                         : kind == StreetPropKind::StreetNameSign ? 2.5f
                                                                  : 2.2f;
    scene->obstacles.push_back(Obstacle{
        AABB{glm::vec3(p.x - post * 0.5f, y, p.y - post * 0.5f),
             glm::vec3(p.x + post * 0.5f, y + height, p.y + post * 0.5f)},
        /*footprint=*/{},
        ObstacleKind::StreetFurniture});
    placed.push_back(p);
  };
  const std::vector<StreetCut>& cuts = city.streets.cuts;
  std::vector<float> lo(cuts.size()), hi(cuts.size());
  std::vector<char> valid(cuts.size());
  for (size_t i = 0; i < cuts.size(); ++i) {
    valid[i] = CutParamRange(cuts[i], artery, c, half, &lo[i], &hi[i]) ? 1 : 0;
  }

  // Four-arm crossings between two streets of one side (the wide branch
  // corridor counts as a street). A smaller street crossing a larger one
  // (avenue or branch corridor) always gets a signal; two streets of the same
  // class get one 20% of the time. Either way only one street is signalled:
  // a head on the sidewalk corner facing each approach of the smaller street.
  constexpr float kInteriorMargin = 1.5f;
  constexpr float kCornerSetback = 0.55f;  // Post stands just off the pavement corner.
  for (size_t i = 0; i < cuts.size(); ++i) {
    for (size_t j = i + 1; j < cuts.size(); ++j) {
      // Drawn before any rejection so a skipped crossing never reshuffles
      // the rest.
      const bool minorLight = rng.Chance(0.2f);
      if (!valid[i] || !valid[j] || cuts[i].side != cuts[j].side) continue;
      const auto rank = [](UrbanStreetClass cls) {
        return cls == UrbanStreetClass::Cross ? 0 : 1;
      };
      const int ri = rank(cuts[i].cls), rj = rank(cuts[j].cls);
      if (ri == rj && !minorLight) continue;
      // The street whose approaches carry the heads: the smaller one.
      const bool signalI = ri <= rj;
      // An elevated seed's branch corridor carries a ramp overhead: no posts
      // under it.
      if (city.highway.elevated && (cuts[i].cls == UrbanStreetClass::Highway ||
                                    cuts[j].cls == UrbanStreetClass::Highway)) {
        continue;
      }
      const glm::vec2 d1 = cuts[i].dir, d2 = cuts[j].dir;
      const float denom = d1.x * d2.y - d1.y * d2.x;
      if (std::fabs(denom) < 1e-4f) continue;
      const glm::vec2 rel = cuts[j].origin - cuts[i].origin;
      const float ti = (rel.x * d2.y - rel.y * d2.x) / denom;
      const float tj = (rel.x * d1.y - rel.y * d1.x) / denom;
      if (ti < lo[i] + kInteriorMargin || ti > hi[i] - kInteriorMargin) continue;
      if (tj < lo[j] + kInteriorMargin || tj > hi[j] - kInteriorMargin) continue;
      const glm::vec2 junction = cuts[i].origin + d1 * ti;
      for (const float s1 : {1.0f, -1.0f}) {
        for (const float s2 : {1.0f, -1.0f}) {
          const glm::vec2 corner = junction + d1 * (s1 * (cuts[j].width * 0.5f + kCornerSetback)) +
                                   d2 * (s2 * (cuts[i].width * 0.5f + kCornerSetback));
          // Opposite corners serve the two approaches of the signalled
          // street; face down that street toward approaching traffic.
          if ((s1 * s2 > 0.0f) != signalI) continue;
          const glm::vec2 facing = signalI ? -s1 * d1 : -s2 * d2;
          const float yaw = std::atan2(facing.y, facing.x);
          add(StreetPropKind::TrafficLight, corner, yaw, yaw);
        }
      }
    }
  }

  // T junctions where a local street meets the artery corridor: per-junction
  // draw of a pair of traffic lights vs. stop/yield signs facing the traffic
  // that arrives at the artery.
  const float edgeD = c.arteryWidth * 0.5f - 0.2f;
  for (size_t i = 0; i < cuts.size(); ++i) {
    // Draws come first, unconditionally, so a skipped junction never
    // reshuffles the ones after it.
    const bool light = rng.Chance(0.55f);
    const bool stop = rng.Chance(0.5f);
    if (!valid[i] || cuts[i].cls == UrbanStreetClass::Highway) continue;
    auto arteryDistance = [&](float t) {
      return std::fabs(glm::dot(artery.normal, cuts[i].origin + cuts[i].dir * t - artery.origin));
    };
    const float dLo = arteryDistance(lo[i]);
    const float dHi = arteryDistance(hi[i]);
    if (std::min(dLo, dHi) > edgeD + 1.0f) continue;  // Never reaches the artery.
    const float tEnd = dLo < dHi ? lo[i] : hi[i];
    const glm::vec2 toward = dLo < dHi ? -cuts[i].dir : cuts[i].dir;  // Toward the artery.
    const glm::vec2 end = cuts[i].origin + cuts[i].dir * tEnd;
    // No junction props where the artery runs overhead as a deck.
    const float arteryS = glm::dot(end - artery.origin, artery.dir);
    if (ArteryElevationAt(city.highway, city.terrain, c, arteryS) > kGradeY + 0.05f) continue;
    const glm::vec2 n(-cuts[i].dir.y, cuts[i].dir.x);
    for (const float s : {1.0f, -1.0f}) {
      const glm::vec2 corner =
          end - toward * 0.6f + n * (s * (cuts[i].width * 0.5f + kCornerSetback));
      if (light) {
        const float yaw = std::atan2(-toward.y, -toward.x);
        add(StreetPropKind::TrafficLight, corner, yaw, yaw);
      } else {
        const float yaw = std::atan2(-toward.y, -toward.x);
        add(stop ? StreetPropKind::StopSign : StreetPropKind::YieldSign, corner, yaw, yaw);
      }
    }
  }

  // Street-name signs on block corners (seeded draw per corner).
  for (const UrbanBlock& block : city.blocks) {
    const std::vector<glm::vec2>& poly = block.vertices;
    glm::vec2 centroid(0.0f);
    for (const glm::vec2& p : poly) centroid += p;
    centroid /= static_cast<float>(poly.size());
    for (size_t v = 0; v < poly.size(); ++v) {
      const bool place = rng.Chance(0.4f);
      if (!place) continue;
      const glm::vec2 inward = glm::normalize(centroid - poly[v]);
      const glm::vec2 nextEdge = glm::normalize(poly[(v + 1) % poly.size()] - poly[v]);
      const glm::vec2 previousEdge =
          glm::normalize(poly[v] - poly[(v + poly.size() - 1) % poly.size()]);
      add(StreetPropKind::StreetNameSign, poly[v] + inward * 0.5f,
          std::atan2(nextEdge.y, nextEdge.x), std::atan2(previousEdge.y, previousEdge.x));
    }
  }
}

// Road patches from different emitters (crossing street bands, the artery's
// shoulder overlap) cover the same ground, and each is fitted to its own
// plane. Where two nearly coplanar patches overlap their depths differ by
// millimetres and z-fight (issue #280). Later patches lose the part an
// earlier, near-coplanar patch already covers; genuinely stacked layers
// (apart by more than kRoadStackGap) and identical planes are left alone.
void DedupeRoadOverlaps(Scene* scene) {
  constexpr float kRoadStackGap = 0.15f;
  // Identical planes (flat ground) render the same depth and cannot flicker.
  const auto ZFights = [](float a, float b) {
    const float dy = std::fabs(a - b);
    return dy > 1e-4f && dy < kRoadStackGap;
  };
  struct Kept {
    std::vector<glm::vec3> v;
    glm::vec2 lo, hi;
    float sign;
  };
  const auto planeY = [](const std::vector<glm::vec3>& v, glm::vec2 q) {
    glm::vec3 n(0.0f);
    for (size_t i = 0; i < v.size(); ++i) {
      const glm::vec3 a = v[i], b = v[(i + 1) % v.size()];
      n.x += (a.y - b.y) * (a.z + b.z);
      n.y += (a.z - b.z) * (a.x + b.x);
      n.z += (a.x - b.x) * (a.y + b.y);
    }
    if (std::fabs(n.y) < 1e-6f) return v[0].y;
    return v[0].y - (n.x * (q.x - v[0].x) + n.z * (q.y - v[0].z)) / n.y;
  };
  const auto xz = [](const std::vector<glm::vec3>& v) {
    std::vector<glm::vec2> out;
    for (const glm::vec3& p : v) out.emplace_back(p.x, p.z);
    return out;
  };
  std::vector<Kept> kept;
  std::vector<RoadSurface> result;
  for (const RoadSurface& road : scene->roads) {
    std::vector<std::vector<glm::vec3>> pieces = {road.vertices};
    for (const Kept& k : kept) {
      std::vector<std::vector<glm::vec3>> next;
      for (auto& piece : pieces) {
        const std::vector<glm::vec2> flat = xz(piece);
        glm::vec2 lo = flat[0], hi = flat[0], center(0.0f);
        for (const glm::vec2& q : flat) {
          lo = glm::min(lo, q);
          hi = glm::max(hi, q);
          center += q;
        }
        center /= static_cast<float>(flat.size());
        if (hi.x <= k.lo.x || lo.x >= k.hi.x || hi.y <= k.lo.y || lo.y >= k.hi.y) {
          next.push_back(std::move(piece));
          continue;
        }
        // Subtract the convex `k` from the convex piece: peel off the part
        // outside each of k's edges, shrinking the remainder to the inside.
        const std::vector<glm::vec2> kf = xz(k.v);
        std::vector<glm::vec2> rest = flat;
        std::vector<std::vector<glm::vec2>> outside;
        for (size_t e = 0; e < kf.size() && rest.size() >= 3; ++e) {
          const glm::vec2 d = kf[(e + 1) % kf.size()] - kf[e];
          const glm::vec2 n = glm::vec2(-d.y, d.x) * k.sign;
          const float dMin = glm::dot(n, kf[e]);
          auto out = KeepSide(rest, -n, -dMin);
          rest = KeepSide(rest, n, dMin);
          if (out.size() >= 3) outside.push_back(std::move(out));
        }
        glm::vec2 overlapCenter(0.0f);
        for (const glm::vec2& q : rest) overlapCenter += q;
        if (rest.size() >= 3) overlapCenter /= static_cast<float>(rest.size());
        if (rest.size() < 3 || PolygonArea(rest) < 1e-4f ||
            !ZFights(planeY(piece, overlapCenter), planeY(k.v, overlapCenter))) {
          next.push_back(std::move(piece));  // Disjoint, identical or stacked: keep whole.
          continue;
        }
        for (auto& o : outside) {
          SimplifyPolygon(&o);
          if (o.size() < 3 || PolygonArea(o) < 1e-3f) continue;
          std::vector<glm::vec3> lifted;
          for (const glm::vec2& q : o) lifted.emplace_back(q.x, planeY(piece, q), q.y);
          next.push_back(std::move(lifted));
        }
      }
      pieces = std::move(next);
    }
    for (auto& piece : pieces) {
      Kept k;
      k.v = piece;
      const std::vector<glm::vec2> flat = xz(piece);
      k.lo = k.hi = flat[0];
      for (const glm::vec2& q : flat) {
        k.lo = glm::min(k.lo, q);
        k.hi = glm::max(k.hi, q);
      }
      k.sign = PolygonSignedArea(flat) >= 0.0f ? 1.0f : -1.0f;
      kept.push_back(std::move(k));
      result.push_back({std::move(piece)});
    }
  }
  scene->roads = std::move(result);
}

// Cut a level, vacant block into four lawns and a continuous paved cross.
// Each path meets one face of the plaza and runs right out to the sidewalk,
// including where the street cuts across it obliquely.
std::optional<UrbanPark> PlanPark(const Scene& scene, const std::vector<glm::vec2>& interior,
                                  Rng* rng) {
  const glm::vec2 center = PolygonCenter(interior);
  const float room = DistanceToPolygonEdges(center, interior);
  if (room < 6.0f || PolygonSignedArea(interior) < 200.0f) return std::nullopt;
  const float y = scene.ground.HeightAt(center.x, center.y);
  for (const glm::vec2 p : interior) {
    // Reject folded insets, slopes and blocks cut by the playable circle.
    if (!PointInConvexPolygon(p, interior, 0.001f) || !InsidePlayableArea(scene, p.x, p.y) ||
        std::fabs(scene.ground.HeightAt(p.x, p.y) - y) > 0.01f) return std::nullopt;
  }
  for (const auto& cut : scene.terrainCutouts) {
    if (PolygonsOverlap(cut, interior)) return std::nullopt;
  }

  UrbanPark park;
  park.center = {center.x, y, center.y};
  glm::vec2 along = LongBlockAxis(interior).direction;
  if (rng->Chance(0.5f)) along = Rotate(along, kPi * 0.25f);
  const float w = rng->Float(0.95f, 1.30f);  // Half the paved width.
  const float reach = std::min(4.5f, room * rng->Float(0.34f, 0.44f));
  for (int i = 0; i < 4; ++i) {
    const glm::vec2 across(-along.y, along.x);
    const float u = glm::dot(center, along), v = glm::dot(center, across);
    park.plaza.push_back(center + along * reach - across * w);
    park.plaza.push_back(center + along * reach + across * w);
    auto path = KeepSide(interior, along, u + reach);
    path = KeepSide(path, across, v - w);
    park.paths[i] = KeepSide(path, -across, -v - w);
    // In this quadrant the plaza's diagonal joins (reach,w) to (w,reach).
    auto lawn = KeepSide(interior, along, u + w);
    lawn = KeepSide(lawn, across, v + w);
    park.lawns[i] = KeepSide(lawn, along + across, u + v + reach + w);
    along = across;
  }
  return park;
}

void EmitTrees(Scene* scene, const std::vector<UrbanBlock>& blocks,
               uint32_t seed, const MapGeneratorConfig& c) {
  if (c.features.trees.mode == FeatureMode::Off) return;
  Rng rng(seed ^ 0x74ee270bu);
  Rng parks(seed ^ 0x5a74db31u);
  for (const UrbanBlock& block : blocks) {
    const auto& polygon = block.vertices;
    if (polygon.size() < 3) continue;
    const auto blockInterior = InsetConvexPolygon(polygon, c.sidewalkWidth);
    if (blockInterior.size() < 3) continue;
    // Test the entire block, not just a candidate point: courtyards and gaps
    // in an otherwise built-up block must stay bare. Include piers, furniture
    // obstacles and walk surfaces. Corner traffic signs belong to the wrapping
    // sidewalk; they don't occupy the otherwise empty block interior.
    bool occupied = false;
    for (const Obstacle& o : scene->obstacles) {
      // EmitTrafficControl gives every corner sign a tiny collision pole,
      // including on park blocks. Keep that existing curb detail intact.
      const bool cornerSign = o.kind == ObstacleKind::StreetFurniture &&
          std::any_of(scene->props.begin(), scene->props.end(), [&](const StreetProp& p) {
            return p.kind != StreetPropKind::LampPost &&
                   p.position.x == o.bounds.Center().x && p.position.z == o.bounds.Center().z &&
                   !PointInConvexPolygon({p.position.x, p.position.z}, blockInterior);
          });
      if (cornerSign) continue;
      // Footprints clipped to the map can be slightly non-convex, which makes
      // the half-plane overlap test miss; also treat any vertex inside the
      // block as occupying it.
      const std::vector<glm::vec2> footprint = ObstacleFootprint(o);
      if (PolygonsOverlap(polygon, footprint) ||
          std::any_of(footprint.begin(), footprint.end(), [&](const glm::vec2& v) {
            return PointInConvexPolygon(v, polygon);
          })) {
        occupied = true;
        break;
      }
    }
    for (const StreetProp& p : scene->props)
      if (PointInConvexPolygon({p.position.x, p.position.z}, blockInterior)) occupied = true;
    for (const WalkSurface& s : scene->walkSurfaces) {
      std::vector<glm::vec2> footprint;
      for (const glm::vec3& v : s.vertices) footprint.emplace_back(v.x, v.z);
      if (PolygonSignedArea(footprint) < 0.0f) std::reverse(footprint.begin(), footprint.end());
      if (footprint.size() >= 3 && PolygonsOverlap(polygon, footprint)) occupied = true;
    }
    if (occupied) continue;

    // Legacy lots are already paved across their entire interior.
    auto park = c.arteryCount > 0 ? PlanPark(*scene, blockInterior, &parks) : std::nullopt;
    const size_t first = scene->trees.size();
    // Density, not a flat count: blocks larger than a typical one (~500 m^2
    // of interior) get proportionally more trees, so they aren't sparse.
    const int baseCount = rng.Int(10, 16);
    float areaScale = std::max(1.0f, PolygonSignedArea(blockInterior) / 500.0f);
    if (park) {
      areaScale = 0.0f;
      for (const auto& lawn : park->lawns) areaScale += PolygonArea(lawn) / 500.0f;
    }
    const int count = static_cast<int>(std::lround(baseCount * areaScale));
    const int maxAttempts = std::max(600, count * 50);
    for (int attempt = 0; attempt < maxAttempts && scene->trees.size() < first + count; ++attempt) {
      TreeDecoration tree;
      tree.scale = rng.Float(0.75f, 1.1f);
      const float radius = kTreeCanopyRadius * tree.scale;
      // Sequence RNG draws explicitly: argument evaluation order differs
      // between native compilers and Emscripten.
      const float x = rng.Float(block.x0, block.x1);
      const float z = rng.Float(block.z0, block.z1);
      const glm::vec2 p(x, z);
      if (!PointInConvexPolygon(p, polygon)) continue;
      // Trees stay on the playable disc (issue #398): they are detail, and
      // gameplay occluders.
      if (!InsidePlayableArea(*scene, p.x, p.y, radius)) continue;
      // Keep the full crown (and hence the smaller collision prism plus
      // agent padding) clear of the paths and plaza.
      if (park && std::none_of(park->lawns.begin(), park->lawns.end(), [&](const auto& lawn) {
            return PointInConvexPolygon(p, lawn) && DistanceToPolygonEdges(p, lawn) >= radius;
          })) continue;
      bool clear = true;
      // Measure the original edges directly: offset-line intersections can
      // fold back inside a very narrow/sliver block when the inset is too large.
      for (size_t e = 0; e < polygon.size(); ++e)
        clear &= PointSegmentDistance(p, polygon[e], polygon[(e + 1) % polygon.size()]) >=
                 c.sidewalkWidth + radius + 0.25f;
      for (size_t i = first; i < scene->trees.size(); ++i) {
        const TreeDecoration& other = scene->trees[i];
        clear &= glm::distance(p, glm::vec2(other.position.x, other.position.z)) >
                 0.45f * (radius + kTreeCanopyRadius * other.scale);  // Crowns overlap.
      }
      // A cable may cross an empty block even if both anchors are outside it.
      for (const Zipline& line : scene->ziplines) {
        const glm::vec2 a(line.a.x, line.a.z), b(line.b.x, line.b.z);
        const glm::vec2 d = b - a;
        const float t = glm::clamp(glm::dot(p - a, d) / std::max(glm::dot(d, d), 1e-6f),
                                    0.0f, 1.0f);
        clear &= glm::distance(p, a + d * t) > radius + 0.4f;
      }
      if (!clear) continue;
      float y = scene->ground.HeightAt(p.x, p.y);
      // Legacy empty lots are paved across their whole interior.
      for (const AABB& slab : scene->sidewalks) {
        if (p.x >= slab.min.x && p.x <= slab.max.x && p.y >= slab.min.z && p.y <= slab.max.z)
          y = std::max(y, slab.max.y);
      }
      tree.position = {p.x, y, p.y};
      tree.variant = rng.Int(0, 2);
      tree.yaw = rng.Float(-kPi, kPi);
      tree.tint = rng.Float(0.88f, 1.12f);
      scene->obstacles.push_back(TreeOccluder(tree));
      scene->trees.push_back(tree);
    }
    if (park) scene->parks.push_back(std::move(*park));
  }
}

}  // namespace

// Round map (issue #398): nav-only walls just past the playable circle --
// one quad per segment of a ring (R, R + 1], tall enough for any deck -- so
// figures stay on the disc. Never drawn, never cover; sightlines between
// two points on the (convex) disc never reach them.
void EmitBoundaryRing(Scene* scene) {
  const float r = scene->mapRadius;
  if (r <= 0.0f) return;
  constexpr int kSegments = 128;
  constexpr float kDepth = 1.0f;
  // The segment chords cut inside the circle by r * (1 - cos(pi / N)), so
  // the ring's inner radius sits that far out: the circle itself stays free.
  const float step = 6.28318530718f / static_cast<float>(kSegments);
  const float inner = r / std::cos(0.5f * step);
  for (int i = 0; i < kSegments; ++i) {
    const float a0 = static_cast<float>(i) * step, a1 = a0 + step;
    const glm::vec2 u0(std::cos(a0), std::sin(a0)), u1(std::cos(a1), std::sin(a1));
    Obstacle wall;
    wall.footprint = {u0 * inner, u0 * (inner + kDepth), u1 * (inner + kDepth), u1 * inner};
    if (PolygonSignedArea(wall.footprint) < 0.0f) {
      std::reverse(wall.footprint.begin(), wall.footprint.end());
    }
    wall.bounds.min = glm::vec3(std::numeric_limits<float>::infinity(), -50.0f,
                                std::numeric_limits<float>::infinity());
    wall.bounds.max = glm::vec3(-std::numeric_limits<float>::infinity(), 200.0f,
                                -std::numeric_limits<float>::infinity());
    for (const glm::vec2& p : wall.footprint) {
      wall.bounds.min.x = std::min(wall.bounds.min.x, p.x);
      wall.bounds.max.x = std::max(wall.bounds.max.x, p.x);
      wall.bounds.min.z = std::min(wall.bounds.min.z, p.y);
      wall.bounds.max.z = std::max(wall.bounds.max.z, p.y);
    }
    wall.kind = ObstacleKind::Generic;
    wall.navOnly = true;
    scene->obstacles.push_back(std::move(wall));
  }
}

namespace {

Scene GenerateArterialUrbanMap(uint32_t seed, const MapGeneratorConfig& c) {
  Rng rng(seed);
  Scene scene;
  scene.mapHalfExtent = UrbanMapHalfExtent(c);
  // Round map (issue #398): the playable disc inscribed in the square.
  scene.mapRadius = scene.mapHalfExtent;
  CityPlan city = BuildCityPlan(seed, c);
  BuildUrbanTerrain(&scene, &city, seed, c);
  // The sampled heightfield covers the playable square; blocks that spill
  // past it (issue #398) stand on the analytic continuation of the same
  // ground model, which the distant-city backdrop also samples.
  const float groundHalf = scene.mapHalfExtent;
  const GroundY groundY = [&, groundHalf](float x, float z) {
    if (std::max(std::fabs(x), std::fabs(z)) > groundHalf) {
      return ContinuedGroundAt(city.highway, city.terrain, c, glm::vec2(x, z));
    }
    return scene.ground.HeightAt(x, z);
  };
  const PierForm pierForm = ResolvePierForm(seed, c);
  EmitHighwaySurfaces(&scene, city, c, pierForm, groundY);
  const size_t streetBegin = scene.roads.size();
  EmitStreetSurfaces(&scene, city, c);
  EmitPiers(&scene, city, c, pierForm, groundY, streetBegin, scene.roads.size());
  DedupeRoadOverlaps(&scene);
  std::vector<float> characterRolls;
  std::vector<Parcel> parcels = PlanParcels(city, c, &rng, &characterRolls);
  // Buildings over a tunnel bore stand on its roof, not on the road below.
  const GroundY blockGroundY = [&](float x, float z) {
    if (const TerrainTunnelSpec* tunnel = TunnelBoreAt(city.terrain, glm::vec2(x, z))) {
      return tunnel->ceiling;
    }
    return groundY(x, z);
  };
  // Planned on the whole parcels, then cut at the playable circle: the
  // inside part keeps full detail, the rest is a plain prism.
  std::vector<Building> planned = PlanBuildings(parcels, characterRolls, seed, c, &rng);
  SplitParcelsAtCircle(&parcels, scene.mapRadius);
  EmitBuildings(&scene, city, parcels, std::move(planned), c, blockGroundY, seed);
  EmitSpawns(&scene, city, c, groundY);
  // Facades go before the ziplines so an anchor or cable never lands on a
  // stoop or rear platform (their clearance pass checks the walk surfaces).
  EmitFacades(&scene, city, parcels, seed, c, blockGroundY);
  const size_t roofCount = scene.obstacles.size();
  EmitTerrainCliffs(&scene, city, c);
  EmitBoundaryRing(&scene);
  // Furniture before ziplines: anchors and cables then keep clear of it.
  EmitStreetFurniture(&scene, city, c, seed, groundY);
  EmitTrafficControl(&scene, city, c, seed, groundY);
  EmitCoverItems(&scene, city, parcels, c, seed, blockGroundY);
  PlaceZiplines(&scene, city.blocks, seed, c, roofCount);
  EmitRoofSlabs(&scene);
  EmitMassing(&scene, parcels, seed);
  EmitTrees(&scene, city.blocks, seed, c);
  return scene;
}

}  // namespace

bool AppendGeneratedBuilding(Scene* scene, const GeneratedBuildingSpec& spec) {
  if (!(spec.hx >= kGeneratedBuildingMinHalfExtent) || !(spec.hz >= kGeneratedBuildingMinHalfExtent) ||
      !std::isfinite(spec.cx) || !std::isfinite(spec.cz)) {
    return false;
  }
  MapGeneratorConfig c;
  c.towerCount = 0;            // No landmark: it would dwarf a builder map.
  c.skylineMaxHeight = 14.0f;
  c.enterableChance = 1.0f;    // Hollow whenever the footprint allows it.
  c.features.facades.mode = FeatureMode::On;
  Rng rng(spec.seed);
  const float x0 = spec.cx - spec.hx, x1 = spec.cx + spec.hx;
  const float z0 = spec.cz - spec.hz, z1 = spec.cz + spec.hz;
  Parcel parcel;
  parcel.footprint = {{x0, z0}, {x1, z0}, {x1, z1}, {x0, z1}};  // Counter-clockwise.
  parcel.frontageEdge = rng.Int(0, 3);
  parcel.depth = 2.0f * (parcel.frontageEdge % 2 == 0 ? spec.hz : spec.hx);
  parcel.block = 0;
  parcel.kindRoll = rng.Unit01();
  std::vector<Parcel> parcels = {parcel};
  // The parcel's own block: the footprint plus the sidewalk ring, so every
  // footprint edge lies on the building line (like a city parcel's street edge).
  const float sw = c.sidewalkWidth;
  CityPlan city;
  UrbanBlock block{x0 - sw, x1 + sw, z0 - sw, z1 + sw,
                   {{x0 - sw, z0 - sw}, {x1 + sw, z0 - sw}, {x1 + sw, z1 + sw}, {x0 - sw, z1 + sw}}};
  city.blocks.push_back(block);
  const std::vector<float> characterRolls = {rng.Unit01()};
  const GroundY groundY = [](float, float) { return 0.0f; };
  const size_t first = scene->buildings.size();
  std::vector<Building> planned = PlanBuildings(parcels, characterRolls, spec.seed, c, &rng);
  // A round scene (issue #398) cuts the parcel at its circle like a city's:
  // full detail inside, one plain solid past it.
  if (scene->mapRadius > 0.0f) SplitParcelsAtCircle(&parcels, scene->mapRadius);
  EmitBuildings(scene, city, parcels, std::move(planned), c, groundY, spec.seed);
  EmitFacades(scene, city, parcels, spec.seed, c, groundY, first);
  EmitRoofSlabs(scene, first);
  EmitMassing(scene, parcels, spec.seed, first);
  return scene->buildings.size() > first;
}

FeatureToggle* UrbanFeatureByName(UrbanFeatures* f, const std::string& name) {
  if (name == "trees") return &f->trees;
  if (name == "lanes") return &f->lanes;
  if (name == "curbs") return &f->curbs;
  if (name == "furniture") return &f->furniture;
  if (name == "terrain") return &f->terrain;
  if (name == "water") return &f->water;
  if (name == "interiors") return &f->interiors;
  if (name == "rail") return &f->rail;
  if (name == "facades") return &f->facades;
  return nullptr;
}

bool ParseBlockCharacter(const std::string& text, BlockCharacter* character) {
  if (text == "auto") *character = BlockCharacter::Auto;
  else if (text == "mixed") *character = BlockCharacter::Mixed;
  else if (text == "downtown") *character = BlockCharacter::Downtown;
  else if (text == "residential") *character = BlockCharacter::Residential;
  else if (text == "industrial") *character = BlockCharacter::Industrial;
  else return false;
  return true;
}

std::vector<UrbanParcel> UrbanParcels(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount <= 0) return {};
  Rng rng(seed);  // Mirrors GenerateArterialUrbanMap: the parcel pass draws first.
  const CityPlan city = BuildCityPlan(seed, c);
  std::vector<float> characterRolls;
  std::vector<UrbanParcel> out;
  std::vector<Parcel> parcels = PlanParcels(city, c, &rng, &characterRolls);
  SplitParcelsAtCircle(&parcels, UrbanMapHalfExtent(c));  // As the scene's buildings.
  for (const Parcel& parcel : parcels) out.push_back(ToPublicParcel(parcel));
  return out;
}

bool ParseFeatureMode(const std::string& text, FeatureMode* mode) {
  if (text == "auto") *mode = FeatureMode::Auto;
  else if (text == "off") *mode = FeatureMode::Off;
  else if (text == "on") *mode = FeatureMode::On;
  else return false;
  return true;
}

std::vector<UrbanBlock> UrbanBlocks(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount > 0) return BuildCityBlocks(seed, c);
  Rng rng(seed);
  const Layout layout = LayoutCity(c, &rng);
  std::vector<UrbanBlock> blocks;
  for (const Span& x : layout.xs) {
    for (const Span& z : layout.zs) {
      blocks.push_back({x.start, x.start + x.size, z.start, z.start + z.size});
    }
  }
  return blocks;
}

std::vector<UrbanRoad> UrbanRoads(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount <= 0) return {};
  auto roads = BuildUrbanRoads(seed, c);
  TerrainPlan terrain;
  const HighwayPlan plan = BuildHighwayPlan(seed, c, &terrain);
  if (terrain.enabled) {
    // The road's exact grade (what the ground under its corridor follows),
    // so a deck stays smooth where it flies over a sharp step.
    for (size_t i = 0; i < roads.size(); ++i) {
      for (auto& p : roads[i].centerline) {
        const float y = HighwayGradeAt(terrain, {p.x, p.z}, i == 0 ? plan.artery.dir : plan.branch.dir,
                                       i != 0);
        p.y += terrain.HasBridge() ? std::max(0.0f, y) : y;
      }
    }
  }
  return roads;
}

std::vector<UrbanStreet> UrbanStreets(uint32_t seed, const MapGeneratorConfig& c) {
  std::vector<UrbanStreet> out;
  if (c.arteryCount <= 0) return out;
  // The plan the scene is built from, trimmed and settled against its
  // blocks, so the streets reported are exactly the ones paved.
  CityPlan city = BuildCityPlan(seed, c);
  const HighwayPlan& plan = city.highway;
  const StreetGraph& graph = city.streets;
  for (const UrbanRoad& road : UrbanRoads(seed, c)) {
    for (size_t i = 0; i + 1 < road.centerline.size(); ++i) {
      out.push_back({road.centerline[i], road.centerline[i + 1], road.width,
                     UrbanStreetClass::Highway, road.elevated});
    }
  }
  const float half = UrbanMapHalfExtent(c);
  Scene terrain;
  terrain.mapHalfExtent = half;
  if (c.features.terrain.mode != FeatureMode::Off) BuildUrbanTerrain(&terrain, &city, seed, c);
  for (size_t cutIndex = 0; cutIndex < graph.cuts.size(); ++cutIndex) {
    const StreetCut& cut = graph.cuts[cutIndex];
    if (cut.cls == UrbanStreetClass::Highway) continue;  // Already a road above.
    if (cut.terrainBoundary) continue;                   // A level band, not a street.
    float t0, t1;
    if (!CutPavedExtent(cut, plan, c, &t0, &t1)) continue;  // Its own side only.
    // The sampled ground, except inside a tunnel bore, where the pavement
    // of a street other than the one bored through sits on the roof.
    const auto height = [&](glm::vec2 p) {
      if (TunnelBoreAt(city.terrain, p)) {
        return StreetGroundAt(city, c, static_cast<int>(cutIndex), p);
      }
      return terrain.ground.HeightAt(p.x, p.y);
    };
    for (const auto& kept : cut.Kept(t0, t1)) {
      if (!(kept.second > kept.first)) continue;
      const glm::vec2 a = cut.origin + cut.dir * kept.first, b = cut.origin + cut.dir * kept.second;
      out.push_back({glm::vec3(a.x, height(a), a.y), glm::vec3(b.x, height(b), b.y),
                     cut.pave > 0.0f ? cut.pave : cut.width, cut.cls, false});
    }
  }
  return out;
}

OverpassChoice UrbanOverpass(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount <= 0) return OverpassChoice{};
  return ResolveOverpass(seed, c);
}

PierForm UrbanPierForm(uint32_t seed, const MapGeneratorConfig& c) {
  return ResolvePierForm(seed, c);
}

std::vector<UrbanLot> UrbanLots(uint32_t seed, const MapGeneratorConfig& c) {
  if (c.arteryCount > 0) {
    std::vector<UrbanLot> out;
    for (const UrbanBlock& block : BuildCityBlocks(seed, c)) {
      out.push_back({block.x0, block.x1, block.z0, block.z1, false, false});
    }
    return out;
  }
  Rng rng(seed);
  const Layout layout = LayoutCity(c, &rng);
  // Mirror GenerateUrbanMap's draws: one height per cell before the lots.
  for (int i = 0; i < c.blocksX * c.blocksZ; ++i) rng.Float(-1.6f, 1.6f);
  std::vector<UrbanLot> out;
  for (const Lot& lot : AssignLots(c, &rng)) {
    out.push_back({layout.xs[lot.cx0].start, layout.xs[lot.cx1].start + layout.xs[lot.cx1].size,
                   layout.zs[lot.cz0].start, layout.zs[lot.cz1].start + layout.zs[lot.cz1].size,
                   lot.empty, lot.notch});
  }
  return out;
}

float UrbanMapHalfExtent(const MapGeneratorConfig& c) {
  const float width = c.blocksX * c.blockSize + (c.blocksX + 1) * c.streetWidth;
  const float depth = c.blocksZ * c.blockSize + (c.blocksZ + 1) * c.streetWidth;
  const float square = std::max(width, depth) * 0.5f;
  // Arterial cities play on the disc inscribed in this square (issue #398,
  // Scene::mapRadius). Its radius is chosen so the disc has the area the
  // block grid's square used to: pi r^2 = (2 square)^2, r = 2 square / sqrt(pi).
  if (c.arteryCount > 0) return square * 1.1283792f;
  return square;
}

// --- Distant-city continuation (issues #397/#398). ---

namespace {

constexpr uint32_t kDistantParcelStream = 0x0ffb10c5u;  // Off-map parcel/building draws.

// Splits every region along the line through `origin` with direction `dir`,
// keeping both sides (CutStreet carves a band; this carves nothing). Used so
// a piece never straddles a line across which the ground height model
// changes: per-vertex sampling then interpolates each piece exactly.
void SplitRegions(std::vector<std::vector<glm::vec2>>* regions, glm::vec2 origin, glm::vec2 dir) {
  const glm::vec2 n(-dir.y, dir.x);
  const float d = glm::dot(n, origin);
  std::vector<std::vector<glm::vec2>> next;
  next.reserve(regions->size());
  for (const auto& region : *regions) {
    for (const auto& piece : {KeepSide(region, n, d), KeepSide(region, -n, -d)}) {
      if (piece.size() >= 3 && PolygonArea(piece) > 0.5f) next.push_back(piece);
    }
  }
  *regions = std::move(next);
}

// The parts of convex `region` outside the square [-half, half]^2: the
// region itself when it stays clear of the square (the common case, no
// artificial cut), else up to four pieces (west/east bands first, then the
// north/south remainders in between).
std::vector<std::vector<glm::vec2>> OutsideSquare(const std::vector<glm::vec2>& region,
                                                  float half, float minArea = 0.5f) {
  std::vector<glm::vec2> inside = KeepSide(region, {1.0f, 0.0f}, -half);
  inside = KeepSide(inside, {-1.0f, 0.0f}, -half);
  inside = KeepSide(inside, {0.0f, 1.0f}, -half);
  inside = KeepSide(inside, {0.0f, -1.0f}, -half);
  if (inside.size() < 3 || PolygonArea(inside) < 1e-3f) return {region};
  std::vector<std::vector<glm::vec2>> pieces;
  const auto keep = [&pieces, minArea](std::vector<glm::vec2> piece) {
    if (piece.size() >= 3 && PolygonArea(piece) > minArea) pieces.push_back(std::move(piece));
  };
  keep(KeepSide(region, {-1.0f, 0.0f}, half));  // x <= -half.
  keep(KeepSide(region, {1.0f, 0.0f}, half));   // x >= half.
  std::vector<glm::vec2> middle = KeepSide(region, {1.0f, 0.0f}, -half);
  middle = KeepSide(middle, {-1.0f, 0.0f}, -half);
  keep(KeepSide(middle, {0.0f, 1.0f}, half));   // z >= half.
  keep(KeepSide(middle, {0.0f, -1.0f}, half));  // z <= -half.
  return pieces;
}

}  // namespace

std::vector<DistantPrism> BuildDistantCity(uint32_t seed, const MapGeneratorConfig& c,
                                           float outerHalf) {
  std::vector<DistantPrism> out;
  const float half = UrbanMapHalfExtent(c);
  if (c.arteryCount <= 0 || outerHalf <= half + 1.0f) return out;
  const CityPlan city = BuildCityPlan(seed, c);
  const ArterySpec& artery = city.highway.artery;
  const BranchSpec& branch = city.highway.branch;
  const float arteryD = glm::dot(artery.normal, artery.origin);
  // Covers the outer square's corners, and never shorter than the block
  // pass's reach so the continuation lines here are a superset (same stream,
  // same prefix) of the ones the spilling scene blocks were cut by.
  const float reach = std::max(outerHalf, half + SpillMargin(c)) * 1.55f;
  const std::vector<glm::vec2> outerRect = {{-outerHalf, -outerHalf},
                                            {outerHalf, -outerHalf},
                                            {outerHalf, outerHalf},
                                            {-outerHalf, outerHalf}};
  const float bandA = c.arteryWidth * 0.5f + 0.5f;
  const float bandB = branch.width * 0.5f + 0.5f;

  // Off-map ground model: the same analytic continuation the spilled scene
  // blocks stand on (ContinuedGroundAt), so the two sides of the seam agree.
  const auto groundAt = [&](glm::vec2 p) {
    return ContinuedGroundAt(city.highway, city.terrain, c, p);
  };
  // Per-vertex sampling, nudged toward the piece's interior so a vertex
  // exactly on a step line reads its own tier rather than the cliff smear.
  const auto groundAtVertex = [&](glm::vec2 p, glm::vec2 inward) {
    const glm::vec2 d = inward - p;
    const float len = glm::length(d);
    if (len > 1e-4f) p += d * (0.15f / std::max(0.15f, len));
    return groundAt(p);
  };

  // --- The street lines. On-map cuts continue outward as the infinite
  // lines they already are; past where each family stops, its spacing
  // statistics carry on from a dedicated stream (the same lines the block
  // pass cut the spilling edge blocks by; see BuildContinuationLines).
  const std::vector<ContinuationLine> continuation =
      BuildContinuationLines(seed, c, artery, city.streets.cuts, reach);

  // Every line across which the ground model changes slope: pieces split
  // here interpolate their per-vertex heights exactly. Per wall, the step
  // line and the top of its at-grade climbs (ramps and channels share the
  // run rise / kRampGrade along raisedN); per channel, its band edges; the
  // artery/branch corridor edges.
  struct SplitLine {
    glm::vec2 origin, dir;
  };
  std::vector<SplitLine> grades;
  for (const TerrainWallSpec& wall : city.terrain.walls) {
    // The edge itself splits the ground exactly (see below); the climbs'
    // tops are lines off the straight stretches they cross.
    const auto rampTop = [&](size_t k) {
      grades.push_back({wall.pts[k] + wall.SegN(k) * (wall.rise / kRampGrade), wall.SegDir(k)});
    };
    if (wall.arteryRamp) rampTop(wall.CrossingNear(artery.origin, artery.dir, wall.arteryS).seg);
    if (city.highway.hasBranch && wall.branchRamp) {
      rampTop(wall.CrossingNear(branch.start, branch.dir, wall.branchU).seg);
    }
    for (const TerrainChannel& channel : wall.channels) rampTop(channel.seg);
    for (const TerrainChannel& channel : wall.channels) {
      const glm::vec2 across(-channel.along.y, channel.along.x);
      grades.push_back({channel.foot + across * (channel.width * 0.5f), channel.along});
      grades.push_back({channel.foot - across * (channel.width * 0.5f), channel.along});
    }
  }
  std::vector<SplitLine> corridors = {{artery.origin + artery.normal * bandA, artery.dir},
                                      {artery.origin - artery.normal * bandA, artery.dir}};
  if (city.highway.hasBranch) {
    const glm::vec2 bn(-branch.dir.y, branch.dir.x);
    corridors.push_back({branch.start + bn * bandB, branch.dir});
    corridors.push_back({branch.start - bn * bandB, branch.dir});
  }

  // --- Ground: the outer square split at every grade line, each piece
  // riding its tier (or the road grade inside the highway corridors), down
  // to the map edge where the real ground plane takes over.
  {
    std::vector<std::vector<glm::vec2>> regions = {outerRect};
    for (const TerrainWallSpec& wall : city.terrain.walls) {
      std::vector<std::vector<glm::vec2>> next;
      for (const auto& region : regions) {
        for (const glm::vec2 up : {wall.raisedN, -wall.raisedN}) {
          for (auto& piece : ClipToLevelEdgeSide(region, wall.pts, wall.dir, up)) {
            if (PolygonArea(piece) > 0.5f) next.push_back(std::move(piece));
          }
        }
      }
      regions = std::move(next);
    }
    for (const SplitLine& line : grades) SplitRegions(&regions, line.origin, line.dir);
    for (const SplitLine& line : corridors) SplitRegions(&regions, line.origin, line.dir);
    for (const auto& region : regions) {
      for (auto piece : OutsideSquare(region, half)) {
        if (PolygonArea(piece) < 1.0f) continue;
        const glm::vec2 center = PolygonCenter(piece);
        DistantPrism prism;
        prism.kind = DistantPrism::Kind::Ground;
        prism.top.reserve(piece.size());
        float minTop = std::numeric_limits<float>::infinity();
        for (const glm::vec2& p : piece) {
          const float y = groundAtVertex(p, center);
          prism.top.push_back(y);
          minTop = std::min(minTop, y);
        }
        prism.base = minTop - 3.0f;
        prism.footprint = std::move(piece);
        out.push_back(std::move(prism));
      }
    }
  }

  // --- Blocks: the same cut as the scene's block pass, over the outer
  // square. Regions that reach onto the playable square already spilled into
  // the scene (BuildBlocks keeps exactly those); every other region runs the
  // real parcel pass -- the same frontage rings, alleys and corner pieces as
  // on-map -- and each parcel becomes one windowless solid prism whose
  // archetype heights follow the shared skyline field, so the fabric and the
  // clusters continue seamlessly across the edge.
  {
    std::vector<UrbanBlock> distantBlocks;
    for (const int side : {1, -1}) {
      const glm::vec2 n = artery.normal * static_cast<float>(side);
      std::vector<std::vector<glm::vec2>> regions;
      std::vector<glm::vec2> base =
          KeepSide(outerRect, n, static_cast<float>(side) * arteryD + ArteryBand(c));
      if (base.size() >= 3) regions.push_back(std::move(base));
      CarveLevelBands(&regions, city.terrain);
      for (const StreetCut& cut : city.streets.cuts) {
        if (cut.blockSplit || cut.side != side) continue;
        CutStreet(&regions, cut.origin, cut.dir, cut.width);
      }
      for (const ContinuationLine& line : continuation) {
        if (line.side != side) continue;
        CutStreet(&regions, line.origin, line.dir, line.width);
      }
      for (auto& region : regions) {
        if (PolygonArea(region) < c.minPolygonArea) continue;
        // Scene-owned: the block pass kept it (it reaches the playable
        // square), or it overlaps a spilled scene block (a trimmed street
        // was applied differently near the boundary) -- never build under
        // the real city.
        const std::vector<glm::vec2> onMap = ClipModelToMap(region, half);
        if (onMap.size() >= 3 && PolygonArea(onMap) >= 0.25f) continue;
        bool claimed = false;
        for (const UrbanBlock& b : city.blocks) {
          if (PolygonsOverlap(region, b.vertices)) {
            claimed = true;
            break;
          }
        }
        if (claimed) continue;
        distantBlocks.push_back(MakeUrbanBlock(std::move(region)));
      }
    }
    // The whole block footprint becomes one curb-height sidewalk apron (the
    // on-map ring plus courtyard, simplified), then the parcel pass fills it
    // with buildings.
    Rng parcelRng(seed ^ kDistantParcelStream);
    std::vector<Parcel> parcels;
    std::vector<float> characterRolls(distantBlocks.size(), 0.0f);
    for (size_t i = 0; i < distantBlocks.size(); ++i) {
      const UrbanBlock& block = distantBlocks[i];
      const glm::vec2 center = PolygonCenter(block.vertices);
      DistantPrism apron;
      apron.kind = DistantPrism::Kind::Sidewalk;
      apron.top.reserve(block.vertices.size());
      float minTop = std::numeric_limits<float>::infinity();
      for (const glm::vec2& p : block.vertices) {
        const float y = groundAtVertex(p, center) + kSidewalkHeight;
        apron.top.push_back(y);
        minTop = std::min(minTop, y);
      }
      apron.base = minTop - 2.0f;
      apron.footprint = block.vertices;
      out.push_back(std::move(apron));
      PlanBlockParcels(city, block, i, c, &parcelRng, &parcels, &characterRolls[i]);
    }
    const std::vector<Building> buildings =
        PlanBuildings(parcels, characterRolls, seed, c, &parcelRng);
    for (size_t i = 0; i < parcels.size(); ++i) {
      const std::vector<glm::vec2>& fp = parcels[i].footprint;
      const glm::vec2 center = PolygonCenter(fp);
      const float ground = groundAt(center);
      // A parcel across a continued ramp channel has no level foundation;
      // leave it open, as the on-map foundation check would.
      bool sloped = false;
      for (const glm::vec2& p : fp) sloped |= std::fabs(groundAt(p) - ground) > 1.0f;
      if (sloped) continue;
      const Building& b = buildings[i];
      const float height = b.Height();
      DistantPrism prism;
      prism.kind = DistantPrism::Kind::Building;
      prism.footprint = fp;
      prism.top.assign(fp.size(), ground + height);
      prism.base = ground - 1.0f;
      out.push_back(std::move(prism));
    }
  }

  // --- Local street slabs: the paved band of every street line -- the
  // on-map cuts' off-map stretches and the continuation lines -- split at
  // the grade lines so each piece rides its tier (a widened secondary artery
  // ramps through the walls via its channel bands, exactly like on-map).
  const auto paveLine = [&](glm::vec2 origin, glm::vec2 dir, float width, int side,
                            const std::pair<float, float>* segment) {
    const glm::vec2 n = artery.normal * static_cast<float>(side);
    std::vector<glm::vec2> strip =
        KeepSide(outerRect, n, static_cast<float>(side) * arteryD + ArteryBand(c));
    const glm::vec2 ln(-dir.y, dir.x);
    const float d = glm::dot(ln, origin);
    strip = KeepSide(strip, ln, d - width * 0.5f);
    strip = KeepSide(strip, -ln, -(d + width * 0.5f));
    if (segment) {
      // A long-block split street exists only along its own block.
      const float base = glm::dot(dir, origin);
      strip = KeepSide(strip, dir, base + segment->first);
      strip = KeepSide(strip, -dir, -(base + segment->second));
    }
    if (strip.size() < 3) return;
    std::vector<std::vector<glm::vec2>> strips;
    if (city.terrain.HasWater()) {
      // Clip to each dry side independently. A street crossing both
      // banks may have its centre in the channel.
      for (const auto& wall : city.terrain.walls) {
        if (!wall.bank || wall.cutWidth == 0) continue;
        const auto dry = wall.rise < 0 ? -wall.raisedN : wall.raisedN;
        for (auto& piece : ClipToLevelEdgeSide(strip, wall.pts, wall.dir, dry))
          strips.push_back(std::move(piece));
      }
    } else {
      strips.push_back(std::move(strip));
    }
    for (const SplitLine& grade : grades) SplitRegions(&strips, grade.origin, grade.dir);
    for (const auto& piece : strips) {
      for (auto part : OutsideSquare(piece, half)) {
        if (PolygonArea(part) < 4.0f) continue;
        const glm::vec2 center = PolygonCenter(part);
        DistantPrism prism;
        prism.kind = DistantPrism::Kind::Road;
        prism.top.reserve(part.size());
        float minTop = std::numeric_limits<float>::infinity();
        for (const glm::vec2& p : part) {
          const float y = groundAtVertex(p, center) + 0.15f;
          prism.top.push_back(y);
          minTop = std::min(minTop, y);
        }
        prism.base = minTop - 6.0f;
        prism.footprint = std::move(part);
        out.push_back(std::move(prism));
      }
    }
  };
  for (const StreetCut& cut : city.streets.cuts) {
    if (cut.terrainBoundary || cut.cls == UrbanStreetClass::Highway) continue;
    if (cut.blockSplit) {
      // Its segment is everything outside the open-ended gaps.
      if (cut.gaps.size() == 2) {
        const std::pair<float, float> segment{cut.gaps[0].second, cut.gaps[1].first};
        if (segment.second > segment.first) {
          paveLine(cut.origin, cut.dir, cut.width, cut.side, &segment);
        }
      }
      continue;
    }
    paveLine(cut.origin, cut.dir, cut.width, cut.side, nullptr);
  }
  for (const ContinuationLine& line : continuation) {
    paveLine(line.origin, line.dir, line.width, line.side, nullptr);
  }

  // --- The artery and branch continuing off-map: sloped slabs at grade, a
  // deck on piers where the profile leaves the map elevated.
  const bool twinForm = ResolvePierForm(seed, c) == PierForm::Twin;
  // The playable map's deck and rails stop exactly on the square's edge, so
  // the off-map band starts a little inside it and every piece is clipped to
  // the square's outside: on a road crossing the edge at a slant, a cut
  // square to the road would leave a wedge-shaped hole on one side of the
  // seam and an overlap on the other.
  const float ribbonOverlap = (std::max(c.arteryWidth, branch.width) + c.twinDeckExtraWidth) * 1.5f;
  const auto emitRibbon = [&](glm::vec2 origin, glm::vec2 dir, float width, float from, float to,
                              bool outward, const std::function<float(float)>& worldTop) {
    if (to <= from + 0.5f) return;
    if (outward) {
      from -= ribbonOverlap;
    } else {
      to += ribbonOverlap;
    }
    const glm::vec2 n(-dir.y, dir.x);
    const int segments = std::max(1, static_cast<int>(std::ceil((to - from) / 6.0f)));
    // First pier shortly past the edge.
    float sincePier = c.supportSpacing * 0.6f - (outward ? ribbonOverlap : 0.0f);
    const bool twinWiden = city.highway.elevated && twinForm && c.twinDeckExtraWidth > 0.0f;
    const float deckLift =
        (city.terrain.enabled ? city.terrain.deckCruise : c.highwayElevation) - kGradeY;
    // Emits the parts of `footprint` (CCW) past the playable square, each
    // vertex's top interpolated along the road between (s0, t0) and (s1, t1).
    const auto emitClipped = [&](DistantPrism::Kind kind, const std::vector<glm::vec2>& footprint,
                                 float s0, float s1, float t0, float t1, float base) {
      for (auto& piece : OutsideSquare(footprint, half, 1e-4f)) {
        DistantPrism prism;
        prism.kind = kind;
        prism.base = base;
        for (const glm::vec2& p : piece) {
          const float f = std::clamp((glm::dot(p - origin, dir) - s0) / (s1 - s0), 0.0f, 1.0f);
          prism.top.push_back(glm::mix(t0, t1, f));
        }
        prism.footprint = std::move(piece);
        out.push_back(std::move(prism));
      }
    };
    for (int i = 0; i < segments; ++i) {
      const float s0 = from + (to - from) * static_cast<float>(i) / static_cast<float>(segments);
      const float s1 =
          from + (to - from) * static_cast<float>(i + 1) / static_cast<float>(segments);
      const glm::vec2 a = origin + dir * s0, b = origin + dir * s1;
      const float y0 = worldTop(s0), y1 = worldTop(s1);
      const float g0 = groundAt(a), g1 = groundAt(b);
      const bool deck = y0 - g0 > 0.8f || y1 - g1 > 0.8f;
      // Same half-width as the playable map's deck at this lift (twin-column
      // seeds widen it), so the band does not step at the seam.
      const auto halfAt = [&](float lift) {
        float h = width * 0.5f;
        if (twinWiden) {
          h += 0.5f * c.twinDeckExtraWidth *
               std::clamp((lift - kGradeY) / std::max(1.0f, deckLift), 0.0f, 1.0f);
        }
        return h;
      };
      const float w0 = halfAt(y0 - g0 - 0.1f), w1 = halfAt(y1 - g1 - 0.1f);
      // The playable deck's top is exactly grade + lift; only pavement at
      // grade gets the small lift that keeps it off the ground slab.
      const float t0 = y0 + (y0 - g0 > 0.3f ? -0.1f : 0.0f);
      const float t1 = y1 + (y1 - g1 > 0.3f ? -0.1f : 0.0f);
      // Always the outlined deck style: the highway must read as one
      // continuous band whether it rides a deck or the grade.
      std::vector<glm::vec2> band = {a - n * w0, b - n * w1, b + n * w1, a + n * w0};
      if (PolygonSignedArea(band) < 0.0f) std::reverse(band.begin(), band.end());
      emitClipped(DistantPrism::Kind::Deck, band, s0, s1, t0, t1,
                  deck ? std::min(y0, y1) - c.highwayThickness : std::min(y0, y1) - 2.0f);
      // The guard parapets carry on along both edges of the lifted deck
      // (same thickness and height as the playable map's rails), so they
      // run on past the circle and the seam instead of ending in a cut.
      if (c.deckRailHeight > 0.0f && std::max(y0 - g0, y1 - g1) > 0.6f) {
        for (const float side : {-1.0f, 1.0f}) {
          const glm::vec2 outA = a + n * (side * w0), outB = b + n * (side * w1);
          const glm::vec2 in = -n * (side * kDeckRailThickness);
          std::vector<glm::vec2> rail = {outA, outB, outB + in, outA + in};
          if (PolygonSignedArea(rail) < 0.0f) std::reverse(rail.begin(), rail.end());
          emitClipped(DistantPrism::Kind::Deck, rail, s0, s1, t0 + c.deckRailHeight,
                      t1 + c.deckRailHeight, std::min(t0, t1) - 0.25f);
        }
      }
      // Piers carry the deck at the generator's bent spacing.
      sincePier += s1 - s0;
      while (sincePier >= c.supportSpacing) {
        sincePier -= c.supportSpacing;
        const float s = s1 - sincePier;
        const glm::vec2 p = origin + dir * s;
        if (std::max(std::fabs(p.x), std::fabs(p.y)) < half + width * 0.5f) continue;
        const float top = worldTop(s) - c.highwayThickness;
        const float ground = groundAt(p);
        if (top - ground < 2.0f) continue;
        const glm::vec2 along = dir * (c.pierColumnWidth * 0.5f);
        const glm::vec2 across = n * (width * 0.28f);
        DistantPrism pier;
        pier.kind = DistantPrism::Kind::Building;
        pier.footprint = {p - along - across, p + along - across, p + along + across,
                          p - along + across};
        pier.top.assign(4, top);
        pier.base = ground - 0.5f;
        if (PolygonSignedArea(pier.footprint) < 0.0f) {
          std::reverse(pier.footprint.begin(), pier.footprint.end());
        }
        out.push_back(std::move(pier));
      }
    }
  };
  {
    float oMin = 0.0f, oMax = 0.0f;
    ClipLineToSquare(artery.origin, artery.dir, outerHalf, &oMin, &oMax);
    const auto arteryTop = [&](float s) {
      const glm::vec2 p = artery.origin + artery.dir * s;
      return ArteryElevationAt(city.highway, city.terrain, c, s) +
             HighwayGradeAt(city.terrain, p, artery.dir, false) + 0.1f;
    };
    if (!city.terrain.HasWater() || city.terrain.HasBridge())
      emitRibbon(artery.origin, artery.dir, c.arteryWidth, artery.s1, oMax, true, arteryTop);
    emitRibbon(artery.origin, artery.dir, c.arteryWidth, oMin, artery.s0, false, arteryTop);
  }
  if (city.highway.hasBranch) {
    float oMin = 0.0f, oMax = 0.0f;
    ClipLineToSquare(branch.start, branch.dir, outerHalf, &oMin, &oMax);
    const auto branchTop = [&](float u) {
      const glm::vec2 p = branch.start + branch.dir * u;
      return BranchElevationAt(city.highway, city.terrain, c, u) +
             HighwayGradeAt(city.terrain, p, branch.dir, true) + 0.1f;
    };
    emitRibbon(branch.start, branch.dir, branch.width, oMin, branch.u0, false, branchTop);
  }
  return out;
}

namespace {
Scene GenerateUrbanMapImpl(uint32_t seed, const MapGeneratorConfig& c) {
  const GroundY groundY = [](float, float) { return 0.0f; };
  if (c.arteryCount > 0) return GenerateArterialUrbanMap(seed, c);
  Rng rng(seed);
  Scene scene;
  scene.mapHalfExtent = UrbanMapHalfExtent(c);
  const Layout layout = LayoutCity(c, &rng);

  // Per-block base height: a random walk over the grid that blends the
  // already-assigned west/south neighbors with a medium default, so nearby
  // blocks form broad hills and valleys spanning most of the height range.
  const float mediumHeight = 0.5f * (c.minBuildingHeight + c.maxBuildingHeight) - 0.5f;
  std::vector<float> baseHeight(static_cast<size_t>(c.blocksX) * c.blocksZ);
  auto baseAt = [&](int bx, int bz) -> float& { return baseHeight[bx * c.blocksZ + bz]; };
  for (int bx = 0; bx < c.blocksX; ++bx) {
    for (int bz = 0; bz < c.blocksZ; ++bz) {
      float sum = 0.0f;
      int n = 0;
      if (bx > 0) { sum += baseAt(bx - 1, bz); ++n; }
      if (bz > 0) { sum += baseAt(bx, bz - 1); ++n; }
      const float neighbors = n ? sum / static_cast<float>(n) : mediumHeight;
      baseAt(bx, bz) = std::clamp(0.88f * neighbors + 0.12f * mediumHeight + rng.Float(-3.4f, 3.4f),
                                  c.minBuildingHeight, c.maxBuildingHeight);
    }
  }

  for (const Lot& lot : AssignLots(c, &rng)) {
    const Span& sx0 = layout.xs[lot.cx0];
    const Span& sx1 = layout.xs[lot.cx1];
    const Span& sz0 = layout.zs[lot.cz0];
    const Span& sz1 = layout.zs[lot.cz1];
    const float sw = c.sidewalkWidth, d = c.buildingDepth;
    // Everything below is built in a canonical frame (u, v) where an L's
    // notch is the north-east corner, then mirrored back into world (x, z).
    const bool flipU = lot.notch && !lot.missingEast;
    const bool flipV = lot.notch && !lot.missingNorth;
    auto toU = [&](float x) { return flipU ? -x : x; };
    auto toV = [&](float z) { return flipV ? -z : z; };
    const float xa = toU(sx0.start), xb = toU(sx1.start + sx1.size);
    const float za = toV(sz0.start), zb = toV(sz1.start + sz1.size);
    const float U0 = std::min(xa, xb), U1 = std::max(xa, xb);
    const float V0 = std::min(za, zb), V1 = std::max(za, zb);
    float nu = U1, nv = V0;  // Notch edges (a rectangle has none).
    if (lot.notch) {
      const float worldX = lot.missingEast ? sx0.start + sx0.size : layout.xs[lot.cx0 + 1].start;
      const float worldZ = lot.missingNorth ? layout.zs[lot.cz0 + 1].start : sz0.start + sz0.size;
      nu = toU(worldX);
      nv = toV(worldZ);
    }
    auto box = [&](float u0, float v0, float u1, float v1, float h, bool building) {
      const float xl = flipU ? -u1 : u0, xr = flipU ? -u0 : u1;
      const float zl = flipV ? -v1 : v0, zr = flipV ? -v0 : v1;
      if (building) {
        AddBuilding(&scene, xl, zl, xr, zr, h, groundY);
      } else {
        const float baseY = groundY(0.5f * (xl + xr), 0.5f * (zl + zr));
        scene.sidewalks.push_back(
            AABB{glm::vec3(xl, baseY, zl), glm::vec3(xr, baseY + kSidewalkHeight, zr)});
      }
    };
    auto walk = [&](float u0, float v0, float u1, float v1) { box(u0, v0, u1, v1, 0.0f, false); };

    // Outer edge of the building ring (behind the sidewalk setback).
    const float iu0 = U0 + sw, iu1 = U1 - sw, iv0 = V0 + sw, iv1 = V1 - sw;
    const float inu = lot.notch ? nu - sw : iu1, inv = lot.notch ? nv + sw : iv0;

    // The whole block sits at curb height, buildings included.
    if (!lot.notch) {
      walk(U0, V0, U1, V1);
    } else {
      walk(U0, V0, nu, V1);
      walk(nu, nv, U1, V1);
    }
    if (lot.empty) continue;

    // Building runs in ring order. Horizontal runs own the corners; vertical
    // runs sit between and may open a gap at either end.
    struct Run { bool alongU; float a, b, c0, c1; };
    std::vector<Run> runs;
    if (!lot.notch) {
      runs = {{true, iu0, iu1, iv0, iv0 + d}, {true, iu0, iu1, iv1 - d, iv1},
              {false, iv0 + d, iv1 - d, iu0, iu0 + d}, {false, iv0 + d, iv1 - d, iu1 - d, iu1}};
    } else {
      runs = {{true, iu0, inu, iv0, iv0 + d}, {true, inu - d, iu1, inv, inv + d},
              {true, iu0, iu1, iv1 - d, iv1},
              {false, iv0 + d, inv, inu - d, inu}, {false, inv + d, iv1 - d, iu1 - d, iu1},
              {false, iv0 + d, iv1 - d, iu0, iu0 + d}};
    }
    const float base = baseAt(lot.cx0, lot.cz0);
    auto heightHere = [&] {
      return std::clamp(base + rng.Float(-0.6f, 0.6f), c.minBuildingHeight, c.maxBuildingHeight);
    };

    // Decide every junction up front so the lot is guaranteed a mix of
    // wall-to-wall and gapped runs.
    struct Side {
      std::vector<bool> inner;  // Junctions between this run's buildings.
      bool startGap = false, endGap = false;
    };
    std::vector<Side> sides(runs.size());
    struct Ref { size_t side; int index; };  // index -1 = start, -2 = end, >=0 inner.
    std::vector<Ref> refs;
    for (size_t s = 0; s < runs.size(); ++s) {
      const float len = runs[s].b - runs[s].a;
      const int lo = std::max(1, static_cast<int>(std::lround(len / 10.0f)));
      const int hi = std::max(lo, static_cast<int>(std::lround(len / 7.0f)));
      const int count = rng.Int(lo, hi);
      sides[s].inner.assign(count - 1, false);
      for (int i = 0; i < count - 1; ++i) refs.push_back({s, i});
      if (!runs[s].alongU) {
        refs.push_back({s, -1});
        refs.push_back({s, -2});
      }
    }
    auto set = [&](const Ref& r, bool v) {
      if (r.index >= 0) sides[r.side].inner[r.index] = v;
      else if (r.index == -1) sides[r.side].startGap = v;
      else sides[r.side].endGap = v;
    };
    std::vector<bool> isGap(refs.size());
    for (size_t i = 0; i < refs.size(); ++i) isGap[i] = rng.Chance(c.gapProbability);
    if (std::find(isGap.begin(), isGap.end(), true) == isGap.end()) {
      isGap[static_cast<size_t>(rng.Int(0, static_cast<int>(refs.size()) - 1))] = true;
    }
    if (std::find(isGap.begin(), isGap.end(), false) == isGap.end()) {
      isGap[static_cast<size_t>(rng.Int(0, static_cast<int>(refs.size()) - 1))] = false;
    }
    for (size_t i = 0; i < refs.size(); ++i) set(refs[i], isGap[i]);

    for (size_t s = 0; s < runs.size(); ++s) {
      const Run& r = runs[s];
      SplitRun(r.a, r.b, sides[s].inner, c.gapWidth, sides[s].startGap, sides[s].endGap,
               [&](float lo, float hi) {
                 if (r.alongU) box(lo, r.c0, hi, r.c1, heightHere(), true);
                 else box(r.c0, lo, r.c1, hi, heightHere(), true);
               });
    }
  }

  // A couple of towers: pick distinct buildings and stretch them well above
  // the medium-height fabric.
  const int towers = std::min<int>(c.towerCount, static_cast<int>(scene.obstacles.size()));
  std::vector<size_t> picked;
  while (static_cast<int>(picked.size()) < towers) {
    const size_t i = static_cast<size_t>(rng.Int(0, static_cast<int>(scene.obstacles.size()) - 1));
    if (std::find(picked.begin(), picked.end(), i) != picked.end()) continue;
    picked.push_back(i);
    AABB& bounds = scene.obstacles[i].bounds;
    bounds.max.y = bounds.min.y + rng.Float(c.towerMinHeight, c.towerMaxHeight);
  }

  // Squads line up on the west (Blue) and east (Red) rim streets, centered
  // on the middle east-west street so the z == midZ row has clear sightlines.
  const float spawnX = scene.mapHalfExtent - c.streetWidth * 0.5f;
  float midZ = 0.0f;
  if (c.blocksZ >= 2) {
    const Span& before = layout.zs[c.blocksZ / 2 - 1];
    midZ = 0.5f * (before.start + before.size + layout.zs[c.blocksZ / 2].start);
  }
  const float rows[3] = {midZ - 6.0f, midZ, midZ + 6.0f};
  for (int i = 0; i < 3; ++i) {
    Unit blue;
    blue.id = i;
    blue.team = Team::Blue;
    blue.position = glm::vec3(-spawnX, groundY(-spawnX, rows[i]), rows[i]);
    blue.facingYaw = 0.0f;
    blue.weapon = DefaultWeaponForUnit(blue.id);
    scene.units.push_back(blue);
  }
  for (int i = 0; i < 3; ++i) {
    Unit red;
    red.id = 3 + i;
    red.team = Team::Red;
    red.position = glm::vec3(spawnX, groundY(spawnX, rows[i]), rows[i]);
    red.facingYaw = kPi;
    red.weapon = DefaultWeaponForUnit(red.id);
    scene.units.push_back(red);
  }
  PlaceZiplines(&scene, UrbanBlocks(seed, c), seed, c);
  return scene;
}
}  // namespace

Scene GenerateUrbanMap(uint32_t seed, const MapGeneratorConfig& c) {
  Scene scene = GenerateUrbanMapImpl(seed, c);
  if (c.arteryCount == 0 && c.features.trees.mode != FeatureMode::Off) {
    std::vector<UrbanBlock> emptyBlocks;
    for (const UrbanLot& lot : UrbanLots(seed, c)) {
      if (!lot.empty) continue;
      emptyBlocks.push_back({lot.x0, lot.x1, lot.z0, lot.z1,
                             {{lot.x0, lot.z0}, {lot.x1, lot.z0},
                              {lot.x1, lot.z1}, {lot.x0, lot.z1}}});
    }
    EmitTrees(&scene, emptyBlocks, seed, c);
  }
  SuggestSpawnHints(&scene);
  return scene;
}

namespace {

// Deterministic integer hash (SplitMix-style avalanche), so the terrain is
// identical across platforms/standard libraries, like the Rng above.
uint32_t HashU32(uint32_t x) {
  x ^= x >> 16;
  x *= 0x7feb352du;
  x ^= x >> 15;
  x *= 0x846ca68bu;
  x ^= x >> 16;
  return x;
}

// Lattice value in [0, 1) at integer noise coordinates.
float LatticeValue(uint32_t seed, int ix, int iz) {
  const uint32_t h = HashU32(seed ^ HashU32(static_cast<uint32_t>(ix) * 0x9e3779b9u) ^
                             HashU32(static_cast<uint32_t>(iz) * 0x85ebca6bu));
  return static_cast<float>(h >> 8) / 16777216.0f;
}

// Smoothstep-interpolated value noise in [0, 1), lattice spacing 1.
float ValueNoise(uint32_t seed, float x, float z) {
  const float fx = std::floor(x), fz = std::floor(z);
  const int ix = static_cast<int>(fx), iz = static_cast<int>(fz);
  float tx = x - fx, tz = z - fz;
  tx = tx * tx * (3.0f - 2.0f * tx);
  tz = tz * tz * (3.0f - 2.0f * tz);
  const float v00 = LatticeValue(seed, ix, iz), v10 = LatticeValue(seed, ix + 1, iz);
  const float v01 = LatticeValue(seed, ix, iz + 1), v11 = LatticeValue(seed, ix + 1, iz + 1);
  const float v0 = v00 + (v10 - v00) * tx;
  const float v1 = v01 + (v11 - v01) * tx;
  return v0 + (v1 - v0) * tz;
}

}  // namespace

namespace {

Scene GenerateHillyMapImpl(uint32_t seed, const HillyMapConfig& c) {
  Scene scene;
  scene.mapHalfExtent = c.halfExtent;

  // Two octaves of value noise, both non-negative so the whole field sits at
  // or above y = 0 (valleys bottom out at the map's base plane).
  HeightField& ground = scene.ground;
  ground.step = c.cellSize;
  ground.minX = ground.minZ = -c.halfExtent;
  ground.nx = ground.nz = static_cast<int>(std::round(2.0f * c.halfExtent / c.cellSize)) + 1;
  ground.heights.resize(static_cast<size_t>(ground.nx) * ground.nz);
  const float baseFreq = 1.0f / c.hillWavelength;
  for (int iz = 0; iz < ground.nz; ++iz) {
    for (int ix = 0; ix < ground.nx; ++ix) {
      const float x = ground.minX + ix * ground.step;
      const float z = ground.minZ + iz * ground.step;
      const float coarse = ValueNoise(seed, x * baseFreq, z * baseFreq);
      const float fine = ValueNoise(seed ^ 0x51ed270bu, x * baseFreq * 2.7f, z * baseFreq * 2.7f);
      ground.heights[static_cast<size_t>(iz) * ground.nx + ix] =
          c.hillAmplitude * (coarse + 0.3f * fine);
    }
  }

  // Impassable rocks embedded in the slopes, kept out of the spawn strips.
  // Each sinks below the lowest nearby terrain and tops out above the
  // highest, so no slope exposes a floating base or a walk-over lip.
  Rng rng(seed);
  const float rockFieldMax = c.halfExtent - c.spawnMargin;
  for (int i = 0; i < c.rockCount; ++i) {
    const float hx = rng.Float(c.rockMinExtent, c.rockMaxExtent);
    const float hz = rng.Float(c.rockMinExtent, c.rockMaxExtent);
    const float cx = rng.Float(-rockFieldMax + hx, rockFieldMax - hx);
    const float cz = rng.Float(-c.halfExtent + hx + 2.0f, c.halfExtent - hz - 2.0f);
    float lo = std::numeric_limits<float>::infinity();
    float hi = -std::numeric_limits<float>::infinity();
    for (const float x : {cx - hx, cx, cx + hx}) {
      for (const float z : {cz - hz, cz, cz + hz}) {
        const float h = ground.HeightAt(x, z);
        lo = std::min(lo, h);
        hi = std::max(hi, h);
      }
    }
    scene.obstacles.push_back(Obstacle{
        AABB{glm::vec3(cx - hx, lo - 1.0f, cz - hz), glm::vec3(cx + hx, hi + c.rockHeight, cz + hz)}});
  }

  // Same 3v3 spawn rows as the urban generator, standing on the terrain.
  const float spawnX = c.halfExtent - 3.0f;
  const float rows[3] = {-6.0f, 0.0f, 6.0f};
  for (int i = 0; i < 3; ++i) {
    Unit blue;
    blue.id = i;
    blue.team = Team::Blue;
    blue.position = glm::vec3(-spawnX, ground.HeightAt(-spawnX, rows[i]), rows[i]);
    blue.facingYaw = 0.0f;
    scene.units.push_back(blue);
  }
  for (int i = 0; i < 3; ++i) {
    Unit red;
    red.id = 3 + i;
    red.team = Team::Red;
    red.position = glm::vec3(spawnX, ground.HeightAt(spawnX, rows[i]), rows[i]);
    red.facingYaw = kPi;
    scene.units.push_back(red);
  }
  return scene;
}

}  // namespace

Scene GenerateHillyMap(uint32_t seed, const HillyMapConfig& c) {
  Scene scene = GenerateHillyMapImpl(seed, c);
  SuggestSpawnHints(&scene);
  return scene;
}

}  // namespace tactics

namespace tactics {

Scene GenerateMapByKind(uint32_t seed, const std::string& kind) {
  if (kind == "hills") return GenerateHillyMap(seed);
  if (kind == "oil-rig") return GenerateOilRigMap(seed);
  MapGeneratorConfig config;
  if (kind == "urban") {
    config.blocksX = 4;
    config.blocksZ = 4;
  }
  return GenerateUrbanMap(seed, config);
}

std::vector<DistantPrism> BuildDistantCityByKind(uint32_t seed, const std::string& kind,
                                                 float mapHalfExtent) {
  if (kind == "hills" || kind == "oil-rig") return {};
  MapGeneratorConfig config;
  if (kind == "urban") {
    config.blocksX = 4;
    config.blocksZ = 4;
  }
  return BuildDistantCity(seed, config, 5.4f * mapHalfExtent);
}

}  // namespace tactics
