#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

namespace tactics {

enum class Team { Blue, Red };

inline Team OpposingTeam(Team team) {
  return team == Team::Blue ? Team::Red : Team::Blue;
}

// Axis-aligned bounding box in world space (Y is up).
struct AABB {
  glm::vec3 min{0.0f};
  glm::vec3 max{0.0f};

  glm::vec3 Center() const { return (min + max) * 0.5f; }
  glm::vec3 HalfExtents() const { return (max - min) * 0.5f; }
};

// Semantic tag used only to group static render geometry; collision, LOS,
// and navigation treat every kind identically. Pier marks the overpass
// bents' columns and footings (issue #223).
// Wall: one thin wall piece of an enterable (hollow) building, laid out as
// {outer start, outer end, inner end, inner start} so footprint sides 0 and
// 2 are its outer and inner faces and sides 1/3 (plus top and bottom) are
// the ends and the window/door reveals (see MapGenerator's CutWindows).
// Gameplay treats it like Generic; the renderer's see-through outline pass
// draws only its two long faces so each window gets a single frame.
// Rubble: a debris chunk a blast knocked loose, at rest where the server's
// rigid-body simulation left it (see WorldChangeKind::Debris). Its footprint
// and bounds are the vertical envelope of the tilted body (see
// Obstacle::rubble), so it collides and blocks sight like everything else;
// drawn dynamically (it tumbles before it rests), so the static obstacle mesh
// skips it. A later blast throws it again.
// Interior: a partition or piece of furniture standing inside an enterable
// building (Obstacle::building names it). Gameplay treats it like Generic;
// the see-through view hides it with the building's plain translucent shell
// and draws it with the floors once a figure or plan is inside.
enum class ObstacleKind { Generic, StreetFurniture, Pier, Cover, Wall, Rubble, Interior };

// Street fixtures the renderer batches as static geometry: post-sized furniture
// and cover-sized street items (parked cars, planters, dumpsters, ...).
inline bool IsStreetFixture(ObstacleKind kind) {
  return kind == ObstacleKind::StreetFurniture || kind == ObstacleKind::Cover;
}

// Visible model beside a conservative collision/LOS box. Explicit types keep
// rendering independent of dimensions (and let tests verify each prop spawns).
// ParkedCar, Suv and Pickup park along the curb; a CoachBus stands in the
// middle of the street and, unlike every other cover item, is taller than a
// standing eye.
enum class StreetFixtureModel {
  None, ParkedCar, Suv, Pickup, CoachBus, Bench, Newsstand, Planter, Dumpster, TrashBin, FireHydrant,
  ParkingMeter, Mailbox
};

// Gameplay box of each fixture model: extent along its heading (local +X),
// height above its feet, and depth across (local +Z). The generator sizes
// collision boxes from this, and the asset gallery builds the same box, so
// the two never drift apart.
inline glm::vec3 StreetFixtureExtent(StreetFixtureModel model) {
  switch (model) {
    case StreetFixtureModel::ParkedCar: return {4.2f, 1.30f, 1.8f};
    case StreetFixtureModel::Suv:       return {5.0f, 1.45f, 2.0f};
    case StreetFixtureModel::Pickup:    return {5.4f, 1.42f, 1.95f};
    case StreetFixtureModel::CoachBus:  return {12.0f, 3.30f, 2.5f};
    case StreetFixtureModel::Bench:     return {2.4f, 1.10f, 0.55f};
    case StreetFixtureModel::Newsstand: return {1.0f, 1.35f, 0.55f};
    case StreetFixtureModel::Planter:   return {1.2f, 0.80f, 0.55f};
    case StreetFixtureModel::Dumpster:  return {1.2f, 1.20f, 1.8f};
    case StreetFixtureModel::TrashBin:  return {0.36f, 0.95f, 0.36f};
    case StreetFixtureModel::FireHydrant: return {0.26f, 0.70f, 0.26f};
    case StreetFixtureModel::ParkingMeter: return {0.22f, 1.35f, 0.22f};
    case StreetFixtureModel::Mailbox:    return {0.34f, 1.05f, 0.26f};
    case StreetFixtureModel::None:      break;
  }
  return glm::vec3(0.0f);
}

// Vehicles parked along the curb: they sit in the street at road grade and
// are low enough to climb onto.
inline bool IsCurbVehicle(StreetFixtureModel model) {
  return model == StreetFixtureModel::ParkedCar || model == StreetFixtureModel::Suv ||
         model == StreetFixtureModel::Pickup;
}

// A map obstacle: an impassable prism. Nothing is climbed by flag (issue
// #40): a figure gets onto raised geometry only over a WalkSurface ramp or
// stair, so a crate or parked car that can be stood on carries a top
// WalkSurface plus a ramp (see AddClimbRamp in Scene.h).
struct Obstacle {
  AABB bounds;
  // Optional convex XZ footprint in counter-clockwise order. Empty keeps the
  // historical rectangular `bounds` footprint. `bounds` remains the broad
  // phase and vertical extent; collision, LOS, navigation and rendering use
  // these vertices when present.
  std::vector<glm::vec2> footprint;
  // Small curb-side items share collision/LOS semantics with every other
  // obstacle but are tagged so the renderer can batch their static geometry.
  ObstacleKind kind = ObstacleKind::Generic;
  // Index into Scene::buildings when this prism is (part of) a generated
  // building, else -1 (hand-placed boxes, rocks, pier columns, crates). The
  // renderer reads the building's facade style through it.
  int building = -1;
  // Blocks movement and LOS but is never drawn: the unseen wall along a
  // terrain cliff edge, whose face the terrain mesh itself renders.
  bool navOnly = false;
  // Low edge a figure can rest its elbows on (issue #369): a window sill or a
  // deck railing. Standing beside one (see ClassifyAttackPosition) is an
  // attack position. Set by the generator / SightObstacles, never inferred.
  bool leanable = false;
  StreetFixtureModel fixtureModel = StreetFixtureModel::None;
  float fixtureYaw = 0.0f;    // Local +X heading; local +Z points toward the block.
  float fixtureBaseY = 0.0f;  // Visible feet rest on the road/sidewalk above bounds.min.y.
  // Roll about the heading axis: 0 upright, pi overturned on its roof, +-pi/2
  // lying on a side (wrecks on the artery; their `footprint` is then an
  // arbitrarily rotated rectangle and the bounds follow the rolled body).
  float fixtureRoll = 0.0f;
  // Removed by a world change (see WorldChange.h). Dead obstacles keep their
  // index (Building::obstacle, FacadeOpening::obstacle, ... stay valid) but
  // are inert: parked off the map with no footprint, so collision, LOS,
  // navigation and rendering all ignore them.
  bool dead = false;
  // Optional wall-plane silhouette (destruction: fracture at random angles).
  // A convex CCW polygon in (u, y): u is world units along footprint edge
  // 0 -> 1 from footprint[0], y is world height. The solid is the prism
  // (footprint x bounds Y) intersected with this silhouette extruded through
  // the wall's thickness, so a fractured wall piece can carry slanted torn
  // edges while `bounds`/`footprint` stay its exact broad phase (the profile's
  // bounding box always matches them). Fracture pieces set it (the Voronoi
  // cell left standing, see game/Destruction.h); empty means the plain prism.
  // LOS/raycast and rendering honour it, and the ground navmesh narrows the
  // footprint to where the silhouette crosses a figure's body band.
  std::vector<glm::vec2> profile;
  // Rubble only: the chunk's true body, a convex prism of `outline` (local
  // x, y; counter-clockwise) extruded +-thickness/2 along local z, posed by
  // `pose` (local -> world). `footprint` / `bounds` are its vertical
  // envelope at rest, whatever the tilt. Empty outline: no body.
  struct RubbleBody {
    std::vector<glm::vec2> outline;
    float thickness = 0.0f;
    glm::mat4 pose{1.0f};
    // When the chunk actually comes to rest on the round clock: `landAt`
    // seconds into round `landRound`'s execution (set by ApplyDebris for
    // rubble born of an in-round blast; 0/0 means at rest from birth).
    // Until that moment the obstacle is dormant -- it blocks neither sight
    // nor movement, so planning sees the world as it is, not where chunks
    // will land; a figure sent through the landing spot is the player's
    // own gamble (the falling chunk kills it). Derived from the change's
    // round/at + flight duration, never serialized (every peer recomputes
    // the same values when it applies the log).
    int landRound = 0;
    float landAt = 0.0f;
  };
  RubbleBody rubble;
};

// False only for a Rubble obstacle whose chunk is still in flight at the
// given moment of the round clock: it has not landed yet, so it must not
// block sight or movement. `elapsed` counts only while `executing`.
inline bool RubbleAtRest(const Obstacle& o, int round, bool executing, float elapsed) {
  if (o.kind != ObstacleKind::Rubble) return true;
  if (round != o.rubble.landRound) return round > o.rubble.landRound;
  return executing && elapsed >= o.rubble.landAt;
}

// Building archetype (urban map issue #151, roadmap 3.2). Drawn per parcel
// from a street-class-weighted table with a per-block character bias;
// drives floor count/height (so the building's height) and the facade style.
enum class BuildingKind : uint8_t {
  Residential,  // Apartments: 3.0 floors, brick/plaster.
  MixedUse,     // Shops under apartments: 4.0 ground floor, awning.
  Office,       // 3.5 floors, glassy; upper storeys may step back.
  Commercial,   // Single-storey shop/warehouse hall, no awning (loading door).
  Civic,        // Landmark: the towers.
  Garage,       // Parking decks: low 2.8 floors, raw concrete.
};
constexpr int kBuildingKindCount = 6;
const char* BuildingKindName(BuildingKind kind);

// One generated building: the gameplay geometry stays the solid Obstacle
// prism(s); this record is the typology beside it.
struct Building {
  BuildingKind kind = BuildingKind::Residential;
  int floorCount = 1;
  float groundFloorHeight = 3.0f;  // First floor; the rest are floorHeight.
  float floorHeight = 3.0f;
  // Facade palette index the renderer reads (kind * variants + variant).
  int style = 0;
  int obstacle = -1;       // Base prism (full parcel footprint).
  int upperObstacle = -1;  // Top floor stepped back as its own prism (offices), else -1.
  int parcel = -1;         // Index into UrbanParcels(seed, config).
  int block = -1;
  // Ground level of the footprint (the base prism's min.y for solid
  // buildings; enterable ones have no such prism).
  float baseY = 0.0f;
  // Storeys, bottom-up: world y0..y1 of each floor.
  struct Floor { float y0 = 0.0f, y1 = 0.0f; };
  std::vector<Floor> floors;
  // Hollow building (issue #157): thin wall Obstacles around the footprint
  // with a doorway on the frontage edge, instead of a solid prism. `obstacle`
  // is then the roof slab (full footprint, bounds.min.y above head height).
  // Windows on every floor are real cutouts in the walls (issue #158).
  // Non-enterable buildings keep the solid-massing rendering.
  bool enterable = false;
  // Issue #398: no-detail building past the playable circle (a whole parcel
  // beyond it, or the outer part of one the circle cuts in two): a plain
  // solid prism -- never enterable, no facade openings, roof dressing,
  // interior floors or zipline roof. It still blocks movement and LOS.
  bool simplified = false;
  float doorWidth = 0.0f;   // Enterable only: frontage doorway size, per BuildingKind.
  float doorHeight = 0.0f;  // Lintel underside above the ground (>= kUnitHeight).
  // Enterable only: optional rear doorway (-1 = none, wall stays solid),
  // spanning u0..u1 along footprint edge `rearEdge`, same height as the
  // other rear doors.
  int rearEdge = -1;
  float rearU0 = 0.0f, rearU1 = 0.0f;
  // Enterable, multi-storey only (roadmap 5.4/5.5): every upper floor is one
  // or more convex WalkSurfaces (indices into Scene::walkSurfaces, bottom
  // floor first) linked as neighbours, with a ceiling slab Obstacle under
  // each; the flights of the single straight stair joining them (one per
  // storey gap, bottom-up) run along footprint edge `stairEdge`, spanning
  // stairU0..stairU1 from footprint[stairEdge], and cut a stairwell notch out
  // of every floor above the ground one. The ground flight connectsToGround.
  std::vector<int> floorSurfaces;
  std::vector<int> stairSurfaces;
  int stairEdge = -1;
  float stairU0 = 0.0f, stairU1 = 0.0f;
  // Renderer hints from the facade pass. The courtyard edge must face
  // open ground even when it has no rear door. -1 leaves the wall bare.
  int frontageEdge = -1;
  int courtyardEdge = -1;
  uint32_t exteriorSeed = 0;
  // Very large multi-storey buildings get further straight stairs, each on
  // its own interior wall far from the others (one flight per storey gap,
  // bottom-up, like `stairSurfaces`), so vertical traversal is not chokepointed.
  struct ExtraStair {
    int edge = -1;
    float u0 = 0.0f, u1 = 0.0f;
    std::vector<int> surfaces;
  };
  std::vector<ExtraStair> extraStairs;
  // The building's full outline (the parcel footprint). Generated buildings
  // always carry it; consumers must prefer it over `obstacle`'s footprint,
  // which for a roof-access building is only one piece of the split slab.
  std::vector<glm::vec2> footprint;
  // Roof access (issue #160, roadmap 5.6/5.7). A multi-storey enterable
  // building gets one more flight (`roofStair`, a stair WalkSurface) from its
  // top floor through a hatch in the roof slab onto a walkable roof: the
  // `roofSurfaces` pieces around the hatch, linked to each other and to the
  // flight (so the roof is reachable only up the stairs -- it never
  // connectsToGround). The slab (`obstacle` points at its first piece) is
  // emitted in pieces around the hatch. The flight runs along footprint edge
  // `roofStairEdge`, spanning roofU0..roofU1 from footprint[roofStairEdge]:
  // either the stairwell's own edge (one more flight in the main well) or
  // another interior wall (a free-standing flight, which notches the top
  // floor too). `roofBulkhead` roofs the hatch with a 3-walled bulkhead and
  // cap, its doorway at the high end of the climb; otherwise the hatch is
  // open to the sky. Empty roofSurfaces / roofStair == -1: no roof access
  // (single-storey buildings, solid buildings, MapGeneratorConfig::roofAccess
  // off). Such a roof still carries one lone walk slab (tagged with the
  // building, not listed here) reached only by jumping, climbing or dropping
  // from a neighbouring roof.
  std::vector<int> roofSurfaces;
  int roofStair = -1;
  int roofStairEdge = -1;
  float roofU0 = 0.0f, roofU1 = 0.0f;
  bool roofBulkhead = false;
  // Every prism of the building was removed by a world change.
  bool dead = false;

  float Height() const {
    return groundFloorHeight + static_cast<float>(floorCount - 1) * floorHeight;
  }
};

// Visual-only massing detail (roadmap 3.3): a vertical extrusion over a
// convex XZ footprint, flat between y0/y1 unless `top` supplies its surface.
// Blocks sight lines and FOV (see
// SightObstacles). Parapets, roof fixtures and deck rails also block
// walking: they are copied into WalkSurface::blockers of their roof slab or
// deck span. Awnings and pier caps are overhead. PierCap (the bent's
// hammerhead/crossbeam under the deck) and DeckRail (the overpass's raised
// sides, issue #223) belong to the highway, not a building: building == -1.
struct MassingDetail {
  enum class Kind : uint8_t { Parapet, RoofFixture, Awning, PierCap, DeckRail, Bulkhead };
  Kind kind = Kind::Parapet;
  std::vector<glm::vec2> footprint;  // Counter-clockwise.
  float y0 = 0.0f, y1 = 0.0f;
  int building = -1;
  // Optional sloped top for details that follow a planar surface. When
  // populated, the renderer extrudes this polygon vertically by `depth`
  // instead of drawing the conservative y0..y1 sight prism. Deck rails use
  // this so their top and bottom stay parallel to the ramp beneath them.
  std::vector<glm::vec3> top;
  float depth = 0.0f;
  bool dead = false;  // Its building was removed: footprint/top cleared, never drawn.
  // Intact rooftop water tank only. The drum is the sight/blocking prism.
  // Its conical lid and fittings come off when a cut leaves prism fragments.
  float tankRoofRise = 0.0f;
};

// A window or door on a generated building's facade (issue #152, roadmap
// 3.4). Openings are recorded as data; the renderer builds pane extrusions
// from them (window frames extruded out of the wall, doors and factory
// windows recessed into it), so stage 5 can turn the same records into real
// holes without re-rolling where they are. The opening lies on footprint edge `wallEdge`
// (footprint[wallEdge] -> footprint[wallEdge + 1]) of
// Scene::obstacles[obstacle]: `u0..u1` world units along that edge from its
// first vertex, `y0..y1` world heights. A door whose y0 sits above the wall
// base opens onto a raised stoop or rear platform (a facade WalkSurface
// emitted alongside it).
struct FacadeOpening {
  // Breach: a hole punched through the wall by a world change (WallHole).
  enum class Kind : uint8_t { Window, Door, Breach };
  Kind kind = Kind::Window;
  int building = -1;  // Index into Scene::buildings.
  int obstacle = -1;  // Wall prism the opening sits on.
  int wallEdge = 0;
  float u0 = 0.0f, u1 = 0.0f;
  float y0 = 0.0f, y1 = 0.0f;
  int floor = 0;
  bool dead = false;  // Its wall was removed; never drawn.
  // Set once the prism the opening was laid out on is fractured (world
  // change ObstacleReplaced): the world-space edge `u` runs along, so the
  // frame stays where it is on the standing pieces instead of dying with the
  // prism's index. Until then the edge is read off `obstacle`'s footprint.
  bool detached = false;
  glm::vec2 edgeA{0.0f}, edgeB{0.0f};
};

// A convex, planar walkable patch above (or sloping away from) the ground.
// Patches form a separate navigation layer, so a deck never erases the
// usable ground beneath it. Neighbour indices are explicit: overlapping XZ
// alone must not connect vertically separated surfaces.
struct WalkSurface {
  std::vector<glm::vec3> vertices;  // Counter-clockwise when viewed from above.
  std::vector<int> neighbors;
  bool connectsToGround = false;    // The lowest edge is a legal ground transition.
  // Explicit transitions for a surface whose legal exits are not its
  // lowest edge. Terrain-tunnel roofs use their long sides, where the roof
  // meets the surrounding raised level; the road below must not become an
  // accidental vertical shortcut. Empty keeps the historical lowest-edge
  // behaviour selected by connectsToGround.
  std::vector<glm::vec3> groundConnections;
  // Elevated highway deck/ramp patch. The renderer uses this to fade the
  // entire overpass (slabs, rails, caps and piers) as one occluder.
  bool overpass = false;
  // A restored piece of terrain over a tunnel bore. It participates in
  // navigation, LOS and shadow casting like any slab, but is rendered with
  // the terrain rather than the concrete deck batch.
  bool terrain = false;
  // A stair flight (roadmap 5.5): a steep sloped quad the renderer draws as
  // steps over the slope. Movement/LOS treat it like any other ramp.
  bool stair = false;
  // Invisible navigation proxy for a crate/car top or its ramp (AddClimbRamp):
  // the obstacle itself is what gets drawn, so the renderer skips the patch.
  bool climbProxy = false;
  // Balcony slab whose visible top the facade dressing already draws
  // (BuildingExterior's Landing): the deck batch skips the patch so the two
  // coplanar tops don't z-fight. Navigation, LOS and physics are unchanged.
  bool facadeDrawn = false;
  // Index into Scene::buildings when the patch is a floor or stair inside a
  // generated building (roadmap 5.4), else -1. The renderer fades it with
  // the rest of that building.
  int building = -1;
  // Convex XZ footprints standing on the patch (roof parapets, furniture)
  // that a figure can't walk into. Also used on through routes for furnished decks.
  std::vector<std::vector<glm::vec2>> blockers;
  // Flat deck carrying solid obstacles at this elevation. Project the live
  // obstacles into its navigation layer on every mesh build (including
  // after a blast), and route around them even when crossing other patches.
  bool furnished = false;
  // Removed or cut away by a world change: keeps its index but has no
  // vertices, neighbours or connections (every consumer skips such patches).
  bool dead = false;
};

// A pre-built zipline: a two-way cable between a ground anchor post and a
// rooftop anchor post (ground-to-roof access to a building). `a`/`b` are the
// anchor foot positions (where a rider steps on/off: street level at one end,
// the roof surface at the other, in either order); the cable runs between
// the post tops (see constants::kZiplinePostHeight) and the rider glides
// straight from one foot position to the other (hanging from the cable, see
// constants::kZiplineHangLift). One rider at a time. Riding costs
// ZiplineRideCost() of a figure's move budget.
struct Zipline {
  glm::vec3 a{0.0f};
  glm::vec3 b{0.0f};
  // Removed by a world change (ZiplineRemoved: its roof anchor collapsed).
  // Keeps its index; planning, execution and rendering all skip it.
  bool dead = false;

  float Length() const { return glm::distance(a, b); }
};

// Fixed exterior roof-access ladder (issue #559) on a windowless stretch of a
// low building's wall: two rails with rungs, caged (safety hoops) or open,
// from the ground to over the roof edge. It is built from rigid metal
// `sections`, one per storey, each bolted to the stretch of wall behind it.
// Climbing it is a TraversalKind::Ladder crossing between `foot` (the ground
// spot the climb starts from, facing the wall) and `landing` (the roof spot
// past the parapet), over `sill` (the highest lip on the way: the parapet top,
// or the roof itself). The ladder is a climb path only while every section
// is still attached: when the wall behind one is destroyed, that section
// detaches and falls whole (a rigid body: it never crumbles), breaking the
// climb.
struct LadderSection {
  float y0 = 0.0f, y1 = 0.0f;  // World heights of the rails this section carries.
  // Fell off its wall: round and seconds into that round's execution it let
  // go (the world change that took its wall), and its rigid-body flight from
  // there (kDebrisKeyDt apart; the last key is its rest pose). Derived on
  // every peer from the world log, never serialized.
  bool detached = false;
  int fallRound = 0;
  float fallAt = 0.0f;
  std::vector<glm::vec3> fallPosition;  // Centre of the section's body.
  std::vector<glm::quat> fallRotation;  // Relative to its pose on the wall.
};

struct WallLadder {
  glm::vec2 base{0.0f};          // XZ of the centreline on the wall's outer face.
  glm::vec2 normal{1.0f, 0.0f};  // Outward wall normal (unit, XZ).
  float groundY = 0.0f;          // Ground at the foot.
  float roofY = 0.0f;            // Roof walk surface.
  float sill = 0.0f;             // Crossing height at the top (parapet top or roofY).
  float railTop = 0.0f;          // Top of the rails (a grab height above `sill`).
  glm::vec3 foot{0.0f}, landing{0.0f};
  bool caged = false;
  int building = -1;
  std::vector<LadderSection> sections;  // Bottom-up.

  bool Intact() const {
    for (const LadderSection& s : sections) {
      if (s.detached) return false;
    }
    return !sections.empty();
  }
};

// Move-budget cost of riding `zipline` end to end: proportional to its
// length (constants::kZiplineCostFactor), in the same units as walking.
inline float ZiplineRideCost(const Zipline& zipline);

// Visual road pavement. Elevated/ramp pavement is represented by
// WalkSurface instead so its rendered geometry and gameplay surface are one
// and the same.
struct RoadSurface {
  std::vector<glm::vec3> vertices;
};

// A visual street fixture (issue #150): traffic lights at bigger junctions,
// stop/yield signs at smaller ones, street-name signs at block corners, and
// the curved arm/head of a lamp whose collision post remains an `Obstacle`.
// Fixtures are ignored by collision/navmesh/gameplay LOS, but their rendered
// geometry participates in both lighting shadows and the shadow-map FOV pass.
enum class StreetPropKind { TrafficLight, StopSign, YieldSign, StreetNameSign, LampPost };
struct StreetProp {
  StreetPropKind kind = StreetPropKind::TrafficLight;
  glm::vec3 position{0.0f};  // Foot of the post.
  float yaw = 0.0f;          // Facing/primary street heading about Y (0 = +X).
  // The other incident street's true heading for crossed street-name blades;
  // ignored by the other fixture kinds.
  float secondaryYaw = 0.0f;
};

inline std::vector<glm::vec2> ObstacleFootprint(const Obstacle& obstacle) {
  if (!obstacle.footprint.empty()) return obstacle.footprint;
  return {{obstacle.bounds.min.x, obstacle.bounds.min.z},
          {obstacle.bounds.max.x, obstacle.bounds.min.z},
          {obstacle.bounds.max.x, obstacle.bounds.max.z},
          {obstacle.bounds.min.x, obstacle.bounds.max.z}};
}

// Sampled ground elevation over a regular XZ grid: sample (ix, iz) sits at
// (minX + ix*step, minZ + iz*step). An empty field means flat ground at
// y = 0 everywhere (the hand-authored and terrain-disabled urban scenes), so every consumer
// can sample unconditionally. Queries outside the grid clamp to the border.
struct HeightField {
  float minX = 0.0f, minZ = 0.0f;
  float step = 1.0f;
  int nx = 0, nz = 0;  // Samples (grid vertices) per axis.
  std::vector<float> heights;  // nz rows of nx samples.

  bool Empty() const { return heights.empty(); }

  float At(int ix, int iz) const {
    ix = ix < 0 ? 0 : (ix >= nx ? nx - 1 : ix);
    iz = iz < 0 ? 0 : (iz >= nz ? nz - 1 : iz);
    return heights[static_cast<size_t>(iz) * nx + ix];
  }

  // Bilinear ground height at an arbitrary XZ point; 0 when Empty().
  float HeightAt(float x, float z) const {
    if (Empty()) return 0.0f;
    const float fx = (x - minX) / step;
    const float fz = (z - minZ) / step;
    const int ix = static_cast<int>(std::floor(fx));
    const int iz = static_cast<int>(std::floor(fz));
    const float tx = fx - std::floor(fx);
    const float tz = fz - std::floor(fz);
    const float h00 = At(ix, iz), h10 = At(ix + 1, iz);
    const float h01 = At(ix, iz + 1), h11 = At(ix + 1, iz + 1);
    const float h0 = h00 + (h10 - h00) * tx;
    const float h1 = h01 + (h11 - h01) * tx;
    return h0 + (h1 - h0) * tz;
  }

  // Height of the actual rendered terrain triangles at (x,z). The renderer
  // splits every cell along its min/min -> max/max diagonal; this differs
  // from bilinear HeightAt inside a non-planar cell. Visibility uses this
  // form so its terrain occlusion agrees with the shadow-map FOV mask.
  float MeshHeightAt(float x, float z) const {
    if (Empty()) return 0.0f;
    if (nx < 2 || nz < 2 || step <= 0.0f) return At(0, 0);
    const float fx = std::clamp((x - minX) / step, 0.0f, static_cast<float>(nx - 1));
    const float fz = std::clamp((z - minZ) / step, 0.0f, static_cast<float>(nz - 1));
    const int ix = std::min(static_cast<int>(std::floor(fx)), nx - 2);
    const int iz = std::min(static_cast<int>(std::floor(fz)), nz - 2);
    const float tx = fx - ix;
    const float tz = fz - iz;
    const float a = At(ix, iz);
    if (tx >= tz) {
      const float b = At(ix + 1, iz);
      const float d = At(ix + 1, iz + 1);
      return a + (b - a) * tx + (d - b) * tz;
    }
    const float c = At(ix, iz + 1);
    const float d = At(ix + 1, iz + 1);
    return a + (d - c) * tx + (c - a) * tz;
  }
};

inline std::vector<AABB> ObstacleBounds(const std::vector<Obstacle>& obstacles) {
  std::vector<AABB> result;
  result.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) result.push_back(obstacle.bounds);
  return result;
}

// Map/world tuning constants shared across gameplay systems.
namespace constants {
constexpr float kMapHalfExtent = 15.0f;  // Default scene's half-size (~30x30); generated scenes set Scene::mapHalfExtent.
constexpr float kAgentRadius = 0.4f;     // Padding used to inflate obstacles for the navmesh.
// Navmesh padding for unseen nav-only walls (terrain cliff edges). They guard
// a drop, not solid geometry a body could clip into, so a figure may stand at
// the brink; the thin wall still blocks any path crossing it.
constexpr float kNavWallPad = 0.1f;
constexpr float kUnitHalfWidth = 0.35f;
constexpr float kUnitHeight = 1.8f;
// What a figure steps over without breaking stride: a stub left at the foot
// of a breach, a debris chunk lying flat on the ground. With kUnitHeight it
// bounds the walk band -- the heights a standing body actually occupies --
// used to decide what blocks walking (navmesh) and what rubble may pin a
// figure (destruction planning).
constexpr float kStepOverHeight = 0.35f;
constexpr float kEyeHeight = 1.5f;
// Ground beneath a deck/ramp is only walkable with at least this much headroom.
constexpr float kMinDeckHeadroom = 2.2f;
// Steepest ground a figure can walk (rise over run). Stair flights (0.8) and
// road ramps (0.3) pass; the sheer sides of stair, ramp and level blocks do
// not, so an upper level is reachable only by walking up its stair or ramp.
// Equivalent to a 0.3 step over one 0.25 sample.
constexpr float kMaxWalkSlope = 1.2f;
// Where a locked-on shot aims on the target figure: torso center height.
// Shared by the ballistics (burst aim point), the staged-lock "+" marker and
// the planned-shot cone, so what the cone shader shows is what gets shot at.
constexpr float kTorsoAimHeight = 0.9f;
// Crouch pose sim geometry (issues #290/#292). Holding the crouch shrinks
// the figure the sim shoots at and sees, not just the drawn rig: Bounds()
// drops to kCrouchedHeight, the sighting/lock probe to kCrouchEyeHeight and
// the torso aim point to kCrouchChestHeight, each blended by the pose's
// 0..1 coverBlend so the box tracks the animation (cf. the knockdown
// collapse). The figure's *own* eye stays at kEyeHeight -- it peeks over
// the blocker -- so the stand-back-up-when-flanked rule
// (GameLogic::CoverExposedToSightedEnemy) still sights approaching enemies.
constexpr float kCrouchedHeight = 1.15f;   // Top of the crouched body.
constexpr float kCrouchEyeHeight = 1.0f;   // Head/sight probe of the crouched pose.
constexpr float kAttackLeanReach = 0.25f;  // Head/weapon reach over a sill or railing (issue #369).
// Attack-position up/down look (issue #370): the facing pitch is held within
// +-kAttackPitchArc. Pitching *down* (negative) leans the figure further out
// over the edge -- kAttackLeanDownReach more forward reach and
// kAttackLeanDownDip of eye dip at the full arc -- to see close under the
// obstacle face. Pitching *up* crouches it behind the sill: the eye pulls
// back by kAttackCrouchPull and drops by kAttackCrouchDrop, widening the
// upward sightline through the opening. All blended by coverBlend.
constexpr float kAttackPitchArc = 30.0f * 3.14159265358979f / 180.0f;
constexpr float kAttackLeanDownReach = 0.20f;
constexpr float kAttackLeanDownDip = 0.12f;
constexpr float kAttackCrouchPull = 0.15f;
constexpr float kAttackCrouchDrop = 0.35f;
constexpr float kCrouchChestHeight = 0.7f; // Chest a shot at the crouched pose aims for.
// Sighting range: effectively unlimited (exceeds any generated map's diagonal).
// Visibility stays on this so capping the shot range doesn't shrink what a team sees.
constexpr float kSightRange = 250.0f;
// Shot range cap: 3x the 20-unit per-round walking distance (4.0 speed * 5.0 s).
constexpr float kShootRange = 60.0f;
// Gun tip while aiming (figure-local: forward / up / right of the feet): the
// right arm and pistol extended level from the shoulder. Shots and the shot
// cone start here, not at the head.
constexpr float kMuzzleForward = 0.85f;
constexpr float kMuzzleHeight = 0.93f;
constexpr float kMuzzleSide = 0.30f;
constexpr float kConeStartAlpha = 0.5f;  // Shot-cone opacity at the gun tip; fades to 0 at kShootRange.
constexpr float kShootHalfFovDegrees = 75.0f;  // 150 degree total FOV cone.
constexpr float kKnockdownDuration = 0.4f;  // Seconds for the rigid (non-ragdoll) tip-over.
// Longest a ragdoll fall can run (gfx/Ragdoll.h simulates at most this much);
// knockdownElapsed stops here. It only advances while a round executes (or
// the match is over), so a fall cut short by the end of a round freezes and
// resumes with the next one.
constexpr float kKnockdownMaxSeconds = 5.0f;
// Visual-only figure animation (procedural humanoid, see gfx/SceneRenderer):
// the walk cycle is driven by distance travelled -- one full stride cycle
// (both legs) per kWalkStrideLength world units, so limbs stay in step with
// the ground at any run speed -- and blends in/out with an exponential
// decay at kWalkBlendRate (same damping form as the camera zoom) so a
// figure stopping mid-stride settles instead of snapping to rest.
constexpr float kWalkStrideLength = 1.5f;
constexpr float kWalkBlendRate = 12.0f;  // Per second; ~90% settled after 0.2 s.
// Turn animation (issue #237): the drawn heading trails the sim's discrete
// facing and closes the gap with an ease-out (kTurnLagRate, exponential, so
// big turns start fast) plus a linear floor (kTurnMinSpeed) so it finishes
// promptly. Roughly 0.15 s for 45-90 degrees and 0.2 s for a 180 about-face.
constexpr float kTurnLagRate = 14.0f;      // Per second.
constexpr float kTurnMinSpeed = 6.0f;      // Radians per second.
// A shooter's drawn heading eases onto the shot bearing and holds it for this
// long into the shot beat (the rest is the lower-weapon tail); after that it
// eases back to the sim facing (e.g. the direction of travel).
constexpr float kShootTurnHold = 0.45f;
// Duration of the CC0 idle clip retargeted by the procedural figure rig.
constexpr float kIdleAnimDuration = 3.3333333f;
// Quick-draw pistol beat played by a shooter whose shot resolves: a short
// draw/aim raise, then a recoil kick that decays back down. Purely
// presentational; hit resolution itself stays instantaneous.
constexpr float kShootAnimDuration = 0.7f;
// Time into the shot beat at which the draw/raise ends and the muzzle
// fires (the recoil kick starts). Follow-up shots of a burst (issue #140)
// re-trigger the beat from here while it is still playing, so the weapon
// stays shouldered between shots instead of re-drawing every time.
constexpr float kShootRecoilStart = 0.12f;
constexpr float kMoveSpeed = 4.0f;  // Default run speed, world units per second.
// WEGO rounds: both teams' committed plans execute together over one
// fixed-length window. A figure's plannable move distance is bounded by
// runSpeed * kRoundDuration, so every move animation fits in the window.
constexpr float kRoundDuration = 5.0f;  // Seconds of execution per round.
// Issue #527: how far ahead (in seconds of its own walking) a mover checks
// its path for a visible solid debris chunk about to occupy it, and the
// clearance (beyond the body radius) it keeps from one.
constexpr float kDebrisStopLookahead = 1.0f;
constexpr float kDebrisStopClearance = 0.2f;
// Tactical peek (issue #291, reworked in PR #371): a figure on a tactical
// cover tile can spend its round's action leaning out past the corner --
// the feet stay planted on the tile while the torso turns toward the wall
// and the head tips past the edge (Unit::PeekLeanOffset). The leaned
// eye/sight/aim points move with the lean, so during the hold the figure
// sees around the wall and its exposed head/torso is itself visible and
// shootable. The whole beat is a fixed, clock-driven schedule inside the
// round window so simulator, followers and replays all see the same
// exposure.
constexpr float kPeekOutSeconds = 0.7f;     // Lean out past the corner.
constexpr float kPeekHoldSeconds = 1.6f;    // Exposed at the leaned-out hold.
constexpr float kPeekReturnSeconds = 0.7f;  // Pull back into cover.
constexpr float kPeekTotalSeconds = kPeekOutSeconds + kPeekHoldSeconds + kPeekReturnSeconds;
static_assert(kPeekTotalSeconds < kRoundDuration,
              "a peek must finish inside its round's execution window");
// Fixed step the headless simulators advance a round in (the server and the
// in-process scenario runner), so reactions that trigger on the first tick
// something is seen resolve identically in every test topology.
constexpr float kSimStepSeconds = 1.0f / 30.0f;
// Visual length of the rendered FOV cone overlay. Sized off kSightRange
// (bigger than any map's diagonal) so the cone reaches the map edge no matter
// where a unit stands or faces; the renderer clips each ray at the map
// boundary.
constexpr float kFovConeVisualRange = kSightRange;
// Enemy ghosts: a figure continuously in FOV leaves one sample per interval
// (plus one on entry) during a turn. Ghosts and bullet tracers show for that
// turn only: once it ends each fades out over kGhostFadeDuration, starting
// at the moment it appeared (same order and spacing). Nothing carries over
// to the next turn.
constexpr float kSightingSampleInterval = 0.5f;
constexpr float kGhostFadeDuration = kSightingSampleInterval;
// Timeline replay has no planning phase to fade in, so ghosts and tracers
// instead live on their own clock and carry over into the next turn: a ghost
// holds kReplayGhostHold after appearing, then fades over kGhostFadeDuration;
// a bullet line fades out over kReplayTracerLife after the shot.
constexpr float kReplayGhostHold = 1.0f;
constexpr float kReplayTracerLife = 1.0f;
// Ziplines: ride cost per world unit of cable, as a fraction of the cost of
// walking the same distance (0.25 = riding is 4x cheaper than running, so a
// 20-unit line costs 5 units of the 20-unit round budget). Longer line =
// more of the turn spent. Tune here; everything (planning, frontier,
// execution speed) derives from it.
constexpr float kZiplineCostFactor = 0.25f;
constexpr float kZiplinePostHeight = 1.7f;  // Short anchor post: cable-end height above its foot position.
// A rider hangs from a trolley on the cable with the feet this far above the
// foot-to-foot line mid-ride; the lift eases in over the first (mount) and
// out over the last (dismount) kZiplineMountDistance of the cable.
constexpr float kZiplineHangLift = 0.2f;
constexpr float kZiplineMountDistance = 1.4f;
// Wall ladders (issue #559): climbing is slow -- a metre of rise takes
// kLadderSecondsPerMetre (4 m of run at kMoveSpeed), plus a mount beat at the
// foot and a swing over the roof edge at the top. A six-storey ladder takes
// several turns; the figure stays on it between them.
constexpr float kLadderSecondsPerMetre = 1.0f;
constexpr float kLadderMountSeconds = 0.5f;
constexpr float kLadderOverSeconds = 1.0f;
constexpr float kLadderHalfWidth = 0.24f;    // Rail centre to ladder centreline.
constexpr float kLadderStandOff = 0.2f;      // Wall face to the rail centres.
constexpr float kLadderRungSpacing = 0.3f;
constexpr float kLadderCageRadius = 0.36f;   // Safety hoops, about the rung line.
constexpr float kLadderGrabHeight = 1.0f;    // Rails past the top lip, to hold onto.
// Free-aim shooting (issue #129). Friendly fire is on by default; the single
// flag below (mirrored per GameLogic instance, settable from scenarios) is
// the one switch that disables it, making friendlies transparent to the
// ballistic trace.
constexpr bool kFriendlyFireDefault = true;
// A free-aim trace flies until it hits something, capped at the sight range
// (chance has long since fallen off by then; there is no hard shot range cap).
constexpr float kAimTraceRange = kSightRange;
// Throw action (grenades, issue #349). Planning rules: the aim point must
// lie within kThrowRange (horizontal distance) of the thrower, and the
// thrower needs a grenade in its supply (kStartingGrenades at match start;
// committing a Throw spends one). The flight is a ballistic arc from the
// hand (kThrowReleaseHeight above the feet) under constant gravity
// kThrowGravity; the flight time is the 3D distance to the aim point /
// kThrowFlightSpeed (never under kThrowMinFlightSeconds), so the pace does
// not depend on the target's height. SimulateThrow steps it at the fixed
// kSimStepSeconds (30 Hz), bouncing off obstacles/walk surfaces/terrain
// (restitution kGrenadeRestitution vertically, kGrenadeFriction kept
// tangentially; slower than kGrenadeRestSpeed on a floor contact = at
// rest), and the grenade detonates kGrenadeFuseSeconds after release (or
// earlier, an airburst: the planner may shorten the fuse down to
// kMinThrowFuseSeconds, in kSimStepSeconds steps, so it goes off at that
// point of the arc, possibly mid-air). A throw chained late in the turn may
// detonate after the 5 s mark: the grenade then hangs frozen in flight
// through planning and goes off early in the next round (issue #513). An
// aim point past kThrowRange is clamped back to the farthest reachable
// point in that direction (issue #513). The blast kills figures whose torso is
// within kGrenadeBlastRadius of the detonation point unless geometry blocks
// the line from the blast centre (lifted kGrenadeBlastLift off the surface
// so the resting grenade doesn't occlude itself on the floor).
constexpr float kThrowRange = 25.0f;
constexpr int kStartingGrenades = 2;
constexpr float kGrenadeBlastRadius = 4.0f;
constexpr float kThrowReleaseHeight = 1.5f;
constexpr float kThrowGravity = 20.0f;  // Constant, so pace is independent of target height.
constexpr float kThrowFlightSpeed = 16.0f;
constexpr float kThrowMinFlightSeconds = 0.5f;
constexpr float kGrenadeFuseSeconds = 2.0f;
constexpr float kMinThrowFuseSeconds = 0.3f;  // Shortest airburst fuse.
constexpr float kGrenadeRadius = 0.12f;
constexpr float kGrenadeRestitution = 0.4f;
constexpr float kGrenadeFriction = 0.3f;
constexpr float kGrenadeRestSpeed = 2.0f;
constexpr float kGrenadeBlastLift = 0.3f;
// Debug-menu grenade launch speed (camera -> along its view direction).
constexpr float kDebugGrenadeSpeed = 60.0f;
// How long the explosion visual (flash + expanding ring) stays on screen.
constexpr float kExplosionVisualSeconds = 0.9f;
// Neutral flag objective (CTF part 1). A living figure whose path touches
// the flag -- within kFlagGrabRadius in XZ and kFlagGrabHeight vertically
// (so a deck above/below the flag does not grab it) -- picks it up for free.
constexpr float kFlagGrabRadius = 0.6f;
constexpr float kFlagGrabHeight = 1.2f;
// Grenade throw beat on the thrower: a short wind-up (arm cocked back), then
// the overarm release at kThrowReleaseTime and a follow-through. Purely visual.
constexpr float kThrowAnimDuration = 0.8f;
constexpr float kThrowReleaseTime = 0.3f;
constexpr float kGrabAnimDuration = 0.6f;  // Visual reach/pickup beat on the grabber.
constexpr float kFlagDropDuration = 0.8f;  // Visual drop/plant settle of a dropped flag.
}  // namespace constants

inline float ZiplineRideCost(const Zipline& zipline) {
  return zipline.Length() * constants::kZiplineCostFactor;
}

}  // namespace tactics
