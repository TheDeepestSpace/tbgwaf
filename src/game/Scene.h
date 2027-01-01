#pragma once

#include <array>
#include <optional>
#include <vector>

#include "game/Types.h"
#include "game/Unit.h"

namespace tactics {

// A stair up one terrain level (issue #155): a flight attached along the
// cliff face on its low side, climbing parallel to it, then a flat landing
// at the level's height that lets onto the level over the cliff top.
// `bottom` is the ground point at the flight's foot, `top` the ground point
// on the level beside the landing.
struct TerrainAccess {
  glm::vec3 bottom, top;
  float width = 2.4f;
};

// One map-spanning terrain step: ground on the `raisedNormal` side of the
// level edge sits `rise` higher, behind a sheer cliff. The edge is a bent
// polyline (issue #517), `points`, ordered along the main axis `dir`: a
// graph over that axis (every line along `raisedNormal` crosses it once),
// whose end segments continue as rays. With `points` empty the edge is the
// straight step line through `lineOrigin` along `dir`. The edge is a block
// boundary like a street: a 6.4-unit band centered on it is carved from the
// blocks on both sides, its low half holding the stairs. Steps overlap into
// nested tiers (edges never cross); highway ramps and the stairs climb them.
struct TerrainWall {
  glm::vec2 origin{0.0f}, dir{1.0f, 0.0f};
  glm::vec2 raisedNormal{0.0f, 1.0f};
  glm::vec2 lineOrigin{0.0f};  // A point on the edge (== origin).
  float rise = 0.0f;
  std::vector<glm::vec2> points;
  std::vector<TerrainAccess> accesses;
};

// The wall's edge polyline (`points`, or a long straight stretch of its step
// line when those are empty).
std::vector<glm::vec2> TerrainWallPolyline(const TerrainWall& wall);

// Signed offset of `p` from a level-edge graph polyline, measured along `up`
// (perpendicular to `dir`, the axis the points are ordered along): > 0 on
// the `up` side. The end segments continue as rays.
float LevelEdgeOffset(const std::vector<glm::vec2>& points, glm::vec2 dir, glm::vec2 up,
                      glm::vec2 p);
// > 0 on the wall's raised side.
float TerrainWallOffset(const TerrainWall& wall, glm::vec2 p);

// The part of the convex `polygon` on the `up` side of a level-edge graph
// polyline (see LevelEdgeOffset), as convex pieces: split only where the
// edge bends away from that side.
std::vector<std::vector<glm::vec2>> ClipToLevelEdgeSide(const std::vector<glm::vec2>& polygon,
                                                        const std::vector<glm::vec2>& points,
                                                        glm::vec2 dir, glm::vec2 up);

// One stair up a level, as drawn: a sloped flight quad hugging the cliff on
// its low side and a flat landing quad at the level's height past its head,
// both extruded down to `base` as one concrete wedge. Movement follows the
// same grades in `ground`.
struct TerrainStair {
  std::vector<glm::vec3> flight, landing;  // Four vertices each.
  float base = 0.0f;                       // Ground height at the foot.
};

// A road bored through a raised terrain band (issue #156). `bore` is the
// convex opening cut from the solid tier, portal to portal. The road follows
// the sampled ground below it; `roof` restores the walkable level above as a
// slab, with enough clearance for figures underneath. Highway and local
// streets share this representation.
struct TerrainTunnel {
  std::vector<glm::vec2> bore;
  std::vector<glm::vec3> roof;
  glm::vec3 entrance{0.0f}, exit{0.0f};
  float width = 0.0f;
  int roofSurface = -1;
  bool highway = false;
};

// Hardcoded Stage-A scene: a ~30x30 unit field with box-shaped obstacles and
// two 3-figure squads facing each other across the map.
// Neutral flag objective (CTF part 1). Off by default so existing scenes are
// unaffected. When enabled the flag starts at `position` (the nearest free
// spot to the map center when unset).
struct FlagConfig {
  bool enabled = false;
  std::optional<glm::vec3> position;  // y == 0 means "on the ground there".
  // true: the figure that grabs the flag wins at once (part 1). false: the
  // flag is only carried/dropped and play continues (scaffolding for the
  // bring-it-home mode of part 2).
  bool winOnGrab = true;
};

// Artifact collectibles (regular mode). On for every scene; scenes without an
// enterable building simply get none. `count` < 0 draws kArtifactMinCount..
// kArtifactMaxCount from `seed`; >= 0 forces that many (tests).
struct ArtifactConfig {
  bool enabled = true;
  int count = -1;
  uint32_t seed = 0;  // Placement seed; map generators set it to the map seed.
  // Explicit loose artifacts (scenarios/tests): placed in addition to the
  // seeded ones, so pair with `count: 0` for an exact layout.
  std::vector<glm::vec3> positions;  // y == feet level; the ball rests above it.
};

// Generator-suggested placement (XZ). Unset hints keep a scene's own units and
// the flag's default; see SuggestSpawnHints / ApplySpawnHints.
struct SpawnHints {
  std::optional<glm::vec2> blue;  // Center of Blue's spawn area.
  std::optional<glm::vec2> red;   // Center of Red's spawn area (opposite corner).
  std::optional<glm::vec2> flag;  // Preferred flag spot (map center).
};

// A level block inside its sidewalk ring. Four paths meet at an octagonal
// plaza. The lawns between them constrain the placement of solid trees.
// All polygons are convex, in XZ at center.y, and walkable at ground level.
struct UrbanPark {
  glm::vec3 center{0.0f};
  std::vector<glm::vec2> plaza;
  std::array<std::vector<glm::vec2>, 4> paths, lawns;

  bool operator==(const UrbanPark& other) const {
    return center == other.center && plaza == other.plaza && paths == other.paths &&
           lawns == other.lawns;
  }
};

// Visual instance only; each tree also gets a solid navOnly obstacle
// (TreeOccluder) that blocks movement, sight lines and FOV.
// The renderer batches three procedural meshes using these seeded transforms.
struct TreeDecoration {
  glm::vec3 position{0.0f};
  float scale = 1.0f;
  float yaw = 0.0f;
  float tint = 1.0f;
  int variant = 0;

  bool operator==(const TreeDecoration& other) const {
    return position == other.position && scale == other.scale && yaw == other.yaw &&
           tint == other.tint && variant == other.variant;
  }
};
// Conservative horizontal extent of every procedural canopy, before scaling.
constexpr float kTreeCanopyRadius = 2.4f;

// The solid, opaque prism standing in for a tree, from the ground to the
// crown top: blocks movement, LOS and the CPU FOV overlay, never drawn (the
// baked tree mesh is the visual). EmitTrees appends one per tree to
// Scene::obstacles (navOnly). The shadow-map FOV mask casts the visible tree
// mesh instead, so the overlay follows the visual silhouette.
Obstacle TreeOccluder(const TreeDecoration& tree);

// One prism of the simplified city continuation beyond the playable square
// (issues #397/#398): a convex footprint extruded from the flat `base` up to
// a per-vertex `top` (roads/decks ride their grade, so their tops can
// slope). Visual-only: BuildDistantCity (MapGenerator) emits them by running
// the same seed's street, block and parcel passes past the edge, and the
// renderer draws them through the regular lit pipeline in the playable
// map's own style -- just simplified: no windows, floors, FoV or gameplay.
// Hand-authored scenes leave Scene::distantCity empty.
struct DistantPrism {
  enum class Kind : uint8_t { Ground = 0, Road = 1, Building = 2, Deck = 3, Sidewalk = 4 };
  std::vector<glm::vec2> footprint;  // Convex, CCW.
  std::vector<float> top;            // One height per footprint vertex.
  float base = 0.0f;
  Kind kind = Kind::Building;

  bool operator==(const DistantPrism& other) const {
    return kind == other.kind && base == other.base && footprint == other.footprint &&
           top == other.top;
  }
};

// Painted structural trim, pipework and markings. Rendered in batches like
// street props. A piece attached to an obstacle or slab disappears with it.
struct Beam {
  enum class Paint { Steel, White, Yellow, Orange, Teal, Count };
  glm::vec3 a, b;
  float width, depth;
  Paint paint;
  int obstacle = -1;
  int surface = -1;
};

struct Scene {
  std::vector<Beam> beams;
  bool water = false;  // Sea at y=0. Movement is confined to walk surfaces.
  std::vector<Obstacle> obstacles;
  // Typology of the generated buildings (issue #151): one record per
  // building, indexed from Obstacle::building. Empty for hand-authored
  // scenes. `massing` holds the visual-only parapets, roof furniture and
  // awnings the renderer draws on/over them.
  std::vector<Building> buildings;
  std::vector<MassingDetail> massing;
  // Facade windows and doors (issue #152): data records rendered as decals
  // on the building walls. Doors raised on a stoop or rear platform have a
  // matching WalkSurface in `walkSurfaces` (a short ramp or a platform plus
  // its ramp) so a figure can walk up to them.
  std::vector<FacadeOpening> facadeOpenings;
  // Flat, walkable, visual-only slabs (e.g. legacy rectangular sidewalks).
  std::vector<AABB> sidewalks;
  // Asphalt polygons at ground level, plus explicit ramp/deck layers. The
  // latter are navigable and may overlap ground in XZ without connecting to
  // it except where connectsToGround is set.
  std::vector<RoadSurface> roads;
  std::vector<RoadSurface> sidewalkSurfaces;
  std::vector<WalkSurface> walkSurfaces;
  // Pre-built ziplines (extra nav-graph edges; see Zipline). Anchors are
  // clear ground spots; the straight line between them avoids obstacles.
  std::vector<Zipline> ziplines;
  // Debris litter at rest (WorldChange Debris flights that are not `solid`):
  // the chunk's rest envelope, exactly as DebrisRestObstacle builds it, never
  // an obstacle. Kept so a later blast or collapse can wake a chunk whose
  // support went (LitterRemoved) instead of leaving it hanging in the air.
  std::vector<Obstacle> litter;
  // Rendered street fixtures (issue #150); see StreetProp.
  std::vector<StreetProp> props;
  std::vector<UrbanPark> parks;
  std::vector<TreeDecoration> trees;
  // Simplified continuation of the city past the map edge (issue #397); see
  // DistantPrism. Visual-only; filled by the app via BuildDistantCity.
  std::vector<DistantPrism> distantCity;
  std::vector<Unit> units;  // 3 Blue + 3 Red, in this order.
  // Playable area is [-mapHalfExtent, mapHalfExtent]^2 in XZ. Defaults to the
  // hand-authored scene's size; MapGenerator sets a much larger value.
  float mapHalfExtent = constants::kMapHalfExtent;
  // Round maps (generated cities): > 0 narrows the playable area to the disc
  // of this radius about the origin, inside the square above. Everything
  // past the circle is the no-detail backdrop (plain prisms, no furniture);
  // a ring of nav-only walls just outside it keeps figures in, and the
  // renderer draws the circle as a dark boundary line over the world.
  // 0 (hand-authored, legacy-grid and hilly scenes) keeps the square.
  float mapRadius = 0.0f;
  // Sampled ground elevation. Empty (the default) means flat ground at
  // y = 0; hilly and terrain-enabled urban maps fill it in. Navigation, placement and
  // rendering all sample it (see HeightField).
  HeightField ground;
  // Urban levels as drawn: each tier is an extruded polygon (the map split
  // by the walls' step lines, minus the ramp/tunnel corridors in `terrainCutouts`,
  // convex rectangles exactly the width of their pavement), and each stair
  // one extruded wedge. The heightfield above stays the movement model.
  std::vector<TerrainWall> terrainWalls;
  std::vector<std::vector<glm::vec2>> terrainCutouts;
  std::vector<TerrainStair> terrainStairs;
  std::vector<TerrainTunnel> terrainTunnels;
  FlagConfig flag;
  ArtifactConfig artifacts;
  SpawnHints spawnHints;
  // Round limit: when > 0 the match ends in a draw once this many rounds
  // have been played without a winner. 0 (the default) means unlimited.
  int roundLimit = 0;
};

// One flat piece of a city level, as drawn: a convex polygon of the map
// square split by every wall's edge and cut by every ramp corridor,
// standing `height` above the base plane. The renderer extrudes each into a
// prism (nothing else of the levels is drawn), so a pavement patch that
// lies under a tier's top is buried behind the tier's face.
struct TerrainTier {
  std::vector<glm::vec2> polygon;
  float height = 0.0f;
};
std::vector<TerrainTier> TerrainTiers(const std::vector<TerrainWall>& walls,
                                      const std::vector<std::vector<glm::vec2>>& cutouts,
                                      const std::vector<glm::vec2>& square);

Scene BuildDefaultScene();

// Climbable boxes without a flag (issue #40): gives scene->obstacles[obstacle]
// (an axis-aligned box) a walkable top WalkSurface and a ramp WalkSurface
// leaning on the face in direction `rampSide` (an axis-aligned unit XZ
// vector), running from the box's underside height out to `run` =
// height / kClimbRampSlope. The box top is lowered by kClimbTopLift so the
// top surface (at the box's original max.y) does not z-fight it. A box on
// the ground gets a ramp that connectsToGround; a box resting on another
// surface (bounds.min.y > 0) leaves linking the ramp foot to the caller.
// `maxRun` caps the ramp's length (a stacked box's ramp must land on the box
// beneath), steepening it as needed. Returns the index of the top surface
// (the ramp is the next one).
constexpr float kClimbRampSlope = 1.0f;   // Rise over run; under kMaxWalkSlope.
constexpr float kClimbTopLift = 0.02f;
int AddClimbRamp(Scene* scene, int obstacle, glm::vec2 rampSide, float maxRun = 1e9f);
// Pushes `box` as an obstacle and adds its top and ramp; returns the obstacle index.
int AddClimbableBox(Scene* scene, const AABB& box, glm::vec2 rampSide);

// True when a figure can stand at (x, z): on the map and clear of obstacles.
bool IsFreeSpot(const Scene& scene, float x, float z);

// True when (x, z) lies in the playable area -- the square, and the disc when
// Scene::mapRadius is set -- at least `margin` in from its edge.
bool InsidePlayableArea(const Scene& scene, float x, float z, float margin = 0.0f);

// Nearest free spot to `target` (expanding square rings, deterministic), or
// `target` itself if nothing within the map is free.
glm::vec2 NearestFreeSpot(const Scene& scene, glm::vec2 target);

// Fills `scene->spawnHints`: Blue and Red at opposite (south-west / north-east)
// corners, flag at the map center.
void SuggestSpawnHints(Scene* scene);

// Moves each team's units to its hinted spawn area (nearest free spots, facing
// the opposite corner). No-op for a team without a hint.
void ApplySpawnHints(Scene* scene);

// Obstacles plus the building massing (parapets, roof furniture, awnings) as
// prisms, appended after the real obstacles so obstacle
// indices are unchanged. For sight lines and FOV only: they never collide.
std::vector<Obstacle> SightObstacles(const Scene& scene);

struct ReachField;

// Fills `field->edgeDist` with the exact XZ distance from each node near one
// to the nearest level-edge line of the scene: terrain tier cliff lines (the
// same TerrainTiers polygons the renderer extrudes), terrain stair flanks,
// and walk-surface (deck/roof/ramp) outlines. Only edge spans whose two
// sides really differ in walkable height count -- tier-split seams, patch-
// to-patch deck joints and at-grade ramp mouths are skipped -- so the drawn
// movement boundary can follow the real geometry where the reach ends at
// such an edge (issue #292).
void FillLevelEdgeDistances(const Scene& scene, ReachField* field);

// True when a figure standing at `position` (feet) stands on a stair-flight
// WalkSurface (a building stair or roof flight; terrain stairs are ground,
// not surfaces). Drives the visual climb gait (Unit::climbBlend): simulator,
// followers and replays all derive it from the same scene + position.
bool OnStairSurface(const Scene& scene, const glm::vec3& position);

// For each entry of Scene::buildings: 1 when the building is enterable and at
// least one of `points` lies inside it (within the footprint, from the floor
// up to the underside of the roof slab; the roof top is outside). The camera
// see-through view uses this to decide when a faded building shows its
// interior (a figure or planned movement is in there) or just a plain
// translucent shell.
std::vector<char> BuildingsContainingPoints(const Scene& scene,
                                            const std::vector<glm::vec3>& points);

// Index of the roof-access building (Building::roofSurfaces non-empty) whose
// walkable roof `point` stands on -- inside the footprint, at or above the
// top of the roof slab, below the next storey's worth of height -- or -1.
// The camera see-through view keeps a building whose roof the player's
// figure stands on solid: its rooftop parts (bulkhead) fade only on their own
// and its parapets not at all (issue #514) -- unless the pane must show
// something inside its storeys (e.g. the movement frontier down the hatch),
// which fades it as a whole.
int BuildingRoofUnder(const Scene& scene, const glm::vec3& point);

// Top of a building's roof slab (Building::obstacle's bounds.max.y), or
// -infinity when it has none.
float RoofSlabTop(const Scene& scene, const Building& building);

}  // namespace tactics
