#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <glm/glm.hpp>

#include "game/Traversal.h"

namespace tactics {

struct TerrainTunnel;  // Scene.h: a road bored through a raised terrain band.

// Axis-aligned XZ rectangle the navmesh covers.
struct NavRegion {
  float xMin = 0.0f, xMax = 0.0f;
  float zMin = 0.0f, zMax = 0.0f;
};

// A convex, axis-aligned rectangular navmesh cell in the XZ plane. Ground
// cells have elevation 0 in the mesh's internal flat space and follow the
// scene's HeightField (if any) in world space. Everything above ground is a
// WalkSurface (decks, ramps, stairs, floors, crate tops), not a cell.
struct NavCell {
  float xMin = 0.0f, xMax = 0.0f;
  float zMin = 0.0f, zMax = 0.0f;
  float elevation = 0.0f;

  bool Contains(float x, float z) const {
    return x >= xMin && x <= xMax && z >= zMin && z <= zMax;
  }
  glm::vec3 Center() const {
    return glm::vec3((xMin + xMax) * 0.5f, elevation, (zMin + zMax) * 0.5f);
  }
};

// Path-distance field from a single source, sampled on a regular XZ grid
// (node (ix, iz) sits at (minX + ix*step, minZ + iz*step)). `dist` holds the
// routed (around-obstacles) ground distance from the source -- walked over
// the terrain HeightField when the mesh has one -- or infinity for
// unreachable / out-of-budget / non-walkable nodes. Node() always reports
// y = 0; consumers that need terrain-following geometry sample the scene's
// HeightField themselves.
// Two reached samples whose surface heights differ by more than this stand
// on different walk layers (stacked floors, a deck over the street); at or
// below it they are one continuous surface (a ramp's grade, a curb). Shared
// by the reach field's stacked-layer bookkeeping and the frontier overlay's
// layer splits.
constexpr float kReachLayerStep = 0.6f;

// A straight piece of exact boundary geometry near a ReachField's window:
// the vector outline of the movement boundary is snapped onto these (see
// gfx::TraceFrontierOutline, issue #292).
struct BoundarySeg {
  glm::vec2 a{0.0f}, b{0.0f};
  // How far past the line the drawn boundary sits. Wall segments are edges
  // of counter-clockwise padded outlines, so "past" is to the left of
  // a -> b (toward the obstacle's real face); level-edge segments have no
  // orientation and are inset toward the reached side.
  float inset = 0.0f;
  // Height band the segment applies to (a node only snaps to segments of
  // its own storey).
  float yMin = 0.0f, yMax = 0.0f;
  // Wall segments only: true for ground obstacles (applies to nodes walking
  // the ground, whatever its height), false for blockers standing on a walk
  // surface (applies to that surface's nodes, by height band).
  bool ground = true;
  // Wall segments only: the padded outline (a convex polygon) the segment
  // belongs to; one outline's segments are stored consecutively, in order.
  int outline = -1;
};

struct ReachField {
  float minX = 0.0f, minZ = 0.0f, step = 1.0f;
  int nx = 0, nz = 0;
  float budget = 0.0f;
  std::vector<float> dist;
  // World-space surface height selected for each reached node. This keeps a
  // ramp/deck frontier on its own layer instead of snapping it to terrain.
  std::vector<float> surfaceY;
  // Predecessor of each ground node on its shortest route from the source
  // (-1 for the source, unreached nodes, and nodes priced by the elevated
  // walk-surface pass, which doesn't route over this grid).
  std::vector<int> parent;
  // Only filled when the field was computed against MovingBlockers: nodes a
  // mover may pass through in time but not stop on, because some blocker
  // comes too close after the mover would have arrived (it stands at its
  // destination for the rest of the round). Empty otherwise.
  std::vector<char> endpointBlocked;
  // Ground walkability per node (-1 unknown, 0 obstacle-blocked, 1 free),
  // cached by the reach computation for the nodes it inspected. Blocked
  // nodes mark where the frontier is a wall rather than the budget running
  // out, so the drawn boundary can hug obstacles exactly. Empty for fields
  // built by hand (tests).
  std::vector<char> walkable;
  // Exact XZ world distance from each node to the boundary of the union of
  // padded obstacle outlines, negative inside any padded polygon. Filled by
  // ComputeReachField for nodes within a couple of metres of an outline
  // (infinity elsewhere; may be empty, e.g. hand-built fields). Where the
  // reach boundary is a wall, the frontier overlay contours this instead of
  // grid-derived depths, so the drawn edge follows the obstacle outline
  // itself -- straight faces, square corners, oblique walls exact, and
  // nested outlines (a pier shaft inside its footing) cannot pull the line
  // inward (issue #292).
  std::vector<float> wallDist;
  // Exact XZ world distance from each node to the nearest level-edge line --
  // a terrain tier's cliff, a stair flight's flank, a walk-surface (deck,
  // roof, ramp) outline -- for nodes within a couple of metres of one
  // (infinity elsewhere; empty unless FillLevelEdgeDistances ran). Where the
  // reach boundary is such an edge, the frontier overlay contours this
  // instead of grid-derived depths, so the drawn line follows the level's
  // real geometry -- straight cliff lines and stair flanks -- rather than
  // the grid rasterisation of the layer step (issue #292).
  std::vector<float> edgeDist;
  // The geometry behind wallDist / edgeDist as line segments, for the vector
  // outline: padded obstacle outline edges (ground obstacles and walk-surface
  // blockers) and level-edge spans. Empty for hand-built fields.
  std::vector<BoundarySeg> wallSegs;
  std::vector<BoundarySeg> edgeSegs;
  // 1 for nodes priced by the elevated walk-surface pass (deck, roof, ramp,
  // floor) rather than over the ground. Empty for hand-built fields.
  std::vector<char> elevated;
  // Reached samples on stacked layers the single-valued grid above cannot
  // hold (issue #292 follow-up): where several walk layers cover one XZ node
  // (an upper floor over the ground, two flights of one stairwell), `dist` /
  // `surfaceY` keep one sample per node and every other reachable layer's
  // sample lands here, sorted by node. CoversPoint consults them, and
  // SplitReachSheets turns the field into per-layer sheets for rendering.
  // Empty when no reached layers stack.
  struct StackedSample {
    int node = 0;
    float dist = 0.0f;
    float surfaceY = 0.0f;
    char elevated = 1;
    // Same meaning as ReachField::endpointBlocked, for this sample's layer
    // (only ever set when the field was computed against MovingBlockers).
    char endpointBlocked = 0;
  };
  std::vector<StackedSample> stacked;
  // Terrain height per node (surfaceY before the elevated pass overwrote
  // stacked nodes). Kept only while `stacked` is non-empty; SplitReachSheets
  // uses it as the base height of nodes a sheet does not reach.
  std::vector<float> groundY;
  // The pure ground pass's dist/parent, snapshotted before the elevated and
  // terrain-roof passes overwrite cells they price cheaper. Route extraction
  // (GameLogic's dodge planning) follows these, so a timed ground route
  // survives to and through cells whose grid sample became an upper layer.
  // Only filled for fields computed against MovingBlockers.
  std::vector<float> groundDist;
  std::vector<int> groundParent;
  // Sheets from SplitReachSheets only: CSR list, per node, of the surface
  // heights of every reached sample of the parent field (this sheet's and
  // its siblings'). The frontier smoothing and outline suppress a boundary
  // where movement continues onto a sibling layer (LayerContinues). Empty on
  // fields computed directly.
  std::vector<int> layerStart;
  std::vector<float> layerY;
  // Bumped by the owner each recompute, so renderers caching geometry by
  // (origin, budget) notice content-only changes (blockers moved).
  int revision = 0;

  bool Reached(int ix, int iz) const {
    if (ix < 0 || iz < 0 || ix >= nx || iz >= nz || dist[iz * nx + ix] > budget) return false;
    return endpointBlocked.empty() || !endpointBlocked[iz * nx + ix];
  }
  float Dist(int ix, int iz) const { return dist[iz * nx + ix]; }
  // True when the frontier this field describes covers the world point `p`:
  // its cell is reached *and* the surface layer the field priced for that
  // cell is at p's height (within layerTolerance). A point on a different
  // stacked layer -- an upper floor directly over a priced ground cell --
  // is not covered, even though the XZ cell is reached.
  bool CoversPoint(const glm::vec3& p, float layerTolerance) const {
    const int ix = static_cast<int>(std::lround((p.x - minX) / step));
    const int iz = static_cast<int>(std::lround((p.z - minZ) / step));
    if (ix < 0 || iz < 0 || ix >= nx || iz >= nz) return false;
    const int node = iz * nx + ix;
    if (Reached(ix, iz) && std::fabs(p.y - surfaceY[node]) <= layerTolerance) return true;
    // Stacked layers beyond the grid's one sample per node, minus the ones
    // another figure's plan still occupies when the mover would stop there
    // (endpointBlocked, same carve as the grid sample's).
    auto it = std::lower_bound(stacked.begin(), stacked.end(), node,
                               [](const StackedSample& s, int n) { return s.node < n; });
    for (; it != stacked.end() && it->node == node; ++it) {
      if (!it->endpointBlocked && std::fabs(p.y - it->surfaceY) <= layerTolerance) return true;
    }
    return false;
  }
  // Exact point prices the grid cannot hold: crossing landings within the
  // budget, (x, y, z) and cost in w. Admits takes a short hop from them.
  std::vector<glm::vec4> seeds;
  // True when the move boundary drawn from this field contains `p`, i.e. a
  // click there is a destination the planner must accept. Unlike
  // CoversPoint (nearest node), this prices the point itself: the bilinear
  // interpolation of the four surrounding nodes' prices on p's layer, an
  // unreached node priced from its reached neighbours as the frontier
  // overlay does (so the zero crossing on each cell edge is where the drawn
  // budget line crosses it). It also admits p within the budget by a
  // straight hop from a reached node or a seed less than a cell and a half
  // away -- e.g. on an obstacle's padded face, past the last walkable node.
  // A reached node is always admitted.
  bool Admits(const glm::vec3& p, float layerTolerance) const;
  // Sheets only: true when some sample of the parent field (any sheet)
  // reaches `node` within kReachLayerStep of height `y` -- movement
  // continues there on a stacked sibling layer, so the spot is not a real
  // boundary of the figure's reach.
  bool LayerContinues(int node, float y) const {
    if (layerStart.size() != dist.size() + 1) return false;
    for (int k = layerStart[node]; k < layerStart[node + 1]; ++k) {
      if (std::fabs(layerY[k] - y) <= kReachLayerStep) return true;
    }
    return false;
  }
  glm::vec3 Node(int ix, int iz) const {
    const int index = iz * nx + ix;
    const float y = index >= 0 && static_cast<size_t>(index) < surfaceY.size()
                        ? surfaceY[index]
                        : 0.0f;
    return glm::vec3(minX + ix * step, y, minZ + iz * step);
  }
};

// Radius around a walk surface's ground-entry foot within which ground grid
// nodes stand in for it: ComputeReachField prices a blocked/clear entry off
// them, and GameLogic's dodge routing snaps the climb's foot to one. Shared
// so a foot the field prices as reachable is one the dodge can route to.
constexpr float kReachFootSnap = 0.6f;

// Time-dependent circular blockers for ComputeReachField (issue #267): the
// other figures' already-planned movements. Blocker `k` stands at
// trajectories[k][round(t / dt)] at time t (clamped to the last sample --
// each figure stands at its path's end for the rest of the round). A mover
// walking at `speed` from the field's source is at path distance d at
// t = (distanceOffset + d) / speed; `distanceOffset` prices any travel spent
// before entering the field (e.g. walking to and riding a zipline). While
// routing, a step is rejected when it would put the mover within `radius`
// (XZ) and `height` (Y) of a blocker at that moment; reached nodes are
// additionally marked ReachField::endpointBlocked when a blocker passes that
// close at any later time in the round.
struct MovingBlockers {
  float dt = 0.025f;
  float speed = 1.0f;
  float distanceOffset = 0.0f;
  float radius = 1.0f;
  float height = 2.0f;
  std::vector<std::vector<glm::vec3>> trajectories;
};

// Free-space navmesh for a flat ground plane with axis-aligned box obstacles,
// built via vertical-slab decomposition. Cells form a graph searched with
// A*; the resulting cell-to-cell corridor is then pulled taut with the
// funnel algorithm (bending only at obstacle corners) to produce a
// shortest continuous-space path within the corridor.
//
// Raised geometry is reached only over explicit WalkSurfaces (issue #40):
// a ramp or stair that connectsToGround leads onto decks, floors and crate
// tops, which are routed as a graph of their own and joined to the ground
// at those feet.
class NavMesh {
 public:
  // `agentRadius` inflates obstacle footprints so the resulting mesh
  // represents the free space for the *center* of a circular agent.
  //
  // Stage-A form: every obstacle is a plain impassable box.
  void Build(const std::vector<AABB>& obstacles, float mapHalfExtent, float agentRadius);

  // Full form. `ground` (optional) is the scene's terrain heightfield: paths
  // and elevation queries then follow the sampled terrain instead of a flat
  // y = 0 plane. The field is copied; the caller's instance need not outlive
  // the mesh. `walkSurfaces` (optional) are the raised layers. `tunnels`
  // (optional) are the scene's terrain tunnels: an obstacle standing on a
  // tunnel roof then only blocks the ground outside the bore.
  void Build(const std::vector<Obstacle>& obstacles, float mapHalfExtent, float agentRadius,
             const HeightField* ground = nullptr,
             const std::vector<WalkSurface>* walkSurfaces = nullptr,
             const std::vector<TerrainTunnel>* tunnels = nullptr);

  // Windowed form: meshes only the XZ rectangle `region` (obstacles are
  // clipped to it). Used by GameLogic to mesh just the area a figure can
  // reach in one round instead of the whole map.
  void Build(const std::vector<Obstacle>& obstacles, const NavRegion& region, float agentRadius,
             const HeightField* ground = nullptr,
             const std::vector<WalkSurface>* walkSurfaces = nullptr,
             const std::vector<TerrainTunnel>* tunnels = nullptr);

  // Returns true and fills `outPath` with a smoothed path from `start` to
  // `goal` (XZ plus an elevation hint used to disambiguate overlapping
  // ground/climb-top cells) if a path exists. `outPath` always starts at
  // `start`'s XZ and ends at `goal`'s XZ (with Y snapped to the resolved
  // cell's surface height) on success. With a terrain heightfield, ground
  // segments are densified (one waypoint per ~kTerrainPathStep) and each
  // waypoint's Y sampled from the terrain, so linear interpolation between
  // waypoints tracks the ground.
  bool FindPath(glm::vec3 start, glm::vec3 goal, std::vector<glm::vec3>* outPath) const;

  // Build once per movement origin, never per hover. Ordinary FindPath
  // remains walk-only (e.g. for taking cover or approaching a zipline).
  void PrepareTraversals(const std::vector<Obstacle>& obstacles, glm::vec3 start,
                         float speed, float budget);
  // Traversal routes exist for legs from the PrepareTraversals origin only.
  // Every leg, chained and later-round ones included, gets them: GameLogic
  // re-prepares at the leg's own start (EnsureNavMeshFor(MoveChainEnd()))
  // before the frontier, the planner or the server's re-check use the mesh.
  bool TraversalsFrom(glm::vec3 start) const { return start == routeOrigin_; }
  bool FindMovePath(glm::vec3 start, glm::vec3 goal, float budget,
                    std::vector<glm::vec3>* path, std::vector<PathRide>* rides) const;
  // One representative crossing (mid-span) per entry of TraversalSpans().
  const std::vector<TraversalLink>& TraversalLinks() const { return links_; }
  const std::vector<TraversalSpan>& TraversalSpans() const { return spans_; }

  // World-space Y of the ground at (x, z): the terrain height (0 when flat).
  float SurfaceY(const NavCell&, float x, float z) const { return ground_.HeightAt(x, z); }

  // Highest/nearest explicit surface at XZ for a supplied elevation hint;
  // returns terrain height when no walk-surface is selected.
  float ResolveSurfaceY(float x, float z, float yHint) const;

  // True if the given XZ point lies inside the walkable navmesh area at
  // ground level (elevation 0); walk surfaces are not considered.
  bool IsWalkable(float x, float z) const;

  // True if (x, z) at ground level sits under a walk surface that is above
  // the ground but leaves less than constants::kMinDeckHeadroom of clearance.
  bool GroundUnderLowDeck(float x, float z) const;

  // Dijkstra flood fill over ground-level free space from `start`, covering
  // everything within `budget` path distance, plus every walk surface node
  // reachable over a ground connection. Returns an empty field if `start` is
  // neither on walkable ground nor on a walk surface.
  // With `blockers`, ground routing additionally dodges the given moving
  // figures in time (see MovingBlockers); the elevated walk-surface pass only
  // applies the endpoint check, not route-through blocking.
  ReachField ComputeReachField(const glm::vec3& start, float budget, float step = 0.25f,
                               const MovingBlockers* blockers = nullptr) const;

  // True if the straight ground segment a -> b clears every padded obstacle
  // and never crosses terrain steeper than the walkable slope.
  bool GroundSegmentTraversable(glm::vec2 a, glm::vec2 b) const {
    return GroundSegmentClear(a, b) && GroundSegmentWalkable(a, b);
  }

  // Lifts a flat-space ground path (y == 0 waypoints) onto the terrain
  // heightfield, densifying segments so linear interpolation tracks the
  // ground (public for callers assembling their own ground routes).
  void LiftGroundPathOntoTerrain(std::vector<glm::vec3>* outPath) const;

  const std::vector<NavCell>& Cells() const { return cells_; }
  const std::vector<WalkSurface>& WalkSurfaces() const { return walkSurfaces_; }

  // Work done so far by this mesh (perf regression tests, issue #585):
  // surface-graph pathfinds and point-in-polygon tests behind IsWalkable.
  // Plain counters, not synchronised across threads.
  size_t SurfacePathSearches() const { return surfacePathSearches_; }
  size_t WalkablePolygonTests() const { return walkablePolygonTests_; }

 private:
  void BuildGroundMesh(const std::vector<Obstacle>& obstacles, const NavRegion& region,
                        float agentRadius);

  int FindCellContaining(float x, float z) const;
  int FindWalkSurfaceContaining(float x, float z, float yHint) const;
  // Ground route that never crosses terrain steeper than constants::kMaxWalkSlope:
  // the planar route when it is walkable, else a slope-aware grid search.
  bool FindGroundPath(glm::vec3 start, glm::vec3 goal,
                      std::vector<glm::vec3>* outPath) const;
  bool FindPlanarGroundPath(glm::vec3 start, glm::vec3 goal,
                            std::vector<glm::vec3>* outPath) const;
  // `maxLength` (optional) abandons the search as soon as no route shorter
  // than it can remain (the caller already holds one of that length).
  bool FindSlopeAwareGroundPath(glm::vec3 start, glm::vec3 goal,
                                std::vector<glm::vec3>* outPath,
                                float maxLength =
                                    std::numeric_limits<float>::infinity()) const;
  // True if the terrain along the XZ segment a -> b never exceeds the walkable slope.
  bool GroundSegmentWalkable(glm::vec2 a, glm::vec2 b) const;
  // True if the XZ segment a -> b clears every padded obstacle footprint.
  bool GroundSegmentClear(glm::vec2 a, glm::vec2 b) const;
  void AddLowDeckBlockers(float agentRadius);
  bool FindPolygonGroundPath(glm::vec3 start, glm::vec3 goal,
                             std::vector<glm::vec3>* outPath) const;
  bool FindSurfacePath(int startSurface, glm::vec3 start, int goalSurface,
                       glm::vec3 goal, std::vector<glm::vec3>* outPath) const;
  bool FindRoutePath(const std::vector<int>& route, glm::vec3 start, glm::vec3 goal,
                     std::vector<glm::vec3>* outPath) const;
  // `hints` (optional): XZ positions the route runs to or from. A terrain
  // roof meets the tier along both long edges, so it also offers the point of
  // each edge nearest every hint, not just its declared connections.
  std::vector<glm::vec3> GroundConnectionPoints(int surface,
                                                const std::vector<glm::vec3>* hints = nullptr) const;
  // Joins stair/ramp feet standing on a terrain roof to it and makes the
  // walls standing on the roof solid for it (see the definition).
  void LinkTunnelRoofs(const std::vector<Obstacle>& obstacles);
  // Per-Build caches over walkSurfaces_: footprints/bounds, a uniform XZ grid
  // for point queries, and all-pairs surface routes (see BuildSurfaceCaches).
  void BuildSurfaceCaches(float agentRadius);
  bool SurfaceContains(int surface, float x, float z) const;
  bool SurfaceBlocked(int surface, float x, float z) const;
  // A reach field queries thousands of destinations from the same entry
  // point. Solve the visibility graph to all obstacle corners just once.
  struct CornerTree {
    float budget = 0;
    std::vector<glm::vec2> nodes;
    std::vector<float> distance;
    std::vector<int> parent;
  };
  bool FindBlockedSurfacePath(int surface, glm::vec3 start, glm::vec3 goal,
                              std::vector<glm::vec3>* outPath, CornerTree* cache = nullptr) const;
  const std::vector<int>& SurfaceCandidates(float x, float z) const;

  void GenerateLinks(const std::vector<Obstacle>& obstacles);
  bool LinkApproach(glm::vec3 from, glm::vec3 to, std::vector<glm::vec3>* path) const;
  struct LinkRoute {
    // The move range is the five-second boundary: a route counts only if
    // the figure lands (and walks on) before the turn ends.
    float WalkOutBudget(float budget) const { return cost <= budget ? budget - cost : -1.0f; }
    float cost = 0.0f;
    int surface = -1;
    std::vector<glm::vec3> path;
    std::vector<PathRide> rides;
    int span = -1;   // Last crossing's span, and where along it `path` crosses.
    float u = 0.0f;
    int prev = -1;   // linkRoutes_ entry this one continues, or -1.
  };
  // A place a crossing can put the figure down, and what getting there costs.
  struct Landing {
    glm::vec3 exit;
    int surface;
    float cost;
  };
  // Landings all along every reached span, cheapest first.
  std::vector<Landing> LandingsWithin(float budget) const;
  // Lower bounds on FindSurfacePath lengths (issue #585). Any surface route
  // crosses each consecutive pair of its surfaces through that pair's gate:
  // the seam the funnel uses or the transition point it pins. So the XZ
  // distance through a chain of gates never exceeds the path, and frontier
  // pricing can skip a landing's pathfind that cannot win or fit the budget.
  struct SurfaceGate {
    std::vector<std::pair<glm::vec2, glm::vec2>> pieces;  // XZ segments (or points).
  };
  // Built by PrepareTraversals over the walk surfaces of the current Build.
  void BuildSurfaceGates();
  // Gate-graph distance from `from` on `surface` to every gate, or infinity
  // past `cutoff`. Empty when no gate graph matches this Build.
  std::vector<float> GateReach(int surface, glm::vec3 from, float cutoff) const;
  // Lower bound on a route entering `surface` and walking to `goal`, given
  // GateReach from a point on another surface.
  float GateBound(const std::vector<float>& reach, int surface, glm::vec2 goal) const;
  std::vector<SurfaceGate> gates_;
  std::vector<std::vector<int>> surfaceGates_;   // Gates of each walk surface.
  std::vector<std::vector<std::pair<int, float>>> gateEdges_;  // Gate graph.
  // The route through `route`'s spans to `goal`, take-offs slid to shorten
  // it. `bound` is its straight-line cost, a lower bound on the result.
  struct SlidRoute {
    std::vector<const TraversalSpan*> spans;
    std::vector<float> greedy, u;
    float bound = 0.0f;
  };
  SlidRoute Slide(const LinkRoute& route, glm::vec3 goal) const;
  bool WalkSlid(const SlidRoute& slid, glm::vec3 goal, float* cost,
                std::vector<glm::vec3>* path, std::vector<PathRide>* rides) const;
  glm::vec3 routeOrigin_{0.0f};
  float routeSpeed_ = 0.0f;
  std::vector<TraversalLink> links_;
  std::vector<TraversalSpan> spans_;
  std::vector<LinkRoute> linkRoutes_;
  std::vector<NavCell> cells_;
  std::vector<std::vector<int>> neighbors_;      // neighbors_[cellIndex] = adjacent cell indices.
  std::vector<AABB> paddedFootprints_;           // Agent-radius-inflated obstacle footprints.
  NavRegion region_;
  HeightField ground_;                            // Empty = flat ground at y 0.
  std::vector<WalkSurface> walkSurfaces_;
  struct SurfaceBlocker {
    std::vector<glm::vec2> polygon;  // Agent-padded.
    glm::vec2 lo, hi;
    bool Overlaps(glm::vec2 a, glm::vec2 b) const {
      return hi.x >= a.x && lo.x <= b.x && hi.y >= a.y && lo.y <= b.y;
    }
  };
  std::vector<std::vector<SurfaceBlocker>> surfaceBlockers_;
  mutable size_t surfacePathSearches_ = 0;
  mutable size_t walkablePolygonTests_ = 0;
  std::vector<std::vector<glm::vec2>> paddedPolygons_;
  // Uniform XZ grid over paddedPolygons_ for IsWalkable (issue #585): each
  // polygon sits in every cell its bounds touch, inflated by the most
  // PointInConvexPolygon's tolerance can admit outside it; polygons whose
  // tolerance is unbounded (slivers, repeated vertices) are always checked.
  void BuildPolygonGrid();
  float polyGridMinX_ = 0.0f, polyGridMinZ_ = 0.0f, polyGridCell_ = 1.0f;
  int polyGridNx_ = 0, polyGridNz_ = 0;
  std::vector<std::vector<int>> polyGrid_;
  std::vector<int> polyGridAlways_;
  // Per padded polygon: how far inside the outline the visible face sits
  // (the pad it was expanded by; 0 for low-deck headroom blockers).
  std::vector<float> paddedPolygonPad_;
  bool polygonMode_ = false;

  std::vector<std::vector<glm::vec2>> surfaceFootprints_;
  std::vector<glm::vec4> surfaceBounds_;          // (xMin, zMin, xMax, zMax).
  std::vector<glm::vec3> surfaceCenters_;
  // surfaceParent_[src][node] = predecessor of `node` on the shortest
  // center-to-center route from `src` (-1 for src / unreachable).
  std::vector<std::vector<int>> surfaceParent_;
  float gridMinX_ = 0.0f, gridMinZ_ = 0.0f, gridCell_ = 1.0f;
  int gridNx_ = 0, gridNz_ = 0;
  std::vector<std::vector<int>> surfaceGrid_;     // Ascending surface indices per cell.
};

// Splits a field whose reach covers stacked walk layers (`field.stacked`
// non-empty) into single-valued sheets for the frontier overlay: every
// reached sample -- the grid's and the stacked ones -- is assigned to
// exactly one sheet so that each sheet holds at most one sample per node and
// neighbouring samples of a sheet stay within kReachLayerStep of each other
// (one storey with its stairs, the ground with its ramps). Each sheet is a
// self-contained ReachField windowed to its samples (sharing the parent's
// walkability / wall / level-edge data) plus the layerStart/layerY list that
// lets the renderer suppress the artificial seams where one sheet's reach
// continues on a sibling (LayerContinues). Returns an empty vector when
// nothing stacks: render the field itself, unchanged.
std::vector<ReachField> SplitReachSheets(const ReachField& field);

}  // namespace tactics
