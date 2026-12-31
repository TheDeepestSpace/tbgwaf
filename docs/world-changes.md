# World-change log

Map edits after generation (destructible world) are an ordered, timestamped
log of `WorldChange`s (`src/game/WorldChange.h`). Server and clients apply the
same log to the same seeded map, so drawn == simulated geometry.

- **Kinds:** obstacle removed / replaced by pieces, walk surface removed / cut,
  heightfield patch, wall hole (`FacadeOpening::Kind::Breach`), floor hole,
  massing cut, debris, opening removed, zipline removed.
- **Fracture (issue #350):** a blast pre-cracks every concrete element it
  reaches into seeded Voronoi cells in the element's own plane, the usual
  pre-fractured-destruction scheme (cells + damage radius): walls, the jamb /
  sill / head strips around windows and corner posts in the wall plane;
  ceiling / roof slabs, floor surfaces and roof massing in XZ. The crack
  pattern is world-anchored (sites are offsets from the bomb, projected into
  each plane), so coplanar elements crack along the same lines. Cells near
  the blast are knocked out; the rest stay standing as convex pieces, so
  every torn edge sits at the fracture's own angle -- no rect cuts anywhere.
- **Walls / posts** are an `ObstacleReplaced`: the prism dies and the standing
  cells are appended, each carrying its cell as a wall-plane `profile`
  (`Obstacle::profile`, a convex (u, y) polygon extruded through the
  thickness). LOS, shots and grenade flight clip against the profile, so they
  pass through exactly the drawn gap. The ground navmesh narrows a profiled
  piece to where its silhouette crosses a figure's body band (0.35 m step-over
  to head height), so a breach is a doorway wherever the torn edges leave
  room. Pieces re-fracture in their own plane on later blasts.
- **Thick solids** (thicker than a wall, 0.7 m: overpass piers and footings,
  solid non-enterable building blocks, crates) fracture in 3D, also as an
  `ObstacleReplaced`: the part within the blast's height is split into layers
  (0.5-1.2 m, anchored to the bomb's height), each layer pre-cracked in XZ
  with its own turn of the crack pattern, and the cells within the blast come
  out; the standing cells are plain prisms (cell footprint x layer), what is
  above or below the blast's reach stays in one piece. Terrain is not cut.
  What the cuts leave unsupported comes down -- see **Structural collapse**
  below.
- **Slabs** (ceilings, roofs) are an `ObstacleReplaced` with the standing
  cells as plain prisms. **Floor holes** (`FloorHole`) carry the standing
  cells as `pieces` footprints -- the same cells as the slab under the floor
  -- clipped to the patch; the patch dies, the pieces are appended and linked
  to each other and to the old neighbours still touching them; a figure left
  without footing falls (ragdoll, with the drop to whatever support remains
  below). **Massing cuts** (`MassingCut`) break the visual-only roof
  furniture the same way: `Scene::massing[target]` (the parapet band wrapping
  the roof edge, roof fixtures, awnings) dies and its standing cells are
  appended (sight prisms included -- `SightObstacles` rebuilds from the live
  massing); a sloped-top detail (an overpass deck rail) keeps its `top`
  on every piece. Overpass decks, ramps and other walk surfaces with nothing
  cut under them are cut by the same `FloorHole` (cell pieces may cut a
  sloped planar patch) and shed their own chunks; a **stair flight** the
  blast knocks a cell out of comes down whole (`SurfaceRemoved`, every cell
  a chunk). Both
  kinds keep their rect form (no `pieces`: cut around `rect`), and `WallHole`
  (rect or u-monotone outline cut, Breach `FacadeOpening`) still applies, so
  older logs replay unchanged; the planner no longer emits them.
- **Window frames / doors:** a `FacadeOpening` within the blast is blown off
  (`OpeningRemoved`; its frame bars or door leaf leave as chunks). The others
  stay: when the prism an opening was laid out on is fractured
  (`ObstacleReplaced` -- e.g. the roof slab every window of an enterable
  building is indexed against), the opening is *detached* onto its own
  world-space edge (`FacadeOpening::detached`, `FacadeOpeningEdge`) instead
  of dying with the prism's index. Only `ObstacleRemoved` still kills them.
- **Debris:** everything knocked out is accounted for -- every cell (and
  every standing sliver too small to keep) detaches as a chunk of exactly its
  own shape; only outlines under 0.004 m^2 are dust. No cap on chunks, pieces
  or changes drops anything: past the cut budget (600 elements per blast)
  the remaining elements are simply left intact. The chunks are a rigid-body
  simulation (`src/game/DebrisPhysics.cpp`) run inside `PlanExplosion` -- on
  the authority planning the blast, i.e. the server for networked matches --
  against the post-cut scene: each chunk is a convex prism thrown by the
  blast with a launch velocity and spin, under gravity, colliding (SAT
  contacts with face clipping, sequential impulses, friction, a little
  restitution) with the other chunks, standing geometry, the ground, floors
  and roofs, the map edge, and figures (immovable posts: a chunk is deflected
  off a figure, never lies on one). It comes to rest in whatever pose the
  contacts leave it in -- flat, tilted, leaning on a neighbour, heaped in a
  doorway. Nothing steers chunks clear of the breach: if the physics seals it,
  it is sealed. Fixed 120 Hz step, fixed iteration order, no clock; contacts
  are cold-started and penetration is removed by moving bodies apart, not by
  adding velocity, so piles do not creep; a body that has gone still (by
  velocity, or by pose) is put to sleep -- frozen exactly -- and wakes only on
  a hard hit, and a body that keeps shuffling on the spot (under 0.15 m of
  net travel for over a second) is damped ever harder until it stops, so
  nothing "seizes"; a body still going somewhere (falling, sliding, rolling
  off another) is never slowed, however late. A blast is cut off at 12 s.
  Litter-sized chunks
  collide with everything but never push a heavier chunk. `Debris` changes
  (batches of 60) carry the chunks as they left the wall / slab (`pieces`:
  the prism it was cut from) plus one `DebrisFlight` per piece: its pose
  (centre of mass + quaternion) sampled every 1/20 s until it stopped. The
  clients integrate nothing -- they interpolate the track (`DebrisPose`;
  identity at launch, the rest pose from the end on), so a chunk that hits a
  figure or a wall does so identically everywhere. Chunks of 0.1 m^2 and up
  that settle are `solid`: appended as `ObstacleKind::Rubble` obstacles whose
  footprint / bounds are the vertical envelope of the tilted body at rest
  (`DebrisRestObstacle`; `Obstacle::rubble` keeps the true body); a later
  blast throws them again as the very bodies they are. The rest obstacle of
  an in-round blast is **dormant until its chunk actually lands** on the
  round clock (`RubbleBody::landRound`/`landAt`, derived from the change's
  stamp plus the flight's duration; `RubbleAtRest`): while the chunk is in
  flight it blocks neither sight (no chunk-shaped holes in the visibility
  overlay silently previewing where everything will land) nor the planning
  navmesh -- a player may knowingly route a figure through a future landing
  spot; reading the falling debris is their own job. The gamble is real:
  during execution a solid chunk whose body overlaps a figure -- falling
  onto it, sliding into it, or walked into after it landed that same round
  -- knocks it down (`CrushFiguresUnderDebris`: the body silhouette clipped
  to the figure's column, padded by its radius). A mover that *sees* it
  coming does not walk in (issue #527, `StopForVisibleDebris`): each tick,
  before advancing, it projects the next `kDebrisStopLookahead` (1 s) of its
  walk against every solid chunk thrown or landed this round; if one would
  cross its column (padded by `kDebrisStopClearance`) and the chunk's centre
  or a corner is in its walking FOV cone with clear line of sight, it stops
  where it stands and the rest of its plan (queued legs, later chain
  actions) is dropped, like a take-cover hold. Unseen chunks (behind it,
  occluded) and litter never stop it. From landing on it blocks
  like any settled rubble. Movement is blocked more narrowly: the navmesh clips the
  true body to the walk band -- 0.35 m (step-over) to 1.8 m (head) above the
  ground -- and blocks only that silhouette (`RubbleBandFootprint`), so a
  chunk lying no higher than a step is walked over like a stub at the foot
  of a breach, a slab propped above head height is walked under, a leaning
  slab blocks only the strip its body actually stands in, and heaps block. A
  chunk that would lie over a figure, one whose walk-band silhouette (padded
  by the navmesh agent radius plus a routing step) would pin a figure where
  it stands, and every chunk under 0.1 m^2, is litter: drawn where it came
  to rest, never an obstacle -- a blast can cost a figure ground, never its
  ability to move at all. A move planned through a spot where a chunk then
  lands and settles is undone when the round ends -- that leg and the figure's
  queued legs are dropped for re-planning, like a leg that now meets another
  figure (`DropRubbleBlockedPlans`). **Timing:** a blast
  inside a round (`at` > 0) is drawn against the round clock alone
  (`DebrisRoundAge`: launch pose on the frame it goes off; a replay paused on
  any frame holds the chunks still; a flight that outlasts its turn freezes
  at the turn's end and carries on in the next). A networked mirror keeps
  that clock during round playback. Only a detonation outside a round
  (`at` = 0) falls on a local wall clock, and the app does not count the
  time spent planning a blast as game time. In the figures'
  sight (FoV) maps the renderer draws solid chunks at their pose *right now*,
  not at their landing spot. Street fixtures (cars, benches) in a blast are
  still removed outright.
- **Structural collapse (issue #351):** after the fracture, `PlanDestruction`
  (`src/game/Collapse.h`) asks the support solve what the cuts left standing on
  nothing. A building is one uniform material -- no panel, wall or storey is
  load-bearing by decree. `SolveSupport` (`src/game/Support.h`) builds a
  contact graph per building -- wall panels, slab pieces, stairs and walk
  surfaces, edges where they touch, ground-storey elements as anchors -- and
  applies two rules. *Connectivity:* support flood-fills upward from the
  anchors, and what the flood misses falls. *Overhang:* a piece is a column
  piece when an unbroken stack of concrete runs from the ground up under its
  centre; the columns reaching a level hold up whatever stands between them
  (their convex hull), a piece whose centre of mass is over that hull rests
  on it, and one whose centre hangs outside holds only while no part of it
  reaches more than `kMaxOverhang` (1.5 m) past the columns. So a building
  that keeps columns around it stands however many panels it lost, while
  upper floors left hanging off one remaining wall crack off and come down.
  Everything unsupported comes off as clusters, each with its mass, centre
  and the hinge edge of the standing columns it broke off from. A detached
  cluster is cut from the scene
  (`SurfaceRemoved` / `MassingCut` / `ObstacleRemoved`) and its geometry
  detaches as torn chunks that conserve material -- nothing falls as the
  clean panel it was built as: every wall is shattered in its own plane and
  every slab, thick solid and massing detail in XZ (`ShatterConvex`: the
  Voronoi cells of a seeded jittered grid, about 1.1 m across and coarser
  when a whole building has to fit the chunk cap), the cells tiling exactly
  the solid that stood -- a fracture piece its torn profile, intact rect
  panels the contiguous run they form in a wall plane and height band, never
  across a gap the blast already blew out (those cells
  left as blast debris, so no concrete is minted twice); a stair flight
  comes down whole, and a floor surface
  whose ceiling slab falls in the same cluster is that slab's concrete and
  sheds no chunk of its own. The chunks drop and topple about the hinge in
  the same debris simulation as blast chunks -- a chunk inside the
  detonation's radius is also thrown like blast debris (the same launch-speed
  scheme, fading to a plain drop at the radius), and figures are *not*
  treated as posts, so
  a falling slab sweeps through and `CrushFiguresUnderDebris` kills what it
  hits above speed (big litter also kills while moving >= 2 m/s, never at
  rest); a figure standing on a failed floor falls with it
  (`DropFiguresThroughHole`). **Chain reactions:** chunk pose tracks are
  scanned for hard decelerations against a *neighbouring* building
  (`GatherImpacts`: >= 5 m/s into its prism); each impact sparks a small
  secondary `PlanExplosion` at the struck point, stamped at the moment of
  impact, and the support solve re-runs on every touched building -- capped at
  a few waves and a cascade depth of 2, each wave's sim cut off like a blast.
  **Rubble:** at most a handful of the heaviest resting bodies stay solid
  cover; the rest are demoted to litter and replaced by a `HeightPatch` mound
  (clamped to the building's own footprint, raised only where no live figure
  or other building stands), stamped when the pile has settled -- walkable and
  coverable by both teams like any terrain. **Ziplines** whose high anchor sat
  on a roof the collapse took are a `ZiplineRemoved` (the line gets
  `dead = true`; a figure mid-ride is dropped and knocked down).
  **Timing:** the planner stamps every follow-on change with a *relative*
  delay (seconds after detonation), never decreasing along the plan (impact
  cuts in the order they land, mounds and carried-on chunks last). Inside a
  round the authority honours the delays for real: the blast itself applies
  at once, everything later waits in `GameLogic`'s pending queue
  (`PendingWorldChanges`) until the round clock reaches its moment, and only
  then is applied and logged, stamped with that moment (`ApplyDueWorldChanges`;
  the queue carries across turns, since the clock only runs while a round
  executes). So there is one timeline: the authority's own scene (what the
  builder, a hot-seat game and the timeline replay draw), a networked mirror
  applying the round's log by its stamps, a spectator and a snapshot follower
  all show the neighbour's wall burst when the toppling chunk arrives, and
  nothing is in the log before it happened. A new detonation (or any direct
  `ApplyWorldChange`) first applies whatever is still pending
  (`FlushPendingWorld`) -- its indices are planned against the scene as it
  stands. Outside a round there is no clock to wait on: the whole plan
  applies at once (`at` = 0). The queue is authority-local, not part of the
  snapshot.
  **Frames:** a collapse never takes a window frame or door with a prism. A
  cluster prism that frames are indexed on (every window of an enterable
  building hangs off its roof slab) leaves as an `ObstacleReplaced` with no
  pieces, which detaches its frames instead of killing them; after each wave
  the frames with no wall piece left around them go by their own
  `OpeningRemoved`, and their bars (or the door leaf) drop from where the
  frame hung as debris chunks of that wave.
  **Settled debris loses its support too:** litter is kept in
  `Scene::litter` (rest envelopes, never obstacles). A blast wakes the rubble
  and litter near it, a collapse whatever lay on the cluster it brings down,
  and both whatever lies on a woken piece (`WakeRestingDebris`): rubble is
  removed (`ObstacleRemoved`), litter picked up (`LitterRemoved`, kind 11;
  its old flight is no longer drawn), and the plan's own Debris flight
  carries each on from rest -- litter stays litter. **Only what has landed
  is picked up.** The scene holds a chunk at its rest pose from the moment
  its Debris change applies, while its flight is still playing on the round
  clock (`landRound`/`landAt`, kept for litter too; `DebrisRestDelay`, with
  the detonation's clock in `BombSpec::round`/`at`); picking it up "from
  rest" early would snap it out of the air to its landing spot. So a blast
  (and a chain-reaction spark) leaves chunks still in flight alone, and a
  chunk whose landing spot a collapse took away is carried on from the
  moment it lands (`CarryDeferred`: removal + a from-rest flight stamped at
  its landing time), one continuous track. When a change lands
  mid-round, active moves are re-checked (`RecheckActiveMoves`): a figure
  whose remaining path lost its footing (a floor or stair that died under a
  later waypoint) is re-routed within its remaining time budget or stopped;
  a ride on a dead zipline ends at the anchor.
- **Stable ids:** nothing is erased. Removed obstacles / surfaces / buildings /
  openings / massing get `dead = true` and stay in their vectors, so every
  index holder (`Obstacle::building`, `Building::obstacle|upperObstacle|
  floorSurfaces|stairSurfaces`, `FacadeOpening::obstacle`,
  `MassingDetail::building`, `WalkSurface::neighbors`,
  `TerrainTunnel::roofSurface`, `TeamVisibility::visibleObstacle`) stays valid.
  A dead obstacle is parked below the world with no footprint (inert even for
  code that ignores `dead`); a dead surface has no vertices/neighbours.
  Replacement pieces are appended, so their indices are deterministic.
- **State:** `GameLogic::WorldLog()`; part of `GameSnapshot` (`world`), the
  snapshot text (only when non-empty, so old hashes are unchanged) and hence
  `StateHash()`. `ImportState` syncs geometry to the snapshot's log (rewinding
  from `BaseScene()` when it is shorter/different). `Reset` clears it.
- **Wire (protocol 10):** `round.world` = changes not yet sent (each has `at`,
  seconds into the round; the client applies them as playback passes it);
  `state.world` = full log (join/reconnect/spectator); `{"t":"world"}` for
  changes made outside a round. `RemoteClient` ignores ids it already has.
- **Debug:** control tap `{"t":"remove_obstacle","room":..,"obstacle":N}`
  removes an obstacle mid-match; `dump_state` reports `world_changes`,
  `checksum` and the full `world` log.
- **Debug bomb (issue #350):** a movable debug explosive that emits the same
  explosion record a grenade will later (position, radius, seed =
  hash(match seed, round, bomb id)). `PlanExplosion`
  (`src/game/Destruction.h`) turns it into a deterministic ordered change
  list: street fixtures blown away, then the fracture described above (~30-40
  wall sites and ~12-16 floor sites, dense near the bomb, plus a ring of
  always-standing anchor sites at the blast's in-plane radius that bounds
  the hole), and the Debris changes with the chunks' simulated pose tracks.
  App: the "Debug bomb" section of the debug panel places it at the world
  coordinates typed / dragged there (X / Y / Z; "Put on ground" sets Y to
  1 m above the ground; a marker in the 3D view shows the placed bomb, and
  editing the coordinates or radius moves it live), detonates it now, or
  arms it for a time into the next round (the changes then carry that `at`,
  so playback and replays blow it at the same moment). In a server-backed
  match the panel sends `place_bomb` / `detonate_bomb` to the server instead
  (seated players only); the marker there is this client's own request.
  Grenades destroy too: a thrown grenade's detonation applies the same
  fracture plan (after the kills, so cover still shields), seeded
  `ExplosionSeed(matchSeed, round, 1000 + thrower)`. The panel's "Grenade
  blast" section sets its radius and debris impulse (`grenade_blast` message
  in a server match).
  Server: control taps
  `{"t":"place_bomb","room":..,"pos":[x,y,z],"radius":r}` and
  `{"t":"detonate_bomb","room":..}` (optional `"at":s` arms instead; an
  immediate detonation broadcasts the delta and re-sends each seat's
  fog-filtered state, since a fresh hole can reveal figures). Scenarios:
  `{action: bomb, position: [x,y,z], radius: r, at: s?}`.

## Blast impulse and the gallery

Debris is thrown harder than a nudge: wall cells leave at roughly 2.5–9 m/s, thick-solid cells at 2–7.7 m/s, and slab cells are punched down and out (downward speed up to ~4.6 m/s, stronger nearer the bomb). See step 8 of `PlanExplosion` in `src/game/Destruction.cpp`.

`tests/blast_gallery/` holds rendered frames and 10 s animated GIFs (encoded with `ffmpeg`, which must be on PATH) of blasts inside generated buildings, shown in the asset gallery under "Blasts in buildings". Regenerate with `xvfb-run tactics_blast_gallery tests/blast_gallery` (target `tactics_blast_gallery`).
