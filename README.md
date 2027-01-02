# tbgwaf

A turn-based tactics prototype: two 3-figure squads (Blue vs Red) fight on a
blocky obstacle field, each side fogged from the other's view, until one team
is eliminated.

**[Play it in your browser](https://thedeepestspace.github.io/tbgwaf/)** --
both players on one screen, no install required.

The page also includes **Blue vs Jev** and **Jev vs Jev** preview modes. They
use the same WASM game and require a server-side TypeSafe adapter; the API key
is never sent to the browser. See [Jev gameplay preview](docs/jev-preview.md)
for local setup, Pages/PR-preview URLs, deployment, limits, and smoke tests.

## Play in browser

The [live Pages build](https://thedeepestspace.github.io/tbgwaf/) is the same
native game compiled to WebAssembly/WebGL2. The page shows two canvases side
by side -- Blue on the left, Red on the right -- each with its own client
instance of the game (own camera, input, and UI); the WASM module is
instantiated once per canvas. Both teams plan at once: each instance sends
its own team's plans to the other over an in-page message bus, and Commit
Round (from either canvas) makes the Blue instance run the simulation and
broadcast it, which the Red instance mirrors. That in-page demo needs no
server; for real cross-device play see [Online play](#online-play-server)
below. See [Controls](#controls) below.

## Native build

```sh
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

Run the game with `./build/tactics_app`. `ctest` also runs a headless
smoke test under `xvfb-run` if available.

Environment knobs: `TBGWAF_MAP_SEED=<n>` reseeds the procedural map.
The default map (also what the web build serves) is `urban-elevated`; the plain urban map lays an oblique boundary-to-boundary artery with
angled avenues/cross streets and polygon blocks whose buildings follow
their frontage; `TBGWAF_MAP=urban-merge` adds a wide branching avenue that
merges into the artery, `TBGWAF_MAP=urban-elevated` (default) turns the artery into a
true overpass (ramps up, crosses on pier bents with usable ground beneath,
ramps back down; the branch becomes an on-ramp merging mid-deck), and
`TBGWAF_MAP=hilly` selects rolling hills. Every elevated span carries
raised sides (a guard parapet that is cover on the deck), and each seed
draws its bent form (issue #223): one thick T-bent column flaring into a
hammerhead cap under the deck, or twin columns under a widened deck joined
by a crossbeam cap; shafts stand on stepped footings and are real obstacles
(collision, LOS, navmesh), the caps overhead only. Urban code/scenarios can also
tune artery count/width, local-street width/skew and elevation through
`MapGeneratorConfig` / `map.generate`. Some seeds (`extraArteries`, 0–2 drawn
per seed) widen one or two avenues into extra arteries beside the main one,
two or three in all; they run parallel to it, so they never cross its deck,
and each always ramps through the levels it meets. Press **N** in-game to toggle a debug
overlay of the navmesh's walkable-cell boundaries.

Choose **Oil Rig** in Map Select, use `?map=oil-rig&seed=7` on the web,
or set `TBGWAF_MAP=oil-rig` for native play. Scenarios use
`map.generate: {type: oil-rig, seed: 7}`. Both squads start on the process
deck. Take the stairs down to the pumps and boat landing or up to the
drill floor, cabins, control room and helideck. The seed varies cargo,
machinery, windows and cabin layouts. Deck edges stop movement and the
sea is impassable. Losing the floor under a figure is fatal, even when
another deck breaks the fall.

Every arterial city has **terrain levels** (issue #155): 1–3 map-spanning
raised levels, drawn per seed. Each level is a straight step across the whole
map, roughly across the artery: everything on one side rises 1–5 figure
heights behind a sheer concrete cliff. The levels are drawn like the
buildings: each tier is an extruded polygon (flat top, vertical sides), a
ramp through a level is a rectangular cutout exactly the width of its
pavement, and a stair is one extruded trapezoid (a straight flight and a flat
landing at the level's height) attached to the cliff face. A level edge is a
block boundary like a street: a 6.4-unit band centered on it is carved from
the blocks on both sides, so sidewalk rings and buildings keep a street's
setback from the cliff. Steps overlap into nested tiers at different
heights, with sharp edges (no rolling noise). The sampled heightfield only
drives movement (an unseen nav wall along each cliff keeps figures off the
edge). The terrain is planned first;
the highway profile is then chosen against it per seed: the artery stays at
grade and ramps through walls, or holds its grade through a sufficiently tall
raised band as a two-portal tunnel,
or climbs onto a deck before a run of walls, flies over them clear of the
highest tier and settles onto the level beyond, with either ramp optionally
replaced by an elevated map edge, up to one tall deck above every level. The
branch merges onto whatever the artery is doing and ramps through the walls
it meets at grade. Local streets use the same tunnel planner when two
successive walls enclose enough headroom (the taller the band, the likelier
the bore); the road matches the level at each portal, ramping down inside
the bore where the far side is lower. The raised level stays walkable over
the tunnel roof, independently of the road below: streets crossing the roof
step onto it where they meet its edge, never from the road beneath. The
road's strip on top is not reserved: a local street's tunnel does not split
the blocks above it, which are laid out (sidewalks, buildings) as if the road
were not there. The roof is a camera see-through occluder like a building or
the overpass: when it hides one of your figures, its movement frontier or a
path inside the tunnel, the roof slab and the paving on it turn translucent
in your pane (the solid tier beside the bore stays opaque), so what is in
the tunnel stays readable. A local
street that gets neither a tunnel nor the selected level ramp never runs into
a level or across a road that is ramping through one: an avenue may ramp through a level; any other
street whose pavement would reach the level band or a ramp corridor stops at
the last street it crossed before it (a T, not an X) and resumes at the first
one beyond it, and the blocks either side of the missing stretch stay one
block; where that last street itself ends at the junction (an L), the street
instead runs on as a dead end stopping just short of the band or corridor, so
no street ever pokes into a block. Elongated blocks get one of two seeded
treatments: a length-scaled row of short, angled apartment slabs with broad
gaps around them, or a split into two or three smaller blocks divided by a
short local street segment running from one side of the old block to the other. Sidewalk
rings are one flat plane per strip, on the tier beside the cliff. Switch the
levels off with `TBGWAF_TERRAIN=off`,
`MapGeneratorConfig::features.terrain`, or scenario YAML:

```yaml
map:
  generate:
    type: urban
    seed: 7
    elevated: false
    features: {terrain: on}
    terrain_levels: -1 # seeded 1–3; 0 keeps the city flat
    extra_arteries: -1 # seeded 0–2 more arteries; 0 pins the single one
```

The legacy orthogonal generator stays flat. `city_terrain_seed_*` goldens
cover seeds 7, 42 and 2024 at grade and `city_terrain_elevated_seed_16` a
deck over the levels; the flat-city goldens pin terrain off.

Urban buildings have an **archetype** (`Scene::buildings`, one `Building` per
parcel beside its obstacle): residential, mixed-use, office, commercial hall,
garage, or civic for the two landmark towers. Each parcel's kind is drawn
from a table weighted by the street it fronts (artery frontage leans
office/mixed-use, back streets residential/warehouse), biased by its block's
neighbourhood character (downtown, residential, industrial or mixed; drawn per
block, or forced with `TBGWAF_BLOCK_CHARACTER=downtown` / scenario
`map.generate.character`). Floor count and floor height per kind set the
building height; residential, mixed-use and office heights follow a smooth
per-block skyline field (up to `skylineMaxHeight`, 24; landmark towers reach
28–40), so tall and low districts cluster; the renderer colours facades per kind and draws
massing -- parapets, roof furniture, awnings over shopfronts, set-back office
top floors. Massing blocks sight lines and FOV (`SightObstacles`) but not
movement; the set-back top floor is full obstacle geometry.

Buildings carry **facade openings** (issue #152, `Scene::facadeOpenings`).
Each window or door records its wall edge, span, height and floor. The
renderer uses these records to place frames and sills around the openings.
On solid buildings, doors and factory windows sit in recessed niches.
Some entrances have a short walk-up or a rear platform with a ramp on one
of its three free sides. These ramps and platforms are real `WalkSurface`s.
Switch off the facade pass with `MapGeneratorConfig::features.facades` or
scenario YAML `map.generate.features: {facades: off}`.

At street level, the same mesh adds **exterior detail** (issue #423).
Look for shop signs, office piers, garage rails, apartment balconies
and fire escapes facing open courtyards. A separate seed stream selects
finishes and roof features without changing the layout. This trim is
visual only. It adds no paths, collision or sight blockers. Damage drops
trim that spans a broken wall, while individual frames follow surviving
openings. On solid buildings each balcony's window extends down to its slab as a
glazed doorway; on enterable ones the balcony is a real open doorway cut
to the floor, with a walkable slab linked to that storey. The extra geometry stays drawn at any distance (frustum-culled
only); the renderer omits subpixel frames on hollow buildings at city scale.

By default eligible parcels (`MapGeneratorConfig::enterableChance`, own seed
stream) are built **enterable** (issues #157, #158, #159) with thin wall
`Obstacle`s around the footprint instead of a solid prism, a real doorway on
the frontage (plus a rear doorway for some), windows cut out of the walls on
every floor (jambs, sill and head pieces, so an eye sees through the hole while
the sill hides a foot probe), and the upper storeys as walkable floors: each
floor is one or more convex `WalkSurface`s inside the walls (non-convex plans
are split by `DecomposeToConvex` and linked as neighbours) over a ceiling slab,
reached by a straight stair -- one steep flight `WalkSurface` per storey, drawn
as steps, stacked in a stairwell notched out of the floors above. Figures path
in through the door, up the stairs and to a window on any floor like anywhere
else. Crates and parked cars can carry a top `WalkSurface` and a ramp
(`AddClimbRamp`).

**Traversal (#434).** Pick a move destination as usual; whether to cross a
window sill, climb a ledge up to 0.9 units, jump a gap up to 1.875 units
(2.5 steps) between nearly level roofs or drop up to 3.6 units (also
across such a gap onto a lower neighbouring roof) is the planner's call, taken whenever it is the faster or the only way. The
crossing is drawn as part of the green route. A drop takes 0.5 s and the
other crossings take 1 s each, all inside the move range: any point in
the range is reached by the end of the turn. A figure can be hit during a
crossing. A jumping or dropping figure fires its playbook reaction in
mid-air (it cannot halt until it lands); a climbing or vaulting one has its
hands full and resumes only after. A figure killed in mid-crossing falls
from where it was hit, keeping its momentum. Drops, climbs and jumps are
valid along whole stretches of roof edge: the take-off and landing slide
along the edge to make the route shortest (window vaults are fixed). Routes
use generated links shared with Jev. The server resolves them from the
submitted waypoints and live geometry.

Urban maps carry pre-built **ziplines** (0-2 per block, seed-deterministic,
`MapGeneratorConfig::maxZiplinesPerBlock`): two-way cables between anchor
posts along the block sidewalks. A move plan may walk to one anchor, ride,
and walk on from the other; a ride costs `length * kZiplineCostFactor`
(0.25, in `game/Types.h`) of the figure's per-round move budget, so a longer
line spends more of the turn. The move frontier draws that reach as a second
(cyan) region with the line highlighted. One rider per line at a time (a
second rider waits at the anchor), and a rider can't shoot. Scenarios add
lines with `map.ziplines: [{from: [x,y,z], to: [x,y,z]}]` and assert an
out-of-reach move with `expect_unreachable: true`.

Large, level vacant blocks in arterial cities become **parks**. Four
paths connect the surrounding sidewalks to an octagonal plaza. The seed
varies the paving width, plaza size and whether the paths follow the
street grid or cross it diagonally. Both lawns and paths use the existing
walkable ground. Trees grow on the lawns, keeping all four routes open.
Smaller lots and the legacy grid retain their groves.

Trees (issue #270) block movement and sight. Their three procedural meshes
vary in scale and rotation, and their crowns can overlap. Disable parks
and trees together with `MapGeneratorConfig::features.trees` or scenario
`map.generate.features: {trees: off}`. The `city_park_seed_*` map views
cover the park layout. `tree_render_tests` covers mesh caching, field of
view tint and both AO polarities. For a native review capture, run
`xvfb-run -a build/tactics_tree_render_tests /tmp/urban-trees.png`.

The app defaults to the prototype per-unit shadow-map FOV mask (tints
walls, roofs and deck sides too; see
[docs/fov-shadow-map.md](docs/fov-shadow-map.md)); `TBGWAF_FOV_SHADOW_MAP=0`
restores the analytic FOV-cone overlay. Visual scenarios still default to
the analytic overlay and opt in
with a `render: {fov_overlay: shadow_map}` block.

The debug panel's **AO** view (formerly Thermal view) is on by default and uses black-hot polarity by default, based
on the references in PR #178: pale clay-like surroundings, gray streets and
figures in their team color. Screen-space ambient occlusion adds soft contact
shading at building bases, parapets, roof furniture and feet. It samples
nearby visible geometry, so hidden/offscreen surfaces cannot contribute.
Uncheck **Black hot** for the white-hot look (figures keep their team
color). Apparent heat is assigned by material; this is a visual
approximation, not a temperature simulation. Light sensor blur and grain
affect the shaded world before the gameplay overlays are drawn in their
normal in-game colors (selection, paths, ropes, FOV); only the HUD switches
to green. The **FOV opacity** slider (while AO is on) sets the team FOV tint strength over
the thermal world (default 0.25; the normal view uses 0.15). White-hot is its own gray look
rather than an inverted black-hot (light roofs, darker walls, dark windows and crevices); its
**Gray level** and **Gray contrast** sliders (shown with Black hot off) shift and spread those
tones.

**Visual presets (issue #515).** The Round panel's **Visual** button opens a
small popup with the player-facing choice: **Dark** (default, the white-hot
tuned look) or **Light** (black-hot, flat tones without hemisphere light or
edge bevel, light sun shadows, AO radius 3.0 / strength 0.9 / softness 1, and
on the `mobile` tier 5 voxel rays, 10-unit reach, 1.02-unit voxels, 0.31
strength, full-res AO buffer). Picking one applies every setting it owns
(`gfx::ApplyVisualPreset`), so Dark -> Light -> Dark is lossless; the per-AO-
tier slider memory is rebuilt on each switch. The choice is remembered
(`localStorage["tbgwaf.visualPreset"]` on the web, shared by both canvases;
a `visual_preset` file in SDL's pref dir natively; `TBGWAF_VISUAL_PRESET=dark|light`
overrides it at startup). The debug panel's **Dark mode** checkbox shows and
drives the same preset; its sliders and **Black hot** still tune from there. The `thermal_urban_black_hot` and
`thermal_urban_white_hot` scenarios show both polarities on the same city;
scenario YAML selects them with `render: {thermal: true, thermal_black_hot: false}`
for white-hot (omit `thermal_black_hot` for black-hot). `render: {npr: true}`
adds the ink outlines (the debug panel's NPR toggle) on top of the AO view;
the `see_through_building_outlines*` scenarios use it to pin how a
camera-faded building's walls, floors and window frames are outlined.

The AO sliders in the debug panel tune the contact shading: radius (default
6.0), strength (1.0), quality (4 samples per ray) and softness (3 px blur).

**Voxel AO hybrid (issue #447).** On top of the screen-space term, the AO
view can march world-space hemisphere rays through a coarse occupancy grid
baked from the static scene (buildings, massing, decks, terrain), adding the
long-reach darkening in streets and courtyards that screen-space AO cannot
see; destruction re-bakes only the grid chunks around the changed geometry.
Quality comes in presets -- `Mobile` (12 rays, 2-unit voxels, 8-unit reach,
half-res AO buffer), `Desktop` (48 rays, 1-unit voxels, 16-unit reach, warm
bounce tint) and `Ultra` (128 rays, 0.5-unit voxels, 24-unit reach) -- picked
in the debug panel's **AO preset** combo, by `?ao=off|mobile|desktop|ultra`
on the web (plus numeric overrides `aoRays`, `aoGrid`, `aoDist`,
`aoStrength`, `aoScale`, and 0/1 `aoVoxel`/`aoSsao`/`aoBounce`), or by the
matching `TBGWAF_AO_PRESET` / `TBGWAF_AO_*` env vars natively. Unpinned,
both visual presets start on their tuned `mobile` tier everywhere (Dark: 4
rays, ~2-unit voxels, 15-unit reach, 0.55 strength, full-res AO buffer;
Light: see above). When no preset is pinned, the app steps the tier down whenever
frame time stays over a 40 ms budget. Scenario YAML pins it with
`render: {ao_preset: desktop, ao_mode: hybrid}` (`ao_mode` selects
`ssao` / `voxel` / `hybrid`), and the visual runner's `--ao-preset` /
`--ao-mode` flags override it for screenshot or profiling sweeps; the
`voxel_ao_hybrid_desktop` scenario pins the desktop hybrid look, and
`voxel_ao_render_tests` covers the combine, bounce tint, half-res path and
the post-destruction re-bake. Camera-faded (see-through) geometry is
excluded from that pane's grid -- a still-sealed voxel interior would
darken everything seen through the cutaway to the occlusion cap -- and the
see-through redraw itself is shaded by the occlusion the composite applied
to the backdrop, so the ghost stays in the same tonal range as the world
behind it instead of reading as flat white patches that flip with the
camera angle (PR #448 review).

**Soft block edges (issue #448).** Building and obstacle blocks shade with a
small edge bevel: within a constant world-space radius of a block edge the
fragment normal turns toward the adjacent face, following a rounded-edge
falloff, so edges catch light, shadow and AO softly instead of ending in
hard cube seams (the geometry itself stays a hard prism -- silhouettes are
unchanged). It applies in both the normal and the AO view; figures, spheres
and torn fracture pieces are untouched. The debug panel's **Edge bevel**
checkbox (on by default via the AO quality presets) carries a radius slider
(default 0.06 m, up to 0.25 m) and a strength slider; off restores the
legacy hard-edge output bit-exactly. The visual runner's `--bevel on|off`
flag overrides it for before/after sweeps, and the `edge_bevel_corner`
scenario pins a building-corner close-up of the default-on look.

**Debug → Diorama** adds a soft vignette and shallow depth of field to
the current view. It starts on and works with AO and NPR enabled
together or separately. In **Depth** mode, the
sharp band is centred on the camera target. Positive **Focus offset** moves
it farther away. **Band width** is in metres. **Screen band** instead
keeps a horizontal strip sharp, with width measured as a fraction of the
pane height. **Max blur px** sets the radius at normal zoom and eases down
for close-ups. The vignette sliders control edge darkening, where it
starts and how gradually it builds. FOV cones, paths, tracers and blast
spheres share the scene's blur and vignette. Figures, flags, flying grenades,
aim markers and the HUD stay sharp. Scenarios can combine all three with
`render: {thermal: true, npr: true, diorama: true}`. The `diorama_urban`
scenario sets `thermal: false` for the lit view.

### Flag objective (CTF part 1)

A scene (or scenario YAML `flag:` block) can enable a neutral flag at the map
center (or the nearest free spot; `flag: {position: [x, z]}` overrides). A
living figure whose move passes through the flag's spot picks it up for free
and its team wins at once; `win_on_grab: false` instead just carries it
(stowed on the figure's back) while play continues. A carrier acts as normal;
if it dies the flag drops there and anyone passing picks it up. If several
figures reach it in the same tick the earliest arrival wins, with an exact tie
going to the lowest unit id. The flag is a neutral objective, so fog never
hides it (a carried one shows with its carrier). `round_limit: N` ends the
match as a draw after N rounds with no winner. Flag state travels in the
snapshot text protocol (`ExportState`/`ImportState`).

### Cover phase 2: tactical peek & take cover

Issue #291, on top of #290's cover detection. From a **tactical** cover tile
(an open corner to lean around) the action menu offers **Peek L / Peek R**,
one button per open corner side. A peek is the figure's whole action for the
round and a temporary stance, not a move: the figure stays planted on its
tile and leans its head out past the corner on a fixed
clock schedule (0.7 s out, 1.6 s hold, 0.7 s back --
`constants::kPeek*Seconds`), then pulls back and restores its facing
automatically. The exposure is resolved in the sim: the lean really moves
the eye/sight/aim points (`Unit::PeekLeanOffset`), so during the window the
figure sees around the wall (recon -- sightings are recorded as ghosts) and
its exposed head/torso is itself visible, lockable and hittable (bullet/aim
rays also trace the leaned upper body, `Unit::PeekLeanBounds`). Whether the
peek *attacks* is the peeker's [Reactions](#reactions): with **Shoot on
sight** on it opens fire on what it sights around the corner (and **Return
fire** answers anyone shooting at it); with both off it is pure recon. The beat is deterministic and
replay-safe: the schedule runs on the round's execution clock, the lean is
re-derived from live geometry at commit (a corner no longer open degrades
the plan to a hold), and the pose state
(`Unit::peekElapsed`/`peekYaw`/`peekLean`/`peekLegYaw`/`peekWallYaw`) rides
in snapshots so followers and timeline replays draw the same beat. How much
of the drawn body turns with the look scales with the corner's distance: a
corner right at the figure's shoulder is peeked with the body held to a
quarter-ish turn (the look reads as a head turn and a shoulder poking out),
while a corner further along the wall lets the whole figure swing round,
torso first, feet pivoting along past a believable twist -- and the drawn
swing always goes out on the corner's side, mirrored there when the sim's
shortest-arc turn to the wall facing would wind the other way round, and
sweeps on the beat's own out/hold/return envelope, so the turn and the
lean read as one smooth motion rather than an instant about-face. The
head travel the lean alone cannot cover is drawn as a step toward the
corner, feet included and straddling the stride, so the legs never shear
off the torso; the step eases out and back with the lean itself. The sim
facing (FOV, aim) and exposure are never capped -- only the drawn body.

**Take cover** is one of each figure's [Reactions](#reactions) (off by
default). From the tick after it is fired at (a near miss: see
[Reactions](#reactions)) the figure dives: if it already
stands on a cover tile it stops and holds it; otherwise it routes to the
nearest cover tile reachable within the round's remaining window and runs
there, replacing whatever was left of its planned move (queued legs are
dropped for re-planning). One dive per figure per round; cover is still
enemy-agnostic (any wall counts, even one that happens to face the wrong
way). Scenarios: `cover_peek_left`, `cover_peek_right`,
`cover_peek_over_low_cover`, `cover_take_cover_on_fire`.

### Reactions

Issue #492 (replacing the squad-wide playbook). Every figure carries three
standing toggles, shown on its card in the squad panel and kept across rounds
until changed (a config edit outside the turn economy: no re-commit needed):

| Toggle | Default | While a round executes |
|---|---|---|
| **Shoot on sight** | off | Fires at the nearest enemy in its FOV + line of sight, whether or not that enemy can see it. |
| **Return fire** | on | When fired at (near miss), fires back at the shooter if the shooter is in its FOV + line of sight. |
| **Take cover** | off | When fired at (near miss), dives to the nearest reachable cover (or holds a cover tile it stands on). With Return fire on and the shooter in view it does both at once: it runs for cover while firing back, until the shooter drops out of its view or the magazine is spent. |

"Fired at" means a **near miss**, judged deterministically from each enemy
bullet's own muzzle/end points on the tick it leaves the barrel: a round
whose flight passes or lands within `constants::kReactionNearMissRadius`
(2 m) of the figure's body, fired from any distance. Hearing a shot fired
nearby is not a trigger, and neither is a round stopped by a wall short of
the figure. One shot usually kills, so the figure reacts to shots aimed its
way rather than waiting to be hit. A reaction burst spends the magazine at
the normal hit odds while its target stays in view. Moving figures never stop
on contact: they keep following their path and shoot while they walk if a
toggle fires; a zipline rider does not react.

A figure reacting to being fired at shows a **spooked** indicator above its
tracker box for as long as the reaction lasts (at least 1 s, then fading):
three short comic-style shock lines fanning out over its head in the HUD
green, with a small crosshair beside them while it returns fire and/or a
down arrow while it takes cover. Debug panel → **Near-miss spheres** (off by
default; scenarios: `render: {near_miss_spheres: true}`) flashes a
translucent 2 m sphere around a figure whenever a round passes through its
near-miss radius, fading out with the tracer.

Toggles travel per figure: the `reaction` protocol action
(`{"unit":id,"reactions":[s,r,c]}`) and the `plans` message, snapshots (an
`R` block; pre-#492 snapshots and repro logs map the old squad playbook onto
every figure of its team), repro logs (`set_reactions`) and scenario YAML
(`reactions: {blue: {shoot_on_sight: true}, 3: {take_cover: true}}`; figures
default to all-off in scenarios). Scenarios: the `Reactions` tab of the
scenario review, including `reactions_<combo>_<situation>` -- one per
combination of the three toggles x situation (64, each on its own small
open map holding only the obstacles that situation needs; filter one
situation with its `reactions-<situation>` tag),
generated by `scripts/gen_reaction_scenarios.py`.

### Builder

Game Mode → **Builder** shows one card per scene you have built (a rendered
thumbnail and its name; the first card is a sample) plus a **New Scene** card. Opening one enters the editor: a
medium flat field (40 x 40) in 3D with a side panel to rename the scene, add
cubes and edit their position, size and height, and add Blue/Red figures and
pick each one's gun (Desert Eagle, Assault Rifle, Sniper Rifle). Drag a
figure in the 3D view to move it; it snaps onto the ground or a cube top
(every cube has a ramp up onto its top). **Start** (enabled once both teams have a figure
and every figure stands clear) plays the scene **hotseat** on one screen:
both teams' figures and FOV cones are shown, any figure can be clicked and
planned, and the HUD follows the selected figure's team; **Commit Round** once
every figure has a plan. **Download log** (during or after the game) exports
the session as a repro log -- the scene itself, the RNG seed, every input with
timestamps, each frame's `dt`, the simulation's own log lines and a state hash
after every entry ([docs/repro-log.md](docs/repro-log.md)); **Stop** returns to
the Builder (whose screen keeps the last game's log downloadable).
`build/tactics_repro_replay <log.jsonl>` replays a log headlessly and verifies
every hash; `TBGWAF_REPRO_LOG=<log.jsonl> build/tactics_app` loads it into the
app onto the turn timeline. On the web each canvas reaches the Builder from
its own menu; a builder session is local to that canvas (it neither sends nor
applies the two-canvas sync messages until it returns to Game Mode).
**Scene storage:** when a game server is configured (web build), the Builder
keeps scenes on the server instead of in memory: it fetches the list on entering
the Builder, saves a scene when you leave its editor (Back or Start) and deletes
it there with the card's Delete; an empty server is seeded with the sample.
Without a server (native build) scenes live in memory for the session. The
server (`scenes_list` / `scene_put` / `scene_delete` in `src/net/Protocol.h`)
writes one JSON file per scene (max 100) under `TBGWAF_SCENES_DIR` (set in the
server image; mount a volume there to survive machine restarts) and is
memory-only when it is unset.
The fixed demo scenes of issue #240 (registry in `src/game/DemoScenes.cpp`)
are no longer listed in the app, but their logs still replay and scenario
YAML can still pin one with `map: {demo_scene: <id>}`
(`tests/scenarios/demo_odd_ragdoll_repro.yaml`).

### Gameplay scenario tests

`tests/scenarios/*.yaml` are state-only (no rendering) gameplay regression
tests: each declares a map + starting units, then a scripted sequence of
player-equivalent actions (`move`/`shoot`/`pass`/`cancel`, driven through the
same click/choose API the interactive game uses) interleaved with
assertions on the resulting state (alive/dead, position, per-team FOV
visibility, round number, winner). They run as the
`scenario_tests` ctest target; see `tests/scenario/Scenario.h` for the full
field reference and `tests/scenarios/*.yaml` for examples.

Each scenario also gets a *Script* breakdown pane on the review page (see
below). CI's `scenario-breakdowns` job fails the PR if any scenario's
breakdown can't be built (invalid YAML, or a flow-mapping value with an
unquoted `, ` such as `{comment: a, b}`, which YAML reads as an extra `b` key);
run the same check locally before pushing:

```sh
python3 scripts/generate_scenario_review_page.py --check-breakdowns
```

### Visual regression tests

The same scenarios also run in an expensive *visual* mode (the
`visual_tests` ctest target, headless under `xvfb-run` like the smoke
test): for every turn of every scenario, both teams' fog-of-war panes are
rendered through the exact same `gfx::SceneRenderer` pass the app uses and
captured as one PNG per team per turn, then diffed against the checked-in
goldens under `tests/goldens/` with a pixelmatch-style tolerance
(per-channel threshold + max differing-pixel fraction, so driver/AA noise
doesn't fail the build but object-sized changes do).

CI runs this suite split across the `visual-test-shard` matrix jobs
(`tactics_visual_tests --shard i/N`); the `visual_tests` ctest target still
runs every scenario.

When a visual change is *intentional*, regenerate and commit the goldens:

```sh
scripts/update_golden_baselines.sh
```

The runner (`build/tactics_visual_tests`) can also record a continuous
per-team video of each scenario with `--video` (requires `ffmpeg`); see
`--help` for the flags.

With `--server build/tbgwaf_server_testctl --skip-goldens` the runner instead
hosts a real backend and films each team's own `RemoteClient` mirror (one
video per connected client), so the footage shows what a browser tab shows
(server fog filtering, replayed rounds, shot tracers). The review page
uses this mode; the `visual_server_tests` ctest runs it without video.
Assertions stay with `net_scenario_tests`; click markers and move-frontier
frames are not drawn in this mode, and timeline scenarios fall back to
in-process.

### Networked scenario tests

`net_scenario_tests` (`tests/net_scenario_tests.cpp`) replays the same YAML
scenarios through a **real `tbgwaf_server` process**, so the room, protocol,
serialization and fog-of-war paths are covered too. No GL; it runs headless
(also with `-DTBGWAF_BUILD_CLIENT=OFF`).

- The runner spawns `tbgwaf_server_testctl`: the server built with the
  loopback-only **control tap** (`--control-port`) compiled in. The shipped
  `tbgwaf_server` has no such flag. The tap speaks the same WebSocket framing as
  the game port and accepts `load_scenario` (scene + units, the same spec the
  YAML uses; clients receive it in `start`), `dump_state` (unfiltered server
  state) and `shutdown`.
- Per scenario it connects one headless client per team on the normal game port
  (`GameLogic` mirror + `net::RemoteClient` over a small native WebSocket client
  in `tests/net/`). Each scripted action runs through the **acting team's own
  mirror** (the same `ClickUnit`/`ChooseMove`/... calls as the in-process
  runner); `RemoteClient` ships the resulting plans, and a no-op `reaction` acts
  as a barrier so the next step starts after the server has applied them.
- Assertions run against the server's `dump_state` using the shared assertion
  code, plus checks that the server's fog matches a recomputation and that
  each client's mirror shows exactly what its team may see. Sighting-memory
  assertions run on the owning client's mirror (age 0 only; older ones are
  in-process only).
- All three runners advance rounds in the same fixed step
  (`constants::kSimStepSeconds`, 1/30 s), so reactions resolve identically.

```mermaid
flowchart LR
  Y[("tests/scenarios/*.yaml")]

  subgraph L["scenario_tests - in-process, logic only"]
    LR1[Scenario runner] --> LG[GameLogic]
  end

  subgraph V["visual_tests - xvfb + software GL"]
    VR[Visual runner] --> VG[GameLogic] --> SR[SceneRenderer]
    SR --> PNG[PNG goldens diff]
    SR --> VID[per-team videos]
  end

  subgraph N["net_scenario_tests - real server process, no GL"]
    NR[Net runner]
    NR -->|"click API, per acting team"| CB["Blue client: GameLogic + RemoteClient"]
    NR -->|"click API, per acting team"| CR["Red client: GameLogic + RemoteClient"]
    CB <-->|"WebSocket, game port"| SV
    CR <-->|"WebSocket, game port"| SV
    NR -->|"WebSocket, control tap: load_scenario, dump_state"| SV["tbgwaf_server_testctl<br/>Lobby + GameSession"]
    NR --> AS["assert on server state<br/>+ client fog mirrors"]
  end

  Y --> LR1
  Y --> VR
  Y --> NR

  subgraph U["Unit-level ctests"]
    UT["logic_tests, map_generator_tests,<br/>camera_tests, net_tests,<br/>server_tests (incl. real-socket loopback)"]
  end

  SM["smoke_test: tactics_app under xvfb"]
  CI["GitHub Actions ci.yml:<br/>flow sync check, full build + ctest,<br/>headless server-only build + ctest"]
  CI --> L
  CI --> V
  CI --> N
  CI --> U
  CI --> SM
```

### Beta tester (L1 agent)

`tactics_beta_play` (`tests/beta/`) is a structured play API: an MCP server
over the test-control server with the tools `new_game`, `get_state`,
`list_candidates`, `act`, `commit_turn` and `get_events`. The scheduled
`beta-tester-l1` job uses it to let an LLM agent play both teams and probe
exploits. Desyncs against an in-process oracle, crashes and hangs are
detected automatically. Every distinct finding, including gameplay, rule and
exploit judgement calls, is filed as a `beta-tester-l1` issue (`needs-triage`
for judgement calls) assigned to the owner and linked from the beta page.
See [docs/beta-tester.md](docs/beta-tester.md).

### Weapons & the asset/animation gallery

Each figure uses one procedurally lofted skin on a biped skeleton.
`gfx::FigureBindPose` defines the joint hierarchy and the ragdoll's rest
lengths. Animation and physics both supply local bone transforms. The game
and gallery upload the same indexed mesh once per renderer and skin it on
the GPU. Picking, tracker boxes and squad portraits use the same weights
on the CPU. The weapon and back flag stay rigid on their attachment bones.

Figures carry one of three procedural blocky weapons (issue #126), assigned
deterministically by unit id (`id % 3`): 0 = assault rifle, 1 = sniper
rifle, 2 = Desert Eagle — so every squad of three fields one of each. The
weapon sets the figure's animation class: rifles (AR + sniper) are carried
two-handed across the chest (both arms IK-solved onto the weapon, no arm
swing while running) and shoulder-aimed for shots; the Desert Eagle keeps
the one-handed low-ready carry and quick-draw shot. Weapons are visual
only — hit resolution is identical across them, though each weapon has its
own fire interval and bullet-scatter cone (every bullet of a burst flies its
own line).

Every weapon model and animation can be inspected on the **asset &
animation gallery**, a standalone page built alongside the game:
[live gallery](https://thedeepestspace.github.io/tbgwaf/gallery/) on Pages,
and `pr-preview/pr-<number>/gallery/` in each PR preview. The page lists
the three weapon turntables plus every figure animation per weapon:
idle, run, shoot, downhill/uphill zipline rides, empty-mag, the two cover
poses (wall lean and crouch), tactical peek L and R (each a full beat
around the far corner of a wall prop: the smooth half-turn with the lean,
the deep lean's step, the hold, and the unwind), and the flag grab — the
empty-mag clip dumps the whole magazine at the weapon's own fire interval,
each bullet leaving its own scattered tracer line (drag to orbit,
scroll to zoom, play/pause and scrub the loop) — and a turntable for every
street fixture model the urban map places (sedan, SUV, pickup, coach bus,
bench, newsstand, planter, dumpster, trash bin, fire hydrant, parking meter,
mailbox), each at its in-game size, plus one
item per building kind (residential, mixed-use, office, commercial hall, civic tower,
parking garage): a real generated building cut out of its city
(`src/gallery/BuildingShowcase.*`) and drawn by the game's own renderer, the camera
circling it once per loop. The catalog, framing, and
renderer live in `src/gallery/GalleryScene.*`, shared verbatim between the
web viewer (`src/gallery/gallery_main.cpp` + `web/gallery.html`) and a
native interactive build, `build/tactics_gallery_app` (left/right switch item, space pauses).

### Beta tester (game fuzzer)

A scheduled, no-LLM fuzzer (`build/tactics_beta_fuzzer`, issue #458) plays
random-valid and adversarial rounds on random maps, in-process and through
the networked server rig, and checks for crashes/hangs, ReproLog replay
determinism, server/client desync, `no_floating` after collapses and rule
invariants. Findings are shrunk to a scenario YAML + ReproLog, filmed, shown
on the [Beta tester page](https://thedeepestspace.github.io/tbgwaf/beta/) and
filed as `beta-tester` issues. See [docs/beta-tester.md](docs/beta-tester.md).

### PR scenario review page

Every pull request gets a **scenario review page** in its Pages preview:
per-team WebM videos of every scenario present at the PR's head, grouped by
how the PR changes each one (new/modified/unchanged, classified purely from
git metadata on the YAML files, not from screenshot diffs; deleted
scenarios are listed by name), generated by
`scripts/generate_scenario_review_page.py` and deployed to
`pr-preview/pr-<number>/scenarios/` by the same PR-preview workflow. The
workflow comments a direct link on the PR.

Unchanged scenarios whose output provably cannot differ from master's
published recordings reuse those videos instead of re-recording (audited by
re-rendering a random sample; apply the `preview-full-rerender` label and
re-run the workflow to force a full re-render) — see
[docs/scenario-video-reuse.md](docs/scenario-video-reuse.md).

The master page (`scenarios/` at the Pages root, `scenarios-master.yml`) is
recorded the same way: a plan job sizes the shard matrix
(`--master --plan`), `scenario_shard` jobs record in parallel
(`fail-fast: false`), and a `collect` job builds the page with
`--collect --allow-missing`, so scenarios from a failed or hung shard are
marked failed instead of losing the other shards' videos. The `publish` job
files a request with the debounced gh-pages publisher instead of pushing
itself (see [docs/gh-pages-publishing.md](docs/gh-pages-publishing.md)).

## Online play (server)

`tbgwaf_server` is a server-authoritative WebSocket backend: it pairs two
connections per room ("two sockets, one game"), holds the match in a headless
`tactics_logic` instance, and validates every action.

```sh
# Server only -- no SDL2/EGL/GLESv2 needed.
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTBGWAF_BUILD_CLIENT=OFF
cmake --build build
./build/tbgwaf_server --port 8080     # PORT env var also works; GET /health -> 200
```

**Persistence:** `TBGWAF_DB_PATH=/path/games.db` (or `--db FILE`) stores two-player
matches in SQLite so they survive reconnects and restarts; the menu gets
**My games** (Resume / Replay). See [docs/persistence.md](docs/persistence.md).
The `integration` scenario suite (`tests/integration/`, ctest `integration_tests`)
exercises this against a real server.

**Debug logs:** **Download log** (in every online match, on the menus, and as **Log** on
each My games card) saves a debug bundle: the client's recording of the game (frames in and
out, world changes applied and refused, per-round checksums, inputs, warnings) plus the
server's record of it when the server answers in time; a seat of the game only.
`build/tactics_debug_bundle_replay <bundle.json>` replays the server's world log on the
client's map and reports the first change that does not apply. See
[docs/debug-bundle.md](docs/debug-bundle.md).

`-DTBGWAF_BUILD_CLIENT=OFF` skips the SDL2/GLES app and GL-based tests;
`-DTBGWAF_BUILD_SERVER=OFF` skips the server. Both default to ON.

**Local end-to-end test:** build the web client (below), serve the build dir,
and open it with a server URL (a bare port means `ws://localhost:<port>`):

```
http://localhost:8000/index.html?server=8080
```

With a server configured the page is split screen: the left and right panes
are two separate clients of the server, paired in a room private to the page
load, and the Human vs Human / Blue vs Jev / Jev vs Jev controls work as in the
local preview (the Jev side plans through the adapter and commits its own
team). Switching mode or Restart reloads into a fresh room. Known gap: the
server always plays its seed-driven map, so Jev vs Jev's capture-the-flag
default only applies to the no-server preview.

`?solo=1` shows a single pane instead, for two browsers: open
`index.html?server=ws://localhost:8080&solo=1&room=mygame` in both; the first
waits (Blue), the second is paired (Red). `?room=` picks the room (default for
`solo`: none -- use the Room screen or name one).

`?online=1` (or the panel's **Online (2 players)** button) opens the single-pane game; its
own menu (New Game -> **Online (2 players)**, shown only when a server is configured) leads to
the in-game Room screen: **New room** has the server pick an unused 5-character code (shown
in-game while waiting; share it), and **Join** enters an existing room by code (unknown or
full rooms are refused and the Room screen shows why). **Leave room** (top-left) reloads to the
start screen. The wire `join` message carries `"intent"`, and `waiting` echoes the `room`.
`?room=NAME` skips the menu and connects straight to that room. Without `?server=` the page runs the in-page demo
(`?local=1` forces it). A default server can be baked in at build time:
`emcmake cmake -B build-web -DTBGWAF_SERVER_URL=wss://...` (the query parameter
still overrides it). An `https://` page can only reach `wss://` (or
`ws://localhost`).

**Protocol** (JSON text frames; full reference in `src/net/Protocol.h`).
Clients send discrete actions -- `move` (waypoint legs + facing), `shoot`,
`pass`, `cancel`, `focus`, `reaction`, `commit`, `new_match` --
each validated through the same click/choose flow the game and scenario
tests use. The server replies with rule state only: `ack`, the team's own
`plans`, `peer` readiness, and after each round a fog-filtered `round`
timeline (sampled positions, shot events, resulting state). Hidden enemy
figures and enemy plans are never sent, and no animation fields cross the
wire -- the client derives walk/shoot/fall animation locally. A round runs
once both teams have committed.

### Performance suite

The **Performance suite** is an observational native/software-GL benchmark
for 10 pinned, randomly selected `urban-auto` map seeds. It initializes the
normal six figures and map-fitted two-pane camera, warms up the renderer, and
records 120 frames of the debug-panel measurements: FPS/frame time, FOV time,
draw calls, triangles, and vertices. Raw JSON retains every sample plus
per-map and whole-run percentiles; no timing value is a pass/fail CI gate.

Run the **Performance suite** workflow manually and choose a branch, tag, or
SHA. It builds Release under Xvfb/llvmpipe, uploads the raw result, preserves
the run in `gh-pages`, and refreshes the [published report](https://thedeepestspace.github.io/tbgwaf/performance/).
Every PR preview also measures the PR head and publishes `pr-preview/pr-<number>/performance/`, compared against the preserved master runs.
Master runs form the baseline shown beside measurements from other refs.
Locally, after a Release configure:

```sh
cmake --build build --target tactics_performance_suite
LIBGL_ALWAYS_SOFTWARE=1 SDL_VIDEODRIVER=x11 \
  xvfb-run --auto-servernum --server-args='-screen 0 1280x1024x24' \
  build/tactics_performance_suite --output performance-results.json
```

## Web (WASM) build

Requires the [Emscripten SDK](https://emscripten.io/docs/getting_started/downloads.html)
(already installed and on `PATH` in this repo's devcontainer):

```sh
emcmake cmake -B build-web -G Ninja -DCMAKE_BUILD_TYPE=Release
cmake --build build-web
```

This produces `build-web/tactics_app.{html,js,wasm}`. Serve the directory
with any static file server (e.g. `python3 -m http.server -d build-web`) and
open `tactics_app.html` -- it can't be opened as a `file://` URL, browsers
block WASM/fetch from local files. Pushes to `master` build and publish this
target to GitHub Pages automatically (`.github/workflows/pages.yml`).

Pull requests also get their own preview build, published to a per-PR
subdirectory (`pr-preview/pr-<number>/`) on the `gh-pages` branch
(`.github/workflows/pr-preview.yml`) without touching the production build.
The workflow comments on the PR with a link to the preview, and the preview
is removed automatically when the PR closes. All gh-pages publishing is
batched by a debounced publisher so Pages builds can finish (one push per
quiet period; pages typically go live 15-45 min after their job) — see
[docs/gh-pages-publishing.md](docs/gh-pages-publishing.md).

## App flow

Screen flow (Splash -> Game Mode -> Map Select / Builder -> Gameplay, plus the in-game Room screen), declared in
`flow/app_flow.yaml`. The build regenerates `flow/app_flow.mmd` from it; paste
that file's contents below if the flow changes.

```mermaid
%%{init: {"flowchart": {"htmlLabels": false}, "themeVariables": {"fontFamily": "Arial, sans-serif"}}}%%
flowchart TD
    splash("  Splash  ")
    game_mode("  Game Mode  ")
    map_select("  Map Select  ")
    builder("  Builder  ")
    builder_edit("  Builder Editor  ")
    room("  Room  ")
    gameplay("  Gameplay  ")
    splash -->|new_game| game_mode
    game_mode -->|select_regular| map_select
    game_mode -->|select_ctf| map_select
    game_mode -->|select_builder| builder
    game_mode -->|select_online| room
    game_mode -->|back| splash
    map_select -->|select_urban| gameplay
    map_select -->|select_hills| gameplay
    map_select -->|select_oil_rig| gameplay
    map_select -->|back| game_mode
    builder -->|open_builder_scene| builder_edit
    builder -->|exit_builder| game_mode
    builder_edit -->|start_builder_game| gameplay
    builder_edit -->|back_to_builder| builder
    gameplay -->|back_to_builder| builder
    room -->|create_room| gameplay
    room -->|create_ai_room| gameplay
    room -->|join_room| gameplay
    room -->|back| game_mode
```

## Controls

- **Left click** one of your own figures (in your own viewport) to select
  it, then choose **Move**, **Shoot**, **Throw**, or **Pass** from the
  action menu.
  - Move: click a destination on the ground; the figure paths around
    obstacles via its navmesh. A move can only reach as far as the figure
    can run within one round's fixed execution window.
  - Shoot: click an enemy figure. Once the round executes, the shot fires
    the first instant the target is within your figure's forward-facing FOV
    cone with a clear line of sight -- including mid-round, if the target
    only walks into view while the round plays out. If that never happens
    before everything stops moving, the shot expires as a miss.
  - Throw: click a surface point to place the landing mark (past 25 units
    the aim stops at the farthest reachable point that way, e.g. on a
    rooftop); the predicted flight (arc, bounces off geometry), a small ball
    at the blast point and the blast radius preview, then confirm with
    **Throw**. **Shift+scroll** (mouse wheel or trackpad; or drag the
    **Blast** slider) to slide the blast point back along the arc for an
    airburst. Plain scroll still moves the camera while aiming. Needs a grenade in the
    figure's supply (2 each; committing the throw spends one). When the
    round executes the grenade flies the previewed arc and detonates on its
    fuse (2 s unless shortened). A throw chained late in the turn may go
    off after the 5 s mark: that part of the preview is dotted, and the
    grenade hangs in the air through planning and blasts next round. Every figure whose torso is inside the 4-unit blast radius
    dies unless cover blocks the line from the blast centre (the friendly
    fire setting applies). Walls and terrain are untouched. Enemy grenades
    are fogged like figures: visible only while inside your squad's FOV;
    the explosion itself is shown to everyone.
  - **Then...** (issue #399): with an action planned, chain another one
    after it in the same turn. A turn's actions play back to back within a
    5 s budget (move = distance / run speed, peek 3 s, shot = one weapon
    interval each). A peek or burst may run past 5 s: the figure freezes
    mid-action at the 5 s mark, holds that pose (exposed, if mid-peek)
    through planning, and finishes first thing next round, which shortens
    that turn's budget by the same amount. Each squad card shows that figure's
    turn budget bar. See
    [docs/multi-action-turns.md](docs/multi-action-turns.md).
- **Right-click drag** to orbit the camera; **scroll** to zoom. Either side
  can freely look around its own viewport at any time.
- **Esc** cancels the current action/selection.
- The action menu over the selected figure and the squad cards use icons
  (name on hover): four-way arrows = Move, reticle = Shoot, eye beside a
  wall = Peek L / Peek R / Peek over, no-entry sign = Pass, check = Done,
  closed reticle = Fire, cross = Cancel.
- The **squad panel** (bottom-left, issue #425) shows a fixed-size profile
  card per figure of your own squad: HP bar on top, a wireframe bust
  rendered from the figure's own model, the squad number top-left, a weapon
  glyph bottom-right and a row of order icons (Move / Shoot / Peek / Pass)
  along the bottom. Its title tags the phase (`PLANNING` / `LIVE` /
  `STANDBY`). The order row is live only while planning; while a round
  executes or a replay is showing (and on dead figures' cards) it stays
  visible but greyed out, so cards never change size. Clicking a card focuses the camera on the figure (the
  double-click treatment) and selects it for planning; hovering a card puts
  a tracker box on the figure. Under the order icons each card has three
  tappable [Reactions](#reactions) toggles -- Shoot on sight, Return fire,
  Take cover (lit = on) -- editable for a living figure whenever planning is
  open. Dead figures' cards grey out, but clicking
  one still focuses the corpse. The title bar collapses the panel (handy on
  small/touch screens). Jev-driven squads and spectators get no panel.

Rounds are simultaneous (WEGO): both teams plan every living figure
concurrently -- each viewport only accepts clicks for its own squad -- and a
single **Commit Round** then executes both sides' plans together, moves
animating concurrently and shots resolving continuously against live
FOV/line-of-sight. Two figures shooting each other in the same instant both
go down (wiping out both squads at once is a draw). Play continues round by
round until a team is eliminated.
