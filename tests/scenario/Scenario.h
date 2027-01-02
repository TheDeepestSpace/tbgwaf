#pragma once

// YAML gameplay scenarios: a map + starting units + a scripted sequence of
// player-equivalent actions and state assertions, all driven through the
// same GameLogic click/choose API a real player uses (ClickUnit/ChooseMove/
// ChooseShoot/ChoosePass/ClickGround), so a scenario exercises exactly the
// same code path as the interactive game. No rendering: assertions only see
// game *state* (positions, alive/dead, FOV visibility, round number, winner).
//
// Actions only ever plan a figure's move/shoot/pass. Both teams plan the
// same WEGO round concurrently, so a script interleaves actors from either
// side freely; nothing executes until the script's own explicit
// `action: commit` step, which mirrors clicking "Commit Round" and plays
// out every figure's plan on both teams simultaneously.
//
// Optional top-level `flag: {position: [x, z] | [x, y, z], win_on_grab: bool}`
// enables the neutral flag objective (position defaults to the map center or
// the nearest free spot; win_on_grab defaults to true, false just carries/
// drops it and play goes on). `round_limit: N` ends the match as a draw after
// N rounds with no winner.
//
// `map.half_extent` sizes the ground square; units must start inside it.
// `map.demo_scene: <id>` uses a registered demo scene (issue #240) instead
// of an authored/generated map; its figures are the scene's unless `units`
// is given.
//
// See tests/scenarios/*.yaml for the file format by example, and
// tests/scenario_tests.cpp for how these are run in CI. CI also requires
// every scenario to render a review-page Script breakdown: check locally with
// `python3 scripts/generate_scenario_review_page.py --check-breakdowns`
// (quote flow-mapping strings containing ", ").

#include <functional>
#include <optional>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "game/Scene.h"
#include "game/Types.h"
#include "net/Json.h"

namespace tactics {
class GameLogic;
class TurnTimeline;
class TimelinePlayback;
}

namespace tactics::scenario {

struct ScenarioAction {
  // Timeline* kinds (issue #143) drive the match's TurnTimeline replay the
  // way the HUD strip does: `timeline_seek` (field `tick`) snaps the replay
  // to a tick (0 = Start, 1 = T1, ...; the newest tick returns to the live
  // view), `timeline_play` starts/resumes playback and advances it by
  // `seconds` of replay time, `timeline_pause` pauses it. While the replay
  // is active, subsequent `assert` steps check the *replayed* state.
  // Aim (issue #129) is the tap-to-place half of a free-aim shot: it enters
  // shoot-target mode and places the "+" aim marker without confirming, so
  // the step ends mid-aim (for visual captures of the aiming UI). A
  // following `shoot` step by the same actor confirms it (the Fire button).
  // Throw (grenades) plans a throw at `at`: select + Throw, place the
  // landing mark, confirm. `expect_noop` (reusing expectNoop) asserts the
  // throw is rejected -- no grenades -- and leaves no plan (an `at` beyond
  // kThrowRange is clamped back into range, issue #513). `fuse` (seconds)
  // sets an airburst fuse before confirming. `aim_throw` (throwAimOnly) is
  // its tap-to-place half, like `aim` for shots: it stops mid-aim, mark
  // placed and fuse set but unconfirmed (for captures of the aiming UI); a
  // following `throw` step by the same actor continues and confirms it.
  // BeginMove opens move planning (select + Move) and deliberately stops
  // there, leaving the movement frontier up for the visual runner's
  // post-action capture; no destination is clicked and no plan is recorded.
  // Bomb (issue #350) is the debug-bomb flow: place it at `destination`
  // (field `bombRadius`), then either detonate immediately or -- with
  // `bombAt` set -- arm it to go off that many seconds into the next
  // committed round, exactly like the debug panel / server control taps.
  enum class Kind {
    Move, BeginMove, Shoot, Aim, Pass, Throw, Peek, Cancel, Commit, Focus, NewGame,
    TimelineSeek, TimelinePlay, TimelinePause, Wait, Bomb, Camera,
  };

  int actor = -1;  // Unused (and not required in YAML) for Commit/NewGame/Timeline*.
  Kind kind = Kind::Pass;
  glm::vec3 destination{0.0f};  // Move only: the last leg's end.
  // Move only, mutually exclusive with `destination`: a camera-style ray
  // (`ray_from`/`ray_dir`) resolved through GameLogic::ResolveMoveRay
  // exactly like a real move hover/click, so the clicked destination is the
  // surface the frontier-aware selector lands on (a floor the mover cannot
  // reach this leg, sitting between the camera and the frontier, is
  // skipped). A ray that hits no walkable surface fails the step unless
  // `expect_unreachable` is set.
  std::optional<glm::vec3> moveRayFrom;
  std::optional<glm::vec3> moveRayDir;
  std::vector<glm::vec3> waypoints;  // Move only: earlier leg ends, clicked in
                                      // order before `destination` (multi-leg
                                      // plan, one leg executes per round).
  std::optional<float> finalFacingDegrees;  // Move only: re-aims the planned
                                             // wireframe before commit.
  std::optional<float> finalPitchDegrees;   // Move only: up/down look at an
                                             // attack position (issue #370);
                                             // level anywhere else.
  bool expectUnreachable = false;           // Move only: `destination` must be
                                             // rejected (no walk or zipline
                                             // plan fits the budget); nothing
                                             // is planned. Waypoints are
                                             // clicked first as usual.
  int target = -1;              // Shoot only: locked-on figure target.
  bool expectNoop = false;      // Shoot/Throw only: the click is expected not to
                                 // resolve (e.g. target outside the
                                 // shooter's team FOV) and not record a plan.
  int timelineTick = 0;         // TimelineSeek only.
  float playSeconds = 0.0f;     // TimelinePlay/Wait: time to advance.
  std::optional<float> playSpeed;  // TimelinePlay: 1 or 0.5 (sets half-speed toggle).
  // Shoot/Aim free-aim forms (issue #129), mutually exclusive with `target`:
  // either the already-resolved world aim point (`at`, the protocol form --
  // deliberate blind fire at any point), or a camera-style ray
  // (`aim_from`/`aim_dir`) run through GameLogic::ResolveAimRay exactly like
  // a real click, so unit-under-cursor/surface precedence is what the
  // player would get; a ray with no aimable surface places nothing.
  std::optional<glm::vec3> shootAt;
  std::optional<float> throwFuse;  // Throw only: airburst fuse (issue #513).
  bool throwAimOnly = false;       // Throw only: the `aim_throw` form.
  std::optional<glm::vec3> aimRayFrom;
  std::optional<glm::vec3> aimRayDir;
  // Shoot/Aim only (issue #138): burst size dialed in on the shot-level bar
  // before the target click / Fire press. Routed through
  // GameLogic::SetPlannedShotCount, so it clamps exactly like the UI
  // (never below 1, never past the weapon's magazine/round-window cap).
  // Absent means "bar untouched": the plan keeps whatever level is dialed in
  // (1 unless an earlier step of the same aim set it).
  std::optional<int> shots;
  // Peek only (issue #291): the open corner side to step around,
  // 0 = left / 1 = right of the figure facing its cover wall. With
  // `expect_noop`, the peek must be refused (not a tactical tile, or that
  // corner is closed) and nothing planned.
  int peekSide = 0;
  float bombRadius = 3.5f;         // Bomb only: blast radius.
  float bombImpulse = 1.0f;        // Bomb only: debris launch-velocity scale.
  std::optional<float> bombAt;     // Bomb only: arm for this round time.
  // Move/Shoot/Peek/Pass (issue #399): `then: true` presses "Then..." on the
  // actor's action menu first, so the step's action is appended after the
  // figure's current plan (a multi-action turn) instead of replacing it.
  // With `expect_noop`, a refused "Then..." (nothing to append to, or the
  // chain already fills the 5 s budget) is the expected outcome.
  bool then = false;
  // Camera only (PR #436 review): moves a pane's view mid-script, the way
  // a player orbits/pans/zooms, so a capture can pin what the new view
  // shows (e.g. a building fading see-through once it hides a figure).
  // Fields mean what the top-level `camera:` section's do (baseline-relative:
  // orbit target, yaw/pitch deltas from the default view, zoom delta);
  // absent ones keep the pane's current value. `team` limits it to one
  // pane (default both). No effect on game state.
  std::optional<glm::vec2> cameraTarget;
  std::optional<float> cameraZoom;
  std::optional<float> cameraYawDegrees;
  std::optional<float> cameraPitchDegrees;
  std::optional<Team> cameraTeam;
};

// Every field is optional; only the ones present in the YAML step are
// checked. `unit`-scoped fields (alive/position/visibleTo) require `unit` to
// also be set.
struct ScenarioAssertion {
  std::optional<int> unit;
  std::optional<bool> alive;
  std::optional<int> grenades;  // Paired with `unit`: remaining grenade supply.
  // Paired with `unit` (issue #492): the figure fired (true) / did not fire
  // (false) at least one bullet in the current/last round -- any tracer it
  // left (planned shot or reaction). Tracers clear when a round commits.
  std::optional<bool> fired;
  // Paired with `unit` (issue #492): the figure stands (true) / does not
  // stand (false) on a cover tile (ClassifyCover) -- e.g. after a take-cover
  // dive.
  std::optional<bool> onCover;
  // Paired with `unit`: an enemy bullet of the current/last round did (true)
  // / did not (false) near-miss the figure -- pass or land within
  // constants::kReactionNearMissRadius of its body (Tracer::nearMissIds),
  // the reactions "fired at" trigger.
  std::optional<bool> nearMissed;
  // Paired with `unit`: the figure did (true) / did not (false) fire a
  // bullet while running its take-cover dive this round
  // (GameLogic::FiredWhileDivingThisRound) -- Return fire + Take cover fire
  // back while running.
  std::optional<bool> firedWhileDiving;
  // Paired with `unit`: the spooked indicators the figure showed this round
  // (GameLogic::SpookedThisRound), exactly: `spooked: [return_fire,
  // take_cover]`, `[take_cover]`, ... `[]` = never spooked. Stored as
  // Unit::kSpooked* bits.
  std::optional<int> spooked;
  std::optional<glm::vec3> position;
  std::optional<std::string> coverPose;  // Paired with `unit`: none | stand (back to tall cover) | crouch.
  std::optional<float> facingDegrees;  // Paired with `unit`; degrees, atan2(dz, dx).
  // Paired with `unit`: the figure has (true) / lacks (false) a plan for the
  // round -- e.g. false once a collapse invalidated its queued route.
  std::optional<bool> planned;
  // Paired with `unit` (issue #470): the figure's remaining move plan, as
  // its leg ends in order (the leg armed for this round first, then one per
  // later round). The route must also be anchored where the figure stands:
  // the armed leg starts at its position and every later leg where the one
  // before ends -- no leg left over from an earlier round. `[]` = no move
  // planned. The networked runner checks it on the owning client's mirror
  // and against the server's plan.
  std::optional<std::vector<glm::vec3>> planLegs;
  // Paired with `unit` (issue #530): `plan_through_gap: [[x0, z0], [x1, z1]]`,
  // a gap in a wall face (a doorway's jambs). The figure's planned move
  // crosses the line through the two points at least once, and only between
  // them -- a route that cuts through the wall beside the gap fails.
  std::optional<std::pair<glm::vec2, glm::vec2>> planThroughGap;
  float tolerance = 0.05f;

  std::optional<Team> visibleToTeam;  // Paired with `visible`.
  std::optional<bool> visible;

  bool checkWinner = false;
  std::optional<Team> expectedWinner;  // nullopt means "no winner yet".
  // Grenades in flight right now (issue #513: one still airborne at the 5 s
  // mark carries over into the next round).
  std::optional<int> grenadesInFlight;

  // Sighting memory: `remembered_by` team has (remembered=true) or has no
  // (false) remembered trail of `unit`; `ghost_alpha` is the oldest
  // sample's current opacity (GameLogic::GhostAlpha), within `tolerance`.
  std::optional<Team> rememberedByTeam;
  std::optional<bool> remembered;
  std::optional<float> ghostAlpha;

  std::optional<int> round;

  // Number of ticks on the match's turn timeline (game start + one per
  // completed round; a new game resets it to 1). Issue #143.
  std::optional<int> timelineTicks;
  // Neutral flag (CTF part 1). `flag_carrier`: id of the carrying figure, or
  // -1 when nobody carries it. `flag_state`: "rest" (never picked up),
  // "carried" or "dropped". `flag_position`: where it is now (the carrier's
  // feet while carried), within `tolerance`. `flag_visible_to`: the team's
  // fog-of-war view includes the flag.
  std::optional<int> flagCarrier;
  std::optional<std::string> flagState;
  std::optional<glm::vec3> flagPosition;
  std::optional<Team> flagVisibleTo;

  // Multi-action turns (issue #399), paired with `unit`:
  //   chain_actions: actions planned this turn (planPrefix + plan).
  //   carry_seconds: seconds of last round's frozen remainder (within tolerance).
  //   budget_used: seconds of the 5 s budget the chain uses, carry included
  //     (may exceed 5 when the chain overruns).
  //   move_range: how far a move planned now could reach (remaining budget x
  //     run speed), within tolerance.
  //   carry_type: move | peek | shoot -- the frozen action (first carried one).
  //   peeking: the figure is leaned out of a peek right now.
  //   needs_plan: the figure still has to be planned before Commit Round.
  std::optional<int> chainActions;
  std::optional<float> carrySeconds;
  std::optional<float> budgetUsed;
  std::optional<float> moveRange;
  std::optional<std::string> carryType;
  std::optional<bool> peeking;
  std::optional<bool> needsPlan;
  // Not unit-scoped: whether Commit Round is available.
  std::optional<bool> canCommit;
  // Destruction at the round map's edge (issue #398). `solid_at` + `solid`:
  // the point lies (true) / does not lie (false) inside a live, drawn
  // obstacle -- a building's still-standing wall or solid, honouring a
  // fractured piece's torn profile. `debris_inside_circle: true`: every
  // rubble obstacle and litter chunk lies on the playable disc
  // (Scene::mapRadius, within `tolerance`) -- no shard got past the circle.
  std::optional<glm::vec3> solidAt;
  std::optional<bool> solid;
  bool debrisInsideCircle = false;
  // `no_floating: true`: once everything settles, the structural solve finds
  // nothing left to bring down (SolveSupport returns no cluster) and no live
  // massing detail hangs in the air with its whole footing gone. Guards
  // against a collapse leaving pieces the support model says should fall
  // (issue #445: the top of a tower floating above its own rubble).
  bool noFloating = false;
  // `no_orphan_openings: true` (issue #437): every live window/door frame and
  // awning has standing wall material against it -- nothing hangs in air.
  bool noOrphanOpenings = false;
  // Paired with `unit`, `ragdoll_clear_of_rails: true` (issue #522): the
  // downed figure's drawn body (head, torso, limbs) stays out of every live
  // deck rail / roof parapet in every frame of its ragdoll fall, within
  // `tolerance` (deepest sample, metres). Colliders are set from the scene the
  // same way the renderer sets them.
  bool ragdollClearOfRails = false;
};

struct ScenarioStep {
  std::optional<ScenarioAction> action;
  std::optional<ScenarioAssertion> assertion;
};

struct Scenario {
  std::string name;
  // Optional `tags: [destruction, collapse]`: free-form labels the scenario
  // review page groups by. Not interpreted by the runners.
  std::vector<std::string> tags;
  std::string sourcePath;
  Scene scene;
  net::Json sceneSpec;  // Declarative form of `scene` (see net/SceneSpec.h).
  // Per-figure standing reactions (issue #492). Every figure is passive
  // (all three toggles off) unless the YAML's `reactions:` block says
  // otherwise:
  //   reactions:
  //     blue: {shoot_on_sight: true}            # every blue figure
  //     2: {return_fire: true, take_cover: true}  # figure 2 (starts from its
  //                                              # team's entry)
  // Unlisted toggles are off. Apply with ApplyScenarioReactions.
  Reactions teamReactions[2] = {Reactions::Passive(), Reactions::Passive()};  // Indexed by Team.
  std::map<int, Reactions> unitReactions;  // Figure id -> its own entry.
  // `friendly_fire: false` flips the single config flag that makes
  // same-team figures transparent to free-aim ballistic traces.
  bool friendlyFire = true;
  // `figure_overlap: false` turns off plan-time rejection of paths that make
  // figures overlap (issue #267) for scenarios that deliberately race figures
  // onto one spot or share a zipline.
  bool rejectFigureOverlap = true;
  // `lenient: true` (beta-tester fuzzer repros, issue #458): an action step
  // the game refuses (unreachable move, invalid target, commit with figures
  // unplanned, ...) is not a scenario failure -- the runner backs the
  // player out to selection (RecoverToSelection) and carries on, the way a
  // player shrugs off a rejected click. Assertions still fail as usual.
  bool lenient = false;
  // `shot_rolls: [0.1, 0.9, ...]`: pins the shot RNG for deterministic
  // outcomes -- rolls are consumed in resolution order and the list repeats
  // when exhausted. Empty keeps the default seeded RNG.
  std::vector<float> shotRolls;
  std::vector<ScenarioStep> steps;
  // Optional visual-runner camera adjustments (both panes), applied after
  // the initial view is fitted to the map: orbit target on the ground plane,
  // zoom delta (positive = further out), and orbit deltas in degrees from
  // the default view (pitch is clamped to the app's orbit limits).
  std::optional<glm::vec2> cameraTarget;
  float cameraZoom = 0.0f;
  float cameraYawDegrees = 0.0f;
  float cameraPitchDegrees = 0.0f;
  // Optional visual-runner render settings (`render:` section). Ignored by
  // the logic-only runner.
  //   fov_overlay: "cpu" (default) | "shadow_map" -- issue #110 prototype.
  //   fov_probe_height: shadow_map only; see SceneRenderer::SetFovProbeHeight.
  //   thermal: true (default) | false -- AO view.
  //   thermal_black_hot: true (default) | false -- white-hot when false.
  //   npr: false (default) | true -- screen-space ink outlines on top of the
  //     AO view (RenderDebugOptions::npr), including the see-through pass's
  //     outlines of faded buildings and their window edges.
  //   ao_preset: "off" | "mobile" | "desktop" | "ultra" -- voxel AO quality
  //     preset (issue #447; gfx::ApplyAoQualityPreset), which also applies
  //     that tier's soft-lighting look (PR #448 follow-up;
  //     gfx::ApplyLightingPreset). Empty (default) keeps the pre-#447
  //     SSAO-only look all existing goldens pin.
  //   ao_mode: "ssao" | "voxel" | "hybrid" -- which AO terms stay on, applied
  //     after ao_preset (the screenshot matrix: SSAO only / voxel only /
  //     both). Empty keeps the preset's own flags.
  //   diorama: true -- add tilt-shift blur and vignette to the selected view.
  //   squad_panel: false (default) | true -- draw each pane's squad profile
  //     cards panel (issue #425). Off by default so pre-panel goldens stay
  //     unchanged (the decorative-trees treatment). The visual runner
  //     records the panel apart from the scene: each pane's view golden /
  //     video has no panel over it, and the panel gets its own panels-only
  //     turn_NN_<team>_panels.png / <team>_panels.webm, shown under the view
  //     on the review page.
  //   squad_panel_collapsed: false (default) | true -- pin the panel
  //     collapsed (the mobile space-saver state).
  //   squad_hover_unit: <id> -- pin that own-team figure's card hovered, so
  //     goldens show the tracker box around the figure (the headless
  //     runner has no real mouse).
  //   near_miss_spheres: false (default) | true -- the debug near-miss
  //     sphere (RenderDebugOptions::nearMissSpheres): flash the 2 m
  //     reactions trigger volume around a figure a bullet passes through.
  enum class FovOverlay { Cpu, ShadowMap };
  FovOverlay fovOverlay = FovOverlay::Cpu;
  float fovProbeHeight = 0.0f;
  bool thermal = true;
  bool thermalBlackHot = true;
  bool npr = false;
  bool diorama = false;
  std::string aoPreset;
  std::string aoMode;
  bool squadPanel = false;
  bool squadPanelCollapsed = false;
  std::optional<int> squadHoverUnit;
  bool nearMissSpheres = false;
};

// Throws std::runtime_error with a descriptive message on malformed YAML.
Scenario LoadScenarioFromFile(const std::string& path);

// The scenario's reactions for figure `unitId` of `team` (see
// Scenario::teamReactions / unitReactions).
Reactions ScenarioReactionsFor(const Scenario& scenario, int unitId, Team team);
// Sets every figure of `game` (or only `team`'s, when given) to its
// scenario reactions through GameLogic::SetReactions, the recorded input a
// player's card toggle makes.
void ApplyScenarioReactions(const Scenario& scenario, GameLogic* game,
                            std::optional<Team> team = std::nullopt);

struct ScenarioResult {
  bool Passed() const { return failures.empty(); }
  std::vector<std::string> failures;
};

// Optional observation points for the expensive/visual run mode (issue #14
// stage 2/3). The default-constructed value reproduces the cheap/logic-only
// mode exactly: move animations are fast-forwarded in a single Update()
// call and no callbacks fire.
struct PlaybackHooks {
  // When > 0, move animations are advanced in fixed ticks of this many
  // seconds (with onFrame fired after each tick) instead of being
  // fast-forwarded, so a frame-by-frame capture sees the actual motion.
  float tickSeconds = 0.0f;

  // Extra onFrame calls emitted while the state is at rest: once at the
  // initial state and once after each completed action, so captured video
  // holds on each turn's outcome instead of cutting instantly.
  int holdFramesAfterAction = 0;

  // Fired for every playback frame (initial holds, each move tick, and
  // post-action holds). The game state is mid-scenario; do not mutate it.
  std::function<void(const GameLogic&)> onFrame;

  // Fired after every simulation tick of an executing round (fast-forward
  // and visual mode alike). RunScenario chains the follower's snapshot sync
  // onto it, so the follower mirrors the round as it unfolds -- the way a
  // networked pane streams state -- and builds sighting memory from
  // transient mid-round exposure (e.g. a peek, issue #291), not just from
  // each round's end state.
  std::function<void(const GameLogic&)> onExecutedTick;

  // Fired just before each scripted click is applied (unit selection, move
  // destination, shoot target) by `team`'s player, with the world-space point the equivalent
  // real mouse click would land on (unit head for figures, the ground point
  // for destinations). Lets a renderer show the cursor landing before the
  // state changes. The game state is the pre-click state; do not mutate it.
  std::function<void(const GameLogic&, Team team, const glm::vec3& worldPoint)> onClick;

  // Fired just before a scripted press of a HUD action-menu button ("Move",
  // "Shoot", "Pass", "Cancel") by `team`'s player, after the actor has been
  // selected. The game state is the pre-press state (so the menu the player
  // would be clicking is actually visible); do not mutate it. `button` is
  // the button's on-screen label.
  std::function<void(const GameLogic&, Team team, const char* button)> onMenuClick;

  // Fired holdFramesAfterAction times (min 1) for each Move step, right after
  // ChooseMove() while the game is in AwaitingMoveDestination, so a capture
  // can show the mover's movement frontier. Team is the mover's. Only
  // consumers that record video need set it; screenshots are unaffected.
  std::function<void(const GameLogic&, Team)> onMoveFrontier;

  // Fired once at the initial state (completedActions == 0) and once after
  // each action step resolves (completedActions == 1, 2, ...). Assert-only
  // steps do not fire it: a "turn" for capture purposes is one executed
  // action.
  std::function<void(const GameLogic&, int completedActions)> onActionComplete;

  // Fired for a `focus` step (a double-click on a figure) right after the
  // figure is selected. The visual runner eases the owning pane's camera
  // over the figure's movement frontier here, emitting its own frames.
  std::function<void(const GameLogic&, int unitId, Team team)> onFocus;

  // Fired for a `camera` step (see ScenarioAction::cameraTarget). The visual
  // runner glides the pane camera(s) to the new view, emitting its own
  // frames in video mode.
  std::function<void(const GameLogic&, const ScenarioAction&)> onCamera;

  // Fired once before the first step with the turn-timeline recorder and
  // replay controller that drive the scenario's `timeline_*` steps (both
  // outlive the RunScenario call). Lets the visual runner draw the HUD
  // timeline strip for scenarios that script it. When a replay is active,
  // the GameLogic passed to onFrame/onActionComplete is the *replayed*
  // state, exactly what the app would render.
  std::function<void(const TurnTimeline&, const TimelinePlayback&)> onTimeline;
  // Hands over the live game (outlives RunScenario) so a renderer can key
  // full-information reveal on the *live* match being over, not on the
  // replayed frame it is drawing (issue #284).
  std::function<void(const GameLogic&)> onLiveGame;
};

// Runs `scenario` against a fresh GameLogic instance built from its scene,
// executing each step's action or checking its assertion in order.
ScenarioResult RunScenario(const Scenario& scenario, const PlaybackHooks& hooks);
ScenarioResult RunScenario(const Scenario& scenario);

// Building blocks for other runners (the networked one): apply one scripted
// plan action (Move/Shoot/Pass/Cancel/Focus; also Commit/NewGame locally) to
// a single GameLogic through its click/choose API, and check one assertion
// against a GameLogic's state. Failures are appended to `result`. `hooks`
// gives the caller the same presentation callbacks as RunScenario (click
// markers, menu presses, movement-frontier holds), so a video filmed through
// the networked rig shows the identical planning flow a real player drives.
bool ExecuteAction(GameLogic& game, const Scene& scene, const ScenarioAction& action,
                   int stepIndex, ScenarioResult* result, const PlaybackHooks& hooks = {});
void CheckAssertion(const GameLogic& game, const ScenarioAssertion& assertion, int stepIndex,
                    ScenarioResult* result);

// Cancels out of any half-finished planning flow (move frontier, aiming,
// throw placement, action menu) back to AwaitingSelection, the way a player
// backs out of a rejected click. Bounded; leaves other modes alone. Used by
// `lenient` scenarios after a refused action step.
void RecoverToSelection(GameLogic& game);

}  // namespace tactics::scenario
