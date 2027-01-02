#pragma once

#include <cstdint>
#include <functional>
#include <optional>
#include <random>
#include <string>
#include <utility>
#include <map>
#include <vector>

#include <glm/glm.hpp>

#include "game/Cover.h"
#include "game/Destruction.h"
#include "game/NavMesh.h"
#include "game/Scene.h"
#include "game/Throw.h"
#include "game/Types.h"
#include "game/WorldChange.h"
#include "game/Unit.h"
#include "game/Visibility.h"

namespace tactics {

class GameLogic;

// Demo-scene repro logs (issue #240): every player-equivalent input that
// reaches GameLogic's public API is described by one of these so an attached
// InputRecorder can serialize it and a replayer can feed it back through
// the very same calls. Fields are meaningful per `op` (see
// game/ReproLog.h for the on-disk form).
struct InputEvent {
  enum class Op {
    Reset,            // Reset(scene): the scene is the demo scene itself.
    Update,           // Update(dt): `value` = dt seconds.
    ClickUnit,        // unit, team
    ClickGround,      // point, team
    FinishMovePlan,
    ChooseMove,
    ChooseShoot,
    ChoosePass,
    ChooseThrow,
    ClickThrowRay,    // point = origin, direction, team
    PlaceThrowPoint,  // point, team
    ConfirmThrow,     // team
    SetThrowFuse,     // value = airburst fuse seconds (0 = full fuse), team (issue #513)
    ChoosePeek,       // count = corner side (0 left, 1 right)
    ChooseThen,       // Append the next action after the selected figure's plan (issue #399).
    CancelAction,
    SetMoveFacing,    // unit, value = yaw, team
    SetMovePitch,     // unit, value = pitch, team (issue #370)
    ClickAimRay,      // point = origin, direction, team
    PlaceAimPoint,    // point, team
    ConfirmAim,       // team
    SetShotCount,     // count, team
    SetPlaybook,      // team, playbook
    SetFriendlyFire,  // flag
    CommitRound,
    ClearAllPlans,
    ImportTeamPlans,  // team, text = serialized snapshot
    ImportState,      // text = serialized snapshot
  };
  Op op = Op::Update;
  int unit = -1;
  Team team = Team::Blue;
  glm::vec3 point{0.0f};
  glm::vec3 direction{0.0f};
  float value = 0.0f;
  int count = 0;
  bool flag = false;
  SquadPlaybook playbook;
  std::string text;
};

// Observer of GameLogic inputs (issue #240). Attached with
// GameLogic::SetInputRecorder; never copied along with the game (a timeline
// replay instance or a planner's scratch copy must not record).
class InputRecorder {
 public:
  virtual ~InputRecorder() = default;
  // Fired after the input has been applied, with the post-input state.
  // Nested public calls (ClickAimRay -> PlaceAimPoint) report only the
  // outermost one.
  virtual void OnInput(const GameLogic& game, const InputEvent& event) = 0;
  // Free-form simulation log line (a shot fired, a figure knocked down, a
  // round finished), emitted while an input is being applied.
  virtual void OnLog(const GameLogic& game, const std::string& message) = 0;
  // False: ImportState / ImportTeamPlans events arrive without their
  // snapshot text (serializing it every frame is costly; a recorder that
  // skips those ops should say so).
  virtual bool WantsSnapshots() const { return true; }
};

enum class InputMode {
  AwaitingSelection,      // Waiting for a click on one of either team's living figures.
  ActionMenu,             // A figure is selected; waiting for Move/Shoot/Pass to plan its action.
  AwaitingMoveDestination,  // Waiting for a ground click to plan a move to.
  AwaitingShootTarget,    // Waiting for a click on an enemy figure to plan a shot at.
  AwaitingThrowTarget,    // Waiting for an aim point (within throw range) to plan a grenade throw at.
  Executing,              // A committed round is playing out; planning input is inert.
  GameOver,
};

// Returns the winning team if exactly one side has living units, or
// std::nullopt if neither side has won outright (both sides have survivors,
// or -- a genuine possibility under simultaneous execution -- both sides
// were wiped out in the same round, which GameLogic treats as a draw).
std::optional<Team> CheckWinner(const std::vector<Unit>& units);

// Serializable dynamic match state (everything that changes after Reset()
// on a fixed scene), used by two-canvas web play: each canvas runs its own
// GameLogic instance for one team. The instance for Blue is the simulator
// (it alone commits and executes rounds); the Red instance mirrors its
// snapshots instead of re-simulating so float divergence can't desync the
// two. During planning each side only ships its own team's plans.
// One fired bullet's path, shown for the turn it was fired in and faded out
// after the turn ends (see GameLogic::GhostAlpha). `at` is when it was fired,
// in seconds into the turn's execution.
struct Tracer {
  Team team = Team::Blue;
  glm::vec3 from{0.0f};
  glm::vec3 to{0.0f};
  float at = 0.0f;
  // Seconds since the bullet was fired (only ticks while the game updates);
  // the renderer flashes fresh tracers so each shot of a burst reads on its own.
  float age = 0.0f;
};

// One grenade detonation of the current/last round (issue #349). Kept like
// tracers: cleared when the next round starts executing, mirrored in
// snapshots so followers and replays show the same blasts.
struct Explosion {
  Team team = Team::Blue;    // The thrower's team.
  glm::vec3 position{0.0f};  // Blast centre (where the grenade sat).
  float radius = constants::kGrenadeBlastRadius;
  float at = 0.0f;           // Seconds into the round's execution (the fixed fuse).
  uint32_t seed = 0;         // Deterministic visual-effect seed (round, thrower).
  // Seconds since detonation (only ticks while the game updates); drives the
  // flash/ring visual, which fades out within kExplosionVisualSeconds.
  float age = 0.0f;
};

// Neutral flag objective state (see FlagConfig). Three states: at rest
// (carrierId < 0, dropElapsed < 0), carried (carrierId >= 0; the figure's
// position is the flag's), or dropped (carrierId < 0, dropElapsed >= 0: it
// was just let fall where the carrier died and plays a short settle beat).
// A dropped flag is picked up by any figure passing it, exactly like one at rest.
struct FlagState {
  bool enabled = false;
  glm::vec3 position{0.0f};  // Where it lies; trails the carrier while carried.
  int carrierId = -1;
  float dropElapsed = -1.0f;  // Seconds since dropped (<0 = never dropped / at rest).
};

struct GameSnapshot {
  struct UnitState {
    int id = -1;
    glm::vec3 position{0.0f};
    float facingYaw = 0.0f;
    bool alive = true;
    PlannedActionType planType = PlannedActionType::None;
    int planShootTargetId = -1;
    bool planHasAimPoint = false;  // Free-aim shot plan (issue #129).
    glm::vec3 planAimPoint{0.0f};
    int planShots = 1;  // Burst size of a Shoot plan (issue #138).
    int planPeekSide = 0;  // Corner side of a Peek plan (issue #291).
    float planThrowFuse = 0.0f;  // Airburst fuse of a Throw plan (issue #513; 0 = full).
    std::vector<glm::vec3> planPath;
    std::vector<std::vector<glm::vec3>> planQueuedLegs;
    std::vector<PathRide> planRides;
    std::vector<std::vector<PathRide>> planQueuedLegRides;
    float planEndFacingYaw = 0.0f;
    float planEndFacingPitch = 0.0f;  // Up/down look at an attack destination (issue #370).
    float facingPitch = 0.0f;  // Up/down look held at an attack position (see Unit::facingPitch).
    float turnLag = 0.0f;  // Visual-only turn animation (see Unit::turnLag).
    glm::vec3 knockdownAxis{1.0f, 0.0f, 0.0f};
    float knockdownElapsed = -1.0f;
    std::vector<Unit::KnockdownImpact> knockdownImpacts;
    float knockdownDrop = 0.0f;
    glm::vec3 knockdownVelocity{0.0f};
    // Figure animation state (see Unit): a follower mirrors these rather
    // than re-simulating, so its panes play the same walk/shoot beats.
    float walkPhase = 0.0f;
    float walkBlend = 0.0f;
    float climbBlend = 0.0f;  // Stair-climb gait blend (issue #160).
    float idleElapsed = 0.0f;
    float shootElapsed = -1.0f;
    float shootAimYaw = 0.0f;
    TraversalState traversal;
    float rideTravel = -1.0f;  // Frozen at the hit for a downed rider.
    float rideLength = 0.0f;
    float rideSlope = 0.0f;
    float grabElapsed = -1.0f;  // Flag pickup reach beat (see Unit).
    float throwElapsed = -1.0f;  // Grenade throw beat (see Unit).
    // Peek beat (issue #291, reworked in PR #371), mirrored like the
    // walk/ride state so a follower computes the same lean offsets (which
    // are sim-visible: see Unit::PeekLeanOffset) and draws the same
    // twist/lean/return the simulator plays.
    float peekElapsed = -1.0f;
    float peekYaw = 0.0f;
    float peekLean = 0.0f;
    float peekLegYaw = 0.0f;
    float peekWallYaw = 0.0f;
    bool moving = false;  // Has an in-flight move in the executing round.
    // Grenade supply (issue #349). Serialized only while it differs from the
    // starting supply, so pre-grenade snapshots keep their text and hashes.
    int grenades = constants::kStartingGrenades;
    // Cover pose (issues #290/#292), mirrored so a follower replaying a
    // round from snapshots shows the crouch/lean the moment the simulator's
    // figure takes it (a follower skips Update() -- where the pose blends --
    // while Executing), instead of only once planning reopens.
    uint8_t coverKind = 0;
    uint8_t coverTileKind = 0;
    float coverYaw = 0.0f;
    float coverBlend = 0.0f;
    // Multi-action turns (issue #399): the rest of this turn's chain ahead
    // of `plan*` (see Unit::planPrefix) and last round's frozen remainder
    // (Unit::carry). Serialized as an optional trailer, so snapshots of
    // single-action matches keep their historical text.
    std::vector<PlannedAction> planPrefix;
    std::vector<PlannedAction> carry;
  };
  // One in-flight grenade right now (issue #349): enough for a mirroring
  // follower (or a timeline replay) to draw it; the flight itself lives only
  // on the simulating instance.
  struct Grenade {
    int thrower = -1;
    Team team = Team::Blue;
    glm::vec3 position{0.0f};
  };
  std::vector<UnitState> units;
  std::vector<Tracer> tracers;
  std::vector<Grenade> grenades;      // In-flight grenades of the executing round.
  std::vector<Explosion> explosions;  // This round's detonations.
  SquadPlaybook playbooks[2];  // Indexed by Team.
  InputMode mode = InputMode::AwaitingSelection;
  int roundNumber = 1;
  float executionElapsed = 0.0f;
  int winner = -1;  // -1 = none, else static_cast<int>(Team).
  FlagState flag;
  // The full world-change log since match start (see game/WorldChange.h).
  // Importing it brings the receiver's geometry in line with the sender's.
  std::vector<WorldChange> world;
};

// Text encoding of a snapshot (for the page-level message bus). Deserialize
// returns false on malformed input.
std::string SerializeSnapshot(const GameSnapshot& snapshot);
bool DeserializeSnapshot(const std::string& text, GameSnapshot* out);

// Owns the whole game state machine: scene, navmesh, round phases, and the
// click-driven plan-then-commit flow. Deliberately free of any SDL/GL/ImGui
// dependency so it can be driven and verified headlessly.
//
// WEGO round model: each round has two phases. During *planning*, both teams
// concurrently assign one plan (Move/Shoot/Pass) to each of their
// living figures -- nothing happens yet, and either team may revise its own
// figures' plans at any time (input calls carry the acting team, so a player
// can only ever plan their own side). Once every living figure on both teams
// has a plan, CommitRound() starts the *executing* phase: every planned move
// on both teams animates concurrently (bounded by each figure's MoveBudget()
// so it fits the round's fixed kRoundDuration window), and every planned
// shot re-checks the shooter's live FOV/LOS each tick, firing at the first
// instant it connects -- so a target that walks into a shooter's cone
// mid-round can be hit. All shots that connect in the same tick are judged
// against the same tick-start snapshot, so two figures shooting each other
// simultaneously both die. The round ends once nothing is left in flight,
// and the next round's planning begins.
// Shape of a shooter's hit-probability cone. Only one profile is wired up
// today (kDefaultShotProfile); the seam for per-role shapes (sniper: narrow,
// long, accurate; infantry: wide, short, forgiving) is that ShotHitChance
// takes its numbers from a profile rather than from the constants directly.
struct ShotProfile {
  float halfAngleDegrees;  // Hard cone edge; chance is 0 at and beyond it.
  float range;             // Falloff scale, not a cap: distance falloff is 0.5 here, never 0.
  float maxChance;         // Chance at point-blank on the centerline.
};
inline constexpr ShotProfile kDefaultShotProfile{constants::kShootHalfFovDegrees,
                                                 constants::kShootRange, 0.95f};

// Pure falloff function. Chance = maxChance * angleFalloff * rangeFalloff:
// cosine falloff on angle (1 on axis, 0 at the cone edge) times linear
// falloff on distance, 1/(1 + d/range): 1 point-blank, 0.5 at range, no hard cap.
// Returns 0 outside the cone.
// Opacity of the shot-cone overlay at `distance` from the gun tip: kConeStartAlpha
// at the tip, falling linearly to 0 at the profile's range (and 0 beyond).
float ShotConeAlpha(const ShotProfile& profile, float distance);

float ShotProfileHitChance(const ShotProfile& profile, float angleDegrees, float distance);

// Height of whatever lies under p: the ground, a walk surface or an
// obstacle top. Where a figure falling from p comes to rest.
float SupportBelow(const Scene& scene, const glm::vec3& p);

class GameLogic {
 public:
  GameLogic() { Reset(); }
  // Drives the same state machine over a caller-supplied scene instead of
  // BuildDefaultScene(), so tests (e.g. YAML gameplay scenarios) can exercise
  // arbitrary maps/unit layouts without duplicating any game logic.
  explicit GameLogic(Scene scene) { Reset(std::move(scene)); }

  void Reset();
  void Reset(Scene scene);

  const Scene& GetScene() const { return scene_; }
  // Obstacles plus building massing: what blocks sight lines and FOV.
  const std::vector<Obstacle>& SightObstacles() const { return sightObstacles_; }
  // Process-unique id of the current SightObstacles() contents; changes whenever they are rebuilt,
  // so per-frame callers can cache queries against them.
  unsigned long long SightRevision() const { return sightRevision_; }
  // The navmesh currently in use: windowed around the figure most recently
  // planned for (see EnsureNavMeshFor), empty until one has been.
  const NavMesh& GetNavMesh() const { return navMesh_; }
  InputMode Mode() const { return mode_; }
  // The reach field is UI-only and costs ~75 ms per move click; headless
  // callers that plan many moves (Jev) turn it off. On by default.
  void SetMoveFrontierEnabled(bool enabled) { moveFrontierEnabled_ = enabled; }
  // Whether a move click must land inside the shown move frontier (on by
  // default: the planning client). The server's re-check turns it off and
  // holds orders to the exact move budget only: the frontier never
  // under-prices a spot, so everything a client could pick inside it passes,
  // and Jev's orders (planned without a frontier) are not held to it.
  void SetMoveRangeGate(bool enabled) { moveRangeGate_ = enabled; }
  // Figure-overlap rejection (issue #267) is on by default; tests that
  // deliberately walk figures through each other (playbook / zipline-queue
  // scenarios) turn it off.
  void SetFigureOverlapCheckEnabled(bool enabled) { overlapCheckEnabled_ = enabled; }
  std::optional<int> SelectedUnitId() const { return selectedUnitId_; }
  std::optional<Team> Winner() const { return winner_; }
  int RoundNumber() const { return roundNumber_; }
  // Seconds into the executing round (also valid during replay playback);
  // the renderer replays debris flights against it.
  float ExecutionElapsed() const { return executionElapsed_; }

  // --- Neutral flag objective (CTF part 1). A living figure whose move
  // passes through the flag's spot (anywhere along its path, not just where
  // it stops) automatically grabs it: no action, no action cost. With
  // FlagConfig::winOnGrab the grabber's team wins at once, ending the round.
  // If several figures touch it in the same tick the earliest arrival (by
  // distance walked / run speed) grabs it; an exact tie goes to the lowest
  // unit id. A carrier can act exactly as normal (shooting, FOV and
  // accuracy are unchanged). When the carrier dies the flag drops at that
  // spot and anyone passing picks it up again. ---
  const FlagState& Flag() const { return flag_; }
  // Where the flag currently is (the carrier's feet while carried).
  glm::vec3 FlagPosition() const;
  // The flag is a neutral objective, so at rest or dropped it is visible to
  // both teams regardless of fog. A carried flag is visible with its carrier.
  bool FlagVisibleTo(Team team) const;

  // True once every living figure on *both* teams has a non-None plan,
  // i.e. CommitRound() is ready to be called.
  bool CanCommitRound() const;
  // Issue #267: figures may not overlap while walking. Sweeps the round's
  // timeline (fixed 1/40 s steps; planned movers walk their path from t = 0,
  // everyone else stands) and reports whether `mover` on `path` would come
  // within two agent radii of another living figure. Unplanned teammates are
  // ignored (enemies without a plan count as standing).
  //
  // Rather than simply rejecting such moves, planning routes around the
  // other figures' already-planned movements in space *and time*: the move
  // frontier is computed against their trajectories (MovingBlockers), so the
  // displayed boundary is the genuinely allowed range -- cells another
  // figure's plan still occupies when the mover would stop there are carved
  // out -- and a click whose straight path would collide is re-routed along
  // the time-aware field (PlanDodgeLeg) instead of ignored. Only when no
  // such route exists is the click rejected (hover preview turns invalid).
  // CanCommitRound stays false while any planned move overlaps (e.g. from
  // plans imported from the other side).
  bool PathOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                          const std::vector<PathRide>& rides) const;
  bool HasPlanOverlap() const;
  // Same no-overlap rule for a chained leg that runs `roundsAhead` (>= 1)
  // rounds from now: every other figure is taken at that round's planned leg,
  // or standing at the end of its chain once the chain has run out.
  bool FutureLegOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                               const std::vector<PathRide>& rides, size_t roundsAhead) const;
  // PathOverlapsFigure for roundsAhead == 0, FutureLegOverlapsFigure beyond.
  bool LegOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                         const std::vector<PathRide>& rides, size_t roundsAhead) const;
  // True when a planned walk crosses settled rubble (a blast landed on it
  // after it was planned). Such a move is dropped with its queued legs, the
  // same as one that now runs into another figure.
  bool PathBlockedByRubble(const std::vector<glm::vec3>& path,
                           const std::vector<PathRide>& rides) const;
  void DropRubbleBlockedPlans();
  // One rule for every leg, this round's or a chained one `roundsAhead`
  // rounds out (0 = this round), against the other figures' plans for that
  // round (LegOverlapsFigure, issues #267/#431):
  //   1. a clear path is taken as is;
  //   2. else the time-aware dodge route (PlanDodgeLeg) around them;
  //   3. else (no route in time, or a zipline leg) it is rejected. The move
  //      frontier is carved by the same timing, so a destination inside the
  //      shown boundary is expected to fit (1) or (2).
  //   Whenever the move frontier for this leg is up, a destination outside
  //   it is rejected too (ReachField::Admits), so the shown boundary is
  //   exactly the set of destinations a click takes.
  enum class LegFit { Clear, Dodged, Blocked };
  // True unless the gate is on and the move frontier of the leg from
  // `origin` is up and does not admit `goal` (on the main field or any
  // zipline exit field).
  bool InsideMoveFrontier(const Unit& mover, const glm::vec3& origin, size_t roundsAhead,
                          const glm::vec3& goal) const;
  LegFit FitLegAroundFigures(const Unit& mover, const glm::vec3& goal, size_t roundsAhead,
                             std::vector<glm::vec3>* path, std::vector<PathRide>* rides);
  // Rounds from now the selected figure's next leg would run (0 = this one).
  size_t NextLegRoundsAhead() const;
  // Reach of that leg, in move-cost units: what is left of this turn's budget
  // (issue #399), or a whole turn for a later round's leg.
  float LegBudget(const Unit& mover, size_t roundsAhead) const;
  // True when the hover preview is invalid only because every route to it
  // would overlap another figure's planned movement (for UI messaging).
  bool MovePreviewBlockedByFigure() const { return movePreviewBlocked_; }
  // True while any killed unit is still mid-fall *and* time is passing for it
  // (a round executing, or the match over). Between rounds falls are frozen
  // and this is false.
  bool HasActiveKnockdown() const;

  const std::vector<glm::vec3>& MovePreviewPath() const { return movePreviewPath_; }
  bool MovePreviewValid() const { return movePreviewValid_; }

  // Reachable-area field for the selected figure's move budget, computed once
  // when entering move-destination mode (null otherwise).
  // Cover tiles for MoveFrontier()'s grid, or null when there is no frontier.
  const CoverMap* MoveCover() const {
    return mode_ == InputMode::AwaitingMoveDestination && moveCover_.nx > 0 ? &moveCover_
                                                                           : nullptr;
  }
  const ReachField* MoveFrontier() const {
    return mode_ == InputMode::AwaitingMoveDestination && moveFrontier_.nx > 0 ? &moveFrontier_
                                                                              : nullptr;
  }

  // Zipline region of the move frontier: where the selected figure can get by
  // walking to one end of a zipline (`walkCost`), riding it (`rideCost`) and
  // walking on from the other end with whatever budget remains. `field` is
  // that onward walk region around `exit`. One entry per (zipline, entry
  // end) whose entry is affordable.
  struct ZiplineFrontier {
    int zipline = -1;
    glm::vec3 entry{0.0f};
    glm::vec3 exit{0.0f};
    float walkCost = 0.0f;
    float rideCost = 0.0f;
    ReachField field;
  };
  // Valid while planning a move (empty otherwise).
  const std::vector<ZiplineFrontier>& ZiplineFrontiers() const;

  // Rides in the current hover preview (MovePreviewPath()'s traverse steps).
  const std::vector<PathRide>& MovePreviewRides() const { return movePreviewRides_; }

  // True while `unitId` is mid-ride on a zipline in the executing round.
  bool IsUnitRiding(int unitId) const;

  // Wall ladders (issue #559): true while `unit` is on the rungs (climbing,
  // or parked mid-ladder between turns). Both hands are on the ladder: it
  // cannot shoot, throw or peek until it is off.
  static bool OnLadder(const Unit& unit) {
    return unit.alive && unit.traversal.link.kind == TraversalKind::Ladder;
  }
  // The move boundary's marks across ladders (issue #559): where on each
  // ladder climb the selected figure's budget for the leg being planned runs
  // out (`point`, the figure's feet there; `normal` points out of the wall),
  // while planning a move; and, for a selected figure parked on a ladder,
  // where this coming turn gets it to.
  struct LadderMark {
    glm::vec3 point{0.0f};
    glm::vec2 normal{1.0f, 0.0f};
    int ladder = -1;
  };
  std::vector<LadderMark> LadderMarks() const;

  Unit* FindUnit(int id);
  const Unit* FindUnit(int id) const;

  // Stage-B fog-of-war: which enemy figures are currently inside the combined
  // FOV of `team`'s living figures. Recomputed on demand from the current
  // scene state, so callers always see a result consistent with the latest
  // move. Obstacle visibility is not sampled (`reportedObstacles = 0`):
  // every caller reads only `visibleUnit` -- obstacle dimming under fog is
  // the GPU shadow-map overlay's job -- and sampling ~5 LOS rays per obstacle
  // dominated the frame's FOV cost on furniture-dense urban maps. A future
  // consumer that needs per-obstacle flags should call
  // tactics::ComputeTeamVisibility directly with the count it wants sampled.
  TeamVisibility ComputeVisibility(Team team) const {
    return tactics::ComputeTeamVisibility(team, scene_.units, sightObstacles_,
                                          scene_.walkSurfaces, scene_.ground,
                                          /*reportedObstacles=*/0);
  }

  // One remembered glimpse of an enemy figure in `viewingTeam`'s FOV.
  // moveDirection is a unit vector on the XZ plane, or zero if the figure
  // was stationary when sighted.
  struct EnemySighting {
    glm::vec3 position{0.0f};
    float facingYaw = 0.0f;
    glm::vec3 moveDirection{0.0f};
    // Animation state at sample time, so the ghost holds the captured pose.
    TraversalState traversal;
    float walkPhase = 0.0f;
    float walkBlend = 0.0f;
    float climbBlend = 0.0f;  // Stair-climb gait blend (issue #160).
    float idleElapsed = 0.0f;
    // Downed state at sample time: a corpse's ghost holds the fallen (ragdoll)
    // pose of that instant rather than the upright one.
    bool alive = true;
    float knockdownElapsed = -1.0f;
    glm::vec3 knockdownAxis{1.0f, 0.0f, 0.0f};
    float at = 0.0f;  // Seconds into the turn's execution when sampled.
  };
  // Oldest-first samples of `targetUnitId` as seen by `viewingTeam`, from the
  // current/last turn only (cleared when the next turn starts executing).
  const std::vector<EnemySighting>& Sightings(Team viewingTeam, int targetUnitId) const;

  // Where a team last learned an enemy was, kept across turns (sightings above
  // are wiped each turn). Fed by covert sightings and by enemy shots that
  // passed near one of the team's figures (the shooter's muzzle is known even
  // when the shooter is unseen). `round` is the round it happened in.
  struct LastContact {
    glm::vec3 position{0.0f};
    glm::vec3 moveDirection{0.0f};
    int round = -1;
    bool firedAtUs = false;  // The enemy has shot at this team from around here.
    int firedRound = -1;     // Round of the latest such shot.
    // Latest actual *sighting* (shots excluded), for the HUD warning marker.
    glm::vec3 seenPosition{0.0f};
    int seenRound = -1;
    bool seenDead = false;  // The sighting showed the figure dead.
  };
  static constexpr int kContactMemoryRounds = 8;
  // Newest contact with `enemyId` no older than kContactMemoryRounds, if any.
  std::optional<LastContact> LastKnownContact(Team viewingTeam, int enemyId) const;

  // HUD warning triangle at an opponent's last-seen spot (issue #491). One per
  // opponent figure seen at least once. Turn counting: the turn it was seen in
  // does not count; the marker stays through the end of the next
  // kWarningTurns turns, then fades over kGhostFadeDuration and is dropped.
  // A new sighting moves it and resets that timer. Dropped at once for a
  // figure confirmed dead (seen dead, or dead while `visibility` shows it;
  // null `visibility` = fog off, every figure counts as seen).
  static constexpr int kWarningTurns = 2;
  struct OpponentWarning {
    int unitId = -1;
    glm::vec3 position{0.0f};
    float alpha = 1.0f;  // 0..1, < 1 while fading out.
  };
  // While the opponent is in view (`visibility` shows it, or null = fog off)
  // the marker follows the live figure every frame; once out of view it stays
  // at the last sighting.
  std::vector<OpponentWarning> OpponentWarnings(
      Team viewingTeam, const tactics::TeamVisibility* visibility = nullptr) const;

  // Where a downed figure's body is and whether `viewer` sees it. The body is
  // a render-side ragdoll (gfx::SampleRagdoll) that can fall far from the kill
  // spot (off a wall, a deck, a cable), so the renderer-aware code installs a
  // locator once per process (gfx::InstallRagdollBodyLocator). Without one, the
  // body is at the kill spot minus any drop, seen when the unit is.
  struct BodySighting {
    bool visible = false;
    glm::vec3 position{0.0f};  // Lowest point of the body (where it rests).
    std::vector<BodyShape> shapes;  // The posed body; empty without a locator.
  };
  using BodyLocator = std::function<BodySighting(const GameLogic& game, const Unit& body,
                                                 Team viewer, const TeamVisibility& visibility)>;
  static void SetBodyLocator(BodyLocator locator);
  BodySighting LocateBody(const Unit& body, Team viewer, const TeamVisibility& visibility) const;

  // Dead-figure marks (X'd tracker rectangles), for `viewingTeam`'s HUD. Own
  // dead figures are marked on their body. A dead opponent is marked only
  // once the team has seen the body, frozen at the pose it was last seen in
  // (mid-fall included) until the game ends; it changes only when a teammate
  // sees the body again. The mark outlives the unit data: a networked client
  // is told nothing about a figure out of view, body or not. Null
  // `visibility` = fog off: every dead opponent is marked on its body.
  struct DeadMark {
    int unitId = -1;
    glm::vec3 position{0.0f};
    std::vector<BodyShape> shapes;
  };
  std::vector<DeadMark> DeadMarks(Team viewingTeam,
                                  const tactics::TeamVisibility* visibility = nullptr) const;

  // Opacity (0..1) of a ghost or tracer stamped `at` seconds into the turn.
  // Fully opaque while the turn executes; once it ends, each item fades over
  // kGhostFadeDuration starting at its own `at`, i.e. in the same order and
  // with the same spacing as it appeared. Driven by the clock that
  // UpdateSightingMemory advances, so replays and tests are deterministic.
  float GhostAlpha(float at) const;
  // Snapshot of the pose a ghost freezes.
  static EnemySighting CaptureSighting(const Unit& unit);
  // Stamp a ghost now if `viewer` sees `target` for the first time (call before it dies).
  void RecordFirstSight(Team viewer, const Unit& target);
  // Bullet lines fade linearly to nothing within kReplayTracerLife of their
  // shot, per shot, in live turns and replay alike (ghosts are unaffected).
  static float TracerAlphaForAge(float age);
  // Seconds since the shot: live age, or replay clock minus its stamp.
  float TracerAge(const Tracer& tracer) const;
  float TracerAlpha(const Tracer& tracer) const;

  // Timeline-replay instance: ghosts/tracers expire on a free-running clock
  // (kReplayGhostHold / kReplayTracerLife after they appear) and carry over
  // into the next turn instead of being cleared. Live play is unaffected.
  void SetReplayGhostMode(bool enabled) { replayGhosts_ = enabled; }
  // True while any ghost or bullet line is still visible (replay mode).
  bool HasReplayGhosts() const {
    if (!replayTracers_.empty()) return true;
    for (const auto& perUnit : sightings_)
      for (const auto& list : perUnit)
        if (!list.empty()) return true;
    return false;
  }

  // Advances the ghost clocks and samples newly visible enemies. Must be called
  // every frame on every page regardless of mode or simulator/follower role
  // (unlike Update(), a follower never runs the physics tick during
  // Executing, yet still needs its own memory built from imported state).
  void UpdateSightingMemory(float dtSeconds);
  void ResetSightingMemory();
  // Forgets the seen bodies only (a replay rewinding to before a death).
  void ResetDeadMarks();
  // Drops the remembered ghosts and re-arms the fade clocks from the current
  // mode (used when a replay seeks to another frame). With `keepFading`
  // (replay mode, seeking forward) the current ghosts/bullets are kept so
  // they finish their hold and fade instead of vanishing.
  void RestartGhostPlayback(bool keepFading = false);

  // Bullet lines of the current/last turn (see Tracer); cleared when the next
  // turn starts executing.
  const std::vector<Tracer>& Tracers() const { return replayGhosts_ ? replayTracers_ : tracers_; }

  // --- Free-aim shooting (issue #129). While AwaitingShootTarget, the
  // player may point-target any world position instead of locking onto a
  // figure: the camera ray resolves to a surface point in the selected
  // figure's 360-degree LOS (the figure turns to shoot, so its current
  // facing doesn't gate the aim); rays with no aimable surface place
  // nothing. A unit under the cursor beats
  // the surface behind it, keeping the existing lock-on flow. Placing an aim
  // point is a two-step plan (tap-to-place, then confirm), touch-friendly
  // and shared by the scenario scripts. ---

  // Where a camera ray would aim for the currently selected shooter.
  struct AimRayResult {
    enum class Kind { Unit, Surface, None };
    Kind kind = Kind::None;
    int unitId = -1;       // Kind::Unit: the enemy figure to lock onto.
    glm::vec3 point{0.0f};  // Kind::Surface: the resolved aim point.
  };
  // Applies the aim-point rule for the selected figure: nearest enemy figure
  // the ray hits (visible to the shooter's team) wins; else the nearest
  // surface hit (ground/terrain, walk surfaces, slab tops, obstacle faces)
  // within the shooter's 360-degree LOS and sight range; else nothing.
  AimRayResult ResolveAimRay(const glm::vec3& origin, const glm::vec3& direction) const;

  // True if the selected shooter has clear 360-degree line of sight to this
  // surface point within sight range (the acid-green aimable region).
  bool IsAimSurfaceVisible(const glm::vec3& point) const;

  // Click while AwaitingShootTarget: resolves the ray and either locks onto
  // the hit unit (plans immediately, as before) or places/moves the aim
  // preview marker. ConfirmAim records the planned `shoot at` action.
  void ClickAimRay(const glm::vec3& origin, const glm::vec3& direction, Team byTeam);
  // Direct placement used by scenario scripts / the protocol action's replay
  // (the already-resolved form of a click): no LOS gate, so deliberate blind
  // fire at any world point is possible.
  void PlaceAimPoint(const glm::vec3& point, Team byTeam);
  void ConfirmAim(Team byTeam);

  // The placed-but-unconfirmed aim marker ("+" selector).
  struct AimPreview {
    glm::vec3 point{0.0f};
  };
  const std::optional<AimPreview>& GetAimPreview() const { return aimPreview_; }

  // --- Multi-shot bursts (issue #138). While AwaitingShootTarget the
  // shot-level bar next to the shooter sets how many shots the planned
  // action will fire; the count is folded into the plan when it is recorded
  // (lock-on click or ConfirmAim) and resets to 1 for the next aim. ---

  // Burst cap for the currently selected shooter's weapon over one round
  // window (min(magazine, round time / fire interval)); 1 with no selection.
  int MaxShotsForSelected() const;
  // Clamps to [1, MaxShotsForSelected()]. Only the aiming figure's own team
  // may set it, and only while that figure is picking its shot.
  void SetPlannedShotCount(int count, Team byTeam);
  int PlannedShotCount() const { return plannedShots_; }
  // Enemy figure staged by a click (UI path) while AwaitingShootTarget; Fire
  // (ConfirmAim) commits it with the chosen shot count.
  const std::optional<int>& GetLockPreview() const { return lockPreviewId_; }

  // --- Throw planning (grenades). While AwaitingThrowTarget the player
  // places a landing point within kThrowRange of the thrower; like free-aim
  // it is tap-to-place then confirm. A point past the range is clamped to
  // the farthest reachable point in its direction (issue #513: the surface
  // under that spot -- a rooftop, a wall top or the ground -- and the arc
  // ends wherever the real flight takes it from there); any throw without
  // grenade supply is rejected (a no-op). The thrower's plan becomes type
  // Throw with the landing in plan.aimPoint and the airburst fuse in
  // plan.throwFuse. ---
  // Camera-ray form: resolves the nearest surface (no LOS gate -- a grenade
  // may land out of sight) and places the marker (clamped into range).
  void ClickThrowRay(const glm::vec3& origin, const glm::vec3& direction, Team byTeam);
  // The point ClickThrowRay would place for this ray before clamping: the
  // nearest surface hit, or (a ray into the sky) a far point along it, so
  // the clamped aim still follows the cursor's direction. nullopt only for
  // a degenerate ray. Hover uses it so the preview matches what a click commits.
  std::optional<glm::vec3> ResolveThrowRay(const glm::vec3& origin, const glm::vec3& direction) const;
  void PlaceThrowPoint(const glm::vec3& point, Team byTeam);
  void ConfirmThrow(Team byTeam);
  // `point` pulled back into the throw range of `thrower` (unchanged when
  // already within it): the spot kThrowRange away in the same horizontal
  // direction, at the height of the topmost surface there.
  glm::vec3 ClampThrowPoint(const Unit& thrower, const glm::vec3& point) const;
  // Airburst (issue #513): the fuse of the throw being aimed, seconds from
  // release to blast (planning-local like the aim marker; reset to the full
  // fuse by ChooseThrow). Normalized (NormalizeThrowFuse); only the
  // aiming figure's team may set it, only while AwaitingThrowTarget.
  // Shift+scroll and the HUD's blast slider slide the blast point back along the arc.
  void SetThrowFuse(float seconds, Team byTeam);
  // The effective fuse of the aim in progress (kGrenadeFuseSeconds by default).
  float ThrowAimFuse() const;
  // Predicted arc/landing/blast for the selected thrower to `point` (nullopt
  // if no thrower is selected or the point is not throwable), with the aim's
  // current fuse; `point` is clamped into range first. `releaseAt` is set
  // to when this throw would leave the hand in the round, so the overlay
  // can draw what falls into the next turn dotted.
  std::optional<ThrowPreview> PreviewThrow(const glm::vec3& point) const;
  // Scene-aware flight prediction for an arbitrary thrower: SimulateThrow
  // against the live geometry -- the exact flight a committed throw runs, so
  // planned-throw overlays draw what will happen.
  ThrowPreview PredictThrowFor(const Unit& thrower, const glm::vec3& point,
                               float fuse = constants::kGrenadeFuseSeconds) const;
  // PredictThrowFor memoized on (thrower id + position, point, fuse, blast
  // radius, geometry revision): the renderer redraws planned/hovered arcs
  // every frame, and re-simulating each one against the whole map per frame
  // tanked the frame rate while a throw was planned.
  const ThrowPreview& CachedThrowFor(const Unit& thrower, const glm::vec3& point,
                                     float fuse = constants::kGrenadeFuseSeconds) const;
  // Planned throws of `unit`'s whole chain (carry + prefix + plan) as the
  // overlay draws them: each flight from where the chain leaves the figure
  // at that point, `releaseAt` set to its start in the round.
  std::vector<ThrowPreview> PlannedThrowsFor(const Unit& unit) const;

  // --- Grenade execution (issue #349). Committing a round turns each Throw
  // plan into a simulated flight (spending one grenade): the grenade follows
  // its 30 Hz arc, bounces off geometry, and detonates at the fixed fuse
  // within the round. The blast kills every figure whose torso is inside the
  // blast radius unless geometry blocks the line from the blast centre;
  // with friendly fire off the thrower's own team is spared. ---
  // In-flight grenades right now (mirrored from snapshots on a follower).
  const std::vector<GameSnapshot::Grenade>& Grenades() const { return grenadeViews_; }
  // This round's detonations (cleared when the next round starts executing).
  const std::vector<Explosion>& Explosions() const { return explosions_; }
  // Fog rule for grenades: an enemy grenade is shown/sent to a team only
  // while the grenade itself is inside that team's FOV.
  bool GrenadePointVisibleTo(Team team, const glm::vec3& position) const;
  // The in-flight grenades `viewingTeam`'s HUD marks: all of its own, plus an
  // enemy's only while one of its figures sees it (every one when `fogActive`
  // is false). `warning` marks an enemy's. Gone as soon as it detonates.
  struct GrenadeMarker {
    int thrower = -1;
    glm::vec3 position{0.0f};
    bool warning = false;
  };
  std::vector<GrenadeMarker> GrenadeMarkers(Team viewingTeam, bool fogActive = true) const;

  // Friendly fire config flag: when off, same-team figures are transparent
  // to the free-aim ballistic trace. On by default.
  bool FriendlyFireEnabled() const { return friendlyFire_; }
  void SetFriendlyFireEnabled(bool enabled);

  // Input events, driven by the input/render layer after it has resolved a
  // screen click into either a unit id or a ground-plane world point.
  // `byTeam` is the side the input came from (in split-screen, the clicked
  // pane's team): a player can only select/plan their own figures, even
  // though both teams plan at once. These only ever record/modify a figure's
  // plan; nothing executes until CommitRound().
  void ClickUnit(int unitId, Team byTeam);
  // In AwaitingMoveDestination each click adds one more leg (at most one
  // round's MoveBudget() from the previous leg's end; farther clicks are
  // ignored). The figure stays selected so the next click chains another leg,
  // until FinishMovePlan().
  void ClickGround(const glm::vec3& point, Team byTeam);
  // Ends the chaining started by ChooseMove(); a no-op unless a leg is planned.
  void FinishMovePlan();
  // End of the chain planned so far (the figure's position if none yet): the
  // origin of the next leg.
  glm::vec3 MoveChainEnd() const;
  void HoverGround(const glm::vec3& point, Team byTeam);
  // Camera-ray form of the move hover/click: resolves the ray to the
  // walkable surface the move selector should land on. While a move
  // frontier is up, surfaces the mover cannot stop on this leg are
  // transparent to the ray -- an unreachable upper floor between the camera
  // and the frontier, and any surface whose layer is not the one the
  // frontier priced for that cell -- so the selector falls through to the
  // reachable floor the frontier is actually drawn on instead of parking on
  // a storey the figure cannot reach. When the ray crosses the frontier
  // nowhere (hovering genuinely out of range), the nearest walkable hit is
  // returned unchanged, so the invalid-destination feedback stays where the
  // player points. nullopt when the ray hits no walkable surface at all.
  std::optional<glm::vec3> ResolveMoveRay(const glm::vec3& origin,
                                          const glm::vec3& direction) const;

  // Advances the executing round (Mode() == InputMode::Executing) by
  // `dtSeconds`: every in-flight planned move on both teams advances along
  // its own path at the mover's run speed, and every not-yet-fired planned
  // shot re-checks its live FOV/LOS, firing the first tick it connects. The
  // round finishes once no moves remain in flight (unfired shots then expire
  // as misses -- with nobody moving, their geometry can no longer change).
  // A no-op in any other mode. `main.cpp`'s frame loop drives this with real
  // frame delta; tests can pass a large dt to fast-forward to completion,
  // though mid-path events (shots connecting mid-move) then only
  // sample the coarse positions that dt steps through.
  void Update(float dtSeconds);

  // Action menu choices, valid only while Mode() == ActionMenu. Each records
  // a plan on the selected figure and returns to unit selection within the
  // still-active planning phase.
  void ChooseMove();
  void ChooseShoot();
  void ChoosePass();
  // Enters throw targeting; stays in the menu if the figure has no grenades.
  void ChooseThrow();
  // Tactical peek (issue #291): records a Peek plan around the open corner
  // on `side` (0 left / 1 right of the figure facing its wall). A no-op
  // unless the selected figure's tile offers that side (PeekOptionsForSelected).
  void ChoosePeek(int side);
  // Multi-action turns (issue #399, see game/ActionChain.h). From the action
  // menu of a figure that already has a Move/Shoot/Peek planned and whose
  // chain still ends before the 5 s budget, arms "then...": the next
  // Move/Shoot/Peek chosen is appended after the current plan (which
  // becomes part of Unit::planPrefix) instead of replacing the turn. A move
  // appended this way starts where the chain ends, and its range is what is
  // left of the budget. Choosing Pass (or Cancel) just disarms it. Without
  // it, choosing an action re-plans the figure's whole turn from scratch.
  void ChooseThen();
  bool CanChooseThen() const;
  // True while "then..." is armed for the selected figure.
  bool AppendPending() const;
  // Seconds into the round at which the action now being planned for `unit`
  // would start (its carry + planPrefix, plus its current plan while
  // "then..." is armed), where the figure stands then, and how much of the
  // 5 s budget is left from there (0 = no room).
  float SlotStartSeconds(const Unit& unit) const;
  // Whether the slot being planned may throw at `point`: range and supply
  // judged where the chain so far leaves the figure (earlier chained throws
  // already spent theirs). The grenade may detonate past the 5 s mark: it
  // then carries over and goes off in the next round (issue #513).
  bool CanPlanThrowAt(const Unit& unit, const glm::vec3& point) const;
  glm::vec3 SlotStartPosition(const Unit& unit) const;
  // `unit` as it stands when the slot being planned begins (after the chain
  // so far): where a shot chosen now would leave from.
  Unit SlotStartUnit(const Unit& unit) const;
  float SlotBudgetSeconds(const Unit& unit) const;
  // Move range of the slot being planned: SlotBudgetSeconds * run speed.
  float SlotMoveBudget(const Unit& unit) const;
  // True while "then..." is armed and the appended action is not recorded
  // yet (the figure's plan is still its previous action).
  bool AppendAwaitingAction() const { return AppendPending() && !appendWritten_; }
  // HUD budget bars (issue #399): `unit`'s turn as consecutive slices of the
  // 5 s budget in playback order -- while planning, its carried-over
  // remainder then the chain planned so far; while a round executes (on the
  // simulating instance), the chain being played.
  struct TurnSegment {
    PlannedActionType type = PlannedActionType::None;
    float seconds = 0.0f;
    bool carried = false;  // Frozen remainder from the previous round.
  };
  std::vector<TurnSegment> TurnSegments(const Unit& unit) const;
  // The peek steps the selected figure could plan right now: non-empty only
  // in ActionMenu with the figure on a tactical cover tile whose corner
  // spots are clear. Drives the HUD's Peek buttons and the plan preview.
  std::vector<PeekOption> PeekOptionsForSelected() const;
  // True while `unitId` is mid-peek in the executing round.
  bool IsUnitPeeking(int unitId) const;

  // Re-aims a planned move's final facing. Allowed at any time before the
  // round is committed, by the unit's own team; no-op for units without a planned move.
  void SetPlannedMoveFacing(int unitId, float yaw, Team byTeam);

  // Tilts a planned move's final up/down look (issue #370). Only meaningful
  // when the move ends at an attack position -- the leaned figure peers
  // further down over the edge (negative) or crouches to look up (positive),
  // within +-constants::kAttackPitchArc; forced level (0) everywhere else.
  // Same timing/ownership rules as SetPlannedMoveFacing.
  void SetPlannedMovePitch(int unitId, float pitch, Team byTeam);

  // Steps back one level: AwaitingMove/ShootTarget -> ActionMenu -> AwaitingSelection.
  void CancelAction();

  // Starts the round's executing phase: resolves every planned shot that
  // already connects at the pre-move positions, kicks off every planned
  // move on both teams concurrently. Held
  // shots keep re-checking each Update() tick. Finishes immediately (in
  // this same call) if nobody planned a move. No-op unless CanCommitRound().
  void CommitRound();

  // Snapshot of the dynamic match state. ImportState overwrites the whole
  // match (a follower mirroring the simulator) and returns false, leaving
  // state untouched, if the snapshot doesn't match this scene's units.
  // ImportTeamPlans only copies `team`'s figures' plans (planning phase:
  // learning what the other side has planned) and leaves everything else,
  // including local selection, alone; it too returns false on mismatch.
  GameSnapshot ExportState() const;

  // --- World changes (see game/WorldChange.h) ---
  // The ordered log of map edits since Reset(); part of ExportState(),
  // hence of StateHash().
  const std::vector<WorldChange>& WorldLog() const { return worldLog_; }
  // The scene as generated, before any logged change (== GetScene() while
  // the log is empty). Copy it to build a game that replays the log.
  Scene BaseScene() const;
  // Authority side: validates `change` against the live scene, stamps it
  // (id, round, time within the round) and appends it to the log. Returns
  // false, changing nothing, if it does not apply. Whatever a destruction
  // plan still has pending is applied first (FlushPendingWorld): its indices
  // were planned against the scene without this change.
  bool ApplyWorldChange(WorldChange change);
  // A destruction plan's follow-on changes (a collapse's chain reactions: the
  // wall a toppling chunk breaks, the mound a pile settles into) happen
  // seconds after the detonation. Inside a round they wait here until the
  // round clock reaches their moment, then apply and enter the log with that
  // stamp -- so the authority's own scene, every mirror, a spectator and the
  // timeline replay all show the same world at the same moment. The queue
  // carries across turns (the clock only runs while a round executes).
  size_t PendingWorldChanges() const { return pendingWorld_.size(); }
  // Applies everything still pending right now, in order.
  void FlushPendingWorld();
  // Debug command: remove obstacle `index` now (the stump of
  // ApplyWorldChange). Safe mid-match.
  bool DebugRemoveObstacle(int index);

  // --- Debug bomb (issue #350): a debug explosive the player moves around
  // the map and detonates, either immediately between rounds or at an armed
  // time into the executing round. It emits the same explosion record a
  // grenade does (position, radius, seed = hash(match seed, round,
  // bomb id)) and applies the fracture plan (see game/Destruction.h) through
  // the world log, so clients, replay scrubbing and reconnects all rebuild
  // the same holes. Planning-local debug state: never serialized. ---
  struct DebugBomb {
    glm::vec3 position{0.0f};
    float radius = kDefaultBombRadius;
    float impulse = kDefaultBombImpulse;  // Debris launch-velocity scale.
    float detonateAt = -1.0f;  // Armed: seconds into the executing round; <0 = manual.
  };
  const std::optional<DebugBomb>& GetDebugBomb() const { return debugBomb_; }
  // Places (or moves) the bomb. Radius is clamped to a sane debug range.
  void DebugPlaceBomb(const glm::vec3& position, float radius = kDefaultBombRadius,
                      float impulse = kDefaultBombImpulse);
  // Arms the placed bomb: it detonates once the executing round's clock
  // reaches `atSeconds` (this round if already executing, else the next).
  bool DebugArmBomb(float atSeconds);
  // Detonates the placed bomb now. False without a placed bomb or when the
  // blast touches nothing destructible.
  bool DebugDetonateBomb();
  // Grenade blast tuning (debug menu): the radius a thrown grenade's blast
  // reaches (kills and fracture alike) and the debris launch-velocity scale
  // of the fracture it causes. Planning-local debug state like the bomb:
  // never serialized, survives Reset, applies to flights predicted from now.
  void SetGrenadeBlast(float radius, float impulse);
  float GrenadeBlastRadius() const { return grenadeBlastRadius_; }
  float GrenadeImpulse() const { return grenadeImpulse_; }
  // Debug grenade (debug menu): queues a grenade to launch from `origin`
  // along `direction` (the camera's view) when the next round is committed --
  // like every other action it only exists in simulated time, so it obeys the
  // between-rounds physics freeze. It flies the real grenade physics (see
  // SimulateDebugGrenade), unrestricted by range, and detonates on first
  // contact with anything; the blast kills every team (no friendly-fire
  // spare) and fractures like a thrown grenade's. Planning-local debug state
  // like the bomb: never serialized, cleared by Reset and by the commit that
  // launches it. False for a non-finite origin or zero direction.
  bool DebugQueueGrenade(const glm::vec3& origin, const glm::vec3& direction);
  size_t DebugQueuedGrenades() const { return debugGrenades_.size(); }
  // Seed half of the explosion record; set by whoever generated the map
  // (defaults to 0 for hand-authored scenes). Survives Reset like playbooks.
  void SetMatchSeed(uint32_t seed) { matchSeed_ = seed; }
  uint32_t MatchSeed() const { return matchSeed_; }
  // Follower side: applies a change received from the authority. Changes
  // already in the log (same id) are ignored; a gap in ids is rejected.
  bool AcceptWorldChange(const WorldChange& change);
  bool ImportState(const GameSnapshot& snapshot);
  bool ImportTeamPlans(const GameSnapshot& snapshot, Team team);
  // For a mirror that is shown a round instead of simulating it (the net
  // client, issue #470): rewrites the plans in `snap` (this game's state,
  // at the positions the round ended on) to what CommitRound + FinishRound
  // leave of them -- every executed plan is consumed and each multi-round
  // route arms its next leg, or is dropped when the figure is not standing
  // at that leg's start. Without it the mirror keeps the legs already
  // walked, anchored at the pre-round positions.
  void AdvancePlansPastRound(GameSnapshot* snap) const;
  // Drops every figure's plan (incl. queued legs). The timeline replay uses
  // it so past turns don't show what was planned/armed next.
  void ClearAllPlans();

  // True while `unitId` has an in-flight planned move animating as part of
  // the executing round (figures from both teams can be animating at once).
  bool IsUnitMoving(int unitId) const;

  // Squad-wide standing reaction table for `team` (see SquadPlaybook).
  const SquadPlaybook& Playbook(Team team) const { return playbooks_[static_cast<int>(team)]; }
  void SetPlaybook(Team team, const SquadPlaybook& playbook);

  // Probabilistic hit resolution, applied immediately: if the shot passes
  // the hard gates (cone, LOS) it is fired (shooter animates) and a
  // roll against ShotHitChance decides whether the target goes down.
  // Returns true on a hit. If `fired` is non-null it is set to whether a
  // shot was actually taken (gates passed), hit or miss. Exposed directly so
  // it can be unit tested without going through the click flow; also the
  // playbook reaction path.
  bool ResolveShot(Unit& shooter, Unit& target, bool* fired = nullptr);

  // Hit probability in [0,1]; 0 for out-of-cone or LOS-blocked
  // (the hard gates, unchanged). Otherwise ShotProfileHitChance of the
  // shooter's profile at the target's bearing/distance.
  float ShotHitChance(const Unit& shooter, const Unit& target) const;

  // A locked burst also requires a clear muzzle-to-torso line. Chest-high
  // cover can stop the shot even when the shooter sees over it.
  float LockedShotHitChance(const Unit& shooter, const Unit& target) const;

  // Where `aimed`'s bullets leave: the muzzle, or the body's gun-height point
  // when the muzzle sits behind a blocker the figure is leaning on.
  glm::vec3 ShotOrigin(const Unit& aimed) const;

  // Test seam: replaces the uniform [0,1) roll used by ResolveShot. Pass an
  // empty function to restore the default seeded RNG.
  void SetShotRollSource(std::function<float()> source) { shotRollSource_ = std::move(source); }
  // Reseeds the shot RNG (demo scenes pin it so a recorded session replays
  // with the same rolls, issue #240). Not reset by Reset(): a session's roll
  // stream runs on across New Match, and the replay consumes it the same way.
  void SeedShotRng(uint32_t seed) { shotRng_.seed(seed); }

  // Issue #240: attaches (or detaches, with nullptr) the input observer.
  // Never copied with the game.
  void SetInputRecorder(InputRecorder* recorder) { recorder_.ptr = recorder; }
  InputRecorder* GetInputRecorder() const { return recorder_.ptr; }
  // FNV-1a hash of the serialized dynamic state (SerializeSnapshot of
  // ExportState()): the per-event checksum repro logs carry.
  uint64_t StateHash() const;

 private:
  void ClearQueuedLegs(std::optional<int> unitId);
  // One figure's in-flight planned move; multiple can be active at once
  // since a commit animates both teams' planned moves concurrently.
  // path[segment] is the waypoint the mover last passed through;
  // path[segment + 1] is the one it's walking toward.
  struct ActiveMove {
    int unitId = -1;
    std::vector<glm::vec3> path;
    size_t segment = 0;
    float endFacingYaw = 0.0f;    // Snapped to once the path is consumed.
    float endFacingPitch = 0.0f;  // Up/down look taken with it (issue #370).
    std::vector<PathRide> rides;
    int ridingZipline = -1;  // Zipline currently occupied by this rider, else -1.
    // Execution-clock time this move has been advanced to (<0: the current
    // tick's start). A chained move that starts mid-tick sets it to its exact
    // start, so the next tick catches up the slice it missed.
    float clock = -1.0f;
    float finishedAt = -1.0f;  // Exact time the path was consumed (<0 = not yet).
  };

  // One figure's executing peek (issue #291, reworked in PR #371). The
  // figure never leaves its tile: the beat only drives Unit::peekElapsed
  // (whose PeekLeanOffset leans the eye/sight/aim points on the fixed
  // out/hold/return schedule of constants::kPeek*Seconds) and turns the sim
  // facing -- toward the wall on the way out, back to returnFacingYaw when
  // the hold ends. A pure function of the execution clock, so any tick
  // slicing lands the same exposure at the same times.
  struct ActivePeek {
    int unitId = -1;
    float returnFacingYaw = 0.0f;  // Restored when the hold ends.
    // Execution-clock time the beat's t = 0 falls on: the action's start,
    // minus whatever progress a carried-over peek already made.
    float startAt = 0.0f;
  };
  // Advances/finishes every active peek at the current execution clock.
  void AdvancePeeks();
  bool LinksIntact(const Unit& unit, const std::vector<PathRide>& rides, size_t segment);
  // Take cover on return fire (issue #291): dives every figure queued by
  // this tick's resolved shots (fired at, survived, playbook flag on) to
  // the nearest reachable cover tile -- or stops it if already on one.
  void ApplyTakeCoverReactions();
  // Route `unit` to the nearest cover tile reachable within `budget` and
  // replace/install its ActiveMove. False when no cover tile is in reach.
  bool DivertToNearestCover(Unit& unit, float budget);

  // A planned shot waiting for its first tick with valid FOV+LOS. Expires
  // (as a miss / hold-fire) if the shooter or target dies first, or if the
  // round ends with it still blocked. Free-aim shots (hasAimPoint) have no
  // gates: they open fire on the first resolution tick, hit or miss.
  //
  // Once a burst opens fire it is paced in real time (issue #140): shot k
  // fires at startTime + k * the weapon's shot interval, and every
  // requested shot is taken -- a kill does not cut the burst short -- until
  // the magazine level is spent, the round window closes (a burst that
  // starts late fires only the shots that still fit), or the shooter dies.
  struct PendingShot {
    int shooterId = -1;
    int targetId = -1;
    bool hasAimPoint = false;
    glm::vec3 aimPoint{0.0f};
    int shots = 1;  // Burst size (issue #138): independent rolls per shot.
    // Burst runtime state, meaningful only while mode_ == Executing.
    bool started = false;    // Gates passed; the schedule below is armed.
    float startTime = 0.0f;  // Execution-clock time of the burst's shot 0.
    int shotsFired = 0;
    // Standing-reaction burst (shoot-on-sight): spends the whole magazine at
    // the normal hit odds while the target stays in view; see
    // ApplyPlaybookReactions.
    bool reaction = false;
    // Chained shots (issue #399): the action's exact start (bullets open
    // from here when the gates already pass on the first check), and
    // whether a blocked first check skips the action outright (a shot with
    // further actions queued behind it does not hold up the chain).
    float earliest = 0.0f;
    bool skipIfBlocked = false;
    bool checked = false;
    bool abandoned = false;  // Skipped: blocked on its one look.
  };

  // One figure's chain playing out this round (issue #399): actions[cursor]
  // is running (`running`) or due to start at `startAt`.
  struct ActiveChain {
    int unitId = -1;
    std::vector<PlannedAction> actions;
    size_t cursor = 0;
    bool running = false;
    float startAt = 0.0f;
    size_t carried = 0;  // Leading actions resumed from the previous round.
    // When the running action ends, once known: a peek's fixed beat, a
    // started burst's last interval (<0 = not known yet).
    float endsAt = -1.0f;
  };
  void StartChainAction(ActiveChain& chain);
  void AdvanceChains();
  void CaptureCarry();
  bool ChainsStillMoving() const;
  void AdvanceExecutingTick(float dtSeconds);
  void TruncateChainAfterCurrent(int unitId);
  // Actions before the slot being planned (carry, prefix, plus the plan
  // while "then..." is armed).
  std::vector<const PlannedAction*> SlotActions(const Unit& unit) const;
  bool AppendArmedFor(const Unit& unit) const;
  // Records `unit`'s edited slot: with "then..." armed the current plan is
  // pushed onto planPrefix first, otherwise the turn starts over (the prefix
  // is dropped). Call right before writing unit.plan.
  void BeginSlotWrite(Unit& unit);
  void DisarmAppend();
  // Where `unit` stands at each kOverlapStep sample of the round, playing
  // its chain -- with `candidate` in the slot being planned, when given.
  std::vector<glm::vec3> UnitTrajectory(const Unit& unit, const PlannedAction* candidate) const;

  // One figure the free-aim ballistic trace can reach, in ray order.
  struct AimTraceCandidate {
    int unitId = -1;
    float chance = 0.0f;
    float rayT = 0.0f;
  };
  // Every figure the trace from `shooter` toward `aimPoint` would pass
  // through, nearest first: ray intersects the figure's bounds, the path up
  // to it is unobstructed, and (unless friendly fire is on) it is an enemy.
  // Unseen figures are included -- the bullet doesn't care about fog.
  std::vector<AimTraceCandidate> AimTraceCandidates(const Unit& shooter,
                                                    const glm::vec3& aimPoint) const;
  // Everything but the trace itself, for a free-aim burst's tick: the
  // shooter turns to face the aim point (persisting into later rounds'
  // FOV/overwatch), (re)plays the shoot beat, and every hit figure goes
  // down (`hitTargets`, nearest-first). A hit on a figure the shooter's
  // team cannot currently see records a sighting sample -- the one bit of
  // info a connecting blind shot reveals; misses reveal nothing.
  void ApplyAimShot(Unit& shooter, const std::vector<Unit*>& hitTargets,
                    const glm::vec3& aimPoint, float sinceShot);

  // The figure turned toward `point` (for its muzzle position).
  static Unit AimedAt(const Unit& shooter, const glm::vec3& point);
  // Figures a bullet leaving `muzzle` along `dir` passes through (see
  // AimTraceCandidates); `fwd` is the shooter's aimed facing.
  std::vector<AimTraceCandidate> RayTraceCandidates(const Unit& shooter, const glm::vec3& muzzle,
                                                    const glm::vec3& dir,
                                                    const glm::vec3& fwd) const;
  // Distance a bullet along `ray` from `muzzle` flies before a wall, deck,
  // the ground or the range limit stops it.
  float RayReach(const glm::vec3& muzzle, const glm::vec3& ray) const;
  // Shoot beat start/re-trigger; `sinceShot` is how long ago the bullet left.
  static void PlayShootBeat(Unit& shooter, float aimYaw, float sinceShot = 0.0f);
  static bool IsFalling(const Unit& unit);  // Downed and still mid-fall.
  void KnockDown(Unit& target, const glm::vec3& dir, bool blast = false, float push = 1.0f);

  float RollShot();
  // Applies a taken playbook-reaction shot: shooter animation, tracer, plus
  // knockdown if `hit`.
  void ApplyShot(Unit& shooter, Unit& target, bool hit);

  // Fires every bullet due at the current execution clock -- across all
  // bursts, in schedule order, judged against the same snapshot before any
  // hit is applied (mutual shots in the same tick both land). Finished
  // bursts and shots whose shooter died (or whose locked target died
  // before the burst could start) are removed from pendingShots_.
  void ResolvePendingShots();

  void FinishRound();
  bool KnockdownsAdvance() const;  // Falls only progress while executing / after game over.

  // Flag helpers. InitFlag places the flag at Reset; SyncFlag drops it if its
  // carrier has died and refreshes each unit's carryingFlag; a FlagTouch is a
  // figure reaching the flag this tick (arrival = seconds on the execution
  // clock), resolved by GrabFlagFrom.
  struct FlagTouch {
    int unitId = -1;
    float arrival = 0.0f;
  };
  void InitFlag();
  void SyncFlag();
  bool TouchesFlag(const glm::vec3& position) const;
  void CollectStationaryFlagTouches(float arrival, std::vector<FlagTouch>* touches) const;
  void GrabFlagFrom(const std::vector<FlagTouch>& touches);

  // The Executing-mode body of Update(): advances every in-flight move,
  // re-checks held shots, and finishes the round once nothing is in flight.
  void AdvanceExecutingRound(float dtSeconds);

  // (Re)builds navMesh_ over the area `mover` can reach from `origin` (its
  // position, or the end of its planned move chain) in one leg, unless
  // the cached one already covers this figure at this origin.
  void EnsureNavMeshFor(const Unit& mover, const glm::vec3& origin);
  void RefreshMoveFrontier();
  void UpdateCoverPoses(float dtSeconds);
  // True when a living enemy `unit` can see could still land a shot on the
  // chest `unit` would hold in cover pose `poseKind` (1 stand, 2 crouch):
  // the blockers do not cross that shot line, so taking the pose is useless
  // against it. See UpdateCoverPoses.
  bool CoverExposedToSightedEnemy(const Unit& unit, uint8_t poseKind) const;
  // Rebuilds ziplineFrontiers_ (and their navmeshes) for a leg from `origin`.
  void BuildZiplineFrontiers(const Unit& mover, const glm::vec3& origin, float budget);
  // Plans one leg from `from` to `goal`: a plain walk when affordable within
  // the mover's budget, otherwise walk -> ride -> walk over the cheapest
  // zipline. False if neither fits. Fills `rides` (empty for a walk).
  // `budget` (move-cost units) is how far this leg may reach.
  // `ladderOverrun`: a goal past a wall ladder may get the (over-budget)
  // climb towards it instead (NavMesh::FindMovePath, issue #559).
  bool PlanLeg(const Unit& mover, const glm::vec3& from, const glm::vec3& goal,
               std::vector<glm::vec3>* path, std::vector<PathRide>* rides, float budget,
               bool ladderOverrun = false);
  // The other figures' planned movements as moving blockers for the
  // time-aware reach field (issue #267): same inclusion rules as
  // PathOverlapsFigure, sampled every kOverlapStep over the round. Empty
  // trajectories when the overlap check is disabled. `origin` is where the
  // mover starts the leg (figures already overlapping it at t = 0 are
  // exempt, matching the sweep); `distanceOffset` see MovingBlockers.
  // `roundsAhead` picks the round (0 = this one; chained legs see the other
  // figures at that round's planned leg, as FutureLegOverlapsFigure does).
  MovingBlockers BuildMovingBlockers(const Unit& mover, const glm::vec3& origin,
                                     float distanceOffset, size_t roundsAhead = 0) const;
  // True when the overlap rule skips `other`: the mover itself, dead, or a
  // teammate with nothing planned or carried over.
  bool IgnoredByOverlap(const Unit& mover, const Unit& other) const;
  // The movement `other` makes `roundsAhead` (>= 1) rounds from now: its
  // queued leg for that round, or `*standing` set to the one spot it stands
  // on. Null when `other` is ignored by the overlap rule.
  const std::vector<glm::vec3>* OtherLegAt(const Unit& mover, const Unit& other,
                                           size_t roundsAhead,
                                           std::vector<glm::vec3>* standing,
                                           const std::vector<PathRide>** rides) const;
  // Fallback for a walk whose straight path (`plainLeg`, PlanLeg's result)
  // would overlap another figure's planned movement: extracts the
  // time-aware route from the current move frontier's parent grid, pulls it
  // taut as far as the timing allows, and validates it with
  // LegOverlapsFigure. For a goal off the ground it re-routes the stretch
  // up to where `plainLeg` leaves the ground and keeps the climb. False
  // when the frontier has no valid route (the click is then rejected).
  // `roundsAhead` as in FitLegAroundFigures. The extracted lattice route is
  // first pulled taut segment by segment against the blockers' timing
  // (smooth, few corners; issue #431), with the older fixed-lookahead pulls
  // as fallbacks.
  bool PlanDodgeLeg(const Unit& mover, const glm::vec3& goal,
                    const std::vector<glm::vec3>& plainLeg, std::vector<glm::vec3>* outPath,
                    size_t roundsAhead = 0);
  void ClearMoveOverlays();

  // Squad-playbook pass, run once per executing tick after every mover has
  // advanced: for each living figure with a living enemy in its FOV+LOS,
  // looks up its team's table by (moving?, any sighted enemy sees it back?)
  // and shoots the nearest sighted enemy and/or cuts the figure's move short.
  // All reactions are judged against the same snapshot, then applied, so
  // mutual shots both land.
  void ApplyPlaybookReactions(bool roundStart = false);
  // Opens a magazine-long burst at `target` unless `shooter` is already
  // firing a reaction burst or has no rounds left this round.
  void StartReactionBurst(const Unit& shooter, const Unit& target);

  // Reports `event` to the attached recorder once the enclosing public call
  // returns (RAII); nested public calls are swallowed. See InputRecorder.
  class RecordScope {
   public:
    RecordScope(GameLogic* game, InputEvent event);
    ~RecordScope();
    RecordScope(const RecordScope&) = delete;
    RecordScope& operator=(const RecordScope&) = delete;

   private:
    GameLogic* game_;
    InputEvent event_;
    bool outermost_;
  };
  void LogSim(const std::string& message) const;
  void UpdateUnrecorded(float dtSeconds);  // Update()'s body.
  // The recorder pointer deliberately does not survive copying the game.
  struct RecorderRef {
    InputRecorder* ptr = nullptr;
    RecorderRef() = default;
    RecorderRef(const RecorderRef&) {}
    RecorderRef& operator=(const RecorderRef&) { return *this; }
  };
  RecorderRef recorder_;
  int recordDepth_ = 0;

  Scene scene_;
  SquadPlaybook playbooks_[2];  // Indexed by Team; survives Reset().
  // Range-scoped: covers only [origin +/- (MoveBudget + margin)],
  // clipped to the map, not the whole map. Cached per (unit id, position).
  NavMesh navMesh_;
  int navMeshUnitId_ = -1;
  glm::vec3 navMeshOrigin_{0.0f};
  int roundNumber_ = 1;
  std::vector<WorldChange> worldLog_;
  // Planned changes not due yet, in plan order (due times never decrease).
  // `due` is on the match's execution clock (ExecutionClock()).
  struct PendingWorldChange {
    WorldChange change;
    double due = 0.0;
  };
  std::vector<PendingWorldChange> pendingWorld_;
  // Seconds of round execution since the match began: whole rounds played
  // plus the running round's clock. Stands still between rounds.
  double ExecutionClock() const;
  // Stamps and applies `change` now (the body of ApplyWorldChange).
  bool ApplyWorldChangeNow(WorldChange change);
  // Applies the pending changes whose moment the clock has reached.
  void ApplyDueWorldChanges();
  // Copy of the scene taken just before the first logged change, so a
  // shorter/different log (new match, timeline rewind) can be replayed from
  // the start. Empty while the log is.
  std::optional<Scene> pristine_;
  void OnWorldChanged();  // Rebuilds geometry-derived caches.
  bool SyncWorld(const std::vector<WorldChange>& log);
  // Rubble whose chunk is still in flight on the round clock is dormant
  // (RubbleAtRest): no sight or movement blocking until it lands, so a
  // player may knowingly route a figure through a future landing spot.
  bool RubbleAtRestNow(const Obstacle& o) const;
  size_t CountRubbleAtRest() const;
  void RebuildSightObstacles();  // SightObstacles(scene_) minus dormant rubble.
  void RefreshRubbleState();     // Re-derives caches when chunks have landed.
  // Zipline `zipline` was removed mid-match: whoever is riding it falls
  // (knocked down with a drop to the ground below).
  void DropZiplineRiders(int zipline);
  // Standing room at `p`: the ground or a live walk surface within 0.6.
  bool PointSupported(const glm::vec3& p) const;
  // After a world change mid-round: moves whose remaining path lost its
  // footing (a floor hole, a collapsed storey) are rerouted to their
  // destination within the round's remaining budget, or cut short where the
  // footing ends. Fresh rubble is not a reason to reroute (see
  // CrushFiguresUnderDebris: crossing a landing spot is the player's own
  // gamble) -- though a mover that sees a chunk coming into its path stops
  // short of it (StopForVisibleDebris).
  void RecheckActiveMoves();
  bool worldChangedThisTick_ = false;

  // A solid chunk whose body overlaps a figure -- falling onto it, sliding
  // into it, or walked into after it landed this round -- knocks it down.
  void CrushFiguresUnderDebris();
  // Issue #527: a mover that can see a solid chunk (flying, or landed this
  // round) about to occupy its path within the next
  // constants::kDebrisStopLookahead seconds stops where it stands; the rest
  // of the move plan (queued legs, later chain actions) is dropped, as for
  // a take-cover hold. Chunks it cannot see (behind it, occluded) and
  // cosmetic litter never stop it. True when `move` was stopped.
  bool StopForVisibleDebris(ActiveMove& move, Unit& mover);
  size_t rubbleAtRestCount_ = 0;  // Count RebuildSightObstacles() last saw.
  unsigned long long sightRevision_ = 0;
  // Bumped by every RebuildSightObstacles(), i.e. whenever the geometry a
  // grenade flight is simulated against may have changed.
  uint64_t geometryRevision_ = 0;
  struct ThrowCacheEntry {
    int throwerId = -1;
    glm::vec3 from{0.0f};
    glm::vec3 point{0.0f};
    float fuse = 0.0f;
    float blastRadius = 0.0f;
    uint64_t revision = 0;
    ThrowPreview flight;
  };
  mutable std::vector<ThrowCacheEntry> throwCache_;
  std::vector<Obstacle> sightObstacles_;  // See SightObstacles(); rebuilt in Reset.
  std::vector<AABB> obstacleBounds_;  // Retained for compatibility/debug broad-phase inspection.
  // Debug bomb (issue #350): placement/arming state, blast counter for the
  // deterministic explosion seed, and the generator seed it is hashed with.
  std::optional<DebugBomb> debugBomb_;
  float grenadeBlastRadius_ = constants::kGrenadeBlastRadius;
  float grenadeImpulse_ = kDefaultBombImpulse;
  int bombsDetonated_ = 0;
  // Plans and applies a blast's full destruction (collapse, chains, rubble);
  // later-stamped changes wait for the round clock. Shared by bomb and grenade.
  bool ApplyDestructionPlan(const BombSpec& spec);
  // The blast whose immediate changes ApplyDestructionPlan is applying right
  // now (empty otherwise, including delayed follow-ons): a figure whose floor
  // it breaks from below is thrown by it, not just dropped.
  std::optional<BombSpec> applyingBlast_;
  uint32_t matchSeed_ = 0;
  // A figure left without footing by a floor hole or a removed surface (ids
  // `wasOn` stood on the target before the change) falls: knocked down
  // (ragdoll) with a drop to whatever support remains below it. When the hole
  // came from `applyingBlast_` below the figure's floor, the blast throws the
  // figure (away + up, BlastModel) instead of a plain topple.
  void DropFiguresThroughHole(const WorldChange& change, const std::vector<int>& wasOn);

  InputMode mode_ = InputMode::AwaitingSelection;
  std::optional<int> selectedUnitId_;
  std::optional<Team> winner_;
  FlagState flag_;
  std::optional<Team> flagWinner_;  // Set by a win-on-grab pickup until FinishRound.

  std::vector<glm::vec3> movePreviewPath_;
  bool movePreviewValid_ = false;
  bool movePreviewBlocked_ = false;
  // HoverGround memo key: the preview stands until one of its inputs moves
  // (unit -1 = no valid preview cached). See HoverGround.
  int hoverKeyUnit_ = -1;
  glm::vec3 hoverKeyFrom_{0.0f};
  glm::vec3 hoverKeyPoint_{0.0f};
  int hoverKeyRevision_ = -1;
  ReachField moveFrontier_;
  // Which leg moveFrontier_ (and ziplineFrontiers_) was computed for: a
  // click on that leg must land inside it (InsideMoveFrontier).
  int frontierUnitId_ = -1;
  glm::vec3 frontierOrigin_{0.0f};
  size_t frontierRoundsAhead_ = 0;
  CoverMap moveCover_;  // Cover per moveFrontier_ node (issue #290); UI reads only.
  bool moveFrontierEnabled_ = true;
  bool moveRangeGate_ = true;
  bool overlapCheckEnabled_ = true;
  int frontierRevision_ = 0;  // Stamped into recomputed fields (ReachField::revision).
  std::vector<ZiplineFrontier> ziplineFrontiers_;
  std::vector<LadderMark> ladderMarks_;
  std::vector<NavMesh> ziplineMeshes_;  // Parallel to ziplineFrontiers_: mesh around each exit.
  int ziplineUnitId_ = -1;
  glm::vec3 ziplineOrigin_{0.0f};
  float ziplineBudget_ = -1.0f;
  std::vector<PathRide> movePreviewRides_;

  // One committed throw's grenade (simulator side): the whole flight is
  // fixed at commit (SimulateThrow), execution just follows it by time.
  struct ActiveGrenade {
    int throwerId = -1;
    Team team = Team::Blue;
    ThrowPreview flight;
    bool exploded = false;
    // Execution time of the release (the throw action's start). A grenade
    // still in flight at the 5 s mark carries over into the next round
    // (issue #513) with launchAt moved back by a round, so it goes negative.
    float launchAt = 0.0f;
    bool debug = false;  // Debug-menu grenade: throwerId < 0, spares nobody.
  };
  struct DebugGrenadeLaunch {
    glm::vec3 origin{0.0f};
    glm::vec3 direction{0.0f, 0.0f, 1.0f};
  };
  std::vector<DebugGrenadeLaunch> debugGrenades_;  // Queued, launch at the next commit.
  // Detonates `grenade` where its flight ends: records the Explosion and
  // applies the blast kills at this tick's figure positions.
  void DetonateGrenade(const ActiveGrenade& grenade);
  // Rebuilds grenadeViews_ (the renderable in-flight positions) from
  // activeGrenades_ at the current execution clock.
  void RefreshGrenadeViews();

  // Every figure's in-flight planned move / not-yet-fired planned shot for
  // the executing round, valid only while mode_ == Executing; empty once
  // the round finishes.
  std::vector<ActiveMove> activeMoves_;
  std::vector<ActivePeek> activePeeks_;
  std::vector<ActiveChain> chains_;
  std::optional<int> appendUnit_;  // "then..." armed for this (selected) figure.
  bool appendWritten_ = false;     // ...and the appended action is already recorded.
  std::vector<PendingShot> pendingShots_;
  std::vector<ActiveGrenade> activeGrenades_;  // Simulator only; empty on a follower.
  std::vector<GameSnapshot::Grenade> grenadeViews_;  // What Grenades() returns.
  std::vector<Explosion> explosions_;
  // Unit ids a burst opened fire on this tick (take-cover trigger queue)
  // and the ids already diverted this round (one dive per figure per round).
  std::vector<int> underFireThisTick_;
  std::vector<int> tookCoverThisRound_;
  // Rounds left in each figure's magazine for reaction fire this round.
  std::map<int, int> reactionAmmo_;
  // When each figure's reaction burst may next fire: a dropped burst (target
  // down or out of view) hands its trigger pace to the next one, so retargeting
  // never beats the weapon's interval.
  std::map<int, float> reactionNextShotAt_;
  // Execution clock: seconds since the executing round's commit. Bursts
  // schedule their shots against it; only the [0, kRoundDuration) window
  // fires (issue #140).
  float executionElapsed_ = 0.0f;
  std::mt19937 shotRng_{0x5eedu};
  std::function<float()> shotRollSource_;
  // Free-aim state: the unconfirmed "+" marker (planning-local, never
  // serialized -- like the selection) and the friendly fire config flag.
  std::optional<AimPreview> aimPreview_;
  std::optional<int> lockPreviewId_;  // Staged lock-on target, not yet confirmed.
  void CommitLockedShot(Unit& shooter, int targetId);
  // Burst size the shot-level bar has dialed in for the aim in progress
  // (planning-local, like aimPreview_); folded into the plan on record.
  int plannedShots_ = 1;
  // Airburst fuse of the throw being aimed (issue #513), planning-local
  // like plannedShots_; 0 = the full fuse.
  float throwFuse_ = 0.0f;
  bool friendlyFire_ = constants::kFriendlyFireDefault;
  // Ids of figures a simulating peer reports as mid-move (ImportState only;
  // a follower has no activeMoves_ of its own).
  std::vector<int> mirroredMoving_;

  // Sighting memory, indexed [viewing team][target unit id].
  std::vector<std::vector<EnemySighting>> sightings_[2];
  std::vector<LastContact> contacts_[2];  // Indexed [viewing team][enemy id]; survives turns.
  void FoldSightingsIntoContacts();
  std::vector<Tracer> tracers_;
  void RecordTracer(const Unit& shooter, const glm::vec3& from, const glm::vec3& to,
                    float age = 0.0f);
  void ClearSightings();
  static constexpr float kNeverExecuted = 1.0e6f;  // fadeClock_ before any turn has played.
  bool wasExecuting_ = false;
  // Replay-ghost mode state (see SetReplayGhostMode).
  bool replayGhosts_ = false;
  float replayClock_ = 0.0f;           // Free-running seconds; stamps ghosts/tracers.
  std::vector<Tracer> replayTracers_;  // Absorbed from tracers_, `at` = replayClock_ stamp.
  size_t replayTracersSeen_ = 0;       // Imported tracers of the current turn already absorbed.
  int replayTracerRound_ = -1;
  void StepReplayGhosts(float dtSeconds);
  float fadeClock_ = 0.0f;  // Seconds since the last turn finished executing.
  std::vector<bool> sightedLastFrame_[2];
  std::vector<float> sightingTimer_[2];
  // Last spot each team saw each dead opponent's body; indexed [team][id].
  std::vector<std::optional<DeadMark>> deadMarks_[2];
  void UpdateDeadMarks(Team viewer, const TeamVisibility& visibility);
  std::vector<glm::vec3> lastUnitPosition_;  // Previous frame's position per unit id.
  bool hasLastUnitPosition_ = false;
};

}  // namespace tactics
