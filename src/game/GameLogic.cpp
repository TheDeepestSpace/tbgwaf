#include "game/GameLogic.h"
#include "game/BlastModel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

#include "game/ActionChain.h"
#include "game/Collapse.h"
#include "game/Geometry.h"
#include "game/Raycast.h"

namespace tactics {

namespace {

float PathLength(const std::vector<glm::vec3>& path) {
  float length = 0.0f;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    length += glm::distance(path[i], path[i + 1]);
  }
  return length;
}

// Deterministic fixed-step sweep: do two figures, each on its own path, come
// closer than two agent radii (and overlap vertically) at the same time?
// Pairs that already overlap at t = 0 are ignored (nothing to be done).
constexpr float kOverlapStep = 1.0f / 40.0f;
// Safety margin added to the reach field's blocker radius over the sweep's
// two-agent-radii threshold, absorbing the field's coarser space-time
// sampling so a route the field accepts also passes the 1/40 s sweep.
constexpr float kDodgeMargin = 0.1f;
bool FiguresClose(const glm::vec3& a, const glm::vec3& b) {
  return glm::length(glm::vec2(a.x - b.x, a.z - b.z)) < 2.0f * constants::kAgentRadius &&
         std::abs(a.y - b.y) < constants::kUnitHeight;
}
bool TrajectoriesOverlap(const std::vector<glm::vec3>& a, const std::vector<glm::vec3>& b) {
  if (a.empty() || b.empty()) return false;
  if (FiguresClose(a.front(), b.front())) return false;  // Already overlapping at t = 0.
  const size_t n = std::min(a.size(), b.size());
  for (size_t i = 1; i < n; ++i) {
    if (FiguresClose(a[i], b[i])) return true;
  }
  return false;
}

// The same sweep for two bare legs that start together (later rounds).
bool PathsOverlap(const std::vector<glm::vec3>& pathA, const std::vector<PathRide>& ridesA,
                  float speedA, const std::vector<glm::vec3>& pathB,
                  const std::vector<PathRide>& ridesB, float speedB) {
  if (FiguresClose(PathPositionAt(pathA, ridesA, speedA, 0.0f),
                   PathPositionAt(pathB, ridesB, speedB, 0.0f))) {
    return false;
  }
  for (float t = kOverlapStep; t <= constants::kRoundDuration + 1e-4f; t += kOverlapStep) {
    if (FiguresClose(PathPositionAt(pathA, ridesA, speedA, t),
                     PathPositionAt(pathB, ridesB, speedB, t))) {
      return true;
    }
  }
  return false;
}

int OverlapSamples() {
  return static_cast<int>(std::lround(constants::kRoundDuration / kOverlapStep)) + 1;
}

// Over-budget chains arriving from a peer (issue #399): an action that
// would start at or after the 5 s mark is dropped with everything after it,
// and so is a move that does not fit what is left (a move's range is the
// remaining budget; only a peek or burst may run past the mark).
void ClampChainToBudget(Unit* unit) {
  float clock = CarrySeconds(*unit);
  std::vector<PlannedAction> kept;
  bool cut = false;
  auto Keep = [&](const PlannedAction& a) {
    if (cut) return false;
    if (!IsChainAction(a)) return true;
    const float d = ActionSeconds(*unit, a);
    if (clock >= kTurnBudgetSeconds - kChainEpsilon ||
        (a.type == PlannedActionType::Move && clock + d > kTurnBudgetSeconds + kChainEpsilon)) {
      cut = true;
      return false;
    }
    clock += d;
    return true;
  };
  for (const PlannedAction& a : unit->planPrefix) {
    if (Keep(a)) kept.push_back(a);
  }
  const bool planKept = Keep(unit->plan);
  unit->planPrefix = std::move(kept);
  if (!planKept) unit->plan = PlannedAction{};
  NormalizeChain(unit);
}

// Every place that rewrites a plan's legs keeps the parallel ride lists in step.
void ClearPlannedMove(PlannedAction* plan) {
  plan->movePath.clear();
  plan->moveRides.clear();
  plan->queuedLegs.clear();
  plan->queuedLegRides.clear();
}

float FinalYaw(const std::vector<glm::vec3>& path, float fallback) {
  for (size_t i = path.size(); i-- > 1;) {
    const glm::vec3 delta = path[i] - path[i - 1];
    if (glm::length(glm::vec2(delta.x, delta.z)) > 1e-4f) return std::atan2(delta.z, delta.x);
  }
  return fallback;
}

// Facing a figure ends a move with. On a cover tile (flat or tactical) it is
// forced to put its back to the blocker; elsewhere it keeps the walk
// direction. *forced reports whether cover decided it.
// An attack position (issue #369) is not forced: the figure faces the
// obstacle by default and the player may turn it within the arc
// (SetPlannedMoveFacing clamps).
float EndFacing(const std::vector<Obstacle>& obstacles, const std::vector<glm::vec3>& path,
                float fallback, bool* forced = nullptr) {
  if (!path.empty()) {
    float normal = 0.0f;
    if (ClassifyAttackPosition(obstacles, path.back(), &normal)) {
      if (forced) *forced = false;
      return std::remainder(normal, 2.0f * 3.14159265358979f);
    }
    float yaw = 0.0f;
    if (ClassifyCover(obstacles, path.back(), &yaw).kind != CoverKind::None) {
      if (forced) *forced = true;
      return std::remainder(yaw + 3.14159265358979f, 2.0f * 3.14159265358979f);
    }
  }
  if (forced) *forced = false;
  return FinalYaw(path, fallback);
}

// How far a figure may stand from the start of its next chained leg and
// still walk it (wire rounding on a mirror; the sim ends a leg exactly on
// its last point).
constexpr float kLegAnchorTolerance = 0.1f;

// Round end for a multi-round route (issue #470): `plan` holds what is left
// of it (queued legs only; the leg that just ran is gone) and the next leg
// becomes the figure's move. Legs are planned end to end, so the next one
// starts where the last one was meant to finish: a figure that is not
// standing there (its walk was cut short -- a playbook stop, a lost
// zipline, a collapsed floor) cannot walk it, and the whole rest of the
// route is dropped for re-planning rather than armed from a stale start.
// Returns true when a leg was armed.
bool ArmNextLeg(const std::vector<Obstacle>& sightObstacles, const glm::vec3& position,
                float facingYaw, bool alive, PlannedAction* plan) {
  if (plan->queuedLegs.empty()) return false;
  const std::vector<glm::vec3>& next = plan->queuedLegs.front();
  if (!alive || next.empty() || glm::distance(next.front(), position) > kLegAnchorTolerance) {
    *plan = PlannedAction{};
    return false;
  }
  plan->type = PlannedActionType::Move;
  plan->queuedLegRides.resize(plan->queuedLegs.size());
  plan->movePath = std::move(plan->queuedLegs.front());
  plan->moveRides = std::move(plan->queuedLegRides.front());
  plan->queuedLegs.erase(plan->queuedLegs.begin());
  plan->queuedLegRides.erase(plan->queuedLegRides.begin());
  plan->endFacingYaw = EndFacing(sightObstacles, plan->movePath, facingYaw);
  // Like the facing, the armed leg's look resets to the default (level);
  // the owner re-tilts it before committing if wanted (issue #370).
  plan->endFacingPitch = 0.0f;
  return true;
}

void StorePlan(const PlannedAction& plan, GameSnapshot::UnitState* u) {
  u->planType = plan.type;
  u->planShootTargetId = plan.shootTargetId;
  u->planHasAimPoint = plan.hasAimPoint;
  u->planAimPoint = plan.aimPoint;
  u->planShots = plan.shots;
  u->planPeekSide = plan.peekSide;
  u->planThrowFuse = plan.throwFuse;
  u->planPath = plan.movePath;
  u->planQueuedLegs = plan.queuedLegs;
  u->planRides = plan.moveRides;
  u->planQueuedLegRides = plan.queuedLegRides;
  u->planEndFacingYaw = plan.endFacingYaw;
  u->planEndFacingPitch = plan.endFacingPitch;
}

}  // namespace

std::optional<Team> CheckWinner(const std::vector<Unit>& units) {
  bool blueAlive = false, redAlive = false;
  for (const auto& unit : units) {
    if (!unit.alive) continue;
    if (unit.team == Team::Blue) blueAlive = true;
    if (unit.team == Team::Red) redAlive = true;
  }
  if (blueAlive && !redAlive) return Team::Blue;
  if (redAlive && !blueAlive) return Team::Red;
  return std::nullopt;
}

namespace {

// Earliest fraction t in [0,1] along p0->p1 at which the XZ distance to
// `center` is within `radius` (0 if p0 already is); false if the segment
// never gets that close.
bool SegmentEntersDisc(const glm::vec3& p0, const glm::vec3& p1, const glm::vec3& center,
                       float radius, float* outT) {
  const glm::vec2 a(p0.x - center.x, p0.z - center.z);
  const glm::vec2 v(p1.x - p0.x, p1.z - p0.z);
  const float c = glm::dot(a, a) - radius * radius;
  if (c <= 0.0f) {
    *outT = 0.0f;
    return true;
  }
  const float qa = glm::dot(v, v);
  if (qa < 1e-12f) return false;
  const float qb = 2.0f * glm::dot(v, a);
  const float disc = qb * qb - 4.0f * qa * c;
  if (disc < 0.0f) return false;
  const float t = (-qb - std::sqrt(disc)) / (2.0f * qa);
  if (t < 0.0f || t > 1.0f) return false;
  *outT = t;
  return true;
}

}  // namespace

void GameLogic::Reset() { Reset(BuildDefaultScene()); }

void GameLogic::Reset(Scene scene) {
  RecordScope record(this, InputEvent{InputEvent::Op::Reset});
  scene_ = std::move(scene);
  obstacleBounds_ = ObstacleBounds(scene_.obstacles);
  RebuildSightObstacles();
  // On hilly terrain every figure stands on the sampled ground, so scenario
  // files can place units by XZ alone. Flat scenes (empty field) keep their
  // authored Y (e.g. crate-top starts).
  if (!scene_.ground.Empty()) {
    for (Unit& unit : scene_.units) {
      // Y=0 is the scenario shorthand for "place on terrain". Preserve an
      // explicitly authored elevated Y so a stacked surface above hilly
      // ground is not collapsed onto the heightfield during Reset/import.
      if (std::fabs(unit.position.y) < 1e-4f) {
        unit.position.y = scene_.ground.HeightAt(unit.position.x, unit.position.z);
      }
    }
  }
  navMesh_ = NavMesh();
  navMeshUnitId_ = -1;
  worldLog_.clear();  // A new match starts from the seeded map.
  pendingWorld_.clear();
  pristine_.reset();
  debugBomb_.reset();
  debugGrenades_.clear();
  bombsDetonated_ = 0;
  roundNumber_ = 1;

  mode_ = InputMode::AwaitingSelection;
  selectedUnitId_.reset();
  winner_.reset();
  ClearMoveOverlays();
  flagWinner_.reset();
  InitFlag();
  PlaceArtifacts();
  chains_.clear();
  DisarmAppend();
  activeMoves_.clear();
  activePeeks_.clear();
  pendingShots_.clear();
  activeGrenades_.clear();
  grenadeViews_.clear();
  explosions_.clear();
  underFireThisTick_.clear();
  tookCoverThisRound_.clear();
  mirroredMoving_.clear();
  aimPreview_.reset();
  lockPreviewId_.reset();
  plannedShots_ = 1;
  throwFuse_ = 0.0f;
  executionElapsed_ = 0.0f;

  ResetSightingMemory();
}

void GameLogic::ResetSightingMemory() {
  const size_t unitSlots = scene_.units.size();
  for (int t = 0; t < 2; ++t) {
    sightings_[t].assign(unitSlots, {});
    contacts_[t].assign(unitSlots, {});
    sightedLastFrame_[t].assign(unitSlots, false);
    sightingTimer_[t].assign(unitSlots, 0.0f);
  }
  for (auto& memory : artifactMemory_) memory.clear();
  lastUnitPosition_.assign(unitSlots, glm::vec3(0.0f));
  hasLastUnitPosition_ = false;
  wasExecuting_ = false;
  fadeClock_ = kNeverExecuted;  // Nothing to show until a turn has played.
  tracers_.clear();
  replayTracers_.clear();
  replayTracersSeen_ = 0;
  replayTracerRound_ = -1;
}

void GameLogic::ClearSightings() {
  for (int t = 0; t < 2; ++t) {
    for (auto& list : sightings_[t]) list.clear();
    sightedLastFrame_[t].assign(sightedLastFrame_[t].size(), false);
  }
}

void GameLogic::RestartGhostPlayback(bool keepFading) {
  if (keepFading) {
    // Existing ghosts/bullets live out their hold+fade; only re-arm sampling.
    for (int t = 0; t < 2; ++t) sightedLastFrame_[t].assign(sightedLastFrame_[t].size(), false);
  } else {
    ClearSightings();
    replayTracers_.clear();
    replayTracersSeen_ = 0;
    replayTracerRound_ = -1;
  }
  wasExecuting_ = mode_ == InputMode::Executing;
  fadeClock_ = wasExecuting_ ? 0.0f : kNeverExecuted;
}

float GameLogic::GhostAlpha(float at) const {
  if (replayGhosts_) {
    const float over = replayClock_ - at - constants::kReplayGhostHold;
    return 1.0f - glm::clamp(over / constants::kGhostFadeDuration, 0.0f, 1.0f);
  }
  if (mode_ == InputMode::Executing) return 1.0f;
  return 1.0f - glm::clamp((fadeClock_ - at) / constants::kGhostFadeDuration, 0.0f, 1.0f);
}

float GameLogic::TracerAge(const Tracer& tracer) const {
  return replayGhosts_ ? replayClock_ - tracer.at : tracer.age;
}

float GameLogic::TracerAlphaForAge(float age) {
  return 1.0f - glm::clamp(age / constants::kReplayTracerLife, 0.0f, 1.0f);
}

float GameLogic::TracerAlpha(const Tracer& tracer) const {
  return TracerAlphaForAge(TracerAge(tracer));
}

void GameLogic::StepReplayGhosts(float dtSeconds) {
  replayClock_ += dtSeconds;
  // Bullets imported with the frame: absorb the new ones, stamped by when
  // they were fired on the replay clock, so they outlive the turn change.
  if (roundNumber_ != replayTracerRound_ || tracers_.size() < replayTracersSeen_) {
    replayTracersSeen_ = 0;
    replayTracerRound_ = roundNumber_;
  }
  for (; replayTracersSeen_ < tracers_.size(); ++replayTracersSeen_) {
    Tracer t = tracers_[replayTracersSeen_];
    t.at = replayClock_ - t.age;
    replayTracers_.push_back(t);
  }
  replayTracers_.erase(std::remove_if(replayTracers_.begin(), replayTracers_.end(),
                                      [&](const Tracer& t) { return TracerAlpha(t) <= 0.0f; }),
                       replayTracers_.end());
  for (auto& perUnit : sightings_) {
    for (auto& list : perUnit) {
      list.erase(std::remove_if(list.begin(), list.end(),
                                [&](const EnemySighting& s) { return GhostAlpha(s.at) <= 0.0f; }),
                 list.end());
    }
  }
}

void GameLogic::RecordTracer(const Unit& shooter, const glm::vec3& from, const glm::vec3& to,
                             float age) {
  const float at = mode_ == InputMode::Executing ? std::max(0.0f, executionElapsed_ - age) : 0.0f;
  tracers_.push_back(Tracer{shooter.team, from, to, at, age});

  // A shot passing close to an opposing figure tells that team where the
  // shooter is, even if the shooter was never seen.
  const int t = 1 - static_cast<int>(shooter.team);
  if (shooter.id < 0 || static_cast<size_t>(shooter.id) >= contacts_[t].size()) return;
  const glm::vec3 seg = to - from;
  const float segLen2 = glm::dot(seg, seg);
  for (const Unit& unit : scene_.units) {
    if (!unit.alive || unit.team == shooter.team) continue;
    const float u = segLen2 > 1e-6f
                        ? std::clamp(glm::dot(unit.position - from, seg) / segLen2, 0.0f, 1.0f)
                        : 0.0f;
    if (glm::length(unit.position - (from + seg * u)) > 2.0f) continue;
    LastContact& m = contacts_[t][shooter.id];
    if (m.round < roundNumber_) {
      m.position = from;
      m.moveDirection = glm::vec3(0.0f);
      m.round = roundNumber_;
    }
    m.firedAtUs = true;
    m.firedRound = roundNumber_;
    break;
  }
}

void GameLogic::FoldSightingsIntoContacts() {
  // Called when a turn starts, before sightings are wiped: the sightings belong
  // to the round that just finished.
  const int round = roundNumber_ - 1;
  for (int t = 0; t < 2; ++t) {
    for (size_t id = 0; id < sightings_[t].size() && id < contacts_[t].size(); ++id) {
      if (sightings_[t][id].empty()) continue;
      const EnemySighting& s = sightings_[t][id].back();
      LastContact& m = contacts_[t][id];
      if (m.round > round) continue;
      m.position = s.position;
      m.moveDirection = s.moveDirection;
      m.round = round;
    }
  }
}

std::optional<GameLogic::LastContact> GameLogic::LastKnownContact(Team viewingTeam,
                                                                  int enemyId) const {
  const int t = static_cast<int>(viewingTeam);
  if (enemyId < 0 || static_cast<size_t>(enemyId) >= contacts_[t].size()) return std::nullopt;
  std::optional<LastContact> best;
  if (contacts_[t][enemyId].round >= 0) best = contacts_[t][enemyId];
  const auto& samples = sightings_[t][enemyId];
  const int sightRound = mode_ == InputMode::Executing ? roundNumber_ : roundNumber_ - 1;
  if (!samples.empty() && (!best || best->round <= sightRound)) {
    LastContact c = best.value_or(LastContact{});
    c.position = samples.back().position;
    c.moveDirection = samples.back().moveDirection;
    c.round = sightRound;
    best = c;
  }
  if (!best || roundNumber_ - best->round > kContactMemoryRounds) return std::nullopt;
  return best;
}

const std::vector<GameLogic::EnemySighting>& GameLogic::Sightings(Team viewingTeam,
                                                                  int targetUnitId) const {
  static const std::vector<EnemySighting> kEmpty;
  const auto& perUnit = sightings_[static_cast<int>(viewingTeam)];
  if (targetUnitId < 0 || static_cast<size_t>(targetUnitId) >= perUnit.size()) return kEmpty;
  return perUnit[targetUnitId];
}

GameLogic::EnemySighting GameLogic::CaptureSighting(const Unit& unit) {
  EnemySighting s;
  s.position = unit.position;
  s.facingYaw = unit.facingYaw;
  s.walkPhase = unit.walkPhase;
  s.walkBlend = unit.walkBlend;
  s.traversal = unit.traversal;
  s.climbBlend = unit.climbBlend;
  s.idleElapsed = unit.idleElapsed;
  s.alive = unit.alive;
  s.knockdownElapsed = unit.knockdownElapsed;
  s.knockdownAxis = unit.knockdownAxis;
  return s;
}

void GameLogic::RecordFirstSight(Team viewer, const Unit& target) {
  const int t = static_cast<int>(viewer);
  if (target.id < 0 || static_cast<size_t>(target.id) >= sightings_[t].size() ||
      sightedLastFrame_[t][target.id] || !ComputeVisibility(viewer).UnitVisible(target.id)) {
    return;
  }
  sightedLastFrame_[t][target.id] = true;
  sightingTimer_[t][target.id] = 0.0f;
  EnemySighting s = CaptureSighting(target);
  s.at = replayGhosts_ ? replayClock_ : mode_ == InputMode::Executing ? executionElapsed_ : 0.0f;
  sightings_[t][target.id].push_back(s);
}

void GameLogic::UpdateSightingMemory(float dtSeconds) {
  const bool executing = mode_ == InputMode::Executing;
  if (replayGhosts_) StepReplayGhosts(dtSeconds);
  if (executing && !wasExecuting_ && !replayGhosts_) {
    // A new turn starts: last turn's ghosts are gone, entries re-sample.
    ClearSightings();
  }
  if (executing) {
    fadeClock_ = 0.0f;
  } else {
    // The turn just ended: fading starts now, so the tick that ended it adds nothing.
    fadeClock_ = wasExecuting_ ? 0.0f : std::min(fadeClock_ + dtSeconds, kNeverExecuted);
  }
  wasExecuting_ = executing;
  for (int t = 0; t < 2; ++t) {
    const Team viewer = static_cast<Team>(t);

    const TeamVisibility visibility = ComputeVisibility(viewer);
    for (const Unit& unit : scene_.units) {
      if (unit.team == viewer || unit.id < 0 ||
          static_cast<size_t>(unit.id) >= sightings_[t].size()) {
        continue;
      }
      const bool visible = visibility.UnitVisible(unit.id);
      bool sample = false;
      if (visible && !sightedLastFrame_[t][unit.id]) {
        sample = true;  // Just entered FOV: record immediately.
        sightingTimer_[t][unit.id] = 0.0f;
      } else if (visible) {
        sightingTimer_[t][unit.id] += dtSeconds;
        if (sightingTimer_[t][unit.id] >= constants::kSightingSampleInterval) {
          sightingTimer_[t][unit.id] =
              std::fmod(sightingTimer_[t][unit.id], constants::kSightingSampleInterval);
          // Skip stationary figures: stacked identical ghosts brighten via blending.
          const auto& existing = sightings_[t][unit.id];
          sample = existing.empty();
          if (!sample) {
            glm::vec3 delta = unit.position - existing.back().position;
            delta.y = 0.0f;
            // A falling body stays put but its pose keeps changing.
            sample = glm::length(delta) > 1e-4f ||
                     existing.back().alive != unit.alive ||
                     existing.back().knockdownElapsed != unit.knockdownElapsed;
          }
        }
      }
      sightedLastFrame_[t][unit.id] = visible;
      if (!sample) continue;

      EnemySighting s = CaptureSighting(unit);
      s.at = replayGhosts_ ? replayClock_ : executing ? executionElapsed_ : 0.0f;
      if (hasLastUnitPosition_) {
        glm::vec3 delta = unit.position - lastUnitPosition_[unit.id];
        delta.y = 0.0f;
        if (glm::length(delta) > 1e-4f) s.moveDirection = glm::normalize(delta);
      }
      sightings_[t][unit.id].push_back(s);
    }
    // Artifact memory: a loose ball seen once stays known (at its last seen
    // spot) until somebody picks it up.
    artifactMemory_[t].resize(artifacts_.size());
    for (size_t i = 0; i < artifacts_.size(); ++i) {
      if (artifacts_[i].carrierId >= 0) {
        artifactMemory_[t][i].known = false;
      } else if (ArtifactVisibleTo(viewer, i)) {
        artifactMemory_[t][i] = {true, artifacts_[i].position};
      }
    }
  }
  for (const Unit& unit : scene_.units) {
    if (unit.id >= 0 && static_cast<size_t>(unit.id) < lastUnitPosition_.size()) {
      lastUnitPosition_[unit.id] = unit.position;
    }
  }
  hasLastUnitPosition_ = true;
}

void GameLogic::EnsureNavMeshFor(const Unit& mover, const glm::vec3& origin) {
  if (navMeshUnitId_ == mover.id && navMeshOrigin_ == origin) return;

  // Include the far end of a link whose take-off sits at the edge of the
  // walking range, so it is generated (and then priced out) consistently.
  const float reach = mover.runSpeed * constants::kRoundDuration +
                      kMaxJumpGap + 3.0f * constants::kAgentRadius;
  const float half = scene_.mapHalfExtent;
  NavRegion region;
  region.xMin = std::max(-half, origin.x - reach);
  region.xMax = std::min(half, origin.x + reach);
  region.zMin = std::max(-half, origin.z - reach);
  region.zMax = std::min(half, origin.z + reach);
  // Rubble whose chunk is still in flight does not block: the player may
  // route through the landing spot (and eat the chunk) -- planning ahead
  // around the falling debris is the player's own job.
  bool anyDormant = false;
  for (const Obstacle& o : scene_.obstacles) {
    anyDormant |= !o.dead && o.kind == ObstacleKind::Rubble && !RubbleAtRestNow(o);
  }
  if (anyDormant) {
    std::vector<Obstacle> obstacles = scene_.obstacles;
    for (Obstacle& o : obstacles) {
      if (!o.dead && o.kind == ObstacleKind::Rubble && !RubbleAtRestNow(o)) o.dead = true;
    }
    navMesh_.Build(obstacles, region, constants::kAgentRadius, &scene_.ground,
                   &scene_.walkSurfaces, &scene_.terrainTunnels);
  } else {
    navMesh_.Build(scene_.obstacles, region, constants::kAgentRadius, &scene_.ground,
                   &scene_.walkSurfaces, &scene_.terrainTunnels);
  }
  navMesh_.PrepareTraversals(scene_.obstacles, origin, mover.runSpeed,
                             mover.runSpeed * constants::kRoundDuration);
  navMeshUnitId_ = mover.id;
  navMeshOrigin_ = origin;
}

GameSnapshot GameLogic::ExportState() const {
  GameSnapshot snap;
  for (const auto& unit : scene_.units) {
    GameSnapshot::UnitState u;
    u.id = unit.id;
    u.position = unit.position;
    u.facingYaw = unit.facingYaw;
    u.turnLag = unit.turnLag;
    u.alive = unit.alive;
    StorePlan(unit.plan, &u);
    u.facingPitch = unit.facingPitch;
    u.knockdownAxis = unit.knockdownAxis;
    u.knockdownElapsed = unit.knockdownElapsed;
    u.knockdownImpacts = unit.knockdownImpacts;
    u.knockdownDrop = unit.knockdownDrop;
    u.knockdownVelocity = unit.knockdownVelocity;
    u.walkPhase = unit.walkPhase;
    u.walkBlend = unit.walkBlend;
    u.climbBlend = unit.climbBlend;
    u.idleElapsed = unit.idleElapsed;
    u.shootElapsed = unit.shootElapsed;
    u.shootAimYaw = unit.shootAimYaw;
    u.traversal = unit.traversal;
    u.rideTravel = unit.alive ? unit.rideTravel : unit.knockdownRideTravel;
    u.rideLength = unit.rideLength;
    u.rideSlope = unit.rideSlope;
    u.grabElapsed = unit.grabElapsed;
    u.throwElapsed = unit.throwElapsed;
    u.peekElapsed = unit.peekElapsed;
    u.peekYaw = unit.peekYaw;
    u.peekLean = unit.peekLean;
    u.peekLegYaw = unit.peekLegYaw;
    u.peekWallYaw = unit.peekWallYaw;
    u.moving = IsUnitMoving(unit.id);
    u.grenades = unit.grenades;
    u.coverKind = unit.coverKind;
    u.coverTileKind = unit.coverTileKind;
    u.coverYaw = unit.coverYaw;
    u.coverBlend = unit.coverBlend;
    u.planPrefix = unit.planPrefix;
    u.carry = unit.carry;
    snap.units.push_back(std::move(u));
  }
  snap.tracers = tracers_;
  snap.grenades = grenadeViews_;
  snap.explosions = explosions_;
  snap.playbooks[0] = playbooks_[0];
  snap.playbooks[1] = playbooks_[1];
  snap.mode = mode_;
  snap.roundNumber = roundNumber_;
  snap.executionElapsed = executionElapsed_;
  snap.winner = winner_ ? static_cast<int>(*winner_) : -1;
  snap.artifacts = artifacts_;
  snap.flag = flag_;
  if (flag_.carrierId >= 0) snap.flag.position = FlagPosition();
  snap.world = worldLog_;
  return snap;
}

Scene GameLogic::BaseScene() const { return pristine_ ? *pristine_ : scene_; }

void GameLogic::OnWorldChanged() {
  obstacleBounds_ = ObstacleBounds(scene_.obstacles);
  RebuildSightObstacles();
  navMesh_ = NavMesh();
  navMeshUnitId_ = -1;
  ClearMoveOverlays();
  // A changed sill need not change support at either end of its link.
  // Check the generated edges themselves as well as the floor checks.
  if (mode_ != InputMode::Executing) {
    for (Unit& unit : scene_.units) {
      if (!unit.alive) continue;
      if (unit.traversal.Active() && !LinksIntact(unit, {{0, -1, unit.traversal}}, 0)) {
        KnockDown(unit, unit.FacingDirection());
        unit.plan = {};
      }
      if (!LinksIntact(unit, unit.plan.moveRides, 0)) unit.plan = {};
      for (const auto& leg : unit.plan.queuedLegRides) {
        if (LinksIntact(unit, leg, 0)) continue;
        ClearQueuedLegs(unit.id);
        break;
      }
    }
  }
  movePreviewValid_ = false;
}

bool GameLogic::RubbleAtRestNow(const Obstacle& o) const {
  // Game over leaves the round counter on the last round, which has played
  // out: its chunks have landed. Without this a rebuilt cache (a snapshot
  // import) sees through rubble the simulating side already blocks on.
  if (mode_ == InputMode::GameOver && o.kind == ObstacleKind::Rubble &&
      o.rubble.landRound <= roundNumber_) {
    return true;
  }
  return RubbleAtRest(o, roundNumber_, mode_ == InputMode::Executing, executionElapsed_);
}

size_t GameLogic::CountRubbleAtRest() const {
  size_t count = 0;
  for (const Obstacle& o : scene_.obstacles) {
    if (!o.dead && o.kind == ObstacleKind::Rubble && RubbleAtRestNow(o)) ++count;
  }
  return count;
}

void GameLogic::RebuildSightObstacles() {
  static unsigned long long nextRevision = 0;
  sightRevision_ = ++nextRevision;
  sightObstacles_ = tactics::SightObstacles(scene_);
  // A chunk still in flight blocks no sight at its future landing spot --
  // otherwise planning paints chunk-shaped holes in the visibility overlay,
  // silently previewing where everything will land.
  sightObstacles_.erase(std::remove_if(sightObstacles_.begin(), sightObstacles_.end(),
                                       [this](const Obstacle& o) {
                                         return !o.dead && o.kind == ObstacleKind::Rubble &&
                                                !RubbleAtRestNow(o);
                                       }),
                        sightObstacles_.end());
  rubbleAtRestCount_ = CountRubbleAtRest();
  ++geometryRevision_;
}

void GameLogic::RefreshRubbleState() {
  if (CountRubbleAtRest() == rubbleAtRestCount_) return;
  // A chunk has landed since the caches were derived: from here on it
  // blocks sight and the navmesh like any settled rubble.
  RebuildSightObstacles();
  navMesh_ = NavMesh();
  navMeshUnitId_ = -1;
  ClearMoveOverlays();
  movePreviewValid_ = false;
}

double GameLogic::ExecutionClock() const {
  return static_cast<double>(roundNumber_ - 1) * constants::kRoundDuration +
         (mode_ == InputMode::Executing ? executionElapsed_ : 0.0f);
}

bool GameLogic::ApplyWorldChange(WorldChange change) {
  FlushPendingWorld();
  return ApplyWorldChangeNow(std::move(change));
}

void GameLogic::FlushPendingWorld() {
  // Swapped out first: applying must never re-enter the queue.
  std::vector<PendingWorldChange> pending;
  pending.swap(pendingWorld_);
  for (PendingWorldChange& p : pending) ApplyWorldChangeNow(std::move(p.change));
}

void GameLogic::ApplyDueWorldChanges() {
  if (pendingWorld_.empty()) return;
  const double now = ExecutionClock() + 1e-6;
  size_t due = 0;
  while (due < pendingWorld_.size() && pendingWorld_[due].due <= now) ++due;
  if (due == 0) return;
  std::vector<PendingWorldChange> ready(std::make_move_iterator(pendingWorld_.begin()),
                                        std::make_move_iterator(pendingWorld_.begin() + due));
  pendingWorld_.erase(pendingWorld_.begin(), pendingWorld_.begin() + due);
  for (PendingWorldChange& p : ready) ApplyWorldChangeNow(std::move(p.change));
}

bool GameLogic::ApplyWorldChangeNow(WorldChange change) {
  if (!pristine_) pristine_ = scene_;
  change.id = static_cast<int>(worldLog_.size());
  change.round = roundNumber_;
  // A change may carry a relative delay in `at` (seconds after this moment).
  // A destruction plan's delays are honoured for real -- DebugDetonateBomb
  // queues those changes until the round clock gets there -- so what reaches
  // here with a delay is only a plan applied outside a round, or a direct
  // caller: the scene takes it now and the stamp carries the delay.
  const float delay = std::max(0.0f, change.at);
  change.at = mode_ == InputMode::Executing
                  ? std::min(executionElapsed_ + delay, constants::kRoundDuration)
                  : 0.0f;
  // Captured before the apply kills the surface: who was standing on it.
  std::vector<int> standing;
  if ((change.kind == WorldChangeKind::FloorHole ||
       change.kind == WorldChangeKind::SurfaceRemoved) &&
      change.target >= 0 && change.target < static_cast<int>(scene_.walkSurfaces.size())) {
    const WalkSurface& s = scene_.walkSurfaces[change.target];
    if (!s.dead && s.vertices.size() >= 3) {
      for (const Unit& unit : scene_.units) {
        const glm::vec3& p = unit.position;
        if (unit.alive && SurfaceContainsXZ(s, p.x, p.z) &&
            std::fabs(SurfaceHeightAt(s, p.x, p.z) - p.y) <= 0.5f) {
          standing.push_back(unit.id);
        }
      }
    }
  }
  if (!tactics::ApplyWorldChange(&scene_, change)) {  // Validates before mutating.
    if (worldLog_.empty()) pristine_.reset();
    return false;
  }
  if (!standing.empty()) DropFiguresThroughHole(change, standing);
  if (change.kind == WorldChangeKind::ZiplineRemoved) DropZiplineRiders(change.target);
  if (mode_ == InputMode::Executing) worldChangedThisTick_ = true;
  worldLog_.push_back(std::move(change));
  OnWorldChanged();
  return true;
}

bool GameLogic::DebugRemoveObstacle(int index) {
  WorldChange c;
  c.kind = WorldChangeKind::ObstacleRemoved;
  c.target = index;
  return ApplyWorldChange(std::move(c));
}

void GameLogic::DebugPlaceBomb(const glm::vec3& position, float radius, float impulse) {
  DebugBomb bomb;
  bomb.position = position;
  bomb.radius = std::clamp(radius, 0.5f, 10.0f);
  bomb.impulse = std::clamp(impulse, 0.0f, kMaxBombImpulse);
  bomb.detonateAt = debugBomb_ ? debugBomb_->detonateAt : -1.0f;
  debugBomb_ = bomb;
}

void GameLogic::SetGrenadeBlast(float radius, float impulse) {
  grenadeBlastRadius_ = std::clamp(radius, 0.5f, 10.0f);
  grenadeImpulse_ = std::clamp(impulse, 0.0f, kMaxBombImpulse);
}

bool GameLogic::DebugQueueGrenade(const glm::vec3& origin, const glm::vec3& direction) {
  const float len = glm::length(direction);
  if (!std::isfinite(origin.x) || !std::isfinite(origin.y) || !std::isfinite(origin.z) ||
      !std::isfinite(len) || len < 1e-6f) {
    return false;
  }
  debugGrenades_.push_back({origin, direction / len});
  return true;
}

bool GameLogic::DebugArmBomb(float atSeconds) {
  if (!debugBomb_ || atSeconds < 0.0f) return false;
  debugBomb_->detonateAt = atSeconds;
  return true;
}

bool GameLogic::DebugDetonateBomb() {
  if (!debugBomb_) return false;
  BombSpec spec;
  spec.position = debugBomb_->position;
  spec.radius = debugBomb_->radius;
  spec.impulse = debugBomb_->impulse;
  spec.seed = ExplosionSeed(matchSeed_, roundNumber_, bombsDetonated_);
  // An earlier blast's follow-ons still waiting for their moment happen now:
  // this plan's indices are computed against the scene as it stands.
  FlushPendingWorld();
  const bool executing = mode_ == InputMode::Executing;
  spec.round = roundNumber_;
  spec.at = executing ? executionElapsed_ : 0.0f;
  debugBomb_.reset();
  ++bombsDetonated_;
  if (recorder_.ptr) {
    char buf[192];
    std::snprintf(buf, sizeof buf,
                  "bomb pos=(%.4f,%.4f,%.4f) radius=%.3f impulse=%.3f seed=%u exec=%.4f round=%d",
                  spec.position.x, spec.position.y, spec.position.z, spec.radius, spec.impulse, spec.seed,
                  executionElapsed_, roundNumber_);
    LogSim(buf);
  }
  return ApplyDestructionPlan(spec);
}

bool GameLogic::ApplyDestructionPlan(const BombSpec& spec) {
  const bool executing = mode_ == InputMode::Executing;
  bool any = false;
  // The plan was validated against this very scene state; applying in order
  // reproduces its chained piece indices. PlanDestruction = the blast plus
  // whatever structural collapse, chain reactions and rubble follow from it
  // (issue #351).
  // The blast itself (delay 0) applies now. Inside a round everything the
  // plan stamps later -- stamps never decrease along a plan -- waits for the
  // round clock (ApplyDueWorldChanges); outside one there is no clock to wait
  // on and the whole plan applies at once.
  const double now = ExecutionClock();
  applyingBlast_ = spec;
  for (WorldChange& change : PlanDestruction(scene_, spec)) {
    const float delay = std::max(0.0f, change.at);
    if (executing && (delay > 0.0f || !pendingWorld_.empty())) {
      change.at = 0.0f;
      pendingWorld_.push_back({std::move(change), now + delay});
      any = true;
      continue;
    }
    any |= ApplyWorldChangeNow(std::move(change));
  }
  applyingBlast_.reset();
  return any;
}

void GameLogic::DropZiplineRiders(int zipline) {
  for (ActiveMove& move : activeMoves_) {
    if (move.ridingZipline != zipline) continue;
    Unit* rider = FindUnit(move.unitId);
    move.segment = move.path.size();  // The move ends here either way.
    move.ridingZipline = -1;
    if (!rider || !rider->alive) continue;
    const float ground = scene_.ground.HeightAt(rider->position.x, rider->position.z);
    KnockDown(*rider, rider->FacingDirection());
    rider->knockdownDrop = std::max(0.0f, rider->position.y - ground);
    rider->rideTravel = -1.0f;
  }
}

bool GameLogic::PointSupported(const glm::vec3& p) const {
  if (std::fabs(scene_.ground.HeightAt(p.x, p.z) - p.y) <= 0.6f) return true;
  for (const WalkSurface& s : scene_.walkSurfaces) {
    if (s.dead || s.vertices.size() < 3 || !SurfaceContainsXZ(s, p.x, p.z)) continue;
    if (std::fabs(SurfaceHeightAt(s, p.x, p.z) - p.y) <= 0.6f) return true;
  }
  return false;
}

bool GameLogic::LinksIntact(const Unit& unit, const std::vector<PathRide>& rides, size_t segment) {
  for (const auto& r : rides) {
    if (!r.traversal.Active() || r.segment < static_cast<int>(segment)) continue;
    const auto& link = r.traversal.link;
    if (link.from == link.to) continue;  // Public pose only on a remote client.
    EnsureNavMeshFor(unit, link.from);
    const auto& spans = navMesh_.TraversalSpans();
    if (std::none_of(spans.begin(), spans.end(),
                     [&](const TraversalSpan& span) { return span.Contains(link); }))
      return false;
  }
  return true;
}

void GameLogic::RecheckActiveMoves() {
  for (ActiveMove& move : activeMoves_) {
    Unit* mover = FindUnit(move.unitId);
    if (!mover || !mover->alive || move.path.size() < 2) continue;
    if (move.ridingZipline >= 0) continue;  // Mid-ride: DropZiplineRiders owns that case.
    if (move.segment + 1 >= move.path.size()) continue;
    if (!LinksIntact(*mover, move.rides, move.segment)) {
      // A missing sill or landing invalidates the committed route. A
      // figure already airborne loses its support like a zipline rider.
      move.segment = move.path.size();
      mover->plan = {};
      if (mover->traversal.Active()) KnockDown(*mover, mover->FacingDirection());
      continue;
    }
    // First waypoint ahead whose footing is gone (its floor fell, its roof
    // collapsed). Fresh rubble is deliberately not a reason to stop: a path
    // planned through a landing spot is the player's own gamble.
    size_t bad = move.path.size();
    for (size_t i = move.segment + 1; i < move.path.size(); ++i) {
      if (!PointSupported(move.path[i])) {
        bad = i;
        break;
      }
    }
    if (bad == move.path.size()) continue;
    // Reroute to the original destination with what is left of the round's
    // budget; otherwise the move simply ends where the footing does.
    const glm::vec3 dest = move.path.back();
    bool rerouted = false;
    if (!mover->traversal.Active() && PointSupported(dest)) {
      EnsureNavMeshFor(*mover, mover->position);
      std::vector<glm::vec3> path;
      if (navMesh_.FindPath(mover->position, dest, &path) && path.size() >= 2) {
        float cost = 0.0f;
        for (size_t i = 0; i + 1 < path.size(); ++i) cost += glm::distance(path[i], path[i + 1]);
        const float budget =
            (constants::kRoundDuration - executionElapsed_) * mover->runSpeed;
        if (cost <= budget) {
          move.path = std::move(path);
          move.segment = 0;
          move.rides.clear();
          move.ridingZipline = -1;
          rerouted = true;
        }
      }
    }
    if (!rerouted) {
      move.path.resize(bad);
      move.rides.erase(std::remove_if(move.rides.begin(), move.rides.end(),
                                      [&](const PathRide& ride) {
                                        return ride.segment + 1 >= static_cast<int>(bad);
                                      }),
                       move.rides.end());
      if (move.path.size() < 2) move.segment = move.path.size();
    }
    if (recorder_.ptr) {
      char buf[128];
      std::snprintf(buf, sizeof buf, "move recheck unit=%d %s exec=%.4f round=%d", move.unitId,
                    rerouted ? "rerouted" : "cut", executionElapsed_, roundNumber_);
      LogSim(buf);
    }
  }
}

void GameLogic::DropFiguresThroughHole(const WorldChange& c, const std::vector<int>& wasOn) {
  // Blast centre in XZ, for the direction figures topple: the hole's rect, or
  // (a surface removed whole) the figure's own facing.
  const float x0 = std::min(c.rect.x, c.rect.z), x1 = std::max(c.rect.x, c.rect.z);
  const float z0 = std::min(c.rect.y, c.rect.w), z1 = std::max(c.rect.y, c.rect.w);
  const bool hasRect = c.kind == WorldChangeKind::FloorHole;
  for (Unit& unit : scene_.units) {
    if (!unit.alive || std::find(wasOn.begin(), wasOn.end(), unit.id) == wasOn.end()) continue;
    const glm::vec3& p = unit.position;
    // Still on a piece of it the fracture left standing?
    bool standing = false;
    for (const WalkSurface& s : scene_.walkSurfaces) {
      if (s.dead || s.vertices.size() < 3 || !SurfaceContainsXZ(s, p.x, p.z)) continue;
      standing |= std::fabs(SurfaceHeightAt(s, p.x, p.z) - p.y) <= 0.5f;
    }
    if (standing) continue;
    // Highest support left underneath: the ground, or a live lower surface.
    float support = scene_.ground.HeightAt(p.x, p.z);
    for (const WalkSurface& s : scene_.walkSurfaces) {
      if (s.dead || s.vertices.size() < 3 || !SurfaceContainsXZ(s, p.x, p.z)) continue;
      const float y = SurfaceHeightAt(s, p.x, p.z);
      if (y < p.y - 0.5f) support = std::max(support, y);
    }
    // A blast that broke the floor from below throws the figure like any
    // blast victim (away + up at the blast's push, BlastModel.h) -- the slab
    // shielded it from the kill, not from the lift (#446). Anything else
    // (collapse follow-ons, a blast above the floor) stays a plain topple.
    float push = 0.0f;
    glm::vec3 dir(0.0f);
    if (applyingBlast_ && applyingBlast_->position.y < p.y - 0.25f) {
      const glm::vec3 torso = p + glm::vec3(0.0f, constants::kTorsoAimHeight, 0.0f);
      push = BlastPush(glm::distance(torso, applyingBlast_->position), applyingBlast_->radius);
      dir = p - applyingBlast_->position;
    }
    if (push <= 0.0f) {
      dir = hasRect ? p - glm::vec3(0.5f * (x0 + x1), p.y, 0.5f * (z0 + z1)) : glm::vec3(0.0f);
    }
    dir.y = 0.0f;
    if (glm::length(dir) < 1e-4f) dir = unit.FacingDirection();
    KnockDown(unit, glm::normalize(dir), push > 0.0f, push);
    unit.knockdownDrop = std::max(0.0f, p.y - support);
  }
}

bool GameLogic::AcceptWorldChange(const WorldChange& change) {
  const int size = static_cast<int>(worldLog_.size());
  if (change.id < size) return true;  // Already applied (e.g. via a state message).
  if (change.id != size) return false;
  if (!pristine_) pristine_ = scene_;
  if (!tactics::ApplyWorldChange(&scene_, change)) {
    if (worldLog_.empty()) pristine_.reset();
    return false;
  }
  worldLog_.push_back(change);
  OnWorldChanged();
  return true;
}

// Brings the live geometry to exactly `log`: keeps the common prefix,
// otherwise rewinds to the pristine scene, then applies the rest in order.
bool GameLogic::SyncWorld(const std::vector<WorldChange>& log) {
  if (log.size() == worldLog_.size() && (log.empty() || log.back() == worldLog_.back())) {
    return true;  // Hot path: ImportState runs every frame during playback.
  }
  size_t common = 0;
  while (common < log.size() && common < worldLog_.size() && log[common] == worldLog_[common]) {
    ++common;
  }
  if (common < worldLog_.size()) {  // Diverged or shorter: start over.
    pendingWorld_.clear();  // Planned against the log that is being dropped.
    if (pristine_) {
      scene_.obstacles = pristine_->obstacles;
      scene_.buildings = pristine_->buildings;
      scene_.massing = pristine_->massing;
      scene_.facadeOpenings = pristine_->facadeOpenings;
      scene_.walkSurfaces = pristine_->walkSurfaces;
      scene_.ground = pristine_->ground;
      scene_.ziplines = pristine_->ziplines;
      scene_.litter = pristine_->litter;
    }
    worldLog_.clear();
    common = 0;
  }
  if (log.empty()) {
    pristine_.reset();
    OnWorldChanged();
    return true;
  }
  if (!pristine_) pristine_ = scene_;
  bool ok = true;
  for (size_t i = common; i < log.size(); ++i) {
    if (log[i].id != static_cast<int>(i) || !tactics::ApplyWorldChange(&scene_, log[i])) {
      ok = false;
      break;
    }
    worldLog_.push_back(log[i]);
  }
  OnWorldChanged();
  return ok;
}

namespace {

bool SnapshotMatchesUnits(const GameSnapshot& snap, const std::vector<Unit>& units) {
  if (snap.units.size() != units.size()) return false;
  for (const auto& u : snap.units) {
    bool found = false;
    for (const auto& unit : units) found |= unit.id == u.id;
    if (!found) return false;
  }
  return true;
}

void ApplyPlan(const GameSnapshot::UnitState& u, Unit* unit) {
  unit->plan = PlannedAction{};
  unit->plan.type = u.planType;
  unit->plan.shootTargetId = u.planShootTargetId;
  unit->plan.hasAimPoint = u.planHasAimPoint;
  unit->plan.aimPoint = u.planAimPoint;
  // Re-clamped against this unit's own weapon so a peer can never ship a
  // plan that fires past the magazine/round-window cap.
  unit->plan.shots =
      std::clamp(u.planShots, 1, MaxShotsPerAction(unit->weapon, constants::kRoundDuration));
  unit->plan.peekSide = std::clamp(u.planPeekSide, 0, kPeekOver);
  unit->plan.throwFuse = NormalizeThrowFuse(u.planThrowFuse);
  unit->plan.movePath = u.planPath;
  unit->plan.queuedLegs = u.planQueuedLegs;
  unit->plan.moveRides = u.planRides;
  unit->plan.queuedLegRides = u.planQueuedLegRides;
  unit->plan.endFacingYaw = u.planEndFacingYaw;
  // A peer can never ship a throw the thrower could not have planned itself.
  // Judged from where the carried-over and earlier chained actions leave it,
  // with each earlier throw having spent a grenade (issue #399).
  Unit thrower = *unit;
  const auto Advance = [&](const PlannedAction& a) {
    if (a.type == PlannedActionType::Move && !a.movePath.empty()) thrower.position = a.movePath.back();
    if (a.type == PlannedActionType::Throw) --thrower.grenades;
  };
  const auto ThrowOk = [&](const PlannedAction& a) {
    return a.hasAimPoint && CanThrowAt(thrower, a.aimPoint);
  };
  for (const PlannedAction& a : u.carry) Advance(a);
  // Re-clamped like the burst size: a peer can never ship a look outside
  // the attack arc (issue #370).
  unit->plan.endFacingPitch = ClampAttackPitch(u.planEndFacingPitch);
  unit->planPrefix = u.planPrefix;
  for (PlannedAction& a : unit->planPrefix) {
    if (a.type == PlannedActionType::Throw && !ThrowOk(a)) a = PlannedAction{};
    Advance(a);
    a.shots = std::clamp(a.shots, 1, MaxShotsPerAction(unit->weapon, constants::kRoundDuration));
    a.peekSide = std::clamp(a.peekSide, 0, kPeekOver);
    a.endFacingPitch = ClampAttackPitch(a.endFacingPitch);
    a.throwFuse = NormalizeThrowFuse(a.throwFuse);
    a.queuedLegs.clear();  // Only the chain's last action may route on.
    a.queuedLegRides.clear();
    a.progress = 0.0f;
    a.shotsDone = 0;
  }
  if (unit->plan.type == PlannedActionType::Throw && !ThrowOk(unit->plan)) {
    unit->plan = PlannedAction{};
  }
}

}  // namespace

void GameLogic::AdvancePlansPastRound(GameSnapshot* snap) const {
  for (auto& u : snap->units) {
    // What CommitRound leaves of a plan (only a move's queued legs)...
    PlannedAction rest;
    if (u.planType == PlannedActionType::Move) {
      rest.queuedLegs = std::move(u.planQueuedLegs);
      rest.queuedLegRides = std::move(u.planQueuedLegRides);
    }
    // ...and what FinishRound then arms of it.
    ArmNextLeg(sightObstacles_, u.position, u.facingYaw, u.alive, &rest);
    StorePlan(rest, &u);
  }
}

void GameLogic::ClearAllPlans() {
  RecordScope record(this, InputEvent{InputEvent::Op::ClearAllPlans});
  for (auto& unit : scene_.units) {
    unit.plan = PlannedAction{};
    unit.planPrefix.clear();
  }
  DisarmAppend();
  movePreviewPath_.clear();
  movePreviewValid_ = false;
  hoverKeyUnit_ = -1;
}

bool GameLogic::ImportState(const GameSnapshot& snap) {
  InputEvent e{InputEvent::Op::ImportState};
  if (recorder_.ptr && recorder_.ptr->WantsSnapshots()) e.text = SerializeSnapshot(snap);
  RecordScope record(this, std::move(e));
  if (!SnapshotMatchesUnits(snap, scene_.units)) return false;
  if (!SyncWorld(snap.world)) return false;
  // Deaths arriving in this snapshot whose victim the opposing team cannot
  // see happened outside its FOV: a free-aim blind hit resolved on the
  // simulating peer. Sighting memory is per-page derived state (never
  // shipped in snapshots), so mirror here the reveal ApplyAimShot recorded
  // on the simulator -- the one bit of info a connecting blind shot earns.
  std::vector<int> newlyDeadIds;
  for (const auto& u : snap.units) {
    const Unit* unit = FindUnit(u.id);
    if (unit && unit->alive && !u.alive &&
        !ComputeVisibility(OpposingTeam(unit->team)).UnitVisible(u.id)) {
      newlyDeadIds.push_back(u.id);  // Hidden from the opponent when it fell.
    }
  }
  mirroredMoving_.clear();
  for (const auto& u : snap.units) {
    Unit* unit = FindUnit(u.id);
    unit->position = u.position;
    unit->facingYaw = u.facingYaw;
    unit->turnLag = u.turnLag;
    unit->alive = u.alive;
    unit->knockdownAxis = u.knockdownAxis;
    unit->knockdownElapsed = u.knockdownElapsed;
    unit->knockdownImpacts = u.knockdownImpacts;
    unit->knockdownDrop = u.knockdownDrop;
    unit->knockdownVelocity = u.knockdownVelocity;
    unit->walkPhase = u.walkPhase;
    unit->walkBlend = u.walkBlend;
    unit->climbBlend = u.climbBlend;
    unit->idleElapsed = u.idleElapsed;
    unit->shootElapsed = u.shootElapsed;
    unit->shootAimYaw = u.shootAimYaw;
    unit->traversal = u.traversal;
    unit->rideTravel = u.alive ? u.rideTravel : -1.0f;
    unit->knockdownRideTravel = u.alive ? -1.0f : u.rideTravel;
    unit->rideLength = u.rideLength;
    unit->rideSlope = u.rideSlope;
    unit->grabElapsed = u.grabElapsed;
    unit->throwElapsed = u.throwElapsed;
    unit->grenades = u.grenades;
    unit->peekElapsed = u.peekElapsed;
    unit->peekYaw = u.peekYaw;
    unit->peekLean = u.peekLean;
    unit->peekLegYaw = u.peekLegYaw;
    unit->peekWallYaw = u.peekWallYaw;
    unit->coverKind = u.coverKind;
    unit->coverTileKind = u.coverTileKind;
    unit->coverYaw = u.coverYaw;
    unit->coverBlend = u.coverBlend;
    unit->facingPitch = ClampAttackPitch(u.facingPitch);
    // Mark the imported pose as classified here so a planning-time
    // UpdateCoverPoses continues the blend instead of re-deriving from a
    // stale position (it still re-judges the exposure rule every tick).
    // A snapshot carrying no pose (a figure mid-walk, a net client's round
    // end) leaves coverFrom stale so the next tick classifies the tile it
    // actually stands on.
    if (u.coverTileKind != 0 || u.coverKind != 0 || u.coverBlend > 0.0f) {
      unit->coverFrom = u.position;
    }
    ApplyPlan(u, unit);
    unit->carry = u.carry;
    NormalizeChain(unit);
    if (u.moving) mirroredMoving_.push_back(u.id);
  }
  playbooks_[0] = snap.playbooks[0];
  playbooks_[1] = snap.playbooks[1];
  for (int deadId : newlyDeadIds) {
    const Unit* dead = FindUnit(deadId);
    const Team opponent = OpposingTeam(dead->team);
    const int viewerIndex = static_cast<int>(opponent);
    if (deadId >= 0 && static_cast<size_t>(deadId) < sightings_[viewerIndex].size()) {
      EnemySighting s;
      s.position = dead->position;
      s.facingYaw = dead->facingYaw;
      s.walkPhase = dead->walkPhase;
      s.walkBlend = dead->walkBlend;
      s.climbBlend = dead->climbBlend;
      s.idleElapsed = dead->idleElapsed;
      s.at = replayClock_;
      sightings_[viewerIndex][deadId].push_back(s);
    }
  }
  // A new game on the simulator arrives as a snapshot with the same unit ids,
  // so it is not rejected above; detect it (round counter went backwards, or
  // a finished match is back in play) and drop the previous game's memory.
  const bool newGame = snap.roundNumber < roundNumber_ ||
                       (mode_ == InputMode::GameOver && snap.mode != InputMode::GameOver);
  mode_ = snap.mode;
  roundNumber_ = snap.roundNumber;
  executionElapsed_ = snap.executionElapsed;
  if (newGame) ResetSightingMemory();
  tracers_ = snap.tracers;
  // A follower mirrors grenade positions/explosions rather than re-simulating
  // the flights (it has none of its own).
  grenadeViews_ = snap.grenades;
  explosions_ = snap.explosions;
  activeGrenades_.clear();
  flag_ = snap.flag;
  artifacts_ = snap.artifacts;
  for (Unit& unit : scene_.units) unit.backpack = ArtifactsCarriedBy(unit.id);
  for (Unit& unit : scene_.units) unit.carryingFlag = flag_.enabled && unit.id == flag_.carrierId;
  if (snap.winner >= 0) {
    winner_ = static_cast<Team>(snap.winner);
  } else {
    winner_.reset();
  }
  selectedUnitId_.reset();
  ClearMoveOverlays();
  activeMoves_.clear();
  activePeeks_.clear();
  chains_.clear();
  DisarmAppend();
  pendingShots_.clear();
  underFireThisTick_.clear();
  tookCoverThisRound_.clear();
  aimPreview_.reset();
  lockPreviewId_.reset();
  // A mirror advances the round clock through snapshots alone (SyncWorld
  // only runs when the log itself changes), so chunks landing mid-playback
  // update the derived caches here.
  RefreshRubbleState();
  return true;
}

bool GameLogic::ImportTeamPlans(const GameSnapshot& snap, Team team) {
  InputEvent e{InputEvent::Op::ImportTeamPlans};
  e.team = team;
  if (recorder_.ptr && recorder_.ptr->WantsSnapshots()) e.text = SerializeSnapshot(snap);
  RecordScope record(this, std::move(e));
  if (!SnapshotMatchesUnits(snap, scene_.units)) return false;
  bool changed = false;
  for (const auto& u : snap.units) {
    Unit* unit = FindUnit(u.id);
    if (unit->team != team) continue;
    const PlannedAction before = unit->plan;
    const size_t prefixBefore = unit->planPrefix.size();
    ApplyPlan(u, unit);
    // Plans from a peer are untrusted: re-apply the 5 s budget (issue #399).
    ClampChainToBudget(unit);
    const PlannedAction& after = unit->plan;
    changed = changed || prefixBefore != 0 || !unit->planPrefix.empty() ||
              before.type != after.type ||
              before.shootTargetId != after.shootTargetId ||
              before.hasAimPoint != after.hasAimPoint || before.aimPoint != after.aimPoint ||
              before.shots != after.shots || before.peekSide != after.peekSide ||
              before.throwFuse != after.throwFuse || before.movePath != after.movePath ||
              before.queuedLegs != after.queuedLegs || before.moveRides != after.moveRides ||
              before.queuedLegRides != after.queuedLegRides ||
              before.endFacingYaw != after.endFacingYaw ||
              before.endFacingPitch != after.endFacingPitch;
  }
  // Imported plans move the blockers the frontier was computed against; a
  // player mid-move-planning sees the allowed range update (issue #267).
  // Only when something really changed: peers rebroadcast their state every
  // frame (animation clocks tick), and recomputing the frontier per message
  // froze planning.
  if (changed && mode_ == InputMode::AwaitingMoveDestination) RefreshMoveFrontier();
  return true;
}

std::string SerializeSnapshot(const GameSnapshot& snap) {
  std::ostringstream out;
  out.precision(9);
  out << static_cast<int>(snap.mode) << ' ' << snap.winner << ' ' << snap.roundNumber << ' ' << snap.executionElapsed << ' '
      << snap.units.size();
  for (const auto& u : snap.units) {
    out << ' ' << u.id << ' ' << u.position.x << ' ' << u.position.y << ' ' << u.position.z << ' '
        << u.facingYaw << ' ' << (u.alive ? 1 : 0) << ' '
        << static_cast<int>(u.planType) << ' ' << u.planShootTargetId << ' '
        << (u.planHasAimPoint ? 1 : 0) << ' ' << u.planAimPoint.x << ' ' << u.planAimPoint.y
        << ' ' << u.planAimPoint.z << ' ' << u.planShots << ' ' << u.planPeekSide << ' '
        << u.planEndFacingYaw << ' '
        << u.knockdownAxis.x << ' ' << u.knockdownAxis.y << ' ' << u.knockdownAxis.z << ' '
        << u.knockdownElapsed << ' ' << u.walkPhase << ' ' << u.walkBlend << ' '
        << u.idleElapsed << ' ' << u.shootElapsed << ' ' << u.shootAimYaw << ' '
        << u.rideTravel << ' ' << u.rideLength << ' ' << u.rideSlope << ' '
        << u.grabElapsed << ' ' << u.throwElapsed << ' ' << u.peekElapsed << ' ' << u.peekYaw << ' '
        << u.peekLean << ' ' << u.peekLegYaw << ' ' << u.peekWallYaw << ' ' << u.turnLag << ' '
        << (u.moving ? 1 : 0) << ' ' << u.planPath.size();
    for (const auto& p : u.planPath) out << ' ' << p.x << ' ' << p.y << ' ' << p.z;
    out << ' ' << u.planQueuedLegs.size();
    for (const auto& leg : u.planQueuedLegs) {
      out << ' ' << leg.size();
      for (const auto& p : leg) out << ' ' << p.x << ' ' << p.y << ' ' << p.z;
    }
    auto writeRides = [&out](const std::vector<PathRide>& rides) {
      out << ' ' << rides.size();
      for (const PathRide& r : rides) WriteRide(out, r);
    };
    writeRides(u.planRides);
    out << ' ' << u.planQueuedLegRides.size();
    for (const auto& rides : u.planQueuedLegRides) writeRides(rides);
    out << ' ' << u.knockdownImpacts.size();
    for (const auto& im : u.knockdownImpacts) {
      out << ' ' << im.at << ' ' << im.axis.x << ' ' << im.axis.y << ' ' << im.axis.z;
    }
    out << ' ' << u.knockdownDrop;
    out << ' ' << static_cast<int>(u.coverKind) << ' ' << static_cast<int>(u.coverTileKind)
        << ' ' << u.coverYaw << ' ' << u.coverBlend;
    out << ' ' << u.facingPitch << ' ' << u.planEndFacingPitch;
    out << ' ' << u.climbBlend;
  }
  out << ' ' << snap.tracers.size();
  for (const Tracer& t : snap.tracers) {
    out << ' ' << static_cast<int>(t.team) << ' ' << t.from.x << ' ' << t.from.y << ' ' << t.from.z
        << ' ' << t.to.x << ' ' << t.to.y << ' ' << t.to.z << ' ' << t.at << ' ' << t.age;
  }
  for (const auto& pb : snap.playbooks) {
    for (int m = 0; m < 2; ++m)
      for (int s = 0; s < 2; ++s) out << ' ' << static_cast<int>(pb.table[m][s]);
    out << ' ' << (pb.ignoreIdle ? 1 : 0) << ' ' << (pb.takeCoverOnFire ? 1 : 0);
  }
  out << ' ' << (snap.flag.enabled ? 1 : 0) << ' ' << snap.flag.carrierId << ' '
      << snap.flag.position.x << ' ' << snap.flag.position.y << ' ' << snap.flag.position.z << ' '
      << snap.flag.dropElapsed;
  // Artifacts only add tokens when present (marker "A"), so artifact-free
  // matches keep their historical text (and hashes).
  if (!snap.artifacts.empty()) {
    out << " A " << snap.artifacts.size();
    for (const ArtifactState& a : snap.artifacts) {
      out << ' ' << a.position.x << ' ' << a.position.y << ' ' << a.position.z << ' '
          << a.velocity.x << ' ' << a.velocity.y << ' ' << a.velocity.z << ' ' << a.carrierId << ' '
          << a.building;
    }
  }
  // Only a changed world adds tokens, so unchanged matches keep their
  // historical text (and hashes).
  bool chains = false;
  for (const auto& u : snap.units) chains |= !u.planPrefix.empty() || !u.carry.empty();
  if (!snap.world.empty() || chains) {
    out << ' ' << snap.world.size();
    for (const WorldChange& c : snap.world) WriteWorldChange(out, c);
  }
  // Grenades/explosions likewise only add tokens while any exist (issue
  // #349): frames without them serialize exactly as before. The tags keep
  // the optional blocks apart from the world count and each other.
  size_t spentSupply = 0;
  for (const auto& u : snap.units) spentSupply += u.grenades != constants::kStartingGrenades;
  if (!snap.grenades.empty() || !snap.explosions.empty() || spentSupply > 0) {
    out << " g " << snap.grenades.size();
    for (const GameSnapshot::Grenade& g : snap.grenades) {
      out << ' ' << g.thrower << ' ' << static_cast<int>(g.team) << ' ' << g.position.x << ' '
          << g.position.y << ' ' << g.position.z;
    }
    out << " x " << snap.explosions.size();
    for (const Explosion& x : snap.explosions) {
      out << ' ' << static_cast<int>(x.team) << ' ' << x.position.x << ' ' << x.position.y << ' '
          << x.position.z << ' ' << x.radius << ' ' << x.at << ' ' << x.seed << ' ' << x.age;
    }
    // Grenade supply, only where spent (id, remaining).
    out << " s " << spentSupply;
    for (const auto& u : snap.units) {
      if (u.grenades != constants::kStartingGrenades) out << ' ' << u.id << ' ' << u.grenades;
    }
  }
  for (const auto& u : snap.units) {
    if (!u.traversal.Active()) continue;
    out << " traversal " << u.id;
    WriteTraversal(out, u.traversal);
  }
  for (const auto& u : snap.units) {
    const glm::vec3& v = u.knockdownVelocity;
    if (v == glm::vec3(0.0f)) continue;
    out << " momentum " << u.id << ' ' << v.x << ' ' << v.y << ' ' << v.z;
  }
  // Multi-action chains (issue #399): an optional tagged trailer, written
  // only when some figure has one, so single-action matches keep their
  // historical text (and hashes).
  if (chains) {
    out << " chains";
    for (const auto& u : snap.units) {
      WriteActionList(out, u.planPrefix);
      WriteActionList(out, u.carry);
    }
  }
  // Airburst fuses of Throw plans (issue #513): an optional tagged trailer
  // (id, fuse), only while some plan has one, so every other snapshot keeps
  // its historical text. Chained/carried throws carry theirs in the action
  // lists above.
  size_t fuses = 0;
  for (const auto& u : snap.units) fuses += u.planThrowFuse != 0.0f;
  if (fuses > 0) {
    out << " fuse " << fuses;
    for (const auto& u : snap.units) {
      if (u.planThrowFuse != 0.0f) out << ' ' << u.id << ' ' << u.planThrowFuse;
    }
  }
  return out.str();
}

bool DeserializeSnapshot(const std::string& text, GameSnapshot* outSnap) {
  std::istringstream in(text);
  GameSnapshot snap;
  int mode = 0;
  size_t unitCount = 0;
  constexpr size_t kMaxEntries = 1024;
  if (!(in >> mode >> snap.winner >> snap.roundNumber >> snap.executionElapsed >> unitCount)) return false;
  if (mode < 0 || mode > static_cast<int>(InputMode::GameOver)) return false;
  if (snap.winner < -1 || snap.winner > 1) return false;
  if (unitCount > kMaxEntries) return false;
  snap.mode = static_cast<InputMode>(mode);
  snap.units.resize(unitCount);
  for (auto& u : snap.units) {
    int alive = 0, plan = 0, hasAim = 0, moving = 0;
    size_t pathCount = 0;
    if (!(in >> u.id >> u.position.x >> u.position.y >> u.position.z >> u.facingYaw >> alive >>
          plan >> u.planShootTargetId >> hasAim >> u.planAimPoint.x >> u.planAimPoint.y >>
          u.planAimPoint.z >> u.planShots >> u.planPeekSide >> u.planEndFacingYaw >>
          u.knockdownAxis.x >>
          u.knockdownAxis.y >> u.knockdownAxis.z >> u.knockdownElapsed >> u.walkPhase >>
          u.walkBlend >> u.idleElapsed >> u.shootElapsed >> u.shootAimYaw >> u.rideTravel >> u.rideLength >>
          u.rideSlope >> u.grabElapsed >> u.throwElapsed >> u.peekElapsed >> u.peekYaw >>
          u.peekLean >> u.peekLegYaw >> u.peekWallYaw >> u.turnLag >> moving >>
          pathCount)) {
      return false;
    }
    if (plan < 0 || plan > static_cast<int>(PlannedActionType::Peek)) return false;
    if (u.planPeekSide < 0 || u.planPeekSide > kPeekOver) return false;
    if (u.planShots < 1 || u.planShots > static_cast<int>(kMaxEntries)) return false;
    if (pathCount > kMaxEntries) return false;
    u.planType = static_cast<PlannedActionType>(plan);
    u.alive = alive != 0;
    u.planHasAimPoint = hasAim != 0;
    u.moving = moving != 0;
    u.planPath.resize(pathCount);
    for (auto& p : u.planPath) {
      if (!(in >> p.x >> p.y >> p.z)) return false;
    }
    size_t legCount = 0;
    if (!(in >> legCount) || legCount > kMaxEntries) return false;
    u.planQueuedLegs.resize(legCount);
    for (auto& leg : u.planQueuedLegs) {
      size_t legSize = 0;
      if (!(in >> legSize) || legSize > kMaxEntries) return false;
      leg.resize(legSize);
      for (auto& p : leg) {
        if (!(in >> p.x >> p.y >> p.z)) return false;
      }
    }
    auto readRides = [&in](std::vector<PathRide>* rides) {
      size_t count = 0;
      if (!(in >> count) || count > kMaxEntries) return false;
      rides->resize(count);
      for (PathRide& r : *rides) {
        if (!ReadRide(in, &r)) return false;
      }
      return true;
    };
    if (!readRides(&u.planRides)) return false;
    size_t legRideCount = 0;
    if (!(in >> legRideCount) || legRideCount > kMaxEntries) return false;
    u.planQueuedLegRides.resize(legRideCount);
    for (auto& rides : u.planQueuedLegRides) {
      if (!readRides(&rides)) return false;
    }
    size_t impactCount = 0;
    if (!(in >> impactCount) || impactCount > kMaxEntries) return false;
    u.knockdownImpacts.resize(impactCount);
    for (auto& im : u.knockdownImpacts) {
      if (!(in >> im.at >> im.axis.x >> im.axis.y >> im.axis.z)) return false;
    }
    if (!(in >> u.knockdownDrop)) return false;
    int coverKind = 0, coverTileKind = 0;
    if (!(in >> coverKind >> coverTileKind >> u.coverYaw >> u.coverBlend)) return false;
    if (coverKind < 0 || coverKind > 3 || coverTileKind < 0 || coverTileKind > 3) return false;
    u.coverKind = static_cast<uint8_t>(coverKind);
    u.coverTileKind = static_cast<uint8_t>(coverTileKind);
    if (!(in >> u.facingPitch >> u.planEndFacingPitch)) return false;
    if (!(in >> u.climbBlend)) return false;
  }
  size_t tracerCount = 0;
  if (!(in >> tracerCount) || tracerCount > kMaxEntries) return false;
  snap.tracers.resize(tracerCount);
  for (Tracer& t : snap.tracers) {
    int team = 0;
    if (!(in >> team >> t.from.x >> t.from.y >> t.from.z >> t.to.x >> t.to.y >> t.to.z >>
          t.at >> t.age) ||
        team < 0 || team > 1) {
      return false;
    }
    t.team = static_cast<Team>(team);
  }
  for (auto& pb : snap.playbooks) {
    for (int m = 0; m < 2; ++m) {
      for (int s = 0; s < 2; ++s) {
        int action = 0;
        if (!(in >> action)) return false;
        if (action < 0 || action > static_cast<int>(ReactionAction::ShootContinue)) return false;
        pb.table[m][s] = static_cast<ReactionAction>(action);
      }
    }
    int ignoreIdle = 0, takeCover = 0;
    if (!(in >> ignoreIdle >> takeCover)) return false;
    pb.ignoreIdle = ignoreIdle != 0;
    pb.takeCoverOnFire = takeCover != 0;
  }
  int flagEnabled = 0;
  if (!(in >> flagEnabled >> snap.flag.carrierId >> snap.flag.position.x >>
        snap.flag.position.y >> snap.flag.position.z >> snap.flag.dropElapsed)) {
    return false;
  }
  snap.flag.enabled = flagEnabled != 0;
  bool carrierKnown = snap.flag.carrierId < 0;
  for (const auto& u : snap.units) carrierKnown |= u.id == snap.flag.carrierId;
  if (!carrierKnown) return false;
  // Optional trailing blocks: tagged artifacts ("A"), the world-change log (a
  // bare count), then tagged grenade ("g") and explosion ("x") lists (#349).
  std::string tag;
  if (in >> tag) {
    if (tag == "A") {
      size_t n = 0;
      if (!(in >> n) || n > kMaxEntries) return false;
      snap.artifacts.resize(n);
      for (ArtifactState& a : snap.artifacts) {
        if (!(in >> a.position.x >> a.position.y >> a.position.z >> a.velocity.x >> a.velocity.y >>
              a.velocity.z >> a.carrierId >> a.building)) {
          return false;
        }
      }
      if (!(in >> tag)) tag.clear();
    }
    const auto isCount = [](const std::string& s) {
      if (s.empty()) return false;
      for (const char c : s) {
        if (c < '0' || c > '9') return false;
      }
      return true;
    };
    if (isCount(tag)) {
      const size_t worldCount = std::stoull(tag);
      if (worldCount > kMaxEntries) return false;
      snap.world.resize(worldCount);
      for (WorldChange& c : snap.world) {
        if (!ReadWorldChange(in, &c)) return false;
      }
      if (!(in >> tag)) tag.clear();
    }
    if (tag == "g") {
      size_t count = 0;
      if (!(in >> count) || count > kMaxEntries) return false;
      snap.grenades.resize(count);
      for (GameSnapshot::Grenade& g : snap.grenades) {
        int team = 0;
        if (!(in >> g.thrower >> team >> g.position.x >> g.position.y >> g.position.z) ||
            team < 0 || team > 1) {
          return false;
        }
        g.team = static_cast<Team>(team);
      }
      if (!(in >> tag)) tag.clear();
    }
    if (tag == "x") {
      size_t count = 0;
      if (!(in >> count) || count > kMaxEntries) return false;
      snap.explosions.resize(count);
      for (Explosion& x : snap.explosions) {
        int team = 0;
        if (!(in >> team >> x.position.x >> x.position.y >> x.position.z >> x.radius >> x.at >>
              x.seed >> x.age) ||
            team < 0 || team > 1) {
          return false;
        }
        x.team = static_cast<Team>(team);
      }
      if (!(in >> tag)) tag.clear();
    }
    if (tag == "s") {
      size_t count = 0;
      if (!(in >> count) || count > kMaxEntries) return false;
      for (size_t i = 0; i < count; ++i) {
        int id = 0, grenades = 0;
        if (!(in >> id >> grenades) || grenades < 0) return false;
        for (auto& u : snap.units) {
          if (u.id == id) u.grenades = grenades;
        }
      }
      if (!(in >> tag)) tag.clear();
    }
    while (tag == "traversal" || tag == "momentum") {
      int id;
      if (!(in >> id)) return false;
      auto it = std::find_if(snap.units.begin(), snap.units.end(),
                             [id](const auto& u) { return u.id == id; });
      if (it == snap.units.end()) return false;
      if (tag == "traversal") {
        if (!ReadTraversal(in, &it->traversal)) return false;
      } else if (!(in >> it->knockdownVelocity.x >> it->knockdownVelocity.y >>
                   it->knockdownVelocity.z)) {
        return false;
      }
      if (!(in >> tag)) tag.clear();
    }
    // Multi-action chains (issue #399), then plan fuses (issue #513).
    if (tag == "chains") {
      for (auto& u : snap.units) {
        if (!ReadActionList(in, &u.planPrefix) || !ReadActionList(in, &u.carry)) return false;
      }
      if (!(in >> tag)) tag.clear();
    }
    if (tag == "fuse") {
      size_t count = 0;
      if (!(in >> count) || count > snap.units.size()) return false;
      for (size_t i = 0; i < count; ++i) {
        int id = 0;
        float fuse = 0.0f;
        if (!(in >> id >> fuse) || !std::isfinite(fuse) || fuse < 0.0f) return false;
        for (auto& u : snap.units) {
          if (u.id == id) u.planThrowFuse = fuse;
        }
      }
      if (!(in >> tag)) tag.clear();
    }
    if (!tag.empty()) return false;
  }
  *outSnap = std::move(snap);
  return true;
}

Unit* GameLogic::FindUnit(int id) {
  for (auto& unit : scene_.units) {
    if (unit.id == id) return &unit;
  }
  return nullptr;
}

const Unit* GameLogic::FindUnit(int id) const {
  for (const auto& unit : scene_.units) {
    if (unit.id == id) return &unit;
  }
  return nullptr;
}

std::vector<glm::vec3> GameLogic::UnitTrajectory(const Unit& unit,
                                                const PlannedAction* candidate) const {
  // With a candidate: the actions before the slot being planned, then it.
  std::vector<const PlannedAction*> actions =
      candidate ? SlotActions(unit) : ChainActions(unit);
  if (candidate) actions.push_back(candidate);
  const int samples = OverlapSamples();
  std::vector<glm::vec3> out(samples);
  for (int i = 0; i < samples; ++i) out[i] = ChainPositionAt(unit, actions, i * kOverlapStep);
  return out;
}

bool GameLogic::IgnoredByOverlap(const Unit& mover, const Unit& other) const {
  if (other.id == mover.id || !other.alive) return true;
  // A teammate with no plan yet is expected to move off; it is checked
  // when it is planned (and again by CanCommitRound).
  return other.team == mover.team && other.plan.type == PlannedActionType::None &&
         other.planPrefix.empty() && other.carry.empty();
}

const std::vector<glm::vec3>* GameLogic::OtherLegAt(const Unit& mover, const Unit& other,
                                                    size_t roundsAhead,
                                                    std::vector<glm::vec3>* standing,
                                                    const std::vector<PathRide>** rides) const {
  static const std::vector<PathRide> kNoRides;
  *rides = &kNoRides;
  if (IgnoredByOverlap(mover, other)) return nullptr;
  const PlannedAction& plan = other.plan;
  // A figure whose chain ends in a move walks its queued legs in the
  // following rounds; anything else stands where its chain leaves it.
  const bool moves = plan.type == PlannedActionType::Move && plan.movePath.size() >= 2;
  if (moves && roundsAhead <= plan.queuedLegs.size() && plan.queuedLegs[roundsAhead - 1].size() >= 2) {
    if (roundsAhead - 1 < plan.queuedLegRides.size()) *rides = &plan.queuedLegRides[roundsAhead - 1];
    return &plan.queuedLegs[roundsAhead - 1];
  }
  if (!moves) {
    standing->assign(1, ChainEndPosition(other, ChainActions(other)));
  } else if (roundsAhead <= plan.queuedLegs.size()) {
    // A degenerate queued leg: stand where it is.
    standing->assign(1, plan.queuedLegs[roundsAhead - 1].empty()
                            ? other.PlanningPosition()
                            : plan.queuedLegs[roundsAhead - 1].back());
  } else {
    standing->assign(1, plan.queuedLegs.empty() ? plan.movePath.back() : plan.queuedLegs.back().back());
  }
  return standing;
}

bool GameLogic::LegOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                                  const std::vector<PathRide>& rides, size_t roundsAhead) const {
  if (!overlapCheckEnabled_) return false;
  if (roundsAhead == 0) {
    // Issue #399: the candidate walks in the slot being planned, i.e. after
    // the figure's carried-over and earlier chained actions, and everyone
    // else follows their whole chain on the same clock.
    PlannedAction candidate;
    candidate.type = PlannedActionType::Move;
    candidate.movePath = path;
    candidate.moveRides = rides;
    const std::vector<glm::vec3> mine = UnitTrajectory(mover, &candidate);
    for (const Unit& other : scene_.units) {
      if (IgnoredByOverlap(mover, other)) continue;
      if (TrajectoriesOverlap(mine, UnitTrajectory(other, nullptr))) return true;
    }
    return false;
  }
  std::vector<glm::vec3> standing;
  for (const Unit& other : scene_.units) {
    const std::vector<PathRide>* legRides = nullptr;
    const std::vector<glm::vec3>* leg =
        OtherLegAt(mover, other, roundsAhead, &standing, &legRides);
    if (!leg) continue;
    if (PathsOverlap(path, rides, mover.runSpeed, *leg, *legRides, other.runSpeed)) return true;
  }
  return false;
}

bool GameLogic::PathOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                                   const std::vector<PathRide>& rides) const {
  return LegOverlapsFigure(mover, path, rides, 0);
}

bool GameLogic::FutureLegOverlapsFigure(const Unit& mover, const std::vector<glm::vec3>& path,
                                        const std::vector<PathRide>& rides,
                                        size_t roundsAhead) const {
  return roundsAhead > 0 && LegOverlapsFigure(mover, path, rides, roundsAhead);
}

MovingBlockers GameLogic::BuildMovingBlockers(const Unit& mover, const glm::vec3& origin,
                                              float distanceOffset, size_t roundsAhead) const {
  MovingBlockers blockers;
  blockers.dt = kOverlapStep;
  blockers.speed = mover.runSpeed;
  // The slot being planned starts after the figure's earlier chain actions
  // (issue #399): its arrival times are offset by that much.
  // Later rounds' legs start with their round.
  const float slotStart = roundsAhead == 0 ? SlotStartSeconds(mover) : 0.0f;
  blockers.distanceOffset = distanceOffset + slotStart * mover.runSpeed;
  blockers.radius = 2.0f * constants::kAgentRadius + kDodgeMargin;
  blockers.height = constants::kUnitHeight;
  if (!overlapCheckEnabled_) return blockers;
  for (const Unit& other : scene_.units) {
    std::vector<glm::vec3> trajectory;
    if (roundsAhead == 0) {
      if (IgnoredByOverlap(mover, other)) continue;
      trajectory = UnitTrajectory(other, nullptr);
    } else {
      std::vector<glm::vec3> standing;
      const std::vector<PathRide>* rides = nullptr;
      const std::vector<glm::vec3>* leg =
          OtherLegAt(mover, other, roundsAhead, &standing, &rides);
      if (!leg) continue;
      trajectory.resize(OverlapSamples());
      for (size_t i = 0; i < trajectory.size(); ++i) {
        trajectory[i] = PathPositionAt(*leg, *rides, other.runSpeed, i * kOverlapStep);
      }
    }
    // Already overlapping when the slot starts.
    const size_t at = std::min(trajectory.size() - 1,
                               static_cast<size_t>(std::lround(slotStart / kOverlapStep)));
    if (FiguresClose(origin, trajectory[at])) continue;
    blockers.trajectories.push_back(std::move(trajectory));
  }
  return blockers;
}

bool GameLogic::PathBlockedByRubble(const std::vector<glm::vec3>& path,
                                    const std::vector<PathRide>& rides) const {
  if (path.size() < 2) return false;
  std::vector<Obstacle> rubble;
  for (const Obstacle& o : scene_.obstacles) {
    if (!o.dead && o.kind == ObstacleKind::Rubble && RubbleAtRestNow(o)) rubble.push_back(o);
  }
  if (rubble.empty()) return false;
  NavMesh mesh;
  mesh.Build(rubble, scene_.mapHalfExtent, constants::kAgentRadius, &scene_.ground,
             &scene_.walkSurfaces, &scene_.terrainTunnels);
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const bool ride = std::any_of(rides.begin(), rides.end(),
                                  [i](const PathRide& r) { return r.segment == static_cast<int>(i); });
    if (ride) continue;
    // Elevated segments (decks) are not blocked by rubble lying on the ground.
    const float g0 = scene_.ground.HeightAt(path[i].x, path[i].z);
    const float g1 = scene_.ground.HeightAt(path[i + 1].x, path[i + 1].z);
    if (path[i].y - g0 > 0.5f && path[i + 1].y - g1 > 0.5f) continue;
    if (!mesh.GroundSegmentTraversable({path[i].x, path[i].z}, {path[i + 1].x, path[i + 1].z})) return true;
  }
  return false;
}

void GameLogic::DropRubbleBlockedPlans() {
  for (Unit& unit : scene_.units) {
    if (!unit.alive) continue;
    bool blocked = unit.plan.type == PlannedActionType::Move &&
                   PathBlockedByRubble(unit.plan.movePath, unit.plan.moveRides);
    for (const PlannedAction& a : unit.planPrefix) {
      blocked = blocked || (a.type == PlannedActionType::Move &&
                            PathBlockedByRubble(a.movePath, a.moveRides));
    }
    if (blocked) {
      unit.plan = PlannedAction{};
      unit.planPrefix.clear();
    }
  }
}

bool GameLogic::HasPlanOverlap() const {
  if (!overlapCheckEnabled_) return false;
  for (const Unit& unit : scene_.units) {
    if (!unit.alive) continue;
    // Only plannable moves can be fixed by re-planning: a carried-over
    // remainder that crosses someone is the other figure's problem.
    bool walks = unit.plan.type == PlannedActionType::Move && unit.plan.movePath.size() >= 2;
    for (const PlannedAction& a : unit.planPrefix) {
      walks = walks || (a.type == PlannedActionType::Move && a.movePath.size() >= 2);
    }
    if (!walks) continue;
    const std::vector<glm::vec3> mine = UnitTrajectory(unit, nullptr);
    for (const Unit& other : scene_.units) {
      if (other.id == unit.id || !other.alive) continue;
      if (other.team == unit.team && other.plan.type == PlannedActionType::None &&
          other.planPrefix.empty() && other.carry.empty()) {
        continue;
      }
      if (TrajectoriesOverlap(mine, UnitTrajectory(other, nullptr))) return true;
    }
  }
  return false;
}

bool GameLogic::CanCommitRound() const {
  if (mode_ == InputMode::Executing || mode_ == InputMode::GameOver) return false;
  bool anyLiving = false;
  for (const auto& unit : scene_.units) {
    if (!unit.alive) continue;
    anyLiving = true;
    if (NeedsPlan(unit)) return false;
  }
  return anyLiving && !HasPlanOverlap();
}

void GameLogic::ClickUnit(int unitId, Team byTeam) {
  InputEvent e{InputEvent::Op::ClickUnit};
  e.unit = unitId;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (winner_) return;
  if (mode_ == InputMode::Executing) return;  // The round is animating; input is inert.
  Unit* unit = FindUnit(unitId);
  if (!unit || !unit->alive) return;

  if (mode_ == InputMode::AwaitingSelection) {
    // Both teams plan concurrently, but a player only ever plans their own
    // side: a click coming from `byTeam`'s pane can only (re)select a living
    // figure on that team, regardless of whether it already has a plan.
    if (unit->team != byTeam) return;
    DisarmAppend();
    selectedUnitId_ = unitId;
    mode_ = InputMode::ActionMenu;
    return;
  }

  if (mode_ == InputMode::AwaitingShootTarget) {
    Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
    if (!shooter) return;
    if (shooter->team != byTeam) return;  // Only the shooter's own side aims its shot.
    if (unit->team == shooter->team) return;  // Can only shoot enemies.
    // Stage-B fog-of-war: a figure outside the shooter's team's current
    // combined FOV isn't a valid target at all (the click is a no-op, not a
    // guaranteed miss) -- distinct from an in-FOV shot that misses due to
    // the shooter's own cone/LOS once the round executes.
    if (!ComputeVisibility(shooter->team).UnitVisible(unit->id)) return;
    CommitLockedShot(*shooter, unit->id);
  }
}

void GameLogic::CommitLockedShot(Unit& shooter, int targetId) {
  BeginSlotWrite(shooter);
  shooter.plan.type = PlannedActionType::Shoot;
  shooter.plan.shootTargetId = targetId;
  shooter.plan.hasAimPoint = false;
  shooter.plan.shots = plannedShots_;
  ClearPlannedMove(&shooter.plan);
  aimPreview_.reset();
  lockPreviewId_.reset();
  plannedShots_ = 1;
  selectedUnitId_.reset();
  DisarmAppend();
  mode_ = InputMode::AwaitingSelection;
}

glm::vec3 GameLogic::MoveChainEnd() const {
  const Unit* mover = FindUnit(selectedUnitId_.value_or(-1));
  if (!mover) return glm::vec3(0.0f);
  // "then..." armed and nothing recorded yet: the new move sets off where
  // the chain so far ends.
  if (AppendArmedFor(*mover) && !appendWritten_) return SlotStartPosition(*mover);
  if (mover->plan.type != PlannedActionType::Move || mover->plan.movePath.empty()) {
    return SlotStartPosition(*mover);
  }
  if (!mover->plan.queuedLegs.empty()) return mover->plan.queuedLegs.back().back();
  return mover->plan.movePath.back();
}

void GameLogic::ClickGround(const glm::vec3& point, Team byTeam) {
  InputEvent e{InputEvent::Op::ClickGround};
  e.point = point;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingMoveDestination) return;
  Unit* mover = FindUnit(selectedUnitId_.value_or(-1));
  if (!mover || mover->team != byTeam) return;

  const bool chaining = mover->plan.type == PlannedActionType::Move &&
                        !mover->plan.movePath.empty() &&
                        !(AppendArmedFor(*mover) && !appendWritten_);
  std::vector<glm::vec3> path;
  std::vector<PathRide> rides;
  // The round executes over a fixed window, so each click (leg) can only
  // reach as far as the figure can run in one round (a zipline ride costs
  // ZiplineRideCost of that, not its length) -- for the leg that walks this
  // round, as far as what is left of the turn's 5 s budget (issue #399).
  // FitLegAroundFigures plans it with PlanLeg first. Only the first leg runs
  // this round; chained legs run in later rounds, each against the other
  // figures' plans for its own round. A leg that would meet another figure is
  // re-routed around their planned movements in space and time (issue
  // #267/#431); one with no such route is ignored -- the move frontier
  // already carves out what cannot be reached, so a click inside the shown
  // boundary always lands.
  if (FitLegAroundFigures(*mover, point, NextLegRoundsAhead(), &path, &rides) ==
      LegFit::Blocked) {
    return;
  }

  // NavMesh::FindPath always returns at least [start, goal] on success.
  if (chaining) {
    mover->plan.queuedLegRides.resize(mover->plan.queuedLegs.size());
    mover->plan.queuedLegs.push_back(std::move(path));
    mover->plan.queuedLegRides.push_back(std::move(rides));
  } else {
    BeginSlotWrite(*mover);
    // Default the final facing to the leg's last non-degenerate segment
    // direction (what the walk animation would leave the figure facing), so
    // an untouched ghost costs nothing extra.
    mover->plan.endFacingYaw = EndFacing(sightObstacles_, path, mover->facingYaw);
    mover->plan.endFacingPitch = 0.0f;  // Level until the player tilts it (issue #370).
    // Plan only: nothing moves until this plan is executed by CommitRound();
    // the facing stays adjustable via SetPlannedMoveFacing() until then.
    mover->plan.type = PlannedActionType::Move;
    mover->plan.movePath = std::move(path);
    mover->plan.moveRides = std::move(rides);
    mover->plan.queuedLegs.clear();
    mover->plan.queuedLegRides.clear();
    mover->plan.shootTargetId = -1;
    mover->plan.hasAimPoint = false;
  }
  // Stay in this mode with the figure selected: the next click chains
  // another leg, FinishMovePlan() ends it.
  RefreshMoveFrontier();
  movePreviewPath_.clear();
  movePreviewRides_.clear();
  movePreviewValid_ = false;
}

void GameLogic::FinishMovePlan() {
  RecordScope record(this, InputEvent{InputEvent::Op::FinishMovePlan});
  if (mode_ != InputMode::AwaitingMoveDestination) return;
  const Unit* mover = FindUnit(selectedUnitId_.value_or(-1));
  if (!mover || mover->plan.type != PlannedActionType::Move) return;
  if (AppendArmedFor(*mover) && !appendWritten_) return;  // The appended move has no leg yet.
  selectedUnitId_.reset();
  DisarmAppend();
  ClearMoveOverlays();
  mode_ = InputMode::AwaitingSelection;
}

void GameLogic::SetPlannedMoveFacing(int unitId, float yaw, Team byTeam) {
  InputEvent e{InputEvent::Op::SetMoveFacing};
  e.unit = unitId;
  e.value = yaw;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ == InputMode::Executing || mode_ == InputMode::GameOver) return;
  Unit* unit = FindUnit(unitId);
  if (!unit || !unit->alive || unit->team != byTeam) return;
  if (unit->plan.type != PlannedActionType::Move || unit->plan.movePath.empty()) return;
  // Cover destinations fix the facing (back to the wall); not adjustable.
  // Attack positions allow it within the arc around the obstacle normal.
  bool forced = false;
  EndFacing(sightObstacles_, unit->plan.movePath, 0.0f, &forced);
  if (forced) return;
  float normal = 0.0f;
  if (ClassifyAttackPosition(sightObstacles_, unit->plan.movePath.back(), &normal)) {
    yaw = ClampAttackFacing(yaw, normal);
  }
  unit->plan.endFacingYaw = std::remainder(yaw, 2.0f * 3.14159265358979f);
}

void GameLogic::SetPlannedMovePitch(int unitId, float pitch, Team byTeam) {
  InputEvent e{InputEvent::Op::SetMovePitch};
  e.unit = unitId;
  e.value = pitch;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ == InputMode::Executing || mode_ == InputMode::GameOver) return;
  Unit* unit = FindUnit(unitId);
  if (!unit || !unit->alive || unit->team != byTeam) return;
  if (unit->plan.type != PlannedActionType::Move || unit->plan.movePath.empty()) return;
  // Only an attack position leans up/down (issue #370); anywhere else the
  // look is level.
  unit->plan.endFacingPitch =
      ClassifyAttackPosition(sightObstacles_, unit->plan.movePath.back())
          ? ClampAttackPitch(pitch)
          : 0.0f;
}

bool GameLogic::HasActiveKnockdown() const {
  if (!KnockdownsAdvance()) return false;
  for (const Unit& unit : scene_.units) {
    if (!unit.alive && unit.knockdownElapsed >= 0.0f &&
        unit.knockdownElapsed < constants::kKnockdownMaxSeconds) {
      return true;
    }
  }
  return false;
}

bool GameLogic::KnockdownsAdvance() const {
  return mode_ == InputMode::Executing || mode_ == InputMode::GameOver;
}

void GameLogic::Update(float dtSeconds) {
  {
    InputEvent e{InputEvent::Op::Update};
    e.value = dtSeconds;
    RecordScope record(this, std::move(e));
    UpdateUnrecorded(dtSeconds);
  }
}

// Cover pose state (issue #290): a figure standing still on a cover tile eases
// into the pose. Moving figures ease out. Classification is redone
// only when the figure's position changes.
//
// Taking the pose defers to the fight (issue #292): cover that would not
// stop a sighted enemy's shots is useless, so while the figure sees a living
// enemy whose line to its in-cover chest the blockers do not cross, it stays
// standing (free to keep shooting per the playbook). The instant every such
// enemy is dead or out of sight -- including an enemy the blockers *do*
// protect from -- it takes the pose as normal.
void GameLogic::UpdateCoverPoses(float dtSeconds) {
  for (Unit& unit : scene_.units) {
    // Keep the same starting pose on every replay of the fall.
    if (!unit.alive && unit.knockdownElapsed >= 0.0f) continue;
    // A peeking figure leaves its cover pose for the rig's peek beat.
    // An over-the-top peek (no lean) drops back into the crouch once its
    // hold ends, so the pull-back is the figure ducking behind the blocker.
    const bool leaning =
        unit.peekElapsed >= 0.0f &&
        (unit.peekLean > 0.0f ||
         unit.peekElapsed < constants::kPeekOutSeconds + constants::kPeekHoldSeconds);
    if (!unit.alive || IsUnitMoving(unit.id) || unit.traversal.Active() || unit.rideTravel >= 0.0f || leaning) {
      unit.coverBlend = std::max(0.0f, unit.coverBlend - dtSeconds * 4.0f);
      continue;
    }
    if (unit.coverFrom != unit.position) {
      unit.coverFrom = unit.position;
      float yaw = 0.0f;
      const CoverTile tile = ClassifyCover(sightObstacles_, unit.position, &yaw);
      // Pose: 0 none, 1 back against the wall (tall cover), 2 crouch (low
      // cover), 3 leaning on a sill/railing (attack position, issue #369).
      unit.coverTileKind = tile.kind == CoverKind::None ? 0 : (tile.crouch ? 2 : 1);
      unit.coverYaw = yaw;
      if (ClassifyAttackPosition(sightObstacles_, unit.position)) unit.coverTileKind = 3;
      // The up/down look belongs to the attack position; off one it is level.
      if (unit.coverTileKind != 3) unit.facingPitch = 0.0f;
    }
    if (unit.coverTileKind == 3) {
      // The lean follows the facing within the arc around the obstacle
      // normal; it is a firing pose, so it never defers to sighted enemies.
      float normal = 0.0f;
      if (ClassifyAttackPosition(sightObstacles_, unit.position, &normal)) {
        unit.coverYaw = ClampAttackFacing(unit.facingYaw, normal);
      }
      unit.facingPitch = ClampAttackPitch(unit.facingPitch);
      unit.coverKind = 3;
    } else {
      unit.coverKind = unit.coverTileKind != 0 &&
                               CoverExposedToSightedEnemy(unit, unit.coverTileKind)
                           ? 0
                           : unit.coverTileKind;
    }
    const float target = unit.coverKind != 0 ? 1.0f : 0.0f;
    const float step = dtSeconds * 3.0f;
    unit.coverBlend = unit.coverBlend < target ? std::min(target, unit.coverBlend + step)
                                               : std::max(target, unit.coverBlend - step);
  }
}

bool GameLogic::CoverExposedToSightedEnemy(const Unit& unit, uint8_t poseKind) const {
  const float chestY = poseKind == 2 ? kCrouchChestHeight : constants::kTorsoAimHeight;
  const glm::vec3 chest = unit.position + glm::vec3(0.0f, chestY, 0.0f);
  for (const Unit& enemy : scene_.units) {
    if (!enemy.alive || enemy.team == unit.team) continue;
    if (!CanUnitSee(unit, enemy, sightObstacles_, scene_.walkSurfaces, scene_.ground)) continue;
    if (LineOfSightClear(enemy.EyePosition(), chest, sightObstacles_, scene_.walkSurfaces,
                         scene_.ground)) {
      return true;
    }
  }
  return false;
}

namespace {

void EaseTurn(Unit* unit, float dtSeconds) {
  // Ease the drawn heading onto the sim facing (see Unit::turnLag) -- or,
  // while a shot beat is up, onto the shot bearing, so a mover turns
  // smoothly to fire and smoothly back to its direction of travel after.
  constexpr float kTwoPi = 6.28318530717958647692f;
  const bool aiming = unit->shootElapsed >= 0.0f && unit->shootElapsed < constants::kShootTurnHold;
  const float goalLag =
      aiming ? std::remainder(unit->facingYaw - unit->shootAimYaw, kTwoPi) : 0.0f;
  if (unit->turnLag != goalLag) {
    const float gap = std::remainder(unit->turnLag - goalLag, kTwoPi);
    const float lag = std::fabs(gap);
    const float step = std::max(constants::kTurnMinSpeed * dtSeconds,
                                lag * std::min(1.0f, constants::kTurnLagRate * dtSeconds));
    unit->turnLag = step >= lag ? goalLag : goalLag + std::copysign(lag - step, gap);
  }
}

}  // namespace

void GameLogic::UpdateUnrecorded(float dtSeconds) {
  // Knockdowns and the quick-draw beat are purely visual. A fall only runs
  // while a round executes (or once the match is over): if the round ends
  // with a figure still in mid-air it freezes there through planning and
  // carries on, same velocities and all, when the next round starts. A
  // knockdown holds its final pose; the shoot beat returns to idle (<0) once
  // done.
  // The pose a figure was hit in is frozen (the ragdoll starts from it), so
  // the animation clocks below stop for a falling unit.
  for (Unit& unit : scene_.units) {
    const bool falling = !unit.alive && unit.knockdownElapsed >= 0.0f;
    // A figure frozen mid-action at the round's 5 s mark (issue #399) holds
    // that exact pose -- stride, lean, raised gun -- until play resumes.
    if (unit.alive && !unit.carry.empty() && mode_ != InputMode::Executing) continue;
    if (unit.traversal.Active() && unit.alive) {
      // The pose follows the link clock; only a mid-air shot runs its own.
      if (unit.shootElapsed >= 0.0f) {
        unit.shootElapsed += dtSeconds;
        if (unit.shootElapsed >= constants::kShootAnimDuration) unit.shootElapsed = -1.0f;
      }
      continue;
    }
    if (unit.alive) {
      unit.idleElapsed =
          std::fmod(unit.idleElapsed + dtSeconds, constants::kIdleAnimDuration);
    }
    if (!unit.alive && unit.knockdownElapsed >= 0.0f && KnockdownsAdvance()) {
      unit.knockdownElapsed =
          std::min(unit.knockdownElapsed + dtSeconds, constants::kKnockdownMaxSeconds);
    }
    if (unit.shootElapsed >= 0.0f && !falling) {
      unit.shootElapsed += dtSeconds;
      if (unit.shootElapsed >= constants::kShootAnimDuration) unit.shootElapsed = -1.0f;
    }
    if (unit.throwElapsed >= 0.0f && !falling) {
      unit.throwElapsed += dtSeconds;
      if (unit.throwElapsed >= constants::kThrowAnimDuration) unit.throwElapsed = -1.0f;
    }
    if (unit.grabElapsed >= 0.0f && !falling) {
      unit.grabElapsed += dtSeconds;
      if (unit.grabElapsed >= constants::kGrabAnimDuration) unit.grabElapsed = -1.0f;
    }
  }
  UpdateCoverPoses(dtSeconds);
  if (flag_.dropElapsed >= 0.0f) {
    flag_.dropElapsed = std::min(flag_.dropElapsed + dtSeconds, constants::kFlagDropDuration);
  }
  SyncFlag();  // Also catches a carrier felled outside a round (direct ResolveShot).
  SyncArtifacts();
  StepArtifacts(dtSeconds);
  if (mode_ != InputMode::Executing && mode_ != InputMode::GameOver) PickUpArtifacts({});

  for (Tracer& tracer : tracers_) tracer.age = std::min(tracer.age + dtSeconds, 60.0f);
  for (Explosion& explosion : explosions_) {
    explosion.age = std::min(explosion.age + dtSeconds, 60.0f);
  }

  if (mode_ == InputMode::Executing) AdvanceExecutingRound(dtSeconds);

  // Walk-cycle blend, judged *after* the movement step so a move that
  // finished (or a mover that died) this very tick already starts easing
  // back to the rest pose. Exponential-decay lerp, same form as
  // OrbitCamera::Update's zoom damping: a large dt snaps straight to the
  // target, so a fast-forwarded round leaves everyone at rest.
  for (Unit& unit : scene_.units) {
    if (!unit.alive && unit.knockdownElapsed >= 0.0f) continue;  // Pose frozen at the hit.
    if (unit.alive && !unit.carry.empty() && mode_ != InputMode::Executing) continue;  // Frozen.
    if (unit.traversal.Active()) {
      if (unit.alive) EaseTurn(&unit, dtSeconds);
      continue;
    }
    const float target =
        unit.alive && IsUnitMoving(unit.id) && !IsUnitRiding(unit.id) ? 1.0f : 0.0f;
    unit.walkBlend +=
        (target - unit.walkBlend) * std::min(1.0f, constants::kWalkBlendRate * dtSeconds);
    // Climb gait (issue #160): eases in while the mover stands on a stair
    // flight, back out on the floor/roof past it. Same decay as the walk
    // blend, derived from position so followers and replays agree.
    const float climbTarget = target > 0.0f && OnStairSurface(scene_, unit.position) ? 1.0f : 0.0f;
    unit.climbBlend +=
        (climbTarget - unit.climbBlend) * std::min(1.0f, constants::kWalkBlendRate * dtSeconds);
    EaseTurn(&unit, dtSeconds);
  }
}

void GameLogic::AdvanceExecutingRound(float dtSeconds) {
  // Multi-action chains (issue #399) hand over from one action to the next
  // on exact times, but each hand-over is only acted on at a tick: keep the
  // ticks no coarser than the sim step while any chain has more than one
  // action, so a long frame (or a fast-forward) cannot swallow an action.
  // Single-action rounds keep their historical one-tick-per-Update timing.
  bool chained = false;
  for (const ActiveChain& chain : chains_) chained |= chain.actions.size() > 1;
  if (chained && dtSeconds > constants::kSimStepSeconds) {
    while (dtSeconds > 1e-6f && mode_ == InputMode::Executing) {
      const float step = std::min(dtSeconds, constants::kSimStepSeconds);
      AdvanceExecutingTick(step);
      dtSeconds -= step;
    }
    return;
  }
  AdvanceExecutingTick(dtSeconds);
}

void GameLogic::AdvanceExecutingTick(float dtSeconds) {
  const float tickStart = executionElapsed_;
  // The round freezes exactly at its 5 s mark (issue #399): whatever is
  // still mid-action then is carried over from precisely there.
  executionElapsed_ = std::min(executionElapsed_ + dtSeconds, constants::kRoundDuration);
  // An armed debug bomb goes off the first tick the round clock passes its
  // time; the resulting world changes carry that stamp, so replays and
  // remote playback apply them at the same moment.
  ApplyDueWorldChanges();
  if (debugBomb_ && debugBomb_->detonateAt >= 0.0f &&
      executionElapsed_ >= debugBomb_->detonateAt) {
    DebugDetonateBomb();
  }
  // Revalidate before spending this tick, including a tick long enough
  // to clear the whole missing link.
  if (worldChangedThisTick_) {
    worldChangedThisTick_ = false;
    RecheckActiveMoves();
  }
  std::vector<std::pair<int, glm::vec3>> artifactStarts;
  for (const Unit& unit : scene_.units) {
    if (unit.alive) artifactStarts.emplace_back(unit.id, unit.position);
  }
  std::vector<FlagTouch> flagTouches;
  CollectStationaryFlagTouches(tickStart, &flagTouches);
  const bool flagLoose = flag_.enabled && flag_.carrierId < 0;
  for (ActiveMove& move : activeMoves_) {
    Unit* mover = FindUnit(move.unitId);
    if (!mover || move.path.size() < 2) continue;
    if (!mover->alive) {
      // Killed mid-round (pending shot): the move stops where
      // the figure fell.
      move.segment = move.path.size();
      move.ridingZipline = -1;
      mover->rideTravel = -1.0f;
      continue;
    }

    // `remaining` is move budget, the same currency a plan was priced in:
    // walking spends one unit per world unit, a zipline ride only
    // kZiplineCostFactor per world unit (so it covers ground faster). A
    // chained move (issue #399) advances from its own clock, which may sit
    // before this tick (it started mid-way through the previous one).
    const float from = move.clock >= 0.0f ? std::min(move.clock, executionElapsed_) : tickStart;
    move.clock = executionElapsed_;
    float remaining = (executionElapsed_ - from) * mover->runSpeed;
    float walked = 0.0f;
    bool touched = false;
    auto NoteTouch = [&](float distanceWalked) {
      touched = true;
      flagTouches.push_back({mover->id, from + distanceWalked / mover->runSpeed});
    };
    if (flagLoose && TouchesFlag(mover->position)) NoteTouch(0.0f);
    // A visible chunk about to land in (or already sitting on) the path
    // ahead ends the move here (issue #527): the loop below then has
    // nothing left to walk and the figure holds where it stands.
    StopForVisibleDebris(move, *mover);
    while (remaining > 0.0f && move.segment + 1 < move.path.size()) {
      const glm::vec3& segStart = move.path[move.segment];
      const glm::vec3& segEnd = move.path[move.segment + 1];
      const PathRide* ride = RideAtSegment(move.rides, move.segment);
      if (ride && ride->traversal.Active()) {
        const auto& link = ride->traversal.link;
        auto& beat = mover->traversal;
        if (!beat.Active()) {
          beat = ride->traversal;
          const glm::vec3 dir = link.to - link.from;
          mover->SetFacingYaw(std::atan2(dir.z, dir.x));
          mover->turnLag = mover->walkBlend = mover->coverBlend = 0.0f;
          if (mover->HandsOnLedge()) mover->shootElapsed = -1.0f;
        }
        const float cost = beat.Remaining() * mover->runSpeed;
        const float spent = std::min(remaining, cost);
        beat.phase += spent / (link.Seconds() * mover->runSpeed);
        const bool landed = cost <= remaining + 1e-4f;
        mover->position = landed ? segEnd : link.Position(beat.phase);
        remaining -= spent;
        walked += spent;
        if (flagLoose && !touched && TouchesFlag(mover->position)) NoteTouch(walked);
        if (landed) {
          beat = {};
          ++move.segment;
        }
        continue;
      }
      if (ride && (ride->zipline < 0 ||
                   ride->zipline >= static_cast<int>(scene_.ziplines.size()) ||
                   scene_.ziplines[ride->zipline].dead)) {
        // The line came down (collapse) before this leg: the ride is lost,
        // the figure stops at the anchor.
        move.segment = move.path.size();
        break;
      }
      if (ride && move.ridingZipline != ride->zipline) {
        // One rider at a time: wait at the anchor until the line is free.
        const bool occupied = std::any_of(
            activeMoves_.begin(), activeMoves_.end(), [&](const ActiveMove& other) {
              return other.unitId != move.unitId && other.ridingZipline == ride->zipline;
            });
        if (occupied) break;
        move.ridingZipline = ride->zipline;
      }
      const float costScale = ride ? constants::kZiplineCostFactor : 1.0f;

      const glm::vec3 segDelta = segEnd - segStart;
      if (glm::length(glm::vec2(segDelta.x, segDelta.z)) > 1e-4f) {
        mover->SetFacingYaw(std::atan2(segDelta.z, segDelta.x));
      }

      const glm::vec3 toEnd = segEnd - mover->position;
      const float distToEnd = glm::length(toEnd);
      const float costToEnd = distToEnd * costScale;
      const bool reachesEnd = costToEnd <= remaining;
      float step = reachesEnd ? distToEnd : remaining / costScale;
      if (flagLoose && !touched) {
        // Passing *through* the flag's spot counts, even mid-tick.
        const glm::vec3 pieceEnd =
            reachesEnd ? segEnd : mover->position + (toEnd / distToEnd) * step;
        float t = 0.0f;
        if (SegmentEntersDisc(mover->position, pieceEnd, flag_.position,
                              constants::kFlagGrabRadius, &t) &&
            std::abs(glm::mix(mover->position.y, pieceEnd.y, t) - flag_.position.y) <=
                constants::kFlagGrabHeight) {
          NoteTouch(walked + t * step * costScale);
        }
      }
      walked += step * costScale;
      if (reachesEnd) {
        mover->position = segEnd;
        remaining -= costToEnd;
        ++move.segment;
        if (ride) {
          move.ridingZipline = -1;
          mover->rideTravel = -1.0f;
        }
      } else {
        mover->position += (toEnd / distToEnd) * step;
        remaining = 0.0f;
      }
      if (ride) {
        // Hanging from the cable: no stride, the rig poses off the ride state.
        if (move.ridingZipline >= 0) {
          const float run = glm::length(glm::vec2(segDelta.x, segDelta.z));
          mover->rideTravel = glm::distance(segStart, mover->position);
          mover->rideLength = glm::length(segDelta);
          mover->rideSlope = run > 1e-4f ? segDelta.y / run : 0.0f;
        }
        continue;
      }
      // Distance-driven walk cycle: feet stay in step with the ground
      // regardless of run speed or frame rate. Wrapped so the phase can't
      // grow without bound over a long match.
      constexpr float kTwoPi = 6.28318530717958647692f;
      mover->walkPhase =
          std::fmod(mover->walkPhase + step * (kTwoPi / constants::kWalkStrideLength), kTwoPi);
    }

    if (mover->alive && move.segment + 1 >= move.path.size()) {
      if (mover->peekElapsed < 0.0f && mover->throwElapsed < 0.0f) {
        mover->SetFacingYaw(move.endFacingYaw);
      }
      mover->facingPitch = move.endFacingPitch;
      // The exact moment the path ran out (the unspent rest of the slice).
      if (move.finishedAt < 0.0f) {
        move.finishedAt = executionElapsed_ - std::max(0.0f, remaining) / mover->runSpeed;
      }
    }
  }

  // Peeks lean on the same clock as the movers above, so reactions and
  // shots below judge everyone's sight/aim points for this tick.
  AdvancePeeks();

  // Grabs happen where the figures physically are, before reactions or shots
  // this tick can change anything (a grabber shot a moment later still held it).
  GrabFlagFrom(flagTouches);
  PickUpArtifacts(artifactStarts);

  // Debris is lethal where it actually is: a figure under a falling chunk,
  // or walking into one that landed this round, goes down. Landed chunks
  // then start blocking sight/navigation (RefreshRubbleState) before shots
  // re-check their LOS this tick.
  CrushFiguresUnderDebris();
  RefreshRubbleState();

  // A world change this tick may have removed the ground under a planned
  // path (a floor hole, a collapsed storey) or a line it was to ride: the
  // move is re-checked and rerouted or cut short where its footing ends.
  if (worldChangedThisTick_) {
    worldChangedThisTick_ = false;
    RecheckActiveMoves();
  }

  ApplyPlaybookReactions();

  // Continuous shot resolution: with everyone's position advanced for this
  // tick, held shots get their per-tick FOV/LOS re-check -- this is what
  // lets a shooter hit a target that only walks into its cone mid-round.
  ResolvePendingShots();

  // Grenades: each flight was fixed at commit; a grenade detonates on the
  // first tick the execution clock passes its fuse, killing at this tick's
  // figure positions (so the 30 Hz server/scenario step is deterministic).
  for (ActiveGrenade& grenade : activeGrenades_) {
    if (grenade.exploded || executionElapsed_ < grenade.launchAt + grenade.flight.fuse) continue;
    grenade.exploded = true;
    DetonateGrenade(grenade);
  }
  RefreshGrenadeViews();
  // Figures fired on this tick (and still standing) dive for cover from the
  // next tick on, if their playbook says to.
  ApplyTakeCoverReactions();
  SyncFlag();
  SyncArtifacts();

  // Chains hand over to their next action (issue #399), judged before the
  // finished moves below are dropped.
  AdvanceChains();

  // Every mover advances together above; drop whichever ones just finished
  // their path (or died to a shot this tick). Once none are left, a shot
  // still waiting on its gates can never pass them (its geometry is
  // frozen), so it expires -- but a burst already firing keeps the round
  // executing until its last scheduled shot.
  activeMoves_.erase(std::remove_if(activeMoves_.begin(), activeMoves_.end(),
                                     [this](const ActiveMove& move) {
                                       const Unit* mover = FindUnit(move.unitId);
                                       return !mover || !mover->alive ||
                                              move.path.size() < 2 ||
                                              move.segment + 1 >= move.path.size();
                                     }),
                      activeMoves_.end());

  // ...a chain with a move or peek still to come counts as movement too, and
  // a chained shot that has not had its first look yet stays (issue #399).
  if (activeMoves_.empty() && activePeeks_.empty() && !ChainsStillMoving()) {
    pendingShots_.erase(std::remove_if(pendingShots_.begin(), pendingShots_.end(),
                                       [](const PendingShot& shot) {
                                         return !shot.started && shot.checked;
                                       }),
                        pendingShots_.end());
  }
  // Every round runs its full window, even with nothing left to do: the
  // physics (falling figures, bullets, a dropped flag) keep playing out.
  if (executionElapsed_ >= constants::kRoundDuration) FinishRound();
}

void GameLogic::AdvancePeeks() {
  for (auto it = activePeeks_.begin(); it != activePeeks_.end();) {
    Unit* unit = FindUnit(it->unitId);
    if (!unit || !unit->alive) {
      // Shot mid-peek: the beat's clock freezes with the rest of the hit
      // pose (PeekLeanOffset is zero for the dead, so nothing keeps leaning).
      it = activePeeks_.erase(it);
      continue;
    }
    // The beat's own clock: a chained peek starts mid-round, a carried-over
    // one resumes part-way through (issue #399).
    const float t = executionElapsed_ - it->startAt;
    if (t >= constants::kPeekTotalSeconds) {
      unit->SetFacingYaw(it->returnFacingYaw);  // No-op: restored at the pull-back.
      unit->peekElapsed = -1.0f;
      unit->peekLean = 0.0f;
      it = activePeeks_.erase(it);
      continue;
    }
    unit->peekElapsed = t;  // PeekLeanOffset leans the eye/sight/aim points.
    // The hold is over: turn back home while the lean eases back, so the
    // drawn body (turnLag) and the FOV swing back together. SetFacingYaw is
    // a no-op once the facing matches, so repeating it each tick is safe.
    if (t >= constants::kPeekOutSeconds + constants::kPeekHoldSeconds) {
      unit->SetFacingYaw(it->returnFacingYaw);
    }
    ++it;
  }
}

void GameLogic::ApplyTakeCoverReactions() {
  if (underFireThisTick_.empty()) return;
  std::vector<int> ids = std::move(underFireThisTick_);
  underFireThisTick_.clear();
  std::sort(ids.begin(), ids.end());
  ids.erase(std::unique(ids.begin(), ids.end()), ids.end());
  for (const int id : ids) {
    Unit* unit = FindUnit(id);
    if (!unit || !unit->alive) continue;
    if (!Playbook(unit->team).takeCoverOnFire) continue;
    if (std::find(tookCoverThisRound_.begin(), tookCoverThisRound_.end(), id) !=
        tookCoverThisRound_.end()) {
      continue;  // One dive per figure per round.
    }
    // A peeking figure is already returning to cover on its own schedule; a
    // rider is committed to the cable.
    if (IsUnitPeeking(id) || IsUnitRiding(id) || unit->traversal.Active()) continue;
    tookCoverThisRound_.push_back(id);
    const CoverTile here = ClassifyCover(sightObstacles_, unit->position);
    if (here.kind != CoverKind::None) {
      // Already on a cover tile: stop and hold it rather than walking out.
      for (ActiveMove& move : activeMoves_) {
        if (move.unitId == id) move.segment = move.path.size();
      }
      unit->plan.queuedLegs.clear();
      unit->plan.queuedLegRides.clear();
      TruncateChainAfterCurrent(id);
      if (recorder_.ptr) {
        LogSim("take_cover unit=" + std::to_string(id) + " holds exec=" +
               std::to_string(executionElapsed_));
      }
      continue;
    }
    const float budget =
        (constants::kRoundDuration - executionElapsed_) * unit->runSpeed;
    if (budget <= 0.25f) continue;
    if (DivertToNearestCover(*unit, budget)) {
      // The diverted route replaces whatever was left of the plan; queued
      // legs were priced from the old endpoint and no longer apply.
      unit->plan.queuedLegs.clear();
      unit->plan.queuedLegRides.clear();
      TruncateChainAfterCurrent(id);
      if (recorder_.ptr) {
        LogSim("take_cover unit=" + std::to_string(id) + " dives exec=" +
               std::to_string(executionElapsed_));
      }
    }
  }
}

void GameLogic::CrushFiguresUnderDebris() {
  if (worldLog_.empty()) return;
  // A standing figure's crush radius: its body column, not the padded nav
  // agent -- brushing past a chunk is survival, overlapping it is not.
  constexpr float kFigureRadius = 0.3f;
  for (const WorldChange& c : worldLog_) {
    if (c.kind != WorldChangeKind::Debris || !(c.at > 0.0f)) continue;
    if (c.pieces.size() != c.flights.size()) continue;
    const float age = DebrisRoundAge(c, roundNumber_, true, executionElapsed_);
    if (age < 0.0f) continue;
    // Chunks already at rest when this round began are plain rubble: the
    // navmesh routed every legal plan around them, so only chunks still
    // moving this round (or freshly landed within it, which a path planned
    // earlier may still cross) can crush anyone.
    const float roundStartAge = DebrisRoundAge(c, roundNumber_, true, 0.0f);
    for (size_t i = 0; i < c.flights.size(); ++i) {
      const DebrisFlight& flight = c.flights[i];
      if (flight.keys.size() < 2) continue;
      const float duration = flight.Duration();
      if (duration <= roundStartAge) continue;
      DebrisShape shape;
      if (!DebrisPieceShape(c.pieces[i], &shape)) continue;
      const float t = std::min(age, duration);
      if (!flight.solid) {
        // Litter: cosmetic at rest and no obstacle ever, but a big chunk --
        // a collapsing slab demoted so its rest pose cannot entomb anyone --
        // is just as lethal as a solid one while it is moving fast enough.
        if (PolygonArea(shape.outline) < 0.1f) continue;  // Shards and dust.
        if (age >= duration) continue;
        const size_t k = std::min(static_cast<size_t>(t / kDebrisKeyDt),
                                  flight.keys.size() - 2);
        const float speed = glm::distance(flight.keys[k + 1].position,
                                          flight.keys[k].position) / kDebrisKeyDt;
        if (speed < 2.0f) continue;  // Sliding to a stop dents nothing.
      }
      const glm::mat4 track = DebrisPose(flight, t);
      const glm::vec3 centre(track * glm::vec4(flight.keys.front().position, 1.0f));
      // Broad phase: the chunk's bounding sphere about its centre of mass.
      float radius = 0.0f;
      const float half = 0.5f * shape.thickness;
      for (const glm::vec2& p : shape.outline) {
        for (const float z : {-half, half}) {
          const glm::vec3 corner(shape.pose * glm::vec4(p.x, p.y, z, 1.0f));
          radius = std::max(radius, glm::distance(corner, flight.keys.front().position));
        }
      }
      Obstacle body;
      bool bodyBuilt = false;
      for (Unit& unit : scene_.units) {
        if (!unit.alive) continue;
        const glm::vec2 foot(unit.position.x, unit.position.z);
        const glm::vec2 at(centre.x, centre.z);
        if (glm::distance(foot, at) > radius + kFigureRadius) continue;
        if (centre.y - radius > unit.position.y + constants::kUnitHeight) continue;
        if (centre.y + radius < unit.position.y) continue;
        if (!bodyBuilt) {
          body.kind = ObstacleKind::Rubble;
          body.rubble.outline = shape.outline;
          body.rubble.thickness = shape.thickness;
          body.rubble.pose = track * shape.pose;
          bodyBuilt = true;
        }
        // The chunk's silhouette where it crosses this figure's body column
        // (just above the feet to head height), padded by the body radius.
        const std::vector<glm::vec2> band = RubbleBandFootprint(
            body, unit.position.y + 0.05f, unit.position.y + constants::kUnitHeight);
        if (band.size() < 3) continue;
        const std::vector<glm::vec2> fat = ExpandConvexPolygon(band, kFigureRadius);
        if (fat.size() < 3 || !PointInConvexPolygon(foot, fat)) continue;
        glm::vec3 dir = unit.position - centre;
        dir.y = 0.0f;
        if (glm::length(dir) < 1e-4f) dir = unit.FacingDirection();
        if (recorder_.ptr) {
          char buf[160];
          std::snprintf(buf, sizeof buf, "debris crush unit=%d change=%d chunk=%zu exec=%.4f round=%d",
                        unit.id, c.id, i, executionElapsed_, roundNumber_);
          LogSim(buf);
        }
        KnockDown(unit, glm::normalize(dir));
      }
    }
  }
}

bool GameLogic::StopForVisibleDebris(ActiveMove& move, Unit& mover) {
  if (worldLog_.empty() || move.segment + 1 >= move.path.size()) return false;
  if (move.ridingZipline >= 0 || !(mover.runSpeed > 0.0f)) return false;
  // Same body column as CrushFiguresUnderDebris, kept clear by a margin.
  constexpr float kFigureRadius = 0.3f;
  constexpr float kSampleDt = 0.1f;
  const float pad = kFigureRadius + constants::kDebrisStopClearance;
  const float horizon =
      std::min(constants::kDebrisStopLookahead, constants::kRoundDuration - executionElapsed_);
  if (!(horizon >= kSampleDt)) return false;

  // Where the figure's feet will be over the lookahead if it keeps walking
  // its path (stopping at a zipline leg: a rider is committed to the cable).
  // Only points ahead count: a chunk beside where it stands now, or behind
  // it, is not in its way.
  struct Sample {
    float tau;
    glm::vec3 foot;
  };
  std::vector<Sample> samples;
  {
    glm::vec3 pos = mover.position;
    size_t seg = move.segment;
    const float stepDist = kSampleDt * mover.runSpeed;
    for (float tau = kSampleDt; tau <= horizon + 1e-4f; tau += kSampleDt) {
      float need = stepDist;
      while (need > 0.0f && seg + 1 < move.path.size() && !RideAtSegment(move.rides, seg)) {
        const glm::vec3& end = move.path[seg + 1];
        const float d = glm::distance(pos, end);
        if (d <= need) {
          pos = end;
          need -= d;
          ++seg;
        } else {
          pos += (end - pos) * (need / d);
          need = 0.0f;
        }
      }
      if (need >= stepDist) break;  // Path (or its walked part) is done.
      samples.push_back({tau, pos});
      if (need > 0.0f) break;
    }
  }
  if (samples.empty()) return false;

  // What the figure looks along while walking: its current leg.
  glm::vec3 heading = move.path[move.segment + 1] - mover.position;
  heading.y = 0.0f;
  if (glm::length(heading) < 1e-4f) heading = mover.FacingDirection();
  heading = glm::normalize(heading);
  Unit viewer = mover;
  viewer.facingYaw = std::atan2(heading.z, heading.x);
  const glm::vec3 eye = viewer.EyePosition();

  for (const WorldChange& c : worldLog_) {
    if (c.kind != WorldChangeKind::Debris || !(c.at > 0.0f)) continue;
    if (c.pieces.size() != c.flights.size()) continue;
    // Not thrown yet (DebrisRoundAge holds 0 until the blast): nothing to see.
    if (c.round >= roundNumber_ && executionElapsed_ < c.at) continue;
    const float age = DebrisRoundAge(c, roundNumber_, true, executionElapsed_);
    if (age < 0.0f) continue;
    // Chunks at rest since before this round are rubble the plan was
    // already routed around (as in CrushFiguresUnderDebris).
    const float roundStartAge = DebrisRoundAge(c, roundNumber_, true, 0.0f);
    for (size_t i = 0; i < c.flights.size(); ++i) {
      const DebrisFlight& flight = c.flights[i];
      // Litter never becomes an obstacle: walk on through it.
      if (!flight.solid || flight.keys.size() < 2) continue;
      const float duration = flight.Duration();
      if (duration <= roundStartAge) continue;
      DebrisShape shape;
      if (!DebrisPieceShape(c.pieces[i], &shape)) continue;
      const glm::vec3 com = flight.keys.front().position;
      float radius = 0.0f;
      const float half = 0.5f * shape.thickness;
      std::vector<glm::vec3> corners;
      for (const glm::vec2& p : shape.outline) {
        for (const float z : {-half, half}) {
          const glm::vec3 corner(shape.pose * glm::vec4(p.x, p.y, z, 1.0f));
          corners.push_back(corner);
          radius = std::max(radius, glm::distance(corner, com));
        }
      }
      // Does the chunk's body cross the figure's (padded) column at any
      // point the figure would reach over the lookahead?
      bool inPath = false;
      for (const Sample& s : samples) {
        const float future = DebrisRoundAge(c, roundNumber_, true, executionElapsed_ + s.tau);
        const glm::mat4 track = DebrisPose(flight, std::min(future, duration));
        const glm::vec3 centre(track * glm::vec4(com, 1.0f));
        const glm::vec2 foot(s.foot.x, s.foot.z);
        if (glm::distance(foot, glm::vec2(centre.x, centre.z)) > radius + pad) continue;
        if (centre.y - radius > s.foot.y + constants::kUnitHeight) continue;
        if (centre.y + radius < s.foot.y) continue;
        Obstacle body;
        body.kind = ObstacleKind::Rubble;
        body.rubble.outline = shape.outline;
        body.rubble.thickness = shape.thickness;
        body.rubble.pose = track * shape.pose;
        const std::vector<glm::vec2> band = RubbleBandFootprint(
            body, s.foot.y + 0.05f, s.foot.y + constants::kUnitHeight);
        if (band.size() < 3) continue;
        const std::vector<glm::vec2> fat = ExpandConvexPolygon(band, pad);
        if (fat.size() >= 3 && PointInConvexPolygon(foot, fat)) {
          inPath = true;
          break;
        }
      }
      if (!inPath) continue;
      // Can the figure see it where it is now? Its centre or any corner
      // (nudged just off the body, so a landed chunk does not hide itself)
      // inside the walking FOV cone with clear line of sight.
      const glm::mat4 now = DebrisPose(flight, std::min(age, duration));
      const glm::vec3 centre(now * glm::vec4(com, 1.0f));
      bool seen = false;
      const auto sees = [&](const glm::vec3& p) {
        return InFovCone(eye, heading, p, constants::kShootHalfFovDegrees,
                         constants::kSightRange) &&
               LineOfSightClear(eye, p, sightObstacles_, scene_.walkSurfaces, scene_.ground);
      };
      seen = sees(centre);
      for (size_t k = 0; !seen && k < corners.size(); ++k) {
        const glm::vec3 p(now * glm::vec4(corners[k], 1.0f));
        const glm::vec3 out = p - centre;
        const float len = glm::length(out);
        seen = sees(len > 1e-4f ? p + out * (0.1f / len) : p);
      }
      if (!seen) continue;

      // Stop: the rest of the plan is dropped, as for a take-cover hold.
      move.segment = move.path.size();
      move.endFacingYaw = viewer.facingYaw;
      move.endFacingPitch = 0.0f;
      mover.plan.queuedLegs.clear();
      mover.plan.queuedLegRides.clear();
      TruncateChainAfterCurrent(mover.id);
      if (recorder_.ptr) {
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "debris stop unit=%d change=%d chunk=%zu exec=%.4f round=%d", mover.id,
                      c.id, i, executionElapsed_, roundNumber_);
        LogSim(buf);
      }
      return true;
    }
  }
  return false;
}

bool GameLogic::DivertToNearestCover(Unit& unit, float budget) {
  EnsureNavMeshFor(unit, unit.position);
  const ReachField field = navMesh_.ComputeReachField(unit.position, budget, 0.25f);
  if (field.nx <= 0 || field.nz <= 0) return false;
  const CoverMap cover = ComputeCoverMap(sightObstacles_, field);
  // Nearest routed cover node; exact ties go to the lower node index.
  int best = -1;
  float bestDist = std::numeric_limits<float>::infinity();
  for (int iz = 0; iz < field.nz; ++iz) {
    for (int ix = 0; ix < field.nx; ++ix) {
      if (!field.Reached(ix, iz)) continue;
      const int idx = iz * field.nx + ix;
      if (cover.tiles[idx].kind == CoverKind::None) continue;
      // Grid-routed ground nodes only (elevated-pass nodes carry no parent
      // chain to extract a route from).
      if (field.parent[idx] < 0 && field.dist[idx] > 0.0f) continue;
      if (field.dist[idx] < bestDist) {
        bestDist = field.dist[idx];
        best = idx;
      }
    }
  }
  if (best < 0 || bestDist <= 0.0f) return false;

  // Walk the parent chain back to the source (same extraction as
  // PlanDodgeLeg, minus the moving-blocker timing).
  std::vector<glm::vec2> lattice;
  bool reachedSource = false;
  for (int node = best, guard = field.nx * field.nz; node >= 0 && guard-- > 0;
       node = field.parent[node]) {
    lattice.emplace_back(field.minX + (node % field.nx) * field.step,
                         field.minZ + (node / field.nx) * field.step);
    if (field.dist[node] <= 0.0f) {
      reachedSource = true;
      break;
    }
  }
  if (!reachedSource) return false;
  std::reverse(lattice.begin(), lattice.end());
  lattice.front() = glm::vec2(unit.position.x, unit.position.z);

  // Pull taut past static obstacles, then lift onto the terrain.
  std::vector<glm::vec3> path{glm::vec3(lattice.front().x, 0.0f, lattice.front().y)};
  size_t i = 0;
  while (i + 1 < lattice.size()) {
    size_t j = std::min(lattice.size() - 1, i + 48);
    while (j > i + 1 && !navMesh_.GroundSegmentTraversable(lattice[i], lattice[j])) --j;
    path.emplace_back(lattice[j].x, 0.0f, lattice[j].y);
    i = j;
  }
  navMesh_.LiftGroundPathOntoTerrain(&path);
  if (path.size() < 2) return false;

  // Replace (or install) the figure's in-flight move with the dive. The
  // final facing follows the cover wall (EndFacing's cover rule).
  const float facing = EndFacing(sightObstacles_, path, unit.facingYaw);
  activeMoves_.erase(std::remove_if(activeMoves_.begin(), activeMoves_.end(),
                                    [&](const ActiveMove& move) { return move.unitId == unit.id; }),
                     activeMoves_.end());
  if (unit.rideTravel >= 0.0f) unit.rideTravel = -1.0f;
  activeMoves_.push_back(ActiveMove{unit.id, std::move(path), 0, facing, 0.0f, {}, -1});
  return true;
}

void GameLogic::HoverGround(const glm::vec3& point, Team byTeam) {
  // The app re-resolves the hover ray every frame, mostly to the same spot;
  // re-running the pathfinder for an unchanged query froze planning. The
  // frontier revision covers everything else the preview depends on (other
  // figures' plans, the nav mesh, the selected leg).
  const Unit* mover = mode_ == InputMode::AwaitingMoveDestination
                          ? FindUnit(selectedUnitId_.value_or(-1))
                          : nullptr;
  if (mover && mover->team == byTeam && hoverKeyUnit_ == mover->id &&
      hoverKeyFrom_ == MoveChainEnd() && hoverKeyPoint_ == point &&
      hoverKeyRevision_ == frontierRevision_) {
    return;
  }
  hoverKeyUnit_ = -1;
  movePreviewBlocked_ = false;
  movePreviewPath_.clear();
  movePreviewRides_.clear();
  movePreviewValid_ = false;
  if (mode_ != InputMode::AwaitingMoveDestination) return;
  if (!mover || mover->team != byTeam) return;
  // Preview exactly what a click would plan: the plain leg or its re-route.
  switch (FitLegAroundFigures(*mover, point, NextLegRoundsAhead(), &movePreviewPath_,
                              &movePreviewRides_)) {
    case LegFit::Clear:
    case LegFit::Dodged:
      movePreviewValid_ = true;
      break;
    case LegFit::Blocked:
      // Blocked by a figure only when a plain leg exists at all.
      movePreviewBlocked_ = !movePreviewPath_.empty();
      movePreviewPath_.clear();
      movePreviewRides_.clear();
      break;
  }
  hoverKeyUnit_ = mover->id;
  hoverKeyFrom_ = MoveChainEnd();
  hoverKeyPoint_ = point;
  hoverKeyRevision_ = frontierRevision_;
}

namespace {

struct WalkableHit {
  float t = 0.0f;
  glm::vec3 point{0.0f};
};

// Every walkable-surface crossing along a camera ray, unsorted: the ground
// (flat plane or sampled terrain, inside the map square), sidewalk slab tops
// and walk-surface planes (decks, ramps, stairs, floors). The same surface
// set the app's plain ground picking chooses from, so the frontier-aware
// resolver below sees every candidate that pick would have offered.
void CollectWalkableHits(const glm::vec3& origin, const glm::vec3& dir, const Scene& scene,
                         std::vector<WalkableHit>* hits) {
  if (scene.ground.Empty()) {
    if (std::fabs(dir.y) > 1e-6f) {
      const float t = -origin.y / dir.y;
      if (t >= 0.0f) {
        const glm::vec3 p = origin + dir * t;
        if (InsidePlayableArea(scene, p.x, p.z)) {
          hits->push_back({t, p});
        }
      }
    }
  } else if (origin.y > scene.ground.HeightAt(origin.x, origin.z)) {
    // Coarse ray-march refined by bisection, same approach as the app's
    // terrain click picking.
    constexpr float kCoarseStep = 0.5f;
    constexpr float kMaxDistance = 2000.0f;
    float prevT = 0.0f;
    for (float t = kCoarseStep; t <= kMaxDistance; t += kCoarseStep) {
      const glm::vec3 p = origin + dir * t;
      if (p.y - scene.ground.HeightAt(p.x, p.z) <= 0.0f) {
        float lo = prevT, hi = t;
        for (int i = 0; i < 24; ++i) {
          const float mid = 0.5f * (lo + hi);
          const glm::vec3 q = origin + dir * mid;
          (q.y - scene.ground.HeightAt(q.x, q.z) <= 0.0f ? hi : lo) = mid;
        }
        const float hitT = 0.5f * (lo + hi);
        const glm::vec3 hit = origin + dir * hitT;
        if (InsidePlayableArea(scene, hit.x, hit.z)) {
          hits->push_back({hitT, hit});
        }
        break;
      }
      prevT = t;
    }
  }

  constexpr float kTopFaceEpsilon = 1e-2f;
  float t = 0.0f;
  for (const AABB& slab : scene.sidewalks) {
    if (!RayIntersectsAABB(origin, dir, slab, &t)) continue;
    const glm::vec3 hit = origin + dir * t;
    if (hit.y < slab.max.y - kTopFaceEpsilon) continue;  // Hit a side, not the top.
    hits->push_back({t, hit});
  }
  for (const WalkSurface& surface : scene.walkSurfaces) {
    if (surface.vertices.size() < 3) continue;
    const glm::vec3 normal = glm::cross(surface.vertices[1] - surface.vertices[0],
                                        surface.vertices[2] - surface.vertices[0]);
    const float denominator = glm::dot(normal, dir);
    if (std::fabs(denominator) < 1e-7f) continue;
    const float planeT = glm::dot(normal, surface.vertices[0] - origin) / denominator;
    if (planeT < 0.0f) continue;
    const glm::vec3 hit = origin + dir * planeT;
    if (!SurfaceContainsXZ(surface, hit.x, hit.z)) continue;
    hits->push_back({planeT, hit});
  }
}

}  // namespace

std::optional<glm::vec3> GameLogic::ResolveMoveRay(const glm::vec3& origin,
                                                   const glm::vec3& direction) const {
  if (glm::length(direction) < 1e-6f) return std::nullopt;
  const glm::vec3 dir = glm::normalize(direction);
  std::vector<WalkableHit> hits;
  CollectWalkableHits(origin, dir, scene_, &hits);
  if (hits.empty()) return std::nullopt;
  std::sort(hits.begin(), hits.end(),
            [](const WalkableHit& a, const WalkableHit& b) { return a.t < b.t; });

  // Half a storey separates stacked floors (the lowest generated spacing is
  // 2.8), while comfortably absorbing the height error of sampling a sloped
  // ramp/stair cell at its node center instead of the exact hit point.
  constexpr float kLayerTolerance = 1.0f;
  if (const ReachField* frontier = MoveFrontier()) {
    for (const WalkableHit& hit : hits) {
      if (frontier->Admits(hit.point, kLayerTolerance)) return hit.point;
      for (const ZiplineFrontier& zipline : ziplineFrontiers_) {
        if (zipline.field.Admits(hit.point, kLayerTolerance)) return hit.point;
      }
    }
  }
  // No frontier up (not planning a move, or it is disabled), or the ray
  // crosses it nowhere: the plain nearest-surface pick, as before.
  return hits.front().point;
}

// Any manual touch of a figure's plan drops its queued multi-round route.
void GameLogic::ClearQueuedLegs(std::optional<int> unitId) {
  if (Unit* unit = FindUnit(unitId.value_or(-1))) {
    unit->plan.queuedLegs.clear();
    unit->plan.queuedLegRides.clear();
  }
}

// Frontier of where the next leg can reach: built around the chain end.
// It is computed against the other figures' planned movements for the round
// the leg runs in, so the displayed boundary already accounts for where
// everyone else will be and when (issue #267; chained legs, which run in
// later rounds, see the others at that round's planned legs, issue #431).
void GameLogic::RefreshMoveFrontier() {
  moveFrontier_ = ReachField();
  frontierUnitId_ = -1;
  moveCover_ = CoverMap();
  ziplineFrontiers_.clear();
  ziplineMeshes_.clear();
  ziplineUnitId_ = -1;
  if (!moveFrontierEnabled_) return;
  if (const Unit* mover = FindUnit(selectedUnitId_.value_or(-1))) {
    const glm::vec3 origin = MoveChainEnd();
    EnsureNavMeshFor(*mover, origin);
    const size_t roundsAhead = NextLegRoundsAhead();
    const MovingBlockers blockers = BuildMovingBlockers(*mover, origin, 0.0f, roundsAhead);
    // The leg walking this round reaches as far as the turn's remaining
    // budget allows (issue #399); later rounds' legs get a whole turn.
    const float budget = LegBudget(*mover, roundsAhead);
    moveFrontier_ = navMesh_.ComputeReachField(
        origin, budget, 0.25f, !blockers.trajectories.empty() ? &blockers : nullptr);
    frontierUnitId_ = mover->id;
    frontierOrigin_ = origin;
    frontierRoundsAhead_ = roundsAhead;
    FillLevelEdgeDistances(scene_, &moveFrontier_);
    moveFrontier_.revision = ++frontierRevision_;
    moveCover_ = ComputeCoverMap(sightObstacles_, moveFrontier_);
    BuildZiplineFrontiers(*mover, origin, budget);
  }
}

const std::vector<GameLogic::ZiplineFrontier>& GameLogic::ZiplineFrontiers() const {
  static const std::vector<ZiplineFrontier> kNone;
  return mode_ == InputMode::AwaitingMoveDestination ? ziplineFrontiers_ : kNone;
}

bool GameLogic::IsUnitRiding(int unitId) const {
  for (const ActiveMove& move : activeMoves_) {
    if (move.unitId == unitId && move.ridingZipline >= 0) return true;
  }
  return false;
}

void GameLogic::ClearMoveOverlays() {
  moveFrontier_ = ReachField();
  ziplineFrontiers_.clear();
  ziplineMeshes_.clear();
  ziplineUnitId_ = -1;
  movePreviewPath_.clear();
  movePreviewRides_.clear();
  movePreviewValid_ = false;
  hoverKeyUnit_ = -1;
}

// Zipline edges of the nav graph for a leg starting at `origin`: for each
// line end the mover can walk to with budget to spare for the ride, the walk
// region around the opposite end with whatever budget is left.
void GameLogic::BuildZiplineFrontiers(const Unit& mover, const glm::vec3& origin, float budget) {
  ziplineFrontiers_.clear();
  ziplineMeshes_.clear();
  ziplineUnitId_ = mover.id;
  ziplineOrigin_ = origin;
  ziplineBudget_ = budget;
  EnsureNavMeshFor(mover, origin);
  const float half = scene_.mapHalfExtent;
  const size_t roundsAhead = NextLegRoundsAhead();
  const MovingBlockers baseBlockers = BuildMovingBlockers(mover, origin, 0.0f, roundsAhead);
  for (size_t i = 0; i < scene_.ziplines.size(); ++i) {
    const Zipline& line = scene_.ziplines[i];
    if (line.dead) continue;  // Came down with its roof (ZiplineRemoved).
    const float rideCost = ZiplineRideCost(line);
    for (int end = 0; end < 2; ++end) {
      const glm::vec3 entry = end == 0 ? line.a : line.b;
      const glm::vec3 exit = end == 0 ? line.b : line.a;
      // No walk is shorter than the straight line to the entry, so a lower
      // bound already over budget skips the pathfinding. The slack keeps an
      // entry that FindPath would snap to a nearer walkable point.
      if (glm::distance(origin, entry) - 2.0f + rideCost > budget) continue;
      std::vector<glm::vec3> walk;
      if (!navMesh_.FindPath(origin, entry, &walk)) continue;
      const float walkCost = PathLength(walk);
      const float remaining = budget - walkCost - rideCost;
      if (remaining < 0.0f) continue;

      // The walk to the entry and the ride itself must clear the other
      // figures' plans in time (a ride is never re-routed or cut), or every
      // destination of this frontier would be refused; then it is not
      // offered at all. Same fixed-step sweep as PathsOverlap, stopped when
      // the mover steps off the line (what follows depends on the click and
      // is validated by the exit field's carving and the planning sweep).
      if (!baseBlockers.trajectories.empty()) {
        std::vector<glm::vec3> prefix = walk;
        prefix.back() = entry;
        prefix.push_back(exit);
        std::vector<PathRide> prefixRides{
            PathRide{static_cast<int>(prefix.size()) - 2, static_cast<int>(i)}};
        const int lastStep = static_cast<int>(
            std::ceil((walkCost + rideCost) / std::max(mover.runSpeed, 1e-3f) / kOverlapStep));
        // Blocker samples count from the round start; the leg from its slot.
        const int slotSteps = static_cast<int>(std::lround(
            baseBlockers.distanceOffset / std::max(mover.runSpeed, 1e-3f) / kOverlapStep));
        bool entryBlocked = false;
        for (int k = 1; k <= lastStep && !entryBlocked; ++k) {
          const glm::vec3 p =
              PathPositionAt(prefix, prefixRides, mover.runSpeed, k * kOverlapStep);
          for (const auto& trajectory : baseBlockers.trajectories) {
            if (trajectory.empty()) continue;
            const size_t at = std::min(static_cast<size_t>(slotSteps + k), trajectory.size() - 1);
            if (FiguresClose(p, trajectory[at])) {
              entryBlocked = true;
              break;
            }
          }
        }
        if (entryBlocked) continue;
      }

      // Window the onward mesh around the exit, as EnsureNavMeshFor does.
      const float reach = remaining + 2.0f * constants::kAgentRadius;
      NavRegion region;
      region.xMin = std::max(-half, exit.x - reach);
      region.xMax = std::min(half, exit.x + reach);
      region.zMin = std::max(-half, exit.z - reach);
      region.zMax = std::min(half, exit.z + reach);
      NavMesh mesh;
      mesh.Build(scene_.obstacles, region, constants::kAgentRadius, &scene_.ground,
                 &scene_.walkSurfaces, &scene_.terrainTunnels);
      ZiplineFrontier frontier;
      frontier.zipline = static_cast<int>(i);
      frontier.entry = entry;
      frontier.exit = exit;
      frontier.walkCost = walkCost;
      frontier.rideCost = rideCost;
      // The onward walk starts walkCost + rideCost into the mover's budget;
      // the field dodges the other figures' plans from that offset (the
      // whole leg is still validated by the planning sweep on click).
      MovingBlockers blockers = baseBlockers;
      blockers.distanceOffset += walkCost + rideCost;
      frontier.field = mesh.ComputeReachField(
          exit, remaining, 0.25f, !blockers.trajectories.empty() ? &blockers : nullptr);
      FillLevelEdgeDistances(scene_, &frontier.field);
      frontier.field.revision = ++frontierRevision_;
      ziplineFrontiers_.push_back(std::move(frontier));
      ziplineMeshes_.push_back(std::move(mesh));
    }
  }
}

bool GameLogic::PlanLeg(const Unit& mover, const glm::vec3& from, const glm::vec3& goal,
                        std::vector<glm::vec3>* path, std::vector<PathRide>* rides, float budget) {
  path->clear();
  rides->clear();
  if (budget <= 0.0f) return false;
  EnsureNavMeshFor(mover, from);
  // Walking wins whenever it fits the budget; ziplines only extend reach.
  if (navMesh_.FindMovePath(from, goal, budget, path, rides)) return true;
  path->clear();

  if (ziplineUnitId_ != mover.id || ziplineOrigin_ != from || ziplineBudget_ != budget) {
    BuildZiplineFrontiers(mover, from, budget);
  }
  float bestCost = std::numeric_limits<float>::infinity();
  for (size_t i = 0; i < ziplineFrontiers_.size(); ++i) {
    const ZiplineFrontier& frontier = ziplineFrontiers_[i];
    std::vector<glm::vec3> walkIn, walkOut;
    if (!ziplineMeshes_[i].FindPath(frontier.exit, goal, &walkOut)) continue;
    const float total = frontier.walkCost + frontier.rideCost + PathLength(walkOut);
    if (total > budget || total >= bestCost) continue;
    if (!navMesh_.FindPath(from, frontier.entry, &walkIn)) continue;
    bestCost = total;
    walkIn.back() = frontier.entry;
    walkOut.front() = frontier.exit;
    rides->assign(1, PathRide{static_cast<int>(walkIn.size()) - 1, frontier.zipline});
    *path = std::move(walkIn);
    path->insert(path->end(), walkOut.begin(), walkOut.end());
  }
  return std::isfinite(bestCost);
}

bool GameLogic::InsideMoveFrontier(const Unit& mover, const glm::vec3& origin,
                                   size_t roundsAhead, const glm::vec3& goal) const {
  if (!moveRangeGate_ || frontierUnitId_ != mover.id || frontierOrigin_ != origin ||
      frontierRoundsAhead_ != roundsAhead || moveFrontier_.nx == 0) {
    return true;  // No frontier up for this leg (disabled, e.g. AI trials).
  }
  // Same layer tolerance as ResolveMoveRay's pick.
  constexpr float kLayerTolerance = 1.0f;
  if (moveFrontier_.Admits(goal, kLayerTolerance)) return true;
  for (const ZiplineFrontier& zipline : ziplineFrontiers_) {
    if (zipline.field.Admits(goal, kLayerTolerance)) return true;
  }
  return false;
}

size_t GameLogic::NextLegRoundsAhead() const {
  const Unit* mover = FindUnit(selectedUnitId_.value_or(-1));
  if (!mover || mover->plan.type != PlannedActionType::Move || mover->plan.movePath.empty() ||
      (AppendArmedFor(*mover) && !appendWritten_)) {
    return 0;
  }
  return mover->plan.queuedLegs.size() + 1;
}

float GameLogic::LegBudget(const Unit& mover, size_t roundsAhead) const {
  return roundsAhead == 0 ? SlotMoveBudget(mover) : mover.MoveBudget();
}

GameLogic::LegFit GameLogic::FitLegAroundFigures(const Unit& mover, const glm::vec3& goal,
                                                 size_t roundsAhead,
                                                 std::vector<glm::vec3>* path,
                                                 std::vector<PathRide>* rides) {
  // On Blocked `path` keeps the plain leg when one exists (callers tell
  // "blocked by a figure" from "unreachable" by it).
  const glm::vec3 origin = MoveChainEnd();
  if (!PlanLeg(mover, origin, goal, path, rides, LegBudget(mover, roundsAhead))) {
    return LegFit::Blocked;
  }
  // The boundary the player sees is the move range: a spot just past it
  // that the exact route would still squeeze into the budget is refused as
  // well (unreachable, not blocked by a figure). Judged where the leg
  // really ends: the click snapped onto its surface and off any padding.
  // (Off on the server, SetMoveRangeGate.)
  if (!InsideMoveFrontier(mover, origin, roundsAhead, path->back())) {
    // Carved out of a frontier timed against the others' plans: still
    // "blocked by a figure" when the plain leg meets one.
    if (!moveFrontier_.endpointBlocked.empty() &&
        LegOverlapsFigure(mover, *path, *rides, roundsAhead)) {
      return LegFit::Blocked;
    }
    path->clear();
    rides->clear();
    return LegFit::Blocked;
  }
  if (!LegOverlapsFigure(mover, *path, *rides, roundsAhead)) return LegFit::Clear;
  // Ziplines are not re-routed (a ride can't stop or swerve half-way).
  if (!rides->empty()) return LegFit::Blocked;
  std::vector<glm::vec3> dodge;
  if (PlanDodgeLeg(mover, goal, *path, &dodge, roundsAhead)) {
    *path = std::move(dodge);
    return LegFit::Dodged;
  }
  return LegFit::Blocked;
}

// Issue #267: time-aware re-route for a walk (this round's leg, or a chained
// one `roundsAhead` rounds out, issue #431). The move frontier is computed
// against the other figures' planned trajectories for that round, so its parent
// grid encodes, per ground node, a route that dodges them with the right
// timing (the mover walks at run speed from t = 0; it cannot wait). Extract
// the route to the node nearest the goal, pull it taut as far as static
// obstacles and the timing allow, and accept the first candidate the
// authoritative sweep (LegOverlapsFigure) and budget admit.
//
// The grid only routes the ground. For a goal on a walk surface (an upper
// floor, a deck) the dodge re-routes the stretch of `plainLeg` up to the
// foot where it leaves the ground and keeps the climb from there, so a
// figure crossing the mover's approach to a stair no longer voids every
// destination above it; the sweep then judges the whole leg with the
// climb's shifted timing.
bool GameLogic::PlanDodgeLeg(const Unit& mover, const glm::vec3& goal,
                             const std::vector<glm::vec3>& plainLeg,
                             std::vector<glm::vec3>* outPath, size_t roundsAhead) {
  outPath->clear();
  const ReachField& f = moveFrontier_;
  // Only a field computed against moving blockers encodes dodge timing.
  if (f.nx == 0 || f.parent.empty() || f.endpointBlocked.empty()) return false;
  const glm::vec3 origin = MoveChainEnd();

  // Split the plain leg where it first leaves the ground. Everything from
  // that foot on (the climb) is kept as planned; the dodge replaces only
  // the ground approach.
  std::vector<glm::vec3> climbTail;
  glm::vec3 target = goal;
  size_t lift = plainLeg.size();
  for (size_t i = 0; i < plainLeg.size(); ++i) {
    // Ground waypoints sample the terrain height exactly, so anything
    // meaningfully above it is on a walk surface -- even a low stoop.
    if (plainLeg[i].y - scene_.ground.HeightAt(plainLeg[i].x, plainLeg[i].z) > 0.1f) {
      lift = i;
      break;
    }
  }
  if (lift == 0) return false;  // Starts off the ground: nothing the grid routes.
  const bool climb = lift < plainLeg.size();
  if (climb) {
    target = plainLeg[lift - 1];
    climbTail.assign(plainLeg.begin() + lift - 1, plainLeg.end());
  }
  const glm::vec2 targetXZ(target.x, target.z);

  // Route over the pure ground pass (the elevated/roof passes overwrite
  // grid cells they price cheaper, cutting parent chains mid-route; the
  // snapshot keeps the timed ground chain to and through such cells).
  const std::vector<float>& groundDist = f.groundDist.empty() ? f.dist : f.groundDist;
  const std::vector<int>& groundParent = f.groundParent.empty() ? f.parent : f.groundParent;

  // Snap the goal (or the climb's foot) to the nearest routed ground node.
  // Kept barely above the grid's half-diagonal so a click is not quietly
  // displaced far from its cell; a destination whose stand is blocked still
  // falls to the authoritative sweep in accept(). A foot is only passed
  // through, not stood on, so it snaps wider (kReachFootSnap, the window
  // the reach field also prices entries by) -- but the hop from the
  // snapped node onto the foot must be statically clear.
  constexpr float kSnap = 0.35f;
  const float snap = climb ? kReachFootSnap : kSnap;
  const int gx = static_cast<int>(std::lround((target.x - f.minX) / f.step));
  const int gz = static_cast<int>(std::lround((target.z - f.minZ) / f.step));
  const int r = static_cast<int>(std::ceil(snap / f.step));
  int best = -1;
  float bestD = snap;
  for (int iz = gz - r; iz <= gz + r; ++iz) {
    for (int ix = gx - r; ix <= gx + r; ++ix) {
      if (ix < 0 || iz < 0 || ix >= f.nx || iz >= f.nz) continue;
      const int idx = iz * f.nx + ix;
      if (groundDist[idx] > f.budget) continue;
      if (groundParent[idx] < 0 && groundDist[idx] > 0.0f) continue;
      const glm::vec3 node = f.Node(ix, iz);
      const float d = glm::length(glm::vec2(node.x - target.x, node.z - target.z));
      if (d >= bestD) continue;
      if (climb && d > 1e-3f &&
          !navMesh_.GroundSegmentTraversable(glm::vec2(node.x, node.z), targetXZ)) {
        continue;
      }
      bestD = d;
      best = idx;
    }
  }
  if (best < 0) return false;

  // Walk the parent chain back to the source, in flat space for the lift below.
  std::vector<glm::vec2> lattice;
  bool reachedSource = false;
  for (int node = best, guard = f.nx * f.nz; node >= 0 && guard-- > 0;
       node = groundParent[node]) {
    lattice.emplace_back(f.minX + (node % f.nx) * f.step, f.minZ + (node / f.nx) * f.step);
    if (groundDist[node] <= 0.0f) {
      reachedSource = true;
      break;
    }
  }
  if (!reachedSource) return false;
  std::reverse(lattice.begin(), lattice.end());
  lattice.front() = glm::vec2(origin.x, origin.z);  // The source node, minus grid rounding.
  const bool targetAppendable =
      bestD > 1e-3f && navMesh_.GroundSegmentTraversable(lattice.back(), targetXZ);

  const float budget = LegBudget(mover, roundsAhead);
  const auto accept = [&](std::vector<glm::vec3> path) {
    navMesh_.LiftGroundPathOntoTerrain(&path);
    if (climb) {
      // Continue with the plain leg's climb; its first point is the foot
      // (skipped when the ground route already ends there).
      const glm::vec2 back(path.back().x, path.back().z);
      const size_t from = glm::distance(back, glm::vec2(climbTail.front().x,
                                                        climbTail.front().z)) < 1e-3f
                              ? 1
                              : 0;
      path.insert(path.end(), climbTail.begin() + from, climbTail.end());
    }
    float length = 0.0f;
    for (size_t k = 0; k + 1 < path.size(); ++k) length += glm::distance(path[k], path[k + 1]);
    if (length > budget + 1e-3f || LegOverlapsFigure(mover, path, {}, roundsAhead)) return false;
    *outPath = std::move(path);
    return true;
  };

  // Issue #431: the lattice route is an 8-connected staircase, and pulling
  // it taut past static obstacles alone changes its timing, so the sweep
  // used to reject the long shortcuts and fall back to short ones -- a
  // jagged, zig-zagging path that also jumped about between nearby hovers.
  // Instead pull it taut one segment at a time, each shortcut checked
  // against the blockers' positions over exactly the time the mover would
  // walk it (and the final one against them for the rest of the round, as
  // it stands there -- unless a climb continues past it): the result bends
  // only where a blocker or obstacle forces it.
  const MovingBlockers blockers = BuildMovingBlockers(mover, origin, 0.0f, roundsAhead);
  const float radius = blockers.radius;
  const float speed = std::max(blockers.speed, 1e-3f);
  const auto segmentClear = [&](glm::vec2 a, glm::vec2 b, float t0, bool stand) {
    const float t1 = t0 + glm::distance(a, b) / speed;
    const float legStart = blockers.distanceOffset / speed;
    for (const auto& trajectory : blockers.trajectories) {
      if (trajectory.empty()) continue;
      const int last = static_cast<int>(trajectory.size()) - 1;
      const int k0 = std::min(last, static_cast<int>(std::floor((legStart + t0) / blockers.dt)));
      const int k1 = stand ? last : std::min(last, static_cast<int>(std::ceil((legStart + t1) / blockers.dt)));
      for (int k = k0; k <= k1; ++k) {
        const float t = std::clamp(k * blockers.dt - legStart, t0, t1);
        const glm::vec2 p = t1 > t0 ? glm::mix(a, b, (t - t0) / (t1 - t0)) : a;
        const glm::vec2 q(trajectory[k].x, trajectory[k].z);
        if (glm::distance(p, q) < radius) return false;
      }
    }
    return true;
  };
  const auto timedPull = [&](bool includeTarget) {
    std::vector<glm::vec2> points = lattice;
    if (includeTarget && targetAppendable) points.push_back(targetXZ);
    std::vector<glm::vec3> path{glm::vec3(points.front().x, 0.0f, points.front().y)};
    float t = blockers.distanceOffset / speed;  // After any unfinished crossing.
    size_t i = 0;
    while (i + 1 < points.size()) {
      size_t j = points.size() - 1;
      for (; j > i; --j) {
        if (j > i + 1 && !navMesh_.GroundSegmentTraversable(points[i], points[j])) continue;
        if (segmentClear(points[i], points[j], t, j + 1 == points.size() && !climb)) break;
      }
      if (j == i) return false;  // Shifted timing left no way on.
      path.emplace_back(points[j].x, 0.0f, points[j].y);
      t += glm::distance(points[i], points[j]) / speed;
      i = j;
    }
    return accept(std::move(path));
  };
  for (const bool includeTarget : {true, false}) {
    if (timedPull(includeTarget)) return true;
    if (!targetAppendable) break;
  }

  // Fallback: pull taut (shortcuts past static obstacles only), lift onto
  // the terrain, then let the sweep judge the changed timing. Failing that, retry with
  // ever shorter shortcuts down to the raw lattice route, whose timing the
  // field already validated up to sampling error; failing even that (e.g.
  // the exact goal hop busts the budget), retry ending at the snapped node.
  const auto tryCandidate = [&](size_t lookahead, bool includeTarget) {
    std::vector<glm::vec2> points = lattice;
    if (includeTarget && targetAppendable) points.push_back(targetXZ);
    std::vector<glm::vec3> path{glm::vec3(points.front().x, 0.0f, points.front().y)};
    size_t i = 0;
    while (i + 1 < points.size()) {
      size_t j = std::min(points.size() - 1, i + lookahead);
      while (j > i + 1 && !navMesh_.GroundSegmentTraversable(points[i], points[j])) --j;
      path.emplace_back(points[j].x, 0.0f, points[j].y);
      i = j;
    }
    return accept(std::move(path));
  };
  for (const bool includeTarget : {true, false}) {
    for (const size_t lookahead : {size_t{48}, size_t{12}, size_t{4}, size_t{1}}) {
      if (tryCandidate(lookahead, includeTarget)) return true;
    }
    if (!targetAppendable) break;  // The two passes were identical.
  }
  outPath->clear();
  return false;
}

void GameLogic::ChooseMove() {
  RecordScope record(this, InputEvent{InputEvent::Op::ChooseMove});
  if (mode_ != InputMode::ActionMenu) return;
  // Start a fresh chain: drop any earlier move plan -- unless "then..." is
  // armed, in which case the new move is appended after it (issue #399).
  if (Unit* unit = FindUnit(selectedUnitId_.value_or(-1))) {
    if (!AppendArmedFor(*unit) && unit->plan.type == PlannedActionType::Move) {
      unit->plan = PlannedAction{};
      unit->planPrefix.clear();
    }
  }
  mode_ = InputMode::AwaitingMoveDestination;
  RefreshMoveFrontier();
  movePreviewPath_.clear();
  movePreviewRides_.clear();
  movePreviewValid_ = false;
}

void GameLogic::ChooseShoot() {
  RecordScope record(this, InputEvent{InputEvent::Op::ChooseShoot});
  if (mode_ != InputMode::ActionMenu) return;
  // An armed append keeps the current plan's route until the shot is
  // recorded (BeginSlotWrite then drops its later-round legs).
  if (const Unit* unit = FindUnit(selectedUnitId_.value_or(-1)); unit && !AppendArmedFor(*unit)) {
    ClearQueuedLegs(selectedUnitId_);
  }
  aimPreview_.reset();
  lockPreviewId_.reset();
  plannedShots_ = 1;
  mode_ = InputMode::AwaitingShootTarget;
}

int GameLogic::MaxShotsForSelected() const {
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter) return 1;
  return MaxShotsPerAction(shooter->weapon, constants::kRoundDuration - shooter->traversal.Remaining());
}

void GameLogic::SetPlannedShotCount(int count, Team byTeam) {
  InputEvent e{InputEvent::Op::SetShotCount};
  e.count = count;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingShootTarget) return;
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter || shooter->team != byTeam) return;
  // Clamp: never 0 (an action always fires at least one shot), never past
  // the weapon's magazine/round-window cap.
  plannedShots_ = std::clamp(count, 1, MaxShotsForSelected());
}

void GameLogic::ChoosePass() {
  RecordScope record(this, InputEvent{InputEvent::Op::ChoosePass});
  if (mode_ != InputMode::ActionMenu) return;
  Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  if (!unit) return;
  if (AppendArmedFor(*unit)) {
    // "then... pass": nothing more after the chain so far.
    DisarmAppend();
    selectedUnitId_.reset();
    mode_ = InputMode::AwaitingSelection;
    return;
  }
  unit->planPrefix.clear();
  unit->plan.type = PlannedActionType::Pass;
  ClearPlannedMove(&unit->plan);
  unit->plan.shootTargetId = -1;
  unit->plan.hasAimPoint = false;
  selectedUnitId_.reset();
  mode_ = InputMode::AwaitingSelection;
}

void GameLogic::ChooseThrow() {
  RecordScope record(this, InputEvent{InputEvent::Op::ChooseThrow});
  if (mode_ != InputMode::ActionMenu) return;
  const Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  if (!unit || unit->grenades <= 0) return;  // No supply: nothing to plan.
  // Judged where a "then..." throw would start (issue #399).
  if (AppendArmedFor(*unit)) {
    int spent = 0;
    for (const PlannedAction* a : SlotActions(*unit)) spent += a->type == PlannedActionType::Throw;
    if (spent >= unit->grenades || SlotBudgetSeconds(*unit) <= kChainEpsilon) return;
  } else {
    ClearQueuedLegs(selectedUnitId_);
  }
  aimPreview_.reset();
  lockPreviewId_.reset();
  throwFuse_ = 0.0f;
  mode_ = InputMode::AwaitingThrowTarget;
}

std::optional<ThrowPreview> GameLogic::PreviewThrow(const glm::vec3& rawPoint) const {
  const Unit* thrower = FindUnit(selectedUnitId_.value_or(-1));
  if (!thrower) return std::nullopt;
  const Unit from = SlotStartUnit(*thrower);
  const glm::vec3 point = ClampThrowPoint(from, rawPoint);
  if (!CanPlanThrowAt(*thrower, point)) return std::nullopt;
  ThrowPreview flight = CachedThrowFor(from, point, ThrowAimFuse());
  flight.releaseAt = SlotStartSeconds(*thrower);
  return flight;
}

bool GameLogic::CanPlanThrowAt(const Unit& unit, const glm::vec3& point) const {
  Unit from = SlotStartUnit(unit);
  for (const PlannedAction* a : SlotActions(unit)) {
    if (a->type == PlannedActionType::Throw) --from.grenades;
  }
  // No round-window gate (issue #513): a grenade that goes off after the
  // 5 s mark carries over into the next round.
  return CanThrowAt(from, point);
}

namespace {
// Defined with the aim-ray helpers below.
bool IntersectAimSurface(const glm::vec3& origin, const glm::vec3& dir, const Scene& scene,
                         const std::vector<Obstacle>& obstacles, glm::vec3* outPoint);
}  // namespace

glm::vec3 GameLogic::ClampThrowPoint(const Unit& thrower, const glm::vec3& point) const {
  if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) return point;
  const glm::vec3 from = thrower.PlanningPosition();
  const glm::vec2 offset(point.x - from.x, point.z - from.z);
  const float distance = glm::length(offset);
  if (distance <= constants::kThrowRange) return point;
  // A hair inside the range so the clamped point passes CanThrowAt's
  // <= kThrowRange test after float rounding.
  const glm::vec2 xz = glm::vec2(from.x, from.z) +
                       offset / distance * (constants::kThrowRange - 1e-3f);
  // The topmost surface there: drop a vertical ray from well above the
  // tallest geometry (a roof, a deck, a wall top, else the ground/terrain).
  float top = std::max(from.y, point.y);
  for (const Obstacle& o : sightObstacles_) top = std::max(top, o.bounds.max.y);
  for (const WalkSurface& w : scene_.walkSurfaces) {
    for (const glm::vec3& v : w.vertices) top = std::max(top, v.y);
  }
  const glm::vec3 origin(xz.x, top + 10.0f, xz.y);
  glm::vec3 surface;
  if (IntersectAimSurface(origin, glm::vec3(0.0f, -1.0f, 0.0f), scene_, sightObstacles_, &surface)) {
    return glm::vec3(xz.x, surface.y, xz.y);
  }
  return glm::vec3(xz.x, scene_.ground.HeightAt(xz.x, xz.y), xz.y);
}

void GameLogic::SetThrowFuse(float seconds, Team byTeam) {
  InputEvent e{InputEvent::Op::SetThrowFuse};
  e.value = seconds;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingThrowTarget) return;
  const Unit* thrower = FindUnit(selectedUnitId_.value_or(-1));
  if (!thrower || thrower->team != byTeam) return;
  throwFuse_ = NormalizeThrowFuse(seconds);
}

float GameLogic::ThrowAimFuse() const {
  return throwFuse_ > 0.0f ? throwFuse_ : constants::kGrenadeFuseSeconds;
}

std::vector<ThrowPreview> GameLogic::PlannedThrowsFor(const Unit& unit) const {
  std::vector<ThrowPreview> out;
  const std::vector<const PlannedAction*> chain = ChainActions(unit);
  std::vector<const PlannedAction*> before;
  float clock = 0.0f;
  for (const PlannedAction* a : chain) {
    // A carried throw already in progress has its grenade in the air.
    if (a->type == PlannedActionType::Throw && a->hasAimPoint && a->progress <= 0.0f) {
      const Unit from = ChainStandIn(unit, before);
      ThrowPreview flight = CachedThrowFor(from, a->aimPoint, ThrowFuseOf(*a));
      flight.releaseAt = clock;
      out.push_back(std::move(flight));
    }
    clock += ActionSeconds(unit, *a);
    before.push_back(a);
  }
  return out;
}

ThrowPreview GameLogic::PredictThrowFor(const Unit& thrower, const glm::vec3& point,
                                        float fuse) const {
  ThrowPreview flight =
      SimulateThrow(thrower, point, sightObstacles_, scene_.walkSurfaces, scene_.ground, fuse);
  flight.blastRadius = grenadeBlastRadius_;
  return flight;
}

const ThrowPreview& GameLogic::CachedThrowFor(const Unit& thrower, const glm::vec3& point,
                                              float fuse) const {
  for (const ThrowCacheEntry& e : throwCache_) {
    if (e.throwerId == thrower.id && e.from == thrower.PlanningPosition() && e.point == point &&
        e.fuse == fuse && e.blastRadius == grenadeBlastRadius_ &&
        e.revision == geometryRevision_) {
      return e.flight;
    }
  }
  // Small and bounded: one entry per planned throw plus the hover preview.
  constexpr size_t kMaxEntries = 16;
  if (throwCache_.size() >= kMaxEntries) throwCache_.erase(throwCache_.begin());
  ThrowCacheEntry entry;
  entry.throwerId = thrower.id;
  entry.from = thrower.PlanningPosition();
  entry.point = point;
  entry.fuse = fuse;
  entry.blastRadius = grenadeBlastRadius_;
  entry.revision = geometryRevision_;
  entry.flight = PredictThrowFor(thrower, point, fuse);
  throwCache_.push_back(std::move(entry));
  return throwCache_.back().flight;
}

bool GameLogic::GrenadePointVisibleTo(Team team, const glm::vec3& position) const {
  return IsPointVisibleToTeam(team, position, scene_.units, sightObstacles_,
                              scene_.walkSurfaces, scene_.ground);
}

void GameLogic::RefreshGrenadeViews() {
  grenadeViews_.clear();
  for (const ActiveGrenade& grenade : activeGrenades_) {
    if (grenade.exploded) continue;
    GameSnapshot::Grenade view;
    view.thrower = grenade.throwerId;
    view.team = grenade.team;
    view.position = ThrowPositionAt(grenade.flight, executionElapsed_ - grenade.launchAt);
    grenadeViews_.push_back(view);
  }
}

void GameLogic::DetonateGrenade(const ActiveGrenade& grenade) {
  Explosion explosion;
  explosion.team = grenade.team;
  explosion.position = grenade.flight.landing;
  explosion.radius = grenade.flight.blastRadius;
  // Stamped with the fixed fuse, not the tick that crossed it, so the wire
  // timing is identical however the frame loop slices the round.
  explosion.at = grenade.launchAt + grenade.flight.fuse;
  explosion.seed = static_cast<uint32_t>(roundNumber_) * 0x9e3779b9u ^
                   static_cast<uint32_t>(grenade.throwerId + 1);
  explosions_.push_back(explosion);
  if (recorder_.ptr) {
    char buf[160];
    std::snprintf(buf, sizeof buf, "explosion pos=(%.4f,%.4f,%.4f) r=%.2f exec=%.4f round=%d",
                  explosion.position.x, explosion.position.y, explosion.position.z,
                  explosion.radius, executionElapsed_, roundNumber_);
    LogSim(buf);
  }

  // Blast resolution: every figure whose torso is inside the radius dies,
  // unless cover blocks the line from the (slightly lifted) blast centre to
  // the torso; with friendly fire off the thrower's team is spared entirely.
  const glm::vec3 centre =
      explosion.position + glm::vec3(0.0f, constants::kGrenadeBlastLift, 0.0f);
  for (Unit& unit : scene_.units) {
    if (!unit.alive) continue;
    if (!grenade.debug && !friendlyFire_ && unit.team == grenade.team) continue;
    const glm::vec3 torso = unit.position + glm::vec3(0.0f, constants::kTorsoAimHeight, 0.0f);
    if (glm::distance(torso, explosion.position) > explosion.radius) continue;
    if (!LineOfSightClear(centre, torso, sightObstacles_, scene_.walkSurfaces, scene_.ground)) {
      continue;
    }
    // Like a connecting blind shot, a blast kill reveals the victim to the
    // thrower's side (recorded before the kill so the ghost survives it).
    if (!grenade.debug && unit.team != grenade.team) RecordFirstSight(grenade.team, unit);
    glm::vec3 dir = unit.position - explosion.position;
    dir.y = 0.0f;
    if (glm::length(dir) < 1e-4f) {
      dir = unit.FacingDirection();
    } else {
      dir = glm::normalize(dir);
    }
    if (recorder_.ptr) {
      char buf[96];
      std::snprintf(buf, sizeof buf, "blast kill unit=%d exec=%.4f round=%d", unit.id,
                    executionElapsed_, roundNumber_);
      LogSim(buf);
    }
    // Away from the blast centre, scaled by distance (closer = harder throw).
    KnockDown(unit, dir, true, BlastPush(glm::distance(torso, explosion.position), explosion.radius));
  }

  // Destruction: the same fracture plan the debug bomb applies, after the
  // kills so cover still shielded figures from the intact geometry. The
  // chunks fly through the world log like a bomb's (clients rebuild them).
  BombSpec spec;
  spec.position = explosion.position;
  spec.radius = explosion.radius;
  spec.impulse = grenadeImpulse_;
  spec.seed = ExplosionSeed(matchSeed_, roundNumber_, kGrenadeBombIdBase + grenade.throwerId);
  spec.round = roundNumber_;
  spec.at = executionElapsed_;
  FlushPendingWorld();
  ApplyDestructionPlan(spec);
}

void GameLogic::PlaceThrowPoint(const glm::vec3& point, Team byTeam) {
  InputEvent e{InputEvent::Op::PlaceThrowPoint};
  e.point = point;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingThrowTarget) return;
  const Unit* thrower = FindUnit(selectedUnitId_.value_or(-1));
  if (!thrower || thrower->team != byTeam) return;
  // Past the range: locked to the farthest reachable point that way (issue #513).
  const glm::vec3 clamped = ClampThrowPoint(SlotStartUnit(*thrower), point);
  if (!CanPlanThrowAt(*thrower, clamped)) return;  // No supply / bad point: ignored.
  aimPreview_ = AimPreview{clamped};
}

void GameLogic::ConfirmThrow(Team byTeam) {
  InputEvent e{InputEvent::Op::ConfirmThrow};
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingThrowTarget || !aimPreview_) return;
  Unit* thrower = FindUnit(selectedUnitId_.value_or(-1));
  if (!thrower || thrower->team != byTeam) return;
  if (!CanPlanThrowAt(*thrower, aimPreview_->point)) return;
  BeginSlotWrite(*thrower);
  thrower->plan = PlannedAction{};
  thrower->plan.type = PlannedActionType::Throw;
  thrower->plan.hasAimPoint = true;
  thrower->plan.aimPoint = aimPreview_->point;
  thrower->plan.throwFuse = throwFuse_;
  aimPreview_.reset();
  throwFuse_ = 0.0f;
  selectedUnitId_.reset();
  DisarmAppend();
  mode_ = InputMode::AwaitingSelection;
}

void GameLogic::ChoosePeek(int side) {
  InputEvent e{InputEvent::Op::ChoosePeek};
  e.count = side;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::ActionMenu) return;
  Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  if (!unit || !unit->alive) return;
  bool available = false;
  // Judged where the peek would start: after the chain so far (issue #399).
  for (const PeekOption& option : PeekOptions(sightObstacles_, SlotStartPosition(*unit))) {
    available |= option.side == side;
  }
  if (!available) return;  // Not on a tactical tile / that corner isn't open.
  if (AppendArmedFor(*unit) && SlotBudgetSeconds(*unit) <= kChainEpsilon) return;
  BeginSlotWrite(*unit);
  unit->plan.type = PlannedActionType::Peek;
  unit->plan.peekSide = side;
  ClearPlannedMove(&unit->plan);
  unit->plan.shootTargetId = -1;
  unit->plan.hasAimPoint = false;
  selectedUnitId_.reset();
  DisarmAppend();
  mode_ = InputMode::AwaitingSelection;
}

std::vector<PeekOption> GameLogic::PeekOptionsForSelected() const {
  if (mode_ != InputMode::ActionMenu) return {};
  const Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  if (!unit || !unit->alive) return {};
  return PeekOptions(sightObstacles_, SlotStartPosition(*unit));
}

// --- Multi-action turns (issue #399) ---

bool GameLogic::AppendArmedFor(const Unit& unit) const {
  return appendUnit_ && *appendUnit_ == unit.id && selectedUnitId_ == unit.id;
}

bool GameLogic::AppendPending() const {
  const Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  return unit && AppendArmedFor(*unit);
}

void GameLogic::DisarmAppend() {
  appendUnit_.reset();
  appendWritten_ = false;
}

bool GameLogic::CanChooseThen() const {
  if (mode_ != InputMode::ActionMenu || AppendPending()) return false;
  const Unit* unit = FindUnit(selectedUnitId_.value_or(-1));
  return unit && IsChainAction(unit->plan) && CanAppendAction(*unit);
}

void GameLogic::ChooseThen() {
  RecordScope record(this, InputEvent{InputEvent::Op::ChooseThen});
  if (!CanChooseThen()) return;
  appendUnit_ = selectedUnitId_;
  appendWritten_ = false;
}

std::vector<const PlannedAction*> GameLogic::SlotActions(const Unit& unit) const {
  // The carried-over remainder always plays first. Only an armed "then..."
  // keeps the chain planned so far ahead of the slot: without it, the action
  // being planned re-plans the whole turn (BeginSlotWrite drops the prefix).
  std::vector<const PlannedAction*> actions;
  for (const PlannedAction& a : unit.carry) {
    if (IsChainAction(a)) actions.push_back(&a);
  }
  if (!AppendArmedFor(unit)) return actions;
  for (const PlannedAction& a : unit.planPrefix) {
    if (IsChainAction(a)) actions.push_back(&a);
  }
  if (!appendWritten_ && IsChainAction(unit.plan)) actions.push_back(&unit.plan);
  return actions;
}

float GameLogic::SlotStartSeconds(const Unit& unit) const {
  float t = 0.0f;
  for (const PlannedAction* a : SlotActions(unit)) t += ActionSeconds(unit, *a);
  return t;
}

glm::vec3 GameLogic::SlotStartPosition(const Unit& unit) const {
  return ChainEndPosition(unit, SlotActions(unit));
}

Unit GameLogic::SlotStartUnit(const Unit& unit) const {
  return ChainStandIn(unit, SlotActions(unit));
}

float GameLogic::SlotBudgetSeconds(const Unit& unit) const {
  return std::max(0.0f, kTurnBudgetSeconds - SlotStartSeconds(unit));
}

float GameLogic::SlotMoveBudget(const Unit& unit) const {
  return SlotBudgetSeconds(unit) * unit.runSpeed;
}

void GameLogic::BeginSlotWrite(Unit& unit) {
  if (AppendArmedFor(unit)) {
    if (!appendWritten_) {
      PlannedAction done = unit.plan;
      // Later-round legs belong to the chain's last action only.
      done.queuedLegs.clear();
      done.queuedLegRides.clear();
      unit.planPrefix.push_back(std::move(done));
      unit.plan = PlannedAction{};
      appendWritten_ = true;
    }
    return;
  }
  unit.planPrefix.clear();
}

bool GameLogic::IsUnitPeeking(int unitId) const {
  for (const ActivePeek& peek : activePeeks_) {
    if (peek.unitId == unitId) return true;
  }
  return false;
}

void GameLogic::CancelAction() {
  RecordScope record(this, InputEvent{InputEvent::Op::CancelAction});
  if (mode_ == InputMode::AwaitingMoveDestination) {
    // Esc abandons the whole chain being planned. An appended move only
    // abandons itself: the chain before it is restored (issue #399).
    if (Unit* unit = FindUnit(selectedUnitId_.value_or(-1))) {
      if (AppendArmedFor(*unit)) {
        if (appendWritten_ && !unit->planPrefix.empty()) {
          unit->plan = unit->planPrefix.back();
          unit->planPrefix.pop_back();
        }
        appendWritten_ = false;
      } else if (unit->plan.type == PlannedActionType::Move) {
        unit->plan = PlannedAction{};
        unit->planPrefix.clear();
      }
    }
  }
  if (mode_ == InputMode::AwaitingMoveDestination || mode_ == InputMode::AwaitingShootTarget ||
      mode_ == InputMode::AwaitingThrowTarget) {
    mode_ = InputMode::ActionMenu;
    ClearMoveOverlays();
    aimPreview_.reset();
    lockPreviewId_.reset();
    plannedShots_ = 1;
  } else if (mode_ == InputMode::ActionMenu) {
    DisarmAppend();
    if (Unit* unit = FindUnit(selectedUnitId_.value_or(-1))) NormalizeChain(unit);
    mode_ = InputMode::AwaitingSelection;
    selectedUnitId_.reset();
  }
}

float ShotProfileHitChance(const ShotProfile& profile, float angleDegrees, float distance) {
  const float absAngle = std::fabs(angleDegrees);
  if (absAngle >= profile.halfAngleDegrees) return 0.0f;
  constexpr float kHalfPi = 1.57079632679489661923f;
  const float angleFalloff = std::cos(glm::radians(absAngle) / glm::radians(profile.halfAngleDegrees) * kHalfPi);
  const float rangeFalloff = 1.0f / (1.0f + std::max(distance, 0.0f) / profile.range);
  return profile.maxChance * angleFalloff * rangeFalloff;
}

float ShotConeAlpha(const ShotProfile& profile, float distance) {
  const float t = glm::clamp(distance / profile.range, 0.0f, 1.0f);
  return constants::kConeStartAlpha * (1.0f - t);
}

float GameLogic::ShotHitChance(const Unit& shooter, const Unit& target) const {
  const ShotProfile& profile = kDefaultShotProfile;  // Future: derive from shooter's role.
  if (shooter.HandsOnLedge() || IsUnitRiding(shooter.id)) return 0.0f;
  const glm::vec3 eye = shooter.EyePosition();
  // Pose-aware: a crouched target is sighted (and range-judged) at its
  // crouched head, so cover tall enough to hide it blocks the lock too.
  const glm::vec3 targetEye = target.SightPosition();
  if (!InFovCone(eye, shooter.FacingDirection(), targetEye, profile.halfAngleDegrees,
                 std::numeric_limits<float>::infinity()) ||
      !LineOfSightClear(eye, targetEye, sightObstacles_, scene_.walkSurfaces, scene_.ground)) {
    return 0.0f;
  }
  const glm::vec3 toTarget = targetEye - eye;
  const float distance = glm::length(toTarget);
  const glm::vec3 fwd = glm::normalize(glm::vec3(shooter.FacingDirection().x, 0.0f, shooter.FacingDirection().z));
  float angle = 0.0f;
  if (glm::length(glm::vec2(toTarget.x, toTarget.z)) > 1e-6f) {
    const glm::vec3 dir = glm::normalize(glm::vec3(toTarget.x, 0.0f, toTarget.z));
    angle = glm::degrees(std::acos(glm::clamp(glm::dot(fwd, dir), -1.0f, 1.0f)));
  }
  return ShotProfileHitChance(profile, angle, distance);
}

float GameLogic::LockedShotHitChance(const Unit& shooter, const Unit& target) const {
  const float chance = ShotHitChance(shooter, target);
  if (chance <= 0.0f) return 0.0f;
  const glm::vec3 aimPoint = target.TorsoAimPosition();
  const Unit aimed = AimedAt(shooter, aimPoint);
  return LineOfSightClear(ShotOrigin(aimed), aimPoint, sightObstacles_,
                          scene_.walkSurfaces, scene_.ground) ? chance : 0.0f;
}

float GameLogic::RollShot() {
  if (shotRollSource_) return shotRollSource_();
  // Drawn by hand: <random> distributions aren't specified across stdlibs.
  return static_cast<float>(shotRng_() >> 8) / 16777216.0f;
}

bool GameLogic::ResolveShot(Unit& shooter, Unit& target, bool* fired) {
  const float chance = ShotHitChance(shooter, target);
  if (fired) *fired = chance > 0.0f;
  if (chance <= 0.0f) return false;
  const bool hit = RollShot() < chance;
  ApplyShot(shooter, target, hit);
  return hit;
}

void GameLogic::PlayShootBeat(Unit& shooter, float aimYaw, float sinceShot) {
  // Presentation only: the shooter's quick-draw beat, aimed at the actual
  // bearing (which may sit anywhere inside the FOV cone). Played for misses
  // too -- the shot was taken. A follow-up shot of a burst lands while the
  // beat is still playing: it re-triggers just the recoil kick (the weapon
  // stays shouldered) instead of re-drawing from the carry pose.
  shooter.shootElapsed =
      (shooter.shootElapsed >= 0.0f ? constants::kShootRecoilStart : 0.0f) + sinceShot;
  shooter.shootAimYaw = aimYaw;
}

float SupportBelow(const Scene& scene, const glm::vec3& p) {
  float support = scene.ground.HeightAt(p.x, p.z);
  const float ceiling = p.y + 0.05f;
  for (const WalkSurface& s : scene.walkSurfaces) {
    if (s.dead || s.vertices.size() < 3 || !SurfaceContainsXZ(s, p.x, p.z)) continue;
    const float y = SurfaceHeightAt(s, p.x, p.z);
    if (y <= ceiling) support = std::max(support, y);
  }
  for (const Obstacle& o : scene.obstacles) {
    const AABB& b = o.bounds;
    if (o.dead || o.navOnly || b.max.y > ceiling || b.max.y <= support || p.x < b.min.x ||
        p.x > b.max.x || p.z < b.min.z || p.z > b.max.z ||
        !PointInConvexPolygon({p.x, p.z}, ObstacleFootprint(o))) continue;
    support = b.max.y;
  }
  return support;
}

bool GameLogic::IsFalling(const Unit& unit) {
  return !unit.alive && unit.knockdownElapsed >= 0.0f &&
         unit.knockdownElapsed < constants::kKnockdownMaxSeconds;
}

void GameLogic::KnockDown(Unit& target, const glm::vec3& dir, bool blast, float push) {
  if (recorder_.ptr) {
    char buf[256];
    std::snprintf(buf, sizeof buf,
                  "knockdown unit=%d pos=(%.4f,%.4f,%.4f) dir=(%.4f,%.4f,%.4f) exec=%.4f round=%d",
                  target.id, target.position.x, target.position.y, target.position.z, dir.x, dir.y,
                  dir.z, executionElapsed_, roundNumber_);
    LogSim(buf);
  }
  // up x dir: tipping around this axis leans the figure toward dir.
  // A blast sets the axis length to 1 + push (BlastModel.h; the ragdoll reads it back as the
  // blast strength; everything else normalises the axis).
  const glm::vec3 axis = glm::vec3(dir.z, 0.0f, -dir.x) * (blast ? BlastAxisLength(push) : 1.0f);
  if (IsFalling(target)) {
    // Already going down: the new hit shoves the falling body.
    constexpr size_t kMaxImpacts = 8;
    if (target.knockdownImpacts.size() < kMaxImpacts) {
      target.knockdownImpacts.push_back({target.knockdownElapsed, axis});
    }
    return;
  }
  target.alive = false;
  target.knockdownAxis = axis;
  target.knockdownElapsed = 0.0f;
  target.knockdownImpacts.clear();
  // Shot on the cable: leave the ride and fall to the ground below it.
  target.knockdownDrop = 0.0f;
  target.knockdownVelocity = glm::vec3(0.0f);
  if (target.traversal.Active()) {
    // Killed in mid-crossing: the body carries on from the arc with the
    // speed it had, onto whatever is below. The rest of the route is off.
    const TraversalLink& link = target.traversal.link;
    const float phase = target.traversal.phase;
    constexpr float kDt = 0.01f, kMaxMomentum = 8.0f;
    const float a = std::max(0.0f, phase - kDt), b = std::min(1.0f, phase + kDt);
    glm::vec3 v = (link.Position(b) - link.Position(a)) / ((b - a) * link.Seconds());
    if (glm::length(v) > kMaxMomentum) v = glm::normalize(v) * kMaxMomentum;
    target.knockdownVelocity = v;
    target.knockdownDrop = std::max(0.0f, target.position.y - SupportBelow(scene_, target.position));
    target.plan = PlannedAction{};
  }
  target.knockdownRideTravel = target.rideTravel;
  if (target.rideTravel >= 0.0f) {
    target.knockdownDrop = std::max(
        0.0f, target.position.y - scene_.ground.HeightAt(target.position.x, target.position.z));
    target.rideTravel = -1.0f;
  }
}

void GameLogic::ApplyShot(Unit& shooter, Unit& target, bool hit) {
  glm::vec3 dir = target.position - shooter.position;
  dir.y = 0.0f;
  if (glm::length(dir) < 1e-4f) dir = shooter.FacingDirection();
  dir = glm::normalize(dir);
  PlayShootBeat(shooter, std::atan2(dir.z, dir.x));
  Unit aimed = shooter;
  aimed.facingYaw = shooter.shootAimYaw;
  RecordTracer(shooter, ShotOrigin(aimed), target.SightPosition());
  if (recorder_.ptr) {
    char buf[160];
    std::snprintf(buf, sizeof buf, "shot shooter=%d target=%d hit=%d exec=%.4f round=%d",
                  shooter.id, target.id, hit ? 1 : 0, executionElapsed_, roundNumber_);
    LogSim(buf);
  }
  if (hit) {
    // Sighting is recorded before the kill so first sight never loses its ghost.
    RecordFirstSight(shooter.team, target);
    KnockDown(target, dir);
  }
}

namespace {

// Nearest aimable-surface hit along a camera ray: the ground (flat plane or
// sampled terrain, inside the map square), slab tops, walk surfaces
// (decks/ramps) and drawn obstacle faces -- a wall is a legitimate aim surface
// (area denial). Mirrors what the renderer draws, so the "+" selector lands
// where the player actually pointed.
bool IntersectAimSurface(const glm::vec3& origin, const glm::vec3& dir, const Scene& scene,
                         const std::vector<Obstacle>& obstacles,
                         glm::vec3* outPoint) {
  bool found = false;
  float bestT = std::numeric_limits<float>::infinity();
  const auto consider = [&](float t) {
    if (t >= 0.0f && t < bestT) {
      bestT = t;
      found = true;
    }
  };

  if (scene.ground.Empty()) {
    if (std::fabs(dir.y) > 1e-6f) {
      const float t = -origin.y / dir.y;
      if (t >= 0.0f) {
        const glm::vec3 p = origin + dir * t;
        if (InsidePlayableArea(scene, p.x, p.z)) {
          consider(t);
        }
      }
    }
  } else if (origin.y > scene.ground.HeightAt(origin.x, origin.z)) {
    // Coarse ray-march refined by bisection, same approach as the app's
    // terrain click picking.
    constexpr float kCoarseStep = 0.5f;
    constexpr float kMaxDistance = 2000.0f;
    float prevT = 0.0f;
    for (float t = kCoarseStep; t <= kMaxDistance; t += kCoarseStep) {
      const glm::vec3 p = origin + dir * t;
      if (p.y - scene.ground.HeightAt(p.x, p.z) <= 0.0f) {
        float lo = prevT, hi = t;
        for (int i = 0; i < 24; ++i) {
          const float mid = 0.5f * (lo + hi);
          const glm::vec3 q = origin + dir * mid;
          (q.y - scene.ground.HeightAt(q.x, q.z) <= 0.0f ? hi : lo) = mid;
        }
        const float hitT = 0.5f * (lo + hi);
        const glm::vec3 hit = origin + dir * hitT;
        if (InsidePlayableArea(scene, hit.x, hit.z)) {
          consider(hitT);
        }
        break;
      }
      prevT = t;
    }
  }

  float t = 0.0f;
  for (const Obstacle& obstacle : obstacles) {
    // Nav-only walls are never drawn (the 200-high boundary ring past a round
    // map's edge, cliff/stair guards, tree trunks): aiming at one would put
    // the mark in mid-air where the player sees nothing.
    if (obstacle.navOnly) continue;
    if (RayIntersectsObstacle(origin, dir, obstacle, &t)) consider(t);
  }
  for (const AABB& slab : scene.sidewalks) {
    if (RayIntersectsAABB(origin, dir, slab, &t)) consider(t);
  }
  // Same deck thickness as the LOS raycast, so aimable decks and occluding
  // decks are one and the same slab.
  constexpr float kDeckThickness = 0.45f;
  for (const WalkSurface& surface : scene.walkSurfaces) {
    if (RayIntersectsWalkSurface(origin, dir, surface, kDeckThickness, &t)) consider(t);
  }

  if (found && outPoint) *outPoint = origin + dir * bestT;
  return found;
}

// A unit under a ray: its body box (parked on the tile) or -- mid-peek --
// the upper body leaned out past the corner (Unit::PeekLeanBounds), so what
// the peek exposes really can be aimed at and struck. Nearest hit wins.
bool RayIntersectsUnit(const glm::vec3& origin, const glm::vec3& dir, const Unit& unit,
                       float* outT) {
  float tBody = 0.0f, tLean = 0.0f;
  const bool body = RayIntersectsAABB(origin, dir, unit.Bounds(), &tBody);
  const bool lean = unit.alive && unit.peekElapsed >= 0.0f &&
                    RayIntersectsAABB(origin, dir, unit.PeekLeanBounds(), &tLean);
  if (!body && !lean) return false;
  *outT = body && lean ? std::min(tBody, tLean) : (body ? tBody : tLean);
  return true;
}

}  // namespace

bool GameLogic::IsAimSurfaceVisible(const glm::vec3& point) const {
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter) return false;
  const glm::vec3 eye = shooter->EyePosition();
  if (glm::distance(eye, point) > constants::kSightRange) return false;
  // Lifted a hair off the surface so the LOS segment doesn't graze the very
  // triangle/face the point sits on. No FOV cone: the figure turns to shoot.
  const glm::vec3 probe = point + glm::vec3(0.0f, 0.05f, 0.0f);
  return LineOfSightClear(eye, probe, sightObstacles_, scene_.walkSurfaces, scene_.ground);
}

GameLogic::AimRayResult GameLogic::ResolveAimRay(const glm::vec3& origin,
                                                 const glm::vec3& direction) const {
  AimRayResult result;
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter) return result;
  if (glm::length(direction) < 1e-6f) return result;
  const glm::vec3 dir = glm::normalize(direction);

  {
    // A figure under the cursor beats the surface behind it, keeping the
    // existing lock-on flow. Only enemies the shooter's team can currently
    // see are pickable -- the same fog rule as rendering.
    const TeamVisibility visibility = ComputeVisibility(shooter->team);
    float bestT = std::numeric_limits<float>::infinity();
    for (const Unit& unit : scene_.units) {
      if (!unit.alive || unit.team == shooter->team || !visibility.UnitVisible(unit.id)) continue;
      float t = 0.0f;
      if (RayIntersectsUnit(origin, dir, unit, &t) && t < bestT) {
        bestT = t;
        result.unitId = unit.id;
      }
    }
    if (result.unitId >= 0) {
      result.kind = AimRayResult::Kind::Unit;
      return result;
    }

    glm::vec3 surface;
    if (IntersectAimSurface(origin, dir, scene_, sightObstacles_, &surface) && IsAimSurfaceVisible(surface)) {
      result.kind = AimRayResult::Kind::Surface;
      result.point = surface;
      return result;
    }
  }

  // Nothing aimable under the cursor (sky, or ground the shooter can't see).
  return result;
}

void GameLogic::ClickAimRay(const glm::vec3& origin, const glm::vec3& direction, Team byTeam) {
  InputEvent e{InputEvent::Op::ClickAimRay};
  e.point = origin;
  e.direction = direction;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingShootTarget) return;
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter || shooter->team != byTeam) return;
  const AimRayResult aim = ResolveAimRay(origin, direction);
  if (aim.kind == AimRayResult::Kind::Unit) {
    // Stage the lock; the shot-level bar stays up until Fire confirms.
    aimPreview_.reset();
    lockPreviewId_ = aim.unitId;
    return;
  }
  if (aim.kind == AimRayResult::Kind::Surface) PlaceAimPoint(aim.point, byTeam);
}

void GameLogic::ClickThrowRay(const glm::vec3& origin, const glm::vec3& direction, Team byTeam) {
  InputEvent e{InputEvent::Op::ClickThrowRay};
  e.point = origin;
  e.direction = direction;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingThrowTarget) return;
  const Unit* thrower = FindUnit(selectedUnitId_.value_or(-1));
  if (!thrower || thrower->team != byTeam) return;
  if (const auto surface = ResolveThrowRay(origin, direction)) PlaceThrowPoint(*surface, byTeam);
}

std::optional<glm::vec3> GameLogic::ResolveThrowRay(const glm::vec3& origin,
                                                    const glm::vec3& direction) const {
  const float len = glm::length(direction);
  if (len < 1e-6f || !std::isfinite(len)) return std::nullopt;
  glm::vec3 surface;
  if (!IntersectAimSurface(origin, direction / len, scene_, sightObstacles_, &surface)) {
    // Into the sky / off the map: a far point along the ray, which the
    // range clamp pulls back to the farthest reachable spot that way.
    constexpr float kFar = 1000.0f;
    return origin + direction / len * kFar;
  }
  return surface;
}

void GameLogic::PlaceAimPoint(const glm::vec3& point, Team byTeam) {
  InputEvent e{InputEvent::Op::PlaceAimPoint};
  e.point = point;
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingShootTarget) return;
  const Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter || shooter->team != byTeam) return;
  lockPreviewId_.reset();
  aimPreview_ = AimPreview{point};
}

void GameLogic::ConfirmAim(Team byTeam) {
  InputEvent e{InputEvent::Op::ConfirmAim};
  e.team = byTeam;
  RecordScope record(this, std::move(e));
  if (mode_ != InputMode::AwaitingShootTarget || (!aimPreview_ && !lockPreviewId_)) return;
  Unit* shooter = FindUnit(selectedUnitId_.value_or(-1));
  if (!shooter || shooter->team != byTeam) return;
  if (lockPreviewId_) {
    const Unit* target = FindUnit(*lockPreviewId_);
    if (!target || !target->alive) {
      lockPreviewId_.reset();
      return;
    }
    CommitLockedShot(*shooter, *lockPreviewId_);
    return;
  }
  BeginSlotWrite(*shooter);
  shooter->plan.type = PlannedActionType::Shoot;
  shooter->plan.shootTargetId = -1;
  shooter->plan.hasAimPoint = true;
  shooter->plan.aimPoint = aimPreview_->point;
  shooter->plan.shots = plannedShots_;
  ClearPlannedMove(&shooter->plan);
  aimPreview_.reset();
  lockPreviewId_.reset();
  plannedShots_ = 1;
  selectedUnitId_.reset();
  DisarmAppend();
  mode_ = InputMode::AwaitingSelection;
}

glm::vec3 GameLogic::ShotOrigin(const Unit& aimed) const {
  // A figure leaning on a wall, deck edge or pier has its gun tip (0.85 ahead,
  // 0.3 aside) poked into or through that blocker; the bullet must not then
  // fight the very thing the figure leans on. If the tip is not reachable from
  // the body, fire from the body's own gun-height point instead.
  const glm::vec3 muzzle = aimed.MuzzlePosition();
  const glm::vec3 body = aimed.position + aimed.PeekLeanOffset() +
                         glm::vec3(0.0f, constants::kMuzzleHeight, 0.0f);
  if (LineOfSightClear(body, muzzle, sightObstacles_, scene_.walkSurfaces, scene_.ground)) {
    return muzzle;
  }
  return body;
}

Unit GameLogic::AimedAt(const Unit& shooter, const glm::vec3& point) {
  // The shot leaves the muzzle of the figure already turned to its aim
  // point.
  Unit aimed = shooter;
  const glm::vec3 flat(point.x - shooter.position.x, 0.0f, point.z - shooter.position.z);
  if (glm::length(flat) > 1e-4f) aimed.facingYaw = std::atan2(flat.z, flat.x);
  return aimed;
}

std::vector<GameLogic::AimTraceCandidate> GameLogic::AimTraceCandidates(
    const Unit& shooter, const glm::vec3& aimPoint) const {
  const Unit aimed = AimedAt(shooter, aimPoint);
  const glm::vec3 muzzle = ShotOrigin(aimed);
  glm::vec3 dir = aimPoint - muzzle;
  if (glm::length(dir) < 1e-4f) {
    dir = aimed.FacingDirection();
  } else {
    dir = glm::normalize(dir);
  }
  return RayTraceCandidates(shooter, muzzle, dir, aimed.FacingDirection());
}

std::vector<GameLogic::AimTraceCandidate> GameLogic::RayTraceCandidates(
    const Unit& shooter, const glm::vec3& muzzle, const glm::vec3& dir,
    const glm::vec3& fwd) const {
  std::vector<AimTraceCandidate> candidates;
  for (const Unit& unit : scene_.units) {
    // A body still falling is hit like a live figure (it gets shoved).
    if ((!unit.alive && !IsFalling(unit)) || unit.id == shooter.id) continue;
    if (!friendlyFire_ && unit.team == shooter.team) continue;  // Transparent to the trace.
    float t = 0.0f;
    if (!RayIntersectsUnit(muzzle, dir, unit, &t)) continue;
    if (t < 0.0f || t > constants::kAimTraceRange) continue;
    // Walls/decks/terrain between the muzzle and the figure stop the bullet
    // before it gets there -- and, the ray being straight, before anything
    // beyond it too.
    const glm::vec3 entry = muzzle + dir * t;
    if (!LineOfSightClear(muzzle, entry, sightObstacles_, scene_.walkSurfaces, scene_.ground)) {
      continue;
    }
    // Same profile falloff as a locked shot, at the struck figure's actual
    // bearing/distance (the bearing is near-zero for anything on the ray).
    const glm::vec3 toEye = unit.SightPosition() - muzzle;
    float angle = 0.0f;
    if (glm::length(glm::vec2(toEye.x, toEye.z)) > 1e-6f) {
      const glm::vec3 to = glm::normalize(glm::vec3(toEye.x, 0.0f, toEye.z));
      angle = glm::degrees(std::acos(glm::clamp(glm::dot(fwd, to), -1.0f, 1.0f)));
    }
    AimTraceCandidate candidate;
    candidate.unitId = unit.id;
    candidate.chance = ShotProfileHitChance(kDefaultShotProfile, angle, glm::length(toEye));
    candidate.rayT = t;
    candidates.push_back(candidate);
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const AimTraceCandidate& a, const AimTraceCandidate& b) { return a.rayT < b.rayT; });
  return candidates;
}

float GameLogic::RayReach(const glm::vec3& muzzle, const glm::vec3& ray) const {
  // No weapon range cap: a bullet flies until an obstacle, the ground or the
  // map edge stops it (kAimTraceRange only bounds a ray that never does).
  float reach = constants::kAimTraceRange;
  const float half = scene_.mapHalfExtent;
  for (const auto [origin, d] : {std::pair{muzzle.x, ray.x}, std::pair{muzzle.z, ray.z}}) {
    if (d > 1e-6f) reach = std::min(reach, (half - origin) / d);
    if (d < -1e-6f) reach = std::min(reach, (-half - origin) / d);
  }
  reach = std::max(reach, 0.0f);
  for (const Obstacle& obstacle : sightObstacles_) {
    float t = 0.0f;
    if (RayIntersectsObstacle(muzzle, ray, obstacle, &t) && t > 0.0f) reach = std::min(reach, t);
  }
  for (const WalkSurface& surface : scene_.walkSurfaces) {
    float t = 0.0f;
    if (RayIntersectsWalkSurface(muzzle, ray, surface, 0.45f, &t) && t > 0.0f) {
      reach = std::min(reach, t);
    }
  }
  if (ray.y < -1e-4f && muzzle.y > 0.0f) reach = std::min(reach, -muzzle.y / ray.y);
  return reach;
}

namespace {

// `dir` turned by yaw/pitch offsets (radians).
glm::vec3 Deflect(const glm::vec3& dir, float yawOffset, float pitchOffset) {
  const float yaw = std::atan2(dir.z, dir.x) + yawOffset;
  const float pitch =
      glm::clamp(std::asin(glm::clamp(dir.y, -1.0f, 1.0f)) + pitchOffset, -1.5f, 1.5f);
  return glm::vec3(std::cos(pitch) * std::cos(yaw), std::sin(pitch), std::cos(pitch) * std::sin(yaw));
}

// Half-width a deflected bullet must clear to visibly pass beside a figure.
constexpr float kBodyClearance = 0.6f;

}  // namespace

void GameLogic::ApplyAimShot(Unit& shooter, const std::vector<Unit*>& hitTargets,
                             const glm::vec3& aimPoint, float sinceShot) {
  // The one bit of fog-of-war info a blind shot earns: a connecting hit on a
  // figure unseen *when the trigger was pulled* (before the turn below)
  // records a sighting. Misses reveal nothing.
  const TeamVisibility visibility = ComputeVisibility(shooter.team);

  glm::vec3 dir(aimPoint.x - shooter.position.x, 0.0f, aimPoint.z - shooter.position.z);
  if (glm::length(dir) < 1e-4f) dir = shooter.FacingDirection();
  dir = glm::normalize(dir);
  const float aimYaw = std::atan2(dir.z, dir.x);
  // The turn outlives the shot: it is this figure's facing for the next
  // rounds' FOV and overwatch reactions.
  shooter.SetFacingYaw(aimYaw);  // Drawn heading eases there (Update).
  PlayShootBeat(shooter, aimYaw, sinceShot);

  for (Unit* hitTarget : hitTargets) {
    const bool wasVisible = visibility.UnitVisible(hitTarget->id);
    const bool wasAlive = hitTarget->alive;
    glm::vec3 fall(hitTarget->position.x - shooter.position.x, 0.0f,
                   hitTarget->position.z - shooter.position.z);
    fall = glm::length(fall) < 1e-4f ? dir : glm::normalize(fall);
    KnockDown(*hitTarget, fall);

    const int viewerIndex = static_cast<int>(shooter.team);
    if (wasAlive && !wasVisible && hitTarget->id >= 0 &&
        static_cast<size_t>(hitTarget->id) < sightings_[viewerIndex].size()) {
      EnemySighting s;
      s.position = hitTarget->position;
      s.facingYaw = hitTarget->facingYaw;
      s.walkPhase = hitTarget->walkPhase;
      s.walkBlend = hitTarget->walkBlend;
      s.climbBlend = hitTarget->climbBlend;
      s.idleElapsed = hitTarget->idleElapsed;
      s.at = replayClock_;
      sightings_[viewerIndex][hitTarget->id].push_back(s);
    }
  }
}

void GameLogic::ResolvePendingShots() {
  // A held locked-target burst opens fire the first tick it passes the hard
  // gates; a free-aim burst has no gates at all and opens fire on its first
  // resolution tick. From then on the burst is paced in real time (issue
  // #140): shot k is scheduled at startTime + k * the weapon's interval,
  // and every requested shot is taken -- a kill does not cut the burst
  // short -- until the magazine level is spent or the round window closes.
  for (PendingShot& shot : pendingShots_) {
    if (shot.started || shot.abandoned) continue;
    Unit* shooter = FindUnit(shot.shooterId);
    if (!shooter || !shooter->alive || shooter->HandsOnLedge()) continue;
    const bool firstLook = !shot.checked;
    shot.checked = true;
    // A chained shot with more actions behind it gets one look: blocked
    // then, it is skipped rather than holding up the chain (issue #399).
    auto Blocked = [&shot]() {
      if (shot.skipIfBlocked) shot.abandoned = true;
    };
    if (!shot.hasAimPoint) {
      Unit* target = FindUnit(shot.targetId);
      if (!target || !target->alive) {
        Blocked();
        continue;
      }
      if (LockedShotHitChance(*shooter, *target) <= 0.0f) {
        Blocked();
        continue;
      }
    }
    shot.started = true;
    // Open on the action's exact start when the very first look already
    // passes (a chained shot handed over mid-tick); otherwise now.
    shot.startTime = firstLook ? std::min(shot.earliest, executionElapsed_) : executionElapsed_;
    // The locked target now has a burst opening fire on it: that is the
    // "targeted / shot at" trigger for take-cover-on-return-fire (issue
    // #291), whether or not any bullet connects.
    if (!shot.hasAimPoint) underFireThisTick_.push_back(shot.targetId);
  }

  // Everything with at least one bullet due at the current execution clock.
  struct Burst {
    PendingShot* shot = nullptr;
    Unit* shooter = nullptr;
    Unit* target = nullptr;  // Locked target; null for a free-aim burst.
    int bulletsDue = 0;
    // Judged against this tick's snapshot, lazily on the burst's first due
    // bullet (positions don't change during resolution).
    bool judged = false;
    // Where this tick's bullets are aimed: the staged free-aim point, or --
    // for a locked target -- its torso wherever the figure stands this tick.
    glm::vec3 aimPoint{0.0f};
    // Outcome of this tick's bullets, applied only after every due bullet
    // (across all bursts) was judged: mutual shots in a tick both land.
    std::vector<Unit*> traceHits;
    float lastAt = 0.0f;
  };
  std::vector<Burst> bursts;
  // One entry per due bullet; judged in schedule order below so the roll
  // stream does not depend on how time is sliced into ticks.
  struct Bullet {
    size_t burst;
    float at;
    int index;  // Position within the burst (0-based).
    glm::vec3 from{0.0f};
    glm::vec3 to{0.0f};  // Where this bullet's own trajectory ends.
  };
  std::vector<Bullet> bullets;
  for (PendingShot& shot : pendingShots_) {
    if (!shot.started || shot.shotsFired >= shot.shots) continue;
    Unit* shooter = FindUnit(shot.shooterId);
    if (!shooter || !shooter->alive || shooter->HandsOnLedge()) continue;
    const float interval = StatsOf(shooter->weapon).shotIntervalSeconds;
    Burst burst;
    burst.shot = &shot;
    burst.shooter = shooter;
    burst.target = shot.hasAimPoint ? nullptr : FindUnit(shot.targetId);
    for (int k = shot.shotsFired; k < shot.shots; ++k) {
      const float at = shot.startTime + k * interval;
      if (at > executionElapsed_ + 1e-4f || at >= constants::kRoundDuration) break;
      bullets.push_back(Bullet{bursts.size(), at, k});
      burst.lastAt = at;
      ++burst.bulletsDue;
    }
    if (burst.bulletsDue > 0) bursts.push_back(std::move(burst));
  }
  std::stable_sort(bullets.begin(), bullets.end(),
                   [](const Bullet& a, const Bullet& b) { return a.at < b.at; });

  // Judge each bullet in schedule order; every bullet flies its own line,
  // scattered inside the weapon's cone (a pure hash, see ScatterUnit), and
  // its ray traces the figures in its path nearest first (the first success
  // absorbs the bullet; figures already downed by an earlier bullet of the
  // same burst are skipped), so one burst can drop several figures. A bullet
  // that connects with nobody flies on to the first wall/deck/ground it
  // meets, bent clear of any figure whose roll it just won. A locked target
  // only aims the burst -- at its torso, wherever the figure stands this
  // tick -- the bullets themselves fly exactly like free-aim ones (the
  // weapon's precision does not change with what is under the cursor), and
  // once the target is down the rest of the magazine still fires, scattered
  // around the body.
  for (Bullet& bullet : bullets) {
    Burst& b = bursts[bullet.burst];
    const int sid = b.shooter->id;
    const float scatter = glm::radians(StatsOf(b.shooter->weapon).scatterHalfAngleDegrees);
    if (!b.judged) {
      b.judged = true;
      b.aimPoint = b.target ? b.target->TorsoAimPosition() : b.shot->aimPoint;
    }
    const Unit aimed = AimedAt(*b.shooter, b.aimPoint);
    bullet.from = ShotOrigin(aimed);
    glm::vec3 base = b.aimPoint - bullet.from;
    base = glm::length(base) < 1e-4f ? aimed.FacingDirection() : glm::normalize(base);
    const float radius = std::sqrt(ScatterUnit(sid, roundNumber_, bullet.index, 1)) * scatter;
    const float theta = 6.2831853f * ScatterUnit(sid, roundNumber_, bullet.index, 2);
    glm::vec3 ray = Deflect(base, radius * std::cos(theta), radius * std::sin(theta));
    bool absorbed = false;
    float nearestMiss = 0.0f;
    for (const AimTraceCandidate& c :
         RayTraceCandidates(*b.shooter, bullet.from, ray, aimed.FacingDirection())) {
      Unit* unit = FindUnit(c.unitId);
      if (std::find(b.traceHits.begin(), b.traceHits.end(), unit) != b.traceHits.end()) {
        continue;  // Downed by an earlier bullet of this burst.
      }
      if (RollShot() < c.chance) {
        b.traceHits.push_back(unit);
        bullet.to = bullet.from + ray * c.rayT;
        absorbed = true;
        break;
      }
      if (nearestMiss == 0.0f) nearestMiss = c.rayT;
    }
    if (absorbed) continue;
    if (nearestMiss > 0.0f) {
      // Rolled a miss on a figure the line passes through: bend it clear.
      const float sign = ScatterUnit(sid, roundNumber_, bullet.index, 3) < 0.5f ? -1.0f : 1.0f;
      ray = Deflect(ray, sign * std::atan(kBodyClearance / std::max(nearestMiss, 1.0f)), 0.0f);
    }
    bullet.to = bullet.from + ray * RayReach(bullet.from, ray);
  }

  // Apply: every bullet leaves its own tracer (aged by how long ago within
  // this tick it left the barrel), then each burst's shooter plays the beat
  // and its hits go down.
  for (const Bullet& bullet : bullets) {
    RecordTracer(*bursts[bullet.burst].shooter, bullet.from, bullet.to,
                 std::max(0.0f, executionElapsed_ - bullet.at));
    if (recorder_.ptr) {
      char buf[224];
      std::snprintf(buf, sizeof buf,
                    "bullet shooter=%d index=%d at=%.4f from=(%.4f,%.4f,%.4f) to=(%.4f,%.4f,%.4f)",
                    bursts[bullet.burst].shooter->id, bullet.index, bullet.at, bullet.from.x,
                    bullet.from.y, bullet.from.z, bullet.to.x, bullet.to.y, bullet.to.z);
      LogSim(buf);
    }
  }
  for (Burst& b : bursts) {
    const float sinceShot = std::max(0.0f, executionElapsed_ - b.lastAt);
    ApplyAimShot(*b.shooter, b.traceHits, b.aimPoint, sinceShot);
    b.shot->shotsFired += b.bulletsDue;
    if (b.shot->reaction) reactionAmmo_[b.shooter->id] -= b.bulletsDue;
  }

  // Drop every burst that finished (magazine level spent, or the round
  // window closed on its remaining shots) or can no longer fire: a dead
  // shooter releases the trigger, and a locked target that dies before the
  // burst could start stops being worth a bullet.
  pendingShots_.erase(
      std::remove_if(pendingShots_.begin(), pendingShots_.end(),
                     [this](const PendingShot& shot) {
                       const Unit* shooter = FindUnit(shot.shooterId);
                       if (!shooter || !shooter->alive) return true;
                       if (shot.abandoned) return true;
                       if (shot.started) {
                         if (shot.shotsFired >= shot.shots) return true;
                         const float next =
                             shot.startTime +
                             shot.shotsFired * StatsOf(shooter->weapon).shotIntervalSeconds;
                         if (next < constants::kRoundDuration) return false;
                         // A planned burst still firing at the 5 s mark
                         // freezes and carries over (issue #399).
                         if (!shot.reaction) return false;
                         // A reaction burst whose next shot falls past the
                         // window still occupies the weapon until then: no
                         // fresh burst may fire before `next` (issue #278).
                         if (shot.reaction) reactionNextShotAt_[shot.shooterId] = next;
                         return true;
                       }
                       if (shot.hasAimPoint) return false;
                       const Unit* target = FindUnit(shot.targetId);
                       return !target || !target->alive;
                     }),
      pendingShots_.end());
}

bool GameLogic::IsUnitMoving(int unitId) const {
  for (int id : mirroredMoving_) {
    if (id == unitId) return true;
  }
  for (const ActiveMove& move : activeMoves_) {
    if (move.unitId == unitId) return true;
  }
  return false;
}

void GameLogic::ApplyPlaybookReactions(bool roundStart) {
  // A reaction burst keeps firing only while its target stays in the
  // shooter's FOV+LOS; the unspent rounds stay in reactionAmmo_ for when the
  // enemy is sighted again.
  pendingShots_.erase(
      std::remove_if(pendingShots_.begin(), pendingShots_.end(),
                     [this](const PendingShot& shot) {
                       if (!shot.reaction) return false;
                       const Unit* shooter = FindUnit(shot.shooterId);
                       const Unit* target = FindUnit(shot.targetId);
                       const bool drop = !shooter || !target || !shooter->alive ||
                                         shooter->HandsOnLedge() || !target->alive ||
                                         !CanUnitSee(*shooter, *target, sightObstacles_,
                                                     scene_.walkSurfaces, scene_.ground);
                       if (drop && shooter) {
                         reactionNextShotAt_[shot.shooterId] =
                             shot.startTime +
                             shot.shotsFired * StatsOf(shooter->weapon).shotIntervalSeconds;
                       }
                       return drop;
                     }),
      pendingShots_.end());

  struct Reaction {
    Unit* actor;
    Unit* target;  // Nearest sighted enemy; only fired on when `shoot`.
    bool shoot;
    bool stop;
  };
  std::vector<Reaction> reactions;
  for (Unit& unit : scene_.units) {
    if (!unit.alive) continue;
    auto isMidMove = [&](int id) {
      return std::any_of(activeMoves_.begin(), activeMoves_.end(), [&](const ActiveMove& m) {
        return m.unitId == id && m.path.size() >= 2 && m.segment + 1 < m.path.size();
      });
    };
    // A rider is committed to the line: it neither reacts nor halts mid-air.
    // A figure jumping or dropping fires from where it is, but cannot halt.
    if (unit.HandsOnLedge() || IsUnitRiding(unit.id)) continue;
    const bool moving = isMidMove(unit.id);
    // Round start only seeds idle-vs-idle sightings; movement reacts per tick.
    if (roundStart && moving) continue;
    Unit* nearest = nullptr;
    float nearestDist = 0.0f;
    bool canSeeMe = false;
    for (Unit& enemy : scene_.units) {
      if (!enemy.alive || enemy.team == unit.team) continue;
      // With ignoreIdle a stationary figure reacts only to enemies *moving*
      // into its view, not to everyone idling in its cone. A peeker leaning
      // out of (or pulling back behind) its corner counts as movement; the
      // held part of the peek is a stance.
      const bool enemyLeaning =
          enemy.peekElapsed >= 0.0f &&
          (enemy.peekElapsed < constants::kPeekOutSeconds ||
           enemy.peekElapsed >= constants::kPeekOutSeconds + constants::kPeekHoldSeconds);
      const bool enemyMoving = isMidMove(enemy.id) || enemyLeaning;
      if (roundStart && enemyMoving) continue;
      if (!moving && Playbook(unit.team).ignoreIdle && !enemyMoving) continue;
      if (!CanUnitSee(unit, enemy, sightObstacles_, scene_.walkSurfaces, scene_.ground)) continue;
      const float dist = glm::distance(unit.position, enemy.position);
      // Closest first; an exact tie goes to the lower id (deterministic).
      if (!nearest || dist < nearestDist || (dist == nearestDist && enemy.id < nearest->id)) {
        nearest = &enemy;
        nearestDist = dist;
      }
      // Most-cautious tie-break: any sighted enemy that sees back counts.
      canSeeMe |= CanUnitSee(enemy, unit, sightObstacles_, scene_.walkSurfaces, scene_.ground);
    }
    if (!nearest) continue;
    const ReactionAction action = Playbook(unit.team).At(moving, canSeeMe);
    const bool shoot = ReactionShoots(action);
    const bool stop = moving && !unit.traversal.Active() && ReactionStops(action);
    if (shoot || stop) reactions.push_back(Reaction{&unit, nearest, shoot, stop});
  }
  for (const Reaction& r : reactions) {
    if (r.shoot) StartReactionBurst(*r.actor, *r.target);
    if (r.stop) {
      for (ActiveMove& move : activeMoves_) {
        if (move.unitId == r.actor->id) move.segment = move.path.size();
      }
    }
  }
}

void GameLogic::StartReactionBurst(const Unit& shooter, const Unit& target) {
  for (const PendingShot& shot : pendingShots_) {
    if (shot.reaction && shot.shooterId == shooter.id) return;  // Already firing.
  }
  auto ammo = reactionAmmo_.find(shooter.id);
  if (ammo == reactionAmmo_.end()) {
    ammo = reactionAmmo_.emplace(shooter.id, StatsOf(shooter.weapon).magazineSize).first;
  }
  if (ammo->second <= 0) return;  // Magazine spent this round.
  PendingShot shot{shooter.id, target.id, false, glm::vec3(0.0f), ammo->second};
  shot.reaction = true;
  shot.started = true;
  shot.startTime = executionElapsed_;
  underFireThisTick_.push_back(target.id);  // Take-cover trigger (issue #291).
  const auto next = reactionNextShotAt_.find(shooter.id);
  if (next != reactionNextShotAt_.end()) shot.startTime = std::max(shot.startTime, next->second);
  pendingShots_.push_back(shot);
}

void GameLogic::CommitRound() {
  RecordScope record(this, InputEvent{InputEvent::Op::CommitRound});
  if (!CanCommitRound()) return;
  reactionAmmo_.clear();
  reactionNextShotAt_.clear();
  activePeeks_.clear();
  underFireThisTick_.clear();
  tookCoverThisRound_.clear();

  selectedUnitId_.reset();
  movePreviewPath_.clear();
  movePreviewValid_ = false;

  activeMoves_.clear();
  pendingShots_.clear();
  chains_.clear();
  DisarmAppend();
  // Each figure's turn is one chain (issue #399): last round's carried-over
  // remainder, then the actions planned this turn, played back to back. A
  // single-action turn is a one-action chain starting at t = 0, exactly the
  // pre-chain round.
  // Grenades still in flight at last round's 5 s mark (issue #513) fly on:
  // their flights stay fixed, rebased onto this round's clock.
  {
    std::vector<ActiveGrenade> carried;
    for (ActiveGrenade& grenade : activeGrenades_) {
      if (grenade.exploded) continue;
      grenade.launchAt -= constants::kRoundDuration;
      if (recorder_.ptr) {
        char buf[128];
        std::snprintf(buf, sizeof buf, "grenade carried thrower=%d blast_at=%.4f round=%d",
                      grenade.throwerId, grenade.launchAt + grenade.flight.fuse, roundNumber_);
        LogSim(buf);
      }
      carried.push_back(std::move(grenade));
    }
    activeGrenades_ = std::move(carried);
  }
  grenadeViews_.clear();
  explosions_.clear();
  for (auto& unit : scene_.units) {
    if (!unit.alive) continue;
    const PlannedAction plan = unit.plan;
    ActiveChain chain;
    chain.unitId = unit.id;
    for (const PlannedAction& a : unit.carry) {
      if (IsChainAction(a)) chain.actions.push_back(a);
    }
    chain.carried = chain.actions.size();
    for (const PlannedAction& a : unit.planPrefix) {
      if (IsChainAction(a)) chain.actions.push_back(a);
    }
    if (IsChainAction(plan)) chain.actions.push_back(plan);
    unit.carry.clear();
    unit.planPrefix.clear();
    unit.plan = PlannedAction{};
    // Carry the rest of a multi-round route across the commit; FinishRound
    // arms its next leg.
    if (plan.type == PlannedActionType::Move) {
      unit.plan.queuedLegs = plan.queuedLegs;
      unit.plan.queuedLegRides = plan.queuedLegRides;
    }
    if (!chain.actions.empty()) chains_.push_back(std::move(chain));
  }
  for (ActiveChain& chain : chains_) StartChainAction(chain);
  // Debug grenades queued from the menu launch with the commit, at t = 0, and
  // fly by the same clock as everything else (never during the freeze).
  int debugGrenadeId = 0;
  for (const DebugGrenadeLaunch& launch : debugGrenades_) {
    ActiveGrenade grenade;
    grenade.throwerId = -2 - debugGrenadeId++;  // Distinct, never a unit id.
    grenade.debug = true;
    grenade.flight = SimulateDebugGrenade(launch.origin, launch.direction, scene_.obstacles,
                                          scene_.walkSurfaces, scene_.ground);
    grenade.flight.blastRadius = grenadeBlastRadius_;
    if (recorder_.ptr) {
      char buf[192];
      std::snprintf(buf, sizeof buf,
                    "debug_grenade origin=(%.4f,%.4f,%.4f) dir=(%.4f,%.4f,%.4f) fuse=%.4f round=%d",
                    launch.origin.x, launch.origin.y, launch.origin.z, launch.direction.x,
                    launch.direction.y, launch.direction.z,
                    grenade.flight.arc.empty() ? -1.0f : grenade.flight.fuse, roundNumber_);
      LogSim(buf);
    }
    if (grenade.flight.arc.empty()) continue;  // Touched nothing within the round.
    activeGrenades_.push_back(std::move(grenade));
  }
  debugGrenades_.clear();
  aimPreview_.reset();
  lockPreviewId_.reset();

  mode_ = InputMode::Executing;
  executionElapsed_ = 0.0f;
  RefreshGrenadeViews();  // In-flight grenades show from the release point on.
  tracers_.clear();  // Last turn's shot lines and ghosts are gone.
  FoldSightingsIntoContacts();  // ...but what they taught each team is kept.
  ClearSightings();
  // Ghosts made by this commit's tick-0 shots must survive the first sighting
  // update, so don't let it see a fresh "turn started" edge and clear them.
  wasExecuting_ = true;

  // A figure already standing on the flag (e.g. a dropped one) grabs it now.
  std::vector<FlagTouch> startTouches;
  CollectStationaryFlagTouches(0.0f, &startTouches);
  GrabFlagFrom(startTouches);
  PickUpArtifacts({});

  // Tick 0: bursts whose FOV/LOS is already valid at the pre-move positions
  // open fire the instant the round starts (simultaneously,
  // snapshot-judged); blocked ones stay pending and re-check as the round's
  // movement unfolds. Standing playbook reactions to what is already in view
  // (e.g. idle enemies) start here too, so an all-pass round still reacts.
  ApplyPlaybookReactions(/*roundStart=*/true);
  ResolvePendingShots();
  ApplyTakeCoverReactions();
  SyncFlag();
  SyncArtifacts();

  // Anyone killed at tick 0 never starts walking.
  activeMoves_.erase(std::remove_if(activeMoves_.begin(), activeMoves_.end(),
                                     [this](const ActiveMove& move) {
                                       const Unit* mover = FindUnit(move.unitId);
                                       return !mover || !mover->alive;
                                     }),
                      activeMoves_.end());

  if (flagWinner_) {
    FinishRound();
    return;
  }

  // With no movement in flight (a peek's lean moves sight geometry too),
  // nothing can change a still-blocked shot's geometry: it expires now. The round stays
  // executing while any opened burst still has shots scheduled; otherwise
  // it is already over.
  if (activeMoves_.empty() && activePeeks_.empty() && !ChainsStillMoving()) {
    pendingShots_.erase(std::remove_if(pendingShots_.begin(), pendingShots_.end(),
                                       [](const PendingShot& shot) {
                                         return !shot.started && shot.checked;
                                       }),
                        pendingShots_.end());
  }
  // A chain whose first action was skipped or ended at once hands over now.
  AdvanceChains();
  // Every round runs its full window, even with nothing left to do: the
  // physics (falling figures, bullets, a dropped flag) keep playing out.
  if (executionElapsed_ >= constants::kRoundDuration) FinishRound();
}

void GameLogic::InitFlag() {
  flag_ = FlagState{};
  for (Unit& unit : scene_.units) {
    unit.carryingFlag = false;
    unit.grabElapsed = -1.0f;
    unit.throwElapsed = -1.0f;
  }
  const FlagConfig& config = scene_.flag;
  if (!config.enabled) return;
  flag_.enabled = true;
  glm::vec3 pos(0.0f);
  if (config.position) {
    pos = *config.position;
  } else {
    // The generator's hinted spot (else the map center), or the nearest
    // free spot to it.
    const glm::vec2 want = scene_.spawnHints.flag.value_or(glm::vec2(0.0f));
    const glm::vec2 spot = NearestFreeSpot(scene_, want);
    pos = glm::vec3(spot.x, 0.0f, spot.y);
  }
  if (std::fabs(pos.y) < 1e-4f) pos.y = scene_.ground.HeightAt(pos.x, pos.z);
  flag_.position = pos;
}

glm::vec3 GameLogic::FlagPosition() const {
  if (flag_.carrierId >= 0) {
    if (const Unit* carrier = FindUnit(flag_.carrierId)) return carrier->position;
  }
  return flag_.position;
}

bool GameLogic::FlagVisibleTo(Team team) const {
  if (!flag_.enabled) return false;
  if (flag_.carrierId < 0) return true;
  const Unit* carrier = FindUnit(flag_.carrierId);
  if (!carrier) return false;
  return carrier->team == team || ComputeVisibility(team).UnitVisible(carrier->id);
}

void GameLogic::SyncFlag() {
  if (!flag_.enabled) return;
  if (flag_.carrierId >= 0) {
    const Unit* carrier = FindUnit(flag_.carrierId);
    if (carrier && carrier->alive) {
      flag_.position = carrier->position;
    } else {
      // Carrier down: the flag stays where they fell.
      if (carrier) flag_.position = carrier->position;
      flag_.carrierId = -1;
      flag_.dropElapsed = 0.0f;
    }
  }
  for (Unit& unit : scene_.units) unit.carryingFlag = unit.id == flag_.carrierId;
}

bool GameLogic::TouchesFlag(const glm::vec3& position) const {
  return std::abs(position.y - flag_.position.y) <= constants::kFlagGrabHeight &&
         glm::length(glm::vec2(position.x - flag_.position.x, position.z - flag_.position.z)) <=
             constants::kFlagGrabRadius;
}

void GameLogic::CollectStationaryFlagTouches(float arrival, std::vector<FlagTouch>* touches) const {
  if (!flag_.enabled || flag_.carrierId >= 0) return;
  for (const Unit& unit : scene_.units) {
    if (!unit.alive || !TouchesFlag(unit.position)) continue;
    bool moving = false;
    for (const ActiveMove& move : activeMoves_) {
      moving |= move.unitId == unit.id && move.segment + 1 < move.path.size();
    }
    if (!moving) touches->push_back({unit.id, arrival});
  }
}

void GameLogic::GrabFlagFrom(const std::vector<FlagTouch>& touches) {
  if (!flag_.enabled || flag_.carrierId >= 0 || touches.empty()) return;
  const FlagTouch* best = nullptr;
  for (const FlagTouch& t : touches) {
    constexpr float kTieSeconds = 1e-4f;
    if (!best || t.arrival < best->arrival - kTieSeconds ||
        (std::abs(t.arrival - best->arrival) <= kTieSeconds && t.unitId < best->unitId)) {
      best = &t;
    }
  }
  Unit* grabber = FindUnit(best->unitId);
  if (!grabber) return;
  flag_.carrierId = grabber->id;
  flag_.dropElapsed = -1.0f;
  flag_.position = grabber->position;
  grabber->grabElapsed = 0.0f;
  if (scene_.flag.winOnGrab) flagWinner_ = grabber->team;
  SyncFlag();
}

// ---------------------------------------------------------------------------
// Artifacts (regular-mode collectibles).

namespace {
// Tiny deterministic generator (platform-independent, unlike <random>'s
// distributions) so placement is the same for the same seed everywhere.
struct ArtifactRng {
  uint32_t state;
  explicit ArtifactRng(uint32_t seed) : state(seed * 2654435761u + 0x9e3779b9u) {}
  uint32_t Next() {
    state ^= state << 13;
    state ^= state >> 17;
    state ^= state << 5;
    return state;
  }
  float Unit() { return static_cast<float>(Next() >> 8) / 16777216.0f; }
  int Below(int n) { return n <= 1 ? 0 : static_cast<int>(Next() % static_cast<uint32_t>(n)); }
};

float DistanceToPolygonEdges(const glm::vec2& p, const std::vector<glm::vec2>& poly) {
  float best = 1e30f;
  for (size_t i = 0; i < poly.size(); ++i) {
    const glm::vec2 a = poly[i];
    const glm::vec2 b = poly[(i + 1) % poly.size()];
    const glm::vec2 ab = b - a;
    const float len2 = glm::dot(ab, ab);
    const float t = len2 > 1e-9f ? glm::clamp(glm::dot(p - a, ab) / len2, 0.0f, 1.0f) : 0.0f;
    best = std::min(best, glm::length(p - (a + ab * t)));
  }
  return best;
}
}  // namespace

int GameLogic::BuildingAt(const glm::vec3& point) const {
  const std::vector<char> inside = BuildingsContainingPoints(scene_, {point});
  for (size_t b = 0; b < inside.size(); ++b) {
    if (inside[b]) return static_cast<int>(b);
  }
  return -1;
}

void GameLogic::PlaceArtifacts() {
  artifacts_.clear();
  for (Unit& unit : scene_.units) unit.backpack = 0;
  if (!scene_.artifacts.enabled) return;
  for (const glm::vec3& p : scene_.artifacts.positions) {
    AddArtifactForTest(p + glm::vec3(0.0f, constants::kArtifactRestHeight, 0.0f));
    artifacts_.back().settled = true;
  }

  std::vector<int> candidates;
  for (size_t b = 0; b < scene_.buildings.size(); ++b) {
    const Building& building = scene_.buildings[b];
    if (building.enterable && !building.dead && !building.floors.empty() && building.obstacle >= 0 &&
        building.obstacle < static_cast<int>(scene_.obstacles.size()) &&
        scene_.obstacles[building.obstacle].footprint.size() >= 3) {
      candidates.push_back(static_cast<int>(b));
    }
  }
  if (candidates.empty()) return;

  ArtifactRng rng(scene_.artifacts.seed);
  const int count = scene_.artifacts.count >= 0
                        ? scene_.artifacts.count
                        : constants::kArtifactMinCount +
                              rng.Below(constants::kArtifactMaxCount - constants::kArtifactMinCount + 1);
  std::vector<int> pool = candidates;
  constexpr float kWallMargin = 1.0f;
  for (int n = 0; n < count; ++n) {
    if (pool.empty()) pool = candidates;  // More artifacts than buildings: reuse.
    const int pick = rng.Below(static_cast<int>(pool.size()));
    const int bi = pool[pick];
    pool.erase(pool.begin() + pick);
    const Building& building = scene_.buildings[bi];
    const Obstacle& roof = scene_.obstacles[building.obstacle];
    const int floor = rng.Below(static_cast<int>(building.floors.size()));
    // Floor 0 is the ground slab; upper floors are WalkSurface patches.
    std::vector<int> patches;
    if (floor > 0) {
      // floorSurfaces lists every patch of every upper floor bottom-up; match
      // by height to this floor's slab.
      for (int si : building.floorSurfaces) {
        if (si < 0 || si >= static_cast<int>(scene_.walkSurfaces.size())) continue;
        const WalkSurface& ws = scene_.walkSurfaces[si];
        if (ws.dead || ws.vertices.size() < 3) continue;
        if (std::abs(ws.vertices[0].y - building.floors[floor].y0) < 0.6f) patches.push_back(si);
      }
    }
    for (int attempt = 0; attempt < 64; ++attempt) {
      glm::vec3 at(0.0f);
      if (floor > 0 && !patches.empty()) {
        const WalkSurface& ws = scene_.walkSurfaces[patches[rng.Below(static_cast<int>(patches.size()))]];
        // Random point in the convex patch: a fan triangle, barycentric.
        const int tri = rng.Below(static_cast<int>(ws.vertices.size()) - 2);
        float u = rng.Unit(), v = rng.Unit();
        if (u + v > 1.0f) { u = 1.0f - u; v = 1.0f - v; }
        const glm::vec3 p = ws.vertices[0] + (ws.vertices[tri + 1] - ws.vertices[0]) * u +
                            (ws.vertices[tri + 2] - ws.vertices[0]) * v;
        std::vector<glm::vec2> poly;
        for (const glm::vec3& vtx : ws.vertices) poly.emplace_back(vtx.x, vtx.z);
        if (DistanceToPolygonEdges({p.x, p.z}, poly) < 0.5f ||
            !PointInConvexPolygon({p.x, p.z}, poly)) {
          continue;
        }
        at = glm::vec3(p.x, SurfaceHeightAt(ws, p.x, p.z) + constants::kArtifactRestHeight, p.z);
      } else {
        const float x = roof.bounds.min.x + rng.Unit() * (roof.bounds.max.x - roof.bounds.min.x);
        const float z = roof.bounds.min.z + rng.Unit() * (roof.bounds.max.z - roof.bounds.min.z);
        if (!PointInConvexPolygon({x, z}, roof.footprint) ||
            DistanceToPolygonEdges({x, z}, roof.footprint) < kWallMargin) {
          continue;
        }
        at = glm::vec3(x, scene_.ground.HeightAt(x, z) + constants::kArtifactRestHeight, z);
        // Hollow buildings sit on their ground slab; prefer its baseY when higher.
        at.y = std::max(at.y, building.baseY + constants::kArtifactRestHeight);
      }
      ArtifactState a;
      a.position = at;
      a.building = bi;
      a.settled = true;
      artifacts_.push_back(a);
      break;
    }
  }
}

void GameLogic::AddArtifactForTest(const glm::vec3& position) {
  ArtifactState a;
  a.position = position;
  a.building = BuildingAt(position);
  artifacts_.push_back(a);
}

int GameLogic::ArtifactsCarriedBy(int unitId) const {
  int n = 0;
  for (const ArtifactState& a : artifacts_) n += a.carrierId == unitId ? 1 : 0;
  return n;
}

int GameLogic::ArtifactScore(Team team) const {
  int n = 0;
  for (const ArtifactState& a : artifacts_) {
    if (a.carrierId < 0) continue;
    const Unit* carrier = FindUnit(a.carrierId);
    if (carrier && carrier->alive && carrier->team == team) ++n;
  }
  return n;
}

int GameLogic::ArtifactsLoose() const {
  int n = 0;
  for (const ArtifactState& a : artifacts_) n += a.carrierId < 0 ? 1 : 0;
  return n;
}

bool GameLogic::ArtifactGhost(Team viewer, size_t index, glm::vec3* position) const {
  const auto& memory = artifactMemory_[static_cast<int>(viewer)];
  if (index >= artifacts_.size() || index >= memory.size()) return false;
  if (artifacts_[index].carrierId >= 0 || !memory[index].known) return false;
  if (position) *position = memory[index].position;
  return true;
}

bool GameLogic::ArtifactPulseVisible(Team viewer, int building) const {
  if (building < 0) return false;
  for (size_t i = 0; i < artifacts_.size(); ++i) {
    const ArtifactState& a = artifacts_[i];
    if (a.building != building) continue;
    if (ArtifactGhost(viewer, i, nullptr)) continue;  // Location known: ghost instead.
    if (a.carrierId < 0) return true;
    const Unit* carrier = FindUnit(a.carrierId);
    if (carrier && carrier->team != viewer) return true;
  }
  return false;
}

bool GameLogic::ArtifactVisibleTo(Team team, size_t index) const {
  if (index >= artifacts_.size()) return false;
  const ArtifactState& a = artifacts_[index];
  if (a.carrierId >= 0) return false;
  return IsPointVisibleToTeam(team, a.position, scene_.units, sightObstacles_, scene_.walkSurfaces,
                              scene_.ground);
}

void GameLogic::SyncArtifacts() {
  for (ArtifactState& a : artifacts_) {
    if (a.carrierId < 0) continue;
    const Unit* carrier = FindUnit(a.carrierId);
    if (carrier && carrier->alive) {
      a.position = carrier->position + glm::vec3(0.0f, 1.0f, 0.0f);
      continue;
    }
    // Carrier down: the ball drops where it fell, tossed out in a direction
    // hashed from the match seed and the ball's index (deterministic).
    const size_t idx = static_cast<size_t>(&a - artifacts_.data());
    ArtifactRng rng(scene_.artifacts.seed ^ static_cast<uint32_t>(a.carrierId * 7919 + idx * 104729 + roundNumber_));
    const float yaw = rng.Unit() * 6.28318530718f;
    a.position = (carrier ? carrier->position : a.position) +
                 glm::vec3(0.0f, constants::kArtifactRestHeight + 0.6f, 0.0f);
    a.velocity = glm::vec3(std::cos(yaw), 0.0f, std::sin(yaw)) * constants::kArtifactDropSpeed;
    a.settled = false;
    a.carrierId = -1;
    a.building = BuildingAt(a.position);
  }
  for (Unit& unit : scene_.units) unit.backpack = ArtifactsCarriedBy(unit.id);
}

float GameLogic::ArtifactSupportY(const glm::vec3& at) const {
  float y = scene_.ground.HeightAt(at.x, at.z);
  for (const WalkSurface& ws : scene_.walkSurfaces) {
    if (ws.dead || ws.vertices.size() < 3 || !SurfaceContainsXZ(ws, at.x, at.z)) continue;
    const float h = SurfaceHeightAt(ws, at.x, at.z);
    if (h <= at.y - constants::kArtifactRestHeight + 0.3f) y = std::max(y, h);
  }
  return y;
}

void GameLogic::StepArtifacts(float dtSeconds) {
  constexpr float kStep = 1.0f / 60.0f;
  constexpr int kMaxSteps = 600;
  const float r = constants::kArtifactBallRadius;
  for (ArtifactState& a : artifacts_) {
    if (a.carrierId >= 0 || a.settled) continue;
    float remaining = dtSeconds;
    for (int i = 0; i < kMaxSteps && remaining > 0.0f; ++i) {
      const float h = std::min(kStep, remaining);
      remaining -= h;
      const float support = ArtifactSupportY(a.position) + constants::kArtifactRestHeight;
      const bool grounded = a.position.y <= support + 1e-4f;
      const glm::vec2 hv(a.velocity.x, a.velocity.z);
      if (grounded && a.velocity.y == 0.0f && glm::length(hv) < constants::kArtifactStopSpeed) {
        a.velocity = glm::vec3(0.0f);
        a.position.y = support;
        a.settled = true;
        break;  // At rest.
      }
      if (grounded) {
        a.position.y = support;
        const float damp = std::exp(-constants::kArtifactRollDamping * h);
        a.velocity.x *= damp;
        a.velocity.z *= damp;
        if (a.velocity.y < 0.0f) a.velocity.y = 0.0f;
      } else {
        a.velocity.y -= constants::kArtifactGravity * h;
      }
      // Horizontal move, one axis at a time against obstacles (walls/crates).
      for (int axis = 0; axis < 2; ++axis) {
        glm::vec3 next = a.position;
        (axis == 0 ? next.x : next.z) += (axis == 0 ? a.velocity.x : a.velocity.z) * h;
        bool blocked = std::abs(next.x) > scene_.mapHalfExtent || std::abs(next.z) > scene_.mapHalfExtent;
        for (const Obstacle& o : scene_.obstacles) {
          if (blocked) break;
          if (o.dead) continue;
          if (next.y + r > o.bounds.min.y && next.y - r < o.bounds.max.y &&
              next.x > o.bounds.min.x - r && next.x < o.bounds.max.x + r &&
              next.z > o.bounds.min.z - r && next.z < o.bounds.max.z + r) {
            blocked = true;
          }
        }
        if (blocked) {
          (axis == 0 ? a.velocity.x : a.velocity.z) *= -0.3f;
        } else {
          a.position = next;
        }
      }
      a.position.y += a.velocity.y * h;
      const float newSupport = ArtifactSupportY(a.position) + constants::kArtifactRestHeight;
      if (a.position.y < newSupport) {
        a.position.y = newSupport;
        a.velocity.y = a.velocity.y < -1.0f ? -a.velocity.y * constants::kArtifactBounce : 0.0f;
      }
    }
    a.building = BuildingAt(a.position);
  }
}

void GameLogic::PickUpArtifacts(const std::vector<std::pair<int, glm::vec3>>& starts) {
  if (artifacts_.empty()) return;
  for (ArtifactState& a : artifacts_) {
    if (a.carrierId >= 0) continue;
    const Unit* best = nullptr;
    float bestT = 0.0f;
    for (const Unit& unit : scene_.units) {
      if (!unit.alive || ArtifactsCarriedBy(unit.id) >= constants::kBackpackCapacity) continue;
      glm::vec3 from = unit.position;
      for (const auto& s : starts) {
        if (s.first == unit.id) from = s.second;
      }
      // Closest approach of the figure's tick segment to the ball, in XZ.
      const glm::vec2 f(from.x, from.z), e(unit.position.x, unit.position.z);
      const glm::vec2 d = e - f;
      const float len2 = glm::dot(d, d);
      const glm::vec2 c(a.position.x, a.position.z);
      const float t = len2 > 1e-9f ? glm::clamp(glm::dot(c - f, d) / len2, 0.0f, 1.0f) : 0.0f;
      if (glm::length(c - (f + d * t)) > constants::kArtifactPickupRadius) continue;
      const float y = glm::mix(from.y, unit.position.y, t);
      // The ball's centre rides ~0.2 above the floor; compare the figure's
      // feet with the floor beneath the ball.
      if (std::abs(y - (a.position.y - constants::kArtifactRestHeight)) >
          constants::kArtifactPickupHeight) {
        continue;
      }
      if (!best || t < bestT - 1e-4f || (std::abs(t - bestT) <= 1e-4f && unit.id < best->id)) {
        best = &unit;
        bestT = t;
      }
    }
    if (!best) continue;
    a.carrierId = best->id;
    a.velocity = glm::vec3(0.0f);
    if (Unit* grabber = FindUnit(best->id)) grabber->grabElapsed = 0.0f;
    // Keep per-unit counts current within this loop (capacity check above).
    a.position = best->position + glm::vec3(0.0f, 1.0f, 0.0f);
  }
  for (Unit& unit : scene_.units) unit.backpack = ArtifactsCarriedBy(unit.id);
}

// --- Action chains (issue #399) ---

void GameLogic::StartChainAction(ActiveChain& chain) {
  Unit* unit = FindUnit(chain.unitId);
  if (!unit || chain.cursor >= chain.actions.size()) return;
  const PlannedAction& a = chain.actions[chain.cursor];
  const bool last = chain.cursor + 1 == chain.actions.size();
  chain.running = true;
  chain.endsAt = -1.0f;
  const float at = chain.startAt;
  switch (a.type) {
    case PlannedActionType::Move: {
      // A chained move was planned from where the chain was to stand; if a
      // reaction stopped an earlier move short, it no longer applies.
      if (a.movePath.size() < 2 ||
          glm::distance(glm::vec2(a.movePath.front().x, a.movePath.front().z),
                        glm::vec2(unit->position.x, unit->position.z)) > 0.05f) {
        break;  // Nothing to walk: done at once (see AdvanceChains).
      }
      ActiveMove move{unit->id, a.movePath, 0, a.endFacingYaw, a.endFacingPitch, a.moveRides, -1};
      move.clock = at > 0.0f ? at : -1.0f;
      activeMoves_.push_back(std::move(move));
      break;
    }
    case PlannedActionType::Shoot: {
      PendingShot shot{unit->id, a.shootTargetId, a.hasAimPoint, a.aimPoint, a.shots};
      shot.earliest = at;
      shot.skipIfBlocked = !last;
      if (a.progress > 0.0f || a.shotsDone > 0) {
        // Carried over mid-burst: resume the schedule where it froze.
        shot.started = true;
        shot.checked = true;
        shot.startTime = at - a.progress;
        shot.shotsFired = a.shotsDone;
        chain.endsAt = shot.startTime + ShootActionSeconds(unit->weapon, a.shots);
      }
      pendingShots_.push_back(shot);
      break;
    }
    case PlannedActionType::Peek: {
      if (a.progress > 0.0f && unit->peekLean > 0.0f) {
        // Carried over mid-beat: the lean held through planning; resume it.
        activePeeks_.push_back(ActivePeek{unit->id, unit->peekLegYaw, at - a.progress});
        chain.endsAt = at + ActionSeconds(*unit, a);
        break;
      }
      // Re-derive the lean from the live geometry (walls may have changed
      // since planning); a side no longer open degrades to a Pass.
      for (const PeekOption& option : PeekOptions(sightObstacles_, unit->position)) {
        if (option.side != a.peekSide) continue;
        activePeeks_.push_back(ActivePeek{unit->id, unit->facingYaw, at});
        chain.endsAt = at + constants::kPeekTotalSeconds;
        unit->peekElapsed = 0.0f;
        unit->peekYaw = option.stepYaw;
        unit->peekLean = option.lean;
        // The legs keep the pre-peek heading while the torso turns with
        // the facing below (the rig reads both); the wall yaw stays
        // available through the pull-back (the facing itself is restored
        // at the hold's end) so the rig keeps the drawn swing on the
        // corner's side for the whole beat.
        unit->peekLegYaw = unit->facingYaw;
        unit->peekWallYaw = option.wallYaw;
        // Face past the end of the wall: the FOV sweeps what hides behind it.
        unit->SetFacingYaw(option.wallYaw);
        break;
      }
      break;
    }
    case PlannedActionType::Throw: {
      if (a.progress > 0.0f) {
        // Carried over mid-beat: the grenade left last round; finish the beat.
        chain.endsAt = at + ActionSeconds(*unit, a);
        break;
      }
      if (!a.hasAimPoint || !CanThrowAt(*unit, a.aimPoint)) break;  // Nothing to throw.
      // The whole flight is fixed now (issue #349): SimulateThrow against the
      // geometry as it stands, one grenade spent. The thrower turns toward
      // the aim point (its new standing facing, like a free-aim shot's).
      ActiveGrenade grenade;
      grenade.throwerId = unit->id;
      grenade.team = unit->team;
      grenade.launchAt = at;
      grenade.flight = PredictThrowFor(*unit, a.aimPoint, ThrowFuseOf(a));
      // One that goes off past the 5 s mark carries over into the next
      // round (issue #513): see CommitRound.
      --unit->grenades;
      unit->throwElapsed = 0.0f;
      chain.endsAt = at + constants::kThrowAnimDuration;
      // A figure in cover keeps its facing: turning toward the aim point
      // could bring a sighted enemy into its cone, which drops the cover
      // pose (see UpdateCoverPoses) and would leave it standing after the
      // throw instead of back in cover.
      const glm::vec3 toAim = a.aimPoint - unit->position;
      if (unit->coverKind == 0 && glm::length(glm::vec2(toAim.x, toAim.z)) > 1e-4f) {
        unit->SetFacingYaw(std::atan2(toAim.z, toAim.x));
      }
      if (recorder_.ptr) {
        char buf[160];
        std::snprintf(buf, sizeof buf,
                      "throw unit=%d aim=(%.4f,%.4f,%.4f) fuse=%.2f at=%.4f round=%d", unit->id,
                      a.aimPoint.x, a.aimPoint.y, a.aimPoint.z, grenade.flight.fuse, at,
                      roundNumber_);
        LogSim(buf);
      }
      activeGrenades_.push_back(std::move(grenade));
      break;
    }
    case PlannedActionType::Pass:
    case PlannedActionType::None:
      break;
  }
  if (recorder_.ptr && chain.actions.size() > 1) {
    char buf[128];
    std::snprintf(buf, sizeof buf, "chain unit=%d action=%zu type=%d start=%.4f", unit->id,
                  chain.cursor, static_cast<int>(a.type), at);
    LogSim(buf);
  }
}

void GameLogic::AdvanceChains() {
  constexpr float kStartSlack = 1e-4f;
  for (ActiveChain& chain : chains_) {
    Unit* unit = FindUnit(chain.unitId);
    if (!unit || !unit->alive) {
      // Died mid-chain: the rest of it never plays.
      chain.cursor = chain.actions.size();
      chain.running = false;
      continue;
    }
    for (int guard = 0; guard < 64 && chain.cursor < chain.actions.size(); ++guard) {
      if (chain.running) {
        const PlannedAction& a = chain.actions[chain.cursor];
        float doneAt = -1.0f;
        if (a.type == PlannedActionType::Move) {
          // A finished earlier move stays listed until the tick ends; this
          // action's move is the newest one.
          const auto it = std::find_if(activeMoves_.rbegin(), activeMoves_.rend(),
                                       [&](const ActiveMove& m) { return m.unitId == unit->id; });
          if (it == activeMoves_.rend()) {
            doneAt = chain.startAt;  // Never set off (see StartChainAction).
          } else if (it->path.size() < 2 || it->segment + 1 >= it->path.size()) {
            doneAt = it->finishedAt >= 0.0f ? it->finishedAt : executionElapsed_;
          }
        } else if (a.type == PlannedActionType::Peek) {
          const auto it = std::find_if(activePeeks_.begin(), activePeeks_.end(),
                                       [&](const ActivePeek& p) { return p.unitId == unit->id; });
          if (it == activePeeks_.end()) {
            // Finished on its fixed clock -- or degraded to a pass at its
            // start (no open corner there), which costs no time.
            doneAt = chain.endsAt >= 0.0f ? chain.endsAt : chain.startAt;
          }
        } else if (a.type == PlannedActionType::Shoot) {
          const auto it = std::find_if(pendingShots_.begin(), pendingShots_.end(),
                                       [&](const PendingShot& p) {
                                         return p.shooterId == unit->id && !p.reaction;
                                       });
          if (it != pendingShots_.end() && it->started) {
            chain.endsAt = it->startTime + ShootActionSeconds(unit->weapon, it->shots);
          }
          if (it == pendingShots_.end() || it->abandoned) {
            // Fired out (its last interval may still run on), or skipped /
            // dropped before it ever opened up (that costs no time).
            doneAt = chain.endsAt >= 0.0f ? chain.endsAt : chain.startAt;
          }
        } else if (a.type == PlannedActionType::Throw) {
          // The beat runs on its fixed clock; a throw that never left the
          // hand (no grenade, out of reach) costs no time.
          if (chain.endsAt < 0.0f) doneAt = chain.startAt;
          else if (executionElapsed_ >= chain.endsAt - kStartSlack) doneAt = chain.endsAt;
        } else {
          doneAt = chain.startAt;
        }
        if (doneAt < 0.0f) break;  // Still playing.
        chain.running = false;
        ++chain.cursor;
        chain.startAt = doneAt;
        continue;
      }
      // Next action: starts on the exact hand-over time, once the clock has
      // reached it -- and only inside the turn; anything due at or after the
      // 5 s mark carries over untouched.
      if (chain.startAt >= constants::kRoundDuration - kStartSlack) break;
      if (chain.startAt > executionElapsed_ + kStartSlack) break;
      StartChainAction(chain);
    }
  }
}

std::vector<GameLogic::TurnSegment> GameLogic::TurnSegments(const Unit& unit) const {
  std::vector<TurnSegment> out;
  if (mode_ == InputMode::Executing) {
    for (const ActiveChain& chain : chains_) {
      if (chain.unitId != unit.id) continue;
      for (size_t i = 0; i < chain.actions.size(); ++i) {
        out.push_back(TurnSegment{chain.actions[i].type, ActionSeconds(unit, chain.actions[i]),
                                  i < chain.carried});
      }
    }
    return out;
  }
  for (const PlannedAction& a : unit.carry) {
    if (IsChainAction(a)) out.push_back(TurnSegment{a.type, ActionSeconds(unit, a), true});
  }
  for (const PlannedAction& a : unit.planPrefix) {
    if (IsChainAction(a)) out.push_back(TurnSegment{a.type, ActionSeconds(unit, a), false});
  }
  if (IsChainAction(unit.plan)) {
    out.push_back(TurnSegment{unit.plan.type, ActionSeconds(unit, unit.plan), false});
  }
  return out;
}

bool GameLogic::ChainsStillMoving() const {
  for (const ActiveChain& chain : chains_) {
    const Unit* unit = FindUnit(chain.unitId);
    if (!unit || !unit->alive) continue;
    for (size_t i = chain.cursor + (chain.running ? 1 : 0); i < chain.actions.size(); ++i) {
      const PlannedActionType t = chain.actions[i].type;
      if (t == PlannedActionType::Move || t == PlannedActionType::Peek) return true;
    }
  }
  return false;
}

void GameLogic::TruncateChainAfterCurrent(int unitId) {
  for (ActiveChain& chain : chains_) {
    if (chain.unitId != unitId) continue;
    const size_t keep = chain.cursor + (chain.running ? 1 : 0);
    if (chain.actions.size() > keep) chain.actions.resize(keep);
  }
}

void GameLogic::CaptureCarry() {
  for (Unit& unit : scene_.units) unit.carry.clear();
  for (const ActiveChain& chain : chains_) {
    Unit* unit = FindUnit(chain.unitId);
    if (!unit || !unit->alive) continue;
    std::vector<PlannedAction> carry;
    size_t next = chain.cursor;
    if (chain.running && chain.cursor < chain.actions.size()) {
      next = chain.cursor + 1;
      PlannedAction c = chain.actions[chain.cursor];
      if (c.type == PlannedActionType::Move) {
        const auto it = std::find_if(activeMoves_.begin(), activeMoves_.end(),
                                     [&](const ActiveMove& m) { return m.unitId == unit->id; });
        if (it != activeMoves_.end() && it->path.size() >= 2 && it->segment + 1 < it->path.size()) {
          // Frozen mid-stride: what is left of the path, from where it stands.
          c.movePath.assign(1, unit->position);
          c.movePath.insert(c.movePath.end(), it->path.begin() + it->segment + 1, it->path.end());
          c.moveRides.clear();
          for (const PathRide& r : it->rides) {
            if (r.segment >= static_cast<int>(it->segment)) {
              PathRide tail = r;
              tail.segment -= static_cast<int>(it->segment);
              if (tail.segment == 0 && tail.traversal.Active() && unit->traversal.Active()) {
                tail.traversal = unit->traversal;
              }
              c.moveRides.push_back(tail);
            }
          }
          c.endFacingYaw = it->endFacingYaw;
          c.endFacingPitch = it->endFacingPitch;
          c.progress = 0.0f;
          if (unit->traversal.Active() || ActionSeconds(*unit, c) > kChainEpsilon) {
            carry.push_back(std::move(c));
          }
        }
      } else if (c.type == PlannedActionType::Peek) {
        const auto it = std::find_if(activePeeks_.begin(), activePeeks_.end(),
                                     [&](const ActivePeek& p) { return p.unitId == unit->id; });
        if (it != activePeeks_.end()) {
          // Frozen mid-lean: the beat resumes from this point of its clock.
          c.progress = std::max(kChainEpsilon, executionElapsed_ - it->startAt);
          if (ActionSeconds(*unit, c) > kChainEpsilon) carry.push_back(std::move(c));
        }
      } else if (c.type == PlannedActionType::Shoot) {
        const auto it = std::find_if(pendingShots_.begin(), pendingShots_.end(),
                                     [&](const PendingShot& p) {
                                       return p.shooterId == unit->id && !p.reaction;
                                     });
        if (it != pendingShots_.end() && it->started && !it->abandoned) {
          // Frozen mid-burst: the remaining bullets keep their schedule.
          c.shots = it->shots;
          c.shotsDone = std::min(it->shotsFired, it->shots);
          c.progress = std::max(kChainEpsilon, executionElapsed_ - it->startTime);
          if (ActionSeconds(*unit, c) > kChainEpsilon) carry.push_back(std::move(c));
        } else if (it == pendingShots_.end() && chain.endsAt > executionElapsed_ + kChainEpsilon) {
          // Every bullet is out, but the burst's last interval runs on.
          c.shotsDone = c.shots;
          c.progress = std::max(
              kChainEpsilon, ShootActionSeconds(unit->weapon, c.shots) -
                                 (chain.endsAt - executionElapsed_));
          carry.push_back(std::move(c));
        }
        // A shot still waiting on its gates at the mark is dropped: it
        // never opened fire, so there is nothing to resume.
      } else if (c.type == PlannedActionType::Throw && chain.endsAt > executionElapsed_ + kChainEpsilon) {
        // Frozen mid-beat: the grenade is away; only the follow-through is left.
        c.progress = std::max(
            kChainEpsilon, constants::kThrowAnimDuration - (chain.endsAt - executionElapsed_));
        carry.push_back(std::move(c));
      }
    }
    for (size_t i = next; i < chain.actions.size(); ++i) carry.push_back(chain.actions[i]);
    if (!carry.empty() && recorder_.ptr) {
      char buf[96];
      std::snprintf(buf, sizeof buf, "carry unit=%d actions=%zu seconds=%.4f", unit->id,
                    carry.size(), [&] {
                      float t = 0.0f;
                      for (const PlannedAction& a : carry) t += ActionSeconds(*unit, a);
                      return t;
                    }());
      LogSim(buf);
    }
    unit->carry = std::move(carry);
  }
}

void GameLogic::FinishRound() {
  if (recorder_.ptr) {
    char buf[96];
    std::snprintf(buf, sizeof buf, "round %d finished exec=%.4f", roundNumber_, executionElapsed_);
    LogSim(buf);
  }
  selectedUnitId_.reset();
  DisarmAppend();
  // Whatever is still mid-action at the 5 s mark freezes there and carries
  // over into the next round (issue #399).
  CaptureCarry();
  // A peek that is not carried over should have completed inside the
  // window; close out any straggler exactly as its schedule would have
  // (lean retracted, facing restored into cover). A carried one holds its
  // lean -- the figure stays exposed through the planning phase.
  for (const ActivePeek& peek : activePeeks_) {
    if (Unit* unit = FindUnit(peek.unitId); unit && unit->alive) {
      const bool frozen = !unit->carry.empty() &&
                          unit->carry.front().type == PlannedActionType::Peek &&
                          unit->carry.front().progress > 0.0f;
      if (frozen) continue;
      unit->SetFacingYaw(peek.returnFacingYaw);
      unit->peekElapsed = -1.0f;
      unit->peekLean = 0.0f;
    }
  }
  activeMoves_.clear();
  activePeeks_.clear();
  chains_.clear();
  pendingShots_.clear();
  underFireThisTick_.clear();
  tookCoverThisRound_.clear();
  mode_ = InputMode::AwaitingSelection;

  // Auto-arm the next leg of any multi-round route; the player can still
  // replan (which clears the queue) before committing. A figure whose walk
  // was cut short is not at the next leg's start: its route is dropped.
  std::vector<int> armedLegs;
  for (auto& unit : scene_.units) {
    if (ArmNextLeg(sightObstacles_, unit.position, unit.facingYaw, unit.alive, &unit.plan)) {
      armedLegs.push_back(unit.id);
    }
  }
  // Queued legs were planned rounds ago against other positions, so an armed
  // leg can now run into another figure and stall the round (Commit Round
  // unavailable). Drop such legs, with the rest of that figure's queue, so
  // the owner (player or Jev) re-plans it.
  while (HasPlanOverlap()) {
    bool dropped = false;
    for (const int id : armedLegs) {
      Unit* unit = FindUnit(id);
      if (!unit || unit->plan.type != PlannedActionType::Move ||
          !PathOverlapsFigure(*unit, unit->plan.movePath, unit->plan.moveRides)) {
        continue;
      }
      unit->plan = PlannedAction{};
      dropped = true;
      break;
    }
    if (!dropped) break;
  }

  SyncFlag();
  SyncArtifacts();
  if (flagWinner_) {
    // Win-on-grab beats elimination: the grab happened first.
    winner_ = flagWinner_;
    flagWinner_.reset();
    mode_ = InputMode::GameOver;
    return;
  }

  const auto winner = CheckWinner(scene_.units);
  bool anyAlive = false;
  for (const auto& unit : scene_.units) anyAlive |= unit.alive;
  if (winner || !anyAlive) {
    // Simultaneous execution can wipe out both sides in the same round;
    // that's a draw (GameOver with no winner).
    winner_ = winner;
    mode_ = InputMode::GameOver;
    return;
  }
  if (scene_.roundLimit > 0 && roundNumber_ >= scene_.roundLimit) {
    // Round limit reached with no winner: a draw (GameOver, no winner).
    winner_.reset();
    mode_ = InputMode::GameOver;
    return;
  }
  ++roundNumber_;
  // Chunks that settled during the round (or whose dormancy window just
  // moved with the round counter) start/stop blocking for the new planning
  // phase.
  RefreshRubbleState();
  // Rubble that landed during the round may now block an armed leg: drop it
  // with the rest of that figure's queue so it is re-planned. Only now is
  // this round's rubble at rest (the round counter just moved on).
  DropRubbleBlockedPlans();
}

// --- Input recording (issue #240) ---

GameLogic::RecordScope::RecordScope(GameLogic* game, InputEvent event)
    : game_(game), event_(std::move(event)), outermost_(game->recordDepth_++ == 0) {}

GameLogic::RecordScope::~RecordScope() {
  --game_->recordDepth_;
  if (outermost_ && game_->recorder_.ptr) game_->recorder_.ptr->OnInput(*game_, event_);
}

void GameLogic::LogSim(const std::string& message) const {
  if (recorder_.ptr) recorder_.ptr->OnLog(*this, message);
}

uint64_t GameLogic::StateHash() const {
  const std::string text = SerializeSnapshot(ExportState());
  uint64_t hash = 1469598103934665603ULL;  // FNV-1a 64.
  for (const unsigned char c : text) {
    hash ^= c;
    hash *= 1099511628211ULL;
  }
  return hash;
}

void GameLogic::SetPlaybook(Team team, const SquadPlaybook& playbook) {
  InputEvent e{InputEvent::Op::SetPlaybook};
  e.team = team;
  e.playbook = playbook;
  RecordScope record(this, std::move(e));
  playbooks_[static_cast<int>(team)] = playbook;
}

void GameLogic::SetFriendlyFireEnabled(bool enabled) {
  InputEvent e{InputEvent::Op::SetFriendlyFire};
  e.flag = enabled;
  RecordScope record(this, std::move(e));
  friendlyFire_ = enabled;
}

}  // namespace tactics
