#include "ai/JevPlanner.h"

#include "game/ActionChain.h"
#include "game/Geometry.h"
#include "game/NavMesh.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>

namespace tactics::ai {
namespace {

// How far a move planned now can reach: what is left of the turn's 5 s
// budget after any carried-over remainder (issue #399), at run speed.
float ReachBudget(const Unit& unit) { return RemainingBudgetSeconds(unit) * unit.runSpeed; }

}  // namespace

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr float kGridCellSize = 0.75f;  // World units per ASCII cell.
constexpr int kMinGridCells = 32;
constexpr int kMaxGridCells = 96;
constexpr size_t kMaxListedObstacles = 48;
constexpr float kMinMoveProgress = 1.5f;  // Smaller moves count as stuck.
constexpr float kMinConnectorRise = 0.75f;
// Goal-routed moves search the navmesh this many move budgets around the
// figure, so a route that leaves a terrain level through a distant ramp or
// stair is found and then followed round after round.
constexpr float kRouteWindowBudgets = 3.0f;
constexpr float kRouteSlack = 0.5f;  // Budget left unused so the leg validates.

std::string JsonString(const std::string& value) {
  std::ostringstream out;
  out << '"';
  for (const unsigned char c : value) {
    switch (c) {
      case '"': out << "\\\""; break;
      case '\\': out << "\\\\"; break;
      case '\b': out << "\\b"; break;
      case '\f': out << "\\f"; break;
      case '\n': out << "\\n"; break;
      case '\r': out << "\\r"; break;
      case '\t': out << "\\t"; break;
      default:
        if (c < 0x20) {
          out << "\\u" << std::hex << std::setw(4) << std::setfill('0')
              << static_cast<int>(c) << std::dec;
        } else {
          out << c;
        }
    }
  }
  out << '"';
  return out.str();
}

std::string PointJson(const glm::vec3& p) {
  std::ostringstream out;
  out << std::fixed << std::setprecision(2) << "[" << p.x << "," << p.y << "," << p.z
      << "]";
  return out.str();
}

const char* WeaponName(WeaponType type) {
  switch (type) {
    case WeaponType::DesertEagle: return "Desert Eagle";
    case WeaponType::SniperRifle: return "sniper rifle";
    default: return "assault rifle";
  }
}

const char* ReactionName(ReactionAction action) {
  switch (action) {
    case ReactionAction::Shoot: return "shoot";
    case ReactionAction::Stop: return "stop";
    case ReactionAction::Continue: return "continue";
    case ReactionAction::ShootStop: return "shoot_and_stop";
    case ReactionAction::ShootContinue: return "shoot_while_moving";
    default: return "do_nothing";
  }
}

float XZDistance(const glm::vec3& a, const glm::vec3& b) {
  return std::hypot(a.x - b.x, a.z - b.z);
}

// Shortest navmesh route from the actor toward `goal` (around buildings,
// along the graded roads and stairs between terrain levels), searched in a
// window of kRouteWindowBudgets move budgets; a goal beyond the window is
// replaced by the farthest routable point toward it. Yields the point one
// move budget along the route (the goal itself when closer) and the route
// length still ahead after that move.
bool RouteToward(const GameLogic& game, const Unit& actor, const glm::vec3& goal,
                 glm::vec3* destination, float* remaining) {
  const glm::vec3 origin = ChainEndPosition(actor, ChainActions(actor));
  glm::vec3 toGoal = goal - origin;
  toGoal.y = 0.0f;
  const float distance = glm::length(toGoal);
  // A goal directly above or below still needs the walk to its stairs.
  if (distance < kMinMoveProgress && std::fabs(goal.y - origin.y) < 1.0f) return false;

  const Scene& scene = game.GetScene();
  const float budget = ReachBudget(actor);
  const float reach = kRouteWindowBudgets * budget + 2.0f * constants::kAgentRadius;
  const float half = scene.mapHalfExtent;
  NavRegion region;
  region.xMin = std::max(-half, origin.x - reach);
  region.xMax = std::min(half, origin.x + reach);
  region.zMin = std::max(-half, origin.z - reach);
  region.zMax = std::min(half, origin.z + reach);
  NavMesh mesh;
  mesh.Build(scene.obstacles, region, constants::kAgentRadius, &scene.ground,
             &scene.walkSurfaces, &scene.terrainTunnels);

  mesh.PrepareTraversals(scene.obstacles, origin, actor.runSpeed, budget);
  const float margin = 2.0f * constants::kAgentRadius;
  const auto inWindow = [&](const glm::vec3& p) {
    return p.x > region.xMin + margin && p.x < region.xMax - margin &&
           p.z > region.zMin + margin && p.z < region.zMax - margin;
  };
  // A sample that falls inside a building (or just outside the window)
  // snaps to the nearest free ground cell so it still has a route.
  const auto snapped = [&](const glm::vec3& target) {
    // A platform has no walkable ground cells. Keep the deck hint so a
    // long advance can still route to intermediate points on that level.
    if (scene.water) return target;
    glm::vec3 best = target;
    float bestDistance = std::numeric_limits<float>::infinity();
    for (const NavCell& cell : mesh.Cells()) {
      const glm::vec3 point(std::clamp(target.x, cell.xMin, cell.xMax), 0.0f,
                            std::clamp(target.z, cell.zMin, cell.zMax));
      const float cellDistance = XZDistance(point, target);
      if (cellDistance < bestDistance) {
        bestDistance = cellDistance;
        best = point;
      }
    }
    best.y = scene.ground.HeightAt(best.x, best.z);
    return best;
  };
  std::vector<glm::vec3> targets;
  if (inWindow(goal)) targets.push_back(goal);
  for (const float fraction : {0.9f, 0.6f, 0.3f}) {
    const float along = reach * fraction;
    if (along >= distance) continue;
    glm::vec3 target = origin + toGoal * (along / distance);
    target.x = std::clamp(target.x, region.xMin + margin, region.xMax - margin);
    target.z = std::clamp(target.z, region.zMin + margin, region.zMax - margin);
    targets.push_back(snapped(target));
  }
  // A taut path hugs padded obstacle corners, and a leg may not end on that
  // boundary (nor beside a cliff wall). Accept a point only with clear ground
  // all around it, or when it stands on a deck or ramp surface.
  const auto standable = [&](const glm::vec3& p) {
    // Never end a leg on another figure (issue #267); the caller's back-off
    // then stops short of it.
    for (const Unit& other : game.GetScene().units) {
      if (other.id != actor.id && other.alive &&
          XZDistance(other.position, p) < 2.0f * constants::kAgentRadius + 0.1f &&
          std::fabs(other.position.y - p.y) < constants::kUnitHeight) {
        return false;
      }
    }
    for (const WalkSurface& surface : scene.walkSurfaces) {
      if (SurfaceContainsXZ(surface, p.x, p.z) &&
          std::fabs(SurfaceHeightAt(surface, p.x, p.z) - p.y) < 0.5f) {
        return true;
      }
    }
    constexpr float kProbe = 0.35f;
    for (const glm::vec2 d : {glm::vec2(0.0f, 0.0f), glm::vec2(kProbe, 0.0f),
                              glm::vec2(-kProbe, 0.0f), glm::vec2(0.0f, kProbe),
                              glm::vec2(0.0f, -kProbe)}) {
      if (!mesh.IsWalkable(p.x + d.x, p.z + d.y)) return false;
    }
    return true;
  };
  std::vector<PathRide> rides;
  const auto pointAlong = [&](const std::vector<glm::vec3>& path, float along) {
    float walked = 0.0f;
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const glm::vec3 segment = path[i + 1] - path[i];
      const auto* ride = RideAtSegment(rides, i);
      const float length = SegmentCost(glm::length(segment), ride, actor.runSpeed);
      if (walked + length >= along) {
        if (ride) return path[i + (walked + length <= budget ? 1 : 0)];
        return path[i] + segment * ((along - walked) / std::max(length, 1e-4f));
      }
      walked += length;
    }
    return path.back();
  };
  for (const glm::vec3& target : targets) {
    std::vector<glm::vec3> path;
    if (!mesh.FindMovePath(origin, target, reach, &path, &rides) ||
        path.size() < 2) continue;
    const float total = MovePathCost(path, rides, actor.runSpeed);
    if (total < kMinMoveProgress) continue;
    constexpr float kBackStep = 0.5f;
    for (float along = std::min(total, budget - kRouteSlack); along >= kMinMoveProgress;
         along -= kBackStep) {
      const glm::vec3 point = pointAlong(path, along);
      if (!standable(point)) continue;
      *destination = point;
      *remaining = total - along;
      return true;
    }
  }
  return false;
}

// Resolves a goal-routed candidate (JevCandidate::routeGoal) before
// validation. False means drop it: no route, and the straight-line fallback
// would not move the figure either.
bool ResolveRoute(const GameLogic& game, JevCandidate* candidate) {
  const Unit* actor = game.FindUnit(candidate->actorId);
  if (!actor) return false;
  glm::vec3 destination(0.0f);
  float remaining = 0.0f;
  if (!RouteToward(game, *actor, *candidate->routeGoal, &destination, &remaining)) {
    return XZDistance(candidate->destination, actor->position) >= kMinMoveProgress;
  }
  candidate->destination = destination;
  std::ostringstream note;
  note << " Follows the shortest legal route there (around buildings, along the ramps, "
          "graded roads and stairs between terrain levels); ";
  if (remaining < 0.5f) {
    note << "the route completes this round.";
  } else {
    note << "about " << static_cast<int>(remaining + 0.5f)
         << " more units of route remain after this move.";
  }
  candidate->description += note.str();
  return true;
}

glm::vec3 ExtremeEdgeCenter(const std::vector<glm::vec3>& vertices, bool highest) {
  if (vertices.empty()) return glm::vec3(0.0f);
  float extreme = vertices.front().y;
  for (const glm::vec3& vertex : vertices) {
    extreme = highest ? std::max(extreme, vertex.y) : std::min(extreme, vertex.y);
  }
  glm::vec3 center(0.0f);
  int count = 0;
  for (const glm::vec3& vertex : vertices) {
    if (std::fabs(vertex.y - extreme) > 0.1f) continue;
    center += vertex;
    ++count;
  }
  return count ? center / static_cast<float>(count) : vertices.front();
}

// Latest remembered position of an enemy that is not currently visible.
struct Ghost {
  int id = -1;
  GameLogic::LastContact contact;  // Kept across turns, not just the last one.
};

std::vector<Ghost> HiddenEnemyGhosts(const GameLogic& game, Team team,
                                     const TeamVisibility& visibility) {
  std::vector<Ghost> ghosts;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team || !unit.alive || visibility.UnitVisible(unit.id)) continue;
    const auto contact = game.LastKnownContact(team, unit.id);
    if (!contact) continue;
    ghosts.push_back({unit.id, *contact});
  }
  return ghosts;
}

std::string ExposureNote(const GameLogic& game, Team team, const Unit& actor,
                         const glm::vec3& destination) {
  const TeamVisibility visibility = game.ComputeVisibility(team);
  Unit probe = actor;
  probe.position = destination;
  int seenBy = 0;
  int visibleCount = 0;
  const Scene& scene = game.GetScene();
  for (const Unit& enemy : scene.units) {
    if (enemy.team == team || !enemy.alive || !visibility.UnitVisible(enemy.id)) continue;
    ++visibleCount;
    if (CanUnitSee(enemy, probe, game.SightObstacles(), scene.walkSurfaces, scene.ground)) ++seenBy;
  }
  if (visibleCount == 0) return "no enemy is currently visible, so exposure there is unknown";
  if (seenBy == 0) return "hidden from all " + std::to_string(visibleCount) + " visible enemies "
                          "if they hold position (cover)";
  return "in line of sight of " + std::to_string(seenBy) + " of " +
         std::to_string(visibleCount) + " visible enemies if they hold position (exposed)";
}

bool IsPlanning(const GameLogic& game) {
  return game.Mode() != InputMode::Executing && game.Mode() != InputMode::GameOver;
}

bool CandidateApplied(const GameLogic& before, Team team, const JevCandidate& candidate,
                      GameLogic* out) {
  *out = before;
  // Trials never show the move-range overlay; computing it dominated cost.
  out->SetMoveFrontierEnabled(false);
  if (!IsPlanning(*out) || out->Mode() != InputMode::AwaitingSelection) return false;
  const Unit* original = out->FindUnit(candidate.actorId);
  if (!original || !original->alive || original->team != team ||
      original->plan.type != PlannedActionType::None) {
    return false;
  }

  out->ClickUnit(candidate.actorId, team);
  if (out->Mode() != InputMode::ActionMenu) return false;
  if (candidate.kind == JevActionKind::Wait) {
    out->ChoosePass();
  } else if (candidate.kind == JevActionKind::Throw) {
    out->ChooseThrow();
    out->PlaceThrowPoint(candidate.aimPoint, team);
    out->ConfirmThrow(team);
  } else if (candidate.kind == JevActionKind::Shoot) {
    out->ChooseShoot();
    out->SetPlannedShotCount(candidate.shots, team);
    out->ClickUnit(candidate.targetId, team);
  } else {
    out->ChooseMove();
    out->ClickGround(candidate.destination, team);
    out->FinishMovePlan();
  }

  const Unit* planned = out->FindUnit(candidate.actorId);
  if (!planned || out->Mode() != InputMode::AwaitingSelection) return false;
  // Never add a figure overlap (a standing figure can sit in a planned
  // walker's path); the caller then falls back to another action.
  if (out->HasPlanOverlap() && !before.HasPlanOverlap()) return false;
  if (candidate.kind == JevActionKind::Wait) {
    return planned->plan.type == PlannedActionType::Pass;
  }
  if (candidate.kind == JevActionKind::Throw) {
    return planned->plan.type == PlannedActionType::Throw && planned->plan.hasAimPoint &&
           glm::distance(planned->plan.aimPoint, candidate.aimPoint) < 1e-3f;
  }
  if (candidate.kind == JevActionKind::Shoot) {
    return planned->plan.type == PlannedActionType::Shoot &&
           planned->plan.shootTargetId == candidate.targetId &&
           planned->plan.shots == candidate.shots;
  }
  return planned->plan.type == PlannedActionType::Move && !planned->plan.movePath.empty();
}

// Unvalidated candidate specs; ValidateCandidate() checks each one through a
// GameLogic copy (move pathing is the expensive part, so callers can spread
// validation across frames).
// Squad roles keep figures from all heading to the same spot. Living figures
// are ranked by distance to the flag (or by lane without one); roles then
// cycle attacker, left flanker, right flanker, defender. Stable across
// rounds as long as positions are.
enum class JevRole { Attacker, FlankerLeft, FlankerRight, Defender };

const char* RoleName(JevRole role) {
  switch (role) {
    case JevRole::Attacker: return "attacker";
    case JevRole::FlankerLeft: return "flanker_left";
    case JevRole::FlankerRight: return "flanker_right";
    case JevRole::Defender: return "defender";
  }
  return "attacker";
}

JevRole RoleOf(const GameLogic& game, Team team, int actorId) {
  std::vector<const Unit*> squad;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team && unit.alive) squad.push_back(&unit);
  }
  const bool hasFlag = game.Flag().enabled;
  const glm::vec3 flag = hasFlag ? game.FlagPosition() : glm::vec3(0.0f);
  const float sign = team == Team::Blue ? 1.0f : -1.0f;
  auto key = [&](const Unit* u) {
    return hasFlag ? XZDistance(u->position, flag) : -sign * u->position.x;
  };
  std::sort(squad.begin(), squad.end(), [&](const Unit* a, const Unit* b) {
    const float ka = key(a), kb = key(b);
    return ka != kb ? ka < kb : a->id < b->id;
  });
  size_t rank = 0;
  for (size_t i = 0; i < squad.size(); ++i) {
    if (squad[i]->id == actorId) rank = i;
  }
  return static_cast<JevRole>(rank % 4);
}

// A loose artifact `team` knows how to find: in view, remembered from an
// earlier sighting, or under a building position marker. `position` is floor
// level, at the remembered spot when it is out of view.
struct KnownArtifact {
  size_t index = 0;
  glm::vec3 position{0.0f};
  const char* source = "marker";
};

std::vector<KnownArtifact> KnownArtifacts(const GameLogic& game, Team team) {
  std::vector<KnownArtifact> known;
  const auto& artifacts = game.Artifacts();
  for (size_t i = 0; i < artifacts.size(); ++i) {
    if (artifacts[i].carrierId >= 0) continue;
    KnownArtifact k{i, artifacts[i].position};
    if (game.ArtifactVisibleTo(team, i)) {
      k.source = "visible";
    } else if (game.ArtifactGhost(team, i, &k.position)) {
      k.source = "remembered";
    } else if (!game.ArtifactMarkerVisible(team, i)) {
      continue;
    }
    k.position.y -= constants::kArtifactRestHeight;
    known.push_back(k);
  }
  return known;
}

// Splits the known artifacts among the squad so figures do not all run for
// the same ball: closest (figure, artifact) pair first, one each, skipping
// full backpacks. A change of floor counts as extra distance.
std::optional<KnownArtifact> AssignedArtifact(const GameLogic& game, Team team, int actorId) {
  std::vector<KnownArtifact> open = KnownArtifacts(game, team);
  std::vector<const Unit*> free;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team && NeedsPlan(unit) && unit.backpack < constants::kBackpackCapacity) {
      free.push_back(&unit);
    }
  }
  while (!open.empty() && !free.empty()) {
    size_t bestUnit = 0, bestBall = 0;
    float best = std::numeric_limits<float>::infinity();
    for (size_t u = 0; u < free.size(); ++u) {
      for (size_t a = 0; a < open.size(); ++a) {
        const float cost = XZDistance(free[u]->position, open[a].position) +
                           3.0f * std::fabs(free[u]->position.y - open[a].position.y);
        if (cost < best) {
          best = cost;
          bestUnit = u;
          bestBall = a;
        }
      }
    }
    if (free[bestUnit]->id == actorId) return open[bestBall];
    free.erase(free.begin() + static_cast<std::ptrdiff_t>(bestUnit));
    open.erase(open.begin() + static_cast<std::ptrdiff_t>(bestBall));
  }
  return std::nullopt;
}

std::vector<JevCandidate> GenerateCandidateSpecs(const GameLogic& game, Team team, int actorId) {
  const Unit* actor = game.FindUnit(actorId);
  if (!actor) return {};
  std::vector<JevCandidate> candidates;

  const TeamVisibility visibility = game.ComputeVisibility(team);
  for (const Unit& unit : game.GetScene().units) {
    if (!unit.alive || unit.team == team || !visibility.UnitVisible(unit.id)) continue;
    JevCandidate candidate;
    candidate.id = "shoot_" + std::to_string(unit.id);
    // A burst sized to what is left of the turn (issue #399): Jev never
    // plans an overrun of its own.
    candidate.shots = std::max(
        1, std::min(MaxShotsPerAction(actor->weapon, constants::kRoundDuration),
                    static_cast<int>(std::floor(RemainingBudgetSeconds(*actor) /
                                                    StatsOf(actor->weapon).shotIntervalSeconds +
                                                1e-4f))));
    const float chance = game.LockedShotHitChance(*actor, unit);
    candidate.canFireNow = chance > 0;
    candidate.description = "Shoot visible enemy " + std::to_string(unit.id) + " at " +
                            PointJson(unit.position) + " with the " + WeaponName(actor->weapon) +
                            ", a burst of " + std::to_string(candidate.shots) +
                            " scattered shots fired over the round while the target stays in "
                            "view; current hit chance per shot " +
                            std::to_string(static_cast<int>(chance * 100.0f + 0.5f)) + "%.";
    if (unit.backpack > 0) {
      candidate.description += " It carries " + std::to_string(unit.backpack) +
                               " artifact(s), which drop for you to collect if it dies.";
    }
    candidate.kind = JevActionKind::Shoot;
    candidate.actorId = actorId;
    candidate.targetId = unit.id;
    candidates.push_back(std::move(candidate));
  }

  // Grenades: one lob per visible enemy in throw range, plus one at the
  // centre of any visible enemy cluster. The flight and blast are the
  // game's own prediction; options that would not catch an enemy where it
  // stands now, or that would catch our own side, are not offered.
  if (actor->grenades > 0) {
    std::vector<glm::vec3> aims;
    std::vector<const Unit*> seen;
    for (const Unit& unit : game.GetScene().units) {
      if (!unit.alive || unit.team == team || !visibility.UnitVisible(unit.id)) continue;
      seen.push_back(&unit);
      aims.push_back(unit.position);
    }
    if (seen.size() >= 2) {
      glm::vec3 centre{0.0f};
      for (const Unit* unit : seen) centre += unit->position;
      aims.push_back(centre / static_cast<float>(seen.size()));
    }
    int throwIndex = 0;
    for (const glm::vec3& aim : aims) {
      if (!CanThrowAt(*actor, aim)) continue;
      const ThrowPreview flight = game.PredictThrowFor(*actor, aim);
      const auto torsoDistance = [&](const Unit& unit) {
        return glm::distance(unit.position + glm::vec3(0.0f, constants::kTorsoAimHeight, 0.0f),
                             flight.landing);
      };
      int enemiesInBlast = 0;
      int alliesInBlast = 0;
      for (const Unit& unit : game.GetScene().units) {
        if (!unit.alive || torsoDistance(unit) > flight.blastRadius) continue;
        if (unit.team == team) {
          ++alliesInBlast;
        } else if (visibility.UnitVisible(unit.id)) {
          ++enemiesInBlast;
        }
      }
      if (enemiesInBlast == 0) continue;
      if (alliesInBlast > 0 && game.FriendlyFireEnabled()) continue;
      JevCandidate candidate;
      candidate.id = "throw_" + std::to_string(throwIndex++);
      candidate.kind = JevActionKind::Throw;
      candidate.actorId = actorId;
      candidate.aimPoint = aim;
      std::ostringstream description;
      description << "Throw a grenade (" << actor->grenades << " left, one is spent) aimed at "
                  << PointJson(aim) << ", " << std::fixed << std::setprecision(1)
                  << ThrowDistance(*actor, aim) << " away (range " << constants::kThrowRange
                  << "). It detonates " << flight.fuse << " s after release at "
                  << PointJson(flight.landing) << " after " << flight.bounces.size()
                  << " bounce(s); the blast kills every figure within " << flight.blastRadius
                  << " of that point unless cover blocks it. Enemies standing there now that "
                     "would die if they stay put: "
                  << enemiesInBlast << ". Visible enemies keep acting for those "
                  << flight.fuse << " s, so moving targets can escape.";
      candidate.description = description.str();
      candidates.push_back(std::move(candidate));
    }
  }

  // Fixed bearings and two radii keep the option set bounded while giving
  // the navmesh enough alternatives around walls and over ramps.
  constexpr std::array<float, 2> kDistanceFractions = {0.8f, 0.45f};
  constexpr int kBearings = 6;
  int moveIndex = 0;
  for (float fraction : kDistanceFractions) {
    for (int bearing = 0; bearing < kBearings; ++bearing) {
      const float angle = 2.0f * kPi * static_cast<float>(bearing) / kBearings;
      const float distance = ReachBudget(*actor) * fraction;
      JevCandidate candidate;
      candidate.id = "move_" + std::to_string(moveIndex++);
      candidate.kind = JevActionKind::Move;
      candidate.actorId = actorId;
      candidate.destination = actor->position +
                              glm::vec3(std::cos(angle) * distance, 0.0f,
                                        std::sin(angle) * distance);
      candidates.push_back(std::move(candidate));
    }
  }

  // Tactical moves: duck behind nearby obstacles away from the threat, and
  // close on the last-known position of an enemy that slipped out of view.
  std::vector<glm::vec3> threats;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.alive && unit.team != team && visibility.UnitVisible(unit.id)) {
      threats.push_back(unit.position);
    }
  }
  const std::vector<Ghost> ghosts = HiddenEnemyGhosts(game, team, visibility);
  if (threats.empty()) {
    for (const Ghost& ghost : ghosts) threats.push_back(ghost.contact.position);
  }
  if (!threats.empty()) {
    glm::vec3 nearestThreat = threats.front();
    for (const glm::vec3& t : threats) {
      if (XZDistance(t, actor->position) < XZDistance(nearestThreat, actor->position)) {
        nearestThreat = t;
      }
    }
    const auto& obstacles = game.GetScene().obstacles;
    std::vector<size_t> order;
    for (size_t i = 0; i < obstacles.size(); ++i) {
      const glm::vec3 c = obstacles[i].bounds.Center();
      if (obstacles[i].bounds.max.y - obstacles[i].bounds.min.y < 1.0f) continue;
      if (XZDistance(c, actor->position) <= ReachBudget(*actor)) order.push_back(i);
    }
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return XZDistance(obstacles[a].bounds.Center(), actor->position) <
             XZDistance(obstacles[b].bounds.Center(), actor->position);
    });
    for (size_t k = 0; k < order.size() && k < 3; ++k) {
      const Obstacle& obstacle = obstacles[order[k]];
      const glm::vec3 c = obstacle.bounds.Center();
      glm::vec3 away = c - nearestThreat;
      away.y = 0.0f;
      if (glm::length(away) < 0.01f) continue;
      away = glm::normalize(away);
      const glm::vec3 half = obstacle.bounds.HalfExtents();
      JevCandidate candidate;
      candidate.id = "cover_" + std::to_string(order[k]);
      candidate.kind = JevActionKind::Move;
      candidate.actorId = actorId;
      candidate.destination = c + away * (std::hypot(half.x, half.z) + 1.0f);
      candidate.description = "Take cover on the far side of obstacle " +
                              std::to_string(order[k]) + " from the nearest " +
                              "known enemy.";
      candidates.push_back(std::move(candidate));
    }
  }
  const Unit* flagCarrier = game.Flag().carrierId >= 0 ? game.FindUnit(game.Flag().carrierId) : nullptr;
  bool flagOffered = false;
  if (game.Flag().enabled && (!flagCarrier || flagCarrier->team != team)) {
    const glm::vec3 flag = game.FlagPosition();
    glm::vec3 dir = flag - actor->position;
    dir.y = 0.0f;
    const float dist = glm::length(dir);
    if (dist >= 0.3f) {
      flagOffered = true;
      JevCandidate candidate;
      candidate.id = "flag";
      candidate.kind = JevActionKind::Move;
      candidate.actorId = actorId;
      candidate.routeGoal = flag;
      candidate.destination = dist <= ReachBudget(*actor) ? flag : actor->position + dir / dist * ReachBudget(*actor);
      candidate.description =
          std::string(dist <= ReachBudget(*actor) ? "Run onto the flag at " : "Run toward the flag at ") +
          PointJson(flag) + " (" + std::to_string(static_cast<int>(dist + 0.5f)) +
          " units away, move budget " + std::to_string(static_cast<int>(ReachBudget(*actor))) +
          (flagCarrier ? "); it is carried by an enemy, so this chases the carrier." : ").") +
          (game.GetScene().flag.winOnGrab && dist <= ReachBudget(*actor)
               ? " Touching it anywhere along the path wins the match immediately."
               : "");
      candidates.push_back(std::move(candidate));
    }
  }
  // Role-based objective routes so the squad does not stack on one path:
  // flankers circle the flag laterally, the defender holds back toward the
  // own deployment edge.
  const JevRole role = RoleOf(game, team, actorId);
  if (game.Flag().enabled && flagOffered && (role == JevRole::FlankerLeft || role == JevRole::FlankerRight)) {
    const glm::vec3 flag = game.FlagPosition();
    glm::vec3 dir = flag - actor->position;
    dir.y = 0.0f;
    if (glm::length(dir) > 6.0f) {
      dir = glm::normalize(dir);
      const glm::vec3 side(-dir.z, 0.0f, dir.x);
      const float lateral = role == JevRole::FlankerLeft ? 7.0f : -7.0f;
      const float half = game.GetScene().mapHalfExtent - 2.0f;
      glm::vec3 goal = flag + side * lateral;
      goal.x = std::clamp(goal.x, -half, half);
      goal.z = std::clamp(goal.z, -half, half);
      JevCandidate candidate;
      candidate.id = "flank";
      candidate.kind = JevActionKind::Move;
      candidate.actorId = actorId;
      candidate.destination = actor->position;
      candidate.routeGoal = goal;
      candidate.description = "Flank toward the flag from the " +
                              std::string(role == JevRole::FlankerLeft ? "left" : "right") +
                              " side, approaching " + PointJson(goal) +
                              " so the squad arrives from several directions.";
      candidates.push_back(std::move(candidate));
    }
  }
  if (game.Flag().enabled && role == JevRole::Defender && flagOffered) {
    const float sign = team == Team::Blue ? 1.0f : -1.0f;
    const float half = game.GetScene().mapHalfExtent - 4.0f;
    JevCandidate candidate;
    candidate.id = "hold";
    candidate.kind = JevActionKind::Move;
    candidate.actorId = actorId;
    candidate.destination = actor->position;
    candidate.routeGoal = glm::vec3(-sign * half * 0.5f, actor->position.y, actor->position.z);
    candidate.description = "Fall back toward your own deployment area to guard the approach and cover the squad.";
    candidates.push_back(std::move(candidate));
  }
  // Artifacts: send each figure after its own one (see AssignedArtifact).
  if (const auto assigned = AssignedArtifact(game, team, actorId)) {
    const glm::vec3 target = assigned->position;
    const float dist = XZDistance(target, actor->position);
    JevCandidate candidate;
    candidate.id = "artifact";
    candidate.kind = JevActionKind::Move;
    candidate.actorId = actorId;
    // A ball a step or two away on this floor is walked onto directly; the
    // route search ignores moves that short.
    if (dist >= kMinMoveProgress || std::fabs(target.y - actor->position.y) >= 1.0f) {
      candidate.routeGoal = target;
    }
    candidate.destination =
        dist <= ReachBudget(*actor)
            ? target
            : actor->position + (target - actor->position) * (ReachBudget(*actor) / dist);
    candidate.description =
        "Retrieve the artifact at " + PointJson(target) + " (" + assigned->source + ", " +
        std::to_string(static_cast<int>(dist + 0.5f)) + " units away, backpack " +
        std::to_string(actor->backpack) + "/" + std::to_string(constants::kBackpackCapacity) +
        "). It is this figure's share of the squad's collection: take it unless a shot or "
        "survival matters more.";
    candidates.push_back(std::move(candidate));
  }
  int hunted = 0;
  for (const Ghost& ghost : ghosts) {
    if (hunted >= 2) break;
    glm::vec3 dir = ghost.contact.position - actor->position;
    dir.y = 0.0f;
    const float dist = glm::length(dir);
    if (dist < 1.0f) continue;
    JevCandidate candidate;
    candidate.id = "hunt_" + std::to_string(ghost.id);
    candidate.kind = JevActionKind::Move;
    candidate.actorId = actorId;
    candidate.routeGoal = ghost.contact.position;
    candidate.destination = actor->position + dir / dist * std::min(dist, ReachBudget(*actor) * 0.8f);
    candidate.description = "Move toward ghost of enemy " + std::to_string(ghost.id) +
                            " (last seen at " + PointJson(ghost.contact.position) + ").";
    candidates.push_back(std::move(candidate));
    ++hunted;
  }
  // Without a flag to run for, the routed advance is the one option that
  // leaves a terrain level whose straight bearings all end at its cliffs.
  if (!flagOffered) {
    const float sign = team == Team::Blue ? 1.0f : -1.0f;
    JevCandidate candidate;
    candidate.id = "advance";
    candidate.kind = JevActionKind::Move;
    candidate.actorId = actorId;
    candidate.destination = actor->position;  // No straight-line fallback: dropped if unroutable.
    const Scene& goalScene = game.GetScene();
    const float half = goalScene.mapHalfExtent - 4.0f;
    // Each role takes its own lane so figures do not all push down one line.
    const float shift = role == JevRole::FlankerLeft ? -6.0f
                        : role == JevRole::FlankerRight ? 6.0f : 0.0f;
    const float lane = std::clamp(actor->position.z + shift, -half, half);
    // On a round map the deployment edge is the circle at this row.
    float edge = goalScene.mapHalfExtent;
    if (goalScene.mapRadius > 0.0f) {
      const float r = std::min(goalScene.mapRadius, goalScene.mapHalfExtent);
      const float z = std::min(std::fabs(lane), r);
      edge = std::min(edge, std::sqrt(r * r - z * z));
    }
    if (goalScene.water && goalScene.flag.position) {
      // The map edge is open sea. Approach the centre of the process deck
      // on our side of the two barricades, between the mess and workshop.
      candidate.id = "deck_advance";
      candidate.routeGoal = *goalScene.flag.position + glm::vec3(-sign * 7.f, 0, 3.f + shift);
      candidate.description = "Approach the central lane on the process deck.";
    } else {
      candidate.routeGoal = glm::vec3(sign * std::max(edge - 4.0f, 0.0f), actor->position.y, lane);
      candidate.description = std::string("Advance toward the opposing deployment edge") +
                              (role == JevRole::Attacker || role == JevRole::Defender ? "." : " along a flank lane.");
    }
    candidates.push_back(std::move(candidate));
  }

  // Level connectors: explicit deck exits, terrain stairs, and the graded
  // road patches that cut through terrain cliffs. The latter two follow the
  // heightfield and therefore are not WalkSurfaces. A connector can take two
  // rounds when its routed path is longer than the move budget: first aim at
  // the same-level entrance, then across it to the opposite elevation.
  {
    struct Connector {
      float distance;
      std::string id;
      glm::vec3 destination;
      std::string description;
    };
    std::vector<Connector> connectors;
    const Scene& scene = game.GetScene();
    const auto addConnector = [&](std::string id, glm::vec3 destination,
                                  std::string description) {
      const float distance = XZDistance(destination, actor->position);
      if (distance < kMinMoveProgress || distance > ReachBudget(*actor)) return;
      connectors.push_back(
          {distance, std::move(id), destination, std::move(description)});
    };
    for (size_t wallIndex = 0; wallIndex < scene.terrainWalls.size(); ++wallIndex) {
      const TerrainWall& wall = scene.terrainWalls[wallIndex];
      for (size_t accessIndex = 0; accessIndex < wall.accesses.size(); ++accessIndex) {
        const TerrainAccess& access = wall.accesses[accessIndex];
        const bool nearBottom = std::fabs(actor->position.y - access.bottom.y) <
                                std::fabs(actor->position.y - access.top.y);
        const glm::vec3 entry = nearBottom ? access.bottom : access.top;
        const glm::vec3 exit = nearBottom ? access.top : access.bottom;
        addConnector("stair_" + std::to_string(wallIndex) + "_" +
                         std::to_string(accessIndex),
                     XZDistance(entry, actor->position) >= kMinMoveProgress ? entry : exit,
                     "Head to and take the terrain stairs to the adjacent level.");
      }
    }
    for (size_t roadIndex = 0; roadIndex < scene.roads.size(); ++roadIndex) {
      const RoadSurface& road = scene.roads[roadIndex];
      if (road.vertices.empty()) continue;
      const glm::vec3 low = ExtremeEdgeCenter(road.vertices, false);
      const glm::vec3 high = ExtremeEdgeCenter(road.vertices, true);
      if (high.y - low.y < kMinConnectorRise) continue;
      const bool nearLow = std::fabs(actor->position.y - low.y) <
                           std::fabs(actor->position.y - high.y);
      const glm::vec3 entry = nearLow ? low : high;
      const glm::vec3 exit = nearLow ? high : low;
      addConnector("road_" + std::to_string(roadIndex),
                   XZDistance(entry, actor->position) >= kMinMoveProgress ? entry : exit,
                   "Head to and follow the graded road off this terrain level.");
    }
    for (size_t surfaceIndex = 0; surfaceIndex < scene.walkSurfaces.size(); ++surfaceIndex) {
      const WalkSurface& surface = scene.walkSurfaces[surfaceIndex];
      if (surface.vertices.empty()) continue;
      std::vector<glm::vec3> feet = surface.groundConnections;
      if (surface.stair && scene.water) {
        const auto lo = ExtremeEdgeCenter(surface.vertices, false);
        const auto hi = ExtremeEdgeCenter(surface.vertices, true);
        const bool ascend = std::abs(actor->position.y - lo.y) < std::abs(actor->position.y - hi.y);
        addConnector("flight_" + std::to_string(surfaceIndex), ascend ? hi : lo,
                     ascend ? "Climb the stairs to the deck above." : "Descend to the deck below.");
      }
      if (feet.empty() && surface.connectsToGround) {
        feet.push_back(ExtremeEdgeCenter(surface.vertices, false));
      }
      for (size_t footIndex = 0; footIndex < feet.size(); ++footIndex) {
        const glm::vec3 foot = feet[footIndex];
        if (std::fabs(foot.y - actor->position.y) < kMinConnectorRise) continue;
        addConnector("deck_" + std::to_string(surfaceIndex) + "_" + std::to_string(footIndex),
                     foot, surface.terrain
                               ? "Head to the edge that connects the terrain above a tunnel."
                               : "Head to the ramp foot that connects this deck to the ground.");
      }
    }
    std::sort(connectors.begin(), connectors.end(), [](const Connector& a, const Connector& b) {
      if (a.distance != b.distance) return a.distance < b.distance;
      return a.id < b.id;
    });
    std::vector<glm::vec3> selected;
    for (const Connector& connector : connectors) {
      bool duplicate = false;
      for (const glm::vec3& destination : selected) {
        if (XZDistance(destination, connector.destination) < 1.0f) duplicate = true;
      }
      if (duplicate) continue;
      JevCandidate candidate;
      candidate.id = "connector_" + connector.id;
      candidate.kind = JevActionKind::Move;
      candidate.actorId = actorId;
      candidate.destination = connector.destination;
      candidate.description = connector.description;
      candidates.push_back(std::move(candidate));
      selected.push_back(connector.destination);
      if (selected.size() == 2) break;
    }
  }

  JevCandidate wait;
  wait.id = "wait";
  wait.description = "Wait in place for this round; use only when movement or a visible shot is worse.";
  wait.kind = JevActionKind::Wait;
  wait.actorId = actorId;
  candidates.push_back(std::move(wait));

  // Candidate destinations carry the actor's Y. Where the ground at a spot is
  // under a low deck or ramp (not walkable), the figure can only be there on
  // the slab, so aim at the surface instead of the unreachable ground below.
  const Scene& scene = game.GetScene();
  if (scene.water) return candidates;  // The low boat landing is not a ground ramp.
  for (JevCandidate& candidate : candidates) {
    if (candidate.kind != JevActionKind::Move) continue;
    glm::vec3& d = candidate.destination;
    const float groundY = scene.ground.HeightAt(d.x, d.z);
    for (const WalkSurface& surface : scene.walkSurfaces) {
      if (!SurfaceContainsXZ(surface, d.x, d.z)) continue;
      const float clearance = SurfaceHeightAt(surface, d.x, d.z) - groundY;
      if (clearance > 0.3f && clearance < constants::kMinDeckHeadroom) {
        d.y = groundY + clearance;
        break;
      }
    }
  }
  return candidates;
}

bool ValidateCandidate(const GameLogic& game, Team team, JevCandidate* candidate) {
  GameLogic trial;
  if (!CandidateApplied(game, team, *candidate, &trial)) return false;
  if (candidate->kind != JevActionKind::Move) return true;
  const Unit* actor = game.FindUnit(candidate->actorId);
  const Unit* planned = trial.FindUnit(candidate->actorId);
  // Level-aware progress check: a destination across a wall of another level
  // can clamp to a path that barely leaves the start (figure stuck facing the
  // wall). Such moves are not offered; connector candidates cover the detour.
  const glm::vec3 requested = candidate->destination;
  candidate->destination = planned->plan.movePath.back();
  const float wanted = XZDistance(requested, actor->position);
  const float progress = XZDistance(candidate->destination, actor->position);
  if (progress < std::min(kMinMoveProgress, wanted)) return false;
  const float forward = team == Team::Blue ? candidate->destination.x - actor->position.x
                                           : actor->position.x - candidate->destination.x;
  std::ostringstream description;
  if (!candidate->description.empty()) description << candidate->description << " ";
  description << "Move legally to " << PointJson(candidate->destination) << "; "
              << (forward > 0.25f ? "advances toward the opposing deployment edge"
                                  : forward < -0.25f ? "retreats from the opposing edge"
                                                    : "moves laterally")
              << "; at the destination " << ExposureNote(game, team, *actor, candidate->destination)
              << ".";
  candidate->description = description.str();
  return true;
}

std::string TeamName(Team team) { return team == Team::Blue ? "blue" : "red"; }

int GridCells(const Scene& scene) {
  return std::clamp(static_cast<int>(std::ceil(2.0f * scene.mapHalfExtent / kGridCellSize)),
                    kMinGridCells, kMaxGridCells);
}

// Orientation-agnostic point-in-convex-polygon test on the XZ plane.
bool InsideFootprint(const std::vector<glm::vec2>& poly, float x, float z) {
  bool positive = false;
  bool negative = false;
  for (size_t i = 0; i < poly.size(); ++i) {
    const glm::vec2& a = poly[i];
    const glm::vec2& b = poly[(i + 1) % poly.size()];
    const float cross = (b.x - a.x) * (z - a.y) - (b.y - a.y) * (x - a.x);
    positive |= cross > 0.0f;
    negative |= cross < 0.0f;
  }
  return !(positive && negative);
}

// Top-down overview: row 0 is the most negative Z, column 0 the most negative
// X. Each cell is sampled at its centre against the exact obstacle footprint
// (obstacles smaller than a cell still mark the cell holding their centre).
// '#' obstacle, '.' open; allies are their id digit,
// visible enemies lowercase 'e', remembered (ghost) enemies '?', the flag 'F'
// (drawn under figures, so a carried flag shows as its carrier).
std::vector<std::string> BuildGrid(const GameLogic& game, Team team,
                                   const TeamVisibility& visibility,
                                   const std::vector<Ghost>& ghosts, int cells) {
  const Scene& scene = game.GetScene();
  const float half = scene.mapHalfExtent;
  const float cell = 2.0f * half / static_cast<float>(cells);
  std::vector<std::string> rows(cells, std::string(cells, '.'));
  const auto toCell = [&](float v) {
    return std::clamp(static_cast<int>((v + half) / cell), 0, cells - 1);
  };
  if (scene.water) {
    for (int z = 0; z < cells; ++z) {
      for (int x = 0; x < cells; ++x) {
        const auto spans = [&](const WalkSurface& s) {
          return SurfaceContainsXZ(s, -half + (x + 0.5f) * cell, -half + (z + 0.5f) * cell);
        };
        if (std::none_of(scene.walkSurfaces.begin(), scene.walkSurfaces.end(), spans)) {
          rows[z][x] = '#';
        }
      }
    }
  }
  for (const Obstacle& obstacle : scene.obstacles) {
    if (obstacle.bounds.max.y - obstacle.bounds.min.y < 1.0f) continue;
    const char mark = '#';
    const std::vector<glm::vec2> poly = ObstacleFootprint(obstacle);
    for (int z = toCell(obstacle.bounds.min.z); z <= toCell(obstacle.bounds.max.z); ++z) {
      for (int x = toCell(obstacle.bounds.min.x); x <= toCell(obstacle.bounds.max.x); ++x) {
        if (InsideFootprint(poly, -half + (x + 0.5f) * cell, -half + (z + 0.5f) * cell)) {
          rows[z][x] = mark;
        }
      }
    }
    const glm::vec3 c = obstacle.bounds.Center();
    rows[toCell(c.z)][toCell(c.x)] = mark;
  }
  for (const Ghost& ghost : ghosts) {
    rows[toCell(ghost.contact.position.z)][toCell(ghost.contact.position.x)] = '?';
  }
  if (game.Flag().enabled) {
    const glm::vec3 flag = game.FlagPosition();
    rows[toCell(flag.z)][toCell(flag.x)] = 'F';
  }
  for (const Unit& unit : scene.units) {
    if (!unit.alive) continue;
    if (unit.team == team) {
      rows[toCell(unit.position.z)][toCell(unit.position.x)] =
          static_cast<char>('0' + unit.id % 10);
    } else if (visibility.UnitVisible(unit.id)) {
      rows[toCell(unit.position.z)][toCell(unit.position.x)] = 'e';
    }
  }
  return rows;
}

// The adapter rejects candidate descriptions longer than 512 characters.
std::string ClampDescription(const std::string& text) {
  constexpr size_t kMax = 512;
  if (text.size() <= kMax) return text;
  return text.substr(0, kMax - 3) + "...";
}

const char* ObjectiveText(const GameLogic& game) {
  if (!game.Flag().enabled && !game.Artifacts().empty()) {
    return "Collect artifacts and eliminate the opposing squad. Artifacts are green balls, "
           "mostly inside buildings, each marked for both teams until that team has seen it "
           "(state.artifacts.known). Walking over one picks it up (backpack of 3). The game "
           "ends when a squad is eliminated, and your score is the artifacts your living "
           "figures carry at that moment, so retrieve them during the match, before "
           "finishing off the enemy. A dead carrier drops its artifacts: recover yours, take "
           "theirs, and keep your carriers alive. Choose a figure's 'artifact' option "
           "whenever it has no useful shot and is not under immediate threat.";
  }
  if (!game.Flag().enabled) return "Eliminate the opposing squad.";
  if (game.GetScene().flag.winOnGrab) {
    return "Capture the flag: a neutral flag lies on the map (state.flag, 'F' on the grid). "
           "The first figure from either team to touch it wins the match instantly for its "
           "team; touching it anywhere along a move path counts, with no action needed. "
           "Both teams race for it, so favour the 'flag' option, shield or screen the "
           "figure running to it, and shoot enemies that are closer to it than you are. "
           "Eliminating the opposing squad also still wins. Each ally has a role: the "
           "attacker runs for the flag, flankers use 'flank' to approach from the sides, "
           "the defender uses 'hold' to cover the approach. Do not send every figure "
           "down the same path or onto the same spot; prefer routes through cover and "
           "avoid exposed moves.";
  }
  return "Flag objective: a neutral flag lies on the map (state.flag, 'F' on the grid). "
         "Figures pick it up by touching it; a carrier drops it where it dies. "
         "Eliminating the opposing squad wins.";
}

std::string FlagJson(const GameLogic& game, Team team) {
  const FlagState& flag = game.Flag();
  if (!flag.enabled) return "null";
  const Unit* carrier = flag.carrierId >= 0 ? game.FindUnit(flag.carrierId) : nullptr;
  std::ostringstream out;
  out << "{\"position\":" << PointJson(game.FlagPosition()) << ",\"status\":"
      << JsonString(!carrier ? (flag.dropElapsed >= 0.0f ? "dropped" : "at_rest")
                             : carrier->team == team ? "carried_by_ally" : "carried_by_enemy")
      << ",\"carrier_id\":" << flag.carrierId << ",\"win_on_grab\":"
      << (game.GetScene().flag.winOnGrab ? "true" : "false") << ",\"grab_radius\":"
      << constants::kFlagGrabRadius << "}";
  return out.str();
}

std::string ArtifactsJson(const GameLogic& game, Team team) {
  std::ostringstream out;
  out << "{\"capacity\":" << constants::kBackpackCapacity << ",\"score_ally\":"
      << game.ArtifactScore(team) << ",\"score_enemy\":"
      << game.ArtifactScore(team == Team::Blue ? Team::Red : Team::Blue) << ",\"known\":[";
  bool first = true;
  for (const KnownArtifact& k : KnownArtifacts(game, team)) {
    out << (first ? "" : ",") << "{\"position\":" << PointJson(k.position)
        << ",\"source\":" << JsonString(k.source) << "}";
    first = false;
  }
  out << "]}";
  return out.str();
}

std::string BuildVisibleState(const GameLogic& game, Team team,
                              const std::vector<int>& actorIds) {
  const TeamVisibility visibility = game.ComputeVisibility(team);
  const std::vector<Ghost> ghosts = HiddenEnemyGhosts(game, team, visibility);
  const int cells = GridCells(game.GetScene());
  std::ostringstream out;
  out << "{\"round\":" << game.RoundNumber() << ",\"team\":" << JsonString(TeamName(team))
      << ",\"objective\":"
      << JsonString(std::string(ObjectiveText(game)) + " Blue generally advances toward +X; Red toward -X. "
                    "You plan every listed acting figure at once, one option each, as a single "
                    "coordinated squad plan: all plans execute simultaneously. Cover each other, "
                    "focus fire, stagger exposure instead of exposing everyone, and keep "
                    "allies out of each other's lines of fire. "
                    "Prefer a useful visible shot, otherwise advance while keeping options open. "
                    "Shooting: a Shoot action fires a burst of up to the weapon's magazine "
                    "(capped by shots fitting the 5 s round at its fire interval) at one "
                    "visible enemy. Each bullet flies its own line scattered inside a cone "
                    "(scatter_half_angle_deg). Hit chance per shot falls with distance and with "
                    "how far the target is off the shooter's facing, and is 0 outside the "
                    "shooter's shot cone or without line of sight; each shot option states "
                    "its current chance. A shot only connects while the target is in view "
                    "when it fires, so a target that moves away or behind cover can be "
                    "missed. "
                    "Bullets can hit any figure in their path, including allies (friendly "
                    "fire). A figure that sights an enemy while idle or moving may also "
                    "react and fire on its own. There is no ammo pool across rounds. "
                    "Grenades: each figure carries a limited supply (grenades on each ally; "
                    "one is spent per throw, none are restocked). A Throw lobs one at a point "
                    "within throw_range; it flies, bounces off walls and ground, and always "
                    "detonates a fixed grenade_fuse_s after release, within the same round "
                    "as all other plans. The blast kills every figure within "
                    "grenade_blast_radius of the detonation point unless a wall blocks the "
                    "line; it does not damage the map, and there is no partial damage. Because "
                    "of the fuse, enemies move or shoot meanwhile: aim where they will be "
                    "or are pinned (behind cover, holding a position, clustered), and do not "
                    "count on catching a runner. Position the thrower so the blast point is "
                    "well outside the radius of your own figures, including ones that plan to "
                    "move toward it this round; with friendly fire, blasts kill allies too. "
                    "Several figures can throw together to cover a cluster, but spend "
                    "grenades sparingly: prefer grenades on clusters, on enemies in cover "
                    "that bullets cannot reach, or to flush a position, not on a lone "
                    "exposed enemy that a shot can handle. "
                    "ghosts are enemies not in view now: last_known_position persists across "
                    "rounds (rounds_ago says how stale it is). fired_at_us means that enemy "
                    "has shot at your figures from about there, even if never seen. Treat "
                    "ghosts as live threats: avoid crossing their likely lines of fire, "
                    "prefer cover from them, close in with several figures together, or "
                    "flank toward them, and discount positions that grow stale.")
      << ",\"flag\":" << FlagJson(game, team)
      << ",\"artifacts\":" << (game.Artifacts().empty() ? "null" : ArtifactsJson(game, team))
      << ",\"acting_figures\":[";
  for (size_t i = 0; i < actorIds.size(); ++i) out << (i ? "," : "") << actorIds[i];
  out << "],\"map_half_extent\":" << std::fixed
      << std::setprecision(2) << game.GetScene().mapHalfExtent
      << ",\"fov_half_angle_deg\":" << constants::kShootHalfFovDegrees
      << ",\"shoot_range\":" << constants::kShootRange
      << ",\"throw_range\":" << constants::kThrowRange
      << ",\"grenade_fuse_s\":" << constants::kGrenadeFuseSeconds
      << ",\"grenade_blast_radius\":" << constants::kGrenadeBlastRadius
      << ",\"friendly_fire\":" << (game.FriendlyFireEnabled() ? "true" : "false")
      << ",\"playbook\":{";
  const SquadPlaybook& playbook = game.Playbook(team);
  out << "\"stationary_unseen\":" << JsonString(ReactionName(playbook.At(false, false)))
      << ",\"stationary_seen\":" << JsonString(ReactionName(playbook.At(false, true)))
      << ",\"moving_unseen\":" << JsonString(ReactionName(playbook.At(true, false)))
      << ",\"moving_seen\":" << JsonString(ReactionName(playbook.At(true, true)))
      << "},\"map\":{\"half_extent\":" << game.GetScene().mapHalfExtent
      << ",\"grid_cells\":" << cells << ",\"cell_size\":"
      << 2.0f * game.GetScene().mapHalfExtent / static_cast<float>(cells)
      << ",\"grid_legend\":"
      << JsonString("cell (row r, column c) covers x from -half_extent + c*cell_size and z from "
                    "-half_extent + r*cell_size; rows run -Z to +Z, columns -X to +X; # obstacle, "
                    ". open, digit = your figure id, e = visible enemy, "
                    "? = ghost (last known enemy position), F = the neutral flag (CTF only)")
      << ",\"grid\":[";
  const std::vector<std::string> grid = BuildGrid(game, team, visibility, ghosts, cells);
  for (size_t i = 0; i < grid.size(); ++i) out << (i ? "," : "") << JsonString(grid[i]);
  out << "],\"obstacles\":[";
  {
    const Scene& scene = game.GetScene();
    glm::vec3 from{0.0f};
    for (const int id : actorIds) from += game.FindUnit(id)->position;
    if (!actorIds.empty()) from /= static_cast<float>(actorIds.size());
    std::vector<size_t> order;
    for (size_t i = 0; i < scene.obstacles.size(); ++i) order.push_back(i);
    std::sort(order.begin(), order.end(), [&](size_t a, size_t b) {
      return XZDistance(scene.obstacles[a].bounds.Center(), from) <
             XZDistance(scene.obstacles[b].bounds.Center(), from);
    });
    if (order.size() > kMaxListedObstacles) order.resize(kMaxListedObstacles);
    for (size_t i = 0; i < order.size(); ++i) {
      const Obstacle& o = scene.obstacles[order[i]];
      out << (i ? "," : "") << "{\"id\":" << order[i] << ",\"min_xz\":["
          << o.bounds.min.x << "," << o.bounds.min.z << "],\"max_xz\":[" << o.bounds.max.x
          << "," << o.bounds.max.z << "],\"height\":" << o.bounds.max.y - o.bounds.min.y << "}";
    }
  }
  out << "]},\"allies\":[";

  bool first = true;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team != team) continue;
    if (!first) out << ',';
    first = false;
    out << "{\"id\":" << unit.id << ",\"alive\":" << (unit.alive ? "true" : "false")
        << ",\"position\":" << PointJson(unit.position) << ",\"facing\":"
        << std::setprecision(3) << unit.facingYaw << ",\"weapon\":"
        << JsonString(WeaponName(unit.weapon)) << ",\"magazine_size\":"
        << StatsOf(unit.weapon).magazineSize << ",\"shot_interval_s\":"
        << std::setprecision(2) << StatsOf(unit.weapon).shotIntervalSeconds
        << ",\"scatter_half_angle_deg\":" << StatsOf(unit.weapon).scatterHalfAngleDegrees
        << ",\"max_burst\":" << MaxShotsPerAction(unit.weapon, constants::kRoundDuration)
        << ",\"move_budget\":" << ReachBudget(unit)
        << ",\"carried_over_s\":" << std::setprecision(2) << CarrySeconds(unit)
        << ",\"grenades\":" << unit.grenades
        << ",\"artifacts_carried\":" << unit.backpack
        << ",\"role\":" << JsonString(RoleName(RoleOf(game, team, unit.id)))
        << ",\"planned\":"
        << (unit.plan.type == PlannedActionType::None ? "false" : "true") << "}";
  }
  out << "],\"visible_enemies\":[";
  first = true;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team || !unit.alive || !visibility.UnitVisible(unit.id)) continue;
    if (!first) out << ',';
    first = false;
    out << "{\"id\":" << unit.id << ",\"position\":" << PointJson(unit.position)
        << ",\"facing\":" << std::setprecision(3) << unit.facingYaw << ",\"weapon\":"
        << JsonString(WeaponName(unit.weapon)) << "}";
  }
  out << "],\"ghosts\":[";
  first = true;
  for (const Ghost& ghost : ghosts) {
    if (!first) out << ',';
    first = false;
    const auto& g = ghost.contact;
    out << "{\"id\":" << ghost.id << ",\"last_known_position\":" << PointJson(g.position)
        << ",\"rounds_ago\":" << game.RoundNumber() - g.round
        << ",\"fired_at_us\":" << (g.firedAtUs ? "true" : "false")
        << ",\"last_fired_rounds_ago\":"
        << (g.firedRound >= 0 ? game.RoundNumber() - g.firedRound : -1)
        << ",\"was_moving\":"
        << (glm::length(g.moveDirection) > 0.01f ? "true" : "false")
        << ",\"move_direction_xz\":[" << std::setprecision(2) << g.moveDirection.x << ","
        << g.moveDirection.z << "]}";
  }
  out << "]}";
  return out.str();
}

}  // namespace

JevRequestBuilder::JevRequestBuilder(const GameLogic& game, Team team, unsigned requestNonce)
    : game_(game), team_(team) {
  if (!IsPlanning(game) || game.Mode() != InputMode::AwaitingSelection) return;
  std::vector<int> actors;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team && NeedsPlan(unit)) {
      actors.push_back(unit.id);
    }
  }
  if (actors.empty()) return;
  std::sort(actors.begin(), actors.end());

  request_.team = team;
  request_.round = game.RoundNumber();
  request_.id = "r" + std::to_string(request_.round) + "-t" +
                std::to_string(static_cast<int>(team)) + "-n" + std::to_string(requestNonce);
  for (const int actorId : actors) {
    for (JevCandidate& candidate : GenerateCandidateSpecs(game, team, actorId)) {
      candidate.id = "f" + std::to_string(actorId) + "_" + candidate.id;
      pending_.push_back(std::move(candidate));
    }
  }
  valid_ = true;
}

bool JevRequestBuilder::Step(double budgetMs) {
  if (!valid_) return true;
  const auto start = std::chrono::steady_clock::now();
  while (next_ < pending_.size()) {
    JevCandidate candidate = std::move(pending_[next_++]);
    const bool usable = !candidate.routeGoal || ResolveRoute(game_, &candidate);
    if (usable && ValidateCandidate(game_, team_, &candidate)) {
      request_.candidates.push_back(std::move(candidate));
    }
    const std::chrono::duration<double, std::milli> elapsed =
        std::chrono::steady_clock::now() - start;
    if (elapsed.count() >= budgetMs) break;
  }
  return next_ >= pending_.size();
}

std::optional<JevRequest> JevRequestBuilder::Finish() {
  if (!valid_ || next_ < pending_.size() || request_.candidates.empty()) return std::nullopt;
  // With no enemy in sight or remembered there is nothing to hold position
  // against, and a stateless planner that still answers "wait" every round
  // parks the squad where it spawned (issue #246): a figure that can move
  // must move. Wait stays on offer once there is contact.
  {
    const TeamVisibility visibility = game_.ComputeVisibility(team_);
    bool contact = !HiddenEnemyGhosts(game_, team_, visibility).empty();
    for (const Unit& unit : game_.GetScene().units) {
      contact |= unit.alive && unit.team != team_ && visibility.UnitVisible(unit.id);
    }
    if (!contact) {
      std::vector<int> movers;
      for (const JevCandidate& candidate : request_.candidates) {
        if (candidate.kind == JevActionKind::Move) movers.push_back(candidate.actorId);
      }
      request_.candidates.erase(
          std::remove_if(request_.candidates.begin(), request_.candidates.end(),
                         [&](const JevCandidate& candidate) {
                           return candidate.kind == JevActionKind::Wait &&
                                  std::find(movers.begin(), movers.end(), candidate.actorId) !=
                                      movers.end();
                         }),
          request_.candidates.end());
    }
  }
  // Only figures that kept at least one legal option take part in the plan.
  for (const JevCandidate& candidate : request_.candidates) {
    if (std::find(request_.actorIds.begin(), request_.actorIds.end(), candidate.actorId) ==
        request_.actorIds.end()) {
      request_.actorIds.push_back(candidate.actorId);
    }
  }
  std::ostringstream out;
  out << "{\"requestId\":" << JsonString(request_.id) << ",\"state\":"
      << BuildVisibleState(game_, team_, request_.actorIds) << ",\"candidates\":[";
  for (size_t i = 0; i < request_.candidates.size(); ++i) {
    if (i) out << ',';
    out << "{\"id\":" << JsonString(request_.candidates[i].id) << ",\"figure\":"
        << request_.candidates[i].actorId << ",\"description\":"
        << JsonString(ClampDescription(request_.candidates[i].description)) << "}";
  }
  out << "]}";
  request_.json = out.str();
  valid_ = false;
  return std::move(request_);
}

std::optional<JevRequest> BuildJevRequest(const GameLogic& game, Team team,
                                          unsigned requestNonce) {
  JevRequestBuilder builder(game, team, requestNonce);
  while (!builder.Step(1e9)) {
  }
  return builder.Finish();
}

bool ApplyJevChoice(GameLogic* game, const JevRequest& request,
                    const std::vector<std::string>& choices) {
  if (!game || game->RoundNumber() != request.round || !IsPlanning(*game) ||
      game->Mode() != InputMode::AwaitingSelection ||
      choices.size() != request.actorIds.size()) {
    return false;
  }
  // Exactly one known option per acting figure.
  std::vector<const JevCandidate*> picked;
  for (const std::string& choice : choices) {
    const auto candidate = std::find_if(request.candidates.begin(), request.candidates.end(),
                                        [&](const JevCandidate& c) { return c.id == choice; });
    if (candidate == request.candidates.end()) return false;
    for (const JevCandidate* other : picked) {
      if (other->actorId == candidate->actorId) return false;
    }
    picked.push_back(&*candidate);
  }

  // Plans are applied in turn to a copy, so the whole squad plan lands or
  // none of it does.
  // Issue #267: a move that would make figures overlap a planned walker or
  // standing figure is rejected by GameLogic. Non-movers are planned first
  // (they stand), then each mover falls back, in order, to the actor's other
  // offered moves and finally to waiting in place (deterministic).
  std::stable_partition(picked.begin(), picked.end(), [](const JevCandidate* c) {
    return c->kind != JevActionKind::Move;
  });
  // A mover boxed in by earlier-planned walkers (even holding is blocked)
  // is planned first on a retry, so the others route around it instead.
  GameLogic validated = *game;
  for (size_t retry = 0;; ++retry) {
  validated = *game;
  bool restart = false;
  for (size_t k = 0; k < picked.size(); ++k) {
    const JevCandidate* candidate = picked[k];
    std::vector<JevCandidate> attempts{*candidate};
    if (candidate->kind == JevActionKind::Move) {
      // Squad-mates heading for the same spot: stop a little short of it.
      const Unit* actor = game->FindUnit(candidate->actorId);
      const glm::vec3 back = actor ? actor->position - candidate->destination : glm::vec3(0.0f);
      const float backLength = std::hypot(back.x, back.z);
      if (backLength > 1e-3f) {
        for (const float shorten : {1.0f, 2.0f, 3.0f, 4.0f}) {
          if (shorten >= backLength - kMinMoveProgress) break;
          JevCandidate shorter = *candidate;
          shorter.destination += glm::vec3(back.x, 0.0f, back.z) * (shorten / backLength);
          shorter.destination.y = candidate->destination.y;
          attempts.push_back(std::move(shorter));
        }
      }
      for (const JevCandidate& other : request.candidates) {
        if (other.actorId == candidate->actorId && other.kind == JevActionKind::Move &&
            other.id != candidate->id) {
          attempts.push_back(other);
        }
      }
    } else {
      // A standing figure sitting in a planned walker's path steps aside.
      for (const JevCandidate& other : request.candidates) {
        if (other.actorId == candidate->actorId && other.kind == JevActionKind::Move) {
          attempts.push_back(other);
        }
      }
    }
    // Last resort for any figure: hold in place, so a stale or conflicting
    // choice never leaves the squad plan illegal.
    JevCandidate wait;
    wait.id = candidate->id + "_wait_fallback";
    wait.kind = JevActionKind::Wait;
    wait.actorId = candidate->actorId;
    attempts.push_back(std::move(wait));
    bool applied = false;
    for (const JevCandidate& attempt : attempts) {
      GameLogic next;
      if (!CandidateApplied(validated, request.team, attempt, &next)) continue;
      validated = std::move(next);
      applied = true;
      break;
    }
    if (!applied) {
      if (k == 0 || retry >= picked.size()) return false;
      std::rotate(picked.begin(), picked.begin() + k, picked.begin() + k + 1);
      restart = true;
      break;
    }
  }
  if (!restart) break;
  }
  // Living figures that were offered nothing (so absent from the request)
  // hold in place; otherwise the commit would be refused forever.
  std::vector<int> unplanned;
  for (const Unit& unit : validated.GetScene().units) {
    if (unit.team == request.team && NeedsPlan(unit)) {
      unplanned.push_back(unit.id);
    }
  }
  for (const int id : unplanned) {
    JevCandidate wait;
    wait.id = "hold_fallback";
    wait.kind = JevActionKind::Wait;
    wait.actorId = id;
    GameLogic next;
    if (CandidateApplied(validated, request.team, wait, &next)) validated = std::move(next);
  }
  validated.SetMoveFrontierEnabled(true);
  *game = std::move(validated);
  return true;
}

std::vector<std::string> DeterministicFallbackChoice(const JevRequest& request) {
  std::vector<std::string> choices;
  const float sign = request.team == Team::Blue ? 1.0f : -1.0f;
  std::vector<glm::vec3> taken;  // Destinations already chosen this round.
  auto endsWith = [](const std::string& id, const char* suffix) {
    const std::string suf = suffix;
    return id.size() >= suf.size() && id.compare(id.size() - suf.size(), suf.size(), suf) == 0;
  };
  bool flagTaken = false;
  for (const int actorId : request.actorIds) {
    const JevCandidate* shoot = nullptr;
    const JevCandidate* best = nullptr;
    const JevCandidate* wait = nullptr;
    const JevCandidate* objective = nullptr;
    const JevCandidate* flag = nullptr;
    const JevCandidate* artifact = nullptr;
    auto crowded = [&](const JevCandidate& c) {
      for (const glm::vec3& t : taken) {
        if (XZDistance(t, c.routeGoal ? *c.routeGoal : c.destination) < 2.0f) return true;
      }
      return false;
    };
    for (const JevCandidate& candidate : request.candidates) {
      if (candidate.actorId != actorId) continue;
      if (candidate.kind == JevActionKind::Shoot && candidate.canFireNow && !shoot) shoot = &candidate;
      if (candidate.kind == JevActionKind::Wait && !wait) wait = &candidate;
      if (candidate.kind != JevActionKind::Move) continue;
      if (endsWith(candidate.id, "_flag")) flag = &candidate;
      if (endsWith(candidate.id, "_artifact")) artifact = &candidate;
      if (endsWith(candidate.id, "_flank") || endsWith(candidate.id, "_deck_advance")) {
        objective = &candidate;
      }
      if (crowded(candidate)) continue;
      if (!best || sign * candidate.destination.x > sign * best->destination.x) best = &candidate;
    }
    // Flank options exist only for flankers; the attacker takes the flag
    // and later figures (who also see a flag option) must not all follow.
    if (!objective && flag && !flagTaken) {
      objective = flag;
      flagTaken = true;
    }
    const JevCandidate* pick = shoot ? shoot
                               : objective ? objective
                               : artifact  ? artifact
                               : best      ? best
                               : flag      ? flag
                                           : wait;
    if (pick) {
      choices.push_back(pick->id);
      if (pick->kind == JevActionKind::Move) taken.push_back(pick->routeGoal ? *pick->routeGoal : pick->destination);
    }
  }
  return choices;
}

}  // namespace tactics::ai
