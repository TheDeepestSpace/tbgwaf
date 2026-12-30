#include "game/ActionChain.h"

#include <algorithm>
#include <cmath>
#include <istream>
#include <ostream>
#include <string>

#include "game/Cover.h"

namespace tactics {

const PathRide* RideAtSegment(const std::vector<PathRide>& rides, size_t segment) {
  for (const PathRide& ride : rides) {
    if (ride.segment >= 0 && static_cast<size_t>(ride.segment) == segment) return &ride;
  }
  return nullptr;
}

float MovePathCost(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides) {
  float cost = 0.0f;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const float length = glm::distance(path[i], path[i + 1]);
    cost += RideAtSegment(rides, i) ? length * constants::kZiplineCostFactor : length;
  }
  return cost;
}

glm::vec3 PathPositionAt(const std::vector<glm::vec3>& path, const std::vector<PathRide>& rides,
                         float runSpeed, float t) {
  if (path.empty()) return glm::vec3(0.0f);
  float budget = t * runSpeed;
  for (size_t i = 0; i + 1 < path.size(); ++i) {
    const float length = glm::distance(path[i], path[i + 1]);
    const float cost = RideAtSegment(rides, i) ? length * constants::kZiplineCostFactor : length;
    if (cost > budget) return cost > 1e-6f ? glm::mix(path[i], path[i + 1], budget / cost) : path[i];
    budget -= cost;
  }
  return path.back();
}

float ShootActionSeconds(WeaponType weapon, int shots) {
  return static_cast<float>(std::max(1, shots)) * StatsOf(weapon).shotIntervalSeconds;
}

bool IsChainAction(const PlannedAction& action) {
  return action.type == PlannedActionType::Move || action.type == PlannedActionType::Shoot ||
         action.type == PlannedActionType::Peek || action.type == PlannedActionType::Throw;
}

float ActionTotalSeconds(const Unit& unit, const PlannedAction& action) {
  switch (action.type) {
    case PlannedActionType::Move:
      return unit.runSpeed > 0.0f ? MovePathCost(action.movePath, action.moveRides) / unit.runSpeed
                                  : 0.0f;
    case PlannedActionType::Peek:
      return constants::kPeekTotalSeconds;
    case PlannedActionType::Shoot:
      return ShootActionSeconds(unit.weapon, action.shots);
    case PlannedActionType::Throw:
      return constants::kThrowAnimDuration;
    case PlannedActionType::Pass:
    case PlannedActionType::None:
      break;
  }
  return 0.0f;
}

float ActionSeconds(const Unit& unit, const PlannedAction& action) {
  return std::max(0.0f, ActionTotalSeconds(unit, action) - action.progress);
}

float CarrySeconds(const Unit& unit) {
  float total = 0.0f;
  for (const PlannedAction& a : unit.carry) total += ActionSeconds(unit, a);
  return total;
}

float PlanStartSeconds(const Unit& unit) {
  float total = CarrySeconds(unit);
  for (const PlannedAction& a : unit.planPrefix) total += ActionSeconds(unit, a);
  return total;
}

float ChainSeconds(const Unit& unit) { return PlanStartSeconds(unit) + ActionSeconds(unit, unit.plan); }

float RemainingBudgetSeconds(const Unit& unit) {
  return std::max(0.0f, kTurnBudgetSeconds - ChainSeconds(unit));
}

float OverrunSeconds(const Unit& unit) {
  return std::max(0.0f, ChainSeconds(unit) - kTurnBudgetSeconds);
}

bool CanAppendAction(const Unit& unit) {
  return unit.alive && ChainSeconds(unit) < kTurnBudgetSeconds - kChainEpsilon;
}

bool NeedsPlan(const Unit& unit) {
  return unit.alive && unit.plan.type == PlannedActionType::None && unit.planPrefix.empty() &&
         CarrySeconds(unit) < kTurnBudgetSeconds - kChainEpsilon;
}

void NormalizeChain(Unit* unit) {
  if (unit->plan.type != PlannedActionType::None || unit->planPrefix.empty()) return;
  unit->plan = unit->planPrefix.back();
  unit->planPrefix.pop_back();
}

std::vector<const PlannedAction*> ChainActions(const Unit& unit, const PlannedAction* extra,
                                               bool replacePlan) {
  std::vector<const PlannedAction*> out;
  for (const PlannedAction& a : unit.carry) {
    if (IsChainAction(a)) out.push_back(&a);
  }
  for (const PlannedAction& a : unit.planPrefix) {
    if (IsChainAction(a)) out.push_back(&a);
  }
  if (!(extra && replacePlan) && IsChainAction(unit.plan)) out.push_back(&unit.plan);
  if (extra && IsChainAction(*extra)) out.push_back(extra);
  return out;
}

glm::vec3 ChainEndPosition(const Unit& unit, const std::vector<const PlannedAction*>& actions) {
  glm::vec3 pos = unit.position;
  for (const PlannedAction* a : actions) {
    if (a->type == PlannedActionType::Move && !a->movePath.empty()) pos = a->movePath.back();
  }
  return pos;
}

Unit ChainStandIn(const Unit& unit, const std::vector<const PlannedAction*>& actions) {
  Unit out = unit;
  for (const PlannedAction* a : actions) {
    if (a->type != PlannedActionType::Move || a->movePath.empty()) continue;
    out.position = a->movePath.back();
    out.facingYaw = a->endFacingYaw;
  }
  out.turnLag = 0.0f;
  return out;
}

glm::vec3 ChainPositionAt(const Unit& unit, const std::vector<const PlannedAction*>& actions,
                          float t) {
  glm::vec3 pos = unit.position;
  float clock = 0.0f;
  for (const PlannedAction* a : actions) {
    const float d = ActionSeconds(unit, *a);
    if (a->type == PlannedActionType::Move && a->movePath.size() >= 2) {
      if (t < clock + d) {
        return t <= clock ? a->movePath.front()
                          : PathPositionAt(a->movePath, a->moveRides, unit.runSpeed, t - clock);
      }
      pos = a->movePath.back();
    } else if (t < clock + d) {
      return pos;
    }
    clock += d;
  }
  return pos;
}

void WriteActionList(std::ostream& out, const std::vector<PlannedAction>& actions) {
  // A list holding an airburst throw (issue #513) tags its count "F<n>" and
  // ends every action with its fuse; any other list keeps the historical text.
  bool fuses = false;
  for (const PlannedAction& a : actions) fuses |= a.throwFuse != 0.0f;
  out << ' ' << (fuses ? "F" : "") << actions.size();
  for (const PlannedAction& a : actions) {
    out << ' ' << static_cast<int>(a.type) << ' ' << a.shootTargetId << ' '
        << (a.hasAimPoint ? 1 : 0) << ' ' << a.aimPoint.x << ' ' << a.aimPoint.y << ' '
        << a.aimPoint.z << ' ' << a.shots << ' ' << a.shotsDone << ' ' << a.peekSide << ' '
        << a.progress << ' ' << a.endFacingYaw << ' ' << a.endFacingPitch << ' '
        << a.movePath.size();
    for (const glm::vec3& p : a.movePath) out << ' ' << p.x << ' ' << p.y << ' ' << p.z;
    out << ' ' << a.moveRides.size();
    for (const PathRide& r : a.moveRides) out << ' ' << r.segment << ' ' << r.zipline;
    if (fuses) out << ' ' << a.throwFuse;
  }
}

bool ReadActionList(std::istream& in, std::vector<PlannedAction>* actions) {
  constexpr size_t kMaxActions = 64;
  constexpr size_t kMaxPoints = 1024;
  std::string countText;
  if (!(in >> countText) || countText.empty()) return false;
  const bool fuses = countText[0] == 'F';
  if (fuses) countText.erase(0, 1);
  if (countText.empty() || countText.size() > 4 ||
      countText.find_first_not_of("0123456789") != std::string::npos) {
    return false;
  }
  const size_t count = static_cast<size_t>(std::stoul(countText));
  if (count > kMaxActions) return false;
  std::vector<PlannedAction> list(count);
  for (PlannedAction& a : list) {
    int type = 0, hasAim = 0;
    size_t points = 0;
    if (!(in >> type >> a.shootTargetId >> hasAim >> a.aimPoint.x >> a.aimPoint.y >>
          a.aimPoint.z >> a.shots >> a.shotsDone >> a.peekSide >> a.progress >> a.endFacingYaw >>
          a.endFacingPitch >> points)) {
      return false;
    }
    if (type < 0 || type > static_cast<int>(PlannedActionType::Peek)) return false;
    if (a.peekSide < 0 || a.peekSide > kPeekOver) return false;
    if (a.shots < 1 || a.shots > 1000 || a.shotsDone < 0 || a.shotsDone > a.shots) return false;
    if (!std::isfinite(a.progress) || a.progress < 0.0f || points > kMaxPoints) return false;
    a.type = static_cast<PlannedActionType>(type);
    a.hasAimPoint = hasAim != 0;
    a.movePath.resize(points);
    for (glm::vec3& p : a.movePath) {
      if (!(in >> p.x >> p.y >> p.z)) return false;
    }
    size_t rides = 0;
    if (!(in >> rides) || rides > kMaxPoints) return false;
    a.moveRides.resize(rides);
    for (PathRide& r : a.moveRides) {
      if (!(in >> r.segment >> r.zipline)) return false;
    }
    if (fuses) {
      if (!(in >> a.throwFuse) || !std::isfinite(a.throwFuse) || a.throwFuse < 0.0f) return false;
    }
  }
  *actions = std::move(list);
  return true;
}

}  // namespace tactics
