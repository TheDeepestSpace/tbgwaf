#include "net/Protocol.h"

#include "game/Cover.h"
#include "game/GameLogic.h"

#include <sstream>

#include <algorithm>
#include <cmath>

namespace tactics::net {

namespace {

bool ReadId(const Json& j, int* out) {
  if (!j.IsNumber()) return false;
  const double v = j.AsNumber();
  if (v < 0 || v > 1023 || v != std::floor(v)) return false;
  *out = static_cast<int>(v);
  return true;
}

struct KindName {
  const char* name;
  ActionKind kind;
};
constexpr KindName kKinds[] = {
    {"move", ActionKind::Move},         {"shoot", ActionKind::Shoot},
    {"pass", ActionKind::Pass},         {"throw", ActionKind::Throw},
    {"peek", ActionKind::Peek},
    {"cancel", ActionKind::Cancel},
    {"focus", ActionKind::Focus},       {"reaction", ActionKind::Reaction},
    {"commit", ActionKind::Commit},     {"new_match", ActionKind::NewMatch},
};

}  // namespace

bool DecodeVec3(const Json& j, glm::vec3* out) {
  if (!j.IsArray() || j.AsArray().size() != 3) return false;
  float v[3];
  for (int i = 0; i < 3; ++i) {
    const Json& c = j.AsArray()[i];
    if (!c.IsNumber() || std::fabs(c.AsNumber()) > 1e5) return false;
    v[i] = static_cast<float>(c.AsNumber());
  }
  *out = glm::vec3(v[0], v[1], v[2]);
  return true;
}

Json EncodeVec3(const glm::vec3& v) {
  return Json(Json::Array{Json(static_cast<double>(v.x)), Json(static_cast<double>(v.y)),
                          Json(static_cast<double>(v.z))});
}

Json EncodeReactions(const Reactions& r) {
  return Json(Json::Array{Json(r.shootOnSight), Json(r.returnFire), Json(r.takeCover)});
}

bool DecodeReactions(const Json& j, Reactions* out) {
  if (!j.IsArray() || j.AsArray().size() != 3) return false;
  for (const Json& e : j.AsArray()) {
    if (!e.IsBool()) return false;
  }
  out->shootOnSight = j.AsArray()[0].AsBool();
  out->returnFire = j.AsArray()[1].AsBool();
  out->takeCover = j.AsArray()[2].AsBool();
  return true;
}

Json EncodeTeamReactions(const GameLogic& game, Team team) {
  Json list{Json::Array{}};
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team != team) continue;
    const Reactions& r = game.ReactionsOf(unit.id);
    list.Push(Json(Json::Array{Json(unit.id), Json(r.shootOnSight), Json(r.returnFire),
                               Json(r.takeCover)}));
  }
  return list;
}

bool DecodeTeamReactions(const Json& j, std::vector<std::pair<int, Reactions>>* out) {
  if (!j.IsArray()) return false;
  std::vector<std::pair<int, Reactions>> entries;
  for (const Json& e : j.AsArray()) {
    if (!e.IsArray() || e.AsArray().size() != 4 || !e.AsArray()[0].IsNumber()) return false;
    Reactions r;
    if (!DecodeReactions(Json(Json::Array{e.AsArray()[1], e.AsArray()[2], e.AsArray()[3]}), &r)) {
      return false;
    }
    entries.emplace_back(static_cast<int>(e.AsArray()[0].AsNumber()), r);
  }
  *out = std::move(entries);
  return true;
}

bool ParseAction(const Json& m, Action* out, std::string* error) {
  auto Fail = [&](const char* why) {
    *error = why;
    return false;
  };
  if (!m.IsObject() || !m["t"].IsString()) return Fail("missing message type");
  Action a;
  bool known = false;
  for (const auto& k : kKinds) {
    if (m["t"].AsString() == k.name) {
      a.kind = k.kind;
      known = true;
    }
  }
  if (!known) return Fail("unknown action");
  if (m.Has("seq")) {
    if (!m["seq"].IsNumber()) return Fail("bad seq");
    a.seq = static_cast<int>(m["seq"].AsNumber());
  }
  const bool needsUnit = a.kind != ActionKind::Commit && a.kind != ActionKind::NewMatch;
  if (needsUnit && !ReadId(m["unit"], &a.unit)) return Fail("bad unit id");

  switch (a.kind) {
    case ActionKind::Shoot:
      if (m.Has("aim")) {
        glm::vec3 p;
        if (!DecodeVec3(m["aim"], &p)) return Fail("bad aim point");
        a.aimPoint = p;
      } else if (!ReadId(m["target"], &a.target)) {
        return Fail("bad target id");
      }
      if (m.Has("shots")) {
        if (!m["shots"].IsNumber() || !std::isfinite(m["shots"].AsNumber())) return Fail("bad shots");
        a.shots = static_cast<int>(std::clamp(m["shots"].AsNumber(), 1.0, 1000.0));
      }
      break;
    case ActionKind::Throw: {
      glm::vec3 p;
      if (!m.Has("aim") || !DecodeVec3(m["aim"], &p)) return Fail("bad aim point");
      a.aimPoint = p;
      if (m.Has("fuse")) {
        if (!m["fuse"].IsNumber() || !std::isfinite(m["fuse"].AsNumber()) ||
            m["fuse"].AsNumber() < 0.0 || m["fuse"].AsNumber() > 60.0) {
          return Fail("bad fuse");
        }
        a.fuse = static_cast<float>(m["fuse"].AsNumber());
      }
      break;
    }
    case ActionKind::Move: {
      if (!m["waypoints"].IsArray()) return Fail("missing waypoints");
      const auto& pts = m["waypoints"].AsArray();
      if (pts.empty() || pts.size() > kMaxWaypoints) return Fail("bad waypoint count");
      for (const Json& p : pts) {
        glm::vec3 v;
        if (!DecodeVec3(p, &v)) return Fail("bad waypoint");
        a.waypoints.push_back(v);
      }
      if (m.Has("facing")) {
        if (!m["facing"].IsNumber() || !std::isfinite(m["facing"].AsNumber())) return Fail("bad facing");
        a.facing = static_cast<float>(m["facing"].AsNumber());
      }
      if (m.Has("pitch")) {
        if (!m["pitch"].IsNumber() || !std::isfinite(m["pitch"].AsNumber())) return Fail("bad pitch");
        a.pitch = static_cast<float>(m["pitch"].AsNumber());
      }
      break;
    }
    case ActionKind::Peek: {
      if (!m["side"].IsString()) return Fail("missing peek side");
      const std::string& side = m["side"].AsString();
      if (side == "left") a.side = 0;
      else if (side == "right") a.side = 1;
      else if (side == "over") a.side = kPeekOver;
      else return Fail("bad peek side");
      break;
    }
    case ActionKind::Reaction: {
      if (!DecodeReactions(m["reactions"], &a.reactions)) return Fail("bad reactions");
      break;
    }
    default:
      break;
  }
  if (m.Has("then")) {
    if (a.kind != ActionKind::Move && a.kind != ActionKind::Shoot && a.kind != ActionKind::Peek &&
        a.kind != ActionKind::Throw) {
      return Fail("only move/shoot/peek/throw take a 'then' chain");
    }
    if (!m["then"].IsArray()) return Fail("bad then");
    const auto& steps = m["then"].AsArray();
    if (steps.size() > kMaxChainActions) return Fail("chain too long");
    for (const Json& step : steps) {
      if (!step.IsObject() || step.Has("then")) return Fail("bad chained action");
      Json copy = step;
      copy.Set("unit", a.unit);
      Action next;
      if (!ParseAction(copy, &next, error)) return false;
      if (next.kind != ActionKind::Move && next.kind != ActionKind::Shoot &&
          next.kind != ActionKind::Peek && next.kind != ActionKind::Throw) {
        return Fail("a chained action must be move/shoot/peek/throw");
      }
      next.seq = 0;
      a.then.push_back(std::move(next));
    }
  }
  *out = std::move(a);
  return true;
}

Json EncodeAction(const Action& a) {
  Json j;
  for (const auto& k : kKinds) {
    if (k.kind == a.kind) j.Set("t", k.name);
  }
  if (a.seq) j.Set("seq", a.seq);
  if (a.unit >= 0) j.Set("unit", a.unit);
  if (a.kind == ActionKind::Shoot) {
    if (a.aimPoint) {
      j.Set("aim", EncodeVec3(*a.aimPoint));
    } else {
      j.Set("target", a.target);
    }
    if (a.shots != 1) j.Set("shots", a.shots);
  }
  if (a.kind == ActionKind::Throw && a.aimPoint) j.Set("aim", EncodeVec3(*a.aimPoint));
  if (a.kind == ActionKind::Throw && a.fuse) j.Set("fuse", static_cast<double>(*a.fuse));
  if (a.kind == ActionKind::Move) {
    Json pts{Json::Array{}};
    for (const auto& w : a.waypoints) pts.Push(EncodeVec3(w));
    j.Set("waypoints", std::move(pts));
    if (a.facing) j.Set("facing", static_cast<double>(*a.facing));
    if (a.pitch) j.Set("pitch", static_cast<double>(*a.pitch));
  }
  if (a.kind == ActionKind::Peek) {
    j.Set("side", a.side == kPeekOver ? "over" : a.side == 0 ? "left" : "right");
  }
  if (a.kind == ActionKind::Reaction) {
    j.Set("reactions", EncodeReactions(a.reactions));
  }
  if (!a.then.empty()) {
    Json steps{Json::Array{}};
    for (Action step : a.then) {
      step.unit = -1;  // Inherits the head's unit.
      step.seq = 0;
      step.then.clear();
      steps.Push(EncodeAction(step));
    }
    j.Set("then", std::move(steps));
  }
  return j;
}

Json EncodeWorldChange(const tactics::WorldChange& change) {
  std::ostringstream text;
  text.precision(9);
  tactics::WriteWorldChange(text, change);
  Json j;
  j.Set("id", change.id);
  j.Set("round", change.round);
  j.Set("at", static_cast<double>(change.at));
  j.Set("kind", static_cast<int>(change.kind));
  j.Set("data", text.str());
  return j;
}

bool DecodeWorldChange(const Json& j, tactics::WorldChange* out) {
  if (!j["data"].IsString()) return false;
  std::istringstream text(j["data"].AsString());
  tactics::WorldChange c;
  if (!tactics::ReadWorldChange(text, &c)) return false;
  *out = std::move(c);
  return true;
}

const char* TeamName(Team team) { return team == Team::Blue ? "blue" : "red"; }

std::optional<Team> ParseTeamName(const std::string& name) {
  if (name == "blue") return Team::Blue;
  if (name == "red") return Team::Red;
  return std::nullopt;
}

const char* PlanName(PlannedActionType type) {
  switch (type) {
    case PlannedActionType::Move: return "move";
    case PlannedActionType::Shoot: return "shoot";
    case PlannedActionType::Pass: return "pass";
    case PlannedActionType::Throw: return "throw";
    case PlannedActionType::Peek: return "peek";
    case PlannedActionType::None: break;
  }
  return "none";
}

std::optional<PlannedActionType> ParsePlanName(const std::string& name) {
  if (name == "move") return PlannedActionType::Move;
  if (name == "shoot") return PlannedActionType::Shoot;
  if (name == "pass") return PlannedActionType::Pass;
  if (name == "throw") return PlannedActionType::Throw;
  if (name == "peek") return PlannedActionType::Peek;
  if (name == "none") return PlannedActionType::None;
  return std::nullopt;
}

}  // namespace tactics::net
