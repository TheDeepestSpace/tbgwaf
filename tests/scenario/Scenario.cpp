#include <cmath>
#include "scenario/Scenario.h"

#include <algorithm>
#include <cstdio>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "game/Support.h"
#include "game/WorldChange.h"
#include "net/SceneSpec.h"
#include "game/ActionChain.h"
#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "gfx/AimGizmo.h"
#include "gfx/Ragdoll.h"
#include "RagdollBodyCheck.h"

namespace tactics::scenario {
namespace {

// Dead-figure marks (GameLogic::DeadMarks) track the ragdoll body, as in the
// app: every runner linking the scenario library gets the same locator.
[[maybe_unused]] const bool kRagdollBodyLocator = (gfx::InstallRagdollBodyLocator(), true);

constexpr float kPi = 3.14159265358979323846f;

std::string ToString(const glm::vec3& v) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "(%.3f, %.3f, %.3f)", v.x, v.y, v.z);
  return buf;
}

std::string ToString(Team team) { return team == Team::Blue ? "blue" : "red"; }

std::string ToString(const std::optional<Team>& team) {
  if (!team) return "none";
  return ToString(*team);
}

Team ParseTeam(const std::string& raw, const std::string& context) {
  if (raw == "blue") return Team::Blue;
  if (raw == "red") return Team::Red;
  throw std::runtime_error("unknown team '" + raw + "' in " + context);
}

glm::vec3 ParseVec3(const YAML::Node& node, const std::string& context) {
  if (!node || !node.IsSequence() || node.size() != 3) {
    throw std::runtime_error(context + " must be a 3-element [x, y, z] list");
  }
  return glm::vec3(node[0].as<float>(), node[1].as<float>(), node[2].as<float>());
}

glm::vec2 ParseVec2(const YAML::Node& node, const std::string& context) {
  if (!node || !node.IsSequence() || node.size() != 2) {
    throw std::runtime_error(context + " must be a 2-element [x, z] list");
  }
  return glm::vec2(node[0].as<float>(), node[1].as<float>());
}

ReactionAction ParseReaction(const std::string& name) {
  if (name == "do_nothing") return ReactionAction::DoNothing;
  if (name == "shoot") return ReactionAction::Shoot;
  if (name == "stop") return ReactionAction::Stop;
  if (name == "continue") return ReactionAction::Continue;
  if (name == "shoot_stop") return ReactionAction::ShootStop;
  if (name == "shoot_continue") return ReactionAction::ShootContinue;
  throw std::runtime_error("unknown playbook action '" + name + "'");
}

// playbook: {blue: {moving_seen: stop, stationary_unseen: shoot, ...}}
void ParsePlaybooks(const YAML::Node& root, SquadPlaybook (&out)[2]) {
  const YAML::Node node = root["playbook"];
  if (!node) return;
  for (const auto& teamEntry : node) {
    const Team team = ParseTeam(teamEntry.first.as<std::string>(), "playbook");
    SquadPlaybook& pb = out[static_cast<int>(team)];
    for (const auto& slot : teamEntry.second) {
      const std::string key = slot.first.as<std::string>();
      if (key == "ignore_idle") {
        pb.ignoreIdle = slot.second.as<bool>();
        continue;
      }
      if (key == "take_cover_on_fire") {
        pb.takeCoverOnFire = slot.second.as<bool>();
        continue;
      }
      const ReactionAction action = ParseReaction(slot.second.as<std::string>());
      if (key == "moving_seen") pb.At(true, true) = action;
      else if (key == "moving_unseen") pb.At(true, false) = action;
      else if (key == "stationary_seen") pb.At(false, true) = action;
      else if (key == "stationary_unseen") pb.At(false, false) = action;
      else throw std::runtime_error("unknown playbook slot '" + key + "'");
    }
  }
}

// Generic YAML -> JSON, so the scene description can be handed to
// net::SceneFromSpec (the same builder the server's control tap uses).
net::Json YamlToJson(const YAML::Node& node) {
  switch (node.Type()) {
    case YAML::NodeType::Sequence: {
      net::Json::Array items;
      for (const auto& child : node) items.push_back(YamlToJson(child));
      return net::Json(std::move(items));
    }
    case YAML::NodeType::Map: {
      net::Json::Object members;
      for (const auto& kv : node) members[kv.first.as<std::string>()] = YamlToJson(kv.second);
      return net::Json(std::move(members));
    }
    case YAML::NodeType::Scalar: {
      const std::string& text = node.Scalar();
      if (text == "true" || text == "false") return net::Json(text == "true");
      try {
        size_t used = 0;
        const double value = std::stod(text, &used);
        if (used == text.size()) return net::Json(value);
      } catch (const std::exception&) {
      }
      return net::Json(text);
    }
    default: return net::Json();
  }
}

net::Json ParseSceneSpec(const YAML::Node& root) {
  net::Json spec;
  if (root["map"]) spec.Set("map", YamlToJson(root["map"]));
  if (root["units"]) spec.Set("units", YamlToJson(root["units"]));
  if (root["flag"]) spec.Set("flag", YamlToJson(root["flag"]));
  if (root["round_limit"]) spec.Set("round_limit", YamlToJson(root["round_limit"]));
  return spec;
}

ScenarioAction ParseAction(const YAML::Node& node) {
  ScenarioAction action;
  const std::string kind = node["action"].as<std::string>();
  if (kind == "commit") {
    action.kind = ScenarioAction::Kind::Commit;
    return action;
  }

  if (kind == "new_game") {
    action.kind = ScenarioAction::Kind::NewGame;
    return action;
  }

  // Turn-timeline steps (issue #143): drive the replay like the HUD strip.
  if (kind == "timeline_seek") {
    action.kind = ScenarioAction::Kind::TimelineSeek;
    if (!node["tick"]) throw std::runtime_error("timeline_seek requires 'tick'");
    action.timelineTick = node["tick"].as<int>();
    return action;
  }
  if (kind == "timeline_play") {
    action.kind = ScenarioAction::Kind::TimelinePlay;
    if (node["seconds"]) action.playSeconds = node["seconds"].as<float>();
    if (node["speed"]) {
      action.playSpeed = node["speed"].as<float>();
      if (action.playSpeed != 1.0f && action.playSpeed != TimelinePlayback::kHalfReplaySpeed) {
        throw std::runtime_error("timeline_play speed must be 1 or 0.5");
      }
    }
    return action;
  }
  if (kind == "wait") {
    // Advances live game time (ghosts/shot lines fade on this clock).
    action.kind = ScenarioAction::Kind::Wait;
    if (!node["seconds"]) throw std::runtime_error("wait requires 'seconds'");
    action.playSeconds = node["seconds"].as<float>();
    return action;
  }
  if (kind == "timeline_pause") {
    action.kind = ScenarioAction::Kind::TimelinePause;
    return action;
  }
  if (kind == "camera") {  // PR #436 review: a mid-script camera move.
    action.kind = ScenarioAction::Kind::Camera;
    if (node["target"]) action.cameraTarget = ParseVec2(node["target"], "script[].target");
    if (node["zoom"]) action.cameraZoom = node["zoom"].as<float>();
    if (node["yaw_degrees"]) action.cameraYawDegrees = node["yaw_degrees"].as<float>();
    if (node["pitch_degrees"]) action.cameraPitchDegrees = node["pitch_degrees"].as<float>();
    if (node["team"]) {
      const std::string team = node["team"].as<std::string>();
      if (team == "blue") action.cameraTeam = Team::Blue;
      else if (team == "red") action.cameraTeam = Team::Red;
      else throw std::runtime_error("script 'camera' team must be blue or red");
    }
    if (!action.cameraTarget && !action.cameraZoom && !action.cameraYawDegrees &&
        !action.cameraPitchDegrees) {
      throw std::runtime_error(
          "script 'camera' requires one of target/zoom/yaw_degrees/pitch_degrees");
    }
    return action;
  }
  if (kind == "bomb") {  // Debug bomb (issue #350): place + detonate/arm.
    action.kind = ScenarioAction::Kind::Bomb;
    if (!node["position"]) throw std::runtime_error("bomb requires 'position'");
    action.destination = ParseVec3(node["position"], "script[].position");
    if (node["radius"]) action.bombRadius = node["radius"].as<float>();
    if (node["impulse"]) action.bombImpulse = node["impulse"].as<float>();
    if (node["at"]) action.bombAt = node["at"].as<float>();
    return action;
  }

  if (!node["actor"]) throw std::runtime_error("script action step requires 'actor'");
  action.actor = node["actor"].as<int>();
  action.then = node["then"] && node["then"].as<bool>();
  if (kind == "move") {
    action.kind = ScenarioAction::Kind::Move;
    if (node["ray_from"] || node["ray_dir"]) {
      if (node["destination"]) {
        throw std::runtime_error("script 'move' cannot mix 'destination' with 'ray_from'/'ray_dir'");
      }
      action.moveRayFrom = ParseVec3(node["ray_from"], "script[].ray_from");
      action.moveRayDir = ParseVec3(node["ray_dir"], "script[].ray_dir");
    } else {
      action.destination = ParseVec3(node["destination"], "script[].destination");
    }
    if (const YAML::Node waypoints = node["waypoints"]) {
      if (!waypoints.IsSequence()) {
        throw std::runtime_error("script[].waypoints must be a list of [x, y, z]");
      }
      for (const auto& wp : waypoints) {
        action.waypoints.push_back(ParseVec3(wp, "script[].waypoints[]"));
      }
    }
    if (node["final_facing_degrees"]) {
      action.finalFacingDegrees = node["final_facing_degrees"].as<float>();
    }
    if (node["final_pitch_degrees"]) {
      action.finalPitchDegrees = node["final_pitch_degrees"].as<float>();
    }
    if (node["aim_gizmo_drag_from"]) {
      action.aimGizmoDragFrom =
          ParseVec3(node["aim_gizmo_drag_from"], "script[].aim_gizmo_drag_from");
      if (!action.finalFacingDegrees || !action.finalPitchDegrees) {
        throw std::runtime_error(
            "script[].aim_gizmo_drag_from needs final_facing_degrees and final_pitch_degrees");
      }
    }
    action.expectUnreachable = node["expect_unreachable"] && node["expect_unreachable"].as<bool>();
    // Only meaningful with `then` (issue #399): the append itself is refused.
    action.expectNoop = node["expect_noop"] && node["expect_noop"].as<bool>();
  } else if (kind == "shoot" || kind == "aim") {
    action.kind = kind == "aim" ? ScenarioAction::Kind::Aim : ScenarioAction::Kind::Shoot;
    if (node["at"]) action.shootAt = ParseVec3(node["at"], "script[].at");
    if (node["aim_from"] || node["aim_dir"]) {
      action.aimRayFrom = ParseVec3(node["aim_from"], "script[].aim_from");
      action.aimRayDir = ParseVec3(node["aim_dir"], "script[].aim_dir");
    }
    if (node["target"]) action.target = node["target"].as<int>();
    const bool freeAim = action.shootAt || action.aimRayFrom;
    if (kind == "aim" && (action.target >= 0 || !freeAim)) {
      throw std::runtime_error("script 'aim' action requires 'at' or 'aim_from'/'aim_dir'");
    }
    if (kind == "shoot" && action.target < 0 && !freeAim &&
        !(node["confirm"] && node["confirm"].as<bool>())) {
      throw std::runtime_error(
          "script 'shoot' action requires 'target', 'at', 'aim_from'/'aim_dir', or 'confirm'");
    }
    if (action.target >= 0 && freeAim) {
      throw std::runtime_error("script 'shoot' cannot mix 'target' with a free-aim point/ray");
    }
    if (node["shots"]) action.shots = node["shots"].as<int>();
    action.expectNoop = node["expect_noop"] && node["expect_noop"].as<bool>();
  } else if (kind == "peek") {
    action.kind = ScenarioAction::Kind::Peek;
    if (!node["side"]) throw std::runtime_error("script 'peek' requires 'side' (left|right|over)");
    const std::string side = node["side"].as<std::string>();
    if (side == "left") action.peekSide = 0;
    else if (side == "right") action.peekSide = 1;
    else if (side == "over") action.peekSide = kPeekOver;
    else throw std::runtime_error("script 'peek' side must be left, right or over");
    action.expectNoop = node["expect_noop"] && node["expect_noop"].as<bool>();
  } else if (kind == "begin_move") {
    action.kind = ScenarioAction::Kind::BeginMove;
  } else if (kind == "throw" || kind == "aim_throw") {
    action.kind = ScenarioAction::Kind::Throw;
    action.throwAimOnly = kind == "aim_throw";
    if (!node["at"]) throw std::runtime_error("script 'throw' action requires 'at'");
    action.shootAt = ParseVec3(node["at"], "script[].at");
    if (node["fuse"]) action.throwFuse = node["fuse"].as<float>();
    action.expectNoop = node["expect_noop"] && node["expect_noop"].as<bool>();
  } else if (kind == "pass") {
    action.kind = ScenarioAction::Kind::Pass;
    action.expectNoop = node["expect_noop"] && node["expect_noop"].as<bool>();
  } else if (kind == "cancel") {
    action.kind = ScenarioAction::Kind::Cancel;
  } else if (kind == "focus") {
    action.kind = ScenarioAction::Kind::Focus;
  } else {
    throw std::runtime_error(
        "unknown script action '" + kind +
        "' (expected move/begin_move/shoot/aim/pass/throw/aim_throw/peek/cancel/focus/commit/new_game/"
        "timeline_seek/timeline_play/timeline_pause/wait/bomb/camera)");
  }
  return action;
}

ScenarioAssertion ParseAssertion(const YAML::Node& node) {
  ScenarioAssertion assertion;
  if (node["unit"]) assertion.unit = node["unit"].as<int>();
  if (node["alive"]) assertion.alive = node["alive"].as<bool>();
  if (node["grenades"]) assertion.grenades = node["grenades"].as<int>();
  if (node["grenades_in_flight"]) assertion.grenadesInFlight = node["grenades_in_flight"].as<int>();
  if (node["position"]) assertion.position = ParseVec3(node["position"], "assert.position");
  if (node["facing_degrees"]) assertion.facingDegrees = node["facing_degrees"].as<float>();
  if (node["cover_pose"]) {
    assertion.coverPose = node["cover_pose"].as<std::string>();
    if (*assertion.coverPose != "none" && *assertion.coverPose != "stand" &&
        *assertion.coverPose != "crouch" && *assertion.coverPose != "attack") {
      throw std::runtime_error("assert.cover_pose must be none, stand, crouch or attack");
    }
  }
  if (node["planned"]) assertion.planned = node["planned"].as<bool>();
  if (node["plan_legs"]) {
    if (!node["plan_legs"].IsSequence()) throw std::runtime_error("assert.plan_legs must be a list");
    assertion.planLegs.emplace();
    for (const auto& leg : node["plan_legs"]) {
      assertion.planLegs->push_back(ParseVec3(leg, "assert.plan_legs"));
    }
  }
  if (node["plan_through_gap"]) {
    const YAML::Node gap = node["plan_through_gap"];
    if (!gap.IsSequence() || gap.size() != 2) {
      throw std::runtime_error("assert.plan_through_gap must be [[x0, z0], [x1, z1]]");
    }
    assertion.planThroughGap.emplace(ParseVec2(gap[0], "assert.plan_through_gap"),
                                     ParseVec2(gap[1], "assert.plan_through_gap"));
  }
  if (node["tolerance"]) assertion.tolerance = node["tolerance"].as<float>();
  if (node["visible_to"]) {
    assertion.visibleToTeam = ParseTeam(node["visible_to"].as<std::string>(), "assert.visible_to");
  }
  if (node["visible"]) assertion.visible = node["visible"].as<bool>();
  if (node["remembered_by"]) {
    assertion.rememberedByTeam = ParseTeam(node["remembered_by"].as<std::string>(), "assert.remembered_by");
  }
  if (node["remembered"]) assertion.remembered = node["remembered"].as<bool>();
  if (node["warning_for"]) {
    assertion.warningForTeam = ParseTeam(node["warning_for"].as<std::string>(), "assert.warning_for");
  }
  if (node["warning"]) assertion.warning = node["warning"].as<bool>();
  if (node["dead_mark_for"]) {
    assertion.deadMarkForTeam =
        ParseTeam(node["dead_mark_for"].as<std::string>(), "assert.dead_mark_for");
  }
  if (node["dead_mark"]) assertion.deadMark = node["dead_mark"].as<bool>();
  if (node["dead_mark_at"]) {
    assertion.deadMarkAt = ParseVec3(node["dead_mark_at"], "assert.dead_mark_at");
    if (!assertion.deadMark) assertion.deadMark = true;
  }
  if (node["grenade_marker_for"]) {
    assertion.grenadeMarkerForTeam =
        ParseTeam(node["grenade_marker_for"].as<std::string>(), "assert.grenade_marker_for");
  }
  if (node["grenade_marker"]) assertion.grenadeMarker = node["grenade_marker"].as<bool>();
  if (node["grenade_warning"]) assertion.grenadeWarning = node["grenade_warning"].as<bool>();
  if (node["ghost_alpha"]) assertion.ghostAlpha = node["ghost_alpha"].as<float>();
  if (node["round"]) assertion.round = node["round"].as<int>();
  if (node["timeline_ticks"]) assertion.timelineTicks = node["timeline_ticks"].as<int>();
  if (node["flag_carrier"]) assertion.flagCarrier = node["flag_carrier"].as<int>();
  if (node["flag_state"]) {
    assertion.flagState = node["flag_state"].as<std::string>();
    if (*assertion.flagState != "rest" && *assertion.flagState != "carried" &&
        *assertion.flagState != "dropped") {
      throw std::runtime_error("assert.flag_state must be rest, carried or dropped");
    }
  }
  if (node["flag_position"]) {
    const YAML::Node pos = node["flag_position"];
    if (pos.IsSequence() && pos.size() == 2) {
      const glm::vec2 xz = ParseVec2(pos, "assert.flag_position");
      assertion.flagPosition = glm::vec3(xz.x, 0.0f, xz.y);
    } else {
      assertion.flagPosition = ParseVec3(pos, "assert.flag_position");
    }
  }
  if (node["flag_visible_to"]) {
    assertion.flagVisibleTo =
        ParseTeam(node["flag_visible_to"].as<std::string>(), "assert.flag_visible_to");
  }
  if (node["chain_actions"]) assertion.chainActions = node["chain_actions"].as<int>();
  if (node["carry_seconds"]) assertion.carrySeconds = node["carry_seconds"].as<float>();
  if (node["budget_used"]) assertion.budgetUsed = node["budget_used"].as<float>();
  if (node["move_range"]) assertion.moveRange = node["move_range"].as<float>();
  if (node["carry_type"]) {
    assertion.carryType = node["carry_type"].as<std::string>();
    if (*assertion.carryType != "move" && *assertion.carryType != "peek" &&
        *assertion.carryType != "shoot" && *assertion.carryType != "none") {
      throw std::runtime_error("assert.carry_type must be none, move, peek or shoot");
    }
  }
  if (node["peeking"]) assertion.peeking = node["peeking"].as<bool>();
  if (node["needs_plan"]) assertion.needsPlan = node["needs_plan"].as<bool>();
  if (node["can_commit"]) assertion.canCommit = node["can_commit"].as<bool>();
  if (node["no_orphan_openings"]) assertion.noOrphanOpenings = node["no_orphan_openings"].as<bool>();
  if (node["solid_at"]) assertion.solidAt = ParseVec3(node["solid_at"], "assert.solid_at");
  if (node["solid"]) assertion.solid = node["solid"].as<bool>();
  if (assertion.solidAt.has_value() != assertion.solid.has_value()) {
    throw std::runtime_error("assert 'solid_at' and 'solid' must be set together");
  }
  if (node["debris_inside_circle"]) {
    assertion.debrisInsideCircle = node["debris_inside_circle"].as<bool>();
    if (!assertion.debrisInsideCircle) {
      throw std::runtime_error("assert.debris_inside_circle only takes 'true'");
    }
  }
  if (node["ragdoll_clear_of_rails"]) {
    assertion.ragdollClearOfRails = node["ragdoll_clear_of_rails"].as<bool>();
    if (!assertion.ragdollClearOfRails) {
      throw std::runtime_error("assert.ragdoll_clear_of_rails only takes 'true'");
    }
    if (!assertion.unit) throw std::runtime_error("assert.ragdoll_clear_of_rails needs 'unit'");
  }
  if (node["no_floating"]) {
    assertion.noFloating = node["no_floating"].as<bool>();
    if (!assertion.noFloating) {
      throw std::runtime_error("assert.no_floating only takes 'true'");
    }
  }
  if (node["winner"]) {
    assertion.checkWinner = true;
    const std::string raw = node["winner"].as<std::string>();
    assertion.expectedWinner = raw == "none" ? std::optional<Team>() : ParseTeam(raw, "assert.winner");
  }

  if ((assertion.alive || assertion.grenades || assertion.position || assertion.facingDegrees ||
       assertion.coverPose || assertion.planned || assertion.planLegs || assertion.planThroughGap ||
       assertion.visible ||
       assertion.remembered || assertion.ghostAlpha || assertion.warning ||
       assertion.deadMark || assertion.grenadeMarker || assertion.chainActions ||
       assertion.carrySeconds || assertion.budgetUsed || assertion.moveRange ||
       assertion.carryType || assertion.peeking || assertion.needsPlan) &&
      !assertion.unit) {
    throw std::runtime_error(
        "assert checking alive/grenades/position/facing_degrees/cover_pose/planned/plan_legs/plan_through_gap/visible/remembered/ghost_alpha requires 'unit'");
  }
  if ((assertion.remembered || assertion.ghostAlpha) && !assertion.rememberedByTeam) {
    throw std::runtime_error("assert 'remembered'/'ghost_alpha' require 'remembered_by'");
  }
  if (assertion.warning.has_value() != assertion.warningForTeam.has_value()) {
    throw std::runtime_error("assert 'warning' and 'warning_for' must be set together");
  }
  if (assertion.deadMark.has_value() != assertion.deadMarkForTeam.has_value()) {
    throw std::runtime_error("assert 'dead_mark'/'dead_mark_at' and 'dead_mark_for' must be set together");
  }
  if (assertion.deadMarkAt && !*assertion.deadMark) {
    throw std::runtime_error("assert 'dead_mark_at' contradicts 'dead_mark: false'");
  }
  if (assertion.grenadeMarker.has_value() != assertion.grenadeMarkerForTeam.has_value()) {
    throw std::runtime_error("assert 'grenade_marker' and 'grenade_marker_for' must be set together");
  }
  if (assertion.grenadeWarning && !assertion.grenadeMarker) {
    throw std::runtime_error("assert 'grenade_warning' requires 'grenade_marker'");
  }
  if (assertion.visible.has_value() != assertion.visibleToTeam.has_value()) {
    throw std::runtime_error("assert 'visible' and 'visible_to' must be set together");
  }
  return assertion;
}

// `aim_gizmo_drag_from` (issue #584): grab the aim gizmo's handle and drag it
// to the step's final facing/pitch in small cursor moves, each a ray from the
// eye through where the handle should go, mapped by gfx::AimGizmoDrag and
// applied through the game's setters -- main.cpp's drag path. Returns an
// error message, empty on success.
std::string DragAimGizmo(GameLogic& game, const ScenarioAction& action, Team team) {
  constexpr float kDegToRad = 3.14159265f / 180.0f;
  const Unit* unit = game.FindUnit(action.actor);
  if (!unit || unit->plan.movePath.empty()) return "aim_gizmo_drag_from: no planned move";
  const glm::vec3 dest = unit->plan.movePath.back();
  float normalYaw = 0.0f;
  if (!ClassifyAttackPosition(game.SightObstacles(), dest, &normalYaw)) {
    return "aim_gizmo_drag_from: the move does not end at an attack position (no aim gizmo)";
  }
  const glm::vec3 center = gfx::AimGizmoCenter(dest, normalYaw);
  const glm::vec3 eye = *action.aimGizmoDragFrom;
  const auto handleAim = [&] {
    const Unit* u = game.FindUnit(action.actor);
    return glm::vec2(ClampAttackFacing(u->plan.endFacingYaw, normalYaw),
                     ClampAttackPitch(u->plan.endFacingPitch));
  };
  const glm::vec2 start = handleAim();
  const glm::vec2 goal(ClampAttackFacing(*action.finalFacingDegrees * kDegToRad, normalYaw),
                       ClampAttackPitch(*action.finalPitchDegrees * kDegToRad));
  // main.cpp's grab test: the cursor ray must pass through the handle.
  const glm::vec3 grab = gfx::AimGizmoHandle(center, start.x, start.y);
  if (gfx::RayPointDistance(eye, grab - eye, grab) > gfx::kAimGizmoGrabRadius) {
    return "aim_gizmo_drag_from: could not grab the gizmo handle";
  }
  constexpr int kSteps = 24;
  const float goalOffset = std::remainder(goal.x - start.x, 6.28318530718f);
  for (int i = 1; i <= kSteps; ++i) {
    const float t = static_cast<float>(i) / kSteps;
    const glm::vec3 cursor =
        gfx::AimGizmoHandle(center, start.x + goalOffset * t, start.y + (goal.y - start.y) * t);
    const glm::vec2 current = handleAim();
    float yaw = 0.0f, pitch = 0.0f;
    if (!gfx::AimGizmoDrag(eye, cursor - eye, center, normalYaw, &yaw, &pitch, &current)) {
      return "aim_gizmo_drag_from: the gizmo is behind the drag eye";
    }
    game.SetPlannedMoveFacing(action.actor, yaw, team);
    game.SetPlannedMovePitch(action.actor, pitch, team);
  }
  const glm::vec2 end = handleAim();
  if (std::fabs(std::remainder(end.x - goal.x, 6.28318530718f)) > 0.5f * kDegToRad ||
      std::fabs(end.y - goal.y) > 0.5f * kDegToRad) {
    char buf[200];
    std::snprintf(buf, sizeof(buf),
                  "aim_gizmo_drag_from: drag ended at facing %.1f / pitch %.1f degrees, "
                  "expected %.1f / %.1f (the handle did not follow the cursor)",
                  end.x / kDegToRad, end.y / kDegToRad, goal.x / kDegToRad, goal.y / kDegToRad);
    return buf;
  }
  return "";
}

bool ExecuteActionImpl(GameLogic& game, const Scene& scene, const ScenarioAction& action,
                    int stepIndex, const PlaybackHooks& hooks, TurnTimeline& timeline,
                    TimelinePlayback& playback, ScenarioResult* result) {
  auto Fail = [&](const std::string& msg) {
    result->failures.push_back("step " + std::to_string(stepIndex) + " (actor " +
                                std::to_string(action.actor) + "): " + msg);
    return false;
  };

  // Reports where the equivalent mouse click would land (a figure's head, to
  // match the HUD's anchor point) before driving the state.
  auto NotifyClick = [&](Team team, const glm::vec3& worldPoint) {
    if (hooks.onClick) hooks.onClick(game, team, worldPoint);
  };
  auto ClickUnitAt = [&](int id, Team team) {
    if (const Unit* unit = game.FindUnit(id)) {
      NotifyClick(team, unit->position + glm::vec3(0.0f, 1.9f, 0.0f));
    }
    game.ClickUnit(id, team);
  };
  // Reports the HUD action-menu button the equivalent real player would
  // press, while the pre-press state (menu included) is still showing.
  auto NotifyMenuClick = [&](Team team, const char* button) {
    if (hooks.onMenuClick) hooks.onMenuClick(game, team, button);
  };

  if (action.kind == ScenarioAction::Kind::Commit) {
    if (!game.CanCommitRound()) {
      return Fail("cannot commit: not every living figure (on both teams) has a plan yet");
    }
    // Either pane has the button; show the press in Blue's.
    NotifyMenuClick(Team::Blue, "Commit Round");
    game.CommitRound();
    if (hooks.tickSeconds > 0.0f) {
      // Visual mode: advance in fixed ticks and let the observer capture
      // each in-between frame of the round's execution. Bounded so a stuck
      // animation fails the scenario instead of hanging the runner.
      constexpr int kMaxMoveTicks = 20000;
      int ticks = 0;
      while (game.Mode() == InputMode::Executing && ++ticks <= kMaxMoveTicks) {
        game.Update(hooks.tickSeconds);
        game.UpdateSightingMemory(hooks.tickSeconds);
        timeline.Observe(game, hooks.tickSeconds);
        if (hooks.onExecutedTick) hooks.onExecutedTick(game);
        if (hooks.onFrame) hooks.onFrame(game);
      }
      // Shots resolve at commit, so the fall may outlive (or entirely
      // precede) the round's execution; keep ticking until it lands.
      while (game.HasActiveKnockdown() && ++ticks <= kMaxMoveTicks) {
        game.Update(hooks.tickSeconds);
        game.UpdateSightingMemory(hooks.tickSeconds);
        timeline.Observe(game, hooks.tickSeconds);
        if (hooks.onFrame) hooks.onFrame(game);
      }
      if (game.Mode() == InputMode::Executing) {
        return Fail("round execution did not complete within " +
                    std::to_string(kMaxMoveTicks) + " ticks");
      }
    } else {
      // Fast-forward the executing round. Step coarsely (not one giant tick)
      // so sighting memory still samples the figures along the way (and the
      // turn timeline records replayable frames at the same granularity).
      constexpr float kFastStepSeconds = constants::kSimStepSeconds;
      constexpr int kMaxFastSteps = 20000;
      for (int i = 0; game.Mode() == InputMode::Executing && i < kMaxFastSteps; ++i) {
        game.Update(kFastStepSeconds);
        game.UpdateSightingMemory(kFastStepSeconds);
        timeline.Observe(game, kFastStepSeconds);
        if (hooks.onExecutedTick) hooks.onExecutedTick(game);
      }
      game.Update(1.0e6f);  // Settle anything still pending (e.g. knockdowns).
      game.UpdateSightingMemory(0.0f);
    }
    // Catch the round-end (or game-over) transition the loops stopped on,
    // the same way the app's frame loop observes it after Update().
    timeline.Observe(game, 0.0f);
    return true;
  }

  if (action.kind == ScenarioAction::Kind::NewGame) {
    // Same call the UI's new-game paths make (playbooks survive it). The
    // timeline restarts with the match, as in main.cpp (issue #143).
    NotifyMenuClick(Team::Blue, "New Match");
    game.Reset(scene);
    game.UpdateSightingMemory(0.0f);
    timeline.Reset(game);
    playback.Reset();
    return true;
  }

  if (action.kind == ScenarioAction::Kind::TimelineSeek) {
    if (!playback.SeekTick(timeline, game, action.timelineTick)) {
      return Fail("timeline_seek tick " + std::to_string(action.timelineTick) +
                  " is out of range (timeline has " + std::to_string(timeline.Ticks().size()) +
                  " ticks)");
    }
    return true;
  }

  if (action.kind == ScenarioAction::Kind::TimelinePlay) {
    playback.Play(timeline, game);
    if (!playback.Active()) return Fail("timeline_play: nothing recorded to play");
    // Optional speed sets the (persistent) half-speed toggle; omitted keeps it.
    if (action.playSpeed) playback.SetHalfSpeed(*action.playSpeed < 1.0f);
    // Advance the replay the way the app's frame loop would, emitting
    // frames so video mode captures the replay in motion.
    const float step = hooks.tickSeconds > 0.0f ? hooks.tickSeconds : 0.05f;
    for (float elapsed = 0.0f; elapsed < action.playSeconds; elapsed += step) {
      playback.Update(timeline, step);
      if (hooks.onFrame) hooks.onFrame(playback.Active() ? playback.Game() : game);
    }
    return true;
  }

  if (action.kind == ScenarioAction::Kind::Wait) {
    const float step = hooks.tickSeconds > 0.0f ? hooks.tickSeconds : 0.05f;
    for (float elapsed = 0.0f; elapsed < action.playSeconds - 1e-4f; elapsed += step) {
      game.Update(step);
      game.UpdateSightingMemory(step);
      timeline.Observe(game, step);
      if (hooks.onFrame) hooks.onFrame(game);
    }
    return true;
  }

  if (action.kind == ScenarioAction::Kind::Camera) {
    // A rendering concern only: observers move their view, the state stays.
    if (hooks.onCamera) hooks.onCamera(game, action);
    return true;
  }

  if (action.kind == ScenarioAction::Kind::TimelinePause) {
    playback.SetPlaying(false);
    return true;
  }

  if (action.kind == ScenarioAction::Kind::Cancel) {
    game.CancelAction();
    return true;
  }

  if (action.kind == ScenarioAction::Kind::Bomb) {
    game.DebugPlaceBomb(action.destination, action.bombRadius, action.bombImpulse);
    if (action.bombAt) {
      if (!game.DebugArmBomb(*action.bombAt)) return Fail("bomb could not be armed");
      return true;
    }
    if (!game.DebugDetonateBomb()) {
      return Fail("bomb detonation changed nothing (nothing destructible in range)");
    }
    return true;
  }

  // Move/Shoot/Pass only ever record a plan on the acting figure. Both
  // teams plan concurrently, so scripts may freely interleave actors from
  // either side before a single round commit; each click is tagged with the
  // actor's own team, the same as a click landing in that player's pane.
  const Unit* actorUnit = game.FindUnit(action.actor);
  if (!actorUnit || !actorUnit->alive) {
    return Fail("is dead or does not exist");
  }
  const Team actorTeam = actorUnit->team;

  // A shoot/aim step may continue an earlier `aim` step's unfinished
  // placement: the actor is then already selected and mid-aim, so no fresh
  // selection click happens (the real player is still in the same flow).
  const bool continuingAim =
      (((action.kind == ScenarioAction::Kind::Shoot || action.kind == ScenarioAction::Kind::Aim) &&
        game.Mode() == InputMode::AwaitingShootTarget) ||
       (action.kind == ScenarioAction::Kind::Throw &&
        game.Mode() == InputMode::AwaitingThrowTarget)) &&
      game.SelectedUnitId() == action.actor;
  if (!continuingAim) {
    ClickUnitAt(action.actor, actorTeam);
    if (game.SelectedUnitId() != action.actor || game.Mode() != InputMode::ActionMenu) {
      return Fail("could not be selected (already game over?)");
    }
  }
  // Issue #399: "Then..." appends the step's action to the figure's chain.
  const size_t prefixBefore = game.FindUnit(action.actor)->planPrefix.size();
  if (action.then && !continuingAim) {
    NotifyMenuClick(actorTeam, "Then...");
    game.ChooseThen();
    if (!game.AppendPending()) {
      if (action.expectNoop) {
        NotifyMenuClick(actorTeam, "Cancel");
        game.CancelAction();
        return true;
      }
      return Fail("'Then...' was refused (nothing planned to append to, or the chain already "
                  "fills the 5 s budget)");
    }
  }

  switch (action.kind) {
    case ScenarioAction::Kind::Move: {
      NotifyMenuClick(actorTeam, "Move");
      game.ChooseMove();
      if (hooks.onMoveFrontier) {
        for (int i = 0; i < std::max(1, hooks.holdFramesAfterAction); ++i) {
          hooks.onMoveFrontier(game, actorTeam);
          if (hooks.tickSeconds > 0.0f) {
            // Planning time passes while the frontier is up, as in the app's
            // frame loop (main.cpp ticks Update/sighting/timeline every frame).
            game.Update(hooks.tickSeconds);
            game.UpdateSightingMemory(hooks.tickSeconds);
            timeline.Observe(game, hooks.tickSeconds);
          }
        }
      }
      for (const glm::vec3& waypoint : action.waypoints) {
        NotifyClick(actorTeam, waypoint);
        game.ClickGround(waypoint, actorTeam);
        if (glm::distance(game.MoveChainEnd(), waypoint) > 0.01f) {
          return Fail("waypoint " + ToString(waypoint) + " was rejected (no path, or beyond one round's reach of the previous leg)");
        }
      }
      glm::vec3 destination = action.destination;
      if (action.moveRayFrom) {
        // The camera-ray form of the destination click: resolve through the
        // same frontier-aware pick the interactive hover/click uses.
        const std::optional<glm::vec3> resolved =
            game.ResolveMoveRay(*action.moveRayFrom, *action.moveRayDir);
        if (!resolved) {
          if (action.expectUnreachable) {
            NotifyMenuClick(actorTeam, "Cancel");
            game.CancelAction();
            game.CancelAction();
            return true;
          }
          return Fail("move ray from " + ToString(*action.moveRayFrom) +
                      " hit no walkable surface");
        }
        destination = *resolved;
      }
      NotifyClick(actorTeam, destination);
      game.ClickGround(destination, actorTeam);
      if (action.expectUnreachable) {
        // Walk and zipline plans alike must have been rejected: nothing planned.
        const bool nothing =
            action.then ? game.FindUnit(action.actor)->planPrefix.size() == prefixBefore
                        : game.FindUnit(action.actor)->plan.type == PlannedActionType::None;
        if (game.Mode() != InputMode::AwaitingMoveDestination || !nothing) {
          return Fail("destination " + ToString(destination) +
                      " was expected to be unreachable, but a move was planned");
        }
        NotifyMenuClick(actorTeam, "Cancel");
        game.CancelAction();  // Back to the action menu, like a real player.
        game.CancelAction();  // ...and deselect.
        return true;
      }
      NotifyMenuClick(actorTeam, "Done");
      game.FinishMovePlan();
      if (game.Mode() != InputMode::AwaitingSelection) {
        return Fail("has no path to destination " + ToString(destination) +
                    " (unreachable, or beyond the mover's round move budget)");
      }
      if (action.finalFacingDegrees && !action.aimGizmoDragFrom) {
        const float yaw = *action.finalFacingDegrees * 3.14159265f / 180.0f;
        // The player aims the ghost by dragging from the destination toward
        // the facing direction (main.cpp); show that drag end as a click.
        NotifyClick(actorTeam, action.destination +
                                   3.0f * glm::vec3(std::cos(yaw), 0.0f, std::sin(yaw)));
        game.SetPlannedMoveFacing(action.actor, yaw, actorTeam);
      }
      if (action.then && game.FindUnit(action.actor)->planPrefix.size() == prefixBefore) {
        return Fail("the appended move was not added to the chain");
      }
      if (action.aimGizmoDragFrom) {
        const std::string error = DragAimGizmo(game, action, actorTeam);
        if (!error.empty()) return Fail(error);
      } else if (action.finalPitchDegrees) {
        // The player drags the aim gizmo's intersection handle (main.cpp);
        // the game clamps to the attack arc and forces level elsewhere.
        game.SetPlannedMovePitch(action.actor,
                                 *action.finalPitchDegrees * 3.14159265f / 180.0f, actorTeam);
      }
      return true;
    }
    case ScenarioAction::Kind::BeginMove: {
      // Issue #136: open move planning and stop, so the post-action capture
      // (and any following assertions) see the movement frontier up.
      NotifyMenuClick(actorTeam, "Move");
      game.ChooseMove();
      if (game.Mode() != InputMode::AwaitingMoveDestination) {
        return Fail("could not open move planning (begin_move)");
      }
      if (hooks.onMoveFrontier) {
        for (int i = 0; i < std::max(1, hooks.holdFramesAfterAction); ++i) {
          hooks.onMoveFrontier(game, actorTeam);
          if (hooks.tickSeconds > 0.0f) {
            game.Update(hooks.tickSeconds);
            game.UpdateSightingMemory(hooks.tickSeconds);
            timeline.Observe(game, hooks.tickSeconds);
          }
        }
      }
      return true;
    }
    case ScenarioAction::Kind::Shoot:
    case ScenarioAction::Kind::Aim: {
      if (!continuingAim) {
        NotifyMenuClick(actorTeam, "Shoot");
        game.ChooseShoot();
      }
      // Burst size (issue #138): the step's `shots` is the level the player
      // dragged the shot bar to before picking the target; the same clamped
      // setter the bar uses.
      if (action.shots) game.SetPlannedShotCount(*action.shots, actorTeam);

      // Locked-on figure target: the pre-#129 flow, unchanged.
      if (action.target >= 0) {
        ClickUnitAt(action.target, actorTeam);
        const bool planned = game.Mode() != InputMode::AwaitingShootTarget;
        if (action.expectNoop && planned) {
          return Fail("shot at " + std::to_string(action.target) +
                      " was expected to be a gated no-op, but it was planned");
        }
        if (!action.expectNoop && !planned) {
          return Fail("shot at " + std::to_string(action.target) +
                      " could not be planned (invalid target, or outside the shooter's team FOV?)");
        }
        if (action.expectNoop) {
          NotifyMenuClick(actorTeam, "Cancel");
          game.CancelAction();  // Return to ActionMenu, mirroring a real player.
        }
        return true;
      }

      // Free-aim: place the "+" marker, either from the already-resolved
      // world point (`at`) or by running a camera-style ray through the same
      // ResolveAimRay the interactive click uses.
      if (action.aimRayFrom) {
        const tactics::GameLogic::AimRayResult aim =
            game.ResolveAimRay(*action.aimRayFrom, *action.aimRayDir);
        if (aim.kind == tactics::GameLogic::AimRayResult::Kind::Unit) {
          // Unit under the cursor beats the surface behind it. Like the
          // interactive click (issue #140), this stages the lock-on -- the
          // shot-level bar stays up -- and Fire commits it.
          game.ClickAimRay(*action.aimRayFrom, *action.aimRayDir, actorTeam);
          if (!game.GetLockPreview()) {
            return Fail("aim ray over unit " + std::to_string(aim.unitId) +
                        " did not stage a lock-on");
          }
          if (action.kind == ScenarioAction::Kind::Aim) {
            return true;  // Staged only; a later step confirms or cancels.
          }
          NotifyMenuClick(actorTeam, "Fire");
          game.ConfirmAim(actorTeam);
          if (game.Mode() != InputMode::AwaitingSelection) {
            return Fail("staged lock-on onto unit " + std::to_string(aim.unitId) +
                        " could not be confirmed");
          }
          return true;
        }
        if (aim.kind == tactics::GameLogic::AimRayResult::Kind::Surface) {
          NotifyClick(actorTeam, aim.point);
          game.PlaceAimPoint(aim.point, actorTeam);
        }
      } else if (action.shootAt) {
        NotifyClick(actorTeam, *action.shootAt);
        game.PlaceAimPoint(*action.shootAt, actorTeam);
      }
      if (!game.GetAimPreview() && !game.GetLockPreview()) {
        return Fail("free-aim point could not be placed (actor not aiming?)");
      }
      if (action.kind == ScenarioAction::Kind::Aim) {
        return true;  // Tap-to-place only; a later step confirms or cancels.
      }
      NotifyMenuClick(actorTeam, "Fire");
      game.ConfirmAim(actorTeam);
      if (game.Mode() != InputMode::AwaitingSelection) {
        return Fail("free-aim shot could not be confirmed");
      }
      return true;
    }
    case ScenarioAction::Kind::Throw: {
      if (!continuingAim) {
        NotifyMenuClick(actorTeam, "Throw");
        game.ChooseThrow();
      }
      if (game.Mode() == InputMode::AwaitingThrowTarget) {
        NotifyClick(actorTeam, *action.shootAt);
        game.PlaceThrowPoint(*action.shootAt, actorTeam);
        if (action.throwFuse) game.SetThrowFuse(*action.throwFuse, actorTeam);
        if (action.throwAimOnly) {
          // Mid-aim on purpose (issue #513): mark placed, not confirmed.
          if (!game.GetAimPreview()) return Fail("throw aim could not be placed (no grenades?)");
          return true;
        }
        if (game.GetAimPreview()) {
          NotifyMenuClick(actorTeam, "Throw");
          game.ConfirmThrow(actorTeam);
        }
      }
      const bool planned = game.Mode() == InputMode::AwaitingSelection;
      if (action.expectNoop) {
        if (planned) return Fail("throw was expected to be rejected, but it was planned");
        NotifyMenuClick(actorTeam, "Cancel");
        while (game.Mode() != InputMode::AwaitingSelection) game.CancelAction();
        return true;
      }
      if (!planned) return Fail("throw could not be planned (no grenades?)");
      return true;
    }
    case ScenarioAction::Kind::Pass:
      NotifyMenuClick(actorTeam, "Pass");
      game.ChoosePass();
      return true;
    case ScenarioAction::Kind::Peek: {
      NotifyMenuClick(actorTeam, action.peekSide == kPeekOver ? "Peek over"
                                               : action.peekSide == 0 ? "Peek L" : "Peek R");
      game.ChoosePeek(action.peekSide);
      const tactics::Unit* actor = game.FindUnit(action.actor);
      const bool planned = actor && actor->plan.type == PlannedActionType::Peek &&
                           game.Mode() == InputMode::AwaitingSelection;
      if (action.expectNoop) {
        if (planned) {
          return Fail("peek was expected to be refused, but it was planned");
        }
        NotifyMenuClick(actorTeam, "Cancel");
        game.CancelAction();  // Deselect, mirroring a real player backing out.
        return true;
      }
      if (!planned) {
        return Fail("peek could not be planned (not a cover tile with that corner open, nor low "
                    "cover for over)");
      }
      return true;
    }
    case ScenarioAction::Kind::Focus:
      // Double-click: the first click's selection already happened above;
      // the camera easing is a rendering concern, so only observers act.
      if (hooks.onFocus) hooks.onFocus(game, action.actor, actorTeam);
      return true;
    case ScenarioAction::Kind::Cancel:
    case ScenarioAction::Kind::Commit:
    case ScenarioAction::Kind::NewGame:
    case ScenarioAction::Kind::TimelineSeek:
    case ScenarioAction::Kind::TimelinePlay:
    case ScenarioAction::Kind::TimelinePause:
    case ScenarioAction::Kind::Wait:
    case ScenarioAction::Kind::Camera:
      break;  // Handled above.
  }
  return true;
}

void CheckAssertionImpl(const GameLogic& game, const ScenarioAssertion& a, int stepIndex,
                     const TurnTimeline* timeline, ScenarioResult* result) {
  auto Fail = [&](const std::string& msg) {
    result->failures.push_back("step " + std::to_string(stepIndex) + " (assert): " + msg);
  };

  if (a.unit) {
    const Unit* unit = game.FindUnit(*a.unit);
    if (!unit) {
      Fail("references unknown unit " + std::to_string(*a.unit));
    } else {
      if (a.alive && unit->alive != *a.alive) {
        Fail("unit " + std::to_string(*a.unit) + " expected alive=" +
             (*a.alive ? "true" : "false") + " but was " + (unit->alive ? "true" : "false"));
      }
      if (a.ragdollClearOfRails) {
        if (unit->alive || !gfx::RagdollActive(*unit)) {
          Fail("unit " + std::to_string(*a.unit) + " 'ragdoll_clear_of_rails': not a fallen ragdoll");
        } else {
          // Same colliders as SceneRenderer::RenderPane sets each frame.
          const Scene& scene = game.GetScene();
          gfx::SetRagdollObstacles(scene.obstacles);
          gfx::SetRagdollRails(scene.massing);
          gfx::SetRagdollGround(scene.walkSurfaces, scene.ground);
          std::vector<gfx::RagdollFigureCollider> figures;
          for (const Unit& u : scene.units) {
            if (u.alive) figures.push_back({u.position, 0.30f, 1.75f});
          }
          gfx::SetRagdollFigures(figures);
          const ragdoll_check::Penetration p =
              ragdoll_check::DeepestBodyPenetration(*unit, ragdoll_check::Rails(scene.massing));
          if (p.depth > a.tolerance) {
            Fail("unit " + std::to_string(*a.unit) + " 'ragdoll_clear_of_rails': body is " +
                 std::to_string(p.depth) + " deep inside a rail at " + ToString(p.at) +
                 " in fall frame " + std::to_string(p.step));
          }
        }
      }
      if (a.grenades && unit->grenades != *a.grenades) {
        Fail("unit " + std::to_string(*a.unit) + " expected grenades=" +
             std::to_string(*a.grenades) + " but has " + std::to_string(unit->grenades));
      }
      if (a.position) {
        const float dist = glm::distance(unit->position, *a.position);
        if (dist > a.tolerance) {
          Fail("unit " + std::to_string(*a.unit) + " expected position near " +
               ToString(*a.position) + " but is at " + ToString(unit->position) + " (off by " +
               std::to_string(dist) + ")");
        }
      }
      if (a.facingDegrees) {
        // Compare on the circle so -180 and 180 are the same heading.
        float diff = std::fmod(unit->facingYaw * 180.0f / 3.14159265f - *a.facingDegrees, 360.0f);
        if (diff > 180.0f) diff -= 360.0f;
        if (diff < -180.0f) diff += 360.0f;
        if (std::fabs(diff) > a.tolerance) {
          Fail("unit " + std::to_string(*a.unit) + " expected facing near " +
               std::to_string(*a.facingDegrees) + " deg but is at " +
               std::to_string(unit->facingYaw * 180.0f / 3.14159265f));
        }
      }
      if (a.planned) {
        const bool actual = unit->plan.type != PlannedActionType::None;
        if (actual != *a.planned) {
          Fail("unit " + std::to_string(*a.unit) + " expected planned=" +
               (*a.planned ? "true" : "false") + " but has " + (actual ? "a plan" : "no plan"));
        }
      }
      const std::string who = "unit " + std::to_string(*a.unit);
      if (a.chainActions) {
        const int actual = static_cast<int>(unit->planPrefix.size()) +
                           (unit->plan.type != PlannedActionType::None ? 1 : 0);
        if (actual != *a.chainActions) {
          Fail(who + " expected chain_actions=" + std::to_string(*a.chainActions) + " but has " +
               std::to_string(actual));
        }
      }
      auto CheckSeconds = [&](const char* what, std::optional<float> want, float actual) {
        if (want && std::fabs(actual - *want) > a.tolerance) {
          Fail(who + " expected " + what + " " + std::to_string(*want) + " but is " +
               std::to_string(actual));
        }
      };
      CheckSeconds("carry_seconds", a.carrySeconds, tactics::CarrySeconds(*unit));
      CheckSeconds("budget_used", a.budgetUsed, tactics::ChainSeconds(*unit));
      CheckSeconds("move_range", a.moveRange,
                   tactics::RemainingBudgetSeconds(*unit) * unit->runSpeed);
      if (a.carryType) {
        const char* actual = "none";
        if (!unit->carry.empty()) {
          switch (unit->carry.front().type) {
            case PlannedActionType::Move: actual = "move"; break;
            case PlannedActionType::Peek: actual = "peek"; break;
            case PlannedActionType::Shoot: actual = "shoot"; break;
            default: actual = "?"; break;
          }
        }
        if (*a.carryType != actual) {
          Fail(who + " expected carry_type " + *a.carryType + " but was " + actual);
        }
      }
      if (a.peeking) {
        const bool actual = unit->PeekLeanBlend() > 0.0f;
        if (actual != *a.peeking) {
          Fail(who + " expected peeking=" + (*a.peeking ? "true" : "false") + " but was " +
               (actual ? "true" : "false"));
        }
      }
      if (a.needsPlan && tactics::NeedsPlan(*unit) != *a.needsPlan) {
        Fail(who + " expected needs_plan=" + (*a.needsPlan ? "true" : "false"));
      }
      if (a.planLegs) {
        // The plan as executed: this round's leg, then the chained ones.
        std::vector<const std::vector<glm::vec3>*> legs;
        if (unit->plan.type == PlannedActionType::Move && !unit->plan.movePath.empty()) {
          legs.push_back(&unit->plan.movePath);
          for (const auto& leg : unit->plan.queuedLegs) legs.push_back(&leg);
        }
        if (legs.size() != a.planLegs->size()) {
          std::string ends;
          for (const auto* leg : legs) ends += (ends.empty() ? "" : ", ") + ToString(leg->back());
          Fail(who + " expected a plan of " + std::to_string(a.planLegs->size()) +
               " leg(s) but has " + std::to_string(legs.size()) + " (ending at: " + ends + ")");
        } else {
          glm::vec3 from = unit->position;
          for (size_t i = 0; i < legs.size(); ++i) {
            const std::string leg = who + " plan leg " + std::to_string(i + 1);
            if (glm::distance(legs[i]->front(), from) > a.tolerance) {
              Fail(leg + " starts at " + ToString(legs[i]->front()) + ", not at " +
                   (i == 0 ? "the figure's position " : "the previous leg's end ") + ToString(from));
            }
            if (glm::distance(legs[i]->back(), (*a.planLegs)[i]) > a.tolerance) {
              Fail(leg + " expected to end near " + ToString((*a.planLegs)[i]) + " but ends at " +
                   ToString(legs[i]->back()));
            }
            from = legs[i]->back();
          }
        }
      }
      if (a.planThroughGap) {
        // Every planned leg, polyline by polyline: each strict crossing of
        // the gap's line must land between its two ends.
        const auto [g0, g1] = *a.planThroughGap;
        const glm::vec2 gd = g1 - g0;
        const auto side = [&](const glm::vec3& p) {
          return gd.x * (p.z - g0.y) - gd.y * (p.x - g0.x);
        };
        std::vector<const std::vector<glm::vec3>*> legs;
        if (unit->plan.type == PlannedActionType::Move && !unit->plan.movePath.empty()) {
          legs.push_back(&unit->plan.movePath);
          for (const auto& leg : unit->plan.queuedLegs) legs.push_back(&leg);
        }
        int crossings = 0;
        for (const auto* leg : legs) {
          for (size_t k = 0; k + 1 < leg->size(); ++k) {
            const glm::vec3 p = (*leg)[k], q = (*leg)[k + 1];
            const float sp = side(p), sq = side(q);
            if ((sp > 0.0f) == (sq > 0.0f) || sp == sq) continue;
            ++crossings;
            const glm::vec3 x = p + (q - p) * (sp / (sp - sq));
            const float t = glm::dot(glm::vec2(x.x, x.z) - g0, gd) / glm::dot(gd, gd);
            if (t < 0.0f || t > 1.0f) {
              Fail(who + " planned path crosses the gap's line at " + ToString(x) +
                   ", outside the gap " + ToString(glm::vec3(g0.x, 0.0f, g0.y)) + " .. " +
                   ToString(glm::vec3(g1.x, 0.0f, g1.y)));
            }
          }
        }
        if (crossings == 0) Fail(who + " planned path never crosses the gap's line");
      }
      if (a.coverPose) {
        static const char* const kPoses[] = {"none", "stand", "crouch", "attack"};
        const char* actual = unit->coverKind < 4 ? kPoses[unit->coverKind] : "?";
        if (*a.coverPose != actual) {
          Fail("unit " + std::to_string(*a.unit) + " expected cover_pose " + *a.coverPose +
               " but was " + actual);
        }
      }
      if (a.visible) {
        const bool actual = game.ComputeVisibility(*a.visibleToTeam).UnitVisible(*a.unit);
        if (actual != *a.visible) {
          Fail("unit " + std::to_string(*a.unit) + " expected visible_to " +
               ToString(a.visibleToTeam) + "=" + (*a.visible ? "true" : "false") + " but was " +
               (actual ? "true" : "false"));
        }
      }
      if (a.warning) {
        bool shown = false;
        for (const auto& w : game.OpponentWarnings(*a.warningForTeam)) {
          if (w.unitId == *a.unit) shown = true;
        }
        if (shown != *a.warning) {
          Fail("unit " + std::to_string(*a.unit) + " expected warning_for " +
               ToString(a.warningForTeam) + "=" + (*a.warning ? "true" : "false") + " but was " +
               (shown ? "true" : "false"));
        }
      }
      if (a.grenadeMarker) {
        bool shown = false, warned = false;
        for (const auto& g : game.GrenadeMarkers(*a.grenadeMarkerForTeam)) {
          if (g.thrower != *a.unit) continue;
          shown = true;
          warned = warned || g.warning;
        }
        const std::string who = "unit " + std::to_string(*a.unit) + " grenade, for " +
                                ToString(a.grenadeMarkerForTeam) + ": ";
        if (shown != *a.grenadeMarker) {
          Fail(who + "expected " + (*a.grenadeMarker ? "a marker" : "no marker"));
        }
        if (a.grenadeWarning && warned != *a.grenadeWarning) {
          Fail(who + "expected " + (*a.grenadeWarning ? "a warning" : "no warning"));
        }
      }
      if (a.deadMark) {
        // The HUD's fog-of-war view (marks only for bodies the team saw).
        const TeamVisibility fog = game.ComputeVisibility(*a.deadMarkForTeam);
        std::optional<glm::vec3> at;
        for (const auto& m : game.DeadMarks(*a.deadMarkForTeam, &fog)) {
          if (m.unitId == *a.unit) at = m.position;
        }
        const std::string who = "unit " + std::to_string(*a.unit) + " dead_mark_for " +
                                ToString(a.deadMarkForTeam);
        if (at.has_value() != *a.deadMark) {
          Fail(who + " expected " + (*a.deadMark ? "a mark" : "no mark") + " but " +
               (at ? "it is at " + ToString(*at) : std::string("there is none")));
        } else if (at && a.deadMarkAt && glm::distance(*at, *a.deadMarkAt) > a.tolerance) {
          Fail(who + " expected the mark near " + ToString(*a.deadMarkAt) + " but it is at " +
               ToString(*at));
        }
      }
      if (a.rememberedByTeam) {
        const auto& samples = game.Sightings(*a.rememberedByTeam, *a.unit);
        if (a.remembered && samples.empty() == *a.remembered) {
          Fail("unit " + std::to_string(*a.unit) + " expected remembered_by " +
               ToString(a.rememberedByTeam) + "=" + (*a.remembered ? "true" : "false") + " but had " +
               std::to_string(samples.size()) + " samples");
        }
        if (a.ghostAlpha) {
          if (samples.empty()) {
            Fail("unit " + std::to_string(*a.unit) + " expected ghost_alpha " +
                 std::to_string(*a.ghostAlpha) + " but has no remembered samples");
          } else if (std::fabs(game.GhostAlpha(samples.front().at) - *a.ghostAlpha) > a.tolerance) {
            Fail("unit " + std::to_string(*a.unit) + " expected ghost_alpha " +
                 std::to_string(*a.ghostAlpha) + " but was " +
                 std::to_string(game.GhostAlpha(samples.front().at)));
          }
        }
      }
    }
  }

  if (a.grenadesInFlight && static_cast<int>(game.Grenades().size()) != *a.grenadesInFlight) {
    Fail("expected grenades_in_flight=" + std::to_string(*a.grenadesInFlight) + " but " +
         std::to_string(game.Grenades().size()) + " are");
  }
  if (a.checkWinner && game.Winner() != a.expectedWinner) {
    Fail("expected winner=" + ToString(a.expectedWinner) + " but was " + ToString(game.Winner()));
  }

  const FlagState& flag = game.Flag();
  if (a.flagCarrier && flag.carrierId != *a.flagCarrier) {
    Fail("expected flag_carrier " + std::to_string(*a.flagCarrier) + " but was " +
         std::to_string(flag.carrierId));
  }
  if (a.flagState) {
    const std::string actual =
        flag.carrierId >= 0 ? "carried" : (flag.dropElapsed >= 0.0f ? "dropped" : "rest");
    if (actual != *a.flagState) {
      Fail("expected flag_state " + *a.flagState + " but was " + actual);
    }
  }
  if (a.flagPosition) {
    // Y is only compared when the script gave a 3-element position (a 2-element
    // one parses to y == 0, which on hilly terrain would not be the ground).
    const glm::vec3 actual = game.FlagPosition();
    const glm::vec3 d = actual - *a.flagPosition;
    if (std::hypot(d.x, d.z) > a.tolerance) {
      Fail("expected flag_position " + ToString(*a.flagPosition) + " but was " + ToString(actual));
    }
  }
  if (a.flagVisibleTo && !game.FlagVisibleTo(*a.flagVisibleTo)) {
    Fail("expected the flag to be visible to " + ToString(a.flagVisibleTo));
  }

  if (a.canCommit && game.CanCommitRound() != *a.canCommit) {
    Fail(std::string("expected can_commit=") + (*a.canCommit ? "true" : "false"));
  }
  if (a.solidAt) {
    const glm::vec3 p = *a.solidAt;
    const glm::vec2 xz(p.x, p.z);
    int hit = -1;
    const std::vector<Obstacle>& obstacles = game.GetScene().obstacles;
    for (size_t i = 0; i < obstacles.size() && hit < 0; ++i) {
      const Obstacle& o = obstacles[i];
      if (o.dead || o.navOnly || o.kind == ObstacleKind::Rubble) continue;
      if (p.y < o.bounds.min.y || p.y > o.bounds.max.y) continue;
      const std::vector<glm::vec2> f = ObstacleFootprint(o);
      if (f.size() < 3 || !PointInConvexPolygon(xz, f)) continue;
      if (o.profile.size() >= 3 && glm::distance(f[0], f[1]) > 1e-5f) {
        const glm::vec2 d = glm::normalize(f[1] - f[0]);
        if (!PointInConvexPolygon(glm::vec2(glm::dot(xz - f[0], d), p.y), o.profile)) continue;
      }
      hit = static_cast<int>(i);
    }
    if ((hit >= 0) != *a.solid) {
      Fail(std::string("expected ") + (*a.solid ? "solid" : "open") + " at " + ToString(p) +
           (hit >= 0 ? " but obstacle " + std::to_string(hit) + " stands there"
                     : " but nothing stands there"));
    }
  }

  if (a.noOrphanOpenings) {
    const Scene& scene = game.GetScene();
    const auto held = [&](const glm::vec2& a0, const glm::vec2& d, const std::vector<glm::vec2>& probes,
                          float yLo, float yHi) {
      for (const Obstacle& w : scene.obstacles) {
        if (w.dead || w.navOnly || w.kind == ObstacleKind::Rubble) continue;
        if (w.bounds.max.y - w.bounds.min.y < 0.6f) continue;
        if (w.bounds.max.y < yLo || w.bounds.min.y > yHi) continue;
        const std::vector<glm::vec2> fp = ObstacleFootprint(w);
        if (fp.size() < 3) continue;
        for (const glm::vec2& pr : probes) {
          const glm::vec2 xz = a0 + d * pr.x;
          if (pr.y < w.bounds.min.y || pr.y > w.bounds.max.y) continue;
          if (xz.x >= w.bounds.min.x - 0.1f && xz.x <= w.bounds.max.x + 0.1f &&
              xz.y >= w.bounds.min.z - 0.1f && xz.y <= w.bounds.max.z + 0.1f) return true;
        }
      }
      return false;
    };
    int frames = 0, orphans = 0;
    for (const FacadeOpening& f : scene.facadeOpenings) {
      if (f.dead || f.kind == FacadeOpening::Kind::Breach) continue;
      glm::vec2 e0, e1;
      if (!FacadeOpeningEdge(scene, f, &e0, &e1)) continue;
      ++frames;
      const glm::vec2 d = glm::normalize(e1 - e0);
      const float um = 0.5f * (f.u0 + f.u1), ym = 0.5f * (f.y0 + f.y1);
      if (!held(e0, d, {{um, f.y0 - 0.12f}, {um, f.y1 + 0.12f}, {f.u0 - 0.12f, ym}, {f.u1 + 0.12f, ym}},
                f.y0 - 0.35f, f.y1 + 0.35f)) {
        ++orphans;
      }
    }
    for (const MassingDetail& m : scene.massing) {
      if (m.dead || m.kind != MassingDetail::Kind::Awning || m.footprint.size() < 4) continue;
      const glm::vec2 b = m.footprint[1] - m.footprint[0];
      const glm::vec2 out = m.footprint[3] - m.footprint[0];
      if (glm::length(b) < 1e-4f || glm::length(out) < 1e-4f) continue;
      ++frames;
      const float len = glm::length(b), ym = 0.5f * (m.y0 + m.y1);
      if (!held(m.footprint[0] - glm::normalize(out) * 0.1f, glm::normalize(b),
                {{0.1f * len, ym}, {0.5f * len, ym}, {0.9f * len, ym}}, m.y0 - 0.35f, m.y1 + 0.35f)) {
        ++orphans;
      }
    }
    if (orphans > 0) {
      Fail(std::to_string(orphans) + " of " + std::to_string(frames) +
           " window/door frames or awnings hang on no standing wall");
    }
  }

  if (a.debrisInsideCircle) {
    const Scene& scene = game.GetScene();
    if (scene.mapRadius <= 0.0f) {
      Fail("'debris_inside_circle' needs a round map (map.radius)");
    } else {
      const float limit = scene.mapRadius + a.tolerance;
      int pieces = 0;
      const auto check = [&](const Obstacle& o, const char* what, size_t i) {
        ++pieces;
        for (const glm::vec2& v : ObstacleFootprint(o)) {
          if (glm::length(v) > limit) {
            Fail(std::string(what) + " " + std::to_string(i) + " lies past the circle (r = " +
                 std::to_string(glm::length(v)) + " > " + std::to_string(scene.mapRadius) + ")");
            return;
          }
        }
      };
      for (size_t i = 0; i < scene.obstacles.size(); ++i) {
        const Obstacle& o = scene.obstacles[i];
        if (!o.dead && o.kind == ObstacleKind::Rubble) check(o, "rubble", i);
      }
      for (size_t i = 0; i < scene.litter.size(); ++i) {
        if (!scene.litter[i].dead) check(scene.litter[i], "litter", i);
      }
      if (pieces == 0) Fail("'debris_inside_circle': no debris at all (did the blast reach?)");
    }
  }

  if (a.noFloating) {
    const Scene& scene = game.GetScene();
    const std::vector<SupportCluster> clusters = SolveSupport(scene);
    for (const SupportCluster& c : clusters) {
      std::string what;
      for (const int o : c.obstacles) what += " obstacle " + std::to_string(o);
      for (const int s : c.surfaces) what += " surface " + std::to_string(s);
      for (const int m : c.massing) what += " massing " + std::to_string(m);
      Fail("'no_floating': building " + std::to_string(c.building) +
           " still has an unsupported cluster of" + what);
    }
    for (size_t m = 0; m < scene.massing.size(); ++m) {
      const MassingDetail& d = scene.massing[m];
      if (d.dead || d.footprint.size() < 3 || d.building < 0) continue;
      if (d.building < static_cast<int>(scene.buildings.size()) &&
          scene.buildings[d.building].dead) {
        continue;
      }
      if (!MassingHasFooting(scene, d)) {
        Fail("'no_floating': massing " + std::to_string(m) + " (y " + std::to_string(d.y0) +
             ".." + std::to_string(d.y1) + ") hangs with no live supporter under it");
      }
    }
  }

  if (a.round && game.RoundNumber() != *a.round) {
    Fail("expected round " + std::to_string(*a.round) + " but was " +
         std::to_string(game.RoundNumber()));
  }

  if (a.timelineTicks) {
    if (!timeline) {
      Fail("'timeline_ticks' assertion has no timeline to check");
    } else if (static_cast<int>(timeline->Ticks().size()) != *a.timelineTicks) {
      Fail("expected timeline_ticks " + std::to_string(*a.timelineTicks) + " but was " +
           std::to_string(timeline->Ticks().size()));
    }
  }
}

}  // namespace

bool ExecuteAction(GameLogic& game, const Scene& scene, const ScenarioAction& action,
                   int stepIndex, ScenarioResult* result, const PlaybackHooks& hooks) {
  TurnTimeline timeline;
  TimelinePlayback playback;
  return ExecuteActionImpl(game, scene, action, stepIndex, hooks, timeline, playback, result);
}

void CheckAssertion(const GameLogic& game, const ScenarioAssertion& assertion, int stepIndex,
                    ScenarioResult* result) {
  CheckAssertionImpl(game, assertion, stepIndex, nullptr, result);
}

Scenario LoadScenarioFromFile(const std::string& path) {
  YAML::Node root;
  try {
    root = YAML::LoadFile(path);
  } catch (const YAML::Exception& e) {
    throw std::runtime_error("failed to parse " + path + ": " + e.what());
  }

  Scenario scenario;
  scenario.sourcePath = path;
  scenario.name = root["name"] ? root["name"].as<std::string>() : path;
  if (const YAML::Node tags = root["tags"]) {
    if (!tags.IsSequence()) throw std::runtime_error(path + ": 'tags' must be a list of strings");
    for (const auto& tag : tags) scenario.tags.push_back(tag.as<std::string>());
  }
  scenario.sceneSpec = ParseSceneSpec(root);
  std::string sceneError;
  if (!net::SceneFromSpec(scenario.sceneSpec, &scenario.scene, &sceneError)) {
    throw std::runtime_error(path + ": " + sceneError);
  }
  ParsePlaybooks(root, scenario.playbooks);
  if (root["figure_overlap"]) scenario.rejectFigureOverlap = root["figure_overlap"].as<bool>();
  if (root["friendly_fire"]) scenario.friendlyFire = root["friendly_fire"].as<bool>();
  if (root["lenient"]) scenario.lenient = root["lenient"].as<bool>();
  if (const YAML::Node rolls = root["shot_rolls"]) {
    if (!rolls.IsSequence() || rolls.size() == 0) {
      throw std::runtime_error("shot_rolls must be a non-empty list of [0,1) rolls");
    }
    for (const auto& roll : rolls) scenario.shotRolls.push_back(roll.as<float>());
  }
  if (const YAML::Node cam = root["camera"]) {
    if (cam["target"]) scenario.cameraTarget = ParseVec2(cam["target"], "camera.target");
    if (cam["zoom"]) scenario.cameraZoom = cam["zoom"].as<float>();
    if (cam["yaw_degrees"]) scenario.cameraYawDegrees = cam["yaw_degrees"].as<float>();
    if (cam["pitch_degrees"]) scenario.cameraPitchDegrees = cam["pitch_degrees"].as<float>();
  }
  if (const YAML::Node render = root["render"]) {
    if (render["fov_overlay"]) {
      const std::string mode = render["fov_overlay"].as<std::string>();
      if (mode == "cpu") {
        scenario.fovOverlay = Scenario::FovOverlay::Cpu;
      } else if (mode == "shadow_map") {
        scenario.fovOverlay = Scenario::FovOverlay::ShadowMap;
      } else {
        throw std::runtime_error("render.fov_overlay must be 'cpu' or 'shadow_map', got '" +
                                 mode + "'");
      }
    }
    if (render["fov_probe_height"]) {
      scenario.fovProbeHeight = render["fov_probe_height"].as<float>();
    }
    if (render["thermal"]) scenario.thermal = render["thermal"].as<bool>();
    if (render["thermal_black_hot"]) {
      scenario.thermalBlackHot = render["thermal_black_hot"].as<bool>();
    }
    if (render["npr"]) scenario.npr = render["npr"].as<bool>();
    if (render["diorama"]) scenario.diorama = render["diorama"].as<bool>();
    if (render["ao_preset"]) {
      const std::string preset = render["ao_preset"].as<std::string>();
      if (preset != "off" && preset != "mobile" && preset != "desktop" && preset != "ultra") {
        throw std::runtime_error(
            "render.ao_preset must be 'off', 'mobile', 'desktop' or 'ultra', got '" + preset +
            "'");
      }
      scenario.aoPreset = preset;
    }
    if (render["ao_mode"]) {
      const std::string mode = render["ao_mode"].as<std::string>();
      if (mode != "ssao" && mode != "voxel" && mode != "hybrid") {
        throw std::runtime_error("render.ao_mode must be 'ssao', 'voxel' or 'hybrid', got '" +
                                 mode + "'");
      }
      scenario.aoMode = mode;
    }
    if (render["squad_panel"]) scenario.squadPanel = render["squad_panel"].as<bool>();
    if (render["squad_panel_collapsed"]) {
      scenario.squadPanelCollapsed = render["squad_panel_collapsed"].as<bool>();
    }
    if (render["squad_hover_unit"]) {
      scenario.squadHoverUnit = render["squad_hover_unit"].as<int>();
    }
  }

  if (const YAML::Node scriptNode = root["script"]) {
    for (const auto& stepNode : scriptNode) {
      ScenarioStep step;
      if (stepNode["action"]) {
        step.action = ParseAction(stepNode);
      } else if (stepNode["assert"]) {
        step.assertion = ParseAssertion(stepNode["assert"]);
      } else {
        throw std::runtime_error("script step must have either 'action' or 'assert'");
      }
      scenario.steps.push_back(std::move(step));
    }
  }
  return scenario;
}

ScenarioResult RunScenario(const Scenario& scenario, const PlaybackHooks& callerHooks) {
  ScenarioResult result;
  GameLogic game(scenario.scene);
  game.SetPlaybook(Team::Blue, scenario.playbooks[0]);
  game.SetPlaybook(Team::Red, scenario.playbooks[1]);
  game.SetFriendlyFireEnabled(scenario.friendlyFire);
  game.SetFigureOverlapCheckEnabled(scenario.rejectFigureOverlap);
  // Pinned rolls make probabilistic shots deterministic: consumed in
  // resolution order, repeating the list when it runs out.
  size_t nextRoll = 0;
  if (!scenario.shotRolls.empty()) {
    game.SetShotRollSource([&scenario, &nextRoll]() {
      return scenario.shotRolls[nextRoll++ % scenario.shotRolls.size()];
    });
  }
  // A second page that only mirrors the simulator's snapshots, like the
  // networked follower pane. Its sighting memory is checked too.
  GameLogic follower(scenario.scene);
  auto SyncFollower = [&] {
    follower.ImportState(game.ExportState());
    follower.UpdateSightingMemory(0.0f);
  };
  // Stream mid-round state to the follower like a networked pane would
  // (throttled: every few ticks is plenty to witness any exposure window).
  PlaybackHooks hooks = callerHooks;
  int executedTicks = 0;
  hooks.onExecutedTick = [&](const GameLogic& g) {
    if (callerHooks.onExecutedTick) callerHooks.onExecutedTick(g);
    if (++executedTicks % 4 == 0) SyncFollower();
  };

  // Turn timeline (issue #143): recorded/replayed exactly as in main.cpp.
  // While a `timeline_*` step has a replay active, observers and assertions
  // see the replayed state -- what the app would be rendering.
  TurnTimeline timeline;
  timeline.Reset(game);
  TimelinePlayback playback;
  if (hooks.onTimeline) hooks.onTimeline(timeline, playback);
  if (hooks.onLiveGame) hooks.onLiveGame(game);
  auto Display = [&]() -> const GameLogic& {
    return playback.Active() ? playback.Game() : game;
  };

  auto EmitHoldFrames = [&] {
    if (!hooks.onFrame) return;
    for (int i = 0; i < std::max(1, hooks.holdFramesAfterAction); ++i) {
      hooks.onFrame(Display());
      // Video mode: planning time passes across the held frames exactly as
      // in the app's frame loop (main.cpp ticks Update, sighting memory and
      // the timeline every frame), so idle animation, ghost/bullet fades and
      // the cover-pose blend behave as they would live -- a figure that just
      // stopped on a cover tile eases into its crouch/lean right here, not
      // in some test-only tail.
      if (hooks.tickSeconds > 0.0f && !playback.Active()) {
        game.Update(hooks.tickSeconds);
        game.UpdateSightingMemory(hooks.tickSeconds);
        timeline.Observe(game, hooks.tickSeconds);
      }
    }
  };

  // Mirrors main.cpp's frame loop so captured frames include sighting memory.
  game.UpdateSightingMemory(0.0f);
  EmitHoldFrames();
  if (hooks.onActionComplete) hooks.onActionComplete(Display(), 0);

  int completedActions = 0;
  for (int i = 0; i < static_cast<int>(scenario.steps.size()); ++i) {
    const ScenarioStep& step = scenario.steps[i];
    if (step.action) {
      const size_t failuresBefore = result.failures.size();
      if (!ExecuteActionImpl(game, scenario.scene, *step.action, i, hooks, timeline, playback,
                             &result)) {
        if (!scenario.lenient) {
          break;  // The script's own preconditions were violated; state past this point is unreliable.
        }
        // Lenient (fuzzer repro): a refused action is part of the script.
        result.failures.resize(failuresBefore);
        RecoverToSelection(game);
      }
      SyncFollower();
      ++completedActions;
      EmitHoldFrames();
      if (hooks.onActionComplete) hooks.onActionComplete(Display(), completedActions);
    } else {
      CheckAssertionImpl(Display(), *step.assertion, i, &timeline, &result);
      const ScenarioAssertion& as = *step.assertion;
      if (as.flagCarrier || as.flagState || as.flagPosition || as.flagVisibleTo) {
        // The follower mirrors the flag too (flag fields only; the rest of
        // the assertion is already checked on the simulator).
        ScenarioAssertion flagOnly;
        flagOnly.flagCarrier = as.flagCarrier;
        flagOnly.flagState = as.flagState;
        flagOnly.flagPosition = as.flagPosition;
        flagOnly.flagVisibleTo = as.flagVisibleTo;
        flagOnly.tolerance = as.tolerance;
        ScenarioResult followerResult;
        CheckAssertionImpl(follower, flagOnly, i, nullptr, &followerResult);
        for (auto& f : followerResult.failures) result.failures.push_back("follower " + f);
      }
      if (step.assertion->rememberedByTeam &&
          !step.assertion->ghostAlpha) {
        ScenarioResult followerResult;
        CheckAssertionImpl(follower, *step.assertion, i, &timeline, &followerResult);
        for (auto& f : followerResult.failures) result.failures.push_back("follower " + f);
      }
    }
  }

  // Video tail: the last action's fixed hold is shorter than a bullet line's
  // life / the ghost fade, so a round that ends on a shot would cut off with
  // the tracer and ghosts still on screen. Keep ticking (after the final
  // golden capture, which therefore is unaffected) until they have faded.
  if (hooks.onFrame && hooks.tickSeconds > 0.0f && !playback.Active()) {
    auto StillFading = [&] {
      for (const Tracer& tracer : game.Tracers()) {
        if (game.TracerAlpha(tracer) > 0.0f) return true;
      }
      for (const Unit& unit : scenario.scene.units) {
        for (Team viewer : {Team::Blue, Team::Red}) {
          for (const auto& sample : game.Sightings(viewer, unit.id)) {
            if (game.GhostAlpha(sample.at) > 0.0f) return true;
          }
        }
      }
      return false;
    };
    constexpr float kMaxTailSeconds = 4.0f;
    for (float elapsed = 0.0f; elapsed < kMaxTailSeconds && StillFading();
         elapsed += hooks.tickSeconds) {
      hooks.onFrame(game);
      game.Update(hooks.tickSeconds);  // Ages the bullet lines (UpdateSightingMemory doesn't).
      game.UpdateSightingMemory(hooks.tickSeconds);
    }
  }
  return result;
}

ScenarioResult RunScenario(const Scenario& scenario) { return RunScenario(scenario, {}); }

void RecoverToSelection(GameLogic& game) {
  for (int i = 0; i < 8; ++i) {
    const InputMode mode = game.Mode();
    if (mode == InputMode::AwaitingSelection || mode == InputMode::Executing ||
        mode == InputMode::GameOver) {
      return;
    }
    game.CancelAction();
  }
}

}  // namespace tactics::scenario
