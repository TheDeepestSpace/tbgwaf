// HUD unit tests (PR #426): the figure/card tracker symbology and the squad
// panel, run headless against a real ImGui context (no GL -- draw lists are
// built but never rendered). Separate binary from the scenario suites; the
// end-to-end input tests live in src/tools/HudTestDriver.cpp and run the
// real app (ctest hud_input_*).

#include <unistd.h>

#include <cfloat>
#include <cmath>
#include <optional>
#include <string>
#include <utility>
#include <cstdio>
#include <fstream>
#include <regex>
#include <set>
#include <sstream>
#include <vector>

#include <imgui.h>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "game/Unit.h"
#include "gfx/Camera.h"
#include "gfx/Ragdoll.h"
#include "test_shard.h"
#include "test_util.h"
#include "ui/Hud.h"
#include "ui/PaneHud.h"

using tactics::GameLogic;
using tactics::Scene;
using tactics::Team;
using tactics::Unit;

namespace {

void BeginFrame(float w, float h) {
  ImGuiIO& io = ImGui::GetIO();
  io.DisplaySize = ImVec2(w, h);
  io.DeltaTime = 1.0f / 60.0f;
  if (!io.Fonts->IsBuilt()) io.Fonts->Build();
  ImGui::NewFrame();
}

Scene ThreeBlueScene() {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  for (int i = 0; i < 3; ++i) {
    Unit unit;
    unit.id = i;
    unit.team = Team::Blue;
    unit.position = glm::vec3(static_cast<float>(i) * 2.0f - 2.0f, 0.0f, 0.0f);
    scene.units.push_back(unit);
  }
  Unit red;
  red.id = 3;
  red.team = Team::Red;
  red.position = glm::vec3(0.0f, 0.0f, 8.0f);
  scene.units.push_back(red);
  return scene;
}

}  // namespace

// Regression for the PR #426 mobile freeze: the selected figure's / card's
// marching-dash outline is redrawn every frame with a wall-clock phase, and
// the old incremental dash walk made no progress at certain (phase, box
// size) pairs -- an infinite loop that froze the whole UI mid-frame. Sweep a
// dense grid of times through the real draw call; before the fix thousands
// of these phases hang (the alarm turns that into a failed test instead of
// a stuck one).
void TestSelectedTrackerMarchingDashesTerminate() {
  alarm(240);
  Unit unit;
  unit.id = 1;
  gfx::OrbitCamera camera;  // Default orbit looks at the origin.
  const ui::PaneRect rect{0, 640};
  for (int i = 0; i < 60000; ++i) {
    const double time = static_cast<double>(i) * 0.00277;  // Phase step ~0.05 px.
    BeginFrame(640.0f, 480.0f);
    ui::DrawFigureTracker(unit, ui::FigureTrackerState::Selected, /*animate=*/true, time, rect,
                          480, camera);
    // The tracker must actually have drawn (an off-screen unit would make
    // this sweep vacuous).
    if (ImGui::GetBackgroundDrawList()->VtxBuffer.Size <= 0) {
      CHECK(false && "tracker drew nothing -- sweep is not exercising the dashes");
      ImGui::EndFrame();
      break;
    }
    ImGui::EndFrame();
  }
  alarm(0);
}

// The squad panel reports where it drew each card (the HUD input tests aim
// real taps at these), and the card marching/pulse frames terminate at
// arbitrary wall-clock times too.
void TestSquadPanelReportsCardLayout() {
  alarm(240);
  GameLogic game(ThreeBlueScene());
  game.ClickUnit(1, Team::Blue);  // Selected: its card gets the marching frame.
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  for (int i = 0; i < 2000; ++i) {
    const double time = static_cast<double>(i) * 0.137;
    BeginFrame(960.0f, 540.0f);
    ui::SquadPanelLayout layout;
    ui::DrawSquadPanel(game, Team::Blue, /*planning=*/true, rect, 540,
                       /*forceCollapsed=*/false, std::nullopt, time, &layout);
    ImGui::EndFrame();
    if (i == 0) {
      CHECK(!layout.collapsed);
      CHECK(layout.cards.size() == 3);
      for (const auto& card : layout.cards) {
        CHECK(card.unitId >= 0 && card.unitId <= 2);
        CHECK(card.max.x > card.min.x && card.max.y > card.min.y);
        CHECK(card.min.x >= 0.0f && card.max.y <= 540.0f);
        CHECK(!card.orders.empty());  // Planning + alive: live order buttons.
      }
    }
  }
  alarm(0);
}

// A collapsed panel still reports its state (the input tests skip it).
void TestSquadPanelCollapsedLayout() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  BeginFrame(960.0f, 540.0f);
  ui::SquadPanelLayout layout;
  ui::DrawSquadPanel(game, Team::Blue, true, rect, 540, /*forceCollapsed=*/true,
                     std::nullopt, 0.0, &layout);
  ImGui::EndFrame();
  CHECK(layout.collapsed);
  CHECK(layout.cards.empty());
}

// Plays one turn (both sides pass); red is sampled at the turn's first tick,
// as the app's per-frame UpdateSightingMemory would, and the turn's end starts
// the fade clock.
void PassTurn(GameLogic& game) {
  game.ClickUnit(0, Team::Blue);
  game.ChoosePass();
  game.ClickUnit(1, Team::Red);
  game.ChoosePass();
  CHECK(game.CanCommitRound());
  game.CommitRound();
  game.UpdateSightingMemory(0.0f);
  game.Update(10.0f);
  game.UpdateSightingMemory(0.0f);
}

GameLogic WarningGame() {
  Scene scene;
  scene.mapHalfExtent = 30.0f;
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = {-12.0f, 0.0f, 0.0f};
  blue.facingYaw = 0.0f;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = {12.0f, 0.0f, 0.0f};
  red.facingYaw = 3.14159265f;
  scene.units.push_back(red);
  GameLogic game(scene);
  game.SetPlaybook(Team::Blue, tactics::SquadPlaybook::Passive());  // No reaction fire.
  game.SetPlaybook(Team::Red, tactics::SquadPlaybook::Passive());
  return game;
}

// Issue #491 lifetime: appears on sighting, survives the 2 turns after the
// sighting turn, fades and expires after, resets on re-sighting, and goes at
// once for a confirmed-dead figure.
void TestOpponentWarningLifetime() {
  GameLogic game = WarningGame();
  CHECK(game.OpponentWarnings(Team::Blue).empty());
  PassTurn(game);  // Turn 1: blue sees red.
  CHECK(!game.Sightings(Team::Blue, 1).empty());
  auto w = game.OpponentWarnings(Team::Blue);
  CHECK(w.size() == 1 && w[0].unitId == 1 && w[0].alpha == 1.0f);
  CHECK(std::fabs(w[0].position.x - 12.0f) < 0.01f);
  CHECK(game.OpponentWarnings(Team::Red).size() == 1);  // Red sees blue too; own never listed.
  CHECK(game.OpponentWarnings(Team::Red)[0].unitId == 0);

  game.FindUnit(0)->facingYaw = 3.14159265f;  // Blue looks away: red out of view.
  PassTurn(game);                              // Turn 2 (1 turn after).
  CHECK(game.OpponentWarnings(Team::Blue).size() == 1);
  PassTurn(game);                              // Turn 3 (2 turns after).
  CHECK(game.OpponentWarnings(Team::Blue).size() == 1);
  CHECK(game.OpponentWarnings(Team::Blue)[0].alpha == 1.0f);  // Fade only starts now...
  game.UpdateSightingMemory(tactics::constants::kGhostFadeDuration * 0.5f);
  w = game.OpponentWarnings(Team::Blue);
  CHECK(w.size() == 1 && w[0].alpha > 0.0f && w[0].alpha < 1.0f);  // ...and is partial...
  game.UpdateSightingMemory(1.0f);
  CHECK(game.OpponentWarnings(Team::Blue).empty());  // ...then gone.
  PassTurn(game);
  CHECK(game.OpponentWarnings(Team::Blue).empty());

  // Re-sighting moves the icon and resets the timer.
  game.FindUnit(0)->facingYaw = 0.0f;
  game.FindUnit(1)->position = {10.0f, 0.0f, 4.0f};
  PassTurn(game);
  w = game.OpponentWarnings(Team::Blue);
  CHECK(w.size() == 1 && std::fabs(w[0].position.z - 4.0f) < 0.01f);
  game.FindUnit(0)->facingYaw = 3.14159265f;
  PassTurn(game);
  PassTurn(game);
  w = game.OpponentWarnings(Team::Blue);
  CHECK(w.size() == 1 && std::fabs(w[0].position.z - 4.0f) < 0.01f && w[0].alpha == 1.0f);

  // Confirmed dead: only once the viewer actually sees the body.
  game.FindUnit(1)->alive = false;
  tactics::TeamVisibility unseen;
  unseen.visibleUnit.assign(2, false);
  CHECK(game.OpponentWarnings(Team::Blue, &unseen).size() == 1);
  CHECK(game.OpponentWarnings(Team::Blue).empty());  // Fog off = seen.
}

// The icon is drawn at the projected last-seen spot, follows the camera, is
// clamped inside the pane, and a hidden (expired) marker draws nothing.
void TestOpponentWarningDrawsAtProjectedSpot() {
  GameLogic game = WarningGame();
  PassTurn(game);
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  BeginFrame(960.0f, 540.0f);
  ui::DrawOpponentWarnings(game, Team::Blue, rect, 540, camera);
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  CHECK(dl->VtxBuffer.Size > 0);
  float minX = 1e9f, maxX = -1e9f, minY = 1e9f, maxY = -1e9f;
  for (const ImDrawVert& v : dl->VtxBuffer) {
    minX = std::min(minX, v.pos.x);
    maxX = std::max(maxX, v.pos.x);
    minY = std::min(minY, v.pos.y);
    maxY = std::max(maxY, v.pos.y);
  }
  CHECK(minX >= 0.0f && maxX <= 960.0f && minY >= 0.0f && maxY <= 540.0f);
  CHECK(maxX - minX < 40.0f && maxY - minY < 40.0f);  // Small, fixed size.
  ImGui::EndFrame();

  // Same marker, different camera yaw: the icon moves with the projection.
  gfx::OrbitCamera other = camera;
  other.Rotate(0.3f, 0.0f);
  BeginFrame(960.0f, 540.0f);
  ui::DrawOpponentWarnings(game, Team::Blue, rect, 540, other);
  ImDrawList* dl2 = ImGui::GetBackgroundDrawList();
  float lo = 1e9f, hi = -1e9f;
  for (const ImDrawVert& v : dl2->VtxBuffer) {
    lo = std::min(lo, v.pos.x);
    hi = std::max(hi, v.pos.x);
  }
  const float cx2 = (lo + hi) * 0.5f;
  const float cx1 = (minX + maxX) * 0.5f;
  CHECK(dl2->VtxBuffer.Size > 0 && std::fabs(cx2 - cx1) > 1.0f);
  ImGui::EndFrame();
}

// While the opponent is in view the warning rides the live figure every
// frame (not the ~0.5 s sighting samples); out of view it holds the last
// sighting.
void TestOpponentWarningFollowsVisibleFigure() {
  GameLogic game = WarningGame();
  PassTurn(game);
  tactics::TeamVisibility seen, unseen;
  seen.visibleUnit.assign(2, true);
  unseen.visibleUnit.assign(2, false);
  game.FindUnit(1)->position = {11.3f, 0.0f, 0.7f};  // Moved since the last sample.
  auto w = game.OpponentWarnings(Team::Blue, &seen);
  CHECK(w.size() == 1 && std::fabs(w[0].position.x - 11.3f) < 1e-4f &&
        std::fabs(w[0].position.z - 0.7f) < 1e-4f);
  w = game.OpponentWarnings(Team::Blue, &unseen);
  CHECK(w.size() == 1 && std::fabs(w[0].position.x - 12.0f) < 1e-4f);  // Last sighting.
}

// The warning sits centred over the figure, clear above its tracker box, on
// whole-pixel edges.
void TestOpponentWarningAboveTrackerBox() {
  Unit unit;
  unit.position = {1.0f, 0.0f, 2.0f};
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  glm::vec2 mn, mx, c;
  CHECK(ui::FigureTrackerRect(unit, camera, rect, 540, &mn, &mx));
  CHECK(ui::OpponentWarningCenter(unit.position, rect, 540, camera, &c));
  CHECK(std::fabs(c.x - 0.5f * (mn.x + mx.x)) <= 1.0f);
  CHECK(c.y + ui::kWarningHeight * 0.5f <= mn.y - 4.0f);  // Base clear of the box top.
  const float left = c.x - ui::kWarningWidth * 0.5f, top = c.y - ui::kWarningHeight * 0.5f;
  CHECK(left == std::round(left) && top == std::round(top));
}

// Dead-figure marks: an opponent's mark appears only once the body is seen,
// stays locked at the last spot it was seen at (across turns), and moves
// only when the body is seen again; own dead figures are always marked on
// the body; fog off marks every body; a new game clears them.
void TestDeadMarkLockAndUpdate() {
  struct Body {
    bool visible = false;
    glm::vec3 position{0.0f};
  } body;
  GameLogic::SetBodyLocator([&body](const GameLogic&, const Unit& u, Team viewer,
                                    const tactics::TeamVisibility&) {
    GameLogic::BodySighting b;
    b.visible = u.team == viewer || body.visible;
    b.position = body.position;
    return b;
  });
  GameLogic game = WarningGame();
  game.FindUnit(1)->alive = false;
  tactics::TeamVisibility fog;
  fog.visibleUnit.assign(2, false);
  const auto markAt = [&](Team team, const tactics::TeamVisibility* vis) {
    std::optional<glm::vec3> at;
    for (const auto& m : game.DeadMarks(team, vis)) {
      if (m.unitId == 1) at = m.position;
    }
    return at;
  };
  body.position = {12.0f, 6.0f, 0.0f};
  game.UpdateSightingMemory(0.0f);
  CHECK(!markAt(Team::Blue, &fog));  // Never seen dead: no mark.
  CHECK(markAt(Team::Red, &fog) && markAt(Team::Red, &fog)->y == 6.0f);  // Own: always.

  body.visible = true;  // Seen mid-fall.
  game.UpdateSightingMemory(0.0f);
  CHECK(markAt(Team::Blue, &fog) && markAt(Team::Blue, &fog)->y == 6.0f);

  body.visible = false;  // Lost from view; it lands unseen.
  body.position = {13.0f, 0.0f, 1.0f};
  game.UpdateSightingMemory(0.5f);
  // Red's last figure is down, so the match is over; the mark stays for
  // as long as the game is up.
  for (int frame = 0; frame < 30; ++frame) game.UpdateSightingMemory(1.0f);
  auto at = markAt(Team::Blue, &fog);
  CHECK(at && at->y == 6.0f && at->x == 12.0f);  // Locked.
  CHECK(markAt(Team::Red, &fog)->y == 0.0f);      // Own mark follows the body.
  CHECK(markAt(Team::Blue, nullptr)->y == 0.0f);  // Fog off: on the body.

  body.visible = true;  // A teammate sees the body on the pavement.
  game.UpdateSightingMemory(0.0f);
  at = markAt(Team::Blue, &fog);
  CHECK(at && at->x == 13.0f && at->y == 0.0f && at->z == 1.0f);

  game.ResetSightingMemory();  // New game.
  body.visible = false;
  CHECK(!markAt(Team::Blue, &fog));
  GameLogic::SetBodyLocator(nullptr);
}

// A dead teammate keeps an X'd tracker box; the alive one is unaffected.
void TestDeadTeammateTrackerIsCrossed() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  BeginFrame(960.0f, 540.0f);
  ui::DrawDeadFigureMarks(game, Team::Blue, rect, 540, camera);
  CHECK(ImGui::GetBackgroundDrawList()->VtxBuffer.Size == 0);  // Nobody dead yet.
  ImGui::EndFrame();
  game.FindUnit(1)->alive = false;
  glm::vec2 mn, mx;
  CHECK(ui::FigureTrackerRect(*game.FindUnit(1), camera, rect, 540, &mn, &mx));
  BeginFrame(960.0f, 540.0f);
  ui::DrawDeadFigureMarks(game, Team::Blue, rect, 540, camera);
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  // Both diagonals: line quads reach all four corners of the box.
  int corners = 0;
  for (const glm::vec2 corner : {mn, mx, glm::vec2(mn.x, mx.y), glm::vec2(mx.x, mn.y)}) {
    for (const ImDrawVert& v : dl->VtxBuffer) {
      if (std::fabs(v.pos.x - corner.x) <= 2.0f && std::fabs(v.pos.y - corner.y) <= 2.0f) {
        ++corners;
        break;
      }
    }
  }
  CHECK(corners == 4);
  ImGui::EndFrame();
  // Red never saw the body: no mark in red's HUD under fog.
  tactics::TeamVisibility fog;
  fog.visibleUnit.assign(4, false);
  CHECK(game.DeadMarks(Team::Red, &fog).empty());
}

namespace {

// A downed figure whose fall has finished.
Unit Fallen(Unit unit) {
  unit.alive = false;
  unit.knockdownAxis = glm::vec3(-0.62f, 0.0f, 0.78f);
  unit.knockdownElapsed = 6.0f;
  return unit;
}

// Whether `dl` has a vertex of `digit`'s glyph quad just above the top-left
// corner `at` of a tracker rectangle.
bool HasNumberAt(const ImDrawList* dl, int digit, const glm::vec2& at) {
  const ImFontGlyph* glyph = ImGui::GetFont()->FindGlyph(static_cast<ImWchar>('0' + digit));
  for (const ImDrawVert& v : dl->VtxBuffer) {
    if (v.uv.x == glyph->U0 && v.uv.y == glyph->V0 && v.pos.x >= at.x - 1.0f &&
        v.pos.x <= at.x + 8.0f && v.pos.y >= at.y - 20.0f && v.pos.y <= at.y) {
      return true;
    }
  }
  return false;
}

}  // namespace

// The tracker rectangle frames the figure as posed: a ragdoll's joints all lie
// inside it, and a body lying down gets a box unlike the standing one.
void TestTrackerRectBoundsRagdollPose() {
  Unit standing;
  standing.position = {1.0f, 0.0f, 2.0f};
  const Unit body = Fallen(standing);
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  glm::vec2 smn, smx, mn, mx;
  CHECK(ui::FigureTrackerRect(standing, camera, rect, 540, &smn, &smx));
  CHECK(ui::FigureTrackerRect(body, camera, rect, 540, &mn, &mx));
  for (const glm::vec3& joint : gfx::SampleRagdoll(body)) {
    const glm::vec2 p = ui::WorldToWindow(joint, camera, rect, 540);
    CHECK(p.x >= mn.x && p.x <= mx.x && p.y >= mn.y && p.y <= mx.y);
  }
  CHECK(mx.x - mn.x > mx.y - mn.y);  // Lying across the screen.
  CHECK(smx.y - smn.y > smx.x - smn.x);
}

// An X'd rectangle stays, unchanged, after the body goes out of view: also
// when a networked client then knows nothing of the figure (it reads alive,
// parked far away), and it changes only when the body is seen again.
void TestDeadMarkDrawnAfterLosingSight() {
  gfx::InstallRagdollBodyLocator();
  Scene scene = ThreeBlueScene();
  GameLogic game(scene);
  Unit& red = *game.FindUnit(3);
  red.position = {0.0f, 0.0f, 4.0f};
  const glm::vec3 facing = glm::vec3(0.0f, 0.0f, 1.0f);
  for (int i = 0; i < 3; ++i) game.FindUnit(i)->facingYaw = std::atan2(facing.z, facing.x);
  red = Fallen(red);
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  // The bounding box of everything drawn for blue's view of the marks.
  const auto drawn = [&](const tactics::TeamVisibility& vis) {
    BeginFrame(960.0f, 540.0f);
    ui::DrawDeadFigureMarks(game, Team::Blue, rect, 540, camera, &vis);
    glm::vec4 box(1e9f, 1e9f, -1e9f, -1e9f);
    for (const ImDrawVert& v : ImGui::GetBackgroundDrawList()->VtxBuffer) {
      box = glm::vec4(std::min(box.x, v.pos.x), std::min(box.y, v.pos.y),
                      std::max(box.z, v.pos.x), std::max(box.w, v.pos.y));
    }
    ImGui::EndFrame();
    return box;
  };
  game.UpdateSightingMemory(0.0f);
  const glm::vec4 seen = drawn(game.ComputeVisibility(Team::Blue));
  CHECK(seen.z > seen.x);  // Drawn.

  // Blue turns away: the body is out of view.
  for (int i = 0; i < 3; ++i) game.FindUnit(i)->facingYaw += 3.14159265f;
  game.UpdateSightingMemory(1.0f);
  CHECK(drawn(game.ComputeVisibility(Team::Blue)) == seen);

  // What RemoteClient does with a figure the server omits.
  red.alive = true;
  red.position = {10000.0f, 0.0f, 10000.0f};
  game.UpdateSightingMemory(1.0f);
  const tactics::TeamVisibility fog = game.ComputeVisibility(Team::Blue);
  CHECK(drawn(fog) == seen);
  CHECK(game.OpponentWarnings(Team::Blue, &fog).empty());

  game.ResetSightingMemory();  // New game.
  CHECK(game.DeadMarks(Team::Blue, &fog).empty());
  GameLogic::SetBodyLocator(nullptr);
}

// Own-squad trackers carry their squad card's number (unit-id order, dead
// figures keep their slot); enemy trackers carry none.
void TestSquadNumbersOnTrackers() {
  GameLogic game(ThreeBlueScene());
  game.FindUnit(1)->alive = false;
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  BeginFrame(960.0f, 540.0f);
  ui::DrawFigureTrackers(game, Team::Blue, true, rect, 540, camera, 0.0);
  const ImDrawList* dl = ImGui::GetBackgroundDrawList();
  for (const int id : {0, 1, 2, 3}) {
    Unit unit = *game.FindUnit(id);
    if (!unit.alive) unit = Fallen(unit);
    glm::vec2 mn, mx;
    CHECK(ui::FigureTrackerRect(*game.FindUnit(id), camera, rect, 540, &mn, &mx));
    for (int digit = 1; digit <= 4; ++digit) {
      CHECK(HasNumberAt(dl, digit, mn) == (id < 3 && digit == id + 1));
    }
  }
  ImGui::EndFrame();
}

// In-flight grenade markers: a team's own always, an enemy's only while seen
// (with the warning), nothing once it is gone; the box is square anywhere.
void TestGrenadeMarkers() {
  GameLogic game = WarningGame();  // Blue at -12 faces red at 12.
  auto snap = game.ExportState();
  snap.grenades = {{1, Team::Red, {0.0f, 1.0f, 0.0f}},    // In blue's view.
                   {1, Team::Red, {-20.0f, 1.0f, 0.0f}},  // Behind blue.
                   {0, Team::Blue, {-20.0f, 1.0f, 3.0f}}};
  CHECK(game.ImportState(snap));
  const auto markers = game.GrenadeMarkers(Team::Blue);
  CHECK(markers.size() == 2);
  CHECK(markers[0].warning && markers[0].position.x == 0.0f);
  CHECK(!markers[1].warning && markers[1].thrower == 0);  // Own, though unseen.
  CHECK(game.GrenadeMarkers(Team::Blue, /*fogActive=*/false).size() == 3);

  gfx::OrbitCamera camera;
  camera.FitToExtent(30.0f);
  camera.Update(1.0e3f);
  const ui::PaneRect rect{0, 960};
  for (const float x : {0.0f, -9.0f, 7.0f}) {
    glm::vec2 mn, mx;
    CHECK(ui::GrenadeMarkerRect({x, 1.0f, -x}, rect, 540, camera, &mn, &mx));
    CHECK(mx.x - mn.x == mx.y - mn.y && mx.x - mn.x >= 12.0f);
    const glm::vec2 c = ui::WorldToWindow({x, 1.0f, -x}, camera, rect, 540);
    CHECK(glm::distance((mn + mx) * 0.5f, c) <= 2.0f);
  }

  const auto vertices = [&](const tactics::TeamVisibility* vis) {
    BeginFrame(960.0f, 540.0f);
    ui::DrawGrenadeMarkers(game, Team::Blue, rect, 540, camera, vis);
    const int count = ImGui::GetBackgroundDrawList()->VtxBuffer.Size;
    ImGui::EndFrame();
    return count;
  };
  const tactics::TeamVisibility fog = game.ComputeVisibility(Team::Blue);
  CHECK(vertices(&fog) > 0);
  snap.grenades.clear();  // Detonated: no linger.
  CHECK(game.ImportState(snap));
  CHECK(vertices(&fog) == 0);
}

// The shared match HUD leaves ImGui's style stack as it found it, thermal
// style on or off (the playable preview asserted "missing PopStyleColor").
void TestMatchHudBalancesStyleStack() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  for (const bool thermal : {false, true}) {
    BeginFrame(960.0f, 540.0f);
    ui::MatchPaneParams pane;
    pane.game = &game;
    pane.team = Team::Blue;
    pane.rect = ui::PaneRect{0, 960};
    pane.camera = &camera;
    pane.planning = true;
    ui::MatchHudParams params;
    params.panes = &pane;
    params.paneCount = 1;
    params.windowHeight = 540;
    params.thermal = thermal;
    CHECK(ui::StyleStackDepth() == 0);
    ui::DrawMatchHud(params);
    CHECK(ui::StyleStackDepth() == 0);
    ImGui::EndFrame();
  }
}

// Hit area == drawn tracker rectangle: edges/corners hit, just outside misses,
// overlap goes to the figure nearest the camera.
void TestTrackerRectHitTesting() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  const auto& units = game.GetScene().units;
  const Unit& u = units[1];
  glm::vec2 mn, mx;
  CHECK(ui::FigureTrackerRect(u, camera, rect, 540, &mn, &mx));
  const glm::vec2 c = (mn + mx) * 0.5f;
  const std::vector<Unit> only{u};
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, c) == u.id);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, mn) == u.id);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, mx) == u.id);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, glm::vec2(mn.x, mx.y)) == u.id);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, glm::vec2(mx.x, mn.y)) == u.id);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, mn - glm::vec2(1.0f, 0.0f)) == -1);
  CHECK(ui::PickFigureByTracker(only, camera, rect, 540, mx + glm::vec2(0.0f, 1.0f)) == -1);
  // Dead figures are not hittable.
  Unit dead = u;
  dead.alive = false;
  CHECK(ui::PickFigureByTracker({dead}, camera, rect, 540, c) == -1);
  // Overlap: a nearer figure at the same screen spot wins regardless of order.
  Unit near = u, far = u;
  near.id = 10;
  far.id = 11;
  const glm::vec3 toCam = glm::normalize(camera.Position() - u.position);
  near.position = u.position + toCam * 1.0f;
  far.position = u.position - toCam * 1.0f;
  glm::vec2 nmn, nmx;
  CHECK(ui::FigureTrackerRect(near, camera, rect, 540, &nmn, &nmx));
  const glm::vec2 p = (nmn + nmx) * 0.5f;
  CHECK(ui::PickFigureByTracker({far, near}, camera, rect, 540, p) == 10);
  CHECK(ui::PickFigureByTracker({near, far}, camera, rect, 540, p) == 10);
}

// Visual presets (issue #515): the Round panel's Visual button opens a
// popup with only Dark / Light, and a tap on the other preset reports it.
// Without a preset pointer (the visual goldens) there is no button.
void TestVisualPresetPopup() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  const ui::PaneRect rect{0, 960};
  ImGuiIO& io = ImGui::GetIO();
  const auto frame = [&](const bool* light) {
    BeginFrame(960.0f, 540.0f);
    ui::HudLayout layout;
    const ui::HudActions actions =
        ui::DrawHud(game, Team::Blue, true, rect, 540, camera, &layout, nullptr, nullptr, light);
    ImGui::EndFrame();
    return std::make_pair(actions, layout);
  };
  CHECK(frame(nullptr).second.FindButton("Visual") == nullptr);
  const bool dark = false;
  // Tap at `at` (press and release on separate frames, like a touch).
  const auto tap = [&](glm::vec2 at) {
    std::optional<bool> picked;
    io.AddMousePosEvent(at.x, at.y);
    frame(&dark);
    io.AddMouseButtonEvent(0, true);
    frame(&dark);
    io.AddMouseButtonEvent(0, false);
    if (auto a = frame(&dark).first.lightPreset) picked = a;
    if (auto a = frame(&dark).first.lightPreset) picked = a;
    return picked;
  };
  auto [actions, layout] = frame(&dark);
  const glm::vec2* visual = layout.FindButton("Visual");
  CHECK(visual != nullptr);
  CHECK(layout.FindButton("Light") == nullptr);  // Closed until tapped.
  if (!visual) return;
  CHECK(!tap(*visual).has_value());
  auto open = frame(&dark).second;
  const glm::vec2* light = open.FindButton("Light");
  const glm::vec2* darkButton = open.FindButton("Dark");
  CHECK(light != nullptr && darkButton != nullptr);
  if (!light || !darkButton) return;
  // The active preset is a no-op; the other one is reported.
  CHECK(!tap(*darkButton).has_value());
  const auto picked = tap(*light);
  CHECK(picked.has_value() && *picked);
  io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
  frame(&dark);
}

// Issue #540: the shared pane HUD (app + integration films) draws every
// panel -- trackers, Round panel, squad cards, timeline -- and the panel
// check names whichever one a frame is missing.
void TestPaneHudDrawsEveryPanel() {
  GameLogic game(ThreeBlueScene());
  gfx::OrbitCamera camera;
  tactics::TurnTimeline timeline;
  timeline.Reset(game);  // The Start tick.
  tactics::TimelinePlayback playback;
  const bool lightPreset = false;
  ui::PaneHudInput in;
  in.game = &game;
  in.team = Team::Blue;
  in.planning = true;
  in.rect = ui::PaneRect{0, 960};
  in.windowHeight = 540;
  in.camera = &camera;
  in.lightPreset = &lightPreset;
  in.squadPanel = true;
  in.squadForceCollapsed = false;
  in.timeline = &timeline;
  in.playback = &playback;
  in.statusText = "Opponent is ready.";
  in.leaveRoom = true;
  in.matchLog = ui::MatchLogInfo{true, "Saved debug-g1-x.json", false};
  ui::PaneHudResult result;
  for (int i = 0; i < 3; ++i) {  // Auto-resize windows settle over a couple of frames.
    BeginFrame(960.0f, 540.0f);
    result = ui::DrawPaneHud(in);
    ImGui::EndFrame();
  }
  CHECK(result.drawn.trackers == 4);  // Three own figures + the (unfogged) enemy.
  CHECK(result.drawn.roundPanel);
  CHECK(result.drawn.squadPanel);
  CHECK(result.drawn.timeline);
  CHECK(result.drawn.rotationDome);  // On by default, as in the app.
  CHECK(result.drawn.statusLine);
  CHECK(result.drawn.leaveRoom);
  CHECK(!result.leaveRoomPressed);
  CHECK(result.drawn.matchLog);
  CHECK(!result.downloadLogPressed);
  // The films move the cursor to it (`download_log` mid-match).
  CHECK(result.layout.FindButton("Download log") != nullptr);
  CHECK(result.squadLayout.cards.size() == 3);
  CHECK(result.layout.FindButton("Commit Round") != nullptr);
  CHECK(result.layout.FindButton("Live") != nullptr);  // Timeline buttons join the layout.
  CHECK(result.roundPanelBottom > 2.0f);
  CHECK(std::string(ui::MissingPaneHudPanel(in, result.drawn)).empty());

  ui::PaneHudPanels missing = result.drawn;
  missing.roundPanel = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "round panel");
  missing = result.drawn;
  missing.trackers = 3;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "figure trackers");
  missing = result.drawn;
  missing.squadPanel = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "squad panel");
  missing = result.drawn;
  missing.timeline = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "turn timeline");
  missing = result.drawn;
  missing.rotationDome = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "rotation dome");
  missing = result.drawn;
  missing.statusLine = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "net status line");
  missing = result.drawn;
  missing.leaveRoom = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "Leave room button");
  missing = result.drawn;
  missing.matchLog = false;
  CHECK(std::string(ui::MissingPaneHudPanel(in, missing)) == "Download log window");

  // A bundle in flight: "Preparing log...", no button to press.
  in.matchLog->preparing = true;
  BeginFrame(960.0f, 540.0f);
  result = ui::DrawPaneHud(in);
  ImGui::EndFrame();
  CHECK(result.drawn.matchLog);
  CHECK(result.layout.FindButton("Download log") == nullptr);

  // The app's debug-panel toggle turns the dome off.
  in.rotationDome = false;
  BeginFrame(960.0f, 540.0f);
  result = ui::DrawPaneHud(in);
  ImGui::EndFrame();
  CHECK(!result.drawn.rotationDome);
  CHECK(std::string(ui::MissingPaneHudPanel(in, result.drawn)).empty());
}

namespace {

std::vector<std::string> ReadLines(const std::string& relPath) {
  std::ifstream file(std::string(TBGWAF_SOURCE_DIR) + "/" + relPath);
  CHECK(file.good());
  std::vector<std::string> lines;
  for (std::string line; std::getline(file, line);) lines.push_back(line);
  return lines;
}

// The code part of a line (no // comment; good enough for main.cpp, which
// has no "//" inside the string literals these checks look at).
std::string CodeOf(const std::string& line) {
  const size_t comment = line.find("//");
  return comment == std::string::npos ? line : line.substr(0, comment);
}

}  // namespace

// Everything src/main.cpp draws during a frame besides ui::DrawMatchHud (ui::DrawPaneHud per pane), and
// why it is not in the shared pane HUD the integration films draw. Each
// site in main.cpp carries a `// app-only overlay: <key>` comment (on the
// line or up to four lines above); anything else that draws fails below.
struct AppOnlyOverlay {
  const char* key;
  const char* reason;
};
const AppOnlyOverlay kAppOnlyOverlays[] = {
    {"hud-only-figure-markers",
     "HUD-only render mode (HUD input tests): a stand-in for the skipped 3D scene; films "
     "render the scene"},
    {"resume-loading", "Resume screen before the match starts (the film draws it too)"},
    {"builder-editor", "Builder editor screen, not a match pane"},
    {"menu-screens", "menu screens, not a match pane (the film draws them via ui::DrawMenu)"},
    {"debug-panel", "debug panel (dev tool)"},
    {"server-memory-panel", "server memory plot, a debug-panel toggle (dev tool)"},
    {"debug-bomb-marker", "debug bomb marker (debug-panel tool)"},
    {"debug-grenade-aim", "debug camera-grenade aim preview (debug-panel tool)"},
    {"builder-game-panel", "builder hotseat games only, which are local (no server, no film)"},
};

// Issue #544: main.cpp must not draw a match-pane overlay outside the
// shared ui::DrawPaneHud (which the films call), unless the overlay is on
// the app-only list above -- the rotation dome was once drawn that way and
// the films silently lacked it.
void TestMainDrawsOverlaysOnlyThroughPaneHud() {
  const std::vector<std::string> lines = ReadLines("src/main.cpp");
  const std::regex drawSite(
      R"(\bDraw[A-Z]\w*\(|ImGui::Begin[A-Za-z]*\(|Get(Foreground|Background)DrawList\()");
  const std::regex tag(R"(// app-only overlay: ([a-z-]+))");
  std::set<std::string> known, used;
  for (const AppOnlyOverlay& overlay : kAppOnlyOverlays) known.insert(overlay.key);
  int matchHudCalls = 0;
  for (size_t i = 0; i < lines.size(); ++i) {
    const std::string code = CodeOf(lines[i]);
    if (!std::regex_search(code, drawSite)) continue;
    if (code.find("ui::DrawMatchHud(") != std::string::npos) {
      ++matchHudCalls;
      continue;
    }
    std::string key;
    for (size_t j = i + 1; j-- > 0 && i - j <= 4;) {
      std::smatch m;
      if (std::regex_search(lines[j], m, tag)) {
        key = m[1];
        break;
      }
    }
    if (key.empty() || !known.count(key)) {
      std::fprintf(stderr,
                   "src/main.cpp:%zu draws outside ui::DrawMatchHud (%s): move it into "
                   "src/ui/PaneHud.cpp, or tag it `// app-only overlay: <key>` and list the key "
                   "in kAppOnlyOverlays with the reason\n  %s\n",
                   i + 1, key.empty() ? "no app-only tag" : ("unknown key " + key).c_str(),
                   lines[i].c_str());
      CHECK(false && "unlisted overlay in src/main.cpp");
      continue;
    }
    used.insert(key);
  }
  CHECK(matchHudCalls == 1);
  for (const std::string& key : known) {
    if (!used.count(key)) std::fprintf(stderr, "kAppOnlyOverlays: stale key %s\n", key.c_str());
    CHECK(used.count(key));
  }
}

// Issue #544: the film must feed ui::DrawPaneHud everything the app feeds
// it (else a panel the app turns on stays off in the film), and the app's
// dome flag starts at the value the films use.
void TestFilmSetsEveryPaneHudInputTheAppSets() {
  const std::regex assign(R"(\b(mp|in)\.(\w+)\s*=[^=])");
  auto fields = [&](const std::string& path, const std::string& var) {
    std::set<std::string> out;
    for (const std::string& line : ReadLines(path)) {
      const std::string code = CodeOf(line);
      for (auto it = std::sregex_iterator(code.begin(), code.end(), assign);
           it != std::sregex_iterator(); ++it) {
        if ((*it)[1] == var) out.insert((*it)[2]);
      }
    }
    return out;
  };
  const std::set<std::string> app = fields("src/main.cpp", "mp");
  const std::set<std::string> film = fields("tests/visual/integration_visual_main.cpp", "in");
  CHECK(app.count("rotationDome") && app.count("statusText") && app.count("leaveRoom") &&
        app.count("matchLog"));
  for (const std::string& field : app) {
    if (!film.count(field)) {
      std::fprintf(stderr, "main.cpp sets PaneHudInput::%s; the film does not\n", field.c_str());
    }
    CHECK(film.count(field));
  }
  bool domeDefault = false;
  for (const std::string& line : ReadLines("src/main.cpp")) {
    if (line.find("bool showRotationDome = ui::kRotationDomeDefault;") != std::string::npos) {
      domeDefault = true;
    }
  }
  CHECK(domeDefault);
}

// Issue #544 (after #536): a Download log press starts its bundle through
// net::StartDebugBundle in both the app and the integration runner, so the
// filmed `download_log` presses take the app's route (context, socket,
// "why no server" reason); neither may build a DebugBundleRequest itself.
void TestDownloadLogPressIsShared() {
  for (const char* path : {"src/main.cpp", "tests/net/IntegrationRunner.cpp"}) {
    int starts = 0;
    for (const std::string& line : ReadLines(path)) {
      const std::string code = CodeOf(line);
      if (code.find("StartDebugBundle(press") != std::string::npos) ++starts;
      if (code.find("make_unique<tactics::net::DebugBundleRequest>") != std::string::npos ||
          code.find("make_unique<net::DebugBundleRequest>") != std::string::npos ||
          code.find("DebugClientHalf(") != std::string::npos) {
        std::fprintf(stderr, "%s builds a debug bundle itself: use net::StartDebugBundle\n  %s\n",
                     path, line.c_str());
        CHECK(false && "debug bundle started outside net::StartDebugBundle");
      }
    }
    if (starts != 1) std::fprintf(stderr, "%s: %d net::StartDebugBundle calls\n", path, starts);
    CHECK(starts == 1);
  }
  // The match's press comes from the pane HUD's button.
  bool pressed = false;
  for (const std::string& line : ReadLines("src/main.cpp")) {
    if (CodeOf(line).find("if (paneHud.downloadLogPressed) startDebugBundle(-1);") !=
        std::string::npos) {
      pressed = true;
    }
  }
  CHECK(pressed);
}

int main(int argc, char** argv) {
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::GetIO().IniFilename = nullptr;  // No imgui.ini churn in the build dir.
  const std::vector<TestCase> cases = {
      TBG_TEST(TestSelectedTrackerMarchingDashesTerminate),
      TBG_TEST(TestSquadPanelReportsCardLayout),
      TBG_TEST(TestSquadPanelCollapsedLayout),
      TBG_TEST(TestOpponentWarningLifetime),
      TBG_TEST(TestOpponentWarningDrawsAtProjectedSpot),
      TBG_TEST(TestTrackerRectHitTesting),
      TBG_TEST(TestOpponentWarningFollowsVisibleFigure),
      TBG_TEST(TestOpponentWarningAboveTrackerBox),
      TBG_TEST(TestDeadMarkLockAndUpdate),
      TBG_TEST(TestDeadTeammateTrackerIsCrossed),
      TBG_TEST(TestMatchHudBalancesStyleStack),
      TBG_TEST(TestTrackerRectBoundsRagdollPose),
      TBG_TEST(TestDeadMarkDrawnAfterLosingSight),
      TBG_TEST(TestSquadNumbersOnTrackers),
      TBG_TEST(TestGrenadeMarkers),
      TBG_TEST(TestVisualPresetPopup),
      TBG_TEST(TestPaneHudDrawsEveryPanel),
      TBG_TEST(TestMainDrawsOverlaysOnlyThroughPaneHud),
      TBG_TEST(TestFilmSetsEveryPaneHudInputTheAppSets),
      TBG_TEST(TestDownloadLogPressIsShared),
  };
  const bool ok = RunSelectedTests(argc, argv, cases);
  ImGui::DestroyContext();
  if (!ok) return 2;
  if (g_failures) {
    std::fprintf(stderr, "%d check(s) failed\n", g_failures);
    return 1;
  }
  std::printf("hud_tests passed\n");
  return 0;
}
