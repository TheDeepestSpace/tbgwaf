// HUD unit tests (PR #426): the figure/card tracker symbology and the squad
// panel, run headless against a real ImGui context (no GL -- draw lists are
// built but never rendered). Separate binary from the scenario suites; the
// end-to-end input tests live in src/tools/HudTestDriver.cpp and run the
// real app (ctest hud_input_*).

#include <unistd.h>

#include <cmath>
#include <cstdio>
#include <vector>

#include <imgui.h>

#include "game/GameLogic.h"
#include "game/Types.h"
#include "game/Unit.h"
#include "gfx/Camera.h"
#include "test_shard.h"
#include "test_util.h"
#include "ui/Hud.h"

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
    ui::DrawSquadPanel(game, Team::Blue, /*planning=*/true, rect, 540, camera,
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
  ui::DrawSquadPanel(game, Team::Blue, true, rect, 540, camera, /*forceCollapsed=*/true,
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
