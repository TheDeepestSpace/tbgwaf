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
#include <vector>

#include <imgui.h>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "game/Unit.h"
#include "gfx/Camera.h"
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
}

int main(int argc, char** argv) {
  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::GetIO().IniFilename = nullptr;  // No imgui.ini churn in the build dir.
  const std::vector<TestCase> cases = {
      TBG_TEST(TestSelectedTrackerMarchingDashesTerminate),
      TBG_TEST(TestSquadPanelReportsCardLayout),
      TBG_TEST(TestSquadPanelCollapsedLayout),
      TBG_TEST(TestTrackerRectHitTesting),
      TBG_TEST(TestVisualPresetPopup),
      TBG_TEST(TestPaneHudDrawsEveryPanel),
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
