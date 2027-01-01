// HUD unit tests (PR #426): the figure/card tracker symbology and the squad
// panel, run headless against a real ImGui context (no GL -- draw lists are
// built but never rendered). Separate binary from the scenario suites; the
// end-to-end input tests live in src/tools/HudTestDriver.cpp and run the
// real app (ctest hud_input_*).

#include <unistd.h>

#include <cfloat>
#include <cmath>
#include <optional>
#include <utility>
#include <cstdio>
#include <vector>

#include <imgui.h>

#include "game/Cover.h"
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

// Issue #539: the arrival cue promised at a planned spot (hover and placed)
// is what the figure actually does once the move executes there. Each case
// is its own small map (the same shapes as the arrival_cue_* scenarios).
tactics::Obstacle ArrivalBox(glm::vec2 center, glm::vec2 half, float base, float top,
                             bool leanable = false) {
  tactics::Obstacle o;
  o.bounds = tactics::AABB{glm::vec3(center.x - half.x, base, center.y - half.y),
                           glm::vec3(center.x + half.x, top, center.y + half.y)};
  o.leanable = leanable;
  return o;
}

struct ArrivalCueCase {
  const char* name;
  std::vector<tactics::Obstacle> obstacles;
  bool roof = false;  // Walkable slab on obstacles[0]'s top; blue starts up there.
  glm::vec3 start;
  glm::vec3 dest;
  tactics::ArrivalCueKind kind;
  bool left = false, right = false, over = false;
};

Scene ArrivalCueScene(const ArrivalCueCase& c) {
  Scene scene;
  scene.mapHalfExtent = 20.0f;
  scene.obstacles = c.obstacles;
  if (c.roof) {
    const tactics::AABB& b = c.obstacles[0].bounds;
    const float y = b.max.y + 0.05f;
    tactics::WalkSurface slab;
    slab.vertices = {{b.min.x, y, b.min.z}, {b.min.x, y, b.max.z}, {b.max.x, y, b.max.z},
                     {b.max.x, y, b.min.z}};
    scene.walkSurfaces.push_back(std::move(slab));
  }
  Unit blue;
  blue.id = 0;
  blue.team = Team::Blue;
  blue.position = c.start;
  scene.units.push_back(blue);
  Unit red;
  red.id = 1;
  red.team = Team::Red;
  red.position = glm::vec3(15.0f, 0.0f, 15.0f);
  scene.units.push_back(red);
  return scene;
}

void TestArrivalCueMatchesArrival() {
  using tactics::ArrivalCueKind;
  // Walls along z = 4 (the figure stands south of them, facing +z, so the
  // +x end is its left). Tall = stands (no peek over), low = crouch.
  const auto tallLong = ArrivalBox({-3.0f, 4.0f}, {3.0f, 0.4f}, 0.0f, 2.0f);
  const auto lowLong = ArrivalBox({-3.0f, 4.0f}, {3.0f, 0.4f}, 0.0f, 1.0f);
  const auto tallShort = ArrivalBox({0.0f, 4.0f}, {0.7f, 0.4f}, 0.0f, 2.0f);
  const auto lowShort = ArrivalBox({0.0f, 4.0f}, {0.7f, 0.4f}, 0.0f, 1.0f);
  const glm::vec3 east(3.0f, 0.0f, -2.5f), west(-2.5f, 0.0f, -2.5f);
  const glm::vec3 corner(-0.5f, 0.0f, 3.1f), otherCorner(-5.5f, 0.0f, 3.1f);
  const glm::vec3 mid(-3.0f, 0.0f, 3.1f), shortMid(0.0f, 0.0f, 3.1f);
  const ArrivalCueCase cases[] = {
      {"left", {tallLong}, false, east, corner, ArrivalCueKind::Peek, true, false, false},
      {"right", {tallLong}, false, west, otherCorner, ArrivalCueKind::Peek, false, true, false},
      {"left+right", {tallShort}, false, east, shortMid, ArrivalCueKind::Peek, true, true, false},
      {"over", {lowLong}, false, east, mid, ArrivalCueKind::Peek, false, false, true},
      {"over+left", {lowLong}, false, east, corner, ArrivalCueKind::Peek, true, false, true},
      {"over+right", {lowLong}, false, west, otherCorner, ArrivalCueKind::Peek, false, true, true},
      {"over+left+right", {lowShort}, false, east, shortMid, ArrivalCueKind::Peek, true, true, true},
      {"lean", {tallLong}, false, east, mid, ArrivalCueKind::Lean},
      // Window: a leanable sill under a lintel, between tall jambs.
      {"window",
       {ArrivalBox({-3.5f, 4.0f}, {1.5f, 0.2f}, 0.0f, 3.0f),
        ArrivalBox({3.5f, 4.0f}, {1.5f, 0.2f}, 0.0f, 3.0f),
        ArrivalBox({0.0f, 4.0f}, {2.0f, 0.2f}, 0.0f, 1.0f, true),
        ArrivalBox({0.0f, 4.0f}, {2.0f, 0.2f}, 2.2f, 3.0f)},
       false, east, glm::vec3(0.0f, 0.0f, 3.3f), ArrivalCueKind::Window},
      // Roof ledge: a leanable parapet on a roof, open sky above.
      {"ledge",
       {ArrivalBox({0.0f, 0.0f}, {3.0f, 3.0f}, 0.0f, 3.0f),
        ArrivalBox({0.0f, 2.8f}, {3.0f, 0.2f}, 3.0f, 4.05f, true)},
       true, glm::vec3(1.5f, 3.05f, -1.5f), glm::vec3(0.0f, 3.05f, 2.1f), ArrivalCueKind::Ledge},
      {"open", {tallLong}, false, east, glm::vec3(0.5f, 0.0f, 0.5f), ArrivalCueKind::None},
  };
  for (const ArrivalCueCase& c : cases) {
    std::printf("  arrival cue case: %s\n", c.name);
    const auto expected = [&](const tactics::ArrivalCue& cue) {
      return cue.kind == c.kind && cue.peekLeft == c.left && cue.peekRight == c.right &&
             cue.peekOver == c.over;
    };
    GameLogic game(ArrivalCueScene(c));
    game.ClickUnit(0, Team::Blue);
    game.ChooseMove();
    CHECK(ui::ArrivalCueMarks(game, Team::Blue).empty());  // Nothing hovered or placed yet.

    // Hover: the cue sits on the preview's end, classified there.
    game.HoverGround(c.dest, Team::Blue);
    CHECK(game.MovePreviewValid());
    if (!game.MovePreviewValid()) continue;
    const glm::vec3 previewEnd = game.MovePreviewPath().back();
    const std::vector<ui::ArrivalCueMark> hover = ui::ArrivalCueMarks(game, Team::Blue);
    CHECK(hover.size() == (c.kind == ArrivalCueKind::None ? 0u : 1u));
    if (!hover.empty()) {
      CHECK(hover[0].hover);
      CHECK(expected(hover[0].cue));
      CHECK(glm::distance(hover[0].feet, previewEnd) < 1e-5f);
    }
    // The other pane never shows this figure's cue.
    CHECK(ui::ArrivalCueMarks(game, Team::Red).empty());

    // Tap-to-place: the placed leg end keeps the same cue.
    game.ClickGround(c.dest, Team::Blue);
    const Unit* mover = game.FindUnit(0);
    CHECK(mover->plan.type == tactics::PlannedActionType::Move);
    if (mover->plan.movePath.empty()) continue;
    const glm::vec3 placedEnd = mover->plan.movePath.back();
    CHECK(glm::distance(placedEnd, previewEnd) < 1e-5f);
    bool placedSeen = false;
    for (const ui::ArrivalCueMark& m : ui::ArrivalCueMarks(game, Team::Blue)) {
      if (m.hover || glm::distance(m.feet, placedEnd) > 1e-5f) continue;
      placedSeen = true;
      CHECK(expected(m.cue));
    }
    CHECK(placedSeen == (c.kind != ArrivalCueKind::None));

    // Execute, then compare with what the figure does on arrival.
    game.FinishMovePlan();
    CHECK(ui::ArrivalCueMarks(game, Team::Blue).empty());  // Only while placing.
    game.ClickUnit(1, Team::Red);
    game.ChoosePass();
    game.CommitRound();
    for (int i = 0; i < 400 && game.Mode() == tactics::InputMode::Executing; ++i) {
      game.Update(0.05f);
    }
    CHECK(game.Mode() == tactics::InputMode::AwaitingSelection);
    game.Update(0.5f);  // Settle the cover pose classification.
    const Unit* arrived = game.FindUnit(0);
    CHECK(glm::distance(arrived->position, placedEnd) < 1e-3f);
    game.ClickUnit(0, Team::Blue);
    bool left = false, right = false, over = false;
    for (const tactics::PeekOption& o : game.PeekOptionsForSelected()) {
      left |= o.side == 0;
      right |= o.side == 1;
      over |= o.side == tactics::kPeekOver;
    }
    switch (c.kind) {
      case ArrivalCueKind::Window:
      case ArrivalCueKind::Ledge: CHECK(arrived->coverTileKind == 3); break;
      case ArrivalCueKind::Peek:
      case ArrivalCueKind::Lean:
        CHECK(arrived->coverTileKind == 1 || arrived->coverTileKind == 2);
        // The action menu offers exactly the peeks the cue showed.
        CHECK(left == c.left && right == c.right && over == c.over);
        break;
      case ArrivalCueKind::None:
        CHECK(arrived->coverTileKind == 0);
        CHECK(!left && !right && !over);
        break;
    }
  }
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
      TBG_TEST(TestArrivalCueMatchesArrival),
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
