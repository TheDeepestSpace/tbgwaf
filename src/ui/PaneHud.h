#pragma once

// One pane's whole in-match HUD (issue #540), the single draw path shared by
// the interactive app (src/main.cpp) and the filmed integration scenarios
// (tests/visual/integration_visual_main.cpp), so the films can never drift
// from what a player sees again. Draws, in order:
//   1. figure trackers   (ui::DrawFigureTrackers)
//   2. HUD               (ui::DrawHud: Round / Game Over panel, floating
//                         action menu, team label, Visual button)
//   3. squad panel       (ui::DrawSquadPanel; only when `squadPanel`)
//   4. turn timeline     (ui::DrawTimeline; only when a timeline is given)
// Const w.r.t. the game / timeline: every press comes back in PaneHudResult
// for the caller to apply. Must run between ImGui::NewFrame() and Render().

#include <optional>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "gfx/Camera.h"
#include "ui/Hud.h"

namespace ui {

struct PaneHudInput {
  const tactics::GameLogic* game = nullptr;  // What the pane shows (live or replay).
  tactics::Team team = tactics::Team::Blue;
  bool planning = false;  // Plan input open for this pane (not executing / replay / locked).
  PaneRect rect;
  int windowHeight = 0;
  const gfx::OrbitCamera* camera = nullptr;
  double time = 0.0;  // Seconds; animates trackers and card frames.
  const tactics::TeamVisibility* visibility = nullptr;  // Pane fog; null = fog off.
  const NetHudInfo* net = nullptr;                      // Server mode commit handshake.
  const bool* lightPreset = nullptr;                    // Visual button (null = none).
  bool squadPanel = false;  // The pane has a human squad owner (see main.cpp).
  std::optional<bool> squadForceCollapsed;  // Headless callers: pin collapse...
  std::optional<int> squadForceHoverUnit;   // ... and card hover.
  const tactics::TurnTimeline* timeline = nullptr;
  const tactics::TimelinePlayback* playback = nullptr;  // Required with `timeline`.
};

// Which panels actually drew something this frame (a panel the game shows
// that a caller fails to draw is a bug; see ExpectedPaneHudPanels).
struct PaneHudPanels {
  int trackers = 0;         // Figure trackers drawn.
  bool roundPanel = false;  // Round panel, or the Game Over panel.
  bool squadPanel = false;  // Squad window begun (cards or collapsed title bar).
  bool timeline = false;    // Timeline strip window.
};

struct PaneHudResult {
  HudActions hud;
  SquadPanelActions squad;
  TimelineActions timeline;
  HudLayout layout;            // HUD + timeline buttons drawn this frame.
  SquadPanelLayout squadLayout;
  float roundPanelBottom = 2.0f;  // Round panel's bottom edge (unchanged at game over).
  PaneHudPanels drawn;
};

PaneHudResult DrawPaneHud(const PaneHudInput& in);

// The panels DrawPaneHud must draw for `in`, from the game state alone (not
// from what was drawn): the HUD and round/game-over panel always; trackers
// when a living figure the pane shows projects inside the pane; the squad
// panel when enabled and the team has figures; the timeline once it has a
// tick. Returns a short reason naming the first missing panel, or empty.
const char* MissingPaneHudPanel(const PaneHudInput& in, const PaneHudPanels& drawn);

}  // namespace ui
