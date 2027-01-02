#pragma once

// One pane's whole in-match HUD (issue #540), the single draw path shared by
// the interactive app (src/main.cpp) and the filmed integration scenarios
// (tests/visual/integration_visual_main.cpp), so the films can never drift
// from what a player sees again. Draws, in order:
//   1. figure trackers   (ui::DrawFigureTrackers), opponent warnings and
//                         grenade markers
//   2. HUD               (ui::DrawHud: Round / Game Over panel, floating
//                         action menu, team label, Visual button)
//   3. squad panel       (ui::DrawSquadPanel; only when `squadPanel`)
//   4. turn timeline     (ui::DrawTimeline; only when a timeline is given)
//   5. rotation dome     (ui::DrawRotationDome; `rotationDome`, default on)
//   6. net status line   (server mode: RemoteClient::StatusText(), if any)
//   7. Leave room button (web client that entered the match from the menu)
//   8. Download log      (server mode: the match's debug bundle, issue #532)
// Everything the player sees over a gameplay pane goes through here; what
// src/main.cpp still draws on its own is listed, with the reason, in
// tests/hud_tests.cpp (kAppOnlyOverlays), which fails on anything else.
// Const w.r.t. the game / timeline: every press comes back in PaneHudResult
// for the caller to apply (only a rotation-dome drag writes `camera`). Must run between ImGui::NewFrame() and Render().

#include <functional>
#include <optional>
#include <string>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "gfx/Camera.h"
#include "ui/Hud.h"

namespace ui {

// The in-match "Download log" window (issue #532), right edge above the dome.
struct MatchLogInfo {
  bool trouble = false;   // tactics::net::MatchLogTrouble: show the hint, louder.
  std::string status;     // Last save ("Saved debug-....json"); empty = none.
  bool preparing = false; // A bundle is in flight: "Preparing log..." instead of the button.
};

// The app's "Rotation dome" debug-panel flag starts on (issue #298); callers
// without a debug panel (the films) use this value.
inline constexpr bool kRotationDomeDefault = true;

struct PaneHudInput {
  const tactics::GameLogic* game = nullptr;  // What the pane shows (live or replay).
  tactics::Team team = tactics::Team::Blue;
  bool planning = false;  // Plan input open for this pane (not executing / replay / locked).
  PaneRect rect;
  int windowHeight = 0;
  gfx::OrbitCamera* camera = nullptr;  // Rotation dome drags rotate it.
  double time = 0.0;  // Seconds; animates trackers and card frames.
  const tactics::TeamVisibility* visibility = nullptr;  // Pane fog; null = fog off.
  const NetHudInfo* net = nullptr;                      // Server mode commit handshake.
  const bool* lightPreset = nullptr;                    // Visual button (null = none).
  bool squadPanel = false;  // The pane has a human squad owner (see main.cpp).
  std::optional<bool> squadForceCollapsed;  // Headless callers: pin collapse...
  std::optional<int> squadForceHoverUnit;   // ... and card hover.
  const tactics::TurnTimeline* timeline = nullptr;
  const tactics::TimelinePlayback* playback = nullptr;  // Required with `timeline`.
  bool rotationDome = kRotationDomeDefault;
  bool domeBlackHot = false;  // Black-hot thermal view: the dome's dark green.
  int paneId = 0;             // Per-pane ImGui window ids (dome).
  std::string statusText;     // Net status line, bottom centre; empty = none.
  bool leaveRoom = false;     // "Leave room" button, top-left.
  std::optional<MatchLogInfo> matchLog;  // Download log window; unset = none.
};

// Which panels actually drew something this frame (a panel the game shows
// that a caller fails to draw is a bug; see ExpectedPaneHudPanels).
struct PaneHudPanels {
  int trackers = 0;         // Figure trackers drawn.
  bool roundPanel = false;  // Round panel, or the Game Over panel.
  bool squadPanel = false;  // Squad window begun (cards or collapsed title bar).
  bool timeline = false;    // Timeline strip window.
  bool rotationDome = false;
  bool statusLine = false;
  bool leaveRoom = false;
  bool matchLog = false;
};

struct PaneHudResult {
  HudActions hud;
  SquadPanelActions squad;
  TimelineActions timeline;
  HudLayout layout;            // HUD + timeline buttons drawn this frame.
  SquadPanelLayout squadLayout;
  float roundPanelBottom = 2.0f;  // Round panel's bottom edge (unchanged at game over).
  bool leaveRoomPressed = false;
  bool downloadLogPressed = false;  // The caller starts the bundle (main.cpp: startDebugBundle).
  PaneHudPanels drawn;
};

PaneHudResult DrawPaneHud(const PaneHudInput& in);

// --- The whole match screen: one DrawPaneHud per pane ---
using MatchPaneParams = PaneHudInput;

struct MatchHudParams {
  const MatchPaneParams* panes = nullptr;
  int paneCount = 0;
  int windowHeight = 0;  // Overrides each pane's windowHeight.
  bool thermal = false;  // Sensor-green HUD style, pushed for the draws below.
  bool thermalBlackHot = false;
};

// Draws every pane through DrawPaneHud, then the pane divider (two panes).
// Pushes/pops the thermal style around it. `apply`, when given, is called
// right after each pane is drawn with that pane's presses.
void DrawMatchHud(const MatchHudParams& params,
                  const std::function<void(int pane, const PaneHudResult&)>& apply = {});

// The panels DrawPaneHud must draw for `in`, from the game state alone (not
// from what was drawn): the HUD and round/game-over panel always; trackers
// when a living figure the pane shows projects inside the pane; the squad
// panel when enabled and the team has figures; the timeline once it has a
// tick; the rotation dome, status line, Leave room and Download log when
// asked for.
// Returns a short reason naming the first missing panel, or empty.
const char* MissingPaneHudPanel(const PaneHudInput& in, const PaneHudPanels& drawn);

}  // namespace ui
