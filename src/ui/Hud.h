#pragma once

// Per-pane HUD shared by the interactive app (src/main.cpp) and the headless
// visual scenario runner (tests/visual), so screenshots/videos show exactly
// the UI a player sees. Must be called between ImGui::NewFrame() and
// ImGui::Render(). Const w.r.t. the game: button presses are reported back
// via HudActions for the caller to apply.

#include <cstddef>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <glm/glm.hpp>
#include <imgui.h>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "gfx/AmbientOcclusion.h"
#include "gfx/Camera.h"
#include "gfx/Mesh.h"

namespace ui {

constexpr int kPaneCount = 2;

// Pane 0 is the left half of the visual runner's window (Blue), pane 1 the
// right half (Red). Arbitrary but fixed.
inline tactics::Team PaneTeam(int pane) {
  return pane == 0 ? tactics::Team::Blue : tactics::Team::Red;
}
inline const char* TeamName(tactics::Team team) {
  return team == tactics::Team::Blue ? "Blue" : "Red";
}

// Horizontal extent of one team's view within the ImGui display.
struct PaneRect {
  int x = 0;
  int width = 0;
};

inline PaneRect ComputePaneRect(int pane, int windowWidth) {
  const int leftWidth = windowWidth / 2;
  if (pane == 0) return PaneRect{0, leftWidth};
  return PaneRect{leftWidth, windowWidth - leftWidth};
}

// Projects a world point to top-left-origin window pixels, as seen through
// `camera` rendered into `rect` (full window height `windowHeight`).
glm::vec2 WorldToWindow(const glm::vec3& world, const gfx::OrbitCamera& camera,
                        const PaneRect& rect, int windowHeight);

struct HudActions {
  bool newMatch = false;
  bool commit = false;
  bool move = false;
  bool shoot = false;
  bool pass = false;
  bool throwGrenade = false;  // Throw: enter throw targeting.
  bool cancel = false;
  bool done = false;
  // Multi-action turns (issue #399): "Then..." pressed on the action menu;
  // route to GameLogic::ChooseThen.
  bool then = false;
  // Free-aim (issue #129): Fire confirms the placed aim point.
  bool fire = false;
  // Tactical peek (issue #291): set to the corner side (0 left / 1 right)
  // when a Peek button was pressed; route to GameLogic::ChoosePeek.
  std::optional<int> peek;
  // Multi-shot bursts (issue #138): set when the player dragged the shot
  // bar to a new level this frame; route to GameLogic::SetPlannedShotCount.
  std::optional<int> shots;
  // Set when the pane's Playbook view edited its team's squad-wide reaction
  // table; a config edit, not a turn action.
  std::optional<tactics::SquadPlaybook> playbook;
  // Visual preset picked in the Round panel's Visual popup (issue #515):
  // false = Dark, true = Light. Set only on the frame the choice changes.
  std::optional<bool> lightPreset;
};

// Window-space centers of the HUD buttons actually drawn this frame, keyed
// by their visible label ("Move", "Shoot", "Cancel", "Commit Round", ...).
// Lets the visual scenario runner aim its click marker at the real button a
// player would press.
struct HudLayout {
  std::vector<std::pair<std::string, glm::vec2>> buttons;

  const glm::vec2* FindButton(const char* label) const {
    for (const auto& entry : buttons) {
      if (entry.first == label) return &entry.second;
    }
    return nullptr;
  }
};

// Server-authoritative play only: the commit handshake state the HUD cannot
// read off the local GameLogic mirror (the mode stays "planning" until the
// opponent commits too and the server runs the round).
struct NetHudInfo {
  bool committed = false;  // Our commit is sent/accepted: planning is locked.
  bool peerReady = false;  // The opponent has committed.
};

// Draws `team`'s view of the HUD inside `rect`: the Round / Game Over panel,
// the floating action menu (when `team` has a figure mid-selection), and the
// team label. Both teams plan simultaneously, so every pane is always live;
// `planning` is false while a round executes or the peer sync is pending.
// When `layout` is non-null it is filled with this frame's button positions.
// When `roundPanelBottom` is non-null it receives the Round panel's bottom edge
// (follows collapse); untouched if the panel isn't drawn (game over).
// `net` (server mode only) greys the Commit button once this side committed
// and shows the waiting/ready line under it.
// `lightPreset` (issue #515; null = no button, as in the visual goldens):
// the active visual preset. A "Visual" button on the Commit row opens a
// small popup offering only Dark / Light; a pick is reported through
// HudActions::lightPreset (the caller applies it).
HudActions DrawHud(const tactics::GameLogic& game, tactics::Team team, bool planning,
                   const PaneRect& rect, int windowHeight, const gfx::OrbitCamera& camera,
                   HudLayout* layout = nullptr, float* roundPanelBottom = nullptr,
                   const NetHudInfo* net = nullptr, const bool* lightPreset = nullptr);

// The Visual popup's body: touch-sized Dark / Light buttons, the active one
// highlighted. Returns true (and updates `lightPreset`) when a different
// preset was pressed. Their centers go into `layout` when non-null.
bool DrawVisualPresetButtons(bool& lightPreset, HudLayout* layout = nullptr);

// Figure state symbology (replaces the old 3D ground rings): a 2D
// drone-tracker box over each own figure, sized from its projected
// screen-space extent (floored so far figures still read), all green and
// told apart by shape / brightness / motion:
//   Pending   -- needs orders: dim corner brackets only, slow pulse.
//   Selected  -- bright brackets + marching dashed outline.
//   Confirmed -- plan set: solid steady full frame, plus a small tag off
//                the box's top-right corner with the planned order's glyph.
// The squad cards' frames mirror the same three states.
enum class FigureTrackerState { Pending, Selected, Confirmed };

// One figure's tracker into the background draw list (over the 3D scene,
// under HUD windows), clipped to the pane. `animate` drives the pulse and
// the marching dashes from `time` (seconds); off, both hold still.
void DrawFigureTracker(const tactics::Unit& unit, FigureTrackerState state, bool animate,
                       double time, const PaneRect& rect, int windowHeight,
                       const gfx::OrbitCamera& camera, int squadNumber = 0);

// The exact screen rectangle (window pixels, the one DrawFigureTracker
// draws: the projected bounds of the figure's posed model or ragdoll, padded,
// floored, pixel-snapped, clamped to the pane) for `unit`.
// False when the figure is behind the camera or entirely off the pane.
bool FigureTrackerRect(const tactics::Unit& unit, const gfx::OrbitCamera& camera,
                       const PaneRect& rect, int windowHeight, glm::vec2* outMin,
                       glm::vec2* outMax);

// Hit-test: the id of the figure in `units` whose drawn tracker rectangle
// contains `point` (window pixels, edges inclusive), or -1. Callers filter
// `units` to the figures actually shown. Overlap rule: the figure nearest
// the camera wins; ties go to the rectangle whose centre is closest to the
// point, then to the lowest id.
int PickFigureByTracker(const std::vector<tactics::Unit>& units, const gfx::OrbitCamera& camera,
                        const PaneRect& rect, int windowHeight, glm::vec2 point);

// Trackers for `team`'s living figures in its own pane, numbered 1, 2, 3 ...
// in squad card order at their top-left corner, plus a Pending box
// over every seen living enemy figure (`visibility` is the pane team's
// fog-of-war set; null means fog is off and every enemy is seen). The
// Selected/Confirmed symbology only shows while `planning`; otherwise
// (round executing / replay showing) every box -- own and enemy -- is the
// static Pending style.
void DrawFigureTrackers(const tactics::GameLogic& game, tactics::Team team, bool planning,
                        const PaneRect& rect, int windowHeight, const gfx::OrbitCamera& camera,
                        double time, const tactics::TeamVisibility* visibility = nullptr);

// Warning triangle size in screen pixels: an odd width, so the 3 px "!"
// cutout sits exactly on the centre column.
constexpr float kWarningWidth = 25.0f;
constexpr float kWarningHeight = 22.0f;

// Screen-space centre of the warning triangle for an opponent figure at
// `position` (feet): centred over the figure, just above its tracker box,
// clamped inside the pane and snapped so the icon's edges are whole pixels;
// false when behind the camera. Shared by DrawOpponentWarnings and the
// visual runner's "is it drawn there" check.
bool OpponentWarningCenter(const glm::vec3& position, const PaneRect& rect, int windowHeight,
                           const gfx::OrbitCamera& camera, glm::vec2* center);

// Warning triangles (issue #491): one screen-space icon per opponent figure
// (GameLogic::OpponentWarnings: the live figure while in view, else its
// last-seen spot), re-projected every frame, fixed on-screen size, drawn into
// the background draw list so it never takes input. One solid rounded
// triangle in the tracker green with the "!" cut out (the scene shows
// through). A spot outside the pane is clamped to the pane edge; a spot
// behind the camera is hidden. `visibility` as for DrawFigureTrackers.
void DrawOpponentWarnings(const tactics::GameLogic& game, tactics::Team team,
                          const PaneRect& rect, int windowHeight,
                          const gfx::OrbitCamera& camera,
                          const tactics::TeamVisibility* visibility = nullptr);

// Dead-figure marks (GameLogic::DeadMarks): an X'd tracker rectangle around
// each dead teammate's body (with its squad number) and around each dead
// opponent's body as last seen.
// Background draw list (no input); drawn by DrawFigureTrackers.
void DrawDeadFigureMarks(const tactics::GameLogic& game, tactics::Team team,
                         const PaneRect& rect, int windowHeight,
                         const gfx::OrbitCamera& camera,
                         const tactics::TeamVisibility* visibility = nullptr);

// Entries on ImGui's style colour + style var stacks right now. Must be 0
// at the end of every frame (each HUD push popped); the app and the visual
// recorder check it.
int StyleStackDepth();

// Squad profile cards panel (issue #425): one press on a card this frame,
// reported back for the caller to apply (like HudActions). `Focus` is a
// click/tap on the card body: focus+orbit the camera on the figure (the
// double-click-on-figure treatment) and select it for planning; it is the
// only kind still live for a dead figure (focus its corpse) or while a
// round executes / a replay is showing. The other kinds mirror the floating
// action menu's buttons for the card's figure.
struct SquadCardAction {
  enum class Kind { Focus, Move, Shoot, Throw, Peek, Pass };
  int unitId = -1;
  Kind kind = Kind::Focus;
  int peekSide = 0;  // Peek only: 0 left / 1 right / kPeekOver.
};

struct SquadPanelActions {
  std::optional<SquadCardAction> card;
};

// Where the squad panel actually drew this frame, in window pixels, for
// callers that aim real input at it (the HUD input tests). `body` is the
// card's focus/tap area (above the order row), `order` each order button.
struct SquadPanelLayout {
  struct OrderButton {
    SquadCardAction::Kind kind = SquadCardAction::Kind::Focus;
    int peekSide = 0;
    glm::vec2 min{0.0f}, max{0.0f};
  };
  struct Card {
    int unitId = -1;
    glm::vec2 min{0.0f}, max{0.0f};  // Card body (tap-to-focus area).
    std::vector<OrderButton> orders;  // Empty while the row is greyed out.
  };
  std::vector<Card> cards;
  bool collapsed = false;
};

// Draws `team`'s squad panel (issue #425) bottom-left in `rect`, above the
// turn-timeline strip: a titled, collapsible window (like the Round panel)
// tagged with the phase -- PLANNING / LIVE / STANDBY / ENDED -- holding one
// fixed-size profile card per own-squad figure (dead included, greyed and
// struck through): HP bar on top, a full-body wireframe portrait (standing,
// arms at sides; gfx::BuildFigureRestPose), squad number top-left,
// weapon glyph bottom-right, and a bottom row of order icons (Move / Shoot /
// Throw / Peek L, over, R / Pass, on two rows) -- the same glyphs as the
// floating action menu. Cards carry no Done / Fire / Cancel: while the
// selected figure awaits a move destination or shoot target its card keeps
// that row, greyed out, and confirming / cancelling stay in the in-world
// flow (floating action menu, placed-target confirm button, keys).
// Hovering a card brightens its frame. The order row
// is live only while `planning`; otherwise (round executing / replay /
// commit locked, or a dead figure) it is shown greyed out -- the real-time
// HUD is the same cards at the same size; card clicks (focus) and hover
// stay live. Const w.r.t. the game: presses are
// reported back via SquadPanelActions.
// `time` (seconds) animates the card frames' pending pulse / selected
// marching dashes (FigureTrackerState).
// `forceCollapsed` / `forceHoverUnit` pin the collapse state and a card's
// hover for the headless visual runner, which has no real mouse; interactive
// callers leave them unset. `layout`, when given, is filled with where the
// cards and their order buttons were drawn this frame (SquadPanelLayout).
SquadPanelActions DrawSquadPanel(const tactics::GameLogic& game, tactics::Team team,
                                 bool planning, const PaneRect& rect, int windowHeight,
                                 std::optional<bool> forceCollapsed = std::nullopt,
                                 std::optional<int> forceHoverUnit = std::nullopt,
                                 double time = 0.0, SquadPanelLayout* layout = nullptr);

// Button presses on the turn-timeline strip (issue #143); like HudActions,
// reported back for the caller to apply to its TimelinePlayback.
struct TimelineActions {
  std::optional<int> seekTick;  // Unused by the HUD (scenarios seek by tick).
  std::optional<size_t> seekFrame;  // Handle dragged here: show that frame.
  bool togglePlay = false;      // Play/Pause pressed.
  bool toggleSpeed = false;     // Half-speed (0.5x) toggle pressed.
  bool live = false;            // Back to live (Live pressed / handle at right end).
};

// Draws the turn-timeline strip (issue #143) bottom-centered in `rect`: a
// Play/Pause button, a line with a circle at each turn boundary (Start, T1,
// T2, ...) and a draggable handle that moves freely along it but magnetizes
// to a circle when released/dragged near one, and a "Live" toggle that shows
// pushed in while the live game is showing (handle parked at the right end).
// Dragging the handle to the right end locks Live. Touch-friendly (tall frame padding, wide grab), and
// anchored to the pane's bottom edge so it stays clear of the floating
// action menu and the Round panel. Const w.r.t. the timeline/playback:
// presses are reported back via TimelineActions.
TimelineActions DrawTimeline(const tactics::TurnTimeline& timeline,
                             const tactics::TimelinePlayback& playback, tactics::Team team,
                             const PaneRect& rect, int windowHeight,
                             HudLayout* layout = nullptr);

// Screen box of an in-flight grenade's marker: always square, the projected
// sphere plus a small margin. False when behind the camera or off the pane.
bool GrenadeMarkerRect(const glm::vec3& position, const PaneRect& rect, int windowHeight,
                       const gfx::OrbitCamera& camera, glm::vec2* outMin, glm::vec2* outMax);

// Screen-space centre of the warning triangle above a grenade marker box.
glm::vec2 GrenadeWarningCenter(const glm::vec2& boxMin, const glm::vec2& boxMax,
                               const PaneRect& rect, int windowHeight);

// Corner brackets around every grenade in GameLogic::GrenadeMarkers, plus the
// warning triangle above an enemy's. `visibility` only selects fog on/off.
void DrawGrenadeMarkers(const tactics::GameLogic& game, tactics::Team team, const PaneRect& rect,
                        int windowHeight, const gfx::OrbitCamera& camera,
                        const tactics::TeamVisibility* visibility = nullptr);

// --- The in-match HUD, shared by the interactive app and the visual runner ---
// One pane's worth of in-match HUD input. Everything the app alone owns (menu,
// debug panel, builder, server memory, leave room, net status, debug
// bomb/grenade markers, rotation dome) stays outside DrawMatchHud.
struct MatchPaneParams {
  const tactics::GameLogic* game = nullptr;  // The state this pane shows.
  tactics::Team team = tactics::Team::Blue;
  PaneRect rect;
  const gfx::OrbitCamera* camera = nullptr;
  bool planning = false;  // Figure symbology / HUD buttons live.
  double time = 0.0;      // Animation clock (the visual runner pins 0).
  // The pane team's fog-of-war set; null means fog is off (everything seen).
  const tactics::TeamVisibility* visibility = nullptr;
  HudLayout* hudLayout = nullptr;     // Filled with button positions.
  float* roundPanelBottom = nullptr;  // Receives the Round panel's bottom edge.
  const NetHudInfo* net = nullptr;
  // Visual preset button (see DrawHud); null means no button.
  const bool* lightPreset = nullptr;
  // Squad cards panel (off by default; see DrawSquadPanel).
  bool squadPanel = false;
  std::optional<bool> squadForceCollapsed;
  std::optional<int> squadForceHoverUnit;
  SquadPanelLayout* squadLayout = nullptr;
  // Timeline strip; drawn only when both are set.
  const tactics::TurnTimeline* timeline = nullptr;
  const tactics::TimelinePlayback* playback = nullptr;
};

// What the player pressed in one pane this frame, for the caller to apply.
struct MatchPaneActions {
  HudActions hud;
  std::optional<SquadPanelActions> squad;  // Set only when the panel was drawn.
  std::optional<TimelineActions> timeline;  // Set only when the strip was drawn.
};

struct MatchHudParams {
  const MatchPaneParams* panes = nullptr;
  int paneCount = 0;
  int windowHeight = 0;
  bool thermal = false;  // Sensor-green HUD style, pushed for the draws below.
  bool thermalBlackHot = false;
};

// Draws the whole in-match HUD: per pane the figure trackers, opponent
// warning triangles, grenade markers, HUD, squad panel and timeline, then the pane divider
// (two panes). Pushes/pops the thermal style around it. `apply`, when given,
// is called right after each pane is drawn with that pane's presses.
void DrawMatchHud(const MatchHudParams& params,
                  const std::function<void(int pane, const MatchPaneActions&)>& apply = {});

// Interactive-app-only debug panel (render toggles + FPS). Not called by the
// visual runner. `fps` is a smoothed frames-per-second value; `top` is the
// window-space y to place the panel at (just below the Round panel).
// The extra metrics: `frameMs` last frame time, `fovMs` time spent in the
// visibility (FOV-cone) computation, and `stats`
// draw-call/vertex/triangle counters for the frame.
// The AO sliders (shown while the thermal view is on) tune the thermal
// contact shading live: reach in world units, darkening strength, samples
// per ray, and blur half-width (see gfx::AmbientOcclusionSettings).
// `thermalFovAlpha` is the FOV tint opacity used while the thermal view is on.
// Debug-bomb controls (issue #350), shown inside the debug panel. In:
// `placed`/`armed` mirror the debug bomb each frame. In/out: `position` (world
// coordinates, edited in the panel; the app layer overwrites it with the
// placed bomb's), the radius and arm-time sliders. Out: one-frame request
// flags the app layer acts on and then clears -- place/move the bomb to
// `position` with `radius` (also raised when either is edited while placed),
// put `position` on the ground there, detonate now, arm for `armAt` seconds
// into the next executing round.
struct BombPanelState {
  bool placed = false;
  bool armed = false;
  glm::vec3 position{0.0f, 1.0f, 0.0f};
  float radius = 3.5f;
  float impulse = 1.0f;  // Debris launch-velocity scale.
  float armAt = 1.0f;
  bool requestPlace = false;
  bool requestGround = false;
  bool requestDetonate = false;
  bool requestArm = false;
  // Grenade blast tuning (grenades destroy buildings like the bomb does).
  float grenadeRadius = 4.0f;
  float grenadeImpulse = 1.0f;
  bool grenadeEdited = false;
  // Debug grenade: one-frame request to launch a grenade from the camera at
  // the next commit; `queued` mirrors how many are waiting (local games).
  bool requestCameraGrenade = false;  // Button: toggle aiming.
  bool aimingCameraGrenade = false;   // Set by main: waiting for a map click.
  int queuedCameraGrenades = 0;
};

// `wasmHeapBytes` is the WASM linear-memory size (nullopt on native builds,
// shown as N/A). WASM memory never shrinks, so this is also the peak.
// `aoQualityPreset`/`voxelAo` (issue #447): the AO quality combo and the
// voxel-AO tunables under it. The caller applies the preset's parameter set
// when the combo changes; sliders moved afterwards tune from there (like the
// "Dark mode" profile). `shadowVisibility`/`shadowDarkness`: sun shadows under
// the AO view (RenderDebugOptions::thermalShadow*).
// `lighting` (PR #448 follow-up): the soft-lighting controls -- sky/ground
// hemisphere colours and intensity, sun intensity, ambient-only AO amount,
// albedo variation, coloured bounce and exposure/contrast -- shown next to
// the AO controls. `lightingReset` is set for one frame when "Reset to
// preset" is pressed; the caller restores the active preset's whole look
// (lighting, voxel AO, contact AO, shadow sliders).
void DrawDebugPanel(bool& disableFov, bool& coverView, bool& disableShadows, bool& thermal, bool& thermalBlackHot,
                    bool& darkMode, float& thermalFovAlpha, float& whiteHotGray, float& whiteHotContrast,
                    float& aoRadius, float& aoStrength, int& aoQuality, int& aoSoftness,
                    int& aoQualityPreset, gfx::VoxelAoSettings& voxelAo,
                    gfx::LightingSettings& lighting, bool& lightingReset,
                    float& shadowVisibility, float& shadowDarkness,
                    bool& disableOcclusionFade, bool& npr, gfx::NprSettings& nprSettings,
                    bool& showFps, bool& showRotationDome, bool& showServerMemory,
                    float fps, float frameMs,
                    float fovMs, const gfx::RenderFrameStats& stats, BombPanelState* bomb,
                    float top,
                    std::optional<size_t> wasmHeapBytes);

// Server memory graph (debug-panel flag `showServerMemory`): a draggable
// window that opens in the top-right corner of the `windowWidth`-wide window
// and plots `rssMib`, the server's resident set size sampled once a second
// (oldest first), with the current / min / peak values. `note` replaces the
// plot while there are no samples (e.g. "No server connection").
void DrawServerMemoryPanel(const std::vector<float>& rssMib, float windowWidth, const char* note);

// Camera-rotation dome (issue #298): small corner widget in the bottom-right
// of `rect`. A wireframe half-sphere with a compass circle at its base, drawn
// as the camera sees the world; dragging it rotates `camera` (pitch clamped by
// OrbitCamera). The widget is an ImGui window, so drags never reach the map
// pan/tap handlers. `blackHot` selects the dark overlay green used by the
// black-hot thermal view, where the bright green is unreadable on white.
void DrawRotationDome(gfx::OrbitCamera& camera, const PaneRect& rect, float windowHeight, int id,
                      bool blackHot);

// Thermal view (issue #177): restyles every HUD window drawn in between to
// the monochrome green symbology of real thermal footage, pane team label
// included. Push before the frame's HUD windows, pop after. `blackHot` (the
// light-mode, pale scene) switches symbology drawn over the 3D view, like the
// figure trackers, to the dark overlay greens.
void PushThermalHudStyle(bool blackHot = false);
void PopThermalHudStyle();

}  // namespace ui
