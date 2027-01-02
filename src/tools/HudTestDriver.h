#pragma once

// Scripted HUD input tests (PR #426): drive the real app loop with real
// SDL events -- the same platform input layer a player's mouse or a mobile
// browser's touch emulation feeds (SDL_PollEvent -> ImGui_ImplSDL2 + the
// app's own handlers) -- aimed at screen coordinates where the HUD actually
// drew a squad card or projected a figure, and assert the selection state
// keeps in sync and frames keep advancing (freeze watchdog).
//
// Enabled by TBGWAF_HUD_TEST=<script>; scripts:
//   mouse  -- desktop mouse taps (motion, left press, release).
//   touch  -- mobile-style taps: finger down/up plus the emulated mouse
//             events (which = SDL_TOUCH_MOUSEID) a touch browser's SDL port
//             synthesizes from them.
//   throw_aim -- mouse: select a figure, open Throw aiming, then assert that
//             plain wheel zooms and right-drag rotates the camera without
//             touching the airburst fuse, and that Shift+wheel changes the
//             fuse without moving the camera (issue #513).
// The app quits when the script finishes; the process exit code is the
// test result (0 pass). A watchdog thread exits 2 if frames stop advancing
// (the UI froze mid-frame).
//
// ctest runs them with TBGWAF_SINGLE_PANE=1 (Blue's view only, no split
// screen) and TBGWAF_HUD_ONLY=1 (no 3D scene render: flat figure markers
// under the full HUD), see src/main.cpp; the taps only need the HUD and the
// camera projection, and this keeps the suite fast.
//
// TBGWAF_HUD_TEST_RECORD=<dir> also records the full run for the PR HUD
// review page into <dir>/hud_input_<script>/: video.webm (the window piped
// to ffmpeg like the scenario review videos, paced to wall clock), taps.jsonl (one line per injected tap/zoom, with its video time)
// and result.json (status, duration, frames, failure message).

#include <memory>

#include <SDL.h>

#include "game/GameLogic.h"
#include "gfx/Camera.h"
#include "ui/Hud.h"

namespace hudtest {

// Everything the script needs from one finished frame, pane 0 (Blue).
struct FrameState {
  SDL_Window* window = nullptr;
  const tactics::GameLogic* game = nullptr;
  ui::PaneRect paneRect;
  const gfx::OrbitCamera* camera = nullptr;
  int windowWidth = 0;
  int windowHeight = 0;
  bool gameplay = false;  // The flow reached the Gameplay screen.
  bool planning = false;  // Human planning open on pane 0.
  const ui::SquadPanelLayout* panel = nullptr;  // Pane 0 squad panel, this frame.
  const ui::HudLayout* hud = nullptr;           // Pane 0 HUD buttons, this frame.
};

class Driver {
 public:
  ~Driver();

  // Reads TBGWAF_HUD_TEST; null when unset (no test running).
  static std::unique_ptr<Driver> FromEnv();

  // Call once per frame, after the frame's UI was built and the deferred
  // input dispatched. Returns true when the app should quit.
  bool Frame(const FrameState& s);

  // Valid once Frame returned true. 0 = pass.
  int ExitCode() const;

  // Call right before SwapWindow: appends the rendered frame to the run
  // video when TBGWAF_HUD_TEST_RECORD is set (no-op otherwise).
  void CaptureFrame(SDL_Window* window);

 private:
  Driver(bool touch, bool throwAim);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace hudtest
