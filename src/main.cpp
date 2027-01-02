#include <SDL.h>
#include <GLES3/gl3.h>
#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <imgui.h>
#include <backends/imgui_impl_opengl3.h>
#include <backends/imgui_impl_sdl2.h>

#ifdef __EMSCRIPTEN__
#include <emscripten.h>
#include <emscripten/heap.h>
#include <functional>
#endif

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <limits>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "ai/JevPlanner.h"
#include "game/ActionChain.h"
#include "game/BuilderScene.h"
#include "game/GameLogic.h"
#include "game/Geometry.h"
#include "game/MapGenerator.h"
#include "game/Raycast.h"
#include "game/ReproLog.h"
#include "game/TurnTimeline.h"
#include "game/Types.h"
#include "game/Visibility.h"
#include "game/Cover.h"
#include "gfx/AimGizmo.h"
#include "gfx/Camera.h"
#include "gfx/Ragdoll.h"
#include "gfx/FigureSkin.h"
#include "gfx/SceneRenderer.h"
#include "gfx/VisualPreset.h"
#include "net/DebugBundle.h"
#include "net/GamesClient.h"
#include "net/Protocol.h"
#include "net/SquadCodec.h"
#include "net/RemoteClient.h"
#include "AppFlow.h"
#include "net/BuilderSceneSync.h"
#include "ui/BuilderPanel.h"
#include "ui/Hud.h"
#include "ui/GameThumbnail.h"
#include "ui/ThumbnailCache.h"
#include "ui/Menu.h"
#include "ui/SquadPreview.h"
#ifndef __EMSCRIPTEN__
#include "tools/HudTestDriver.h"
#endif

using tactics::DeserializeSnapshot;
using tactics::GameLogic;
using tactics::GameSnapshot;
using tactics::InputMode;
using tactics::Obstacle;
using tactics::SerializeSnapshot;
using tactics::Team;
using tactics::TeamVisibility;
using tactics::Unit;

namespace {

constexpr int kInitialWindowWidth = 1280;
constexpr int kInitialWindowHeight = 720;

// Panes: a native build shows both teams side by side in one window (left =
// Blue, right = Red) off a single GameLogic. The web page
// (web/index.html) instead shows them as two separate <canvas>es by
// instantiating this module twice -- one client per team, each with its own
// canvas, camera, input, and UI, filling that canvas with a single pane.
// Both teams plan at once (WEGO), so the two instances share one match by
// exchanging state over a page-level message bus: each instance ships its
// own team's plans while planning, and the Blue instance alone commits and
// simulates the round (Red asks it to), broadcasting snapshots that the Red
// instance mirrors rather than re-simulating.
constexpr int kMaxPanes = 2;
constexpr Uint32 kPeerSyncTimeoutMs = 500;

#ifdef __EMSCRIPTEN__
// Emscripten's SDL2 port reaches the canvas through the "#canvas" CSS
// selector (canvas sizing, mouse-event registration), which cannot address
// per-instance canvases in a page that instantiates this module twice. Bind
// the selector to this instance's own canvas via the module-scoped
// specialHTMLTargets table instead; must run before SDL_Init.
EM_JS(void, tbgwaf_bind_canvas, (), {
  specialHTMLTargets["#canvas"] = Module.canvas;
  // Gesture input SDL doesn't expose: touch pinch/drag and trackpad wheel
  // gestures. Accumulated here, drained once per frame by tbgwaf_take_gesture.
  const c = Module.canvas;
  const g = Module.tbgwafGesture = {legacyRotate: false, aimWheel: false, rotX: 0, rotY: 0, zoom: 0, fuse: 0, panX: 0, panY: 0, x: 0, active: false};
  c.style.touchAction = "none";
  // Capture phase + stopImmediatePropagation keeps SDL's own wheel handler
  // from also acting on events we consume.
  c.addEventListener("wheel", (e) => {
    // Aiming a throw: Shift+scroll (mouse wheel or trackpad) slides the
    // blast point along the arc (airburst, issue #513), in wheel ticks with
    // scroll up = later. Browsers often turn Shift+wheel into a horizontal
    // scroll, so deltaX counts when deltaY is 0. Plain scroll is untouched.
    if (g.aimWheel && e.shiftKey && !e.ctrlKey) {
      e.preventDefault();
      e.stopImmediatePropagation();
      const d = e.deltaY !== 0 ? e.deltaY : e.deltaX;
      g.fuse -= d / (e.deltaMode === 0 ? 100 : e.deltaMode === 1 ? 3 : 1);
      g.x = e.clientX - c.getBoundingClientRect().left;
      return;
    }
    const trackpadScroll = e.deltaMode === 0 && !e.ctrlKey &&
        (e.deltaX !== 0 || !Number.isInteger(e.deltaY) || Math.abs(e.deltaY) < 50);
    if (!e.ctrlKey && !trackpadScroll) return;  // Mouse wheel: SDL zooms as before.
    e.preventDefault();
    e.stopImmediatePropagation();
    g.x = e.clientX - c.getBoundingClientRect().left;
    if (e.ctrlKey) g.zoom += e.deltaY;  // Trackpad pinch (or ctrl+wheel).
    else { g.rotX += e.deltaX; g.rotY -= e.deltaY; }
  }, {capture: true, passive: false});
  const touches = new Map();
  const dist = () => { const p = [...touches.values()]; return Math.hypot(p[0].x - p[1].x, p[0].y - p[1].y); };
  const mid = () => { const p = [...touches.values()]; return {x: (p[0].x + p[1].x) / 2, y: (p[0].y + p[1].y) / 2}; };
  c.addEventListener("pointerdown", (e) => {
    if (e.pointerType !== "touch") return;
    touches.set(e.pointerId, {x: e.clientX, y: e.clientY});
    if (touches.size >= 2) { e.stopImmediatePropagation(); e.preventDefault(); }
  }, {capture: true, passive: false});
  c.addEventListener("pointermove", (e) => {
    if (e.pointerType !== "touch" || !touches.has(e.pointerId)) return;
    if (touches.size < 2) { touches.set(e.pointerId, {x: e.clientX, y: e.clientY}); return; }
    const d0 = dist(), m0 = mid();
    touches.set(e.pointerId, {x: e.clientX, y: e.clientY});
    const d1 = dist(), m1 = mid();
    g.zoom += (d0 - d1) * 0.5;  // Fingers apart -> zoom in (negative delta).
    if (g.legacyRotate) { g.rotX += (m0.x - m1.x) * -1; g.rotY += (m0.y - m1.y) * -1; }
    g.x = m1.x - c.getBoundingClientRect().left;
    e.stopImmediatePropagation(); e.preventDefault();
  }, {capture: true, passive: false});
  const end = (e) => {
    if (e.pointerType !== "touch") return;
    if (touches.size >= 2) { e.stopImmediatePropagation(); }
    touches.delete(e.pointerId);
  };
  c.addEventListener("pointerup", end, {capture: true});
  c.addEventListener("pointercancel", end, {capture: true});
  for (const t of ["touchstart", "touchmove"])
    c.addEventListener(t, (e) => e.preventDefault(), {passive: false});
});

// While a throw is being aimed, Shift+scroll sets the airburst fuse (see
// tbgwaf_bind_canvas); plain scroll keeps rotating/zooming the camera.
EM_JS(void, tbgwaf_set_aim_wheel, (int on), {
  if (Module.tbgwafGesture) Module.tbgwafGesture.aimWheel = !!on;
});

// Two-finger touch rotation is only active while the rotation dome is off.
EM_JS(void, tbgwaf_set_legacy_rotate, (int on), {
  if (Module.tbgwafGesture) Module.tbgwafGesture.legacyRotate = !!on;
});

// Drains accumulated gesture deltas (CSS px / wheel units; out[4] = the
// Shift+scroll fuse ticks). Returns 1 if any.
EM_JS(int, tbgwaf_take_gesture, (float* out), {
  const g = Module.tbgwafGesture;
  if (!g || (!g.rotX && !g.rotY && !g.zoom && !g.fuse)) return 0;
  HEAPF32[out >> 2] = g.rotX; HEAPF32[(out >> 2) + 1] = g.rotY;
  HEAPF32[(out >> 2) + 2] = g.zoom; HEAPF32[(out >> 2) + 3] = g.x;
  HEAPF32[(out >> 2) + 4] = g.fuse;
  g.rotX = g.rotY = g.zoom = g.fuse = 0;
  return 1;
});

// 0 = blue, 1 = red, -1 = not specified. The page assigns each client
// instance its team via the Module.tbgwafPlayer override.
EM_JS(int, tbgwaf_requested_player, (), {
  if (Module.tbgwafPlayer === "blue") return 0;
  if (Module.tbgwafPlayer === "red") return 1;
  return -1;
});

// The bus (Module.tbgwafBus, one object shared by both instances on the
// page) is just a list of per-instance inboxes: posting appends the message
// to every inbox but our own, and each instance drains its inbox at the top
// of its frame.
EM_JS(void, tbgwaf_channel_open, (), {
  if (Module.tbgwafInbox) return;
  Module.tbgwafInbox = [];
  if (Module.tbgwafBus) Module.tbgwafBus.inboxes.push(Module.tbgwafInbox);
});

EM_JS(void, tbgwaf_channel_post, (const char* msg), {
  if (!Module.tbgwafBus) return;
  const text = UTF8ToString(msg);
  for (const inbox of Module.tbgwafBus.inboxes) {
    if (inbox !== Module.tbgwafInbox) inbox.push(text);
  }
});

// Returns a malloc'd message (caller frees) or null if the inbox is empty.
EM_JS(char*, tbgwaf_channel_next, (), {
  if (!Module.tbgwafInbox || Module.tbgwafInbox.length === 0) return 0;
  const msg = Module.tbgwafInbox.shift();
  const size = lengthBytesUTF8(msg) + 1;
  const ptr = _malloc(size);
  stringToUTF8(msg, ptr, size);
  return ptr;
});

// Server mode (real networking, as opposed to the in-page bus above): the
// page passes the WebSocket URL as Module.tbgwafServer (and optionally a
// room name as Module.tbgwafRoom). Returns a malloc'd string (caller frees),
// empty when unset.
EM_JS(int, tbgwaf_has_server, (), { return Module.tbgwafServer ? 1 : 0; });
EM_JS(char*, tbgwaf_server_url, (), {
  const text = Module.tbgwafServer || "";
  const size = lengthBytesUTF8(text) + 1;
  const ptr = _malloc(size);
  stringToUTF8(text, ptr, size);
  return ptr;
});
EM_JS(char*, tbgwaf_server_room, (), {
  const text = Module.tbgwafRoom || "";
  const size = lengthBytesUTF8(text) + 1;
  const ptr = _malloc(size);
  stringToUTF8(text, ptr, size);
  return ptr;
});

// "create" / "join" (Module.tbgwafRoomIntent) for the room page; empty otherwise.
EM_JS(char*, tbgwaf_server_room_intent, (), {
  const text = Module.tbgwafRoomIntent || "";
  const size = lengthBytesUTF8(text) + 1;
  const ptr = _malloc(size);
  stringToUTF8(text, ptr, size);
  return ptr;
});

// Anonymous per-device identity for stored matches (no accounts): a random
// token kept in localStorage (a per-page-load token when storage is unavailable).
EM_JS(char*, tbgwaf_device_token, (), {
  let token = "";
  try {
    token = window.localStorage.getItem("tbgwaf.token") || "";
    if (!/^[A-Za-z0-9_-]{16,64}$/.test(token)) {
      const bytes = new Uint8Array(16);
      window.crypto.getRandomValues(bytes);
      token = Array.from(bytes, (b) => b.toString(16).padStart(2, "0")).join("");
      window.localStorage.setItem("tbgwaf.token", token);
    }
  } catch (e) {
    // Storage blocked: a per-page-load token still lets this session play,
    // it just cannot be resumed after a reload.
    if (!token) token = Math.random().toString(16).slice(2).padEnd(16, "0") +
                        Math.random().toString(16).slice(2).padEnd(16, "0");
  }
  const size = lengthBytesUTF8(token) + 1;
  const ptr = _malloc(size);
  stringToUTF8(token, ptr, size);
  return ptr;
});

// Visual preset (issue #515), "dark" / "light". Remembered across reloads in
// localStorage; window.tbgwafVisualPreset caches it page-wide, so the two
// canvases of the split view (one WASM instance each) read it cheaply every
// frame and follow each other's choice. 0 = Dark (also the first visit and
// blocked storage), 1 = Light.
EM_JS(int, tbgwaf_visual_preset_load, (), {
  if (window.tbgwafVisualPreset === undefined) {
    let v = null;
    try { v = window.localStorage.getItem("tbgwaf.visualPreset"); } catch (e) {}
    window.tbgwafVisualPreset = v === "light" ? "light" : "dark";
  }
  return window.tbgwafVisualPreset === "light" ? 1 : 0;
});
EM_JS(void, tbgwaf_visual_preset_store, (int light), {
  const v = light ? "light" : "dark";
  window.tbgwafVisualPreset = v;
  try { window.localStorage.setItem("tbgwaf.visualPreset", v); } catch (e) {}
});

// Back to the page's start screen (drops the connection, fresh game).
EM_JS(void, tbgwaf_reload_page, (), { window.location.reload(); });

// Module.tbgwafBotMode: "player-v-ai" / "ai-v-ai" asks the server to seat Jev
// (it plans on the server; this client never talks to Jev).
EM_JS(char*, tbgwaf_server_bot_mode, (), {
  const text = Module.tbgwafBotMode || "";
  const size = lengthBytesUTF8(text) + 1;
  const ptr = _malloc(size);
  stringToUTF8(text, ptr, size);
  return ptr;
});

// Module.tbgwafServerSpectate: watch the room read-only (Jev vs Jev pane).
EM_JS(int, tbgwaf_server_spectate, (), { return Module.tbgwafServerSpectate ? 1 : 0; });

// WebSocket plumbing: events are queued as "O" (open), "C" (closed) and
// "M<text frame>" and drained by the frame loop.
//
// Room machines (docs/persistence.md, "Rooms"): a lobby that runs rooms on
// their own machines answers a join with {"t":"redirect","path":..} (or a
// full "url"). That is handled here, invisibly to the C++ client: the socket
// is swapped for one to the room (same origin + path, signed ticket in the
// query) and everything sent so far (the join) is sent again there.
EM_JS(void, tbgwaf_ws_open, (const char* url), {
  const queue = [];
  Module.tbgwafWsQueue = queue;
  const base = UTF8ToString(url);
  Module.tbgwafWsSent = [];
  Module.tbgwafWsRecording = true;
  const attach = (ws, redirected) => {
    Module.tbgwafWs = ws;
    ws.onopen = () => {
      if (!redirected) { queue.push("O"); return; }
      for (const m of Module.tbgwafWsSent) ws.send(m);
    };
    ws.onclose = () => queue.push("C");
    ws.onerror = () => {};
    ws.onmessage = (e) => {
      if (typeof e.data !== "string") return;
      if (e.data.indexOf("\"redirect\"") >= 0) {
        let m = null;
        try { m = JSON.parse(e.data); } catch (err) {}
        if (m && m.t === "redirect" && (m.url || m.path)) {
          const next = m.url ||
              new URL(m.path, base.replace(/^ws/, "http")).href.replace(/^http/, "ws");
          ws.onopen = ws.onclose = ws.onmessage = null;
          ws.close();
          attach(new WebSocket(next), true);
          return;
        }
      }
      Module.tbgwafWsRecording = false;  // Joined (or refused): nothing more to replay.
      queue.push("M" + e.data);
    };
  };
  attach(new WebSocket(base), false);
});

EM_JS(void, tbgwaf_ws_send, (const char* msg), {
  const text = UTF8ToString(msg);
  if (Module.tbgwafWsRecording && Module.tbgwafWsSent) Module.tbgwafWsSent.push(text);
  const ws = Module.tbgwafWs;
  if (!ws || ws.readyState !== 1) return;
  ws.send(text);
  // Lets a page that runs two clients order their joins (first = Blue).
  if (!Module.tbgwafSentOnce) {
    Module.tbgwafSentOnce = true;
    if (Module.tbgwafOnFirstSend) Module.tbgwafOnFirstSend();
  }
});

// Drops the current connection without raising a "C" event (a refused join
// goes back to the Room screen rather than showing "Disconnected").
EM_JS(void, tbgwaf_ws_close, (), {
  const ws = Module.tbgwafWs;
  if (ws) {
    ws.onopen = ws.onclose = ws.onmessage = null;
    ws.close();
  }
  Module.tbgwafWs = null;
  Module.tbgwafWsQueue = [];
});

// Returns a malloc'd event (caller frees) or null if none are queued.
EM_JS(char*, tbgwaf_ws_next, (), {
  const queue = Module.tbgwafWsQueue;
  if (!queue || queue.length === 0) return 0;
  const msg = queue.shift();
  const size = lengthBytesUTF8(msg) + 1;
  const ptr = _malloc(size);
  stringToUTF8(msg, ptr, size);
  return ptr;
});

// CSS size of this instance's own canvas (each client renders into its own
// <canvas>, so a global "#canvas" selector would not do).
EM_JS(double, tbgwaf_canvas_css_width, (), {
  return Module.canvas.getBoundingClientRect().width;
});
EM_JS(double, tbgwaf_canvas_css_height, (), {
  return Module.canvas.getBoundingClientRect().height;
});

// HUD input-test probe (PR #426): a ?hudprobe page gets each instance's HUD
// geometry and selection state published to JS once per frame, keyed by the
// instance's player, so a browser test (Playwright) can aim real taps at
// where the HUD actually drew and watch the frame counter for freezes.
EM_JS(int, tbgwaf_hud_probe_enabled, (), {
  try {
    return new URLSearchParams(window.location.search).has("hudprobe") ? 1 : 0;
  } catch (e) {
    return 0;
  }
});
// HUD input-test page switches (PR #426): ?hudonly (skip the 3D scene,
// draw flat figure markers under the full HUD) and ?singlepane (Blue's view
// only in a one-page local game). Test-only; no page link sets them.
EM_JS(int, tbgwaf_page_flag, (const char* name), {
  try {
    return new URLSearchParams(window.location.search).has(UTF8ToString(name)) ? 1 : 0;
  } catch (e) {
    return 0;
  }
});
EM_JS(void, tbgwaf_hud_publish, (const char* json), {
  try {
    const state = JSON.parse(UTF8ToString(json));
    (globalThis.__tbgwafHud = globalThis.__tbgwafHud || {})[Module.tbgwafPlayer || "solo"] =
        state;
  } catch (e) {}
});

EM_JS(int, tbgwaf_ai_enabled, (), { return Module.tbgwafAI ? 1 : 0; });
EM_JS(int, tbgwaf_ai_paused, (), { return Module.tbgwafAIPaused ? 1 : 0; });
EM_JS(int, tbgwaf_ai_fallback, (), { return Module.tbgwafAIFallback ? 1 : 0; });
EM_JS(int, tbgwaf_auto_commit, (), { return Module.tbgwafAutoCommit ? 1 : 0; });
EM_JS(int, tbgwaf_auto_enter, (), { return Module.tbgwafAutoEnter ? 1 : 0; });
// Splash-page match setup: map id (0 none, 1 urban, 2 urban x4, 3 hills, 4 oil rig) and
// seed (-1 none).
EM_JS(int, tbgwaf_map_choice, (), {
  const ids = {"urban": 1, "urban-x4": 2, "hills": 3, "oil-rig": 4};
  return ids[Module.tbgwafMap] || 0;
});
EM_JS(double, tbgwaf_map_seed, (), {
  const s = Module.tbgwafMapSeed;
  return Number.isInteger(s) && s >= 0 && s <= 4294967295 ? s : -1;
});
// AO quality (issue #447): preset id the page resolved from the `ao=` URL
// param or the platform (mobile browsers get the cheap tier); -1 when the
// page sets none. tbgwafAoPinned means the URL named it explicitly, so the
// frame-budget auto-fallback must not downgrade it.
EM_JS(int, tbgwaf_ao_preset, (), {
  const ids = {"off": 0, "mobile": 1, "desktop": 2, "ultra": 3};
  const v = ids[Module.tbgwafAoPreset];
  return v === undefined ? -1 : v;
});
EM_JS(int, tbgwaf_ao_pinned, (), { return Module.tbgwafAoPinned ? 1 : 0; });
// Numeric AO overrides on top of the preset (Module.tbgwafAoRays, ...);
// -1 = unset. Bools travel as 0/1.
EM_JS(double, tbgwaf_ao_number, (const char* name), {
  const v = Module[UTF8ToString(name)];
  return typeof v === "number" && isFinite(v) && v >= 0 ? v : -1;
});
EM_JS(int, tbgwaf_spectator, (), { return Module.tbgwafSpectator ? 1 : 0; });
EM_JS(int, tbgwaf_default_ctf, (), { return Module.tbgwafDefaultCtf ? 1 : 0; });
// The Jev preview page always sets the splash's game choice; standalone pages leave it undefined.
EM_JS(int, tbgwaf_ctf_from_splash, (), { return Module.tbgwafDefaultCtf !== undefined ? 1 : 0; });
EM_JS(int, tbgwaf_ai_generation, (), { return Module.tbgwafAIGeneration || 0; });
EM_JS(int, tbgwaf_take_restart, (), {
  const value = Module.tbgwafRestart ? 1 : 0;
  Module.tbgwafRestart = false;
  return value;
});
EM_JS(int, tbgwaf_take_ai_retry, (), {
  const value = Module.tbgwafRetryAI ? 1 : 0;
  Module.tbgwafRetryAI = false;
  return value;
});
EM_JS(void, tbgwaf_ai_request, (const char* payload), {
  if (Module.tbgwafRequestDecision) Module.tbgwafRequestDecision(UTF8ToString(payload));
});
EM_JS(char*, tbgwaf_ai_next, (), {
  if (!Module.tbgwafAiInbox || Module.tbgwafAiInbox.length === 0) return 0;
  const msg = Module.tbgwafAiInbox.shift();
  const size = lengthBytesUTF8(msg) + 1;
  const ptr = _malloc(size);
  stringToUTF8(msg, ptr, size);
  return ptr;
});
EM_JS(void, tbgwaf_report_match, (const char* phase, int round, int winner), {
  if (Module.tbgwafReportMatch) Module.tbgwafReportMatch(UTF8ToString(phase), round, winner);
});
EM_JS(void, tbgwaf_ai_local_error, (const char* message), {
  if (Module.tbgwafReportAiError) Module.tbgwafReportAiError(UTF8ToString(message));
});
// Builder repro log download: hands the text to the browser as a file
// download.
EM_JS(void, tbgwaf_download_text, (const char* filename, const char* text), {
  const blob = new Blob([UTF8ToString(text)], {type: "application/x-ndjson"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = UTF8ToString(filename);
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});
// Debug bundle download (issue #532): same as above, as a JSON file.
EM_JS(void, tbgwaf_download_json, (const char* filename, const char* text), {
  const blob = new Blob([UTF8ToString(text)], {type: "application/json"});
  const url = URL.createObjectURL(blob);
  const a = document.createElement("a");
  a.href = url;
  a.download = UTF8ToString(filename);
  document.body.appendChild(a);
  a.click();
  document.body.removeChild(a);
  setTimeout(() => URL.revokeObjectURL(url), 1000);
});
#endif

// Finds the alive unit whose bounding box the ray hits nearest, or -1.
int PickUnit(const gfx::Ray& ray, const std::vector<Unit>& units) {
  int bestId = -1;
  float bestT = std::numeric_limits<float>::infinity();
  for (const auto& unit : units) {
    if (!unit.alive) continue;
    float t = 0.0f;
    if (tactics::RayIntersectsAABB(ray.origin, ray.direction, gfx::FigureBounds(unit), &t)) {
      if (t < bestT) {
        bestT = t;
        bestId = unit.id;
      }
    }
  }
  return bestId;
}


// Terrain picking: coarse ray-march against the heightfield, refined by
// bisection once the ray first dips below the ground. Replaces the flat
// y=0 plane intersection on scenes with sampled terrain, so a click on a
// hillside lands on the slope the player actually pointed at (a flat-plane
// hit would land several units past it at shallow camera angles).
bool IntersectTerrain(const gfx::Ray& ray, const tactics::HeightField& ground, glm::vec3* outPoint,
                      float* outT) {
  constexpr float kCoarseStep = 0.5f;
  constexpr float kMaxDistance = 2000.0f;
  float prevT = 0.0f;
  if (ray.origin.y - ground.HeightAt(ray.origin.x, ray.origin.z) <= 0.0f) return false;
  for (float t = kCoarseStep; t <= kMaxDistance; t += kCoarseStep) {
    const glm::vec3 p = ray.origin + ray.direction * t;
    if (p.y - ground.HeightAt(p.x, p.z) <= 0.0f) {
      float lo = prevT, hi = t;
      for (int i = 0; i < 24; ++i) {
        const float mid = 0.5f * (lo + hi);
        const glm::vec3 q = ray.origin + ray.direction * mid;
        (q.y - ground.HeightAt(q.x, q.z) <= 0.0f ? hi : lo) = mid;
      }
      *outT = 0.5f * (lo + hi);
      *outPoint = ray.origin + ray.direction * *outT;
      return true;
    }
    prevT = t;
  }
  return false;
}

// A ground/move click can land either on the ground surface (the y=0 plane,
// or the sampled terrain when the scene has one) or on a walk surface (a
// crate top, deck, ramp, stair or building floor). Pick whichever the ray
// actually hits nearer the camera -- matches how the scene is rendered (the
// ground is drawn everywhere but obstacles occlude it visually).
//
// Any walkable surface counts: the scene's flat walkable slabs (sidewalks)
// are picked by their top face, walk surfaces by their plane.
bool IntersectGroundOrClimbTop(const gfx::Ray& ray, const tactics::Scene& scene, glm::vec3* outPoint) {
  bool found = false;
  float bestT = std::numeric_limits<float>::infinity();
  glm::vec3 bestPoint(0.0f);

  glm::vec3 groundPoint;
  float terrainT = 0.0f;
  if (!scene.ground.Empty()) {
    if (IntersectTerrain(ray, scene.ground, &groundPoint, &terrainT)) {
      found = true;
      bestT = terrainT;
      bestPoint = groundPoint;
    }
  } else if (gfx::OrbitCamera::IntersectGroundPlane(ray, &groundPoint)) {
    const float t = glm::dot(groundPoint - ray.origin, ray.direction);
    found = true;
    bestT = t;
    bestPoint = groundPoint;
  }

  constexpr float kTopFaceEpsilon = 1e-2f;
  auto considerSurface = [&](const tactics::AABB& bounds) {
    float t = 0.0f;
    if (!tactics::RayIntersectsAABB(ray.origin, ray.direction, bounds, &t)) return;
    const glm::vec3 hit = ray.origin + ray.direction * t;
    if (hit.y < bounds.max.y - kTopFaceEpsilon) return;  // Hit a side, not the top.
    if (t < bestT) {
      found = true;
      bestT = t;
      bestPoint = hit;
    }
  };
  for (const tactics::AABB& slab : scene.sidewalks) considerSurface(slab);
  for (const tactics::WalkSurface& surface : scene.walkSurfaces) {
    if (surface.vertices.size() < 3) continue;
    const glm::vec3 normal = glm::cross(surface.vertices[1] - surface.vertices[0],
                                        surface.vertices[2] - surface.vertices[0]);
    const float denominator = glm::dot(normal, ray.direction);
    if (std::fabs(denominator) < 1e-7f) continue;
    const float t = glm::dot(normal, surface.vertices[0] - ray.origin) / denominator;
    if (t < 0.0f || t >= bestT) continue;
    const glm::vec3 hit = ray.origin + ray.direction * t;
    if (!tactics::SurfaceContainsXZ(surface, hit.x, hit.z)) continue;
    found = true;
    bestT = t;
    bestPoint = hit;
  }

  if (found && outPoint) *outPoint = bestPoint;
  return found;
}

using ui::PaneRect;

// One pane fills the window; two split it down the middle (pane 0 left).
PaneRect ComputePaneRect(int pane, int paneCount, int windowWidth) {
  if (paneCount == 1) return PaneRect{0, windowWidth};
  const int leftWidth = windowWidth / 2;
  if (pane == 0) return PaneRect{0, leftWidth};
  return PaneRect{leftWidth, windowWidth - leftWidth};
}

int PaneForX(int x, int paneCount, int windowWidth) {
  return paneCount == 1 || x < windowWidth / 2 ? 0 : 1;
}

// HUD-only render mode (HUD input tests, PR #426): the 3D scene is skipped,
// so each figure gets a cheap flat marker at its projected screen position
// (the same point the HUD trackers and the test taps use) -- a team-coloured
// disc with its unit id -- to keep the recorded runs reviewable. Drawn on
// ImGui's background list, under every HUD window and tracker. Enemy figures
// follow the pane's fog like the real render does.
void DrawHudOnlyFigureMarkers(const tactics::GameLogic& game, Team paneTeam,
                              const TeamVisibility* visibility, const PaneRect& rect,
                              int windowHeight, const gfx::OrbitCamera& camera) {
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  const float aspect = static_cast<float>(rect.width) / static_cast<float>(windowHeight);
  const glm::mat4 viewProj = camera.ProjectionMatrix(aspect) * camera.ViewMatrix();
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team != paneTeam && visibility && !visibility->UnitVisible(unit.id)) continue;
    const glm::vec3 world = unit.position + glm::vec3(0.0f, 1.0f, 0.0f);
    if ((viewProj * glm::vec4(world, 1.0f)).w < 0.1f) continue;  // Behind the camera.
    const glm::vec2 at = ui::WorldToWindow(world, camera, rect, windowHeight);
    if (at.x < rect.x || at.x > rect.x + rect.width) continue;
    const ImVec2 c(at.x, at.y);
    const ImU32 fill = !unit.alive                 ? IM_COL32(110, 110, 110, 200)
                       : unit.team == Team::Blue ? IM_COL32(60, 130, 255, 230)
                                                 : IM_COL32(235, 70, 60, 230);
    dl->AddCircleFilled(c, 11.0f, fill, 20);
    dl->AddCircle(c, 11.0f, IM_COL32(255, 255, 255, 220), 20, 1.5f);
    char label[16];
    std::snprintf(label, sizeof(label), "%d", unit.id);
    const ImVec2 size = ImGui::CalcTextSize(label);
    dl->AddText(ImVec2(c.x - size.x * 0.5f, c.y - size.y * 0.5f), IM_COL32(255, 255, 255, 255),
                label);
  }
}

// Frames `camera` on what `bs` actually contains (cubes and figures, plus a
// margin), centered on the map: a near-empty scene still shows some ground,
// a crowded one its whole map.
void FitCameraToBuilderScene(gfx::OrbitCamera* camera, const tactics::BuilderScene& bs) {
  float extent = 6.0f;
  for (const tactics::BuilderBox& box : bs.boxes) {
    extent = std::max({extent, std::fabs(box.cx) + box.hx + 2.0f, std::fabs(box.cz) + box.hz + 2.0f});
  }
  for (const tactics::BuilderBuilding& building : bs.buildings) {
    extent = std::max({extent, std::fabs(building.cx) + building.hx + 4.0f,
                       std::fabs(building.cz) + building.hz + 4.0f});
  }
  for (const tactics::BuilderFigure& figure : bs.figures) {
    extent = std::max({extent, std::fabs(figure.x) + 2.0f, std::fabs(figure.z) + 2.0f});
  }
  camera->target = glm::vec3(0.0f);
  camera->FitToExtent(std::min(extent, bs.mapHalfExtent));
  camera->Update(1.0e3f);
}

// Builder card thumbnails: each scene is rendered offscreen through the same
// SceneRenderer pass as gameplay (no fog, both teams' FOV) into a texture
// the Builder screen shows. `*texture` is created on first use and reused
// (re-rendered in place) after the scene is edited; the caller deletes it
// with the card.
using tactics::ui::kThumbnailHeight;
using tactics::ui::kThumbnailWidth;
using tactics::ui::RenderGameThumbnail;

// Renders `render(fbo)` into `*texture` (created on first use, `width` x
// `height`, re-rendered in place) through an offscreen framebuffer with the
// depth+stencil the scene pass needs. `afterRender(fbo)` runs while the
// framebuffer is still valid (debug readback).
template <typename Render, typename After>
void RenderToTexture(GLuint* texture, int width, int height, Render render, After afterRender) {
  if (*texture == 0) {
    glGenTextures(1, texture);
    glBindTexture(GL_TEXTURE_2D, *texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
  }
  GLuint fbo = 0, depthStencil = 0;
  glGenRenderbuffers(1, &depthStencil);
  glBindRenderbuffer(GL_RENDERBUFFER, depthStencil);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, width, height);
  glBindRenderbuffer(GL_RENDERBUFFER, 0);
  glGenFramebuffers(1, &fbo);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, *texture, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                            depthStencil);
  const bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  if (complete) {
    render(fbo);
    afterRender(fbo);
  } else {
    std::fprintf(stderr, "offscreen framebuffer incomplete\n");
  }
  glDeleteFramebuffers(1, &fbo);
  glDeleteRenderbuffers(1, &depthStencil);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

void RenderBuilderThumbnail(gfx::SceneRenderer& renderer, const tactics::BuilderScene& bs,
                            GLuint* texture, int index,
                            gfx::RenderDebugOptions options) {
  RenderToTexture(
      texture, kThumbnailWidth, kThumbnailHeight,
      [&](GLuint fbo) {
        GameLogic preview(tactics::BuildScene(bs));
        preview.UpdateSightingMemory(0.0f);
        gfx::OrbitCamera camera;
        FitCameraToBuilderScene(&camera, bs);
        gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(preview, Team::Blue, std::nullopt);
        overlays.spectatorFov = true;
        renderer.RenderPane(preview, Team::Blue, /*fogActive=*/false, TeamVisibility{}, camera, 0,
                            0, kThumbnailWidth, kThumbnailHeight, overlays, fbo, options);
      },
      [&](GLuint fbo) {
#ifndef __EMSCRIPTEN__
        // TBGWAF_THUMBNAIL_DUMP=<dir>: write each card's render as
        // <dir>/builder-<index>.ppm (debug aid for the offscreen path, which no
        // golden covers).
        if (const char* dumpDir = std::getenv("TBGWAF_THUMBNAIL_DUMP")) {
          std::vector<unsigned char> pixels(static_cast<size_t>(kThumbnailWidth) * kThumbnailHeight * 4);
          glBindFramebuffer(GL_FRAMEBUFFER, fbo);
          glReadPixels(0, 0, kThumbnailWidth, kThumbnailHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
          glBindFramebuffer(GL_FRAMEBUFFER, 0);
          std::ofstream out(std::string(dumpDir) + "/builder-" + std::to_string(index) + ".ppm",
                            std::ios::binary);
          out << "P6\n" << kThumbnailWidth << ' ' << kThumbnailHeight << "\n255\n";
          for (int y = kThumbnailHeight - 1; y >= 0; --y) {  // GL rows are bottom-up.
            for (int x = 0; x < kThumbnailWidth; ++x) {
              const unsigned char* p = &pixels[(static_cast<size_t>(y) * kThumbnailWidth + x) * 4];
              out.write(reinterpret_cast<const char*>(p), 3);
            }
          }
        }
#else
        (void)fbo;
        (void)index;
#endif
      });
}

// Squad menu preview (layout and camera: ui/SquadPreview.h). Re-rendered
// every frame the Squad screen is up.
using tactics::ui::kSquadPreviewHeight;
using tactics::ui::kSquadPreviewWidth;

void RenderSquadPreview(gfx::SceneRenderer& renderer, const tactics::Squad& squad, GLuint* texture,
                        gfx::RenderDebugOptions options) {
  RenderToTexture(
      texture, kSquadPreviewWidth, kSquadPreviewHeight,
      [&](GLuint fbo) {
        tactics::ui::DrawSquadPreview(renderer, squad, fbo, options);
      },
      [&](GLuint fbo) {
#ifndef __EMSCRIPTEN__
        // TBGWAF_THUMBNAIL_DUMP=<dir>: also write <dir>/squad.ppm.
        if (const char* dumpDir = std::getenv("TBGWAF_THUMBNAIL_DUMP")) {
          std::vector<unsigned char> pixels(static_cast<size_t>(kSquadPreviewWidth) * kSquadPreviewHeight * 4);
          glBindFramebuffer(GL_FRAMEBUFFER, fbo);
          glReadPixels(0, 0, kSquadPreviewWidth, kSquadPreviewHeight, GL_RGBA, GL_UNSIGNED_BYTE, pixels.data());
          glBindFramebuffer(GL_FRAMEBUFFER, 0);
          std::ofstream out(std::string(dumpDir) + "/squad.ppm", std::ios::binary);
          out << "P6\n" << kSquadPreviewWidth << ' ' << kSquadPreviewHeight << "\n255\n";
          for (int y = kSquadPreviewHeight - 1; y >= 0; --y) {
            for (int x = 0; x < kSquadPreviewWidth; ++x) {
              out.write(reinterpret_cast<const char*>(
                            &pixels[(static_cast<size_t>(y) * kSquadPreviewWidth + x) * 4]), 3);
            }
          }
        }
#else
        (void)fbo;
#endif
      });
}

// The Builder's first card, and the scene TBGWAF_SMOKE_BUILDER plays: two
// cubes (a Blue sniper perched on one), 2v2.
tactics::BuilderScene MakeSampleBuilderScene() {
  tactics::BuilderScene bs;
  bs.name = "Rooftop standoff";
  bs.boxes.push_back({-6.0f, 0.0f, 1.5f, 1.5f, 1.2f});
  bs.boxes.push_back({2.0f, -4.0f, 1.0f, 2.0f, 2.0f});
  bs.figures.push_back({Team::Blue, tactics::WeaponType::SniperRifle, -6.0f, 0.0f});
  bs.figures.push_back({Team::Blue, tactics::WeaponType::AssaultRifle, -8.0f, 5.0f});
  bs.figures.push_back({Team::Red, tactics::WeaponType::DesertEagle, 8.0f, 2.0f});
  bs.figures.push_back({Team::Red, tactics::WeaponType::AssaultRifle, 8.0f, -5.0f});
  return bs;
}

// XZ where `ray` crosses the horizontal plane at height `y`; false if parallel
// or behind the origin.
bool RayHitsPlaneY(const gfx::Ray& ray, float y, float* x, float* z) {
  if (std::fabs(ray.direction.y) < 1e-4f) return false;
  const float t = (y - ray.origin.y) / ray.direction.y;
  if (t <= 0.0f) return false;
  *x = ray.origin.x + ray.direction.x * t;
  *z = ray.origin.z + ray.direction.z * t;
  return true;
}

// Editor picking: the figure whose standing box (feet at its surface, ~1.8
// tall) the ray hits nearest, or -1; likewise for cubes.
int PickBuilderFigure(const gfx::Ray& ray, const tactics::BuilderScene& bs) {
  int best = -1;
  float bestT = std::numeric_limits<float>::infinity();
  for (int i = 0; i < static_cast<int>(bs.figures.size()); ++i) {
    const tactics::BuilderFigure& figure = bs.figures[i];
    const float y = tactics::SurfaceHeightAt(bs, figure.x, figure.z);
    const tactics::AABB bounds{glm::vec3(figure.x - 0.5f, y, figure.z - 0.5f),
                               glm::vec3(figure.x + 0.5f, y + 1.8f, figure.z + 0.5f)};
    float t = 0.0f;
    if (tactics::RayIntersectsAABB(ray.origin, ray.direction, bounds, &t) && t < bestT) {
      bestT = t;
      best = i;
    }
  }
  return best;
}

int PickBuilderBox(const gfx::Ray& ray, const tactics::BuilderScene& bs) {
  int best = -1;
  float bestT = std::numeric_limits<float>::infinity();
  for (int i = 0; i < static_cast<int>(bs.boxes.size()); ++i) {
    const tactics::BuilderBox& box = bs.boxes[i];
    const tactics::AABB bounds{glm::vec3(box.cx - box.hx, box.y, box.cz - box.hz),
                               glm::vec3(box.cx + box.hx, tactics::BoxTop(box), box.cz + box.hz)};
    float t = 0.0f;
    if (tactics::RayIntersectsAABB(ray.origin, ray.direction, bounds, &t) && t < bestT) {
      bestT = t;
      best = i;
    }
  }
  return best;
}

std::string UtcTimestamp(bool forFilename) {
  const std::time_t now = std::time(nullptr);
  char buf[32];
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &now);
#else
  gmtime_r(&now, &tm);
#endif
  std::strftime(buf, sizeof buf, forFilename ? "%Y%m%d-%H%M%S" : "%Y-%m-%dT%H:%M:%SZ", &tm);
  return buf;
}

// Hands the session's repro log to the user: a browser download on the web,
// a file (TBGWAF_REPRO_DIR, else the working directory) natively. Returns
// where it went, for the panel.
std::string DownloadReproLog(tactics::ReproRecorder& recorder, const std::string& sceneId) {
  const std::string text = recorder.Text();
  // Scene ids may carry a Builder scene's free-form name ("builder:My yard"):
  // keep the filename portable.
  std::string safeId = sceneId;
  for (char& c : safeId) {
    if (!std::isalnum(static_cast<unsigned char>(c)) && c != '-' && c != '_') c = '-';
  }
  const std::string filename = "repro-" + safeId + "-" + UtcTimestamp(true) + ".jsonl";
#ifdef __EMSCRIPTEN__
  tbgwaf_download_text(filename.c_str(), text.c_str());
  return filename;
#else
  std::string path = filename;
  if (const char* dir = std::getenv("TBGWAF_REPRO_DIR")) path = std::string(dir) + "/" + filename;
  std::ofstream out(path, std::ios::binary);
  out << text;
  if (!out) {
    std::fprintf(stderr, "could not write repro log %s\n", path.c_str());
    return "";
  }
  std::fprintf(stderr, "repro log written to %s\n", path.c_str());
  return path;
#endif
}

// Hands a finished debug bundle to the user: a browser download on the web,
// a file (TBGWAF_REPRO_DIR, else the working directory) natively. Returns
// where it went.
std::string SaveDebugBundle(const tactics::net::DebugBundleRequest& request) {
  const std::string filename =
      tactics::net::DebugBundleFilename(request.gameId(), UtcTimestamp(true));
  const std::string text = request.Text(UtcTimestamp(false));
#ifdef __EMSCRIPTEN__
  tbgwaf_download_json(filename.c_str(), text.c_str());
  return filename;
#else
  std::string path = filename;
  if (const char* dir = std::getenv("TBGWAF_REPRO_DIR")) path = std::string(dir) + "/" + filename;
  std::ofstream out(path, std::ios::binary);
  out << text;
  if (!out) {
    tactics::net::ClientLogLine("ERROR", "could not write debug log " + path);
    return "";
  }
  std::fprintf(stderr, "debug log written to %s\n", path.c_str());
  return path;
#endif
}

// Visual preset persistence (issue #515): localStorage on the web, a one-word
// file in SDL's per-user pref dir natively. TBGWAF_VISUAL_PRESET=dark|light
// overrides the stored choice at startup (headless runs, screenshots).
#ifndef __EMSCRIPTEN__
std::string VisualPresetFile() {
  char* dir = SDL_GetPrefPath("tbgwaf", "tbgwaf");
  if (!dir) return "";
  std::string path = std::string(dir) + "visual_preset";
  SDL_free(dir);
  return path;
}
#endif

gfx::VisualPreset LoadVisualPreset() {
  gfx::VisualPreset preset = gfx::VisualPreset::Dark;
  if (const char* env = std::getenv("TBGWAF_VISUAL_PRESET")) {
    if (gfx::ParseVisualPreset(env, &preset)) return preset;
    std::fprintf(stderr, "TBGWAF_VISUAL_PRESET '%s' unknown (dark/light)\n", env);
  }
#ifdef __EMSCRIPTEN__
  return tbgwaf_visual_preset_load() ? gfx::VisualPreset::Light : gfx::VisualPreset::Dark;
#else
  std::ifstream in(VisualPresetFile());
  std::string word;
  if (in >> word) gfx::ParseVisualPreset(word.c_str(), &preset);
  return preset;
#endif
}

void StoreVisualPreset(gfx::VisualPreset preset) {
#ifdef __EMSCRIPTEN__
  tbgwaf_visual_preset_store(preset == gfx::VisualPreset::Light ? 1 : 0);
#else
  const std::string path = VisualPresetFile();
  if (path.empty()) return;
  std::ofstream out(path);
  out << gfx::VisualPresetName(preset) << "\n";
  if (!out) std::fprintf(stderr, "could not save the visual preset to %s\n", path.c_str());
#endif
}

}  // namespace

int main() {
  // Dead-figure HUD marks follow the drawn ragdoll body.
  gfx::InstallRagdollBodyLocator();
#ifdef __EMSCRIPTEN__
  tbgwaf_bind_canvas();
#endif
  if (SDL_Init(SDL_INIT_VIDEO) != 0) {
    std::fprintf(stderr, "SDL_Init failed: %s\n", SDL_GetError());
    return 1;
  }

  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_GL_SetAttribute(SDL_GL_DEPTH_SIZE, 24);
  SDL_GL_SetAttribute(SDL_GL_STENCIL_SIZE, 8);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);

  SDL_Window* window = SDL_CreateWindow(
      "tbgwaf", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED, kInitialWindowWidth,
      kInitialWindowHeight, SDL_WINDOW_OPENGL | SDL_WINDOW_SHOWN | SDL_WINDOW_RESIZABLE);
  if (!window) {
    std::fprintf(stderr, "SDL_CreateWindow failed: %s\n", SDL_GetError());
    SDL_Quit();
    return 1;
  }

  SDL_GLContext glContext = SDL_GL_CreateContext(window);
  if (!glContext) {
    std::fprintf(stderr, "SDL_GL_CreateContext failed: %s\n", SDL_GetError());
    SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }
  SDL_GL_SetSwapInterval(1);

  IMGUI_CHECKVERSION();
  ImGui::CreateContext();
  ImGui::StyleColorsDark();
  // Our loop drains all pending SDL events before each NewFrame(), so we
  // want queued input applied immediately rather than spread across
  // multiple frames (the default trickling is meant for low-framerate apps
  // that call NewFrame() between individual OS events).
  ImGui::GetIO().ConfigInputTrickleEventQueue = false;
  ImGui_ImplSDL2_InitForOpenGL(window, glContext);
  ImGui_ImplOpenGL3_Init("#version 300 es");

  glEnable(GL_DEPTH_TEST);

  // All scene-pass GL resources (shaders, meshes, shadow map, light) live
  // in the shared SceneRenderer, so the headless visual scenario runner
  // (issue #14) draws through exactly the same code path as the app.
  gfx::SceneRenderer renderer;
  if (!renderer.Init()) return 1;
  // Issue #110 prototype: the per-unit shadow-map FOV mask (walls/roofs/deck
  // sides too) is the app default for now so deployments show it;
  // TBGWAF_FOV_SHADOW_MAP=0 restores the analytic CPU overlay.
  // TBGWAF_FOV_PROBE_HEIGHT=<units> tests ground visibility that high above
  // the surface instead of at the surface (see SceneRenderer).
  bool fovShadowMap = true;
  if (const char* fovEnv = std::getenv("TBGWAF_FOV_SHADOW_MAP")) {
    fovShadowMap = fovEnv[0] != '\0' && fovEnv[0] != '0';
  }
  if (fovShadowMap) renderer.SetFovOverlayMode(gfx::FovOverlayMode::ShadowMap);
  if (const char* probeEnv = std::getenv("TBGWAF_FOV_PROBE_HEIGHT")) {
    renderer.SetFovProbeHeight(static_cast<float>(std::atof(probeEnv)));
  }

  // One independent orbit camera per pane, so each side can freely
  // rotate/zoom its own view without affecting the other's.
  std::array<gfx::OrbitCamera, kMaxPanes> cameras;
  // Both web clients must build the same city, so the web seed stays fixed.
  // Native runs pick a random seed per launch (shown and editable on the Map
  // Select screen); TBGWAF_MAP_SEED overrides it.
  uint32_t mapSeed = 7;
#ifndef __EMSCRIPTEN__
  mapSeed = std::random_device{}();
#endif
#ifdef __EMSCRIPTEN__
  if (const double s = tbgwaf_map_seed(); s >= 0) mapSeed = static_cast<uint32_t>(s);
#endif
  if (const char* seedEnv = std::getenv("TBGWAF_MAP_SEED")) {
    mapSeed = static_cast<uint32_t>(std::strtoul(seedEnv, nullptr, 10));
  }
  // TBGWAF_MAP picks the generator/urban variant; both web clients must
  // agree the same way they must agree on the seed. The urban-auto default
  // lets the seed decide whether the city gets an overpass (and which layout,
  // issue #130); TBGWAF_MAP=urban forces it off, urban-elevated forces it on;
  // urban-full forces every optional feature layer on.
  std::string mapType = "urban-auto";
  std::string onlineMapKind = "urban";  // Server name of the map last picked on Map Select.
#ifdef __EMSCRIPTEN__
  // Splash pick (the same ids the Map Select screen maps to below).
  if (const int choice = tbgwaf_map_choice(); choice == 1) mapType = "urban-auto-x1";
  else if (choice == 3) mapType = "hilly";
  else if (choice == 4) mapType = "oil-rig";
#endif
  if (const char* mapEnv = std::getenv("TBGWAF_MAP")) mapType = mapEnv;
  auto makeBaseMap = [](uint32_t mapSeed, const std::string& mapType) {
    if (mapType == "hilly") return tactics::GenerateHillyMap(mapSeed);
    if (mapType == "oil-rig") return tactics::GenerateOilRigMap(mapSeed);
    tactics::MapGeneratorConfig config;
    // The regular menu entry keeps the original 4x4 city. Urban x4 uses
    // the 8x8 generator default: twice each dimension, four times the area.
    if (mapType == "urban-auto-x1") {
      config.blocksX = 4;
      config.blocksZ = 4;
    }
    if (mapType == "urban-merge" || mapType == "urban-elevated") config.arteryCount = 2;
    if (mapType == "urban" || mapType == "urban-merge") {
      config.elevatedHighway = tactics::OverpassMode::Off;
    }
    if (mapType == "urban-elevated") config.elevatedHighway = tactics::OverpassMode::On;
    if (mapType == "urban-full") {
      // Every optional detail layer forced on (issue #146).
      for (const char* name :
           {"lanes", "curbs", "furniture", "terrain", "interiors", "rail", "facades", "trees"}) {
        tactics::UrbanFeatureByName(&config.features, name)->mode = tactics::FeatureMode::On;
      }
    }
    if (const char* terrain = std::getenv("TBGWAF_TERRAIN")) {
      tactics::ParseFeatureMode(terrain, &config.features.terrain.mode);
    }
    // TBGWAF_BLOCK_CHARACTER=downtown|residential|industrial|mixed forces
    // every block's neighbourhood character (issue #151); unset/auto keeps
    // the per-block draw. Unknown values are ignored.
    if (const char* characterEnv = std::getenv("TBGWAF_BLOCK_CHARACTER")) {
      tactics::ParseBlockCharacter(characterEnv, &config.character);
    }
    tactics::Scene scene = tactics::GenerateUrbanMap(mapSeed, config);
    // Issues #397/#398: simplified continuation of this seed's city past the
    // playable square (its real street lines, blocks, parcels and overpass
    // carry on, in the same style as the playable map) for the renderer's
    // backdrop, out to ~2.2 map widths past the edge.
    scene.distantCity =
        tactics::BuildDistantCity(mapSeed, config, 5.4f * scene.mapHalfExtent);
    return scene;
  };
  // Chosen on the Game Mode screen; CTF turns on the neutral flag objective.
  bool ctfMode = false;
#ifdef __EMSCRIPTEN__
  bool ctfFromPreview = false;
#endif
  // The player's saved squad (once the Squad screen fetched it) arms Blue in
  // a local game; online matches get theirs from the server.
  std::optional<tactics::Squad> localSquad;
  auto makeMap = [&mapSeed, &mapType, &ctfMode, &makeBaseMap, &localSquad]() {
    tactics::Scene scene = makeBaseMap(mapSeed, mapType);
    tactics::ApplySpawnHints(&scene);
    scene.flag.enabled = ctfMode;
    if (localSquad) tactics::ApplySquad(&scene, Team::Blue, *localSquad);
    return scene;
  };
  GameLogic game(makeMap());
  // Orbit the deployment deck on water maps so zooming in does not go
  // through the platform to sea level.
  const auto fitMap = [&]() {
    const auto& scene = game.GetScene();
    for (auto& camera : cameras) {
      camera.target.y = scene.water && !scene.units.empty() ? scene.units.front().position.y : 0.f;
      camera.FitToExtent(scene.mapHalfExtent);
    }
  };
  fitMap();

  // Turn timeline (issue #143): this client's locally recorded match history
  // plus the view-only replay controller. One shared pair serves both panes
  // of a native window (they share the one GameLogic, so they share the one
  // history; either pane's strip drives the same replay), while each web
  // client instance records and replays its own -- replay never posts to the
  // bus, so the Blue-authority/Red-mirror protocol is untouched.
  tactics::TurnTimeline timeline;
  timeline.Reset(game);
  // Replay is per player: each pane has its own controller, so one player
  // can review the match while the other keeps planning (view-only; never
  // posts to the bus).
  std::array<tactics::TimelinePlayback, kMaxPanes> timelinePlayback;
  // Mouse-wheel airburst input not yet worth a whole fuse step (issue #513).
  float throwFuseWheel = 0.0f;
  bool halfSpeedToggleRequested = false;

  // Builder: the player-built scenes (in memory for the session; the first
  // card is a sample), each card's thumbnail texture and whether it needs a
  // re-render, the scene open in the editor / in play, and the session
  // recorder. A builder game is played hotseat on one screen; the recorder
  // keeps its log downloadable until the next builder game starts.
  std::vector<tactics::BuilderScene> builderScenes = {MakeSampleBuilderScene()};
  std::vector<GLuint> builderThumbnails(builderScenes.size(), 0);
  std::vector<bool> builderThumbnailDirty(builderScenes.size(), true);
  // With a game server configured the scenes are stored there (see
  // net::BuilderSceneSync): the id each scene has on the server ("" = not
  // stored yet), kept parallel to builderScenes.
  tactics::net::BuilderSceneSync sceneSync;
  std::vector<std::string> builderSceneIds(builderScenes.size());
  int builderIndex = -1;          // Scene open in the editor / played.
  bool builderGameActive = false;  // Gameplay was entered via start_builder_game.
  std::string builderLogSceneId;   // Scene id of the recorder's current log.
  std::string builderStatus;
  tactics::ReproRecorder reproRecorder([] { return static_cast<uint64_t>(SDL_GetTicks()); });
  // The editor's own view of the scene being built: a preview game rebuilt
  // whenever the scene changes (keyed on its serialization), its camera and
  // selection, and the figure being dragged in the viewport (-1 = none).
  GameLogic builderPreview;
  std::string builderPreviewKey;
  gfx::OrbitCamera builderCamera;
  tactics::ui::BuilderEditorState builderEditor;
  int builderDragFigure = -1;
  int builderDragBox = -1;           // Cube being dragged in the viewport (-1 = none).
  bool builderDragRotate = false;    // Shift held on grab: the drag turns the figure instead.
  glm::vec2 builderDragBoxGrab(0.0f);  // Cube center minus grab point (XZ).
  float builderDragPlaneY = 0.0f;    // Height of the plane the cube is dragged along.
  auto addBuilderScene = [&](tactics::BuilderScene bs, std::string id = "") {
    builderScenes.push_back(std::move(bs));
    builderSceneIds.push_back(std::move(id));
    builderThumbnails.push_back(0);
    builderThumbnailDirty.push_back(true);
    return static_cast<int>(builderScenes.size()) - 1;
  };
  auto deleteBuilderScene = [&](int index) {
    if (builderThumbnails[index] != 0) glDeleteTextures(1, &builderThumbnails[index]);
    if (!builderSceneIds[index].empty() && !sceneSync.Remove(builderSceneIds[index])) {
      builderStatus = "Server not connected: scene not deleted there";
    }
    builderScenes.erase(builderScenes.begin() + index);
    builderSceneIds.erase(builderSceneIds.begin() + index);
    builderThumbnails.erase(builderThumbnails.begin() + index);
    builderThumbnailDirty.erase(builderThumbnailDirty.begin() + index);
    if (builderIndex == index) builderIndex = -1;
    else if (builderIndex > index) --builderIndex;
  };
  // Opens scene `index` in the editor: fresh selection, camera fit to the map.
  auto openBuilderEditor = [&](int index) {
    builderIndex = index;
    builderEditor = {};
    builderDragFigure = -1;
    builderDragBox = -1;
    builderPreviewKey.clear();  // Rebuilt on the first editor frame.
    builderCamera = gfx::OrbitCamera();
    builderCamera.FitToExtent(builderScenes[index].mapHalfExtent);
    builderCamera.Update(1.0e3f);
  };

  // Navmesh boundary debug overlay ('N' toggles it): a full-map navmesh
  // built on first use (GameLogic's own is windowed per move, so the debug
  // view meshes the whole scene itself).
  bool showNavMeshDebug = false;
  bool navMeshDebugBuilt = false;
  tactics::NavMesh navMeshDebug;

  // Which team this client instance plays (web two-canvas mode); nullopt =
  // one window showing both teams.
  std::optional<Team> fixedTeam;
  // Until the simulator answers our hello (or the timeout passes), our fresh
  // local state may be stale relative to a match already in progress, so a
  // follower doesn't act on it.
  bool awaitingPeerSync = false;
  Uint32 peerSyncDeadline = 0;
#ifdef __EMSCRIPTEN__
  if (const int requested = tbgwaf_requested_player();
      requested >= 0 && !tbgwaf_has_server()) {
    fixedTeam = requested == 0 ? Team::Blue : Team::Red;
    tbgwaf_channel_open();
    tbgwaf_channel_post("H");
    awaitingPeerSync = *fixedTeam != Team::Blue;
    peerSyncDeadline = SDL_GetTicks() + kPeerSyncTimeoutMs;
  }
#endif
  // Server mode: this client plays against a remote opponent through the
  // authoritative server (src/server). The local GameLogic is only a
  // presentation mirror driven by net::RemoteClient; our team is assigned by
  // the server once an opponent has joined.
  std::unique_ptr<tactics::net::RemoteClient> remote;
  // A server is configured but no room was named by the page: the in-game
  // Room screen (Game Mode -> Online) picks one and connects (see
  // connectOnline). Empty on native builds and when the page names a room.
  std::string onlineServerUrl;
  bool connectedFromMenu = false;
  bool connectedFromResume = false;  // The menu connection resumes a stored match.
  tactics::ui::RoomForm roomForm;
  // My games: stored two-player matches, keyed by an anonymous
  // per-device token (empty natively: there is no server connection there).
  std::string deviceToken;
  bool gamesSocketOpen = false;  // Web build only.
  bool gamesAttempted = false;   // One fetch per visit to My games (no reconnect loop).
  Uint32 gamesOpenedAt = 0;
  tactics::ui::GamesMenu gamesMenu;
  tactics::ui::ThumbnailCache gameThumbnails;  // Kept across visits and list refreshes.
  bool gamesListChanged = false;  // Show the new list once before drawing thumbnails.
  unsigned resumeThumbnail = 0;   // The resumed card's picture, for the loading screen.
#ifdef __EMSCRIPTEN__
  {
    char* tokenRaw = tbgwaf_device_token();
    deviceToken = tokenRaw;
    std::free(tokenRaw);
  }
  {
    char* urlRaw = tbgwaf_server_url();
    const std::string serverUrl(urlRaw);
    std::free(urlRaw);
    if (!serverUrl.empty()) {
      char* roomRaw = tbgwaf_server_room();
      char* intentRaw = tbgwaf_server_room_intent();
      const bool spectate = tbgwaf_server_spectate() != 0;
      if (roomRaw[0] == '\0' && intentRaw[0] == '\0' && !spectate && !tbgwaf_auto_enter()) {
        onlineServerUrl = serverUrl;
        fixedTeam = Team::Blue;  // One pane; a local mirror until a room is chosen.
      } else {
        remote = std::make_unique<tactics::net::RemoteClient>(&game, roomRaw, intentRaw, spectate);
        remote->SetToken(deviceToken);
        char* botModeRaw = tbgwaf_server_bot_mode();
        remote->SetBotMode(botModeRaw);
        {
          const int choice = tbgwaf_map_choice();
          const double s = tbgwaf_map_seed();
          remote->SetMatchSetup(choice == 1 ? "urban" : choice == 2 ? "urban-x4"
                                                    : choice == 3 ? "hills"
                                                    : choice == 4 ? "oil-rig" : "",
                                s >= 0 ? std::optional<uint32_t>(static_cast<uint32_t>(s))
                                       : std::nullopt,
                                tbgwaf_default_ctf() != 0);
        }
        std::free(botModeRaw);
        fixedTeam = Team::Blue;  // Placeholder until the server's "start".
        tbgwaf_ws_open(serverUrl.c_str());
      }
      std::free(roomRaw);
      std::free(intentRaw);
    }
  }
#endif
  tactics::net::GamesClient gamesClient(deviceToken);
  // Squad menu: the device's saved guns, autosaved over a short-lived socket
  // while the Squad screen is up (and until the last change is acknowledged).
  tactics::net::SquadClient squadClient(deviceToken);
  tactics::ui::SquadMenu squadMenu;
  bool squadSocketOpen = false;  // Web build only.
  GLuint squadPreviewTexture = 0;
  auto syncGameRows = [&]() {
    gamesMenu.rows.clear();
    for (const auto& entry : gamesClient.entries()) {
      gamesMenu.rows.push_back({entry.id, tactics::net::GamesClient::Title(entry), entry.finished});
    }
    gamesListChanged = true;
  };
  bool remoteMode = remote != nullptr;
  const bool networked = fixedTeam.has_value();
  // The Blue instance (or the lone native window) simulates rounds; the Red
  // instance mirrors it during execution. A server-mode client never
  // simulates: the server is the only authority.
  bool isSimulator = !remoteMode && (!networked || *fixedTeam == Team::Blue);
  // HUD input tests (PR #426) only: single pane = Blue's view alone in a
  // local game (both teams otherwise split the window); HUD-only = skip the
  // 3D scene render (terrain, buildings, figures, shadows, AO, post) but keep
  // game state, cameras, figure projection and the whole HUD/ImGui path,
  // with flat figure markers drawn in place of the figures. Normal play sets
  // neither.
#ifdef __EMSCRIPTEN__
  const bool hudTestSinglePane = tbgwaf_page_flag("singlepane") != 0;
  const bool hudOnlyRender = tbgwaf_page_flag("hudonly") != 0;
#else
  auto envFlag = [](const char* name) {
    const char* v = std::getenv(name);
    return v && *v && std::strcmp(v, "0") != 0;
  };
  const bool hudTestSinglePane = envFlag("TBGWAF_SINGLE_PANE");
  const bool hudOnlyRender = envFlag("TBGWAF_HUD_ONLY");
#endif
  // Panes outside a builder game; a builder game is one hotseat pane.
  const int defaultPaneCount = networked || hudTestSinglePane ? 1 : kMaxPanes;
  // Builder hotseat: one screen plans for both teams, so the "pane team"
  // (whose HUD, overlays and input tags are used) follows the selected
  // figure, Blue when nothing is selected.
  auto hotseatTeam = [&]() {
    if (const auto selectedId = game.SelectedUnitId()) {
      if (const Unit* selected = game.FindUnit(*selectedId)) return selected->team;
    }
    return Team::Blue;
  };
  // Server-stored Builder scenes (web build, game server configured): the
  // Builder keeps a short-lived socket to the server while its screens are
  // up. The local scenes start empty and fill from the server's list (an
  // empty store is seeded with the sample scene).
  std::mt19937_64 sceneIdRng{std::random_device{}()};
  [[maybe_unused]] bool sceneSocketOpen = false;  // Web build only.
  bool sceneListSeeded = false;
  [[maybe_unused]] std::optional<std::vector<tactics::net::BuilderSceneSync::Stored>>
      pendingServerScenes;
  if (!onlineServerUrl.empty()) {
    for (GLuint texture : builderThumbnails) {
      if (texture != 0) glDeleteTextures(1, &texture);
    }
    builderScenes.clear();
    builderSceneIds.clear();
    builderThumbnails.clear();
    builderThumbnailDirty.clear();
  }
  // Stores scene `index` on the server (no-op without one). An editing
  // session's changes are saved when the editor is left.
  auto saveBuilderScene = [&](int index) {
    if (onlineServerUrl.empty() || index < 0 || index >= static_cast<int>(builderScenes.size())) {
      return;
    }
    if (builderSceneIds[index].empty()) {
      builderSceneIds[index] = tactics::net::BuilderSceneSync::NewId(sceneIdRng());
    }
    if (!sceneSync.Save(builderSceneIds[index], builderScenes[index])) {
      builderStatus = "Server not connected: scene not saved";
    }
  };
  // Merges the server's list into the local scenes: the server's copy wins
  // per id, local scenes the server doesn't have yet are kept and uploaded.
  [[maybe_unused]] auto applyServerScenes = [&](std::vector<tactics::net::BuilderSceneSync::Stored> stored) {
    std::vector<tactics::BuilderScene> localScenes = std::move(builderScenes);
    std::vector<std::string> localIds = std::move(builderSceneIds);
    for (GLuint texture : builderThumbnails) {
      if (texture != 0) glDeleteTextures(1, &texture);
    }
    builderScenes.clear();
    builderSceneIds.clear();
    builderThumbnails.clear();
    builderThumbnailDirty.clear();
    builderIndex = -1;
    for (auto& entry : stored) addBuilderScene(std::move(entry.scene), entry.id);
    std::vector<int> toUpload;
    for (size_t i = 0; i < localScenes.size(); ++i) {
      bool onServer = false;
      for (const auto& entry : stored) onServer = onServer || entry.id == localIds[i];
      if (onServer && !localIds[i].empty()) continue;
      toUpload.push_back(addBuilderScene(std::move(localScenes[i]), localIds[i]));
    }
    if (builderScenes.empty() && !sceneListSeeded) {
      toUpload.push_back(addBuilderScene(MakeSampleBuilderScene()));
    }
    sceneListSeeded = true;
    for (int index : toUpload) saveBuilderScene(index);
  };
  auto paneTeam = [&](int pane) {
    if (builderGameActive) return hotseatTeam();
    if (networked) return *fixedTeam;
    return pane == 0 ? Team::Blue : Team::Red;
  };
  std::string lastSentState;
  bool forceBroadcast = false;
#ifdef __EMSCRIPTEN__
  std::optional<tactics::ai::JevRequest> pendingJevRequest;
  // Candidates are validated a few ms per frame so planning never freezes the
  // page (and the other pane) while Jev's request is being prepared.
  std::optional<tactics::ai::JevRequestBuilder> jevBuilder;
  unsigned jevRequestNonce = 0;
  int observedAiGeneration = tbgwaf_ai_generation();
  bool jevErrorHold = false;
  int lastAutoCommittedRound = -1;
  // Seconds every figure has had a plan; the auto-commit waits a beat so both
  // teams' plan overlays are rendered before execution starts.
  float autoCommitHold = 0.0f;
  constexpr float kAutoCommitDelay = 0.75f;
  int lastReportedRound = -1;
  int lastReportedWinner = -2;
  InputMode lastReportedMode = InputMode::Executing;
#endif

  // Local-only debug panel state (defaults: FOV and shadows on, FPS shown).
  bool showRotationDome = true;  // Debug-panel flag (issue #298); on by default.
  gfx::RenderDebugOptions debugOptions;
  debugOptions.diorama = true;  // PR #485: tilt-shift + vignette on by default.
  debugOptions.distantCity = true;  // Issue #397: skyline beyond the playable map.
  // Visual preset (issue #515): the player's Dark / Light choice from the
  // Visual panel, remembered across reloads (first visit: Dark, the AO view
  // in the white-hot profile of PR #421 with NPR outlines on top). The AO
  // view is on in both, including in the smoke test (software GL needs the
  // longer smoke_test timeout).
  gfx::VisualPreset visualPreset = LoadVisualPreset();
  bool darkMode = visualPreset == gfx::VisualPreset::Dark;
  // Voxel AO quality (issue #447): the `ao=` URL param or TBGWAF_AO_* env
  // vars pin a preset (headless/scenario pinning); any explicit pin disables
  // the frame-budget auto-fallback in the loop. Unpinned, both visual
  // presets start on their tuned Mobile tier on every platform (PR #448
  // review, issue #515).
  gfx::AoQualityPreset aoPreset = gfx::kVisualPresetAoTier;
  bool aoPinned = false;
#ifdef __EMSCRIPTEN__
  if (const int preset = tbgwaf_ao_preset(); preset >= 0 && tbgwaf_ao_pinned() != 0) {
    aoPreset = static_cast<gfx::AoQualityPreset>(preset);
    aoPinned = true;
  }
#endif
  if (const char* presetEnv = std::getenv("TBGWAF_AO_PRESET")) {
    if (gfx::ParseAoQualityPreset(presetEnv, &aoPreset)) {
      aoPinned = true;
    } else {
      std::fprintf(stderr, "TBGWAF_AO_PRESET '%s' unknown (off/mobile/desktop/ultra)\n",
                   presetEnv);
    }
  }
  const int startupAoPresetIndex = static_cast<int>(aoPreset);
  int aoPresetIndex = startupAoPresetIndex;
  int aoOverBudgetFrames = 0;
  // Fine-grained overrides on top of the preset, each pinning the quality.
  // Read once; re-applied whenever a visual preset is selected.
  struct AoPin {
    const char* env;
    const char* module;
    void (*apply)(gfx::VoxelAoSettings&, double);
    double value;
  };
  std::array<AoPin, 8> aoPins = {{
      {"TBGWAF_AO_VOXEL", "tbgwafAoVoxel",
       [](gfx::VoxelAoSettings& a, double v) { a.enabled = v != 0.0; }, -1.0},
      {"TBGWAF_AO_SSAO", "tbgwafAoSsao",
       [](gfx::VoxelAoSettings& a, double v) { a.ssao = v != 0.0; }, -1.0},
      {"TBGWAF_AO_RAYS", "tbgwafAoRays",
       [](gfx::VoxelAoSettings& a, double v) { a.rayCount = std::clamp(static_cast<int>(v), 1, 256); },
       -1.0},
      {"TBGWAF_AO_GRID", "tbgwafAoGrid",
       [](gfx::VoxelAoSettings& a, double v) {
         a.voxelSize = std::clamp(static_cast<float>(v), 0.25f, 8.0f);
       },
       -1.0},
      {"TBGWAF_AO_DIST", "tbgwafAoDist",
       [](gfx::VoxelAoSettings& a, double v) {
         a.maxDistance = std::clamp(static_cast<float>(v), 1.0f, 64.0f);
       },
       -1.0},
      {"TBGWAF_AO_STRENGTH", "tbgwafAoStrength",
       [](gfx::VoxelAoSettings& a, double v) {
         a.strength = std::clamp(static_cast<float>(v), 0.0f, 4.0f);
       },
       -1.0},
      {"TBGWAF_AO_BOUNCE", "tbgwafAoBounce",
       [](gfx::VoxelAoSettings& a, double v) { a.bounce = v != 0.0; }, -1.0},
      {"TBGWAF_AO_SCALE", "tbgwafAoScale",
       [](gfx::VoxelAoSettings& a, double v) {
         a.resolutionScale = std::clamp(static_cast<float>(v), 0.25f, 1.0f);
       },
       -1.0},
  }};
  for (AoPin& pin : aoPins) {
#ifdef __EMSCRIPTEN__
    pin.value = tbgwaf_ao_number(pin.module);
#endif
    if (const char* text = std::getenv(pin.env)) pin.value = std::atof(text);
    if (pin.value >= 0.0) aoPinned = true;
  }
  const bool aoStartupPinned = aoPinned;
  const auto applyAoPins = [&aoPins](gfx::VoxelAoSettings& voxelAo) {
    for (const AoPin& pin : aoPins) {
      if (pin.value >= 0.0) pin.apply(voxelAo, pin.value);
    }
  };
  // Per-preset look memory (PR #448 follow-up): the soft-lighting and AO
  // sliders persist per AO tier within a session -- switching tiers saves
  // the current values into the old tier's slot and restores the new one's;
  // the debug panel's "Reset to preset" rebuilds the active slot from the
  // tier's defaults. The memory belongs to the active visual preset and is
  // rebuilt on every switch, so Dark's tuning never leaks into Light.
  gfx::VisualLookMemory presetLooks(visualPreset);
  // Applies every setting of `preset` (issue #515). A tier hand-picked in
  // the debug panel goes back to the preset's own; an `ao=` / TBGWAF_AO_*
  // pin is kept (with its knob overrides re-applied) and an unpinned
  // frame-budget fallback stays where it fell.
  const auto selectVisualPreset = [&](gfx::VisualPreset preset) {
    visualPreset = preset;
    darkMode = preset == gfx::VisualPreset::Dark;
    if (aoStartupPinned) {
      aoPresetIndex = startupAoPresetIndex;
    } else if (aoPinned) {
      aoPresetIndex = static_cast<int>(gfx::kVisualPresetAoTier);
      aoPinned = false;
    }
    aoOverBudgetFrames = 0;
    presetLooks.Reset(preset);
    gfx::ApplyVisualPreset(preset, static_cast<gfx::AoQualityPreset>(aoPresetIndex),
                           &debugOptions);
    applyAoPins(debugOptions.voxelAo);
    presetLooks.Save(aoPresetIndex, debugOptions);
  };
  selectVisualPreset(visualPreset);
  bool showFps = true;
  // Server memory graph (debug-panel flag, on by default): 1 Hz server RSS
  // samples in a draggable top-right panel, remote matches only.
  bool showServerMemory = true;
  std::vector<float> serverMemoryMib;
  float smoothedFps = 0.0f;
  float frameMs = 0.0f;
  float fovMs = 0.0f;
  gfx::RenderFrameStats frameStats;
  // Server-held bomb (remote matches): what this client last asked for, for
  // the panel and the marker (the mirror's game never holds the bomb).
  bool remoteBombPlaced = false;
  bool debugGrenadeAiming = false;     // Debug grenade: waiting for a map click.
  bool debugGrenadeHasTarget = false;  // Cursor is over a surface this frame.
  glm::vec3 debugGrenadeTarget{0.0f};
  int debugGrenadeAimPane = 0;
  bool remoteBombArmed = false;
  bool remoteBombDirty = false;       // A move not sent yet (drags are throttled).
  bool remoteBombWasPlayingBack = false;
  Uint32 remoteBombSentTicks = 0;
  size_t remoteBombWorldSeen = 0;     // World-log size when it was armed.
  ui::BombPanelState bombPanel;  // Debug bomb (issue #350), debug-panel driven.

  // Starts a hotseat game on builder scene `index`: per-session reset and a
  // fresh recording (the log embeds the scene), cameras framed on it.
  auto startBuilderGame = [&](int index) {
    builderIndex = index;
    builderGameActive = true;
    const tactics::BuilderScene& bs = builderScenes[index];
    uint32_t seed = SDL_GetTicks() * 2654435761u ^ static_cast<uint32_t>(std::time(nullptr));
    if (const char* seedEnv = std::getenv("TBGWAF_MAP_SEED")) {
      seed = static_cast<uint32_t>(std::strtoul(seedEnv, nullptr, 10));
    }
    tactics::InitBuilderGame(&game, bs, seed);
    builderLogSceneId = tactics::BuilderSceneLogId(bs);
    reproRecorder.Start(game, builderLogSceneId, seed, UtcTimestamp(false),
                        tactics::SerializeBuilderScene(bs));
    game.SetInputRecorder(&reproRecorder);
    timeline.Reset(game);
    for (auto& playback : timelinePlayback) playback.Reset();
    navMeshDebugBuilt = false;
    showNavMeshDebug = false;
    for (auto& camera : cameras) FitCameraToBuilderScene(&camera, bs);
    builderStatus.clear();
    // Builder play is local to this instance: no peer sync to wait for.
    awaitingPeerSync = false;
  };
  // Ends a builder game (Stop): the recorder stops listening but keeps the
  // log for Download.
  auto stopBuilderGame = [&]() {
    game.SetInputRecorder(nullptr);
    builderGameActive = false;
    for (auto& playback : timelinePlayback) playback.Reset();
  };
  // Leaving the Builder for the Game Mode menu: drop the builder game so it
  // is never published, and (web) rejoin the peer's match -- ask it for its
  // state; the simulator re-broadcasts ours.
  auto leaveBuilderFlow = [&]() {
    stopBuilderGame();
    game.Reset(makeMap());
    timeline.Reset(game);
    for (auto& playback : timelinePlayback) playback.Reset();
    navMeshDebugBuilt = false;
    showNavMeshDebug = false;
    lastSentState.clear();
    forceBroadcast = isSimulator;
#ifdef __EMSCRIPTEN__
    if (networked) {
      tbgwaf_channel_post("H");
      awaitingPeerSync = !isSimulator;
      peerSyncDeadline = SDL_GetTicks() + kPeerSyncTimeoutMs;
    }
#endif
  };
#ifdef __EMSCRIPTEN__
  // Builder screens and builder games are single-instance: a networked
  // instance in them neither sends nor applies bus messages.
  auto inBuilderFlow = [&](tbgwaf_flow::State state) {
    return state == tbgwaf_flow::State::Builder || state == tbgwaf_flow::State::BuilderEdit ||
           (state == tbgwaf_flow::State::Gameplay && builderGameActive);
  };
#endif

  bool quit = false;
  constexpr float kClickDragThresholdPx = 5.0f;
  constexpr Uint32 kDoubleClickMs = 400;
  int lastClickUnitId = -1;  // Figure hit by the previous click, for double-click detection.
  int lastClickPane = -1;
  Uint32 lastClickTicks = 0;
  int leftDragPane = -1;  // -1 = not dragging; else the pane a left-drag (pan) started in.
  int aimedUnitId = -1;  // Unit whose planned-move ghost is being dragged, or -1.
  int aimedPane = -1;    // Pane the ghost grab started in.
  int gizmoUnitId = -1;  // Unit whose aim-gizmo handle is being dragged, or -1.
  int gizmoPane = -1;    // Pane the gizmo grab started in.
  float leftDragDistance = 0.0f;  // Accumulated pixels moved during the current left-drag.
  int rightDragPane = -1;  // -1 = not dragging; else the pane a right-drag started in.
  glm::vec3 hoveredGroundPoint(0.0f);
  bool hasHoveredGroundPoint = false;

  // Headless CI (xvfb) has no real user input; bound the run so the smoke
  // test still exits on its own after exercising a few frames.
  const bool isSmokeTest = std::getenv("TBGWAF_SMOKE_TEST") != nullptr;
#ifndef __EMSCRIPTEN__
  // TBGWAF_HUD_TEST=mouse|touch: scripted HUD input test (PR #426) -- walks
  // the menu like the smoke test, then drives real SDL input at the squad
  // cards and figures and asserts selection and frame progress. The process
  // exit code is the test result.
  std::unique_ptr<hudtest::Driver> hudTestDriver = hudtest::Driver::FromEnv();
  int hudTestExitCode = 0;
#endif
  // TBGWAF_SMOKE_BUILDER=1 walks into the Builder instead (thumbnails, the
  // editor) and plays the sample scene hotseat, with a scripted round, and
  // TBGWAF_REPRO_OUT=<path> writes the recorded log on exit (ctest
  // builder_smoke_test replays it).
  const bool isSmokeBuilder = isSmokeTest && std::getenv("TBGWAF_SMOKE_BUILDER") != nullptr;
  int frameCount = 0;
  const int kSmokeTestMaxFrames = isSmokeBuilder ? 240 : 60;
  Uint32 lastFrameTicks = SDL_GetTicks();
  // App-level screen (Splash -> Map Select -> gameplay), generated from
  // flow/app_flow.yaml.
  tbgwaf_flow::State screen = tbgwaf_flow::kInitialState;
  // "Download log" (issue #532): a debug bundle of whatever the client has
  // right now, plus the server's record when it answers within a few seconds
  // over whichever socket is open (the match's or My games'). Never blocks:
  // without a server the client half is saved alone, saying why.
  enum class BundleSocket { None, Games, Remote };
  std::unique_ptr<tactics::net::DebugBundleRequest> debugBundle;
  BundleSocket debugBundleSocket = BundleSocket::None;
  tactics::ui::LogButton menuLog;   // The menus' button and its status line.
  std::string matchLogStatus;       // The match panel's.
  auto startDebugBundle = [&](int row) {
    if (debugBundle) return;  // One at a time.
    tactics::net::Json context;
    context.Set("screen", static_cast<int>(screen));
    context.Set("in_match", tactics::net::Json(screen == tbgwaf_flow::State::Gameplay));
    context.Set("online_menu", tactics::net::Json(!onlineServerUrl.empty()));
    context.Set("round", game.RoundNumber());
    std::string gameId;
    const tactics::net::RemoteClient* match = remoteMode ? remote.get() : nullptr;
    const auto& entries = gamesClient.entries();
    if (row >= 0 && row < static_cast<int>(entries.size())) {
      const auto& e = entries[row];
      gameId = e.id;
      context.Set("row", tactics::net::Json(tactics::net::Json::Object{
                             {"id", tactics::net::Json(e.id)},
                             {"room", tactics::net::Json(e.room)},
                             {"team", tactics::net::Json(e.team)},
                             {"seed", tactics::net::Json(static_cast<double>(e.seed))},
                             {"map", tactics::net::Json(e.map)},
                             {"ctf", tactics::net::Json(e.ctf)},
                             {"finished", tactics::net::Json(e.finished)},
                             {"round", tactics::net::Json(e.round)}}));
      match = nullptr;
    } else if (match) {
      gameId = match->game_id();
    }
    debugBundle = std::make_unique<tactics::net::DebugBundleRequest>(
        tactics::net::DebugClientHalf(match, std::move(context)), gameId, SDL_GetTicks());
    debugBundleSocket = BundleSocket::None;
#ifdef __EMSCRIPTEN__
    const bool remoteSocket =
        remoteMode && (remote->status() == tactics::net::RemoteClient::Status::Playing ||
                       remote->status() == tactics::net::RemoteClient::Status::Waiting ||
                       remote->status() == tactics::net::RemoteClient::Status::OpponentLeft);
    if (match && remoteSocket) {
      tbgwaf_ws_send(debugBundle->RequestFrame(deviceToken).c_str());
      debugBundleSocket = BundleSocket::Remote;
    } else if (!gameId.empty() && gamesSocketOpen && gamesMenu.loaded) {
      tbgwaf_ws_send(debugBundle->RequestFrame(deviceToken).c_str());
      debugBundleSocket = BundleSocket::Games;
    } else if (gameId.empty() && !match) {
      debugBundle->ServerUnavailable("no game selected (a menu)");
    } else {
      debugBundle->ServerUnavailable("not connected to the server");
    }
#else
    debugBundle->ServerUnavailable("native build: no server connection");
#endif
  };
  // Saves the bundle once it is complete (answer, refusal, closed socket or timeout).
  auto pollDebugBundle = [&]() {
    if (!debugBundle || !debugBundle->Poll(SDL_GetTicks())) return;
    const std::string where = SaveDebugBundle(*debugBundle);
    std::string status = where.empty() ? "Download failed" : "Saved " + where;
    if (!where.empty() && !debugBundle->hasServer()) status += " (client only)";
    menuLog.status = matchLogStatus = status;
    debugBundle.reset();
    debugBundleSocket = BundleSocket::None;
  };
#ifndef __EMSCRIPTEN__
  // TBGWAF_REPRO_LOG=<file>: replay a recorded session (a Builder log, or a
  // registry demo-scene log) into the live game (the turn timeline records
  // it, so it can be scrubbed) and open straight on the result. View-only:
  // the loaded session is not re-recorded. A Builder log's scene is added to
  // the Builder's cards and shown hotseat, as it was played.
  if (const char* logPath = std::getenv("TBGWAF_REPRO_LOG")) {
    std::ifstream in(logPath, std::ios::binary);
    std::stringstream buffer;
    buffer << in.rdbuf();
    if (!in) {
      std::fprintf(stderr, "TBGWAF_REPRO_LOG: cannot read %s\n", logPath);
      return 1;
    }
    tactics::ReproLog parsed;
    std::string parseError;
    if (!tactics::ParseReproLog(buffer.str(), &parsed, &parseError)) {
      std::fprintf(stderr, "TBGWAF_REPRO_LOG: %s\n", parseError.c_str());
      return 1;
    }
    // Restart the timeline on the session's initial state (so its Start tick
    // is the session's): replaying the header alone sets the game up exactly
    // as the full replay below will, without applying any entry.
    tactics::ReproLog headerOnly;
    headerOnly.header = parsed.header;
    const tactics::ReplayReport setup =
        tactics::ReplayAnyLog(tactics::SerializeReproLog(headerOnly), &game);
    if (!setup.error.empty()) {
      std::fprintf(stderr, "TBGWAF_REPRO_LOG: %s\n", setup.error.c_str());
      return 1;
    }
    timeline.Reset(game);
    const tactics::ReplayReport report = tactics::ReplayAnyLog(
        buffer.str(), &game, nullptr, [&](const tactics::ReproEntry&, float dt) {
          game.UpdateSightingMemory(dt);
          timeline.Observe(game, dt);
        });
    if (!report.error.empty()) {
      std::fprintf(stderr, "TBGWAF_REPRO_LOG: %s\n", report.error.c_str());
      return 1;
    }
    timeline.Observe(game, 0.0f);
    const std::string loaded = std::string("Loaded ") + logPath + ": " +
                               std::to_string(report.mismatches.size()) + " hash mismatch(es)";
    std::fprintf(stderr, "%s\n", loaded.c_str());
    tactics::BuilderScene loadedScene;
    if (!parsed.header.builderScene.empty() &&
        tactics::ParseBuilderScene(parsed.header.builderScene, &loadedScene)) {
      builderIndex = addBuilderScene(loadedScene);
      builderGameActive = true;
      builderStatus = loaded;
      for (auto& camera : cameras) FitCameraToBuilderScene(&camera, loadedScene);
    } else {
      fitMap();
    }
    screen = tbgwaf_flow::State::Gameplay;
  }
#endif
  auto runFrame = [&]() {
#ifdef __EMSCRIPTEN__
    // A restart from the page (e.g. switching to Jev vs Jev) pulls this
    // instance out of the Builder back into the shared match.
    const bool pageRestart = tbgwaf_take_restart() && networked && !remoteMode;
    if (pageRestart && inBuilderFlow(screen)) {
      leaveBuilderFlow();
      screen = tbgwaf_flow::State::GameMode;
    }
    // Jev never plays a builder game.
    const bool aiEnabled = networked && tbgwaf_ai_enabled() && !inBuilderFlow(screen);
    const bool aiPaused = tbgwaf_ai_paused();
    const int aiGeneration = tbgwaf_ai_generation();
    if (aiGeneration != observedAiGeneration) {
      observedAiGeneration = aiGeneration;
      pendingJevRequest.reset();
      jevBuilder.reset();
      jevErrorHold = false;
    }
    if (tbgwaf_take_ai_retry()) jevErrorHold = false;
    // A server-mode page restarts by reloading into a fresh room; the local
    // game is only a mirror and must not be reset here.
    if (pageRestart) {
      // Jev vs Jev defaults to CTF; leaving it restores the menu's choice.
      const bool previewCtf = tbgwaf_default_ctf();
      if (previewCtf) ctfMode = true;
      else if (ctfFromPreview) ctfMode = false;
      ctfFromPreview = previewCtf;
      game.Reset(makeMap());
      pendingJevRequest.reset();
      jevBuilder.reset();
      jevErrorHold = false;
      lastAutoCommittedRound = -1;
      autoCommitHold = 0.0f;
      lastSentState.clear();
      forceBroadcast = isSimulator;
      awaitingPeerSync = false;
      navMeshDebugBuilt = false;
      showNavMeshDebug = false;
    }
    // Track our own canvas element's CSS size (half the page per canvas).
    if (networked) {
      const double cssW = tbgwaf_canvas_css_width();
      const double cssH = tbgwaf_canvas_css_height();
      int curW = 0, curH = 0;
      SDL_GetWindowSize(window, &curW, &curH);
      if (cssW >= 1.0 && cssH >= 1.0 &&
          (curW != static_cast<int>(cssW) || curH != static_cast<int>(cssH))) {
        SDL_SetWindowSize(window, static_cast<int>(cssW), static_cast<int>(cssH));
      }
    }
#endif
    int windowWidth = kInitialWindowWidth, windowHeight = kInitialWindowHeight;
    SDL_GetWindowSize(window, &windowWidth, &windowHeight);

    // --- Sync: apply the peer's state / answer its requests. ---
    auto isPlanningMode = [](InputMode mode) {
      return mode != InputMode::Executing && mode != InputMode::GameOver;
    };
#ifdef __EMSCRIPTEN__
    if (!onlineServerUrl.empty() && !remoteMode) {
      const bool wantSceneSocket = inBuilderFlow(screen);
      if (wantSceneSocket && !sceneSocketOpen) {
        tbgwaf_ws_open(onlineServerUrl.c_str());
        sceneSocketOpen = true;
      }
      while (sceneSocketOpen) {
        char* raw = tbgwaf_ws_next();
        if (!raw) break;
        const std::string event(raw);
        std::free(raw);
        if (event == "O") {
          sceneSync.OnOpen();
        } else if (event == "C") {
          sceneSync.OnClose();
          sceneSocketOpen = false;
        } else if (event.size() > 1 && event[0] == 'M') {
          if (sceneSync.OnMessage(event.substr(1))) {
            std::vector<tactics::net::BuilderSceneSync::Stored> stored;
            if (sceneSync.TakeLoaded(&stored)) pendingServerScenes = std::move(stored);
          } else if (!sceneSync.lastError().empty()) {
            builderStatus = "Server: " + sceneSync.lastError();
          }
        }
      }
      // Apply a fresh list on the Builder screen only (never under the editor).
      if (pendingServerScenes && screen == tbgwaf_flow::State::Builder) {
        applyServerScenes(std::move(*pendingServerScenes));
        pendingServerScenes.reset();
      }
      if (sceneSocketOpen) {
        for (const std::string& frame : sceneSync.TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
      }
      if (!wantSceneSocket && sceneSocketOpen) {
        tbgwaf_ws_close();
        sceneSync.OnClose();
        sceneSocketOpen = false;
        pendingServerScenes.reset();
      }
    }
    // My games: a short-lived socket fetches this device's stored matches.
    if (!onlineServerUrl.empty() && !remoteMode) {
      const bool wantGamesSocket = screen == tbgwaf_flow::State::MyGames;
      if (!wantGamesSocket) gamesAttempted = false;
      if (wantGamesSocket && !gamesSocketOpen && !gamesAttempted && !sceneSocketOpen &&
          !squadSocketOpen) {
        gamesAttempted = true;
        gamesMenu.loaded = false;
        gamesMenu.status.clear();
        tbgwaf_ws_open(onlineServerUrl.c_str());
        gamesSocketOpen = true;
        gamesOpenedAt = SDL_GetTicks();
      }
      while (gamesSocketOpen) {
        char* raw = tbgwaf_ws_next();
        if (!raw) break;
        const std::string event(raw);
        std::free(raw);
        if (event == "O") {
          gamesClient.OnOpen();
          for (const std::string& frame : gamesClient.TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
        } else if (event == "C") {
          if (debugBundle && debugBundleSocket == BundleSocket::Games) debugBundle->OnClose();
          if (gamesClient.OnClose()) {
            syncGameRows();
            gamesMenu.status = "Disconnected: reopen My games to check the delete.";
          }
          gamesSocketOpen = false;
          if (!gamesMenu.loaded) gamesMenu.status = "Could not reach the server.";
        } else if (event.size() > 1 && event[0] == 'M') {
          if (debugBundle && debugBundle->OnMessage(event.substr(1))) continue;
          if (gamesClient.OnMessage(event.substr(1))) {
            gamesMenu.loaded = gamesClient.loaded();
            gamesMenu.confirmDeleteId.clear();
            syncGameRows();
            gameThumbnails.Prune(gamesClient, [](unsigned texture) {
              const GLuint id = texture;
              glDeleteTextures(1, &id);
            });
          }
          gamesMenu.status =
              gamesClient.lastError().empty() ? "" : "Server: " + gamesClient.lastError();
        }
      }
      if (wantGamesSocket && gamesSocketOpen && !gamesMenu.loaded &&
          SDL_GetTicks() - gamesOpenedAt > 8000) {
        tbgwaf_ws_close();
        gamesClient.OnClose();
        gamesSocketOpen = false;
        gamesMenu.status = "Could not reach the server.";
      }
      if (!wantGamesSocket && gamesSocketOpen) {
        tbgwaf_ws_close();
        gamesClient.OnClose();
        gamesSocketOpen = false;
        if (debugBundle && debugBundleSocket == BundleSocket::Games) debugBundle->OnClose();
      }
    }
    // Squad: another short-lived socket; it stays up after leaving the
    // screen until the last change is acknowledged.
    if (!onlineServerUrl.empty() && !remoteMode) {
      const bool wantSquadSocket = screen == tbgwaf_flow::State::Squad;
      if (wantSquadSocket && !squadSocketOpen && !sceneSocketOpen && !gamesSocketOpen) {
        squadMenu.status.clear();
        tbgwaf_ws_open(onlineServerUrl.c_str());
        squadSocketOpen = true;
      }
      while (squadSocketOpen) {
        char* raw = tbgwaf_ws_next();
        if (!raw) break;
        const std::string event(raw);
        std::free(raw);
        if (event == "O") {
          squadClient.OnOpen();
        } else if (event == "C") {
          squadClient.OnClose();
          squadSocketOpen = false;
          if (!squadClient.loaded()) squadMenu.status = "Could not reach the server.";
        } else if (event.size() > 1 && event[0] == 'M') {
          squadClient.OnMessage(event.substr(1));
        }
      }
      if (squadSocketOpen) {
        for (const std::string& frame : squadClient.TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
        if (!wantSquadSocket && squadClient.saved()) {
          tbgwaf_ws_close();
          squadClient.OnClose();
          squadSocketOpen = false;
        }
      }
      if (squadClient.loaded()) localSquad = squadClient.squad();
    }
    if (remoteMode) {
      while (char* raw = tbgwaf_ws_next()) {
        const std::string event(raw);
        std::free(raw);
        if (event == "O") {
          remote->OnOpen();
        } else if (event == "C") {
          if (debugBundle && debugBundleSocket == BundleSocket::Remote) debugBundle->OnClose();
          remote->OnClose();
        } else if (event.size() > 1 && event[0] == 'M') {
          if (debugBundle && debugBundle->OnMessage(event.substr(1))) continue;
          remote->OnMessage(event.substr(1));
        }
      }
      if (remote->team()) fixedTeam = remote->team();
      if (remote->ConsumeMatchStarted()) {
        pendingJevRequest.reset();
        jevBuilder.reset();
        jevErrorHold = false;
        lastAutoCommittedRound = -1;
        timeline.Reset(game);
        for (auto& playback : timelinePlayback) playback.Reset();
        fitMap();
      }
      // A room picked in the menu that the server refused (unknown / full):
      // back to the Room screen with the reason.
      if (connectedFromMenu && remote->status() == tactics::net::RemoteClient::Status::Rejected) {
        roomForm.error = remote->lastError();
        if (connectedFromResume) gamesMenu.status = remote->lastError();
        tbgwaf_ws_close();
        remote.reset();
        remoteMode = false;
        isSimulator = true;
        connectedFromMenu = false;
        if (connectedFromResume) {
          // The stored game is gone (database reset, or never existed).
          screen = tbgwaf_flow::State::MyGames;
        } else {
          screen = tbgwaf_flow::State::Room;
        }
        connectedFromResume = false;
      }
    } else if (networked) {
      // Builder screens/games are local: the peer's messages are drained
      // and dropped (leaving the Builder resyncs, see leaveBuilderFlow).
      const bool dropMessages = inBuilderFlow(screen);
      while (char* raw = tbgwaf_channel_next()) {
        const std::string msg(raw);
        std::free(raw);
        if (dropMessages) continue;
        if (msg == "H") {
          forceBroadcast = true;  // A peer just opened: hand it our state.
        } else if (msg == "C") {
          if (isSimulator && game.CanCommitRound()) game.CommitRound();
        } else if (msg == "N") {
          if (isSimulator && game.Mode() == InputMode::GameOver) {
            game.Reset(makeMap());
            timeline.Reset(game);
            for (auto& playback : timelinePlayback) playback.Reset();
            navMeshDebugBuilt = false;
            showNavMeshDebug = false;
          }
        } else if (msg.size() > 2 && (msg[0] == 'S' || msg[0] == 'P') && msg[1] == ' ') {
          GameSnapshot snap;
          if (!DeserializeSnapshot(msg.substr(2), &snap)) continue;
          if (msg[0] == 'S' && !isSimulator) {
            // Simulator state. Mid-planning of the same round we only learn
            // the simulator's team's plans (keeping our own plans and
            // selection); otherwise (execution, game over, a new round) we
            // take its whole state.
            const bool samePlanning = isPlanningMode(snap.mode) &&
                                      isPlanningMode(game.Mode()) &&
                                      snap.roundNumber == game.RoundNumber();
            const bool ok = samePlanning ? game.ImportTeamPlans(snap, Team::Blue)
                                         : game.ImportState(snap);
            if (ok) awaitingPeerSync = false;
          } else if (msg[0] == 'P' && isSimulator) {
            // The follower's plans for its own team, only meaningful while
            // we're planning the same round.
            if (isPlanningMode(game.Mode()) && snap.roundNumber == game.RoundNumber()) {
              game.ImportTeamPlans(snap, Team::Red);
            }
          }
        }
      }
      if (awaitingPeerSync && SDL_GetTicks() >= peerSyncDeadline) awaitingPeerSync = false;
    }
#endif

    const bool builderHotseat = screen == tbgwaf_flow::State::Gameplay && builderGameActive;
    const bool builderEditing = screen == tbgwaf_flow::State::BuilderEdit && builderIndex >= 0 &&
                                builderIndex < static_cast<int>(builderScenes.size());
    const int paneCount = builderHotseat ? 1 : defaultPaneCount;
    // The editor's 3D viewport: the window left of its side panel.
    const PaneRect editorRect{
        0, std::max(1, windowWidth - static_cast<int>(tactics::ui::BuilderPanelWidth(windowWidth)))};
    auto cameraForPane = [&](int pane) -> gfx::OrbitCamera& {
      return builderEditing ? builderCamera : cameras[pane];
    };
    // Shift+scroll while aiming a throw (issue #513): slides the blast point
    // along the arc -- back toward the hand scrolling down (an airburst),
    // forward up to the full fuse. `ticks` are wheel notches (fractional
    // for trackpads); whole sim steps only, so fractions accumulate. False
    // (nothing done) unless `pane`'s team is aiming a throw live.
    auto aimFuseWheel = [&](int pane, float ticks) {
      const tactics::Unit* aimer = game.FindUnit(game.SelectedUnitId().value_or(-1));
      if (builderEditing || game.Mode() != InputMode::AwaitingThrowTarget || !aimer ||
          aimer->team != paneTeam(pane) || timelinePlayback[pane].Active()) {
        return false;
      }
      constexpr float kFuseSecondsPerTick = 0.1f;
      const float step = tactics::constants::kSimStepSeconds;
      throwFuseWheel += ticks * kFuseSecondsPerTick;
      const float steps = std::trunc(throwFuseWheel / step);
      if (steps != 0.0f) {
        throwFuseWheel -= steps * step;
        game.SetThrowFuse(game.ThrowAimFuse() + steps * step, paneTeam(pane));
      }
      return true;
    };
    std::array<PaneRect, kMaxPanes> paneRects;
    for (int pane = 0; pane < paneCount; ++pane) {
      paneRects[pane] = ComputePaneRect(pane, paneCount, windowWidth);
    }

    // Mouse-driven game input (world picking) must not be dispatched until
    // io.WantCaptureMouse reflects the UI actually built *this* frame:
    // checking it during event polling (before ImGui::NewFrame()/the UI
    // pass) reads a stale value from the previous frame, letting clicks
    // meant for an ImGui button leak into world-space picking (or vice
    // versa). So we just record raw input here and dispatch it below, after
    // the UI for this frame has been built.
    bool leftClickPending = false;
    int leftClickX = 0, leftClickY = 0;
    bool escapePending = false;
    bool enterPending = false;
    int mouseX = 0, mouseY = 0;
    SDL_GetMouseState(&mouseX, &mouseY);

#ifdef __EMSCRIPTEN__
    tbgwaf_set_legacy_rotate(showRotationDome ? 0 : 1);
    tbgwaf_set_aim_wheel(game.Mode() == InputMode::AwaitingThrowTarget ? 1 : 0);
    {
      // Touch pinch/drag and trackpad scroll/pinch gestures (see
      // tbgwaf_bind_canvas). Scroll/two-finger drag rotates; pinch zooms.
      float g[5];
      if (tbgwaf_take_gesture(g) && !ImGui::GetIO().WantCaptureMouse) {
        constexpr float kRotateSpeed = 0.005f;
        constexpr float kPinchZoom = 0.01f;  // Fraction of distance per unit.
        const float scale = tbgwaf_canvas_css_width() > 0
                                ? static_cast<float>(windowWidth / tbgwaf_canvas_css_width())
                                : 1.0f;
        const int gesturePane = PaneForX(static_cast<int>(g[3] * scale), paneCount, windowWidth);
        gfx::OrbitCamera& camera = cameras[gesturePane];
        camera.Rotate(-g[0] * kRotateSpeed, g[1] * kRotateSpeed);
        camera.Zoom(g[2] * kPinchZoom * camera.TargetDistance());
        if (g[4] != 0.0f) aimFuseWheel(gesturePane, g[4]);
      }
    }
#endif
    SDL_Event event;
    while (SDL_PollEvent(&event)) {
      ImGui_ImplSDL2_ProcessEvent(&event);

      if (event.type == SDL_QUIT) {
        quit = true;
      } else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_RIGHT) {
        rightDragPane = PaneForX(event.button.x, paneCount, windowWidth);
      } else if (event.type == SDL_MOUSEBUTTONUP && event.button.button == SDL_BUTTON_RIGHT) {
        rightDragPane = -1;
      } else if (event.type == SDL_MOUSEBUTTONDOWN && event.button.button == SDL_BUTTON_LEFT) {
        leftDragPane = PaneForX(event.button.x, paneCount, windowWidth);
        leftDragDistance = 0.0f;
        // Grabbing a planned move's wireframe ghost re-aims its final facing
        // (instead of panning) until the button is released.
        aimedUnitId = -1;
        aimedPane = -1;
        gizmoUnitId = -1;
        gizmoPane = -1;
        builderDragFigure = -1;
        builderDragBox = -1;
        if (builderEditing && !ImGui::GetIO().WantCaptureMouse &&
            event.button.x < editorRect.x + editorRect.width) {
          // Editor: pressing on a figure drags it (instead of panning) until
          // the button is released.
          const gfx::Ray grabRay = builderCamera.ScreenPointToRay(
              static_cast<float>(event.button.x - editorRect.x), static_cast<float>(event.button.y),
              static_cast<float>(editorRect.width), static_cast<float>(windowHeight));
          builderDragFigure = PickBuilderFigure(grabRay, builderScenes[builderIndex]);
          builderDragRotate = (SDL_GetModState() & KMOD_SHIFT) != 0;
          if (builderDragFigure >= 0) {
            builderEditor.selectedFigure = builderDragFigure;
            builderEditor.selectedBox = builderEditor.selectedBuilding = -1;
          } else {
            // No figure under the cursor: a cube is dragged on a plane at its
            // top, keeping the grab offset.
            builderDragBox = PickBuilderBox(grabRay, builderScenes[builderIndex]);
            if (builderDragBox >= 0) {
              const tactics::BuilderBox& box = builderScenes[builderIndex].boxes[builderDragBox];
              builderDragPlaneY = tactics::BoxTop(box);
              builderDragBoxGrab = glm::vec2(box.cx, box.cz);
              if (RayHitsPlaneY(grabRay, builderDragPlaneY, &builderDragBoxGrab.x,
                                &builderDragBoxGrab.y)) {
                const glm::vec2 center(box.cx, box.cz);
                builderDragBoxGrab = center - builderDragBoxGrab;
              } else {
                builderDragBoxGrab = glm::vec2(0.0f);
              }
              builderEditor.selectedBox = builderDragBox;
              builderEditor.selectedFigure = builderEditor.selectedBuilding = -1;
            }
          }
        }
        if (screen == tbgwaf_flow::State::Gameplay && isPlanningMode(game.Mode()) &&
            !awaitingPeerSync && !timelinePlayback[leftDragPane].Active() &&
            !ImGui::GetIO().WantCaptureMouse) {
          const PaneRect& grabRect = paneRects[leftDragPane];
          const Team grabTeam = paneTeam(leftDragPane);
          const gfx::Ray grabRay = cameras[leftDragPane].ScreenPointToRay(
              static_cast<float>(event.button.x - grabRect.x), static_cast<float>(event.button.y),
              static_cast<float>(grabRect.width), static_cast<float>(windowHeight));
          // The aim gizmo's intersection handle takes the grab first: an
          // attack position's two-axis crosshair floats in front of the
          // ghost, and dragging it steers yaw and pitch together.
          for (const Unit& unit : game.GetScene().units) {
            if (!unit.alive || (!builderHotseat && unit.team != grabTeam) ||
                unit.plan.type != tactics::PlannedActionType::Move || unit.plan.movePath.empty()) {
              continue;
            }
            const glm::vec3 dest = unit.plan.movePath.back();
            float normalYaw = 0.0f;
            if (!tactics::ClassifyAttackPosition(game.SightObstacles(), dest, &normalYaw)) continue;
            const glm::vec3 handle = gfx::AimGizmoHandle(
                gfx::AimGizmoCenter(dest, normalYaw),
                tactics::ClampAttackFacing(unit.plan.endFacingYaw, normalYaw),
                tactics::ClampAttackPitch(unit.plan.endFacingPitch));
            if (gfx::RayPointDistance(grabRay.origin, grabRay.direction, handle) <=
                gfx::kAimGizmoGrabRadius) {
              gizmoUnitId = unit.id;
              gizmoPane = leftDragPane;
              break;
            }
          }
          if (gizmoUnitId < 0 && std::fabs(grabRay.direction.y) > 1e-4f) {
            constexpr float kGrabRadius = 0.7f;
            for (const Unit& unit : game.GetScene().units) {
              // Hotseat: either team's ghosts can be grabbed.
              if (!unit.alive || (!builderHotseat && unit.team != grabTeam) ||
                  unit.plan.type != tactics::PlannedActionType::Move || unit.plan.movePath.empty()) {
                continue;
              }
              const glm::vec3 dest = unit.plan.movePath.back();
              const float t = (dest.y + 0.9f - grabRay.origin.y) / grabRay.direction.y;
              if (t <= 0.0f) continue;
              const glm::vec3 hit = grabRay.origin + grabRay.direction * t;
              if (glm::length(glm::vec2(hit.x - dest.x, hit.z - dest.z)) <= kGrabRadius) {
                aimedUnitId = unit.id;
                aimedPane = leftDragPane;
                break;
              }
            }
          }
        }
      } else if (event.type == SDL_MOUSEMOTION) {
        mouseX = event.motion.x;
        mouseY = event.motion.y;
        // While a ghost is grabbed, left-drag aims it (handled after the UI
        // pass) instead of panning the camera.
        if (leftDragPane >= 0 && !ImGui::GetIO().WantCaptureMouse) {
          if (aimedUnitId < 0 && gizmoUnitId < 0 && builderDragFigure < 0 && builderDragBox < 0) {
            constexpr float kPanSpeed = 0.0015f;
            // Drag the world under the cursor: target moves opposite to the drag.
            cameraForPane(leftDragPane)
                .Pan(-event.motion.xrel * kPanSpeed, event.motion.yrel * kPanSpeed);
          }
          leftDragDistance += std::hypot(static_cast<float>(event.motion.xrel),
                                          static_cast<float>(event.motion.yrel));
        }
        if (rightDragPane >= 0 && !ImGui::GetIO().WantCaptureMouse) {
          constexpr float kRotateSpeed = 0.005f;
          cameraForPane(rightDragPane)
              .Rotate(-event.motion.xrel * kRotateSpeed, event.motion.yrel * kRotateSpeed);
        }
      } else if (event.type == SDL_MOUSEWHEEL) {
        if (!ImGui::GetIO().WantCaptureMouse) {
          constexpr float kZoomSpeed = 0.625f;  // Fraction of current distance per tick.
          // preciseY carries fractional trackpad deltas; wheel.y is rounded to
          // whole ticks, which makes trackpad zoom steppy.
#if SDL_VERSION_ATLEAST(2, 0, 18)
          const float wheelY = event.wheel.preciseY;
#else
          const float wheelY = static_cast<float>(event.wheel.y);
#endif
          const int wheelPane = PaneForX(mouseX, paneCount, windowWidth);
          // Shift+scroll while aiming a throw sets the airburst fuse (issue
          // #513); any other scroll zooms, aiming or not. Shift often turns
          // the wheel horizontal (macOS), so x counts when y is 0.
#if SDL_VERSION_ATLEAST(2, 0, 18)
          const float wheelX = event.wheel.preciseX;
#else
          const float wheelX = static_cast<float>(event.wheel.x);
#endif
          const float fuseTicks = wheelY != 0.0f ? wheelY : -wheelX;
          if (!((SDL_GetModState() & KMOD_SHIFT) && fuseTicks != 0.0f &&
                aimFuseWheel(wheelPane, fuseTicks))) {
            gfx::OrbitCamera& camera = cameraForPane(wheelPane);
            camera.Zoom(-wheelY * kZoomSpeed * camera.TargetDistance());
          }
        }
      } else if (event.type == SDL_MOUSEBUTTONUP && event.button.button == SDL_BUTTON_LEFT) {
        // A drag that panned the camera must not also fire a click.
        if (leftDragDistance < kClickDragThresholdPx) leftClickPending = true;
        leftDragPane = -1;
        leftDragDistance = 0.0f;
        aimedUnitId = -1;
        aimedPane = -1;
        gizmoUnitId = -1;
        gizmoPane = -1;
        builderDragFigure = -1;
        builderDragBox = -1;
        leftClickX = event.button.x;
        leftClickY = event.button.y;
      } else if (event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_ESCAPE) {
        escapePending = true;
      } else if (event.type == SDL_KEYDOWN && (event.key.keysym.sym == SDLK_RETURN ||
                                               event.key.keysym.sym == SDLK_KP_ENTER)) {
        enterPending = true;
      } else if (event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_h &&
                 !event.key.repeat && !ImGui::GetIO().WantCaptureKeyboard) {
        halfSpeedToggleRequested = true;  // Replay half-speed shortcut.
      } else if (event.type == SDL_KEYDOWN && event.key.keysym.sym == SDLK_n &&
                 !ImGui::GetIO().WantCaptureKeyboard) {
        showNavMeshDebug = !showNavMeshDebug;
        if (showNavMeshDebug && !navMeshDebugBuilt) {
          navMeshDebug.Build(game.GetScene().obstacles, game.GetScene().mapHalfExtent,
                             tactics::constants::kAgentRadius, &game.GetScene().ground,
                             &game.GetScene().walkSurfaces, &game.GetScene().terrainTunnels);
          navMeshDebugBuilt = true;
        }
      }
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplSDL2_NewFrame();
    ImGui::NewFrame();
    // Half-speed replay toggle (HUD button or H): one session-wide setting,
    // applied to every pane's playback.
    if (halfSpeedToggleRequested) {
      const bool half = !timelinePlayback[0].HalfSpeed();
      for (auto& playback : timelinePlayback) playback.SetHalfSpeed(half);
      halfSpeedToggleRequested = false;
    }

    // Resume / Replay: until the server's state is in, the local game still
    // holds whatever map was there before, so none of the scene is drawn.
    if (screen == tbgwaf_flow::State::Gameplay && remoteMode && remote->resumeLoading()) {
      const bool lost = remote->status() == tactics::net::RemoteClient::Status::Disconnected;
      const bool back = tactics::ui::DrawResumeLoading(
          windowWidth, windowHeight, resumeThumbnail,
          lost ? "Could not reach the server." : "Resuming...");
#ifdef __EMSCRIPTEN__
      for (const std::string& frame : remote->TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
      if (back) {
        tbgwaf_ws_close();
        remote.reset();
        remoteMode = false;
        isSimulator = true;
        connectedFromMenu = false;
        connectedFromResume = false;
        fixedTeam = Team::Blue;
        screen = tbgwaf_flow::State::MyGames;
      }
#else
      static_cast<void>(back);
#endif
      for (auto& camera : cameras) camera.Update(1.0e3f);  // No glide from the old map.
      lastFrameTicks = SDL_GetTicks();  // Waiting is not round-playback time.
      glViewport(0, 0, windowWidth, windowHeight);
      glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      ImGui::Render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      SDL_GL_SwapWindow(window);
      return;
    }

    // --- Builder editor (builder_edit): the scene being built, rendered
    // full-height left of the side panel, with its own camera. ---
    if (screen == tbgwaf_flow::State::BuilderEdit && !builderEditing) {
      screen = tbgwaf_flow::Next(screen, tbgwaf_flow::Event::BackToBuilder);  // Scene gone.
    }
    if (builderEditing) {
      tactics::BuilderScene& bs = builderScenes[builderIndex];
      const Uint32 nowTicks = SDL_GetTicks();
      builderCamera.Update(static_cast<float>(nowTicks - lastFrameTicks) / 1000.0f);
      lastFrameTicks = nowTicks;

      const tactics::ui::BuilderEditorActions editor =
          tactics::ui::DrawBuilderEditor(&bs, &builderEditor, windowWidth, windowHeight);

      // Deferred viewport input, now that WantCaptureMouse reflects this
      // frame's UI. Dragging a figure follows the walkable surface under the
      // cursor (ground or a cube top) and stays snapped onto it.
      auto editorRay = [&](int x, int y) {
        return builderCamera.ScreenPointToRay(
            static_cast<float>(x - editorRect.x), static_cast<float>(y),
            static_cast<float>(editorRect.width), static_cast<float>(windowHeight));
      };
      const bool uiWantsMouse = ImGui::GetIO().WantCaptureMouse;
      if (builderDragFigure >= 0 && builderDragFigure < static_cast<int>(bs.figures.size()) &&
          leftDragDistance >= kClickDragThresholdPx) {
        glm::vec3 point;
        if (IntersectGroundOrClimbTop(editorRay(mouseX, mouseY), builderPreview.GetScene(),
                                      &point)) {
          if (builderDragRotate) {
            const tactics::BuilderFigure& figure = bs.figures[builderDragFigure];
            if (std::hypot(point.x - figure.x, point.z - figure.z) > 0.1f) {
              tactics::ui::RotateBuilderFigure(&bs, builderDragFigure,
                                               std::atan2(point.z - figure.z, point.x - figure.x));
            }
          } else {
            tactics::ui::PlaceBuilderFigure(&bs, builderDragFigure, point.x, point.z);
          }
        }
      }
      if (builderDragBox >= 0 && builderDragBox < static_cast<int>(bs.boxes.size()) &&
          leftDragDistance >= kClickDragThresholdPx) {
        float hitX = 0.0f, hitZ = 0.0f;
        if (RayHitsPlaneY(editorRay(mouseX, mouseY), builderDragPlaneY, &hitX, &hitZ)) {
          tactics::BuilderBox moved = bs.boxes[builderDragBox];
          const float limit = bs.mapHalfExtent;
          moved.cx = std::clamp(hitX + builderDragBoxGrab.x, -limit, limit);
          moved.cz = std::clamp(hitZ + builderDragBoxGrab.y, -limit, limit);
          tactics::ui::UpdateBuilderBox(&bs, builderDragBox, moved);
        }
      }
      if (leftClickPending && !uiWantsMouse && leftClickX < editorRect.x + editorRect.width) {
        // Click: select the figure or cube under the cursor (nothing = clear).
        const gfx::Ray ray = editorRay(leftClickX, leftClickY);
        builderEditor.selectedBuilding = -1;
        builderEditor.selectedFigure = PickBuilderFigure(ray, bs);
        builderEditor.selectedBox =
            builderEditor.selectedFigure >= 0 ? -1 : PickBuilderBox(ray, bs);
      }
      if (escapePending && !ImGui::GetIO().WantCaptureKeyboard) builderEditor = {};

      // Headless smoke run: start the scene as soon as the editor has shown.
      const bool start = editor.start || isSmokeBuilder;
      if (start || editor.back) {
        builderThumbnailDirty[builderIndex] = true;  // Its card shows the edits.
        builderDragFigure = -1;
        builderDragBox = -1;
      }
      if (start) {
        if (const std::vector<std::string> problems = tactics::ui::BuilderSceneProblems(bs);
            !problems.empty()) {
          std::fprintf(stderr, "builder scene not startable: %s\n", problems.front().c_str());
        }
        saveBuilderScene(builderIndex);
        startBuilderGame(builderIndex);
        screen = tbgwaf_flow::Next(screen, tbgwaf_flow::Event::StartBuilderGame);
        lastFrameTicks = SDL_GetTicks();
      } else if (editor.back) {
        saveBuilderScene(builderIndex);
        screen = tbgwaf_flow::Next(screen, tbgwaf_flow::Event::BackToBuilder);
      }

      // Rebuild the preview whenever the scene changed (cheap: a flat map).
      const std::string key = tactics::SerializeBuilderScene(bs);
      if (key != builderPreviewKey) {
        builderPreview.Reset(tactics::BuildScene(bs));
        builderPreview.UpdateSightingMemory(0.0f);
        builderPreviewKey = key;
      }
      tactics::ui::DrawBuilderViewportOverlay(bs, builderEditor, builderCamera, editorRect,
                                              windowHeight);
      gfx::PaneOverlays overlays;
      overlays.spectatorFov = true;  // Both teams' FOV, as the hotseat game shows them.
      if (const Unit* selected = builderPreview.FindUnit(builderEditor.selectedFigure)) {
        overlays.selectionHighlight = selected->position;
        // The selected figure gets the same tracker box as in a match.
        ui::DrawFigureTracker(*selected, ui::FigureTrackerState::Selected, /*animate=*/true,
                              ImGui::GetTime(), editorRect, windowHeight, builderCamera);
      }
      gfx::RenderDebugOptions editorOptions = debugOptions;
      editorOptions.stats = nullptr;
      glViewport(0, 0, windowWidth, windowHeight);
      glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      renderer.RenderPane(builderPreview, Team::Blue, /*fogActive=*/false, TeamVisibility{},
                          builderCamera, editorRect.x, 0, editorRect.width, windowHeight, overlays,
                          0, editorOptions);
      ImGui::Render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      SDL_GL_SwapWindow(window);
      return;
    }

    if (screen != tbgwaf_flow::State::Gameplay) {
      // Builder cards: (re-)render the thumbnails of new or edited scenes.
      tactics::ui::BuilderMenu builderMenu;
      if (screen == tbgwaf_flow::State::Builder) {
        gfx::RenderDebugOptions thumbnailOptions = debugOptions;
        thumbnailOptions.stats = nullptr;
        for (int i = 0; i < static_cast<int>(builderScenes.size()); ++i) {
          if (!builderThumbnailDirty[i]) continue;
          RenderBuilderThumbnail(renderer, builderScenes[i], &builderThumbnails[i], i,
                                 thumbnailOptions);
          builderThumbnailDirty[i] = false;
        }
        for (int i = 0; i < static_cast<int>(builderScenes.size()); ++i) {
          builderMenu.cards.push_back({builderScenes[i].name, builderThumbnails[i]});
        }
        builderMenu.lastLogAvailable = reproRecorder.Started();
        builderMenu.status = builderStatus;
      }
      if (screen == tbgwaf_flow::State::MyGames && gamesMenu.loaded) {
        gfx::RenderDebugOptions thumbnailOptions = debugOptions;
        thumbnailOptions.stats = nullptr;
        // One card per frame: rendering them all at once froze the page.
        gameThumbnails.Update(
            gamesClient.entries(), darkMode ? 1 : 0, gamesListChanged ? 0 : 1,
            [&](const tactics::net::GamesClient::Entry& entry, unsigned* texture) {
              GLuint id = *texture;
              RenderGameThumbnail(renderer, entry, &id, thumbnailOptions);
              *texture = id;
            });
        gamesListChanged = false;
        for (auto& row : gamesMenu.rows) row.thumbnailTexture = gameThumbnails.Texture(row.id);
      }
      if (screen == tbgwaf_flow::State::Squad) {
        squadMenu.squad = squadClient.squad();
        squadMenu.loaded = squadClient.loaded();
        squadMenu.saved = squadClient.saved();
        if (!squadClient.lastError().empty()) squadMenu.status = "Server: " + squadClient.lastError();
        if (squadClient.loaded()) {
          gfx::RenderDebugOptions previewOptions = debugOptions;
          previewOptions.stats = nullptr;
          RenderSquadPreview(renderer, squadClient.squad(), &squadPreviewTexture, previewOptions);
        }
        squadMenu.previewTexture = squadPreviewTexture;
      }
      std::optional<tbgwaf_flow::Event> flowEvent =
          tactics::ui::DrawMenu(screen, windowWidth, windowHeight, &mapSeed,
                                !onlineServerUrl.empty(), &roomForm, &builderMenu, &gamesMenu,
                                &squadMenu, nullptr, onlineServerUrl.empty() ? nullptr : &menuLog);
      if (squadMenu.changedFigure >= 0) {
        squadClient.SetWeapon(squadMenu.changedFigure, squadMenu.changedWeapon);
      }
      if (menuLog.pressed) startDebugBundle(-1);
      if (gamesMenu.downloadLogIndex >= 0) startDebugBundle(gamesMenu.downloadLogIndex);
      pollDebugBundle();  // Menu frames return before the gameplay update below.
      if (builderMenu.downloadLastLog) {
        const std::string where = DownloadReproLog(reproRecorder, builderLogSceneId);
        builderStatus = where.empty() ? "Download failed" : "Saved " + where;
      }
      if (builderMenu.deleteIndex >= 0) deleteBuilderScene(builderMenu.deleteIndex);
#ifdef __EMSCRIPTEN__
      // My games Delete (confirmed): the server answers with the refreshed list.
      if (gamesMenu.deleteIndex >= 0 &&
          gamesMenu.deleteIndex < static_cast<int>(gamesMenu.rows.size())) {
        if (gamesSocketOpen) {
          gamesClient.Delete(gamesMenu.rows[gamesMenu.deleteIndex].id);
          for (const std::string& frame : gamesClient.TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
          gamesMenu.status.clear();
          syncGameRows();  // The card goes now, not when the server answers.
        } else {
          gamesMenu.status = "Not connected: reopen My games and try again.";
        }
      }
#endif
      // Headless smoke run: walk the menu automatically so gameplay is
      // exercised (the builder smoke walks into the sample scene's editor).
      bool autoEnterGameplay = isSmokeTest;
      bool autoCtf = false;
#ifndef __EMSCRIPTEN__
      autoEnterGameplay = autoEnterGameplay || hudTestDriver != nullptr;
#endif
#ifdef __EMSCRIPTEN__
      autoEnterGameplay = autoEnterGameplay || aiEnabled || (remoteMode && tbgwaf_auto_enter()) ||
                          tbgwaf_hud_probe_enabled();
      autoCtf = tbgwaf_default_ctf();
      ctfFromPreview = autoCtf;
#endif
      if (autoEnterGameplay && !flowEvent) {
        switch (screen) {
          case tbgwaf_flow::State::Splash: flowEvent = tbgwaf_flow::Event::NewGame; break;
          case tbgwaf_flow::State::Opponent: flowEvent = tbgwaf_flow::Event::StartLocal; break;
          case tbgwaf_flow::State::Room: break;  // Needs a typed code or a click.
          case tbgwaf_flow::State::GameMode:
            flowEvent = isSmokeBuilder ? tbgwaf_flow::Event::SelectBuilder
                        : autoCtf      ? tbgwaf_flow::Event::SelectCtf
                                       : tbgwaf_flow::Event::SelectRegular;
            break;
          case tbgwaf_flow::State::MapSelect:
            flowEvent = mapType == "oil-rig" ? tbgwaf_flow::Event::SelectOilRig
                                              : tbgwaf_flow::Event::SelectUrban;
#ifdef __EMSCRIPTEN__
            if (const int choice = tbgwaf_map_choice(); choice == 2) {
              flowEvent = tbgwaf_flow::Event::SelectUrbanX4;
            } else if (choice == 3) {
              flowEvent = tbgwaf_flow::Event::SelectHills;
            }
#endif
            break;
          case tbgwaf_flow::State::Builder:
            if (isSmokeBuilder && !builderScenes.empty()) {
              builderMenu.openIndex = 0;
              flowEvent = tbgwaf_flow::Event::OpenBuilderScene;
            }
            break;
          default: break;
        }
      }
      if (flowEvent && (*flowEvent == tbgwaf_flow::Event::CreateRoom ||
                        *flowEvent == tbgwaf_flow::Event::CreateAiRoom ||
                        *flowEvent == tbgwaf_flow::Event::JoinRoom)) {
#ifdef __EMSCRIPTEN__
        // Connect now: "create" has the server pick the code (shown in-game
        // while waiting); "join" enters an existing room by code. The server
        // picks the map, so the room goes straight to gameplay.
        const bool ai = *flowEvent == tbgwaf_flow::Event::CreateAiRoom;
        const bool create = ai || *flowEvent == tbgwaf_flow::Event::CreateRoom;
        remote = std::make_unique<tactics::net::RemoteClient>(
            &game, create ? "" : roomForm.code, create ? "create" : "join", false);
        remote->SetToken(deviceToken);
        // The map and mode picked before the Opponent step (a joiner gets the host's).
        if (create) remote->SetMatchSetup(onlineMapKind, mapSeed, ctfMode);
        if (ai) remote->SetBotMode("player-v-ai");  // Stored and resumable like a human match.
        connectedFromResume = false;
        remoteMode = true;
        isSimulator = false;
        connectedFromMenu = true;
        roomForm.error.clear();
        tbgwaf_ws_open(onlineServerUrl.c_str());
#endif
      }
      if (flowEvent && *flowEvent == tbgwaf_flow::Event::OpenGame) {
        // Resume (active) or replay (finished) a stored match with this
        // device's token.
        const std::string gameId =
            gamesMenu.openIndex >= 0 && gamesMenu.openIndex < static_cast<int>(gamesMenu.rows.size())
                ? gamesMenu.rows[gamesMenu.openIndex].id
                : "";
        if (gameId.empty() || onlineServerUrl.empty()) {
          flowEvent.reset();  // Nothing to resume: stay on this screen.
        } else {
#ifdef __EMSCRIPTEN__
          if (gamesSocketOpen) {
            tbgwaf_ws_close();
            gamesClient.OnClose();
            gamesSocketOpen = false;
          }
          remote = std::make_unique<tactics::net::RemoteClient>(&game, "", "", false);
          remote->SetToken(deviceToken);
          remote->SetResume(gameId);
          resumeThumbnail = gameThumbnails.Texture(gameId);
          connectedFromResume = true;
          remoteMode = true;
          isSimulator = false;
          connectedFromMenu = true;
          roomForm.error.clear();
          tbgwaf_ws_open(onlineServerUrl.c_str());
#endif
        }
      }
      if (flowEvent) {
        if (*flowEvent == tbgwaf_flow::Event::SelectRegular ||
            *flowEvent == tbgwaf_flow::Event::SelectCtf) {
          ctfMode = *flowEvent == tbgwaf_flow::Event::SelectCtf;
#ifdef __EMSCRIPTEN__
          // The splash's Game choice wins over the in-game menu (Hev vs Jev's
          // human pane otherwise fell back to Regular and spawned no flag).
          if (tbgwaf_ctf_from_splash()) ctfMode = tbgwaf_default_ctf() != 0;
#endif
        }
        if (*flowEvent == tbgwaf_flow::Event::ExitBuilder) leaveBuilderFlow();
        if (*flowEvent == tbgwaf_flow::Event::OpenBuilderScene) {
          if (builderMenu.newScene) {
            tactics::BuilderScene fresh;  // Empty medium flat ground.
            fresh.name = "Scene " + std::to_string(builderScenes.size() + 1);
            builderMenu.openIndex = addBuilderScene(std::move(fresh));
          }
          if (builderMenu.openIndex >= 0 &&
              builderMenu.openIndex < static_cast<int>(builderScenes.size())) {
            openBuilderEditor(builderMenu.openIndex);
          } else {
            flowEvent.reset();
          }
        }
        if (flowEvent && !remoteMode &&
            (*flowEvent == tbgwaf_flow::Event::SelectUrban ||
             *flowEvent == tbgwaf_flow::Event::SelectUrbanX4 ||
             *flowEvent == tbgwaf_flow::Event::SelectHills ||
             *flowEvent == tbgwaf_flow::Event::SelectOilRig)) {
          // Both urban entries use the seed-driven random overpass mode.
          if (*flowEvent == tbgwaf_flow::Event::SelectHills) mapType = "hilly";
          else if (*flowEvent == tbgwaf_flow::Event::SelectOilRig) mapType = "oil-rig";
          else if (*flowEvent == tbgwaf_flow::Event::SelectUrbanX4) mapType = "urban-auto";
          else mapType = "urban-auto-x1";
          onlineMapKind = *flowEvent == tbgwaf_flow::Event::SelectHills     ? "hills"
                          : *flowEvent == tbgwaf_flow::Event::SelectUrbanX4 ? "urban-x4"
                          : *flowEvent == tbgwaf_flow::Event::SelectOilRig  ? "oil-rig"
                                                                           : "urban";
          game.Reset(makeMap());
          timeline.Reset(game);
          for (auto& playback : timelinePlayback) playback.Reset();
          fitMap();
        }
        if (flowEvent) screen = tbgwaf_flow::Next(screen, *flowEvent);
        // Nobody to pick without a game server: the Opponent step is Local.
        if (screen == tbgwaf_flow::State::Opponent && onlineServerUrl.empty()) {
          screen = tbgwaf_flow::Next(screen, tbgwaf_flow::Event::StartLocal);
        }
        lastFrameTicks = SDL_GetTicks();
      }
      glViewport(0, 0, windowWidth, windowHeight);
      glClearColor(0.08f, 0.09f, 0.11f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
      ImGui::Render();
      ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
      SDL_GL_SwapWindow(window);
      return;
    }

    const Uint32 nowTicks = SDL_GetTicks();
    const float dt = static_cast<float>(nowTicks - lastFrameTicks) / 1000.0f;
    lastFrameTicks = nowTicks;
    frameMs = dt * 1000.0f;
    if (dt > 0.0f) {
      const float instantFps = 1.0f / dt;
      smoothedFps = smoothedFps == 0.0f ? instantFps : smoothedFps + (instantFps - smoothedFps) * 0.05f;
    }
    // Issue #447: when frames keep running over budget and the AO quality
    // was not pinned (URL/env/debug panel), step the preset down one tier
    // until it fits (Ultra -> Desktop -> Mobile -> Off). Only while the
    // voxel term is actually rendering: unrelated slowness must not burn
    // tiers in the background, or re-enable a term the user switched off.
    // The dt ceiling skips the long gaps of a backgrounded tab; occasional
    // spikes drain back out.
    if (!aoPinned && aoPresetIndex > 0 && debugOptions.thermal && debugOptions.voxelAo.enabled &&
        dt > 0.0f && dt < 0.25f) {
      constexpr float kAoFrameBudgetMs = 40.0f;  // ~25 FPS.
      if (frameMs > kAoFrameBudgetMs) {
        if (++aoOverBudgetFrames >= 90) {
          presetLooks.Save(aoPresetIndex, debugOptions);
          --aoPresetIndex;
          presetLooks.Restore(aoPresetIndex, &debugOptions);
          std::fprintf(stderr, "AO quality fell back to '%s': frame time over %.0f ms budget\n",
                       gfx::AoQualityPresetName(static_cast<gfx::AoQualityPreset>(aoPresetIndex)),
                       static_cast<double>(kAoFrameBudgetMs));
          aoOverBudgetFrames = 0;
        }
      } else if (aoOverBudgetFrames > 0) {
        --aoOverBudgetFrames;
      }
    }
    // A follower mirrors execution from the simulator's snapshots; running
    // its own (empty) round would end it immediately.
    bool simulationPaused = false;
#ifdef __EMSCRIPTEN__
    simulationPaused = networked && aiPaused && tbgwaf_auto_commit() && !builderHotseat;
#endif
    // A builder game is local to this instance, so even a web follower
    // simulates it itself.
    const bool simulatesLocally = isSimulator || builderHotseat;
    if (!simulationPaused && (simulatesLocally || game.Mode() != InputMode::Executing)) {
      const size_t worldBefore = game.WorldLog().size();
      game.Update(dt);
      // A blast went off this tick: planning it (fracture + the debris
      // simulation) took real time, which must not be played as game time --
      // the next frame would jump the round, and the explosion, ahead by it.
      if (game.WorldLog().size() > worldBefore) lastFrameTicks = SDL_GetTicks();
    }
    // Sighting memory is per-page derived state: tick it unconditionally so
    // a follower (which skips Update() while Executing) still builds it.
    if (remoteMode) remote->Update(dt);
    pollDebugBundle();
    game.UpdateSightingMemory(dt);
    for (auto& camera : cameras) {
      camera.Update(dt);
      camera.ClampTarget(game.GetScene().mapHalfExtent, game.GetScene().mapRadius);
    }

#ifdef __EMSCRIPTEN__
    // Apply completed typed choices only if their request still matches this
    // round. Mode changes/restarts increment the JS generation and clear the
    // pending request before a stale result can reach GameLogic.
    while (char* raw = tbgwaf_ai_next()) {
      const std::string message(raw);
      std::free(raw);
      if (!pendingJevRequest || message.size() < 3 || message[1] != ' ') continue;
      const size_t split = message.find(' ', 2);
      const std::string requestId = message.substr(2, split == std::string::npos
                                                         ? std::string::npos
                                                         : split - 2);
      if (requestId != pendingJevRequest->id) continue;
      if (message[0] == 'D' && split != std::string::npos) {
        std::vector<std::string> choices;
        std::stringstream list(message.substr(split + 1));
        for (std::string item; std::getline(list, item, ',');) choices.push_back(item);
        if (!tactics::ai::ApplyJevChoice(&game, *pendingJevRequest, choices)) {
          jevErrorHold = true;
          tbgwaf_ai_local_error("selected action became invalid; retry required");
        }
      } else if (message[0] == 'E') {
        jevErrorHold = true;
      }
      pendingJevRequest.reset();
      jevBuilder.reset();
    }

    const bool remoteReady =
        !remoteMode || remote->status() == tactics::net::RemoteClient::Status::Playing;
    if (aiEnabled && !aiPaused && !jevErrorHold && !awaitingPeerSync && remoteReady &&
        !(remoteMode && remote->CommitLocked()) &&
        game.Mode() == InputMode::AwaitingSelection) {
      if (!pendingJevRequest) {
        if (!jevBuilder) {
          jevBuilder.emplace(game, *fixedTeam, ++jevRequestNonce);
        }
        if (jevBuilder->Step(6.0)) {
          pendingJevRequest = jevBuilder->Finish();
          jevBuilder.reset();
          if (pendingJevRequest) {
            if (tbgwaf_ai_fallback()) {
              const std::vector<std::string> choices =
                  tactics::ai::DeterministicFallbackChoice(*pendingJevRequest);
              if (!tactics::ai::ApplyJevChoice(&game, *pendingJevRequest, choices)) {
                jevErrorHold = true;
                tbgwaf_ai_local_error("deterministic fallback action became invalid; retry required");
              }
              pendingJevRequest.reset();
            } else {
              tbgwaf_ai_request(pendingJevRequest->json.c_str());
            }
          }
        }
      }
    } else if (!aiEnabled || aiPaused || game.Mode() == InputMode::GameOver) {
      pendingJevRequest.reset();
      jevBuilder.reset();
    }

    // Blue is the only simulator. With no human player (Jev vs Jev) it commits once as
    // soon as every living figure has a plan; human modes commit manually.
    // A server-mode client commits its own team's plans the same way; the
    // server runs the round once both clients have.
    if (remoteMode && remoteReady && tbgwaf_auto_commit() && !aiPaused &&
        game.CanCommitRound() && lastAutoCommittedRound != game.RoundNumber()) {
      lastAutoCommittedRound = game.RoundNumber();
      remote->RequestCommit();
    }
    if (networked && isSimulator && !builderHotseat && tbgwaf_auto_commit() && !aiPaused &&
        game.CanCommitRound() && lastAutoCommittedRound != game.RoundNumber()) {
      if (autoCommitHold >= kAutoCommitDelay) {
        autoCommitHold = 0.0f;
        lastAutoCommittedRound = game.RoundNumber();
        game.CommitRound();
      } else {
        autoCommitHold += dt;
      }
    } else {
      autoCommitHold = 0.0f;
    }
#endif
    // Builder smoke: plan the sample scene's scripted round through the same
    // input API a player's clicks reach (all recorded), then commit. Blue 0
    // is the sniper on the cube top.
    if (isSmokeBuilder && builderHotseat && frameCount == 10 &&
        game.Mode() == InputMode::AwaitingSelection) {
      game.ClickUnit(2, Team::Red);
      game.ChooseMove();
      game.ClickGround(glm::vec3(5.0f, 0.0f, 4.0f), Team::Red);
      game.FinishMovePlan();
      game.ClickUnit(1, Team::Blue);
      game.ChooseShoot();
      game.SetPlannedShotCount(3, Team::Blue);
      game.PlaceAimPoint(glm::vec3(8.0f, 1.0f, -5.0f), Team::Blue);
      game.ConfirmAim(Team::Blue);
      game.ClickUnit(0, Team::Blue);
      game.ChoosePass();
      game.ClickUnit(3, Team::Red);
      game.ChoosePass();
      if (!game.CanCommitRound()) std::fprintf(stderr, "builder smoke: round not fully planned\n");
      game.CommitRound();
    }

    // Turn timeline (issue #143): record the local game's history and
    // advance any replay in progress. While a replay is viewed, the panes
    // render their own replay instance (per pane) and game-action input is
    // inert; the live game keeps simulating/syncing untouched underneath.
    if (timeline.Observe(game, dt)) {
      for (auto& playback : timelinePlayback) playback.Reset();
    }
    // Online, the recorded history is this player's fogged view. Once the
    // match is over the server sends the full one; swap it in so the replay
    // shows both teams (issue #284).
    if (remoteMode && remote->hasReveal() && !remote->playingBack() &&
        game.Mode() == InputMode::GameOver && timeline.FrameCount() > 0) {
      if (auto revealed = remote->TakeRevealedHistory(timeline.FrameSnapshot(0))) {
        timeline.ReplaceHistory(game, std::move(revealed->frames), std::move(revealed->ticks));
        for (auto& playback : timelinePlayback) playback.Reset();
      }
    }
    std::array<bool, kMaxPanes> replayActive{};
    std::array<const GameLogic*, kMaxPanes> paneGame{};
    for (int pane = 0; pane < paneCount; ++pane) {
      timelinePlayback[pane].Update(timeline, dt);
      replayActive[pane] = timelinePlayback[pane].Active();
      paneGame[pane] = replayActive[pane] ? &timelinePlayback[pane].Game() : &game;
    }

    // WEGO rounds: both teams plan simultaneously, so during the planning
    // phase *both* panes accept game-action input (unit selection,
    // move/shoot targeting), each acting only for its own team --
    // GameLogic's team-tagged input calls enforce that a pane can never
    // plan the other side's figures. While a committed round executes (and
    // after game over) neither pane takes action input. Camera
    // orbit/zoom/pan is never gated -- either player can look around their
    // own pane at any time.
    // A spectator never plans, so it is not "playing" for input purposes.
    const bool remotePlaying =
        !remoteMode || (remote->status() == tactics::net::RemoteClient::Status::Playing &&
                        !remote->spectating());
    // Once this side committed, its plans are locked in on the server until
    // the opponent commits too: planning input must go inert, or edits would
    // silently diverge the mirror (the server refuses them).
    const bool remoteCommitLocked = remoteMode && remote->CommitLocked();
    const bool planning = isPlanningMode(game.Mode()) && !awaitingPeerSync &&
                          remotePlaying && !remoteCommitLocked;
    // The HUD reflects whatever state is on screen (replay or live); its
    // button presses are only applied to the live game when no replay is
    // active (replay is strictly view-only).
    const bool hudPlanning = isPlanningMode(game.Mode()) && !awaitingPeerSync &&
                             remotePlaying && !remoteCommitLocked;
#ifdef __EMSCRIPTEN__
    const bool humanPlanning = planning && !aiEnabled;
    const bool hudHumanPlanning = hudPlanning && !aiEnabled;
#else
    const bool humanPlanning = planning;
    const bool hudHumanPlanning = hudPlanning;
#endif
    // Jev-vs-Jev spectator (web, Blue instance only): render-only omniscience.
    // Jev's request state is built elsewhere from team-visible data, untouched.
#ifdef __EMSCRIPTEN__
    const bool spectator = networked && tbgwaf_spectator();
#else
    const bool spectator = false;
#endif
    // Builder hotseat: one screen plays both teams, so nothing is fogged and
    // both teams' FOV cones are drawn (the spectator view's rendering).
    // Once the live match is over (any mode), full information is revealed,
    // replay included: both teams' movements and FOV (issue #284). Keyed on
    // the live game so a replay scrubbed to an earlier moment stays revealed,
    // while nothing leaks during play. Render-only.
    const bool matchOver = game.Mode() == InputMode::GameOver;
    const bool fogActive = !spectator && !builderHotseat && !matchOver;
    // Squad profile cards panel (issue #425): only panes with a human squad
    // owner get one -- never Jev's squad, a spectator, or the builder hotseat.
#ifdef __EMSCRIPTEN__
    const bool squadPanelAllowed = !aiEnabled && !spectator && !builderHotseat &&
                                   !(remoteMode && remote->spectating());
#else
    const bool squadPanelAllowed = !builderHotseat && !(remoteMode && remote->spectating());
#endif
    // The team whose plan the shared selection/preview overlays currently
    // belong to (only one figure is ever mid-selection at a time).
    std::optional<Team> selectedTeam;
    if (const auto selectedId = game.SelectedUnitId()) {
      if (const Unit* selected = game.FindUnit(*selectedId)) selectedTeam = selected->team;
    }

    std::array<TeamVisibility, kMaxPanes> paneVisibility;
    const Uint64 fovStart = SDL_GetPerformanceCounter();
    for (int pane = 0; pane < paneCount; ++pane) {
      if (fogActive) paneVisibility[pane] = paneGame[pane]->ComputeVisibility(paneTeam(pane));
    }
    fovMs = static_cast<float>(SDL_GetPerformanceCounter() - fovStart) * 1000.0f /
            static_cast<float>(SDL_GetPerformanceFrequency());

    // --- UI ---
    // Thermal view restyles the whole HUD (both panes and the debug panel
    // below) to sensor-green symbology. Every push below is matched by a pop
    // keyed on the same flag, so a mid-frame toggle can't unbalance the
    // style stack (ImGui: "missing PopStyleColor").
    bool hudThermalPushed = debugOptions.thermal;
    if (hudThermalPushed) ui::PushThermalHudStyle(debugOptions.thermalBlackHot);
    float roundPanelBottom = 2.0f;
    // Visual preset picked this frame (Round panel popup / debug checkbox).
    std::optional<gfx::VisualPreset> nextVisualPreset;
    const bool lightPresetActive = visualPreset == gfx::VisualPreset::Light;
    // Where pane 0's squad cards and HUD buttons were drawn this frame, for
    // the HUD input tests (native driver / browser probe) that aim real taps
    // at them (and keep world taps clear of the floating action menu).
    ui::SquadPanelLayout squadPanelLayout;
    ui::HudLayout hudLayout0;
    if (hudOnlyRender) {
      for (int pane = 0; pane < paneCount; ++pane) {
        DrawHudOnlyFigureMarkers(*paneGame[pane], paneTeam(pane),
                                 fogActive ? &paneVisibility[pane] : nullptr, paneRects[pane],
                                 windowHeight, cameras[pane]);
      }
    }
    // The in-match HUD (trackers, warning triangles, HUD, squad cards,
    // timeline, pane divider, thermal style) is one shared function, also
    // used by the visual scenario recorder; presses come back per pane.
    std::array<ui::MatchPaneParams, kMaxPanes> matchPanes;
    // Server mode: the HUD shows the commit handshake (greyed button +
    // waiting line) that the local mirror alone cannot know about.
    ui::NetHudInfo netInfo;
    if (remoteMode && !remote->spectating()) {
      netInfo.committed = remote->CommitLocked();
      netInfo.peerReady = remote->peerReady();
    }
    for (int pane = 0; pane < paneCount; ++pane) {
      ui::MatchPaneParams& mp = matchPanes[pane];
      mp.game = paneGame[pane];
      mp.team = paneTeam(pane);
      mp.rect = paneRects[pane];
      mp.camera = &cameras[pane];
      mp.planning = hudHumanPlanning && !replayActive[pane];
      mp.time = ImGui::GetTime();
      mp.visibility = fogActive ? &paneVisibility[pane] : nullptr;
      mp.hudLayout = pane == 0 ? &hudLayout0 : nullptr;
      mp.roundPanelBottom = pane == 0 ? &roundPanelBottom : nullptr;
      mp.net = remoteMode && !remote->spectating() ? &netInfo : nullptr;
      mp.lightPreset = &lightPresetActive;
      // Squad profile cards panel (issue #425): the pane player's own squad,
      // bottom-left. Not drawn where there is no human squad owner -- Jev's
      // instance, the Jev-vs-Jev spectator, a spectating remote client, or
      // the builder hotseat (one screen plays both teams; its scenes also
      // carry arbitrary casts the panel isn't sized for).
      mp.squadPanel = squadPanelAllowed;
      mp.squadLayout = pane == 0 ? &squadPanelLayout : nullptr;
      // Turn timeline strip (issue #143). Each pane drives its own playback:
      // one player can replay while the other plans.
      mp.timeline = &timeline;
      mp.playback = &timelinePlayback[pane];
    }
    // DrawMatchHud pushes/pops its own thermal style.
    if (hudThermalPushed) ui::PopThermalHudStyle();
    hudThermalPushed = false;
    ui::MatchHudParams matchHud;
    matchHud.panes = matchPanes.data();
    matchHud.paneCount = paneCount;
    matchHud.windowHeight = windowHeight;
    matchHud.thermal = debugOptions.thermal;
    matchHud.thermalBlackHot = debugOptions.thermalBlackHot;
    ui::DrawMatchHud(matchHud, [&](int pane, const ui::MatchPaneActions& actions) {
      const ui::HudActions& hud = actions.hud;
      // A look setting, not a match action: honoured during replay too.
      if (hud.lightPreset) {
        nextVisualPreset = *hud.lightPreset ? gfx::VisualPreset::Light : gfx::VisualPreset::Dark;
      }
      // Replay is view-only: while it is showing, HUD presses must not leak
      // into the live match (return to Live first).
      if (!replayActive[pane]) {
        if (hud.newMatch && builderHotseat) {
          // Same scene, fresh recording.
          if (builderIndex >= 0 && builderIndex < static_cast<int>(builderScenes.size())) {
            startBuilderGame(builderIndex);
          }
        } else if (hud.newMatch) {
          if (remoteMode) {
            remote->RequestNewMatch();
          } else if (isSimulator) {
            game.Reset(makeMap());
            timeline.Reset(game);
            for (auto& playback : timelinePlayback) playback.Reset();
            navMeshDebugBuilt = false;
            showNavMeshDebug = false;
          } else {
#ifdef __EMSCRIPTEN__
            tbgwaf_channel_post("N");
#endif
          }
        }
        if (hud.commit) {
          if (remoteMode) {
            remote->RequestCommit();
            // Planning is locked now: close any action menu still open so it
            // doesn't linger inert on screen.
            for (int i = 0; i < 3 && isPlanningMode(game.Mode()) &&
                            game.Mode() != InputMode::AwaitingSelection;
                 ++i) {
              game.CancelAction();
            }
          } else if (simulatesLocally) {
            game.CommitRound();
          } else {
#ifdef __EMSCRIPTEN__
            // Send our latest plans first so the simulator commits with them.
            lastSentState = SerializeSnapshot(game.ExportState());
            tbgwaf_channel_post(("P " + lastSentState).c_str());
            tbgwaf_channel_post("C");
#endif
          }
        }
        // Plan edits only while planning is actually open (not while a round
        // executes, a commit is locked in, or the peer sync is pending).
        if (hudPlanning) {
          if (hud.move) game.ChooseMove();
          if (hud.shoot) game.ChooseShoot();
          if (hud.pass) game.ChoosePass();
          if (hud.then) game.ChooseThen();
          if (hud.throwGrenade) game.ChooseThrow();
          if (hud.peek) game.ChoosePeek(*hud.peek);
          if (hud.cancel) game.CancelAction();
          if (hud.playbook) game.SetPlaybook(paneTeam(pane), *hud.playbook);
          if (hud.done) game.FinishMovePlan();
          if (hud.fire) {
            if (game.Mode() == InputMode::AwaitingThrowTarget) {
              game.ConfirmThrow(paneTeam(pane));
            } else {
              game.ConfirmAim(paneTeam(pane));
            }
          }
          if (hud.shots) game.SetPlannedShotCount(*hud.shots, paneTeam(pane));
          if (hud.throwFuse) game.SetThrowFuse(*hud.throwFuse, paneTeam(pane));
        }
      }

      if (actions.squad) {
        const ui::SquadPanelActions& squadUi = *actions.squad;
        if (squadUi.card) {
          const ui::SquadCardAction& card = *squadUi.card;
          using CardKind = ui::SquadCardAction::Kind;
          // Re-route planning to the card's figure: back out of any other
          // figure's in-progress menu/aim, then select it -- the same
          // recorded ClickUnit/CancelAction ops a click in the 3D view uses.
          auto selectCardUnit = [&]() {
            if (game.SelectedUnitId() == std::optional<int>(card.unitId)) return true;
            for (int i = 0; i < 3 && isPlanningMode(game.Mode()) &&
                            game.Mode() != InputMode::AwaitingSelection;
                 ++i) {
              game.CancelAction();
            }
            game.ClickUnit(card.unitId, paneTeam(pane));
            return game.SelectedUnitId() == std::optional<int>(card.unitId);
          };
          if (card.kind == CardKind::Focus) {
            // Focus+orbit (the double-click-on-figure treatment) stays live
            // during execution and replay; it frames whatever state the pane
            // is showing. Selection only applies while planning is open.
            if (const Unit* unit = paneGame[pane]->FindUnit(card.unitId)) {
              cameras[pane].FocusOn(unit->position,
                                    unit->MoveBudget() + 2.0f * tactics::constants::kAgentRadius);
              if (hudHumanPlanning && !replayActive[pane] && unit->alive) selectCardUnit();
            }
          } else if (hudHumanPlanning && !replayActive[pane]) {
            switch (card.kind) {
              case CardKind::Move:
                if (selectCardUnit()) game.ChooseMove();
                break;
              case CardKind::Shoot:
                if (selectCardUnit()) game.ChooseShoot();
                break;
              case CardKind::Throw:
                if (selectCardUnit()) game.ChooseThrow();
                break;
              case CardKind::Peek:
                if (selectCardUnit()) game.ChoosePeek(card.peekSide);
                break;
              case CardKind::Pass:
                if (selectCardUnit()) game.ChoosePass();
                break;
              case CardKind::Focus:
                break;
            }
          }
        }
      }
      auto& playback = timelinePlayback[pane];
      const ui::TimelineActions& timelineUi = *actions.timeline;
      if (timelineUi.seekTick) playback.SeekTick(timeline, game, *timelineUi.seekTick);
      if (timelineUi.seekFrame) playback.SeekFrame(timeline, game, *timelineUi.seekFrame);
      if (timelineUi.togglePlay) playback.TogglePlay(timeline, game);
      if (timelineUi.toggleSpeed) halfSpeedToggleRequested = true;
      if (timelineUi.live) playback.Deactivate();
    });
    // The rest of the frame's UI (leave room, net status, debug panel) keeps
    // the thermal style until the pop after the debug panel.
    hudThermalPushed = debugOptions.thermal;
    if (hudThermalPushed) ui::PushThermalHudStyle(debugOptions.thermalBlackHot);

    if (connectedFromMenu) {
#ifdef __EMSCRIPTEN__
      ImGui::SetNextWindowPos(ImVec2(10.0f, 8.0f), ImGuiCond_Always);
      ImGui::SetNextWindowBgAlpha(0.5f);
      ImGui::Begin("##leaveroom", nullptr,
                   ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove);
      if (ImGui::Button("Leave room")) tbgwaf_reload_page();
      ImGui::End();
#endif
    }
    if (remoteMode) {
      // Debug bundle (issue #532): always available in an online match, and
      // offered loudly once something went wrong (the map out of sync with
      // the server, a refused action, a lost connection).
      using RStatus = tactics::net::RemoteClient::Status;
      const bool trouble = remote->worldOutOfSync() || !remote->lastError().empty() ||
                           remote->status() == RStatus::Disconnected ||
                           remote->status() == RStatus::Rejected;
      // Right edge, above the rotation dome (ui::DrawRotationDome holds the corner).
      ImGui::SetNextWindowPos(ImVec2(windowWidth - 10.0f, windowHeight - 170.0f), ImGuiCond_Always,
                              ImVec2(1.0f, 1.0f));
      ImGui::SetNextWindowBgAlpha(trouble ? 0.85f : 0.5f);
      ImGui::Begin("##matchlog", nullptr,
                   ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                       ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove);
      if (trouble) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.75f, 0.45f, 1.0f));
        ImGui::TextUnformatted("Something went wrong? Download the log and send it to us.");
        ImGui::PopStyleColor();
      }
      if (!matchLogStatus.empty()) ImGui::TextUnformatted(matchLogStatus.c_str());
      if (debugBundle) {
        ImGui::TextUnformatted("Preparing log...");
      } else if (ImGui::Button("Download log")) {
        startDebugBundle(-1);
      }
      ImGui::End();
      const std::string statusText = remote->StatusText();
      if (!statusText.empty()) {
        ImGui::SetNextWindowPos(
            ImVec2(static_cast<float>(paneRects[0].x + paneRects[0].width / 2),
                   static_cast<float>(windowHeight) - 12.0f),
            ImGuiCond_Always, ImVec2(0.5f, 1.0f));
        ImGui::SetNextWindowBgAlpha(0.7f);
        ImGui::Begin("##netstatus", nullptr,
                     ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
                         ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings);
        ImGui::TextUnformatted(statusText.c_str());
        ImGui::End();
      }
    }

    // --- Dispatch deferred input, now that WantCaptureMouse reflects the UI
    // actually built this frame. ---
    const int keyPane = PaneForX(mouseX, paneCount, windowWidth);
    if (escapePending && debugGrenadeAiming) debugGrenadeAiming = false;
    else if (escapePending && humanPlanning && !replayActive[keyPane]) game.CancelAction();
    debugGrenadeHasTarget = false;
    if (enterPending && humanPlanning && !replayActive[keyPane]) game.FinishMovePlan();

    const bool uiWantsMouse = ImGui::GetIO().WantCaptureMouse;
    if (!uiWantsMouse && humanPlanning && !replayActive[keyPane]) {
      const int hoverPane = keyPane;
      if (game.Mode() == InputMode::AwaitingThrowTarget) {
        // Same picker as the click (walls included), so the arc doesn't jump on click.
        const PaneRect& rect = paneRects[hoverPane];
        const gfx::Ray hoverRay = cameras[hoverPane].ScreenPointToRay(
            static_cast<float>(mouseX - rect.x), static_cast<float>(mouseY),
            static_cast<float>(rect.width), static_cast<float>(windowHeight));
        if (const auto hoverPoint = game.ResolveThrowRay(hoverRay.origin, hoverRay.direction)) {
          hoveredGroundPoint = *hoverPoint;
          hasHoveredGroundPoint = true;
        }
      } else if (game.Mode() == InputMode::AwaitingShootTarget) {
        // The preview cone follows the cursor until an aim point is placed.
        const PaneRect& rect = paneRects[hoverPane];
        const gfx::Ray hoverRay = cameras[hoverPane].ScreenPointToRay(
            static_cast<float>(mouseX - rect.x), static_cast<float>(mouseY),
            static_cast<float>(rect.width), static_cast<float>(windowHeight));
        glm::vec3 hoverPoint;
        if (IntersectGroundOrClimbTop(hoverRay, game.GetScene(), &hoverPoint)) {
          hoveredGroundPoint = hoverPoint;
          hasHoveredGroundPoint = true;
        }
      } else if (game.Mode() == InputMode::AwaitingMoveDestination) {
        const PaneRect& rect = paneRects[hoverPane];
        const gfx::Ray hoverRay = cameras[hoverPane].ScreenPointToRay(
            static_cast<float>(mouseX - rect.x), static_cast<float>(mouseY),
            static_cast<float>(rect.width), static_cast<float>(windowHeight));
        // Frontier-aware pick: surfaces the mover cannot stop on this leg
        // (an unreachable upper floor between the camera and the frontier)
        // are transparent, so the selector lands on the floor the frontier
        // is actually drawn on instead of a storey out of reach.
        if (const auto hoverPoint = game.ResolveMoveRay(hoverRay.origin, hoverRay.direction)) {
          hoveredGroundPoint = *hoverPoint;
          hasHoveredGroundPoint = true;
          // Team-tagged: hovering over the *other* player's pane just clears
          // the preview instead of steering this pane's selected mover.
          game.HoverGround(*hoverPoint, paneTeam(hoverPane));
        }
      }
      if (aimedUnitId >= 0 && leftDragPane >= 0 && leftDragDistance >= kClickDragThresholdPx) {
        // Aim the ghost at the cursor's point on the destination's plane.
        const Unit* aimed = game.FindUnit(aimedUnitId);
        const gfx::Ray aimRay =
            cameras[aimedPane].ScreenPointToRay(
                static_cast<float>(mouseX - paneRects[aimedPane].x), static_cast<float>(mouseY),
                static_cast<float>(paneRects[aimedPane].width), static_cast<float>(windowHeight));
        if (aimed && !aimed->plan.movePath.empty() && std::fabs(aimRay.direction.y) > 1e-4f) {
          const glm::vec3 dest = aimed->plan.movePath.back();
          const float t = (dest.y - aimRay.origin.y) / aimRay.direction.y;
          if (t > 0.0f) {
            const glm::vec3 hit = aimRay.origin + aimRay.direction * t;
            const float dragRadius = glm::length(glm::vec2(hit.x - dest.x, hit.z - dest.z));
            if (dragRadius > 0.1f) {
              const Team aimTeam = builderHotseat ? aimed->team : paneTeam(aimedPane);
              game.SetPlannedMoveFacing(aimedUnitId, std::atan2(hit.z - dest.z, hit.x - dest.x),
                                        aimTeam);
            }
          }
        }
      }
      if (gizmoUnitId >= 0 && leftDragPane >= 0 && leftDragDistance >= kClickDragThresholdPx) {
        // Dragging the aim gizmo's intersection handle (issue #370): the
        // cursor ray maps onto the aim sphere in front of the attack
        // position, steering yaw and pitch together; the game's setters
        // clamp each axis to its arc.
        const Unit* aimed = game.FindUnit(gizmoUnitId);
        if (aimed && !aimed->plan.movePath.empty()) {
          const glm::vec3 dest = aimed->plan.movePath.back();
          float normalYaw = 0.0f;
          if (tactics::ClassifyAttackPosition(game.SightObstacles(), dest, &normalYaw)) {
            const gfx::Ray gizmoRay = cameras[gizmoPane].ScreenPointToRay(
                static_cast<float>(mouseX - paneRects[gizmoPane].x), static_cast<float>(mouseY),
                static_cast<float>(paneRects[gizmoPane].width), static_cast<float>(windowHeight));
            float yaw = 0.0f, pitch = 0.0f;
            if (gfx::AimGizmoDrag(gizmoRay.origin, gizmoRay.direction,
                                  gfx::AimGizmoCenter(dest, normalYaw), normalYaw, &yaw, &pitch)) {
              const Team aimTeam = builderHotseat ? aimed->team : paneTeam(gizmoPane);
              game.SetPlannedMoveFacing(gizmoUnitId, yaw, aimTeam);
              game.SetPlannedMovePitch(gizmoUnitId, pitch, aimTeam);
            }
          }
        }
      }
      if (debugGrenadeAiming) {
        // Debug grenade targeting: like a figure's throw, but the range is the
        // whole map. Hover previews the arc; a click queues the throw from
        // the camera of the pane that was clicked.
        const int aimPane = leftClickPending ? PaneForX(leftClickX, paneCount, windowWidth) : keyPane;
        const PaneRect& rect = paneRects[aimPane];
        const int px = leftClickPending ? leftClickX : mouseX;
        const int py = leftClickPending ? leftClickY : mouseY;
        const gfx::Ray aimRay = cameras[aimPane].ScreenPointToRay(
            static_cast<float>(px - rect.x), static_cast<float>(py),
            static_cast<float>(rect.width), static_cast<float>(windowHeight));
        glm::vec3 target;
        debugGrenadeHasTarget = IntersectGroundOrClimbTop(aimRay, game.GetScene(), &target);
        if (debugGrenadeHasTarget) {
          debugGrenadeTarget = target;
          debugGrenadeAimPane = aimPane;
        }
        if (leftClickPending && debugGrenadeHasTarget) {
          const glm::vec3 eye = cameras[aimPane].Position();
          glm::vec3 dir;
          if (tactics::DebugGrenadeAimDirection(eye, target, &dir)) {
            if (remoteMode) {
              if (!remote->spectating() &&
                  remote->status() == tactics::net::RemoteClient::Status::Playing) {
                remote->SendDebugGrenade(eye, dir);
              }
            } else {
              game.DebugQueueGrenade(eye, dir);
            }
          }
          debugGrenadeAiming = false;
        }
        leftClickPending = false;  // Don't also select/plan under the aim click.
      }
      if (leftClickPending && !replayActive[PaneForX(leftClickX, paneCount, windowWidth)]) {
        const int clickPane = PaneForX(leftClickX, paneCount, windowWidth);
        const PaneRect& rect = paneRects[clickPane];
        const gfx::Ray clickRay = cameras[clickPane].ScreenPointToRay(
            static_cast<float>(leftClickX - rect.x), static_cast<float>(leftClickY),
            static_cast<float>(rect.width), static_cast<float>(windowHeight));
        // Only figures actually rendered on this pane this frame (own
        // team, or enemies currently inside this team's FOV) are pickable
        // -- a hidden enemy's collision box must not be clickable just
        // because it happens to sit behind something that is drawn.
        const Team clickTeam = paneTeam(clickPane);
        std::vector<Unit> pickableUnits;
        for (const Unit& unit : game.GetScene().units) {
          if (unit.alive && gfx::IsUnitVisibleForRender(unit, clickTeam, fogActive,
                                                          paneVisibility[clickPane],
                                                          game.GetScene())) {
            pickableUnits.push_back(unit);
          }
        }
        // The whole drawn tracker rectangle is a hit target (nearest figure
        // wins on overlap); the 3D bounding-box ray pick stays as a fallback.
        int hitUnit = ui::PickFigureByTracker(
            pickableUnits, cameras[clickPane], rect, windowHeight,
            glm::vec2(static_cast<float>(leftClickX), static_cast<float>(leftClickY)));
        if (hitUnit < 0) hitUnit = PickUnit(clickRay, pickableUnits);
        const Uint32 clickTicks = SDL_GetTicks();
        const bool doubleClick = hitUnit >= 0 && hitUnit == lastClickUnitId &&
                                 clickPane == lastClickPane &&
                                 clickTicks - lastClickTicks <= kDoubleClickMs;
        lastClickUnitId = doubleClick ? -1 : hitUnit;
        lastClickPane = clickPane;
        lastClickTicks = clickTicks;
        if (game.Mode() == InputMode::AwaitingThrowTarget) {
          // Throwing: the click ray places the landing mark on the nearest
          // surface within throw range.
          game.ClickThrowRay(clickRay.origin, clickRay.direction, clickTeam);
        } else if (game.Mode() == InputMode::AwaitingShootTarget) {
          // Aiming: every click goes through the aim ray, which picks a
          // figure first (staging the lock-on; the shot-level bar stays up
          // and Fire commits) and otherwise places/moves the free-aim "+"
          // selector on a surface in the shooter's 360-degree LOS.
          game.ClickAimRay(clickRay.origin, clickRay.direction, clickTeam);
        } else if (hitUnit < 0 && (game.Mode() == InputMode::AwaitingSelection ||
                                   game.Mode() == InputMode::ActionMenu) &&
                   std::fabs(clickRay.direction.y) > 1e-4f &&
                   [&] {
                     // Issue #399: clicking the end ghost of a figure's planned
                     // move offers the next action of its turn ("then").
                     for (const Unit& unit : game.GetScene().units) {
                       // The chain's last ghost stands where its last move
                       // or peek leaves the figure.
                       if (!unit.alive || (!builderHotseat && unit.team != clickTeam) ||
                           !tactics::CanAppendAction(unit)) {
                         continue;
                       }
                       const auto ghosted = [](const tactics::PlannedAction& a) {
                         return (a.type == tactics::PlannedActionType::Move &&
                                 a.movePath.size() >= 2) ||
                                a.type == tactics::PlannedActionType::Peek;
                       };
                       bool hasGhost = ghosted(unit.plan);
                       for (const tactics::PlannedAction& a : unit.planPrefix) {
                         hasGhost = hasGhost || ghosted(a);
                       }
                       if (!hasGhost) continue;
                       const glm::vec3 dest =
                           unit.plan.type == tactics::PlannedActionType::Move &&
                                   !unit.plan.queuedLegs.empty()
                               ? unit.plan.queuedLegs.back().back()
                               : tactics::ChainEndPosition(unit, tactics::ChainActions(unit));
                       const float t = (dest.y + 0.9f - clickRay.origin.y) / clickRay.direction.y;
                       if (t <= 0.0f) continue;
                       const glm::vec3 hit = clickRay.origin + clickRay.direction * t;
                       if (glm::length(glm::vec2(hit.x - dest.x, hit.z - dest.z)) > 0.7f) continue;
                       game.ClickUnit(unit.id, builderHotseat ? unit.team : clickTeam);
                       game.ChooseThen();
                       return true;
                     }
                     return false;
                   }()) {
          // Handled: ghost click armed "then".
        } else if (hitUnit >= 0) {
          // Hotseat: any figure is selectable -- the click acts for the
          // clicked figure's own team.
          const Unit* hit = game.FindUnit(hitUnit);
          game.ClickUnit(hitUnit, builderHotseat && hit ? hit->team : clickTeam);
          if (doubleClick) {
            // Drone-style focus: frame the unit's whole movement frontier
            // (same reach as the reach-field query window).
            for (const Unit& unit : game.GetScene().units) {
              if (unit.id != hitUnit) continue;
              cameras[clickPane].FocusOn(
                  unit.position, unit.MoveBudget() + 2.0f * tactics::constants::kAgentRadius);
              break;
            }
          }
        } else if (game.Mode() == InputMode::AwaitingMoveDestination) {
          // Same frontier-aware pick as the hover, so the click lands
          // exactly where the selector ring showed it would.
          if (const auto point = game.ResolveMoveRay(clickRay.origin, clickRay.direction)) {
            game.ClickGround(*point, clickTeam);
          }
        }
      }
    }
#ifndef __EMSCRIPTEN__
    // HUD input test (PR #426): now that this frame's UI is built and the
    // deferred input is dispatched, the driver can read the selection, aim
    // the next tap at where the HUD actually drew, and check frame progress.
    if (hudTestDriver) {
      hudtest::FrameState hudState;
      hudState.window = window;
      hudState.game = &game;
      hudState.paneRect = paneRects[0];
      hudState.camera = &cameras[0];
      hudState.windowWidth = windowWidth;
      hudState.windowHeight = windowHeight;
      hudState.gameplay = screen == tbgwaf_flow::State::Gameplay;
      hudState.planning = hudHumanPlanning && !replayActive[0];
      hudState.panel = &squadPanelLayout;
      hudState.hud = &hudLayout0;
      if (hudTestDriver->Frame(hudState)) {
        hudTestExitCode = hudTestDriver->ExitCode();
        quit = true;
      }
    }
#else
    // HUD input-test probe (PR #426): a ?hudprobe page gets this frame's HUD
    // geometry and selection published to JS for the browser input tests.
    if (tbgwaf_hud_probe_enabled()) {
      static uint64_t hudProbeFrame = 0;
      ++hudProbeFrame;
      const auto sel = game.SelectedUnitId();
      char buf[256];
      std::snprintf(buf, sizeof(buf),
                    "{\"frame\":%llu,\"gameplay\":%s,\"planning\":%s,\"selected\":%d,"
                    "\"width\":%d,\"height\":%d,\"paneX\":%d,\"paneWidth\":%d,"
                    "\"panelCollapsed\":%s",
                    static_cast<unsigned long long>(hudProbeFrame),
                    screen == tbgwaf_flow::State::Gameplay ? "true" : "false",
                    hudHumanPlanning && !replayActive[0] ? "true" : "false", sel ? *sel : -1,
                    windowWidth, windowHeight, paneRects[0].x, paneRects[0].width,
                    squadPanelLayout.collapsed ? "true" : "false");
      std::string json = buf;
      json += ",\"cards\":[";
      for (size_t c = 0; c < squadPanelLayout.cards.size(); ++c) {
        const auto& card = squadPanelLayout.cards[c];
        std::snprintf(buf, sizeof(buf),
                      "%s{\"unitId\":%d,\"minX\":%.1f,\"minY\":%.1f,\"maxX\":%.1f,\"maxY\":%.1f}",
                      c ? "," : "", card.unitId, card.min.x, card.min.y, card.max.x, card.max.y);
        json += buf;
      }
      json += "],\"figures\":[";
      bool first = true;
      for (const Unit& unit : paneGame[0]->GetScene().units) {
        if (!unit.alive || unit.team != paneTeam(0)) continue;
        const glm::vec3 world = unit.position + glm::vec3(0.0f, 1.0f, 0.0f);
        const float aspect =
            static_cast<float>(paneRects[0].width) / static_cast<float>(windowHeight);
        const glm::vec4 clip = cameras[0].ProjectionMatrix(aspect) * cameras[0].ViewMatrix() *
                               glm::vec4(world, 1.0f);
        const bool onScreen = clip.w > 0.1f && std::fabs(clip.x / clip.w) < 0.95f &&
                              std::fabs(clip.y / clip.w) < 0.95f;
        const glm::vec2 p = ui::WorldToWindow(world, cameras[0], paneRects[0], windowHeight);
        std::snprintf(buf, sizeof(buf),
                      "%s{\"unitId\":%d,\"x\":%.1f,\"y\":%.1f,\"onScreen\":%s}", first ? "" : ",",
                      unit.id, p.x, p.y, onScreen ? "true" : "false");
        json += buf;
        first = false;
      }
      json += "]}";
      tbgwaf_hud_publish(json.c_str());
    }
#endif
    if (showRotationDome) {
      for (int pane = 0; pane < paneCount; ++pane)
        ui::DrawRotationDome(cameraForPane(pane), paneRects[pane], static_cast<float>(windowHeight),
                             pane, debugOptions.thermal && debugOptions.thermalBlackHot);
    }
    // Anchored under the Round panel so it follows collapse/expand.
    // emscripten_get_heap_size() just reads the current memory size, so it is
    // cheap enough to call every frame.
    std::optional<size_t> wasmHeapBytes;
#ifdef __EMSCRIPTEN__
    wasmHeapBytes = emscripten_get_heap_size();
#endif
    if (remoteMode) {
      // An armed bomb is spent once its blast arrives, or the round it was
      // armed for has played out (nothing in range leaves no world change).
      const bool playingBack = remote->playingBack();
      if (remoteBombArmed && (game.WorldLog().size() > remoteBombWorldSeen ||
                              (remoteBombWasPlayingBack && !playingBack))) {
        remoteBombPlaced = remoteBombArmed = false;
      }
      remoteBombWasPlayingBack = playingBack;
      if (remote->status() != tactics::net::RemoteClient::Status::Playing) {
        remoteBombPlaced = remoteBombArmed = remoteBombDirty = false;
      }
      bombPanel.placed = remoteBombPlaced;
      bombPanel.armed = remoteBombArmed;
    } else {
      bombPanel.placed = game.GetDebugBomb().has_value();
      bombPanel.armed = bombPanel.placed && game.GetDebugBomb()->detonateAt >= 0.0f;
      if (bombPanel.placed) bombPanel.position = game.GetDebugBomb()->position;
    }
    const bool wasDarkMode = darkMode;
    const int wasAoPreset = aoPresetIndex;
    const gfx::VoxelAoSettings wasVoxelAo = debugOptions.voxelAo;
    bool lightingReset = false;
    ui::DrawDebugPanel(debugOptions, aoPresetIndex, lightingReset, darkMode,
                       showFps, showRotationDome,
                       showServerMemory, smoothedFps, frameMs, fovMs, frameStats, &bombPanel,
                       roundPanelBottom + 6.0f, wasmHeapBytes);
    // The debug panel's "Dark mode" checkbox drives the same visual preset
    // as the Round panel's Visual popup (issue #515).
    if (!nextVisualPreset && darkMode != wasDarkMode) {
      nextVisualPreset = darkMode ? gfx::VisualPreset::Dark : gfx::VisualPreset::Light;
    }
    if (nextVisualPreset) {
      selectVisualPreset(*nextVisualPreset);
      StoreVisualPreset(*nextVisualPreset);
    } else if (aoPresetIndex != wasAoPreset) {
      // A hand-picked preset also stops the auto-fallback from re-downgrading.
      aoPinned = true;
      // Tuned sliders persist per preset: the outgoing preset keeps them,
      // the incoming one restores its own (defaults until edited).
      presetLooks.Save(wasAoPreset, debugOptions);
      presetLooks.Restore(aoPresetIndex, &debugOptions);
    } else if (lightingReset) {
      // "Reset to preset": rebuild the active slot from the preset defaults.
      presetLooks.ResetSlot(aoPresetIndex);
      presetLooks.Restore(aoPresetIndex, &debugOptions);
    } else if (debugOptions.voxelAo != wasVoxelAo) {
      // Any hand-tuned voxel knob pins too: the fallback would overwrite it
      // (and could re-enable a term the user just switched off).
      aoPinned = true;
    }
#ifdef __EMSCRIPTEN__
    // Follow the other canvas of the split view (and its stored choice).
    if (const gfx::VisualPreset pagePreset = tbgwaf_visual_preset_load()
                                                 ? gfx::VisualPreset::Light
                                                 : gfx::VisualPreset::Dark;
        !nextVisualPreset && pagePreset != visualPreset) {
      selectVisualPreset(pagePreset);
    }
#endif
    if (remoteMode) {
      remote->SetMemoryWatch(showServerMemory);
      if (showServerMemory) {
        serverMemoryMib.clear();
        for (const auto& sample : remote->serverMemory()) serverMemoryMib.push_back(sample.rssMib);
        const bool connected =
            remote->status() != tactics::net::RemoteClient::Status::Disconnected &&
            remote->status() != tactics::net::RemoteClient::Status::Rejected;
        ui::DrawServerMemoryPanel(serverMemoryMib, static_cast<float>(windowWidth),
                                  connected ? "Waiting for server samples..."
                                            : "Not connected to the server");
      }
    }
    // Debug bomb (issue #350): the panel edits the bomb's world coordinates
    // and its requests act on the local game. In a server-backed match the
    // mirror must not fork the world: the requests go to the server, which
    // simulates the blast and ships the world changes back. (Spectators are
    // read-only.)
    if (bombPanel.requestGround) {
      bombPanel.position.y =
          game.GetScene().ground.HeightAt(bombPanel.position.x, bombPanel.position.z) + 1.0f;
      if (bombPanel.placed) bombPanel.requestPlace = true;
    }
    if (remoteMode) {
      if (!remote->spectating() &&
          remote->status() == tactics::net::RemoteClient::Status::Playing) {
        if (bombPanel.requestPlace) {
          remoteBombPlaced = true;
          remoteBombDirty = true;
        }
        // A drag edits the position every frame: send moves at most ~10 /s,
        // and always before a detonate / arm.
        const Uint32 ticks = SDL_GetTicks();
        if (remoteBombDirty && (bombPanel.requestDetonate || bombPanel.requestArm ||
                                ticks - remoteBombSentTicks >= 100)) {
          remote->SendPlaceBomb(bombPanel.position, bombPanel.radius, bombPanel.impulse);
          remoteBombDirty = false;
          remoteBombSentTicks = ticks;
        }
        if (bombPanel.requestDetonate && remoteBombPlaced) {
          remote->SendDetonateBomb();
          remoteBombPlaced = remoteBombArmed = false;
        }
        if (bombPanel.requestArm && remoteBombPlaced) {
          remote->SendDetonateBomb(bombPanel.armAt);
          remoteBombArmed = true;
          remoteBombWorldSeen = game.WorldLog().size();
        }
      }
    } else {
      const size_t worldBefore = game.WorldLog().size();
      if (bombPanel.requestPlace) game.DebugPlaceBomb(bombPanel.position, bombPanel.radius, bombPanel.impulse);
      if (bombPanel.requestDetonate) game.DebugDetonateBomb();
      if (bombPanel.requestArm) game.DebugArmBomb(bombPanel.armAt);
      // Planning the blast took real time; it is not game time.
      if (game.WorldLog().size() > worldBefore) lastFrameTicks = SDL_GetTicks();
    }
    if (bombPanel.grenadeEdited) {
      // Applies to flights predicted from now on (preview ring included); in
      // a server-backed match the server's simulation needs it too.
      game.SetGrenadeBlast(bombPanel.grenadeRadius, bombPanel.grenadeImpulse);
      if (remoteMode && !remote->spectating() &&
          remote->status() == tactics::net::RemoteClient::Status::Playing) {
        remote->SendGrenadeBlast(bombPanel.grenadeRadius, bombPanel.grenadeImpulse);
      }
      bombPanel.grenadeEdited = false;
    }
    if (bombPanel.requestCameraGrenade) debugGrenadeAiming = !debugGrenadeAiming;
    if (debugGrenadeAiming && !humanPlanning) debugGrenadeAiming = false;
    bombPanel.aimingCameraGrenade = debugGrenadeAiming;
    bombPanel.queuedCameraGrenades = remoteMode ? 0 : static_cast<int>(game.DebugQueuedGrenades());
    bombPanel.requestCameraGrenade = false;
    bombPanel.requestPlace = bombPanel.requestGround = false;
    bombPanel.requestDetonate = bombPanel.requestArm = false;
    const bool bombShown = remoteMode ? remoteBombPlaced : game.GetDebugBomb().has_value();
    if (bombShown) {
      // Marker: a small ring + label in every pane, over the 3D view.
      const glm::vec3 bombAt = remoteMode ? bombPanel.position : game.GetDebugBomb()->position;
      const bool bombArmed =
          remoteMode ? remoteBombArmed : game.GetDebugBomb()->detonateAt >= 0.0f;
      ImDrawList* fg = ImGui::GetForegroundDrawList();
      for (int pane = 0; pane < paneCount; ++pane) {
        const glm::vec2 at = ui::WorldToWindow(bombAt, cameraForPane(pane),
                                               paneRects[pane], windowHeight);
        if (at.x < paneRects[pane].x || at.x > paneRects[pane].x + paneRects[pane].width) continue;
        const ImU32 color = IM_COL32(255, 90, 40, 230);
        fg->AddCircle(ImVec2(at.x, at.y), 9.0f, color, 0, 2.0f);
        fg->AddCircleFilled(ImVec2(at.x, at.y), 3.0f, color);
        fg->AddText(ImVec2(at.x + 12.0f, at.y - 7.0f), color, bombArmed ? "BOMB (armed)" : "BOMB");
      }
    }
    if (debugGrenadeAiming && debugGrenadeHasTarget) {
      // Preview: the arc from the camera to the cursor's landing point.
      const gfx::OrbitCamera& aimCam = cameraForPane(debugGrenadeAimPane);
      const glm::vec3 eye = aimCam.Position();
      glm::vec3 dir;
      if (tactics::DebugGrenadeAimDirection(eye, debugGrenadeTarget, &dir)) {
        const tactics::ThrowPreview flight = tactics::SimulateDebugGrenade(
            eye, dir, game.GetScene().obstacles, game.GetScene().walkSurfaces,
            game.GetScene().ground);
        ImDrawList* fg = ImGui::GetForegroundDrawList();
        const ImU32 color = IM_COL32(255, 200, 40, 230);
        const PaneRect& rect = paneRects[debugGrenadeAimPane];
        ImVec2 prev(0.0f, 0.0f);
        bool havePrev = false;
        for (size_t i = 0; i < flight.arc.size(); i += 3) {
          const glm::vec2 at = ui::WorldToWindow(flight.arc[i], aimCam, rect, windowHeight);
          if (havePrev) fg->AddLine(prev, ImVec2(at.x, at.y), color, 2.0f);
          prev = ImVec2(at.x, at.y);
          havePrev = true;
        }
        if (!flight.arc.empty()) {
          const glm::vec2 end = ui::WorldToWindow(flight.landing, aimCam, rect, windowHeight);
          if (havePrev) fg->AddLine(prev, ImVec2(end.x, end.y), color, 2.0f);
          fg->AddCircle(ImVec2(end.x, end.y), 10.0f, color, 0, 2.0f);
          fg->AddText(ImVec2(end.x + 13.0f, end.y - 7.0f), color, "GRENADE");
        }
      }
    }
    // Pop against what was pushed: the checkbox may have just toggled
    // `thermal`, but the push above is what must unwind.
    if (hudThermalPushed) ui::PopThermalHudStyle();
    hudThermalPushed = false;
    // Builder panel (builder games): which scene is in play, Download log
    // (the recording so far; works mid-game and after game over) and Stop,
    // back to the Builder's cards.
    if (builderHotseat) {
      // Top-right: the Round panel holds the top-left corner.
      ImGui::SetNextWindowPos(ImVec2(windowWidth - 10.0f, 10.0f), ImGuiCond_Always,
                              ImVec2(1.0f, 0.0f));
      ImGui::Begin("Builder game", nullptr,
                   ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                       ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
                       ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoTitleBar);
      const bool sceneKnown = builderIndex >= 0 && builderIndex < static_cast<int>(builderScenes.size());
      ImGui::Text("Builder: %s", sceneKnown ? builderScenes[builderIndex].name.c_str() : "?");
      ImGui::SameLine();
      if (reproRecorder.Started()) {
        if (ImGui::Button("Download log")) {
          const std::string where = DownloadReproLog(reproRecorder, builderLogSceneId);
          builderStatus = where.empty() ? "Download failed" : "Saved " + where;
        }
        ImGui::SameLine();
      }
      if (ImGui::Button("Stop")) {
        stopBuilderGame();
        screen = tbgwaf_flow::Next(screen, tbgwaf_flow::Event::BackToBuilder);
      }
      ImGui::TextUnformatted(
          "Hotseat: click any figure to plan it. Plan both teams, then Commit Round.");
      if (!builderStatus.empty()) ImGui::TextUnformatted(builderStatus.c_str());
      ImGui::End();
    }

    // --- Render: one shadow pass + one color pass per pane, both inside
    // SceneRenderer::RenderPane. Selection/move-preview overlays belong to
    // whichever team the currently selected figure is on, so only that
    // player's pane shows them (the other side must not see enemy plans). ---
    // The panel above shows last frame's render counters (drawn before this
    // frame's render pass).
    frameStats = {};
    debugOptions.stats = &frameStats;
    if (hudOnlyRender) {
      // HUD-only test mode: no scene pass at all, just a flat clear under
      // the HUD (and the figure markers drawn above).
      glDisable(GL_SCISSOR_TEST);
      glViewport(0, 0, windowWidth, windowHeight);
      glClearColor(0.16f, 0.18f, 0.17f, 1.0f);
      glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }
    for (int pane = 0; pane < paneCount && !hudOnlyRender; ++pane) {
      const PaneRect& rect = paneRects[pane];
      std::optional<glm::vec3> hover;
      // No hover marker over a replay: it belongs to live move planning.
      if (hasHoveredGroundPoint && !replayActive[pane]) hover = hoveredGroundPoint;
      gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(*paneGame[pane], paneTeam(pane), hover);
      if (showNavMeshDebug) overlays.navMeshDebug = &navMeshDebug;
      overlays.spectatorFov = spectator || builderHotseat || matchOver;
      renderer.RenderPane(*paneGame[pane], paneTeam(pane), fogActive, paneVisibility[pane],
                          cameras[pane], rect.x, 0, rect.width, windowHeight, overlays, 0,
                          debugOptions);
    }

    // Every HUD style push must be popped by now; ImGui would otherwise
    // assert at end of frame ("missing PopStyleColor").
    if (const int leaked = ui::StyleStackDepth(); leaked != 0) {
      static bool reported = false;
      if (!reported) {
        std::fprintf(stderr, "HUD: ImGui style stack holds %d entries at end of frame\n", leaked);
        reported = true;
      }
      IM_ASSERT(leaked == 0 && "HUD style push without a matching pop");
      if (isSmokeTest) std::exit(3);  // ctest smoke_test fails on a leak.
    }
    ImGui::Render();
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

#ifndef __EMSCRIPTEN__
    // HUD test run recording for the PR HUD review page (no-op unless
    // TBGWAF_HUD_TEST_RECORD is set).
    if (hudTestDriver) hudTestDriver->CaptureFrame(window);
#endif
    SDL_GL_SwapWindow(window);

#ifdef __EMSCRIPTEN__
    // A builder game is local: the page hears nothing of it, and nothing of
    // it goes on the bus.
    const int reportWinner = game.Winner() ? static_cast<int>(*game.Winner()) : -1;
    if (!builderHotseat &&
        (game.RoundNumber() != lastReportedRound || game.Mode() != lastReportedMode ||
         reportWinner != lastReportedWinner)) {
      const char* phase = game.Mode() == InputMode::GameOver
                              ? "game-over"
                              : game.Mode() == InputMode::Executing ? "executing" : "planning";
      tbgwaf_report_match(phase, game.RoundNumber(), reportWinner);
      lastReportedRound = game.RoundNumber();
      lastReportedMode = game.Mode();
      lastReportedWinner = reportWinner;
    }
    // Publish state changes: the simulator ships the whole match, the
    // follower just its plans (only while planning).
    if (remoteMode) {
      for (const std::string& frame : remote->TakeOutgoing()) tbgwaf_ws_send(frame.c_str());
    } else if (networked && !builderHotseat && !awaitingPeerSync && (isSimulator || isPlanningMode(game.Mode()))) {
      std::string state = SerializeSnapshot(game.ExportState());
      if (forceBroadcast || state != lastSentState) {
        tbgwaf_channel_post(((isSimulator ? "S " : "P ") + state).c_str());
        lastSentState = std::move(state);
        forceBroadcast = false;
      }
    }
#endif

    if (isSmokeTest && ++frameCount >= kSmokeTestMaxFrames) {
      quit = true;
    }
#ifndef __EMSCRIPTEN__
    if (quit && reproRecorder.Started()) {
      if (const char* outPath = std::getenv("TBGWAF_REPRO_OUT")) {
        std::ofstream out(outPath, std::ios::binary);
        out << reproRecorder.Text();
        std::fprintf(stderr, "repro log written to %s\n", outPath);
      }
    }
#endif

#ifdef __EMSCRIPTEN__
    if (quit) emscripten_cancel_main_loop();
#endif
  };

#ifdef __EMSCRIPTEN__
  std::function<void()> frameFn = runFrame;
  emscripten_set_main_loop_arg(
      [](void* arg) { (*static_cast<std::function<void()>*>(arg))(); }, &frameFn, 0, 1);
#else
  while (!quit) runFrame();

  renderer.Destroy();
  ImGui_ImplOpenGL3_Shutdown();
  ImGui_ImplSDL2_Shutdown();
  ImGui::DestroyContext();
  SDL_GL_DeleteContext(glContext);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return hudTestExitCode;
#endif
}
