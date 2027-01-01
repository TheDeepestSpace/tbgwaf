#!/usr/bin/env python3
"""Builds the PR gameplay-scenario review page (issue #14 stage 3, #105).

Classifies the gameplay scenarios touched by a PR as new/modified/deleted
purely from git metadata on the YAML files under tests/scenarios/ (never
from screenshot diffs), records a continuous per-team WebM video for every
scenario present at the PR's head — new, modified, and unchanged alike —
via the tactics_visual_tests runner, and emits a static HTML page embedding
the videos, grouped by classification. Deleted scenarios have nothing to
render and are listed by name only. The page is deployed into the existing
per-PR gh-pages preview by .github/workflows/pr-preview.yml.

Docked HUD panels (the squad / figure cards) never cover the scene: the
runner records them as a separate per-team panels-only video
(<team>_panels.webm), shown directly under that team's view and played from
the same transport.

Each scenario additionally gets a third column: a human-readable breakdown
of its YAML (camera, script; the scenario `description` goes under its name), grouped into rounds (the steps between `action: commit`
boundaries). The runner's --video mode emits a timing.json sidecar mapping
each executed action to its frame/timestamp in the (frame-identical) blue
and red videos; the page's JS drives both panes from one shared transport,
highlights the breakdown step currently playing, and seeks both videos to a
step's start when it is clicked. The camera, asserts and YAML `description`/`comment` keys appear as inert
italic prose so the page conveys everything the YAML does. The scenario YAML is parsed with a small
built-in subset parser (block/flow mappings and sequences, plain scalars) so
the script keeps its no-dependency footprint; a scenario whose YAML falls
outside that subset just loses its breakdown column, never the page.

Must run with a working X display (CI wraps it in xvfb-run) and ffmpeg on
PATH. Always writes an index.html, even when the PR touches no scenarios.

`--plan` prints the shard matrix for CI (count scales with scenario count).
Recording can be sharded across CI jobs: `--shard i/N` records only the i-th
(0-based) round-robin slice of the sorted scenario list into --out/media and
writes --out/shard-<i>.json instead of the page; `--collect` then builds the
page from the merged shard outputs (no runner needed). Without either flag
the script records everything and builds the page in one process.

Reuse of master's recordings (issue #474): `--plan` can additionally decide,
per unchanged scenario, to reuse the video master already published instead
of re-recording it, and writes the full decision to `--plan-out plan.json`;
`--shard`/`--collect` then take `--plan-file plan.json` instead of redoing
the git classification (so shard jobs need no git history at all). Reuse is
deny-by-default: it is considered only when every file that differs between
the master commit the published videos were recorded at and the PR head is
on the explicit known-safe list below (REUSE_SAFE_*), and a random sample of
the reused scenarios is still re-rendered and compared against master's
videos as an audit. The published master page carries a manifest.json
(written by --master) naming that commit and each scenario's outcome.
"""

import argparse
import html
import json
import random
import re
import shutil
import subprocess
import sys
import tempfile
import urllib.request
from pathlib import Path

SCENARIO_DIR = "tests/scenarios"

# Tabs, in page order: (category tag, title). Every scenario
# YAML must carry at least one of these tags (explicit `tags: [...]`, never
# derived from the name); "other" is the catch-all tab.
CATEGORIES = [
    ("combat", "Combat"),
    ("movement", "Movement"),
    ("cover", "Cover"),
    ("reactions", "Reactions"),
    ("visibility", "Visibility"),
    ("game-modes", "Game modes"),
    ("physics", "Physics & destruction"),
    ("other", "Other"),
]
CATEGORY_TAGS = [c for c, _ in CATEGORIES]
_TAGS_RE = re.compile(r"^tags:\s*\[([^\]]*)\]\s*(?:#.*)?$", re.MULTILINE)


def read_tags(text: str) -> list[str]:
    """Explicit top-level `tags: [a, b]` flow list of a scenario YAML."""
    m = _TAGS_RE.search(text)
    if not m:
        return []
    return [t.strip().strip("'\"") for t in m.group(1).split(",") if t.strip()]


def load_tags(paths: list[str], repo_root: Path) -> dict[str, list[str]]:
    return {p: read_tags((repo_root / p).read_text()) for p in paths}


def check_tags(tags: dict[str, list[str]]) -> list[str]:
    """Returns error strings for scenarios lacking a category tag."""
    return [f"{p}: needs a `tags:` list with at least one category tag "
            f"({', '.join(CATEGORY_TAGS)})"
            for p, t in sorted(tags.items()) if not set(t) & set(CATEGORY_TAGS)]

PAGE_TEMPLATE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<title>Gameplay scenario review</title>
<style>
  body {{ font-family: system-ui, sans-serif; margin: 2rem auto; max-width: 1400px;
         padding: 0 1rem; background: #14161a; color: #e8e8e8; }}
  h1 {{ font-size: 1.5rem; }}
  h2 {{ border-bottom: 1px solid #3a3f47; padding-bottom: 0.3rem; margin-top: 2.5rem; }}
  h2 .count {{ color: #8a919c; font-weight: normal; font-size: 1rem; }}
  .scenario {{ margin: 1.5rem 0; }}
  .scenario h3 {{ margin-bottom: 0.2rem; }}
  .scenario .path {{ color: #8a919c; font-size: 0.85rem; font-family: monospace; }}
  .panes {{ display: flex; gap: 1rem; flex-wrap: wrap; margin-top: 0.8rem; }}
  .pane {{ flex: 1; min-width: 320px; max-width: 640px; }}
  .pane figcaption {{ margin-bottom: 0.3rem; font-weight: bold; }}
  .pane.blue figcaption {{ color: #6d9eeb; }}
  .pane.red figcaption {{ color: #e06666; }}
  .frametimes {{ margin-top: 0.8rem; }}
  .frametimes canvas {{ width: 100%; height: 140px; display: block; cursor: pointer;
                       background: #1a1d22; border: 1px solid #3a3f47; }}
  .frametimes canvas.mem {{ height: 110px; border-top: none; }}
  .frametimes canvas[hidden] {{ display: none; }}
  .baseline-info {{ color: #b8c0cc; border-left: 3px solid #e05a5a; padding: 0.3rem 0.7rem;
                   background: #1a1d22; }}
  .baseline-note {{ margin: 0.3rem 0 0; font-size: 0.85rem; }}
  video {{ width: 100%; background: #000; border: 1px solid #3a3f47; }}
  video.panels {{ display: block; margin-top: 0.3rem; background: #14161a; }}
  .note {{ color: #d0a24a; }}
  .pills {{ display: flex; gap: 0.4rem; flex-wrap: wrap; align-items: flex-start;
           margin: 0.4rem 0; }}
  .pill {{ display: inline-block; font-size: 0.8rem; border-radius: 999px;
          padding: 0.1rem 0.6rem; border: 1px solid #3a3f47; background: #1a1d22; }}
  .pill.pass {{ color: #7fd18b; border-color: #2f6b3a; }}
  .pill.fail {{ color: #f08a8a; border-color: #7a3030; }}
  .pill.skip, .pill.notrun {{ color: #8a919c; }}
  details.pill {{ border-radius: 8px; max-width: 100%; }}
  details.pill > summary {{ cursor: pointer; list-style: none; }}
  details.pill > summary::-webkit-details-marker {{ display: none; }}
  details.pill[open] {{ flex-basis: 100%; }}
  .fail-detail {{ white-space: pre-wrap; font-size: 0.78rem; color: #d8b4b4;
                 margin: 0.3rem 0 0.1rem; max-height: 320px; overflow: auto; }}
  .note.reuse {{ color: #8a919c; }}
  .note.reuse a {{ color: #b8c0cc; }}
  .empty {{ color: #8a919c; font-style: italic; }}
  .pane.breakdown {{ flex: 0 1 360px; min-width: 280px; }}
  .pane.breakdown figcaption {{ color: #b8c0cc; }}
  .rounds {{ position: relative; border: 1px solid #3a3f47; background: #1a1d22;
            padding: 0.4rem 0.6rem; max-height: 520px; overflow-y: auto;
            font-size: 0.9rem; }}
  .round-title {{ color: #8a919c; font-size: 0.78rem; text-transform: uppercase;
                 letter-spacing: 0.06em; margin: 0.5rem 0 0.15rem; }}
  .step {{ padding: 0.12rem 0.4rem; border-radius: 4px; }}
  .has-video .step {{ cursor: pointer; }}
  .has-video .step:hover {{ background: #262b33; }}
  .step.active {{ background: #2c3a55; box-shadow: inset 0 0 0 1px #4a6da8; }}
  .detail {{ font-style: italic; color: #8a919c; user-select: none;
            -webkit-user-select: none; padding: 0.05rem 0.4rem; }}
  .scenario .description {{ margin: 0.4rem 0 0; max-width: 90ch; color: #b8c0cc; }}
  .detail.indent {{ padding-left: 1.2rem; }}
  span.detail {{ padding: 0; }}
  .step .u {{ font-weight: bold; }}
  .step .u.blue {{ color: #6d9eeb; }}
  .step .u.red {{ color: #e06666; }}
  .tabs {{ display: flex; flex-wrap: wrap; gap: 0.2rem; margin-top: 1.2rem;
          border-bottom: 1px solid #3a3f47; }}
  .tab {{ background: none; color: #8a919c; border: 1px solid transparent; border-bottom: none;
         border-radius: 6px 6px 0 0; padding: 0.5rem 0.8rem; margin-bottom: -1px;
         cursor: pointer; font: inherit; }}
  .tab[aria-selected="true"] {{ background: #14161a; color: #e8e8e8; border-color: #3a3f47;
                               border-bottom: 1px solid #14161a; font-weight: bold; }}
  .badge {{ background: #d0a24a; color: #14161a; border-radius: 10px; font-size: 0.75rem;
           padding: 0.1rem 0.55rem; margin-left: 0.4rem; vertical-align: middle; }}
  [role="tabpanel"] h2 {{ font-size: 1.05rem; margin: 1.2rem 0 0; border-bottom: 1px dashed #3a3f47; }}
  .filters {{ margin: 1rem 0; display: flex; flex-wrap: wrap; gap: 0.4rem;
             align-items: center; }}
  .filters input[type="search"] {{ background: #1a1d22; color: #e8e8e8; padding: 0.3rem 0.6rem;
                                  border: 1px solid #3a3f47; border-radius: 4px; margin-right: 0.6rem; }}
  .chip {{ background: #262b33; color: #e8e8e8; border: 1px solid #3a3f47; border-radius: 12px;
          padding: 0.15rem 0.7rem; cursor: pointer; font-size: 0.82rem; }}
  .chip[aria-pressed="true"] {{ background: #2c3a55; border-color: #4a6da8; }}
  .scenario .tags {{ margin-left: 0.5rem; }}
  .scenario .tag {{ color: #8a919c; font-size: 0.75rem; border: 1px solid #3a3f47;
                   border-radius: 8px; padding: 0 0.4rem; margin-right: 0.25rem; }}
  [hidden] {{ display: none !important; }}
  .transport {{ display: flex; align-items: center; gap: 0.7rem; margin-top: 0.6rem; }}
  .transport button {{ background: #262b33; color: #e8e8e8; border: 1px solid #3a3f47;
                      border-radius: 4px; width: 2.6rem; height: 1.8rem;
                      cursor: pointer; font-size: 0.8rem; }}
  .transport input[type="range"] {{ flex: 1; }}
  .transport .clock {{ font-family: monospace; font-size: 0.85rem; color: #8a919c; }}
</style>
</head>
<body data-baseline-url="{baseline_url}">
<h1>Gameplay scenario review</h1>
<p class="nav"><a href="{game_url}">&larr; Game</a> ·
<a href="../gallery/">Asset gallery &rarr;</a> ·
<a href="{performance_url}">Performance suite &rarr;</a>{hud_link}</p>
{intro}
<p id="baseline-info" class="baseline-info" hidden></p>
{filters}
{sections}
{page_js}
</body>
</html>
"""

PR_INTRO = """<p>Scenarios under <code>{scenario_dir}</code>, classified against this PR from
git metadata on the YAML files. Every scenario present at the PR's head —
new, modified, and unchanged — gets a video: the full scripted scenario as
rendered for that team's fog-of-war pane, the PR's version (no base-branch
comparison). Both panes play in lockstep from the shared transport below
them; click a script step to jump both videos to it. Deleted scenarios are
listed by name only.</p>"""

MASTER_INTRO = """<p>Scenarios under <code>{scenario_dir}</code> as of master (the current
baseline, so nothing is classified as changed). Every scenario gets a video: the
full scripted scenario as rendered for that team's fog-of-war pane. Both panes
play in lockstep from the shared transport below them; click a script step to
jump both videos to it.</p>
<p><a href="../beta/">Beta tester &rarr;</a> the scheduled game fuzzer's findings on master
(shrunk repros, videos, status).</p>"""

# Plain string (not .format-ed), so the braces need no escaping. The blue
# video is the master clock: the red pane is re-pinned to it on every
# timeupdate (independent <video> elements drift if left to free-run, which
# is also why the native controls are hidden in favor of the one transport).
PAGE_JS = """<script>
(() => {
"use strict";
function fmtTime(t) {
  if (!isFinite(t) || t < 0) t = 0;
  return Math.floor(t / 60) + ":" + String(Math.floor(t % 60)).padStart(2, "0");
}
function init(sc) {
  const vids = Array.from(sc.querySelectorAll("video"));
  const steps = Array.from(sc.querySelectorAll(".step"));
  const btn = sc.querySelector(".playpause");
  const seek = sc.querySelector(".seek");
  const clock = sc.querySelector(".clock");
  const chart = sc.querySelector(".frametimes canvas.fps");
  const master = vids[0];
  if (!master || !btn || !seek || !clock) return;
  const followers = vids.slice(1);
  // timing.json: {fps, actions: [{index, frame, time}],
  // frames: [{frame, ms, client_mib?, server_mib?}]} (frames optional: no
  // chart without it), `time` being the exclusive end of that action's video
  // segment (index 0 = initial state). client_mib/server_mib are the RSS of
  // the client (runner) and server processes sampled at that frame, drawn in
  // a separate memory chart below the frame-time chart when present.
  let timing = null;
  // Reused scenarios (issue #474) carry data-media pointing at master's
  // published media directory; everything else reads its own recording.
  const mediaDir = sc.dataset.media || "media/" + sc.dataset.stem;
  fetch(mediaDir + "/timing.json")
    .then(r => (r.ok ? r.json() : null))
    .then(t => { timing = t; update(); })
    .catch(() => {});
  // Optional master baseline: the same scenario's timing.json from the latest
  // master run, published under <baseline-url>/media/<stem>/ (same shape; only
  // `fps` and `frames` are used). Drawn as the red (dashed for memory) series on
  // the same plots and axes. 404/absent => PR series only plus a
  // "no master baseline" note. Which master commit/run it came from is shown
  // once per page (#baseline-info, from <baseline-url>/baseline.json).
  let baseline = null;
  const baseNote = sc.querySelector(".baseline-note");
  const baseUrl = sc.closest("[data-baseline-url]");
  const baseDir = baseUrl && baseUrl.dataset.baselineUrl;
  // A reused scenario's own series *is* master's; overlaying it again would
  // just draw the same line twice.
  if (baseDir && !sc.dataset.media) {
    fetch(baseDir + "/media/" + sc.dataset.stem + "/timing.json")
      .then(r => (r.ok ? r.json() : null))
      .catch(() => null)
      .then(b => {
        if (b && b.fps && b.frames && b.frames.length) baseline = b;
        else if (baseNote) { baseNote.textContent = "No master baseline for this scenario."; baseNote.hidden = false; }
        update();
      });
  }
  const playAll = () => { vids.forEach(v => v.play()); btn.textContent = "❚❚"; };
  const pauseAll = () => { vids.forEach(v => v.pause()); btn.textContent = "▶"; };
  const seekAll = t => { vids.forEach(v => { v.currentTime = t; }); update(); };
  btn.addEventListener("click", () => (master.paused ? playAll() : pauseAll()));
  seek.addEventListener("input", () => {
    if (master.duration) seekAll((seek.value / 1000) * master.duration);
  });
  master.addEventListener("ended", () => { seekAll(0); playAll(); });
  function update() {
    const t = master.currentTime || 0;
    if (master.duration) seek.value = Math.round((t / master.duration) * 1000);
    clock.textContent = fmtTime(t) + " / " + fmtTime(master.duration || 0);
    followers.forEach(v => {
      if (!v.seeking && Math.abs(v.currentTime - t) > 0.08) v.currentTime = t;
    });
    drawChart(t);
    if (!timing || !timing.actions || !timing.actions.length) return;
    const entry = timing.actions.find(e => t < e.time) ||
                  timing.actions[timing.actions.length - 1];
    steps.forEach(s => {
      const active = Number(s.dataset.action) === entry.index;
      if (active && !s.classList.contains("active")) {
        // Keep the playing step in view, scrolling only the rounds box
        // (scrollIntoView could also yank the page itself).
        const box = s.closest(".rounds");
        if (box && (s.offsetTop < box.scrollTop ||
                    s.offsetTop + s.offsetHeight > box.scrollTop + box.clientHeight)) {
          box.scrollTop = s.offsetTop - box.clientHeight / 2;
        }
      }
      s.classList.toggle("active", active);
    });
  }
  // Two stacked canvases sharing one timeline: frame-production cost (ms)
  // on top, process RSS (MiB) below it with client on the left axis and
  // server on the right (server RSS is tiny next to the client's, so a shared
  // scale would flatten it). Action boundaries as vertical lines and the
  // playhead on both. Plain canvas, no libraries.
  const memChart = sc.querySelector(".frametimes canvas.mem");
  const charts = [chart, memChart].filter(Boolean);
  // Shared axis range: the PR and master series are scaled together.
  const seriesMax = key => {
    const v = timing.frames.concat(baseline ? baseline.frames : [])
      .filter(f => f[key] != null).map(f => f[key]);
    return v.length ? Math.max(1, ...v) * 1.1 : 0;
  };
  function chartDims() {
    if (!chart || !timing || !timing.frames || !timing.frames.length || !timing.fps) return null;
    const dur = master.duration || timing.frames[timing.frames.length - 1].frame / timing.fps;
    const max = Math.max(1, ...timing.frames.map(f => f.ms),
                         ...(baseline ? baseline.frames.map(f => f.ms) : [])) * 1.1;
    // Memory axes (MiB): only when the runner sampled RSS.
    const clientMax = seriesMax("client_mib"), serverMax = seriesMax("server_mib");
    return dur > 0 ? { dur, max, clientMax, serverMax } : null;
  }
  // Plot area spans exactly the seek slider: the left gutter (under the
  // play button) holds the left axis labels, the right gutter (under the
  // clock) the right axis labels of the memory chart.
  function chartPads(cv) {
    const cr = cv.getBoundingClientRect(), sr = seek.getBoundingClientRect();
    const padL = Math.max(36, sr.left - cr.left - cv.clientLeft);
    const padR = Math.max(36, cr.right - cv.clientLeft - sr.right);
    return { padL, padR };
  }
  // Sets up `cv`, draws gridlines, axis labels (left: fmtL(i/4 of range),
  // right: optional fmtR), action markers, calls `series(c, X, ph)` and the
  // legend, then the playhead on top.
  function drawPlot(cv, d, t, fmtL, fmtR, series, legend) {
    const dpr = window.devicePixelRatio || 1;
    const w = cv.clientWidth, h = cv.clientHeight;
    if (!w || !h) return;
    if (cv.width !== Math.round(w * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    const c = cv.getContext("2d");
    c.setTransform(dpr, 0, 0, dpr, 0, 0);
    c.clearRect(0, 0, w, h);
    const { padL, padR } = chartPads(cv);
    const padB = 16, pw = w - padL - padR, ph = h - padB;
    const X = s => padL + (s / d.dur) * pw;
    c.font = "10px system-ui, sans-serif";
    c.strokeStyle = "#2a2f37";
    c.lineWidth = 1;
    for (let i = 0; i <= 4; i++) {
      const y = Math.round(ph - (i / 4) * ph) + 0.5, ly = Math.min(y + 3, ph);
      c.beginPath(); c.moveTo(padL, y); c.lineTo(w - padR, y); c.stroke();
      const l = fmtL(i / 4);
      if (l) { c.fillStyle = l[1]; c.fillText(l[0], 2, ly); }
      const r = fmtR && fmtR(i / 4);
      if (r) { c.fillStyle = r[1]; c.fillText(r[0], w - padR + 4, ly); }
    }
    ((timing.actions) || []).forEach(a => {
      const x = Math.round(X(a.time)) + 0.5;
      c.strokeStyle = "#d0a24a55";
      c.beginPath(); c.moveTo(x, 0); c.lineTo(x, ph); c.stroke();
      c.fillStyle = "#d0a24a";
      c.fillText(String(a.index), x + 2, h - 4);
    });
    series(c, X, ph);
    c.font = "10px system-ui, sans-serif";
    c.textAlign = "right";
    let lx = w - padR - 4;
    legend.forEach(([name, col]) => {
      c.fillStyle = col;
      c.fillText(name, lx, 10);
      lx -= c.measureText(name).width + 12;
    });
    c.textAlign = "left";
    c.strokeStyle = "#e8e8e8";
    c.lineWidth = 1;
    const px = Math.round(X(Math.min(t, d.dur))) + 0.5;
    c.beginPath(); c.moveTo(px, 0); c.lineTo(px, ph); c.stroke();
  }
  // Polyline of `key` over video time; frames missing a sample are skipped,
  // so the line simply bridges them.
  function polyline(c, X, Ytop, frames, fps, key, color) {
    c.strokeStyle = color;
    c.lineWidth = 1.5;
    c.beginPath();
    let started = false;
    frames.forEach(f => {
      if (f[key] == null) return;
      const x = X((f.frame - 1) / fps), y = Ytop(f[key]);
      if (started) c.lineTo(x, y); else c.moveTo(x, y);
      started = true;
    });
    if (started) c.stroke();
  }
  const CLIENT = "#5aa0e0", SERVER = "#c678dd", GREY = "#8a919c";
  const M_CLIENT = "#e05a5a", M_SERVER = "#e0a05a";  // master overlay (dashed)
  function drawChart(t) {
    const d = chartDims();
    if (!d) return;
    chart.parentElement.hidden = false;
    drawPlot(chart, d, t, f => {
      const ms = d.max * f;
      return [ms.toFixed(ms < 10 ? 1 : 0) + "ms", GREY];
    }, null, (c, X, ph) => {
      const Y = ms => ph - (ms / d.max) * ph;
      if (baseline) polyline(c, X, Y, baseline.frames, baseline.fps, "ms", "#e05a5a");
      polyline(c, X, Y, timing.frames, timing.fps, "ms", "#4fc36b");
    }, [["this PR", "#4fc36b"], ...(baseline ? [["master", "#e05a5a"]] : [])]);
    if (!memChart) return;
    memChart.hidden = !(d.clientMax || d.serverMax);
    if (memChart.hidden) return;
    const mib = (max, col) => max ? (f => [(max * f).toFixed(0) + "M", col]) : null;
    drawPlot(memChart, d, t, mib(d.clientMax, CLIENT) || (() => null),
             mib(d.serverMax, SERVER), (c, X, ph) => {
      const Yc = v => ph - (v / d.clientMax) * ph, Ys = v => ph - (v / d.serverMax) * ph;
      if (baseline) {
        c.setLineDash([5, 3]);
        if (d.clientMax) polyline(c, X, Yc, baseline.frames, baseline.fps, "client_mib", M_CLIENT);
        if (d.serverMax) polyline(c, X, Ys, baseline.frames, baseline.fps, "server_mib", M_SERVER);
        c.setLineDash([]);
      }
      if (d.clientMax) polyline(c, X, Yc, timing.frames, timing.fps, "client_mib", CLIENT);
      if (d.serverMax) polyline(c, X, Ys, timing.frames, timing.fps, "server_mib", SERVER);
    }, [...(d.serverMax ? [["PR server MiB (right)", SERVER]] : []),
        ...(d.clientMax ? [["PR client MiB (left)", CLIENT]] : []),
        ...(baseline && d.serverMax ? [["master server", M_SERVER]] : []),
        ...(baseline && d.clientMax ? [["master client", M_CLIENT]] : [])]);
  }
  charts.forEach(cv => cv.addEventListener("click", e => {
    const d = chartDims();
    if (!d) return;
    const r = cv.getBoundingClientRect(), { padL, padR } = chartPads(cv);
    const f = Math.min(1, Math.max(0, (e.clientX - r.left - cv.clientLeft - padL) /
                                       (r.width - 2 * cv.clientLeft - padL - padR)));
    seekAll(f * d.dur);
  }));
  if (chart) window.addEventListener("resize", () => update());
  master.addEventListener("timeupdate", update);
  master.addEventListener("seeked", update);
  master.addEventListener("loadedmetadata", update);
  steps.forEach(s => s.addEventListener("click", () => {
    if (!timing || !timing.actions) return;
    const n = Number(s.dataset.action);
    // A step's segment starts where the previous action's ended. A step with
    // no timing entry never played (the script failed earlier): don't seek.
    const prev = timing.actions.find(e => e.index === n - 1);
    if (n > 0 && !prev) return;
    seekAll(prev ? prev.time : 0);
  }));
}
const baseDir = document.body.dataset.baselineUrl;
const info = document.getElementById("baseline-info");
if (baseDir && info) {
  fetch(baseDir + "/baseline.json")
    .then(r => (r.ok ? r.json() : null))
    .catch(() => null)
    .then(b => {
      info.hidden = false;
      if (!b || !b.commit) { info.textContent = "No master baseline published yet."; return; }
      info.textContent = "Master baseline (red): scenario recording at commit " +
        b.commit.slice(0, 10) + (b.run_id ? ", run " + b.run_id : "") +
        (b.timestamp ? ", " + b.timestamp : "") + ". ";
      if (b.run_url) {
        const a = document.createElement("a");
        a.href = b.run_url; a.textContent = "workflow run"; info.appendChild(a);
      }
    });
}
document.querySelectorAll(".scenario.has-video").forEach(init);

// Category tabs, plus tag chips (multi-select, any-of) and name search.
// Filtering hides non-matching scenarios, empty groups and empty tabs.
const chips = Array.from(document.querySelectorAll(".chip"));
const search = document.getElementById("scenario-search");
const tabs = Array.from(document.querySelectorAll(".tab"));
const panelOf = t => document.getElementById(t.getAttribute("aria-controls"));
const noMatch = document.getElementById("no-match");
// The tab the reader last picked; a filter can move off it only temporarily.
let picked = tabs.find(t => t.getAttribute("aria-selected") === "true");
function show(active) {
  tabs.forEach(t => {
    const on = t === active, panel = panelOf(t);
    t.setAttribute("aria-selected", on ? "true" : "false");
    t.tabIndex = on ? 0 : -1;
    panel.hidden = !on;
    if (!on) panel.querySelectorAll("video").forEach(v => v.pause());
  });
  // Charts can't size themselves while hidden: redraw the revealed ones.
  window.dispatchEvent(new Event("resize"));
}
function applyFilter() {
  const want = chips.filter(c => c.getAttribute("aria-pressed") === "true")
                    .map(c => c.dataset.tag);
  const q = search.value.trim().toLowerCase();
  tabs.forEach(t => {
    let total = 0;
    panelOf(t).querySelectorAll(".group").forEach(g => {
      let n = 0;
      g.querySelectorAll(".scenario").forEach(sc => {
        const tags = sc.dataset.tags.split(" ");
        const ok = (!want.length || want.some(x => tags.includes(x))) &&
                   (!q || sc.dataset.name.includes(q));
        sc.hidden = !ok;
        if (!ok) sc.querySelectorAll("video").forEach(v => v.pause());
        if (ok) n++;
      });
      g.hidden = n === 0;
      const c = g.querySelector(".count");
      if (c) c.textContent = "(" + n + ")";
      total += n;
    });
    t.hidden = total === 0;
    t.querySelector(".count").textContent = "(" + total + ")";
  });
  const visible = tabs.filter(t => !t.hidden);
  if (noMatch) noMatch.hidden = visible.length > 0;
  show(visible.includes(picked) ? picked : visible[0]);
}
tabs.forEach(t => {
  t.addEventListener("click", () => { picked = t; show(t); });
  t.addEventListener("keydown", e => {
    const step = { ArrowLeft: -1, ArrowRight: 1 }[e.key];
    if (!step) return;
    const visible = tabs.filter(x => !x.hidden);
    picked = visible[(visible.indexOf(t) + step + visible.length) % visible.length];
    show(picked);
    picked.focus();
    e.preventDefault();
  });
});
chips.forEach(c => c.addEventListener("click", () => {
  c.setAttribute("aria-pressed", c.getAttribute("aria-pressed") === "true" ? "false" : "true");
  applyFilter();
}));
if (search) search.addEventListener("input", applyFilter);
})();
</script>"""


# --- Minimal YAML-subset parser (just enough for tests/scenarios/*.yaml:
# block mappings/sequences, flow mappings/sequences, plain scalars, comments).
# Raises ValueError on anything outside the subset; callers degrade to "no
# breakdown" rather than failing the page build.

def _strip_comment(line: str) -> str:
    in_single = in_double = False
    for i, c in enumerate(line):
        if c == "'" and not in_double:
            in_single = not in_single
        elif c == '"' and not in_single:
            in_double = not in_double
        elif c == "#" and not in_single and not in_double and (i == 0 or line[i - 1] in " \t"):
            return line[:i]
    return line


def _scalar(token: str):
    token = token.strip()
    if len(token) >= 2 and token[0] == token[-1] and token[0] in "'\"":
        return token[1:-1]
    if token in ("true", "True"):
        return True
    if token in ("false", "False"):
        return False
    if token in ("null", "~", ""):
        return None
    try:
        return int(token)
    except ValueError:
        pass
    try:
        return float(token)
    except ValueError:
        pass
    return token


def _skip_ws(s: str, i: int) -> int:
    while i < len(s) and s[i] in " \t":
        i += 1
    return i


def _parse_flow_value(s: str, i: int):
    i = _skip_ws(s, i)
    if i < len(s) and s[i] in "{[":
        return _parse_flow(s, i)
    if i < len(s) and s[i] in "'\"":
        end = s.find(s[i], i + 1)
        if end >= 0:
            return s[i + 1:end], end + 1
    j = i
    while j < len(s) and s[j] not in ",}]":
        j += 1
    return _scalar(s[i:j]), j


def _parse_flow(s: str, i: int):
    i = _skip_ws(s, i)
    if i >= len(s) or s[i] not in "{[":
        raise ValueError(f"expected flow collection at: {s[i:]!r}")
    closer = "}" if s[i] == "{" else "]"
    out = {} if closer == "}" else []
    i = _skip_ws(s, i + 1)
    if i < len(s) and s[i] == closer:
        return out, i + 1
    while True:
        if closer == "}":
            i = _skip_ws(s, i)
            j = s.find(":", i)
            if j < 0:
                raise ValueError(f"missing ':' in flow mapping: {s[i:]!r}")
            key = s[i:j].strip().strip("'\"")
            value, i = _parse_flow_value(s, j + 1)
            out[key] = value
        else:
            value, i = _parse_flow_value(s, i)
            out.append(value)
        i = _skip_ws(s, i)
        if i >= len(s):
            raise ValueError(f"unterminated flow collection: {s!r}")
        if s[i] == ",":
            i += 1
            continue
        if s[i] == closer:
            return out, i + 1
        raise ValueError(f"unexpected {s[i]!r} in flow collection: {s!r}")


def _parse_block(lines: list[tuple[int, str]], i: int, indent: int):
    if lines[i][1] == "-" or lines[i][1].startswith("- "):
        return _parse_block_seq(lines, i, indent)
    return _parse_block_map(lines, i, indent)


def _parse_block_map(lines: list[tuple[int, str]], i: int, indent: int):
    out: dict = {}
    while i < len(lines) and lines[i][0] == indent and not lines[i][1].startswith("- "):
        text = lines[i][1]
        key, sep, rest = text.partition(":")
        if not sep or " " in key.strip():
            raise ValueError(f"expected 'key: value', got: {text!r}")
        key = key.strip().strip("'\"")
        rest = rest.strip()
        if rest in (">", "|", ">-", "|-"):
            # Block scalar: the deeper-indented lines, folded onto one line.
            i += 1
            body = []
            while i < len(lines) and lines[i][0] > indent:
                body.append(lines[i][1])
                i += 1
            out[key] = " ".join(body)
        elif rest:
            out[key] = _parse_flow(rest, 0)[0] if rest[0] in "{[" else _scalar(rest)
            i += 1
        else:
            i += 1
            if i < len(lines) and lines[i][0] > indent:
                out[key], i = _parse_block(lines, i, lines[i][0])
            else:
                out[key] = None
    return out, i


def _parse_block_seq(lines: list[tuple[int, str]], i: int, indent: int):
    out: list = []
    while i < len(lines) and lines[i][0] == indent and (
            lines[i][1] == "-" or lines[i][1].startswith("- ")):
        rest = lines[i][1][2:].strip()
        if not rest:
            i += 1
            if i < len(lines) and lines[i][0] > indent:
                value, i = _parse_block(lines, i, lines[i][0])
                out.append(value)
            else:
                out.append(None)
        elif rest[0] in "{[":
            out.append(_parse_flow(rest, 0)[0])
            i += 1
        elif ":" in rest:
            # "- key: value" starts a mapping whose further keys sit two
            # columns in (right where the text after "- " starts): rewrite
            # this line without the dash and parse the mapping from there.
            lines[i] = (indent + 2, rest)
            value, i = _parse_block_map(lines, i, indent + 2)
            out.append(value)
        else:
            out.append(_scalar(rest))
            i += 1
    return out, i


def _open_flow(text: str) -> bool:
    """True when a line opens a [...] / {...} flow collection it doesn't close."""
    return (text.count("[") + text.count("{")) > (text.count("]") + text.count("}"))


def load_yaml_subset(text: str):
    lines: list[tuple[int, str]] = []
    for raw in text.splitlines():
        if "\t" in raw:
            raise ValueError("tabs are outside the supported YAML subset")
        stripped = _strip_comment(raw).rstrip()
        if not stripped.strip():
            continue
        if lines and _open_flow(lines[-1][1]):
            # Continuation of a flow collection wrapped over several lines.
            lines[-1] = (lines[-1][0], lines[-1][1] + " " + stripped.strip())
            continue
        lines.append((len(stripped) - len(stripped.lstrip(" ")), stripped.strip()))
    if not lines:
        return {}
    value, i = _parse_block(lines, 0, lines[0][0])
    if i != len(lines):
        raise ValueError(f"trailing unparsed content at: {lines[i][1]!r}")
    return value


# --- Script breakdown: YAML -> per-round action blocks. ---

def _fmt_num(v) -> str:
    if isinstance(v, float) and v.is_integer():
        return str(int(v))
    return str(v)


def _fmt_point(p) -> str:
    """[x, y, z] world point as ground coords "(x, z)", keeping y when off
    the ground (e.g. a destination on top of a crate)."""
    if not (isinstance(p, list) and len(p) == 3 and
            all(isinstance(c, (int, float)) for c in p)):
        return html.escape(str(p))
    x, y, z = p
    if y:
        return f"({_fmt_num(x)}, {_fmt_num(y)}, {_fmt_num(z)})"
    return f"({_fmt_num(x)}, {_fmt_num(z)})"


def _unit_label(units: dict, uid) -> str:
    team = units.get(uid)
    if team in ("blue", "red"):
        return f'<span class="u {team}">{team}{uid}</span>'
    return html.escape(f"unit {uid}")


def _action_text(step: dict, units: dict) -> str:
    kind = step.get("action")
    actor = _unit_label(units, step.get("actor"))
    if kind == "commit":
        return "commit round"
    if kind == "move":
        text = f"{actor} moves to {_fmt_point(step.get('destination'))}"
        waypoints = step.get("waypoints") or []
        if waypoints:
            text += " via " + ", ".join(_fmt_point(w) for w in waypoints)
        if step.get("final_facing_degrees") is not None:
            text += f", then faces {_fmt_num(step['final_facing_degrees'])}°"
        return text
    if kind == "shoot":
        text = f"{actor} shoots {_unit_label(units, step.get('target'))}"
        if step.get("expect_noop"):
            text += " (expected no-op: target not visible)"
        return text
    if kind == "throw":
        text = f"{actor} throws a grenade at {_fmt_point(step.get('at'))}"
        if step.get("expect_noop"):
            text += " (expected rejection: out of range or no grenades)"
        return text
    if kind == "pass":
        return f"{actor} passes"
    if kind == "cancel":
        return f"{actor} cancels"
    if kind == "focus":
        return f"double-click focus on {actor}"
    if kind == "timeline_seek":
        return html.escape(f"replay: seek to tick {step.get('tick')}")
    if kind == "timeline_play":
        return "replay: play"
    if kind == "timeline_pause":
        return "replay: pause"
    if kind == "wait":
        return html.escape(f"wait {step.get('seconds')}s")
    if kind == "new_game":
        return "new game"
    return html.escape(str(kind))


def _fmt_value(v) -> str:
    if isinstance(v, list):
        return _fmt_point(v) if all(isinstance(c, (int, float)) for c in v) else \
            html.escape(", ".join(str(c) for c in v))
    return html.escape(_fmt_num(v) if isinstance(v, (int, float)) else str(v))


def _fmt_extras(d: dict, known: set) -> str:
    """Keys the formatters don't know about, so no YAML detail is dropped."""
    return "".join(f", {html.escape(k.replace('_', ' '))} {_fmt_value(v)}"
                   for k, v in d.items() if k not in known)


def _assert_text(check: dict, units: dict) -> str:
    check = dict(check)
    parts = []
    if "unit" in check:
        subject = _unit_label(units, check.pop("unit"))
        tol = check.pop("tolerance", None)
        if "alive" in check:
            parts.append(f"{subject} is {'alive' if check.pop('alive') else 'down'}")
        if "grenades" in check:
            parts.append(f"{subject} has {_fmt_value(check.pop('grenades'))} grenade(s) left")
        if "fired" in check:
            parts.append(f"{subject} {'fired' if check.pop('fired') else 'did not fire'}")
        if "on_cover" in check:
            parts.append(f"{subject} is {'on' if check.pop('on_cover') else 'not on'} a cover tile")
        if "position" in check:
            parts.append(f"{subject} is at {_fmt_point(check.pop('position'))}")
        if "cover_pose" in check:
            parts.append(f"{subject} cover pose is {check.pop('cover_pose')}")
        if "facing_degrees" in check:
            parts.append(f"{subject} faces {_fmt_num(check.pop('facing_degrees'))}°")
        if "visible" in check:
            viewer = html.escape(str(check.pop("visible_to", "?")))
            seen = "visible" if check.pop("visible") else "not visible"
            parts.append(f"{subject} is {seen} to {viewer}")
        if "remembered" in check:
            viewer = html.escape(str(check.pop("remembered_by", "?")))
            text = f"{viewer} {'remembers' if check.pop('remembered') else 'has no memory of'} {subject}"
            if "memory_age" in check:
                text += f" (memory age {_fmt_value(check.pop('memory_age'))})"
            parts.append(text)
        if tol is not None:
            parts[-1:] = [parts[-1] + f" (tolerance {_fmt_num(tol)})"] if parts else []
    if "winner" in check:
        parts.append(f"winner: {html.escape(str(check.pop('winner')))}")
    if "round" in check:
        parts.append(f"round is {_fmt_value(check.pop('round'))}")
    text = "; ".join(parts) or "check"
    return text + _fmt_extras(check, set())


def _note(text: str) -> str:
    return f'<div class="detail">{html.escape(text)}</div>'


def _setup_html(doc: dict) -> list[str]:
    """Non-interactive prose for the setup the board itself doesn't make
    obvious (camera, figure reactions). Units and obstacles are deliberately omitted: they are visible in
    the video."""
    out: list[str] = []
    camera = doc.get("camera")
    if isinstance(camera, dict):
        target = camera.get("target")
        text = "Camera" + (f" centered on {_fmt_value(target)}" if target is not None else "")
        if "zoom" in camera:
            text += f", zoom {_fmt_value(camera['zoom'])}"
        out.append(f'<div class="detail">{text}{_fmt_extras(camera, {"target", "zoom"})}</div>')
    reactions = doc.get("reactions")
    if isinstance(reactions, dict):
        for who, toggles in reactions.items():
            if not isinstance(toggles, dict):
                continue
            label = f"figure {who}" if isinstance(who, int) or str(who).isdigit() else str(who)
            slots = ", ".join(f"{html.escape(str(k).replace('_', ' '))}: {_fmt_value(v)}"
                              for k, v in toggles.items())
            out.append(f'<div class="detail">Reactions ({html.escape(label)}): '
                       f'{slots}</div>')
    return out


def build_breakdown_html(yaml_text: str) -> tuple[str, str]:
    """Parses a scenario YAML into (description, breakdown HTML): the
    scenario's `description` text (shown under its name) and the rounds/steps
    HTML for the breakdown pane. Each executed action (assert steps don't count) gets a clickable
    .step with data-action set to its 1-based index — the same index the
    visual runner's timing.json keys its video segments by; index 0 is the
    initial state. Everything else the YAML conveys is rendered as inert
    italic .detail prose: the camera, a step's
    `description` (describes the round it opens), a step's or assert's
    `comment`, and the asserts themselves. Units and obstacles are omitted
    (visible in the video). Raises ValueError on YAML outside the supported
    subset."""
    doc = load_yaml_subset(yaml_text)
    if not isinstance(doc, dict):
        raise ValueError("scenario YAML is not a mapping")
    units: dict = {}
    for unit in doc.get("units") or []:
        if isinstance(unit, dict) and "id" in unit:
            units[unit["id"]] = unit.get("team")
    rounds: list[tuple[list[str], list[str]]] = []  # (descriptions, steps)
    current: list[str] = []
    current_desc: list[str] = []
    committed_rounds = 0
    action_index = 0
    for step in doc.get("script") or []:
        if not isinstance(step, dict):
            continue
        if step.get("description"):
            current_desc.append(_note(str(step["description"])))
        if "action" in step:
            comment = step.get("comment")
            suffix = f' <span class="detail">— {html.escape(str(comment))}</span>' if comment else ""
            action_index += 1
            current.append(f'<div class="step" data-action="{action_index}">'
                           f"{_action_text(step, units)}{suffix}</div>")
            if step["action"] == "commit":
                rounds.append((current_desc, current))
                current, current_desc = [], []
                committed_rounds += 1
        elif "assert" in step:
            # Asserts don't execute (and have no timing); show what they check.
            check = step["assert"]
            comment = None
            if isinstance(check, dict):
                check = dict(check)
                comment = check.pop("comment", None) or step.get("comment")
                text = _assert_text(check, units)
            else:
                text = _fmt_value(check)
            suffix = f" — {html.escape(str(comment))}" if comment else ""
            line = f'<div class="detail">Check: {text}{suffix}</div>'
            # Right after a commit, the check is about the round just resolved.
            (current if current or not rounds else rounds[-1][1]).append(line)
    if not action_index:
        raise ValueError("scenario script has no actions")
    out = ['<div class="rounds">']
    setup = _setup_html(doc)
    if setup:
        out.append('<div class="round-title">Setup</div>')
        out.extend(setup)
    out.append('<div class="step" data-action="0">Initial state</div>')
    if current:  # Trailing actions never committed still form a block.
        rounds.append((current_desc, current))
    for number, (desc, steps) in enumerate(rounds, start=1):
        title = f"Round {number}"
        if number > committed_rounds:
            title += " (uncommitted)"
        out.append(f'<div class="round"><div class="round-title">{title}</div>')
        out.extend(desc)
        out.extend(steps)
        out.append("</div>")
    out.append("</div>")
    return str(doc.get("description") or ""), "\n".join(out)


def build_breakdowns(paths: list[str], repo_root: Path) -> dict[str, tuple[str, str] | None]:
    breakdowns: dict[str, tuple[str, str] | None] = {}
    for path in paths:
        try:
            breakdowns[path] = build_breakdown_html((repo_root / path).read_text())
        except (OSError, ValueError) as e:
            print(f"[scenario-review] {path}: no script breakdown ({e})", file=sys.stderr)
            breakdowns[path] = None
    return breakdowns


def classify_changes(base: str, head: str, repo_root: Path) -> dict[str, list[str]]:
    """Returns {'A'|'M'|'D': [paths]} for scenario YAMLs changed base...head."""
    out = subprocess.run(
        ["git", "diff", "--name-status", "--no-renames", f"{base}...{head}", "--",
         f"{SCENARIO_DIR}/*.yaml", f"{SCENARIO_DIR}/*.yml"],
        cwd=repo_root, check=True, capture_output=True, text=True,
    ).stdout
    changes: dict[str, list[str]] = {"A": [], "M": [], "D": []}
    for line in out.splitlines():
        status, _, path = line.partition("\t")
        if status and status[0] in changes:
            changes[status[0]].append(path)
    return changes


def list_scenario_paths(ref: str, repo_root: Path) -> list[str]:
    """Returns paths of all scenario YAMLs present at ref."""
    out = subprocess.run(
        ["git", "ls-tree", "-r", "--name-only", ref, "--", SCENARIO_DIR],
        cwd=repo_root, check=True, capture_output=True, text=True,
    ).stdout
    return [p for p in out.splitlines() if p.endswith((".yaml", ".yml"))]


def extract_poster(video: Path, dest: Path) -> bool:
    """Writes the video's first frame as a small JPEG (<=480px wide) for
    <video poster>. Returns False if ffmpeg is missing/fails (page then just
    falls back to preload="metadata")."""
    try:
        proc = subprocess.run(
            ["ffmpeg", "-loglevel", "error", "-y", "-i", str(video), "-frames:v", "1",
             "-vf", "scale='min(480,iw)':-2", "-q:v", "5", str(dest)],
            capture_output=True)
    except OSError:
        return False
    return proc.returncode == 0 and dest.is_file()


# --- Reuse of master's published recordings (issue #474). ---
#
# THE safe list: reuse of master's videos is allowed only when every file
# that differs between the master commit the videos were recorded at and the
# PR head is matched here (scenario YAMLs under tests/scenarios/ are handled
# per-scenario instead: a changed scenario is simply re-recorded). Anything
# not listed — all of src/, server/, web/, scripts/, CMakeLists.txt, the
# Dockerfile (it pins the renderer/encoder toolchain), assets — forces a
# full re-render, because it could change what is drawn (HUD/UI layout,
# fonts, strings, colours, lighting, post-processing, particles, camera,
# animation, timing, encoding). When in doubt, do NOT add a path here: the
# only cost of leaving something off is re-rendering.
REUSE_SAFE_PREFIXES = (
    "docs/",              # prose + screenshots, never rendered by the game
    "tests/goldens/",     # golden PNGs: outputs of the runner, not inputs
    "tests/map_goldens/",
    "tests/performance/",  # perf-suite seeds/config; separate pipeline
    "tests/beta/",        # beta-tester harness; not part of recording
    "tests/scripts/",     # python unit tests of the page generators
    ".github/",           # CI wiring, except the recording pipeline below
)
REUSE_SAFE_SUFFIXES = (".md",)
# Files inside the safe prefixes that still force a re-render: these define
# the recording pipeline itself.
REUSE_UNSAFE_PATHS = {
    ".github/workflows/pr-preview.yml",
    ".github/workflows/scenarios-master.yml",
}

# Audit tolerance: with the pinned encoder settings, re-encoding identical
# frames is byte-identical after decode (PSNR inf), while even a few pixels
# of real change measured ~38 dB; 45 dB splits those with margin. If the CI
# image's ffmpeg/mesa ever drift between master's recording and the PR's,
# audits start failing loudly — the safe direction (forces re-rendering /
# fixing the safe list, never silently stale videos).
AUDIT_MIN_PSNR_DB = 45.0


def reuse_safe(path: str) -> bool:
    """True when a changed file provably cannot affect recorded pixels."""
    if path in REUSE_UNSAFE_PATHS:
        return False
    return path.startswith(REUSE_SAFE_PREFIXES) or path.endswith(REUSE_SAFE_SUFFIXES)


def commit_exists(ref: str, repo_root: Path) -> bool:
    return subprocess.run(["git", "cat-file", "-e", f"{ref}^{{commit}}"],
                          cwd=repo_root, capture_output=True).returncode == 0


def changed_files(a: str, b: str, repo_root: Path) -> list[str]:
    """Paths whose content differs between commits a and b (two-dot: the
    actual tree difference, not a merge-base diff)."""
    out = subprocess.run(["git", "diff", "--name-only", "--no-renames", a, b],
                         cwd=repo_root, check=True, capture_output=True, text=True).stdout
    return [line for line in out.splitlines() if line]


def plan_reuse(unchanged: list[str], manifest: dict, head: str, repo_root: Path,
               audit_sample: int) -> tuple[list[str], list[str], list[str]]:
    """Decides which of the PR's unchanged scenarios can reuse master's
    published videos. Returns (reused, audit, blockers): `audit` is a
    deterministic (seeded on the head sha) random sample of `reused` that
    shards re-record anyway and compare against master. Non-empty `blockers`
    (unsafe changed files, or an unusable manifest) means nothing is reused —
    deny by default."""
    commit = manifest.get("commit") or ""
    if not commit or not commit_exists(commit, repo_root):
        return [], [], [f"master manifest commit {commit[:10] or '(missing)'} not available locally"]
    diff = changed_files(commit, head, repo_root)
    unsafe = sorted(f for f in diff
                    if not f.startswith(SCENARIO_DIR + "/") and not reuse_safe(f))
    if unsafe:
        return [], [], unsafe
    diffset = set(diff)
    entries = manifest.get("scenarios") or {}
    reused = sorted(
        p for p in unchanged
        if p not in diffset  # identical content at the master commit and the head
        and (entries.get(p) or {}).get("ok")
        and (entries.get(p) or {}).get("have_video"))
    audit = sorted(random.Random(head).sample(reused, min(audit_sample, len(reused))))
    return reused, audit, []


def video_frame_count(path: Path) -> int:
    out = subprocess.run(
        ["ffprobe", "-v", "error", "-count_frames", "-select_streams", "v:0",
         "-show_entries", "stream=nb_read_frames",
         "-of", "default=nokey=1:noprint_wrappers=1", str(path)],
        check=True, capture_output=True, text=True).stdout.strip()
    return int(out)


def compare_videos(master: Path, fresh: Path) -> str:
    """Returns "" when the two videos are perceptually identical (same frame
    count, min per-frame PSNR >= AUDIT_MIN_PSNR_DB), else a problem string."""
    try:
        count_master, count_fresh = video_frame_count(master), video_frame_count(fresh)
    except (subprocess.CalledProcessError, ValueError) as e:
        return f"could not count frames ({e})"
    if count_master != count_fresh:
        return f"frame count differs (master {count_master}, this PR {count_fresh})"
    proc = subprocess.run(
        ["ffmpeg", "-loglevel", "info", "-i", str(master), "-i", str(fresh),
         "-lavfi", "psnr", "-f", "null", "-"], capture_output=True, text=True)
    match = re.search(r"PSNR.*\bmin:(inf|[0-9.]+)", proc.stderr)
    if proc.returncode != 0 or not match:
        return "could not compute PSNR: " + proc.stderr.strip()[-200:]
    if match.group(1) != "inf" and float(match.group(1)) < AUDIT_MIN_PSNR_DB:
        return (f"frames differ (min per-frame PSNR {match.group(1)} dB < "
                f"{AUDIT_MIN_PSNR_DB} dB floor)")
    return ""


def audit_reused_scenarios(paths: list[str], reuse: dict, runner: Path, repo_root: Path,
                           out: Path, server: Path | None) -> dict:
    """Re-records `paths` into out/audit/ and compares each team's video
    against master's published one. Returns {path: {"ok", "detail"}}; on
    success the fresh recording is deleted (the page links master's), on
    failure it is kept next to the downloaded master video as evidence."""
    audit_dir = out / "audit"
    results = record_videos(paths, runner, repo_root, audit_dir, server)
    audits = {}
    for path in paths:
        info = results[path]
        stem = info["stem"]
        if not info["ok"] or not info["have_video"]:
            audits[path] = {"ok": False,
                            "detail": "audit re-recording failed: " + info["detail"][:500]}
            continue
        problems = []
        videos = ["blue", "red"] + [f"{team}_panels" for team in info.get("panels", ())]
        for team in videos:
            fresh = audit_dir / stem / f"{team}.webm"
            master = audit_dir / stem / f"{team}.master.webm"
            url = f"{reuse['media_url']}/{stem}/{team}.webm"
            try:
                urllib.request.urlretrieve(url, master)
            except OSError as e:
                problems.append(f"{team}: could not fetch master video {url} ({e})")
                continue
            problem = compare_videos(master, fresh)
            if problem:
                problems.append(f"{team}: {problem}")
        if problems:
            audits[path] = {"ok": False, "detail": "; ".join(problems)}
        else:
            audits[path] = {"ok": True, "detail": ""}
            shutil.rmtree(audit_dir / stem, ignore_errors=True)
        status = "ok" if audits[path]["ok"] else "MISMATCH"
        print(f"[scenario-review] audit {path}: {status}", file=sys.stderr)
    return audits


def sanitized_stem(path: str) -> str:
    """Mirror of the runner's SanitizedStem: media directories are keyed by it."""
    return re.sub(r"[^A-Za-z0-9_-]", "_", Path(path).stem)


def record_videos(paths: list[str], runner: Path, repo_root: Path, media_dir: Path,
                  server: Path | None = None) -> dict:
    """Runs the visual runner with --video for each scenario; returns
    {path: {'stem', 'ok', 'detail'}}. A scenario whose script fails during
    playback still yields whatever video was captured before the failure.
    With `server`, the runner films each team's client against a real
    (test-control) server instead of an in-process game."""
    server_args = ["--server", str(server)] if server else []
    results = {}
    for path in paths:
        stem = sanitized_stem(path)
        with tempfile.TemporaryDirectory() as tmp:
            proc = subprocess.run(
                [str(runner), "--video", "--skip-goldens", *server_args, "--out-dir", tmp, path],
                cwd=repo_root, capture_output=True, text=True,
            )
            ok = proc.returncode == 0
            detail = "" if ok else (proc.stderr.strip() or proc.stdout.strip())
            src = Path(tmp) / stem
            have_video = False
            posters: list[str] = []
            panels: list[str] = []
            if src.is_dir():
                dest = media_dir / stem
                dest.mkdir(parents=True, exist_ok=True)
                for team in ("blue", "red"):
                    video = src / f"{team}.webm"
                    if video.is_file():
                        shutil.copy2(video, dest / f"{team}.webm")
                        if extract_poster(video, dest / f"{team}.jpg"):
                            posters.append(team)
                        have_video = True
                    # Docked panels recorded apart from the view (only for
                    # scenarios that show them, e.g. `render: {squad_panel: true}`).
                    panel_video = src / f"{team}_panels.webm"
                    if video.is_file() and panel_video.is_file():
                        shutil.copy2(panel_video, dest / f"{team}_panels.webm")
                        if extract_poster(panel_video, dest / f"{team}_panels.jpg"):
                            posters.append(f"{team}_panels")
                        panels.append(team)
                timing = src / "timing.json"
                if have_video and timing.is_file():
                    shutil.copy2(timing, dest / "timing.json")
            results[path] = {"stem": stem, "ok": ok, "have_video": have_video,
                             "posters": posters, "panels": panels, "detail": detail}
            status = "ok" if ok else "FAILED"
            print(f"[scenario-review] {path}: {status}", file=sys.stderr)
            if detail:
                print(detail, file=sys.stderr)
    return results


def write_baseline_meta(out: Path, head: str, repo_root: Path) -> None:
    """Record which master commit/run these scenario timings came from; PR pages
    fetch it (baseline.json) to say what they are compared against."""
    import datetime
    import os
    commit = subprocess.run(["git", "rev-parse", head], cwd=repo_root,
                            capture_output=True, text=True, check=True).stdout.strip()
    run_id = os.environ.get("GITHUB_RUN_ID", "")
    repo = os.environ.get("GITHUB_REPOSITORY", "")
    server = os.environ.get("GITHUB_SERVER_URL", "https://github.com")
    meta = {
        "commit": commit,
        "run_id": run_id,
        "run_url": f"{server}/{repo}/actions/runs/{run_id}" if run_id and repo else "",
        "timestamp": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    }
    (out / "baseline.json").write_text(json.dumps(meta, indent=2) + "\n")


def write_reuse_manifest(out: Path, head: str, repo_root: Path, results: dict) -> None:
    """Master runs publish manifest.json next to the page: the commit the
    videos were recorded at plus each scenario's outcome, so PR plans know
    which videos exist and what they can be compared against (issue #474)."""
    commit = subprocess.run(["git", "rev-parse", head], cwd=repo_root,
                            capture_output=True, text=True, check=True).stdout.strip()
    scenarios = {}
    for path, info in sorted(results.items()):
        entry = {"stem": info["stem"], "ok": info["ok"], "have_video": info["have_video"]}
        # Teams with a separate docked-panels video (<team>_panels.webm).
        if info.get("panels"):
            entry["panels"] = list(info["panels"])
        scenarios[path] = entry
    manifest = {"commit": commit, "scenarios": scenarios}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


def parse_shard(text: str) -> tuple[int, int]:
    try:
        i, n = (int(x) for x in text.split("/"))
    except ValueError:
        raise argparse.ArgumentTypeError("expected i/N, e.g. 0/4") from None
    if n < 1 or not 0 <= i < n:
        raise argparse.ArgumentTypeError("need N >= 1 and 0 <= i < N")
    return i, n


def shard_slice(paths: list[str], index: int, count: int) -> list[str]:
    """Deterministic round-robin partition of the sorted scenario list."""
    return sorted(paths)[index::count]


def plan_shards(count: int, target_per_shard: int, max_shards: int) -> int:
    """Shard count = clamp(ceil(count / target), 1, max); 0 when nothing to record."""
    if count <= 0:
        return 0
    return max(1, min(max_shards, -(-count // max(1, target_per_shard))))


PASSES = (("local", "Local", "in-process scenario_tests"),
          ("network", "Network", "net_scenario_tests: real server over loopback"),
          ("recording", "Recording", "video recording pass (--video --server)"))


def failure_lines(text: str) -> str:
    """The runner's `FAIL <scenario>...` blocks (the FAIL line plus its indented
    continuation lines) out of its full output; the whole text if none."""
    out, keep = [], False
    for line in text.splitlines():
        if line.startswith("FAIL"):
            keep = True
        elif not line.startswith((" ", "\t")):
            keep = False
        if keep:
            out.append(line)
    return "\n".join(out) if out else text.strip()


def load_pass_results(path: Path | None) -> dict | None:
    """{stem: {'status', 'messages'}} from a runner's --results-json file;
    None when the file was not given or is missing (that pass didn't run)."""
    if path is None or not path.is_file():
        if path is not None:
            print(f"[scenario-review] no pass results at {path}", file=sys.stderr)
        return None
    doc = json.loads(path.read_text())
    return {r["stem"]: {"status": r["status"], "messages": r.get("messages", [])}
            for r in doc.get("results", [])}


def scenario_passes(stem: str, info: dict | None, passes: dict) -> dict:
    """Per-pass {'status': pass|fail|skip|notrun, 'messages'} for one scenario.
    `passes` maps local/network to load_pass_results() output (or None)."""
    out = {}
    for key in ("local", "network"):
        table = passes.get(key)
        out[key] = (table or {}).get(stem, {"status": "notrun", "messages": []})
    if info is None:
        out["recording"] = {"status": "notrun", "messages": []}
    elif info["ok"]:
        out["recording"] = {"status": "pass", "messages": []}
    else:
        out["recording"] = {"status": "fail",
                            "messages": [failure_lines(info.get("detail", ""))
                                         or "the runner failed without output"]}
    return out


def pills_html(results: dict) -> str:
    """Local / Network / Recording pills; a failed one expands to its messages."""
    marks = {"pass": "✓ pass", "fail": "✗ fail", "skip": "– skipped", "notrun": "not run"}
    out = ['<div class="pills">']
    for key, label, what in PASSES:
        r = results[key]
        status = r["status"] if r["status"] in marks else "notrun"
        text = f"{label}: {marks[status]}"
        msg = "\n".join(r.get("messages") or [])
        title = html.escape(what + (f" — {msg}" if msg else ""), quote=True)
        if status == "fail":
            out.append(f'<details class="pill fail" data-pass="{key}" title="{title}">'
                       f'<summary>{html.escape(text)} ▾</summary>'
                       f'<pre class="fail-detail">{html.escape(msg)}</pre></details>')
        else:
            out.append(f'<span class="pill {status}" data-pass="{key}" title="{title}">'
                       f'{html.escape(text)}</span>')
    out.append("</div>")
    return "".join(out)


def missing_results(paths: list[str]) -> dict:
    """Placeholder results for scenarios whose shard never reported (failed,
    timed out, cancelled), so the page lists them as failed with no video."""
    return {p: {"stem": Path(p).stem, "ok": False, "have_video": False,
                "detail": "shard did not report"} for p in paths}


def scenario_entry(path: str, info: dict | None,
                   breakdown: tuple[str, str] | None = None,
                   tags: list[str] | None = None,
                   reuse: dict | None = None,
                   passes: dict | None = None) -> str:
    description, breakdown = breakdown or ("", "")
    name = html.escape(Path(path).stem)
    if info is None:  # Deleted: nothing to render.
        return (f'<div class="scenario"><h3>{name}</h3>'
                f'<div class="path">{html.escape(path)}</div></div>')
    stem = html.escape(info["stem"])
    # Reused scenarios (issue #474) embed master's published videos instead of
    # a fresh recording; data-media points the page JS at the same directory
    # for timing.json.
    reused = bool(info.get("reused")) and bool(reuse and reuse.get("baseline_url"))
    media = f'{reuse["baseline_url"]}/media/{stem}' if reused else f"media/{stem}"
    media_attr = f' data-media="{html.escape(media, quote=True)}"' if reused else ""
    classes = "scenario has-video" if info["have_video"] else "scenario"
    tag_list = tags or []
    tag_html = "".join(f'<span class="tag">{html.escape(t)}</span>' for t in tag_list)
    lines = [f'<div class="{classes}" data-stem="{stem}"{media_attr} '
             f'data-name="{html.escape(name.lower(), quote=True)}" '
             f'data-tags="{html.escape(" ".join(tag_list), quote=True)}"><h3>{name}</h3>'
             f'<div class="path">{html.escape(path)}'
             f'<span class="tags">{tag_html}</span></div>']
    if description:
        lines.append(f'<p class="description">{html.escape(description)}</p>')
    pass_results = scenario_passes(info["stem"], info, passes or {})
    lines.append(pills_html(pass_results))
    if reused:
        link = html.escape(reuse["baseline_url"] + "/", quote=True)
        sha = html.escape(str(reuse.get("commit", ""))[:7])
        lines.append(f'<p class="note reuse">♻ Unchanged — video reused from '
                     f'<a href="{link}">master</a> @ {sha} (not re-rendered for this PR).</p>')
    if not info["ok"]:
        note = "scenario script failed during visual playback"
        if info["have_video"]:
            note += "; video below stops at the failing step"
        lines.append(f'<p class="note">⚠ {html.escape(note)}.</p>')
        detail = pass_results["recording"]["messages"][0]
        lines.append(f'<pre class="note fail-detail">{html.escape(detail)}</pre>')
    if info["have_video"] or breakdown:
        lines.append('<div class="panes">')
        if info["have_video"]:
            def poster(name: str) -> str:
                return (f' poster="media/{stem}/{name}.jpg"'
                        if name in info.get("posters", ()) else "")
            src = html.escape(media, quote=True)
            for team in ("blue", "red"):
                # The team's docked panels (squad / figure cards), recorded
                # apart from the view so they never cover it, sit right under it.
                panels = (f'<video class="panels" muted playsinline preload="metadata"'
                          f'{poster(team + "_panels")} src="{src}/{team}_panels.webm"></video>'
                          if team in info.get("panels", ()) else "")
                lines.append(
                    f'<figure class="pane {team}"><figcaption>{team.capitalize()} view'
                    f'</figcaption><video muted playsinline preload="metadata"{poster(team)} '
                    f'src="{src}/{team}.webm"></video>{panels}</figure>')
        if breakdown:
            lines.append('<figure class="pane breakdown"><figcaption>Script'
                         f'</figcaption>{breakdown}</figure>')
        lines.append("</div>")
    if info["have_video"]:
        lines.append(
            '<div class="transport">'
            '<button class="playpause" aria-label="Play/pause both views">▶</button>'
            '<input class="seek" type="range" min="0" max="1000" value="0" step="1" '
            'aria-label="Seek both views">'
            '<span class="clock">0:00 / 0:00</span></div>'
            '<div class="frametimes" hidden><canvas class="fps" role="img" aria-label="Per-frame '
            'render time in ms over video time (this PR in green, master baseline in red), '
            'with action markers"></canvas>'
            '<canvas class="mem" hidden role="img" aria-label="Resident memory in MiB over '
            'video time: client process in blue on the left axis, server process in purple '
            'on the right axis, with action markers (master overlaid dashed in red/orange)"></canvas>'
            '<p class="note baseline-note" hidden></p></div>')
    else:
        lines.append('<p class="note">⚠ No video could be recorded.</p>')
    lines.append("</div>")
    return "\n".join(lines)


def build_section(title: str, paths: list[str], results: dict | None,
                  breakdowns: dict[str, tuple[str, str] | None] | None = None,
                  passes: dict | None = None,
                  tags: dict[str, list[str]] | None = None,
                  hide_empty: bool = False,
                  reuse: dict | None = None) -> str:
    if hide_empty and not paths:
        return ""
    body = [f'<div class="group"><h2>{html.escape(title)} '
            f'<span class="count">({len(paths)})</span></h2>']
    if not paths:
        body.append('<p class="empty">None.</p>')
    for path in sorted(paths):
        if results is None:
            body.append(scenario_entry(path, None))
        else:
            body.append(scenario_entry(path, results.get(path),
                                       (breakdowns or {}).get(path),
                                       (tags or {}).get(path), reuse, passes))
    body.append("</div>")
    return "\n".join(body)


def write_summary(paths: list[str], results: dict, passes: dict) -> None:
    """Per-pass failure counts (stderr, plus the GitHub job summary when run
    in Actions), so a run's failed playbacks show up without opening the page."""
    import os
    rows = []
    for key, label, _ in PASSES:
        failed = []
        ran = 0
        for path in paths:
            r = scenario_passes(Path(path).stem, results.get(path), passes)[key]
            ran += r["status"] in ("pass", "fail")
            if r["status"] == "fail":
                failed.append(Path(path).stem)
        rows.append((label, ran, failed))
    lines = ["### Gameplay scenario passes", "", "| pass | ran | failed |", "|---|---|---|"]
    for label, ran, failed in rows:
        names = ", ".join(f"`{n}`" for n in failed)
        lines.append(f"| {label} | {ran}/{len(paths)} | {len(failed)}"
                     f"{' — ' + names if names else ''} |")
    text = "\n".join(lines) + "\n"
    print(text, file=sys.stderr)
    summary = os.environ.get("GITHUB_STEP_SUMMARY")
    if summary:
        try:
            with open(summary, "a") as f:
                f.write(text)
        except OSError as e:
            print(f"[scenario-review] could not write the job summary: {e}", file=sys.stderr)


def category_of(tags: list[str]) -> str:
    """First category (in page order) among a scenario's tags."""
    return next(c for c in CATEGORY_TAGS if c in tags)


def build_tabs(changes: dict[str, list[str]], results: dict,
               breakdowns: dict, tags: dict[str, list[str]], passes: dict,
               unchanged_label: str = "Unchanged",
               reuse: dict | None = None) -> str:
    """One tab per category (a scenario with several category tags lives in
    the first, in page order); inside, new/modified/unchanged groups. The
    first tab holding new or modified scenarios starts selected."""
    cats = []
    for cat, title in CATEGORIES:
        groups = [[p for p in changes[kind] if category_of(tags[p]) == cat]
                  for kind in ("A", "M", "U")]
        if any(groups):
            cats.append((cat, title, groups))
    if not cats:
        return ""
    selected = next((c for c, _, (a, m, _u) in cats if a or m), cats[0][0])
    buttons, panels = [], []
    for cat, title, (a, m, u) in cats:
        on = cat == selected
        changed = len(a) + len(m)
        badge = f'<span class="badge">{changed} changed</span>' if changed else ""
        buttons.append(
            f'<button class="tab" type="button" role="tab" id="tab-{cat}" '
            f'aria-controls="panel-{cat}" aria-selected="{"true" if on else "false"}" '
            f'tabindex="{0 if on else -1}">{html.escape(title)} '
            f'<span class="count">({len(a) + len(m) + len(u)})</span>{badge}</button>')
        panels.append(f'<div role="tabpanel" id="panel-{cat}" '
                      f'aria-labelledby="tab-{cat}"{"" if on else " hidden"}>')
        for label, group in (("New", a), ("Modified", m), (unchanged_label, u)):
            panels.append(build_section(f"{label} scenarios", group, results,
                                        breakdowns, passes, tags, hide_empty=True,
                                        reuse=reuse))
        panels.append("</div>")
    return "\n".join([
        '<div class="tabs" role="tablist" aria-label="Scenario category">',
        *buttons, "</div>",
        '<p class="empty" id="no-match" hidden>No scenarios match the filter.</p>',
        *panels])


def build_filters(tags: dict[str, list[str]]) -> str:
    counts: dict[str, int] = {}
    for t in tags.values():
        for x in set(t):
            counts[x] = counts.get(x, 0) + 1
    order = CATEGORY_TAGS + sorted(t for t in counts if t not in CATEGORY_TAGS)
    chips = "".join(
        f'<button class="chip" type="button" aria-pressed="false" '
        f'data-tag="{html.escape(t, quote=True)}">{html.escape(t)} ({counts[t]})</button>'
        for t in order if t in counts)
    return ('<div class="filters"><input type="search" id="scenario-search" '
            'placeholder="Search scenario name" aria-label="Search scenario name">'
            f'{chips}</div>')


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", help="Base ref/sha of the PR (not with --master)")
    parser.add_argument("--head", help="Head ref/sha of the PR (default HEAD with --master)")
    parser.add_argument("--master", action="store_true",
                        help="Publish the master baseline page: no base/head diff, "
                             "every scenario at --head (default HEAD) is 'unchanged'")
    parser.add_argument("--runner", type=Path,
                        help="Path to the built tactics_visual_tests binary "
                             "(required unless --collect)")
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument("--shard", type=parse_shard, metavar="i/N",
                      help="Record only slice i of N (0-based); writes "
                           "shard-<i>.json instead of the page")
    mode.add_argument("--plan", action="store_true",
                      help="Print the CI shard matrix as JSON "
                           '({"count": N, "shard": [0..N-1]}) and exit')
    mode.add_argument("--collect", action="store_true",
                      help="Build the page from shard-*.json + media/ already "
                           "present in --out; fails if a shard is missing")
    parser.add_argument("--allow-missing", action="store_true",
                        help="--collect: scenarios without shard results are listed "
                             "as failed instead of aborting (master publishes what "
                             "succeeded)")
    parser.add_argument("--plan-out", type=Path,
                        help="--plan: also write the full plan (classification, "
                             "record/reuse/audit sets) as JSON for --plan-file")
    parser.add_argument("--plan-file", type=Path,
                        help="--shard/--collect: take the classification and the "
                             "record/reuse/audit sets from a --plan-out file "
                             "instead of git (shard jobs then need no history)")
    parser.add_argument("--reuse-manifest", type=Path,
                        help="--plan: master's published manifest.json; enables "
                             "reusing master's videos for unchanged scenarios "
                             "when the whole diff against its commit is on the "
                             "known-safe list (issue #474)")
    parser.add_argument("--reuse-url",
                        help="--plan: absolute URL of the published master "
                             "scenario page (required with --reuse-manifest; "
                             "audits download master's videos from <url>/media)")
    parser.add_argument("--no-reuse", action="store_true",
                        help="--plan: record everything (force a full re-render)")
    parser.add_argument("--audit-sample", type=int, default=2,
                        help="--plan: how many reused scenarios to re-record "
                             "anyway and compare against master's videos")
    parser.add_argument("--target-per-shard", type=int, default=3,
                        help="--plan: scenarios per shard to aim for")
    parser.add_argument("--max-shards", type=int, default=18,
                        help="--plan: upper bound on the shard count")
    parser.add_argument("--out", type=Path,
                        help="Output directory for index.html + media/")
    parser.add_argument("--server", type=Path, default=None,
                        help="tbgwaf_server_testctl binary: film through a real server")
    parser.add_argument("--check-tags", action="store_true",
                        help="Only verify every scenario YAML has a category tag")
    parser.add_argument("--repo-root", type=Path, default=Path.cwd())
    parser.add_argument("--baseline-url", default="",
                        help="URL (relative to the page) of the published master "
                             "scenario page (holds media/<scenario>/timing.json and "
                             "baseline.json); overlays master's frame time and memory "
                             "on the PR's charts")
    parser.add_argument("--performance-url", default="../../../performance/",
                        help="URL of the published Performance suite report")
    parser.add_argument("--local-results", type=Path, default=None,
                        help="tactics_scenario_tests --results-json output: the "
                             "per-scenario 'Local' pill (absent => 'not run')")
    parser.add_argument("--network-results", type=Path, default=None,
                        help="tactics_net_scenario_tests --results-json output: the "
                             "per-scenario 'Network' pill (absent => 'not run')")
    parser.add_argument("--hud-url", default="",
                        help="URL of the PR's HUD test review page (omitted from the "
                             "nav when empty, e.g. on master)")
    args = parser.parse_args()
    plan_doc = json.loads(args.plan_file.read_text()) if args.plan_file else None
    if args.master:
        args.head = args.head or "HEAD"
        if args.base:
            parser.error("--base cannot be combined with --master")
    elif plan_doc:
        args.base, args.head = plan_doc["base"], plan_doc["head"]
    elif not (args.base and args.head):
        parser.error("--base and --head are required unless --master or --plan-file")
    if args.reuse_manifest and not args.reuse_url:
        parser.error("--reuse-manifest requires --reuse-url")
    if not args.plan and not args.check_tags and args.out is None:
        parser.error("--out is required unless --plan")
    if (not args.plan and not args.check_tags and not args.collect
            and args.runner is None):
        parser.error("--runner is required unless --collect")

    if plan_doc:
        # The plan job already classified against git; shard/collect jobs run
        # on shallow checkouts and take everything from the plan file.
        changes = plan_doc["changes"]
        all_paths = changes["A"] + changes["M"] + changes["U"]
    else:
        if args.master:
            changes = {"A": [], "M": [], "D": []}
        else:
            changes = classify_changes(args.base, args.head, args.repo_root)
        all_paths = list_scenario_paths(args.head, args.repo_root)
        changed_paths = set(changes["A"]) | set(changes["M"])
        changes["U"] = [p for p in all_paths if p not in changed_paths]

    tags = load_tags(all_paths, args.repo_root)
    errors = check_tags(tags)
    if errors:
        print("[scenario-review] missing category tags:\n  " + "\n  ".join(errors),
              file=sys.stderr)
        return 1
    if args.check_tags:
        print(f"[scenario-review] {len(tags)} scenarios tagged OK", file=sys.stderr)
        return 0

    if args.plan:
        renderable = changes["A"] + changes["M"] + changes["U"]
        reused, audit, reuse_meta = [], [], None
        if args.reuse_manifest and not args.no_reuse:
            manifest = json.loads(args.reuse_manifest.read_text())
            reused, audit, blockers = plan_reuse(changes["U"], manifest, args.head,
                                                 args.repo_root, args.audit_sample)
            if blockers:
                shown = ", ".join(blockers[:10]) + (" …" if len(blockers) > 10 else "")
                print(f"[scenario-review] reuse disabled (not on the safe list, "
                      f"or no usable baseline): {shown}", file=sys.stderr)
            if reused:
                entries = manifest.get("scenarios") or {}
                reuse_meta = {"commit": manifest["commit"],
                              "media_url": args.reuse_url.rstrip("/") + "/media",
                              # Which reused scenarios master recorded panel videos for.
                              "panels": {p: (entries.get(p) or {}).get("panels", [])
                                         for p in reused
                                         if (entries.get(p) or {}).get("panels")}}
                print(f"[scenario-review] reusing {len(reused)} unchanged scenario "
                      f"video(s) from master @ {manifest['commit'][:10]} "
                      f"(auditing {len(audit)})", file=sys.stderr)
        reused_set = set(reused)
        record = [p for p in renderable if p not in reused_set]
        n = plan_shards(len(record) + len(audit),
                        args.target_per_shard, args.max_shards)
        if args.plan_out:
            args.plan_out.write_text(json.dumps(
                {"base": args.base, "head": args.head, "changes": changes,
                 "record": record, "audit": audit, "reused": reused,
                 "reuse": reuse_meta, "shards": n}, indent=2) + "\n")
        print(json.dumps({"count": n, "shard": list(range(n)),
                          "recorded": len(record) + len(audit),
                          "reused": len(reused)}))
        return 0

    args.out.mkdir(parents=True, exist_ok=True)
    media_dir = args.out / "media"

    renderable = changes["A"] + changes["M"] + changes["U"]
    reused = plan_doc["reused"] if plan_doc else []
    reuse_meta = (plan_doc or {}).get("reuse")
    server = args.server.resolve() if args.server else None
    audits: dict = {}
    if args.collect:
        results = {}
        for f in sorted(args.out.glob("shard-*.json")):
            shard = json.loads(f.read_text())
            results.update(shard["results"] if "results" in shard else shard)
            audits.update(shard.get("audit") or {})
        expected = plan_doc["record"] if plan_doc else renderable
        missing = [p for p in expected if p not in results]
        if missing and not args.allow_missing:
            print(f"[scenario-review] no shard results for: {missing}", file=sys.stderr)
            return 1
        if missing:
            print(f"[scenario-review] no shard results for (marked failed): {missing}",
                  file=sys.stderr)
        results.update(missing_results(missing))
        # Reused scenarios were not recorded: the page embeds master's videos.
        for p in reused:
            results[p] = {"stem": sanitized_stem(p), "ok": True, "have_video": True,
                          "detail": "", "reused": True,
                          "panels": ((reuse_meta or {}).get("panels") or {}).get(p, [])}
    elif args.shard:
        index, count = args.shard
        if plan_doc:
            audit_set = set(plan_doc["audit"])
            tasks = shard_slice(plan_doc["record"] + plan_doc["audit"], index, count)
            to_record = [p for p in tasks if p not in audit_set]
            to_audit = [p for p in tasks if p in audit_set]
        else:
            to_record = shard_slice(renderable, index, count)
            to_audit = []
        results = record_videos(to_record, args.runner.resolve(), args.repo_root,
                                media_dir, server)
        shard_audits = (audit_reused_scenarios(to_audit, plan_doc["reuse"],
                                               args.runner.resolve(), args.repo_root,
                                               args.out, server)
                        if to_audit else {})
        (args.out / f"shard-{index}.json").write_text(
            json.dumps({"results": results, "audit": shard_audits}))
        print(f"[scenario-review] shard {index}/{count}: {len(results)} scenarios, "
              f"{len(shard_audits)} audit(s)", file=sys.stderr)
        for path, a in shard_audits.items():
            if not a["ok"]:
                print(f"::error::reuse audit mismatch for {path}: {a['detail']}")
        return 0
    else:
        results = record_videos(renderable, args.runner.resolve(), args.repo_root,
                                media_dir, server)
    breakdowns = build_breakdowns(renderable, args.repo_root)
    passes = {"local": load_pass_results(args.local_results),
              "network": load_pass_results(args.network_results)}

    page_reuse = None
    if reused and reuse_meta:
        page_reuse = {"baseline_url": args.baseline_url, "commit": reuse_meta["commit"]}

    if args.master:
        sections = build_tabs(changes, results, breakdowns, tags, passes, unchanged_label="All")
    elif not any(changes.values()):
        sections = '<p class="empty">This PR does not touch any gameplay scenarios.</p>'
    else:
        sections = "\n".join([
            build_tabs(changes, results, breakdowns, tags, passes, reuse=page_reuse),
            build_section("Deleted scenarios", changes["D"], None),
        ])

    notes = []
    failed_audits = {p: a["detail"] for p, a in sorted(audits.items()) if not a["ok"]}
    if failed_audits:
        what = "; ".join(f"{html.escape(p)}: {html.escape(d)}"
                         for p, d in failed_audits.items())
        notes.append('<p class="note">⚠ Reuse audit failed — a re-rendered sample did '
                     'not match master\'s published video, so the reused videos on '
                     'this page may be stale. Fix the safe list '
                     '(scripts/generate_scenario_review_page.py) or apply the '
                     '<code>preview-full-rerender</code> label and re-run the '
                     f'workflow to force a full re-render. Details: {what}</p>')
    if page_reuse:
        link = html.escape(args.baseline_url + "/", quote=True)
        sha = html.escape(page_reuse["commit"][:7])
        audited = len(plan_doc["audit"]) if plan_doc else 0
        audit_note = (f", {audited} of them re-rendered and verified against master"
                      if audited else "")
        notes.append(f'<p class="note reuse">♻ {len(reused)} unchanged scenario(s) '
                     f'reuse the videos recorded on <a href="{link}">master</a> @ '
                     f'{sha}{audit_note}; '
                     f'{len(plan_doc["record"]) if plan_doc else 0} scenario(s) were '
                     're-recorded for this PR.</p>')
    sections = "\n".join(notes + [sections])

    if args.collect and plan_doc:
        (args.out / "reuse-summary.json").write_text(json.dumps(
            {"recorded": len(plan_doc["record"]), "reused": len(reused),
             "audited": len(plan_doc["audit"]), "audit_failures": failed_audits,
             "commit": (reuse_meta or {}).get("commit", "")}, indent=2) + "\n")
    if args.master:
        write_baseline_meta(args.out, args.head, args.repo_root)
        write_reuse_manifest(args.out, args.head, args.repo_root, results)
    (args.out / "index.html").write_text(
        PAGE_TEMPLATE.format(intro=(MASTER_INTRO if args.master else PR_INTRO)
                             .format(scenario_dir=SCENARIO_DIR),
                             game_url="../",
                             sections=sections,
                             filters=build_filters(tags) if any(changes.values()) else "",
                             page_js=PAGE_JS,
                             baseline_url=html.escape(args.baseline_url, quote=True),
                             performance_url=html.escape(args.performance_url, quote=True),
                             hud_link=(f' · <a href="{html.escape(args.hud_url, quote=True)}">'
                                       'HUD test review &rarr;</a>' if args.hud_url else "")))
    print(f"[scenario-review] wrote {args.out / 'index.html'} "
          f"({len(changes['A'])} new, {len(changes['M'])} modified, "
          f"{len(changes['U'])} unchanged ({len(reused)} reused from master), "
          f"{len(changes['D'])} deleted)", file=sys.stderr)
    write_summary(renderable, results, passes)
    if failed_audits:
        # Distinct exit code: the page (with its warning banner) was written
        # and can still be published, but the job must end up red.
        for path, detail in failed_audits.items():
            print(f"::error::reuse audit mismatch for {path}: {detail}")
        return 4
    # Video failures are surfaced on the page itself; the page build only
    # fails if git classification failed (raised above).
    return 0


if __name__ == "__main__":
    sys.exit(main())
