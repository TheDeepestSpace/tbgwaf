#!/usr/bin/env python3
"""Builds the PR integration-scenario review page.

tactics_integration_visual films every tests/integration/*.yaml scenario
with one video per app ("actor": alice, bob, ...) and writes
<media>/<stem>/{<actor>.webm, timeline.json}. This script turns those
directories into one static page: per scenario, a sidebar of the steps
(`Click "New Game"`, `Make a move, commit, watch the round`, `Then round is
2`, ...) next to a carousel of the actors' videos (one large, the rest as
thumbnails; any number of actors), all driven by one transport, plus charts
of render FPS, memory and network traffic per second over the same clock.

  --plan       print the CI matrix: {"scenario": [stems...], "count": N}
  --out DIR    build DIR/index.html (and DIR/results.json) from the filmed
               scenarios in DIR/media

Pass/fail: a scenario passes iff its timeline.json says "passed": true, which
tactics_integration_visual writes from the same failure list that decides its
--strict exit status (the integration_video and integration_visual_tests
gates); a scenario without a timeline ("not filmed") fails. `verdict()` is the
only place this page decides it. The page is stamped with the commit it was
built for and, given --repo/--pr, warns in the browser when the PR head has
moved on (its results are then stale: check CI for the new head).

No dependencies beyond the standard library.
"""

import argparse
import html
import json
import os
import subprocess
import sys
from pathlib import Path

SCENARIO_DIR = "tests/integration"


def list_stems(repo_root: Path) -> list[str]:
    return sorted(p.stem for p in (repo_root / SCENARIO_DIR).glob("*.yaml"))


def classify(base: str, head: str, repo_root: Path) -> dict[str, str]:
    """{stem: 'new'|'changed'} for scenario YAMLs touched base...head.
    Anything absent is pre-existing."""
    r = subprocess.run(
        ["git", "-c", "safe.directory=*", "diff", "--name-status", "--no-renames",
         f"{base}...{head}", "--", f"{SCENARIO_DIR}/*.yaml"],
        cwd=repo_root, capture_output=True, text=True)
    if r.returncode != 0:
        # Pills are decoration: never fail the publish over them.
        print(f"warning: git diff failed ({r.returncode}): {r.stderr.strip()}",
              file=sys.stderr)
        return {}
    out = r.stdout
    kinds = {}
    for line in out.splitlines():
        status, _, path = line.partition("\t")
        if status[:1] == "A":
            kinds[Path(path).stem] = "new"
        elif status[:1] == "M":
            kinds[Path(path).stem] = "changed"
    return kinds


PASS, FAIL, NOT_FILMED = "pass", "fail", "not filmed"


def verdict(tl: dict | None) -> str:
    """The page's one pass/fail rule: the runner's own verdict, nothing else."""
    if tl is None:
        return NOT_FILMED
    return PASS if tl.get("passed") is True else FAIL


def badge(v: str) -> str:
    return f'<span class="status {"pass" if v == PASS else "fail"}">{v}</span>'


def pill(kind: str | None) -> str:
    return f'<span class="pill {kind}">{kind}</span>' if kind else ""


PAGE = """<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>Integration scenario review</title>
<style>
  :root {{ --surface: #1a1d22; --page: #14161a; --line: #3a3f47; --ink: #e8e8e8;
          --muted: #8a919c; --soft: #b8c0cc; }}
  body {{ font-family: system-ui, sans-serif; margin: 2rem auto; max-width: 1500px;
         padding: 0 1rem; background: var(--page); color: var(--ink); }}
  h1 {{ font-size: 1.5rem; }}
  a {{ color: #7fb0f0; }}
  .toc {{ display: flex; flex-wrap: wrap; gap: 0.5rem; padding: 0; list-style: none; }}
  .toc a {{ display: inline-flex; gap: 0.4rem; align-items: center; padding: 0.3rem 0.6rem;
           border: 1px solid var(--line); border-radius: 4px; text-decoration: none;
           color: var(--ink); background: var(--surface); }}
  .status {{ font-size: 0.75rem; font-weight: 600; padding: 0.05rem 0.4rem; border-radius: 3px; }}
  .status.pass {{ background: #0f3d1c; color: #9fe0ae; }}
  .status.fail {{ background: #4a1616; color: #ffb3b3; }}
  .pill {{ font-size: 0.7rem; font-weight: 700; text-transform: uppercase; letter-spacing: 0.04em;
          padding: 0.05rem 0.45rem; border-radius: 999px; }}
  .pill.new {{ background: #0f3d1c; color: #9fe0ae; }}
  .pill.changed {{ background: #4a3a0c; color: #f0d27a; }}
  .pill.existing {{ background: #262b33; color: var(--muted); }}
  .scenario {{ margin: 2rem 0 3rem; border-top: 1px solid var(--line); padding-top: 1rem; }}
  .scenario h2 {{ display: flex; gap: 0.6rem; align-items: center; margin: 0 0 0.3rem; }}
  .scenario .path {{ color: var(--muted); font-size: 0.85rem; font-family: monospace; }}
  .description {{ color: var(--soft); max-width: 100ch; margin: 0.4rem 0 0.8rem; }}
  .failures {{ background: #2a1414; border: 1px solid #6a2a2a; color: #ffc9c9; padding: 0.5rem 0.8rem;
              white-space: pre-wrap; font-family: monospace; font-size: 0.85rem; }}
  .layout {{ display: grid; grid-template-columns: minmax(260px, 340px) 1fr; gap: 1rem;
            align-items: start; }}
  @media (max-width: 900px) {{ .layout {{ grid-template-columns: 1fr; }} }}
  .steps {{ border: 1px solid var(--line); background: var(--surface); max-height: 78vh;
           overflow-y: auto; font-size: 0.88rem; padding: 0.3rem; position: sticky; top: 0.5rem; }}
  .step {{ display: grid; grid-template-columns: 2.6rem 1fr auto; gap: 0.3rem; padding: 0.25rem 0.35rem;
          border-radius: 4px; cursor: pointer; align-items: baseline; }}
  .step:hover {{ background: #262b33; }}
  .step.active {{ background: #2c3a55; box-shadow: inset 0 0 0 1px #4a6da8; }}
  .step.failed {{ box-shadow: inset 3px 0 0 #eb6263; }}
  .step .kw {{ color: var(--muted); font-size: 0.7rem; text-transform: uppercase; letter-spacing: 0.05em; }}
  .step.then .text {{ color: var(--soft); }}
  .step .wall {{ color: var(--muted); font-size: 0.72rem; font-variant-numeric: tabular-nums; }}
  .chip {{ display: inline-flex; align-items: center; gap: 0.25rem; font-weight: 600; margin-right: 0.3rem; }}
  .dot {{ width: 0.6rem; height: 0.6rem; border-radius: 50%; display: inline-block; flex: none; }}
  .actors {{ display: grid; grid-template-columns: repeat(4, 1fr); gap: 0.5rem; }}
  .actor {{ margin: 0; cursor: pointer; border: 2px solid transparent; border-radius: 4px;
           background: #000; position: relative; grid-column: span 1; order: 1; }}
  .actor.stage {{ grid-column: span 4; order: 0; cursor: default; }}
  .actors.multi .actor.stage {{ grid-column: span 2; }}
  .actor.acting:not(.stage) {{ border-color: var(--actor); }}
  .actor video {{ width: 100%; display: block; aspect-ratio: 16 / 9; background: #000; }}
  .actor figcaption {{ background: var(--surface); padding: 0.15rem 0.45rem; font-size: 0.8rem;
                      display: flex; gap: 0.3rem; align-items: center; }}
  .actor.stage figcaption {{ font-size: 0.95rem; }}
  .actors.multi .actor.stage figcaption {{ font-size: 0.85rem; }}
  .actor .acting-tag {{ display: none; color: var(--muted); font-weight: normal; }}
  .actor.acting .acting-tag {{ display: inline; }}
  .transport {{ display: flex; align-items: center; gap: 0.6rem; margin-top: 0.6rem; flex-wrap: wrap; }}
  .transport button {{ background: #262b33; color: var(--ink); border: 1px solid var(--line);
                      border-radius: 4px; min-width: 2.4rem; height: 1.9rem; cursor: pointer; }}
  .transport input[type="range"] {{ flex: 1; min-width: 160px; }}
  .transport .clock {{ font-family: monospace; font-size: 0.85rem; color: var(--muted); }}
  .transport label {{ color: var(--soft); font-size: 0.85rem; display: flex; gap: 0.3rem; align-items: center; }}
  .now {{ margin-top: 0.4rem; color: var(--soft); min-height: 1.3em; }}
  .metrics {{ display: grid; grid-template-columns: 1fr; gap: 1rem; margin-top: 1.2rem; }}
  .chart h3 {{ font-size: 0.95rem; margin: 0 0 0.2rem; }}
  .chart .sub {{ color: var(--muted); font-size: 0.78rem; margin: 0 0 0.3rem; }}
  .legend {{ display: flex; flex-wrap: wrap; gap: 0.3rem 0.9rem; font-size: 0.8rem; color: var(--soft);
            margin-bottom: 0.3rem; }}
  .legend .sw {{ display: inline-block; width: 1.4rem; height: 0; border-top: 2px solid; vertical-align: middle;
                margin-right: 0.3rem; }}
  .legend .sw.dash {{ border-top-style: dashed; }}
  .plot {{ position: relative; }}
  .plot canvas {{ width: 100%; height: 190px; display: block; background: var(--surface);
                 border: 1px solid var(--line); cursor: crosshair; }}
  .tip {{ position: absolute; pointer-events: none; background: #0d0f12; border: 1px solid var(--line);
         padding: 0.3rem 0.5rem; font-size: 0.78rem; white-space: nowrap; display: none; z-index: 2; }}
  .tip .row {{ display: flex; gap: 0.4rem; align-items: center; }}
  details.table {{ margin-top: 0.8rem; }}
  details.table summary {{ cursor: pointer; color: var(--soft); }}
  table {{ border-collapse: collapse; font-size: 0.8rem; margin-top: 0.4rem; }}
  th, td {{ border-bottom: 1px solid var(--line); padding: 0.2rem 0.5rem; text-align: right;
           font-variant-numeric: tabular-nums; }}
  th:first-child, td:first-child, th:nth-child(2), td:nth-child(2) {{ text-align: left; }}
  .empty {{ color: var(--muted); font-style: italic; }}
  .stamp {{ color: var(--soft); font-size: 0.9rem; }}
  .summary.fail {{ color: #ffb3b3; font-weight: 600; }}
  .summary.pass {{ color: #9fe0ae; font-weight: 600; }}
  .stale {{ background: #4a3a10; border: 1px solid #8a6a1a; color: #ffe2a0;
           padding: 0.5rem 0.8rem; border-radius: 4px; }}
</style>
</head>
<body>
<h1>Integration scenario review</h1>
{stamp}
<p class="nav"><a href="../scenarios/">Gameplay scenario review &rarr;</a> ·
<a href="../gallery/">Asset gallery &rarr;</a></p>
<p>Every scenario under <code>{scenario_dir}</code> at this PR's head, filmed by
<code>tactics_integration_visual</code>: the same runner and server as the
<code>integration_tests</code> CI job, with each app (actor) drawn as the
browser client draws it. Each actor has its own recording; all of them share
one clock. Click a step to jump there, click a thumbnail to enlarge that actor;
with <em>Follow</em> on, the main area shows whoever acts (one actor large,
two or more in a 2&times;2 grid). Charts share the video clock and are
aligned on it: FPS is the software (llvmpipe) rate of frames whose picture
changed &mdash; solid is the 3D game scene (left scale), dashed the GUI
(right scale); memory is the RSS of the filming process (all actors) and of
the server; network is each actor's WebSocket payload per second of video.
Step times in the sidebar are video time.</p>
{toc}
{sections}
<script>
const ACTOR_COLORS = {colors};
{js}
{stale_js}
</script>
</body>
</html>
"""

# Categorical slots validated (dataviz validator) on the --surface #1a1d22.
ACTOR_COLORS = ["#338ced", "#e76624", "#00a888", "#d28e05",
                "#e24d8b", "#0aac23", "#9887ef", "#eb6263"]

JS = r"""
(() => {
"use strict";
const KW = {given: "Given", when: "When", then: "Then"};
function fmt(t) {
  if (!isFinite(t) || t < 0) t = 0;
  return Math.floor(t / 60) + ":" + String(Math.floor(t % 60)).padStart(2, "0");
}
function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}
function dot(color) {
  const d = el("span", "dot");
  d.style.background = color;
  return d;
}

// Per-second series from per-frame samples.
function perSecond(n, fps, fn) {
  const secs = Math.max(1, Math.ceil(n / fps));
  const out = [];
  for (let s = 0; s < secs; s++) out.push(fn(s * fps, Math.min(n, (s + 1) * fps)));
  return out;
}

// One line chart: series [{label, color, dash, values (per second, null = gap)}].
function chart(box, opts) {
  const cv = box.querySelector("canvas"), tip = box.querySelector(".tip");
  let hover = null, playhead = 0;
  function niceCeil(v) {
    const p = Math.pow(10, Math.floor(Math.log10(v)));
    for (const m of [1, 2, 2.5, 5, 10]) if (m * p >= v) return m * p;
    return 10 * p;
  }
  // One scale per side: series with axis "r" use the right one.
  function makeAxis(side) {
    const vals = opts.series.filter(s => (s.axis || "l") === side)
      .flatMap(s => s.values.filter(v => v != null));
    if (!vals.length) return null;
    const log = !!(opts.log && opts.log[side]);
    const max = Math.max(1e-9, ...vals);
    const min = Math.min(...vals.filter(v => v > 0), 1);
    const top = log ? Math.pow(10, Math.ceil(Math.log10(Math.max(10, max)))) : niceCeil(max);
    const bottom = log ? Math.pow(10, Math.max(-2, Math.floor(Math.log10(min)))) : 0;
    const ticks = [];
    if (log) for (let v = bottom; v <= top * 1.001; v *= 10) ticks.push(v);
    else for (let i = 0; i <= 4; i++) ticks.push(top * i / 4);
    return {log, top, bottom, ticks};
  }
  const axes = {l: makeAxis("l"), r: makeAxis("r")};
  // Same horizontal padding in every chart so the time axes line up.
  const pad = {l: 46, r: 46, t: 8, b: 18};
  function x(t, w) { return pad.l + (w - pad.l - pad.r) * t / Math.max(1, opts.seconds); }
  function y(v, h, side) {
    const ax = axes[side || "l"];
    const f = ax.log ? (Math.log10(Math.max(ax.bottom, v)) - Math.log10(ax.bottom)) /
                       (Math.log10(ax.top) - Math.log10(ax.bottom)) : v / ax.top;
    return pad.t + (h - pad.t - pad.b) * (1 - f);
  }
  const axis = v => v >= 1000 ? +(v / 1000).toFixed(1) + "k" : String(+v.toPrecision(3));
  function draw() {
    const dpr = window.devicePixelRatio || 1, w = cv.clientWidth, h = cv.clientHeight;
    cv.width = w * dpr; cv.height = h * dpr;
    const g = cv.getContext("2d");
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    g.clearRect(0, 0, w, h);
    g.font = "11px system-ui, sans-serif";
    g.fillStyle = "#8a919c"; g.strokeStyle = "#2a2f37"; g.lineWidth = 1;
    if (axes.l) for (const v of axes.l.ticks) {
      const yy = Math.round(y(v, h, "l")) + 0.5;
      g.beginPath(); g.moveTo(pad.l, yy); g.lineTo(w - pad.r, yy); g.stroke();
      g.textAlign = "right"; g.textBaseline = "middle";
      g.fillText(axis(v), pad.l - 5, yy);
    }
    if (axes.r) {
      g.textAlign = "left"; g.textBaseline = "middle";
      for (const v of axes.r.ticks) g.fillText(axis(v), w - pad.r + 5, Math.round(y(v, h, "r")) + 0.5);
    }
    // Step boundaries.
    g.strokeStyle = "#30353d";
    for (const t of opts.marks) {
      const xx = Math.round(x(t, w)) + 0.5;
      g.beginPath(); g.moveTo(xx, h - pad.b); g.lineTo(xx, h - pad.b + 4); g.stroke();
    }
    g.textAlign = "center"; g.textBaseline = "top"; g.fillStyle = "#8a919c";
    const step = Math.max(10, Math.ceil(opts.seconds / 8 / 10) * 10);
    for (let t = 0; t <= opts.seconds; t += step) g.fillText(fmt(t), x(t, w), h - pad.b + 4);
    g.lineWidth = 2; g.lineJoin = "round"; g.lineCap = "round";
    for (const s of opts.series) {
      g.strokeStyle = s.color; g.setLineDash(s.dash ? [5, 4] : []);
      g.beginPath();
      let pen = false;
      s.values.forEach((v, i) => {
        if (v == null) { pen = false; return; }
        const xx = x(i + 0.5, w), yy = y(v, h, s.axis);
        if (pen) g.lineTo(xx, yy); else g.moveTo(xx, yy);
        pen = true;
      });
      g.stroke();
    }
    g.setLineDash([]);
    g.strokeStyle = "#e8e8e8"; g.lineWidth = 1;
    const px = Math.round(x(playhead, w)) + 0.5;
    g.beginPath(); g.moveTo(px, pad.t); g.lineTo(px, h - pad.b); g.stroke();
    if (hover != null) {
      g.strokeStyle = "#6b727d";
      const hx = Math.round(x(hover + 0.5, w)) + 0.5;
      g.beginPath(); g.moveTo(hx, pad.t); g.lineTo(hx, h - pad.b); g.stroke();
      for (const s of opts.series) {
        const v = s.values[hover];
        if (v == null) continue;
        g.fillStyle = s.color; g.strokeStyle = "#1a1d22"; g.lineWidth = 2;
        g.beginPath(); g.arc(x(hover + 0.5, w), y(v, h, s.axis), 4, 0, 7); g.fill(); g.stroke();
      }
    }
  }
  function secondAt(e) {
    const r = cv.getBoundingClientRect();
    const t = (e.clientX - r.left - pad.l) / (r.width - pad.l - pad.r) * opts.seconds;
    return Math.max(0, Math.min(opts.seconds, t));
  }
  cv.addEventListener("mousemove", e => {
    const t = secondAt(e);
    hover = Math.min(Math.floor(t), opts.series[0] ? opts.series[0].values.length - 1 : 0);
    tip.replaceChildren(el("div", "", fmt(hover) + "–" + fmt(hover + 1)));
    for (const s of opts.series) {
      const row = el("div", "row");
      const sw = el("span", "sw" + (s.dash ? " dash" : ""));
      sw.style.cssText = "display:inline-block;width:1rem;border-top:2px " +
        (s.dash ? "dashed " : "solid ") + s.color;
      row.append(sw, el("span", "", s.label + ": " + (s.values[hover] == null ? "–" : opts.fmt(s.values[hover]))));
      tip.append(row);
    }
    tip.style.display = "block";
    const r = cv.getBoundingClientRect();
    const left = e.clientX - r.left + 12;
    tip.style.left = Math.min(left, r.width - tip.offsetWidth - 4) + "px";
    tip.style.top = "4px";
    draw();
  });
  cv.addEventListener("mouseleave", () => { hover = null; tip.style.display = "none"; draw(); });
  cv.addEventListener("click", e => opts.onSeek(secondAt(e)));
  window.addEventListener("resize", draw);
  draw();
  return { setPlayhead(t) { playhead = t; draw(); } };
}

function legend(box, series) {
  const lg = box.querySelector(".legend");
  for (const s of series) {
    const item = el("span");
    const sw = el("span", "sw" + (s.dash ? " dash" : ""));
    sw.style.borderTopColor = s.color;
    item.append(sw, document.createTextNode(s.label));
    lg.append(item);
  }
}

function init(sec, tl) {
  const fps = tl.fps, seconds = tl.frames / fps;
  const color = {};
  tl.actors.forEach((a, i) => color[a.name] = ACTOR_COLORS[i % ACTOR_COLORS.length]);
  const chip = name => {
    const c = el("span", "chip");
    c.append(dot(color[name] || "#8a919c"), document.createTextNode(name));
    return c;
  };

  // Actor carousel.
  const actorsBox = sec.querySelector(".actors");
  const figs = tl.actors.map((a, i) => {
    const fig = el("figure", "actor");
    fig.style.setProperty("--actor", color[a.name]);
    fig.dataset.actor = a.name;
    const v = el("video");
    v.src = "media/" + sec.dataset.stem + "/" + a.video;
    v.muted = true; v.playsInline = true; v.preload = "auto";
    const cap = el("figcaption");
    cap.append(dot(color[a.name]), document.createTextNode(a.name), el("span", "acting-tag", "· acting"));
    fig.append(v, cap);
    fig.addEventListener("click", () => { follow.checked = false; show([a.name]); });
    actorsBox.append(fig);
    return fig;
  });
  const vids = figs.map(f => f.querySelector("video"));
  let focused = 0;
  // The "stage": up to four actors in the main area (one: full width; two or
  // more: a 2x2 grid), everyone else as thumbnails. Elements are only
  // restyled, never moved, so playback is not interrupted.
  const MAX_STAGE = 4;
  function show(names) {
    let stage = figs.filter(f => names.includes(f.dataset.actor)).slice(0, MAX_STAGE);
    if (!stage.length) stage = [figs[focused]];
    actorsBox.classList.toggle("multi", stage.length > 1);
    figs.forEach(f => {
      f.classList.toggle("stage", stage.includes(f));
      f.classList.toggle("focused", f === stage[0]);
    });
    focused = figs.indexOf(stage[0]);
  }
  show([tl.actors[0].name]);
  const master = () => vids[focused];

  // Steps sidebar.
  const list = sec.querySelector(".steps");
  const rows = tl.steps.map((s, i) => {
    const row = el("div", "step " + s.kind + (s.ok ? "" : " failed"));
    row.append(el("span", "kw", KW[s.kind] || ""));
    const text = el("span", "text");
    for (const a of s.actors) text.append(chip(a));
    text.append(document.createTextNode(s.text));
    const dur = (s.end - s.start) / fps;
    row.append(text, el("span", "wall", dur >= 0.5 ? dur.toFixed(1) + " s" : ""));
    row.title = "Step " + (i + 1) + " · " + dur.toFixed(1) + " s of video · " +
      (s.wall_ms / 1000).toFixed(1) + " s to film (render time)";
    row.addEventListener("click", () => seek(s.start / fps + 0.001));
    list.append(row);
    return row;
  });

  // Transport.
  const btn = sec.querySelector(".playpause"), range = sec.querySelector(".seek");
  const clock = sec.querySelector(".clock"), follow = sec.querySelector(".follow input");
  const now = sec.querySelector(".now");
  range.max = seconds;
  function seek(t) {
    for (const v of vids) v.currentTime = t;
    update(t);
  }
  function stepAt(frame) {
    for (let i = tl.steps.length - 1; i >= 0; i--) if (tl.steps[i].start <= frame) return i;
    return -1;
  }
  let lastStep = -2;
  function update(t) {
    if (t === undefined) t = master().currentTime;
    range.value = t;
    clock.textContent = fmt(t) + " / " + fmt(seconds);
    const si = stepAt(Math.floor(t * fps));
    if (si !== lastStep) {
      rows.forEach((r, i) => r.classList.toggle("active", i === si));
      if (si >= 0) {
        rows[si].scrollIntoView({block: "nearest"});
        const s = tl.steps[si];
        figs.forEach(f => f.classList.toggle("acting", s.actors.includes(f.dataset.actor)));
        if (follow.checked && s.actors.length) show(s.actors);
        now.replaceChildren(el("span", "kw", (KW[s.kind] || "") + " "));
        for (const a of s.actors) now.append(chip(a));
        now.append(document.createTextNode(s.text));
      }
      lastStep = si;
    }
    for (const c of charts) c.setPlayhead(t);
  }
  btn.addEventListener("click", () => {
    if (master().paused) {
      const t = master().currentTime;
      for (const v of vids) { v.currentTime = t; v.play(); }
    } else {
      for (const v of vids) v.pause();
    }
  });
  range.addEventListener("input", () => seek(Number(range.value)));
  for (const v of vids) {
    v.addEventListener("timeupdate", () => {
      if (v !== master()) return;
      const t = v.currentTime;
      for (const o of vids) {
        if (o !== v && Math.abs(o.currentTime - t) > 0.2) o.currentTime = t;
        if (o !== v && o.paused !== v.paused) v.paused ? o.pause() : o.play();
      }
      update(t);
    });
    v.addEventListener("play", () => { if (v === master()) btn.textContent = "❚❚"; });
    v.addEventListener("pause", () => { if (v === master()) btn.textContent = "▶"; });
    v.addEventListener("ended", () => { if (v === master()) btn.textContent = "▶"; });
  }
  sec.querySelector(".prev").addEventListener("click", () => {
    const si = stepAt(Math.floor(master().currentTime * fps - 1));
    if (si > 0) seek(tl.steps[si - 1].start / fps + 0.001); else seek(0);
  });
  sec.querySelector(".next").addEventListener("click", () => {
    const si = stepAt(Math.floor(master().currentTime * fps));
    if (si + 1 < tl.steps.length) seek(tl.steps[si + 1].start / fps + 0.001);
  });

  // Metrics.
  const marks = tl.steps.map(s => s.start / fps);
  // Per actor: the 3D scene render rate (solid, left scale) and the GUI
  // (ImGui menus + HUD) draw rate (dashed, right scale), each as the mean
  // over the frames of that second that were actually drawn.
  const rate = (ms, name, dash, axis) => ({
    label: name, color: color[name], dash, axis,
    values: perSecond(ms.length, fps, (b, e) => {
      let sum = 0, n = 0;
      for (let i = b; i < e; i++) if (ms[i] != null) { sum += ms[i]; n++; }
      return n ? 1000 / (sum / n) : null;
    }),
  });
  const fpsSeries = [];
  for (const a of tl.actors) {
    fpsSeries.push(rate(a.game_ms, a.name + " game", false, "l"));
    fpsSeries.push(rate(a.gui_ms, a.name + " GUI", true, "r"));
  }
  const mib = arr => perSecond(arr.length, fps, (b, e) => {
    let m = null;
    for (let i = b; i < e; i++) if (arr[i] > 0) m = Math.max(m || 0, arr[i]);
    return m;
  });
  const memSeries = [
    {label: "filming process (all actors)", color: "#c8ccd4", values: mib(tl.client_mib)},
    {label: "server", color: "#c8ccd4", dash: true, values: mib(tl.server_mib)},
  ];
  const kib = arr => perSecond(arr.length, fps, (b, e) =>
    (arr[e - 1] - (b > 0 ? arr[b - 1] : 0)) / 1024 * (fps / (e - b)));
  const netSeries = [];
  for (const a of tl.actors) {
    netSeries.push({label: a.name + " received", color: color[a.name], values: kib(a.bytes_in)});
    netSeries.push({label: a.name + " sent", color: color[a.name], dash: true, values: kib(a.bytes_out)});
  }
  const boxes = sec.querySelectorAll(".chart");
  const charts = [];
  [[boxes[0], fpsSeries, v => v.toFixed(v < 10 ? 1 : 0) + " fps", {l: true, r: true}],
   [boxes[1], memSeries, v => v.toFixed(0) + " MiB", null],
   [boxes[2], netSeries, v => (v < 10 ? v.toFixed(2) : v.toFixed(0)) + " KiB/s", null]]
    .forEach(([box, series, f, log]) => {
      legend(box, series);
      charts.push(chart(box, {series, seconds, marks, fmt: f, log, onSeek: seek}));
    });

  // Table view: per step, real time and each actor's traffic.
  const table = sec.querySelector("table");
  const head = el("tr");
  head.append(el("th", "", "#"), el("th", "", "Step"), el("th", "", "Video"), el("th", "", "Filming time"));
  for (const a of tl.actors) head.append(el("th", "", a.name + " in / out (KiB)"));
  table.append(head);
  tl.steps.forEach((s, i) => {
    const tr = el("tr");
    tr.append(el("td", "", String(i + 1)),
              el("td", "", (s.actors.length ? s.actors.join(", ") + ": " : "") + s.text),
              el("td", "", ((s.end - s.start) / fps).toFixed(1) + " s"),
              el("td", "", (s.wall_ms / 1000).toFixed(1) + " s"));
    for (const a of tl.actors) {
      const at = f => f > 0 ? f - 1 : 0;
      const dIn = (a.bytes_in[at(s.end)] - a.bytes_in[at(s.start)]) / 1024;
      const dOut = (a.bytes_out[at(s.end)] - a.bytes_out[at(s.start)]) / 1024;
      tr.append(el("td", "", dIn.toFixed(1) + " / " + dOut.toFixed(1)));
    }
    table.append(tr);
  });
  update(0);
}

for (const sec of document.querySelectorAll(".scenario[data-stem]")) {
  fetch("media/" + sec.dataset.stem + "/timeline.json")
    .then(r => r.json())
    .then(tl => init(sec, tl))
    .catch(err => {
      sec.querySelector(".layout").replaceWith(el("p", "empty", "No recording: " + err));
    });
}
})();
"""


def section(stem: str, tl: dict | None, kind: str | None = None) -> str:
    e = html.escape
    path = f"{SCENARIO_DIR}/{stem}.yaml"
    if tl is None:
        return (f'<section class="scenario" id="{e(stem)}"><h2>{e(stem)} '
                f'{badge(NOT_FILMED)} {pill(kind)}</h2>'
                f'<div class="path">{e(path)}</div>'
                f'<p class="empty">The recorder produced no timeline for this scenario '
                f'(see the integration_videos job log).</p></section>')
    status = badge(verdict(tl))
    failures = ""
    if tl.get("failures"):
        failures = f'<div class="failures">{e(chr(10).join(tl["failures"]))}</div>'
    n = len(tl.get("actors", []))
    charts = "".join(
        f'<div class="chart"><h3>{e(title)}</h3><p class="sub">{e(sub)}</p>'
        f'<div class="legend"></div><div class="plot"><canvas></canvas><div class="tip"></div></div></div>'
        for title, sub in (
            ("FPS", "per actor, log scales: solid = game (3D scene, left), dashed = GUI (right); "
                           "software GL, frames whose picture changed"),
            ("Memory", "resident set size, MiB"),
            ("Network", "WebSocket payload, KiB per second of video: solid received, dashed sent"),
        ))
    return f"""<section class="scenario" id="{e(stem)}" data-stem="{e(stem)}">
<h2>{e(tl.get("name") or stem)} {status} {pill(kind)}</h2>
<div class="path">{e(path)} · {n} actor{"s" if n != 1 else ""}</div>
<p class="description">{e(tl.get("description", ""))}</p>
{failures}
<div class="layout">
  <aside class="steps" aria-label="Scenario steps"></aside>
  <div class="stage">
    <div class="actors"></div>
    <div class="transport">
      <button class="prev" title="Previous step">&laquo; Step</button>
      <button class="playpause" title="Play / pause">▶</button>
      <button class="next" title="Next step">Step &raquo;</button>
      <input class="seek" type="range" min="0" step="0.01" value="0">
      <span class="clock">0:00</span>
      <label class="follow"><input type="checkbox" checked> Follow the acting actors</label>
    </div>
    <div class="now"></div>
  </div>
</div>
<div class="metrics">{charts}</div>
<details class="table"><summary>Per-step table</summary><table></table></details>
</section>"""


STALE_JS = r"""
// The page stays up while a newer push is still being filmed: say so instead
// of letting old verdicts pass for the PR's current state.
(function () {
const b = document.body.dataset;
if (!b.repo || !b.pr || !b.head) return;
fetch("https://api.github.com/repos/" + b.repo + "/pulls/" + b.pr)
  .then(r => r.ok ? r.json() : null)
  .then(pr => {
    if (!pr || !pr.head || pr.head.sha === b.head) return;
    const p = document.createElement("p");
    p.className = "stale";
    p.textContent = "Stale: these results are for " + b.head.slice(0, 7) + ", but the PR head is now " +
      pr.head.sha.slice(0, 7) + ". Its integration run has not published yet; CI (ci-gate) " +
      "is the source of truth for the new head.";
    document.querySelector(".stamp").after(p);
  })
  .catch(() => {});
})();
"""


def load_timelines(stems: list[str], media: Path) -> dict[str, dict | None]:
    timelines = {}
    for stem in stems:
        f = media / stem / "timeline.json"
        try:
            timelines[stem] = json.loads(f.read_text())
        except (OSError, ValueError):
            timelines[stem] = None
    return timelines


def results(timelines: dict[str, dict | None], head: str | None = None) -> dict:
    """Machine-readable verdicts (results.json), the same ones the page shows."""
    verdicts = {stem: verdict(tl) for stem, tl in timelines.items()}
    return {"head": head, "scenarios": verdicts,
            "failed": sorted(st for st, v in verdicts.items() if v != PASS)}


def stamp_html(head: str | None, run_url: str | None, summary: dict) -> str:
    e = html.escape
    bits = []
    if head:
        bits.append(f'Results for <code>{e(head[:7])}</code>')
    if run_url:
        bits.append(f'<a href="{e(run_url)}">workflow run</a>')
    n, failed = len(summary["scenarios"]), summary["failed"]
    cls = "fail" if failed else "pass"
    text = (f"{len(failed)} of {n} scenario{'s' if n != 1 else ''} failed" if failed
            else f"all {n} scenario{'s' if n != 1 else ''} passed")
    bits.append(f'<span class="summary {cls}">{text}</span>')
    return f'<p class="stamp">{" · ".join(bits)}</p>'


def build_page(stems: list[str], media: Path, kinds: dict[str, str] | None = None,
               head: str | None = None, run_url: str | None = None,
               repo: str | None = None, pr: str | None = None) -> str:
    # Without a base/head pair (local runs) no pills are shown.
    kind_of = (lambda st: kinds.get(st, "existing")) if kinds is not None else (lambda st: None)
    timelines = load_timelines(stems, media)
    toc_items = []
    for stem in stems:
        tl = timelines[stem]
        extra = ""
        if tl is not None:
            n = len(tl.get("actors", []))
            extra = f' <span style="color:#8a919c">{n} actor{"s" if n != 1 else ""}</span>'
        toc_items.append(f'<li><a href="#{html.escape(stem)}">{html.escape(stem)} {pill(kind_of(stem))} '
                         f'{badge(verdict(tl))}{extra}</a></li>')
    toc = f'<ul class="toc">{"".join(toc_items)}</ul>' if stems else \
        '<p class="empty">No integration scenarios.</p>'
    sections = "\n".join(section(s, timelines[s], kind_of(s)) for s in stems)
    page = PAGE.format(scenario_dir=SCENARIO_DIR, toc=toc, sections=sections,
                       stamp=stamp_html(head, run_url, results(timelines, head)),
                       colors=json.dumps(ACTOR_COLORS), js=JS, stale_js=STALE_JS)
    attrs = "".join(f' data-{k}="{html.escape(v)}"' for k, v in
                    (("repo", repo), ("pr", pr), ("head", head)) if v)
    return page.replace("<body>", f"<body{attrs}>", 1)


def default_run_url() -> str | None:
    env = os.environ
    if env.get("GITHUB_RUN_ID") and env.get("GITHUB_REPOSITORY"):
        return (f'{env.get("GITHUB_SERVER_URL", "https://github.com")}/{env["GITHUB_REPOSITORY"]}'
                f'/actions/runs/{env["GITHUB_RUN_ID"]}')
    return None


def main() -> int:
    global SCENARIO_DIR
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--plan", action="store_true", help="print the CI matrix and exit")
    parser.add_argument("--out", type=Path, help="page directory (media under OUT/media)")
    parser.add_argument("--base", help="base commit: with --head, marks scenarios new/changed/existing")
    parser.add_argument("--head", help="head commit (stamped on the page)")
    parser.add_argument("--repo", help="owner/name: with --pr and --head, the page warns when stale")
    parser.add_argument("--pr", help="pull request number")
    parser.add_argument("--run-url", default=default_run_url(), help="workflow run link on the page")
    parser.add_argument("--scenario-dir", default=SCENARIO_DIR,
                        help=f"scenario YAMLs, relative to --repo-root (default {SCENARIO_DIR})")
    parser.add_argument("--repo-root", type=Path, default=Path.cwd())
    args = parser.parse_args()
    SCENARIO_DIR = args.scenario_dir
    stems = list_stems(args.repo_root)
    if args.plan:
        print(json.dumps({"scenario": stems, "count": len(stems)}))
        return 0
    if not args.out:
        parser.error("--out is required unless --plan")
    kinds = classify(args.base, args.head, args.repo_root) if args.base and args.head else None
    args.out.mkdir(parents=True, exist_ok=True)
    media = args.out / "media"
    (args.out / "index.html").write_text(
        build_page(stems, media, kinds, args.head, args.run_url, args.repo, args.pr))
    summary = results(load_timelines(stems, media), args.head)
    (args.out / "results.json").write_text(json.dumps(summary, indent=1) + "\n")
    print(f"[integration-review] wrote {args.out / 'index.html'} ({len(stems)} scenarios, "
          f"{len(summary['failed'])} failed: {', '.join(summary['failed']) or 'none'})",
          file=sys.stderr)
    return 0


if __name__ == "__main__":
    sys.exit(main())
