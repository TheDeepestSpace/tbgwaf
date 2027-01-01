#!/usr/bin/env python3
"""Build the PR HUD test review page (PR #426).

Collects full recorded runs of every HUD test -- pass or fail -- into one
static page published into the PR preview at pr-preview/pr-N/hud/, plus a
short Markdown summary for the HUD sticky PR comment (ci.yml publish_hud):

  * browser: the Playwright suite (web/tests/hud/), one entry per test x
    project (desktop mouse / mobile touch). Reads the JSON report and the
    per-test video.webm / trace.zip that playwright.config.mjs records with
    video: "on" and trace: "on", plus the "hud-taps" attachment the spec
    writes (every click/tap it performed).
  * native: the ctest hud_* suite. hud_input_<script> app runs recorded via
    TBGWAF_HUD_TEST_RECORD (src/tools/HudTestDriver.cpp: video.webm,
    taps.jsonl, result.json); status/duration for every hud_* test (the
    hud_tests unit binary included) from ctest's JUnit output.

Either input may be missing (its job failed before producing results); the
page then says so instead of failing.

Usage:
  generate_hud_review_page.py --out site/hud \\
      [--browser-results test-results] [--native-results hud-native] \\
      [--browser-job-result success] [--native-job-result success] \\
      [--head SHA] [--title ...] [--performance-url ../../../performance/]
"""

from __future__ import annotations

import argparse
import base64
import html
import json
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path

ANSI = re.compile(r"\x1b\[[0-9;]*[A-Za-z]")

PROJECT_LABELS = {
    "desktop": ("Browser · desktop", "mouse clicks, 1280×800, WASM in headless Chromium"),
    "mobile": ("Browser · mobile", "touch taps, Pixel 7 emulation, WASM in headless Chromium"),
}
NATIVE_LABELS = {
    "hud_input_mouse": ("Native · mouse", "SDL mouse events, 960×540 app window under xvfb"),
    "hud_input_touch": ("Native · touch", "SDL finger + emulated-mouse events, 960×540 under xvfb"),
    "hud_input_throw_aim": ("Native · throw aiming", "SDL wheel / Shift+wheel / right drag while aiming a throw, 960×540 under xvfb"),
    "hud_tests": ("Native · unit", "tactics_hud_tests: tracker/card symbology, real ImGui context"),
}


# Set from --reencode-videos: Playwright records VP8 at a fixed ~1 Mbit/s
# (~50 MB for a 7-minute run); a constant-quality VP9 pass of the mostly
# static HUD footage is a fraction of that, which keeps gh-pages small.
REENCODE = False


def copy_video(src: Path, dest: Path) -> None:
    dest.parent.mkdir(parents=True, exist_ok=True)
    if REENCODE and shutil.which("ffmpeg"):
        cmd = ["ffmpeg", "-loglevel", "error", "-y", "-i", str(src), "-an", "-c:v", "libvpx-vp9",
               "-b:v", "0", "-crf", "38", "-deadline", "realtime", "-cpu-used", "8", "-row-mt", "1",
               "-pix_fmt", "yuv420p", str(dest)]
        if subprocess.run(cmd).returncode == 0 and dest.is_file() and dest.stat().st_size > 0:
            return
        print(f"warning: re-encoding {src} failed; copying it as is", file=sys.stderr)
    shutil.copy2(src, dest)


def copy_trace(src: Path, dest: Path) -> None:
    """Copy a Playwright trace minus its large attachments: the trace embeds
    the test's video (published next to it anyway), ~95% of its size."""
    try:
        with zipfile.ZipFile(src) as zin, zipfile.ZipFile(dest, "w", zipfile.ZIP_DEFLATED) as zout:
            for info in zin.infolist():
                if info.filename.startswith("attachments/") and info.file_size > 2 * 1024 * 1024:
                    continue
                zout.writestr(info, zin.read(info.filename))
    except zipfile.BadZipFile:
        shutil.copy2(src, dest)


def slug(text: str) -> str:
    return re.sub(r"[^A-Za-z0-9_-]+", "-", text).strip("-").lower() or "entry"


def fmt_duration(seconds: float | None) -> str:
    if seconds is None:
        return "–"
    seconds = max(0.0, float(seconds))
    if seconds < 60:
        return f"{seconds:.1f} s"
    return f"{int(seconds // 60)}:{int(seconds % 60):02d} min"


def fmt_clock(seconds: float) -> str:
    seconds = max(0.0, float(seconds))
    return f"{int(seconds // 60)}:{seconds % 60:04.1f}"


# --- Browser (Playwright JSON report) ---------------------------------------


def walk_specs(suite: dict, titles: list[str]):
    here = titles + ([suite["title"]] if suite.get("title") else [])
    for spec in suite.get("specs", []):
        yield here, spec
    for child in suite.get("suites", []):
        yield from walk_specs(child, here)


def browser_entries(results_dir: Path, out: Path) -> tuple[list[dict], str | None]:
    report_path = results_dir / "hud-report.json"
    if not report_path.is_file():
        return [], "no Playwright report (hud-report.json) was produced"
    report = json.loads(report_path.read_text())
    # Attachment paths are absolute on the CI machine that ran the suite;
    # rebase them on each project's outputDir to find them in the artifact.
    output_dirs = {p.get("name"): p.get("outputDir", "") for p in report.get("config", {}).get("projects", [])}

    def local(path: str, project: str) -> Path | None:
        base = output_dirs.get(project) or ""
        candidates = []
        if base and path.startswith(base.rstrip("/") + "/"):
            candidates.append(results_dir / path[len(base.rstrip("/")) + 1:])
        if "/test-results/" in path:
            candidates.append(results_dir / path.rsplit("/test-results/", 1)[1])
        candidates.append(Path(path))
        return next((c for c in candidates if c.is_file()), None)

    entries = []
    for titles, spec in walk_specs(report, []):
        for test in spec.get("tests", []):
            project = test.get("projectName", "")
            label, detail = PROJECT_LABELS.get(project, (f"Browser · {project}", ""))
            file_title = spec.get("title", "")
            key = slug(f"browser-{project}-{file_title}")[:80]
            attempts = []
            for result in test.get("results", []):
                retry = result.get("retry", 0)
                media_dir = out / "media" / key / f"attempt-{retry}"
                attempt = {
                    "retry": retry,
                    "status": result.get("status", "unknown"),
                    "duration": (result.get("duration") or 0) / 1000.0,
                    "video": None,
                    "trace": None,
                    "taps": [],
                    "errors": [ANSI.sub("", e.get("message", "") or e.get("value", "")) for e in result.get("errors", [])],
                    "notes": [],
                }
                for att in result.get("attachments", []):
                    name = att.get("name")
                    if name == "hud-taps":
                        raw = None
                        if att.get("body"):
                            raw = base64.b64decode(att["body"]).decode("utf-8", "replace")
                        elif att.get("path") and (p := local(att["path"], project)):
                            raw = p.read_text()
                        if raw:
                            try:
                                attempt["taps"] = json.loads(raw)
                            except json.JSONDecodeError:
                                pass
                    elif name in ("video", "trace") and att.get("path"):
                        src = local(att["path"], project)
                        if not src:
                            continue
                        media_dir.mkdir(parents=True, exist_ok=True)
                        dest = media_dir / ("video.webm" if name == "video" else "trace.zip")
                        if name == "video":
                            copy_video(src, dest)
                        else:
                            copy_trace(src, dest)
                        attempt[name] = dest.relative_to(out).as_posix()
                attempts.append(attempt)
            notes = [a.get("description", "") for a in test.get("annotations", []) if a.get("description")]
            outcome = test.get("status", "")
            final = attempts[-1] if attempts else None
            if outcome == "expected":
                status = "passed"
            elif outcome == "flaky":
                status = "flaky"
            elif outcome == "skipped":
                status = "skipped"
            else:
                status = "failed"
            entries.append({
                "key": key,
                "suite": "browser",
                "test": file_title,
                "label": label,
                "detail": detail,
                "status": status,
                "duration": sum(a["duration"] for a in attempts) if attempts else None,
                "attempts": attempts,
                "final": final,
                "notes": notes,
            })
    order = {"desktop": 0, "mobile": 1}
    entries.sort(key=lambda e: (e["test"], order.get(e["key"].split("-")[1], 9)))
    return entries, None


# --- Native (ctest JUnit + driver recordings) --------------------------------


def native_entries(results_dir: Path, out: Path) -> tuple[list[dict], str | None]:
    junit = {}
    junit_path = results_dir / "junit.xml"
    if junit_path.is_file():
        try:
            root = ET.parse(junit_path).getroot()
            for case in root.iter("testcase"):
                name = case.get("name", "")
                failed = case.find("failure") is not None or case.find("error") is not None
                skipped = case.find("skipped") is not None or case.get("status") in ("notrun", "disabled")
                output = (case.findtext("system-out") or "").strip()
                junit[name] = {
                    "status": "failed" if failed else ("skipped" if skipped else "passed"),
                    "duration": float(case.get("time") or 0.0),
                    "output": output,
                }
        except ET.ParseError:
            pass
    recorded = {p.name: p for p in sorted(results_dir.glob("hud_input_*")) if p.is_dir()}
    names = sorted(set(junit) | set(recorded), key=lambda n: (n != "hud_tests", n))
    if not names:
        return [], "no native HUD results (junit.xml / recordings) were produced"
    entries = []
    for name in names:
        label, detail = NATIVE_LABELS.get(name, (f"Native · {name}", ""))
        j = junit.get(name, {})
        rec_dir = recorded.get(name)
        result = {}
        taps = []
        video = None
        if rec_dir:
            if (rec_dir / "result.json").is_file():
                try:
                    result = json.loads((rec_dir / "result.json").read_text())
                except json.JSONDecodeError:
                    result = {}
            if (rec_dir / "taps.jsonl").is_file():
                for line in (rec_dir / "taps.jsonl").read_text().splitlines():
                    try:
                        taps.append(json.loads(line))
                    except json.JSONDecodeError:
                        pass
            if (rec_dir / "video.webm").is_file() and (rec_dir / "video.webm").stat().st_size > 0:
                dest = out / "media" / slug(f"native-{name}") / "video.webm"
                dest.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(rec_dir / "video.webm", dest)
                video = dest.relative_to(out).as_posix()
        # ctest's verdict wins (it also catches crashes the driver can't
        # report); the driver's result.json adds the failure reason.
        status = j.get("status") or {"passed": "passed", "running": "failed"}.get(result.get("status"), result.get("status") or "unknown")
        duration = j.get("duration") if j else result.get("durationSeconds")
        errors = []
        if result.get("message"):
            errors.append(result["message"])
        if status == "failed" and j.get("output"):
            tail = "\n".join(j["output"].splitlines()[-40:])
            errors.append(tail)
        notes = []
        if name.startswith("hud_input_") and not video:
            notes.append("no run video was recorded")
        if result.get("frames"):
            notes.append(f"{result['frames']} app frames")
        attempt = {"retry": 0, "status": status, "duration": duration or 0.0, "video": video,
                   "trace": None, "taps": taps, "errors": errors, "notes": []}
        entries.append({
            "key": slug(f"native-{name}"),
            "suite": "native",
            "test": name,
            "label": label,
            "detail": detail,
            "status": status,
            "duration": duration,
            "attempts": [attempt],
            "final": attempt,
            "notes": notes,
        })
    return entries, None


# --- Rendering ----------------------------------------------------------------

STATUS_ICON = {"passed": "✅", "failed": "❌", "flaky": "⚠️", "skipped": "⏭️"}

PAGE = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>
  body {{ font-family: system-ui, sans-serif; background: #121417; color: #e8e8e8;
         margin: 0 auto; padding: 1.2rem 1.5rem 3rem; max-width: 1400px; }}
  a {{ color: #8ab4ff; text-decoration: none; }} a:hover {{ text-decoration: underline; }}
  .nav a {{ margin-right: 1rem; }}
  code {{ font-size: .9em; }}
  table {{ border-collapse: collapse; font-size: .9rem; margin: .6rem 0 1.2rem; }}
  th, td {{ border: 1px solid #343941; padding: .35rem .6rem; text-align: left; }}
  thead th {{ background: #22262c; }}
  .entry {{ border: 1px solid #343941; background: #1b1e23; border-radius: 8px;
           padding: .8rem 1rem; margin: 1rem 0; }}
  .entry h3 {{ margin: 0 0 .2rem; }}
  .entry .detail {{ color: #9299a5; font-size: .85rem; }}
  .row {{ display: flex; gap: 1rem; flex-wrap: wrap; margin-top: .7rem; }}
  .row .media {{ flex: 2 1 520px; min-width: 300px; }}
  .row .taps {{ flex: 1 1 320px; min-width: 260px; max-height: 520px; overflow-y: auto;
               border: 1px solid #343941; background: #15171b; font-size: .82rem; }}
  video {{ width: 100%; background: #000; border: 1px solid #3a3f47; }}
  .taps table {{ margin: 0; width: 100%; font-size: .8rem; }}
  .taps td, .taps th {{ border: none; border-bottom: 1px solid #262a30; padding: .2rem .45rem; }}
  .taps tr.seek {{ cursor: pointer; }} .taps tr.seek:hover {{ background: #262b33; }}
  .taps tr.active {{ background: #2c3a55; }}
  .taps .phase td {{ color: #8a919c; font-size: .72rem; text-transform: uppercase;
                    letter-spacing: .05em; padding-top: .45rem; }}
  .passed {{ color: #62cf83; }} .failed {{ color: #ef7373; }} .flaky {{ color: #e0a54a; }}
  .skipped, .unknown {{ color: #9299a5; }}
  pre {{ background: #15171b; border: 1px solid #3a3f47; padding: .6rem; overflow-x: auto;
        font-size: .78rem; white-space: pre-wrap; }}
  .note {{ color: #d0a24a; }}
  .empty {{ color: #8a919c; font-style: italic; }}
  .links a {{ margin-right: .9rem; font-size: .85rem; }}
</style>
</head>
<body>
<h1>{title}</h1>
<p class="nav"><a href="../">Game</a><a href="../scenarios/">Scenario review</a><a href="../gallery/">Asset gallery</a><a href="{performance_url}">Performance</a></p>
<p>Full recorded runs of every HUD input test{at_commit} — passing ones too. Browser
entries are the Playwright suite (<code>web/tests/hud/</code>) driving the WASM build
with real clicks (desktop) and touch taps (mobile emulation); native entries are the
<code>ctest -R '^hud_'</code> suite, with the <code>hud_input_*</code> app runs
recorded frame by frame. Click a tap in a list to seek its video there (tap times
are approximate for the browser runs: seconds since the test started).</p>
{summary}
{sections}
<script>
(() => {{
  for (const entry of document.querySelectorAll(".entry")) {{
    const video = entry.querySelector("video");
    const rows = Array.from(entry.querySelectorAll("tr.seek"));
    if (!video) continue;
    for (const row of rows) {{
      row.addEventListener("click", () => {{
        video.currentTime = Math.max(0, Number(row.dataset.t) - 0.5);
        video.play();
      }});
    }}
    video.addEventListener("timeupdate", () => {{
      let active = null;
      for (const row of rows) if (Number(row.dataset.t) <= video.currentTime + 0.05) active = row;
      for (const row of rows) row.classList.toggle("active", row === active);
    }});
  }}
  // Trace Viewer needs an absolute trace URL (Pages serves it with CORS).
  for (const a of document.querySelectorAll("a[data-trace]")) {{
    const abs = new URL(a.dataset.trace, location.href).href;
    a.href = "https://trace.playwright.dev/?trace=" + encodeURIComponent(abs);
  }}
}})();
</script>
</body>
</html>
"""


def tap_table(taps: list[dict], seekable: bool) -> str:
    if not taps:
        return '<p class="empty" style="padding:.5rem">No clicks/taps recorded.</p>'
    rows = ['<table><thead><tr><th>time</th><th>input</th><th>target</th><th>at (x, y)</th></tr></thead><tbody>']
    phase = None
    for tap in taps:
        if tap.get("phase") != phase:
            phase = tap.get("phase")
            rows.append(f'<tr class="phase"><td colspan="4">{html.escape(str(phase or ""))}</td></tr>')
        t = float(tap.get("t") or 0.0)
        unit = tap.get("unit", -1)
        target = html.escape(str(tap.get("target", "")))
        if isinstance(unit, int) and unit >= 0:
            target += f" · unit {unit}"
        kind = html.escape(f'{tap.get("kind", "tap")} ({tap.get("input", "")})')
        cls = ' class="seek"' if seekable else ""
        rows.append(f'<tr{cls} data-t="{t:.2f}"><td>{fmt_clock(t)}</td><td>{kind}</td>'
                    f'<td>{target}</td><td>{tap.get("x", "?")}, {tap.get("y", "?")}</td></tr>')
    rows.append("</tbody></table>")
    return "".join(rows)


def tap_counts(taps: list[dict]) -> str:
    taps_only = [t for t in taps if t.get("kind") in ("tap", "click")]
    other = len(taps) - len(taps_only)
    text = f"{len(taps_only)}"
    if other:
        text += f" (+{other} zoom)"
    return text


def render_attempt(attempt: dict, show_status: bool) -> str:
    parts = ['<div class="row"><div class="media">']
    if attempt.get("video"):
        parts.append(f'<video controls preload="metadata" src="{html.escape(attempt["video"])}"></video>')
    else:
        parts.append('<p class="empty">No video for this run.</p>')
    links = []
    if attempt.get("video"):
        links.append(f'<a href="{html.escape(attempt["video"])}" download>video.webm</a>')
    if attempt.get("trace"):
        tr = html.escape(attempt["trace"])
        links.append(f'<a href="{tr}" download>trace.zip</a>')
        links.append(f'<a data-trace="{tr}" href="{tr}" target="_blank" rel="noopener">open in Trace Viewer</a>')
    if show_status:
        st = attempt.get("status", "unknown")
        links.insert(0, f'<span class="{html.escape(st)}">{html.escape(st)}</span> · {fmt_duration(attempt.get("duration"))}')
    if links:
        parts.append(f'<p class="links">{"".join(links)}</p>')
    for err in attempt.get("errors", []):
        if err:
            parts.append(f"<pre>{html.escape(err.strip()[:6000])}</pre>")
    parts.append('</div><div class="taps">')
    parts.append(tap_table(attempt.get("taps", []), bool(attempt.get("video"))))
    parts.append("</div></div>")
    return "".join(parts)


def render_entry(entry: dict) -> str:
    st = entry["status"]
    final = entry["final"] or {}
    head = (f'<div class="entry" id="{html.escape(entry["key"])}"><h3>'
            f'<span class="{html.escape(st)}">{STATUS_ICON.get(st, "•")}</span> '
            f'{html.escape(entry["label"])} — <code>{html.escape(entry["test"])}</code></h3>'
            f'<div class="detail">{html.escape(entry["detail"])} · '
            f'<span class="{html.escape(st)}">{html.escape(st)}</span> · '
            f'{fmt_duration(entry["duration"])} · {tap_counts(final.get("taps", []))} clicks/taps'
            f'{" · " + str(len(entry["attempts"])) + " attempts" if len(entry["attempts"]) > 1 else ""}</div>')
    body = []
    for note in entry.get("notes", []):
        body.append(f'<div class="detail note">{html.escape(note)}</div>')
    if final:
        body.append(render_attempt(final, show_status=len(entry["attempts"]) > 1))
    earlier = entry["attempts"][:-1]
    for attempt in earlier:
        body.append(f'<details><summary>Attempt {attempt["retry"] + 1} ({html.escape(attempt["status"])})</summary>'
                    f'{render_attempt(attempt, show_status=True)}</details>')
    return head + "".join(body) + "</div>"


def summary_rows(entries: list[dict], link_prefix: str) -> list[tuple[str, ...]]:
    rows = []
    for e in entries:
        final = e["final"] or {}
        rows.append((
            f'{STATUS_ICON.get(e["status"], "•")} {e["status"]}',
            e["label"],
            e["test"],
            fmt_duration(e["duration"]),
            tap_counts(final.get("taps", [])) if (final.get("taps") or e["test"].startswith("hud_input_") or e["suite"] == "browser") else "–",
            f'{link_prefix}#{e["key"]}',
        ))
    return rows


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--browser-results", type=Path)
    ap.add_argument("--native-results", type=Path)
    ap.add_argument("--browser-job-result", default="")
    ap.add_argument("--native-job-result", default="")
    ap.add_argument("--head", default="")
    ap.add_argument("--title", default="HUD test review")
    ap.add_argument("--performance-url", default="../../../performance/")
    ap.add_argument("--page-url", default="", help="absolute page URL for the Markdown summary links")
    ap.add_argument("--reencode-videos", action="store_true",
                    help="re-encode the Playwright videos as constant-quality VP9 (needs ffmpeg)")
    args = ap.parse_args()
    global REENCODE
    REENCODE = args.reencode_videos

    out: Path = args.out
    out.mkdir(parents=True, exist_ok=True)
    sections = []
    all_entries = []
    problems = []
    for name, title, results, job_result, collect in (
        ("browser", "Browser (Playwright, WASM)", args.browser_results, args.browser_job_result, browser_entries),
        ("native", "Native (ctest hud_*)", args.native_results, args.native_job_result, native_entries),
    ):
        entries, missing = ([], "no results directory") if not results or not results.is_dir() else collect(results, out)
        sections.append(f"<h2>{html.escape(title)}</h2>")
        if missing:
            msg = f"{missing}" + (f" (job result: {job_result})" if job_result else "")
            problems.append(f"{name}: {msg}")
            sections.append(f'<p class="empty">{html.escape(msg)}.</p>')
        sections.extend(render_entry(e) for e in entries)
        all_entries.extend(entries)

    rows = summary_rows(all_entries, "")
    if rows:
        table = ['<table><thead><tr><th>result</th><th>suite · viewport</th><th>test</th><th>duration</th><th>clicks/taps</th></tr></thead><tbody>']
        for status, label, test, dur, taps, link in rows:
            table.append(f'<tr><td>{html.escape(status)}</td><td><a href="{html.escape(link)}">{html.escape(label)}</a></td>'
                         f'<td><code>{html.escape(test)}</code></td><td>{dur}</td><td>{html.escape(taps)}</td></tr>')
        table.append("</tbody></table>")
        summary = "".join(table)
    else:
        summary = '<p class="empty">No HUD test results.</p>'

    at_commit = f" at <code>{html.escape(args.head[:7])}</code>" if args.head else ""
    (out / "index.html").write_text(PAGE.format(
        title=html.escape(args.title), performance_url=html.escape(args.performance_url, quote=True),
        at_commit=at_commit, summary=summary, sections="\n".join(sections)))

    counts = {}
    for e in all_entries:
        counts[e["status"]] = counts.get(e["status"], 0) + 1
    (out / "summary.json").write_text(json.dumps({
        "head": args.head, "counts": counts, "problems": problems,
        "entries": [{k: e[k] for k in ("key", "suite", "test", "label", "status", "duration")} for e in all_entries],
    }, indent=2))

    # Markdown for the sticky PR comment.
    md = []
    if rows:
        md.append("| result | suite · viewport | test | duration | clicks/taps |")
        md.append("|---|---|---|---|---|")
        for status, label, test, dur, taps, link in rows:
            label_md = f"[{label}]({args.page_url}{link})" if args.page_url else label
            short = test if len(test) <= 48 else test[:47].rstrip() + "…"
            md.append(f"| {status} | {label_md} | `{short}` | {dur} | {taps} |")
    for problem in problems:
        md.append(f"\n⚠️ {problem}")
    (out / "summary.md").write_text("\n".join(md) + "\n")
    print(f"HUD review page: {len(all_entries)} entries, {counts}, problems: {problems or 'none'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
