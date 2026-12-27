#!/usr/bin/env python3
"""Route one beta-tester L1 run: dedup, record, publish, file (no LLM).

  beta_route.py --run-dir beta-out --pages-dir GH_PAGES_CHECKOUT
                [--log .the-intern/beta-findings.md] [--base-url URL]
                [--visual-tests build/tactics_visual_tests] [--server build/tbgwaf_server_testctl]
                [--agent-cost TEXT] [--file-issues] [--max-issues 3] [--repo OWNER/NAME]
                [--gh gh] [--push]

Reads `tactics_beta_play`'s output (summary.json + findings/f*/), then:
  * dedups every finding against the signatures already in the findings log;
  * copies each finding's scenario.yaml / repro.jsonl (and, with
    --visual-tests, a `tactics_visual_tests --video` recording of the
    scenario) to <pages>/beta/l1/<run>/<finding>/;
  * crash-class findings (crash, assert, hang, desync) go to
    file_beta_issue.py (label beta-tester, signature dedup), at most
    --max-issues new issues per run; without --file-issues nothing is filed;
  * triage-class findings (gameplay, rule, exploit) are only listed on the
    page as "needs triage" -- the owner promotes them;
  * renders the "L1 agent" section of <pages>/beta/index.html (between the
    beta-l1 markers, so the rest of the page stays owned by L0) with per-run
    cost, and appends one line per new finding to the log.
Prints a JSON report of what it did.
"""
import argparse
import datetime
import html
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import file_beta_issue  # noqa: E402

BEGIN = "<!-- beta-l1:begin -->"
END = "<!-- beta-l1:end -->"
MAX_RUNS = 30
LOG_HEADER = """# Beta tester L1: findings log

One line per distinct finding of the `beta-tester-l1` job (the signature is
the dedup key; the job skips anything already listed):
`| date | signature | kind | title | issue or needs-triage |`

| date | signature | kind | title | route |
|---|---|---|---|---|
"""
PAGE_SKELETON = """<!doctype html>
<html lang="en"><head><meta charset="utf-8"><title>tbgwaf beta tester</title>
<meta name="viewport" content="width=device-width, initial-scale=1">
<style>
body{font:14px/1.45 system-ui,sans-serif;margin:2rem auto;max-width:72rem;padding:0 1rem;color:#1d1d1f}
table{border-collapse:collapse;width:100%;margin:.5rem 0 1.5rem}th,td{border-bottom:1px solid #ddd;padding:.35rem .5rem;text-align:left;vertical-align:top}
th{background:#f5f5f7}.pill{display:inline-block;padding:0 .5rem;border-radius:1rem;font-size:12px}
.crash{background:#fde2e1;color:#8a1c14}.triage{background:#fff4ce;color:#6b5100}.known{background:#e8e8ed;color:#444}
code{font-size:12px}video{max-width:22rem}
</style></head><body>
<h1>tbgwaf beta tester</h1>
""" + BEGIN + "\n" + END + "\n</body></html>\n"


def known_signatures(log_path):
    known = {}
    if log_path.exists():
        for line in log_path.read_text().splitlines():
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if len(cells) >= 5 and "-" in cells[1] and cells[1] != "signature" and not cells[1].startswith("---"):
                known[cells[1].strip("`")] = cells[4]
    return known


def record_video(visual_tests, server, scenario, out_dir):
    """Films the finding's scenario; returns the copied video names."""
    with tempfile.TemporaryDirectory() as tmp:
        cmd = [visual_tests, "--skip-goldens", "--video", "--out-dir", tmp]
        if server:
            cmd += ["--server", server]
        cmd.append(str(scenario))
        if shutil.which("xvfb-run") and not os.environ.get("DISPLAY"):
            cmd = ["xvfb-run", "-a", "--server-args=-screen 0 1280x1024x24"] + cmd
        env = dict(os.environ, LIBGL_ALWAYS_SOFTWARE="1")
        try:
            subprocess.run(cmd, env=env, capture_output=True, timeout=900)
        except (OSError, subprocess.TimeoutExpired):
            return []
        names = []
        for video in sorted(Path(tmp).rglob("*")):
            if video.suffix in (".mp4", ".webm"):
                shutil.copy(video, out_dir / video.name)
                names.append(video.name)
        return names


def render_section(runs, base):
    h = html.escape
    out = [BEGIN, '<section id="l1-agent"><h2>L1 agent</h2>',
           "<p>An LLM agent plays through the structured play API "
           "(<code>tactics_beta_play</code>) every few days, probing exploits and rule edge cases. "
           "Crash-class findings (crash, assert, hang, desync) are filed automatically with the "
           "<code>beta-tester</code> label; gameplay/rule findings stay here as "
           "<b>needs triage</b> until the owner promotes them.</p>"]
    triage = [(r, f) for r in runs for f in r["findings"] if f["class"] == "triage" and f["status"] == "new"]
    out.append(f"<h3>Needs triage ({len(triage)})</h3>")
    if triage:
        out.append("<table><tr><th>Run</th><th>Kind</th><th>Finding</th><th>Repro</th></tr>")
        for r, f in triage:
            out.append(finding_row(r, f, base, with_run=True))
        out.append("</table>")
    else:
        out.append("<p>None.</p>")
    out.append("<h3>Runs</h3><table><tr><th>Run</th><th>Games</th><th>Rounds</th><th>Tool calls</th>"
               "<th>Cost</th><th>Findings</th></tr>")
    for r in runs:
        found = "".join(f'<span class="pill {f["class"] if f["status"] == "new" else "known"}">'
                        f'{h(f["kind"])}</span> ' for f in r["findings"]) or "none"
        out.append(f'<tr><td><a href="#run-{h(r["run"])}">{h(r["run"])}</a><br>{h(r["date"])}</td>'
                   f'<td>{r["games"]}</td><td>{r["rounds"]}</td><td>{r["calls"]}</td>'
                   f'<td>~{r["tool_tokens_est"]:,} tool tokens'
                   f'{"<br>" + h(r["agent_cost"]) if r.get("agent_cost") else ""}</td><td>{found}</td></tr>')
    out.append("</table>")
    for r in runs:
        if not r["findings"]:
            continue
        out.append(f'<h4 id="run-{h(r["run"])}">Run {h(r["run"])}</h4>'
                   "<table><tr><th>Kind</th><th>Finding</th><th>Repro</th></tr>")
        for f in r["findings"]:
            out.append(finding_row(r, f, base, with_run=False))
        out.append("</table>")
    out.append("</section>")
    out.append(END)
    return "\n".join(out)


def finding_row(r, f, base, with_run):
    h = html.escape
    rel = f"l1/{r['run']}/{f['id']}"
    status = f["route"]
    if f.get("issue_url"):
        status = f'<a href="{h(f["issue_url"])}">{h(f["route"])}</a>'
    links = " · ".join(f'<a href="{rel}/{h(name)}">{h(name)}</a>' for name in f["files"])
    videos = "".join(f'<br><video controls preload="none" src="{rel}/{h(v)}"></video>' for v in f.get("videos", []))
    cls = f["class"] if f["status"] == "new" else "known"
    run_cell = f'<td>{h(r["run"])}</td>' if with_run else ""
    return (f'<tr>{run_cell}<td><span class="pill {cls}">{h(f["kind"])}</span></td>'
            f'<td><b>{h(f["title"])}</b><br><small>{status} · <code>{h(f["signature"])}</code> · '
            f'{h(str(f.get("map")))} seed {h(str(f.get("seed")))}, round {h(str(f.get("round")))}</small>'
            f'<details><summary>details</summary><pre>{h(f.get("details", "")[:4000])}</pre></details></td>'
            f'<td>{links}{videos}</td></tr>')


def write_page(pages_dir, runs, base):
    index = pages_dir / "beta" / "index.html"
    index.parent.mkdir(parents=True, exist_ok=True)
    text = index.read_text() if index.exists() else PAGE_SKELETON
    if BEGIN not in text or END not in text:
        text = text.replace("</body>", BEGIN + "\n" + END + "\n</body>") if "</body>" in text else text + BEGIN + END
    head, rest = text.split(BEGIN, 1)
    _, tail = rest.split(END, 1)
    index.write_text(head + render_section(runs, base) + tail)
    return index


def push(pages_dir, run_id):
    git = ["git", "-C", str(pages_dir)]
    subprocess.run(git + ["add", "beta"], check=True)
    if subprocess.run(git + ["diff", "--cached", "--quiet"]).returncode == 0:
        return "nothing to push"
    subprocess.run(git + ["commit", "-qm", f"beta: L1 agent run {run_id}"], check=True)
    for _ in range(4):
        if subprocess.run(git + ["push", "-q", "origin", "HEAD:gh-pages"]).returncode == 0:
            return "pushed"
        subprocess.run(git + ["pull", "-q", "--rebase", "origin", "gh-pages"])
    return "push failed"


def route(a):
    run_dir = Path(a.run_dir)
    pages = Path(a.pages_dir)
    log_path = Path(a.log)
    summary = json.loads((run_dir / "summary.json").read_text())
    run_id = summary["run"]
    date = datetime.date.today().isoformat()
    known = known_signatures(log_path)
    base = a.base_url.rstrip("/") + "/beta/"
    report = {"run": run_id, "filed": [], "known": [], "triage": [], "skipped_cap": [], "dry_run": []}
    run_out = pages / "beta" / "l1" / run_id
    findings = []
    new_issues = 0
    seen = set()
    for f in summary.get("findings", []):
        sig = f["signature"]
        if sig in seen:
            continue
        seen.add(sig)
        src = run_dir / "findings" / f["id"]
        dst = run_out / f["id"]
        dst.mkdir(parents=True, exist_ok=True)
        files = []
        for name in ("finding.json", "scenario.yaml", "repro.jsonl"):
            if (src / name).exists():
                shutil.copy(src / name, dst / name)
                files.append(name)
        entry = dict(f, files=files, status="known" if sig in known else "new", videos=[])
        if a.visual_tests and (src / "scenario.yaml").exists() and entry["status"] == "new":
            entry["videos"] = record_video(a.visual_tests, a.server, src / "scenario.yaml", dst)
        page_url = f"{base}#run-{run_id}"
        if entry["status"] == "known":
            entry["route"] = known[sig]
            if known[sig].startswith("http"):
                entry["issue_url"] = known[sig]
            report["known"].append(sig)
        elif f["class"] == "triage":
            entry["route"] = "needs triage"
            report["triage"].append(sig)
        elif new_issues >= a.max_issues:
            entry["route"] = "not filed (issue cap)"
            report["skipped_cap"].append(sig)
        elif not a.file_issues:
            entry["route"] = "not filed (dry run)"
            report["dry_run"].append(sig)
        else:
            video = f"{base}l1/{run_id}/{f['id']}/{entry['videos'][0]}" if entry["videos"] else ""
            issue = file_beta_issue.file_issue(dict(f, source="L1 agent"), a.repo, page_url,
                                               f"{base}l1/{run_id}/{f['id']}/", video, a.gh)
            entry["route"] = f"#{issue['number']}" if issue.get("number") else "filed"
            entry["issue_url"] = issue["url"]
            if issue["new"]:
                new_issues += 1
            report["filed"].append({"signature": sig, **issue})
        findings.append(entry)

    runs_path = pages / "beta" / "l1" / "runs.json"
    runs = json.loads(runs_path.read_text()) if runs_path.exists() else []
    runs = [r for r in runs if r["run"] != run_id]
    runs.insert(0, {
        "run": run_id, "date": date, "games": len(summary.get("games", [])),
        "rounds": summary.get("rounds", 0), "calls": summary.get("calls", 0),
        "tool_tokens_est": int(summary.get("tool_tokens_est", 0)), "agent_cost": a.agent_cost,
        "findings": findings,
    })
    runs = runs[:MAX_RUNS]
    runs_path.parent.mkdir(parents=True, exist_ok=True)
    runs_path.write_text(json.dumps(runs, indent=1) + "\n")
    report["page"] = str(write_page(pages, runs, base))

    new_lines = []
    for f in findings:
        if f["status"] != "new" or f["route"].startswith("not filed"):
            continue  # Unfiled crashes stay unlogged, so the next run files them.
        route_cell = f.get("issue_url") or f["route"]
        title = f["title"].replace("|", "/")
        new_lines.append(f"| {date} | `{f['signature']}` | {f['kind']} | {title} | {route_cell} |")
    if new_lines:
        text = log_path.read_text() if log_path.exists() else LOG_HEADER
        if not text.endswith("\n"):
            text += "\n"
        log_path.parent.mkdir(parents=True, exist_ok=True)
        log_path.write_text(text + "\n".join(new_lines) + "\n")
    report["logged"] = len(new_lines)
    if a.push:
        report["push"] = push(pages, run_id)
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--pages-dir", required=True)
    ap.add_argument("--log", default=".the-intern/beta-findings.md")
    ap.add_argument("--base-url", default="https://thedeepestspace.github.io/tbgwaf")
    ap.add_argument("--visual-tests", default="")
    ap.add_argument("--server", default="")
    ap.add_argument("--agent-cost", default="")
    ap.add_argument("--file-issues", action="store_true")
    ap.add_argument("--max-issues", type=int, default=3)
    ap.add_argument("--repo", default="TheDeepestSpace/tbgwaf")
    ap.add_argument("--gh", default="gh")
    ap.add_argument("--push", action="store_true")
    a = ap.parse_args(argv)
    print(json.dumps(route(a), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
