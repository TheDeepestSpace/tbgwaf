#!/usr/bin/env python3
"""Route one beta-tester L1 run: dedup, publish, file (no LLM).

  beta_route.py --run-dir beta-out --pages-dir GH_PAGES_CHECKOUT
                [--decisions beta-out/decisions.json] [--base-url URL]
                [--visual-tests build/tactics_visual_tests] [--server build/tbgwaf_server_testctl]
                [--agent-cost TEXT] [--file-issues] [--max-issues 10] [--repo OWNER/NAME]
                [--owner LOGIN] [--gh gh] [--push]

Reads `tactics_beta_play`'s output (summary.json + findings/f*/), then:
  * copies each finding's scenario.yaml / repro.jsonl (and, with
    --visual-tests, a `tactics_visual_tests --video` recording of the
    scenario) to <pages>/beta/l1/<run>/<finding>/;
  * files one GitHub issue per distinct finding of any kind through
    file_beta_issue.py (labels beta-tester-l1 + beta-tester, plus
    needs-triage for gameplay / rule / exploit; assigned to --owner).
    GitHub issues are the record: a signature already in an open or closed
    issue is linked, never refiled or reopened;
  * honours the agent's decisions file (a JSON list of
    {"signature", "action": "duplicate" | "skip", "issue": N}) for findings
    it matched to an existing issue under another signature;
  * files at most --max-issues new issues per run. Findings over the cap
    (and unfiled ones of earlier runs in runs.json) stay listed on the page
    as "not filed" and are filed first by the next run;
  * without --file-issues nothing is created: the report's "dry_run" list
    shows the title, labels, assignee and body of every issue it would file;
  * renders the "L1 agent" section of <pages>/beta/index.html (between the
    beta-l1 markers, so the rest of the page stays owned by L0) with per-run
    cost, each finding linked to its issue.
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
           "Every distinct finding is filed as a GitHub issue labelled <code>beta-tester-l1</code> "
           "(plus <code>needs-triage</code> for gameplay/rule/exploit judgement calls) and linked "
           "below; a signature that already has an issue, open or closed, is never refiled.</p>"]
    unfiled = [(r, f) for r in runs for f in r["findings"] if f["status"] == "new" and not f.get("issue_url")]
    out.append(f"<h3>Not filed yet ({len(unfiled)})</h3>")
    if unfiled:
        out.append("<p>Over the per-run issue cap (or a dry run); the next run files them first.</p>")
        out.append("<table><tr><th>Run</th><th>Kind</th><th>Finding</th><th>Repro</th></tr>")
        for r, f in unfiled:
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


def load_decisions(path):
    """The agent's per-signature calls for findings it matched to an existing issue."""
    if not path or not Path(path).exists():
        return {}
    out = {}
    for d in json.loads(Path(path).read_text()):
        if d.get("action") in ("duplicate", "skip") and d.get("signature") and d.get("issue"):
            out[d["signature"]] = d
    return out


class Router:
    def __init__(self, a, base, report):
        self.a = a
        self.base = base
        self.report = report
        self.left = a.max_issues
        self.decisions = load_decisions(a.decisions)
        self.resolved = {}  # signature -> (route, issue_url) decided this run

    def lookup(self, sig):
        try:
            return file_beta_issue.existing_issue(self.a.gh, self.a.repo, sig)
        except (OSError, RuntimeError):
            if self.a.file_issues:
                raise
            return None  # Dry run without a usable gh: assume nothing is filed yet.

    def resolve(self, entry, run_id, src=None):
        """Links `entry` to its issue, filing one if needed. Returns True if it was already filed."""
        sig = entry["signature"]
        if sig in self.resolved:
            entry["route"], url = self.resolved[sig]
            if url:
                entry["issue_url"] = url
            return True
        d = self.decisions.get(sig)
        if d:
            number = int(str(d["issue"]).lstrip("#"))
            entry["route"] = f"#{number} ({d['action']})"
            entry["issue_url"] = f"https://github.com/{self.a.repo}/issues/{number}"
            self.report["decided"].append({"signature": sig, "action": d["action"], "number": number})
            self.resolved[sig] = (entry["route"], entry["issue_url"])
            return True
        found = self.lookup(sig)
        if found:
            closed = str(found.get("state", "")).upper() == "CLOSED"
            entry["route"] = f"#{found['number']}" + (" (closed)" if closed else "")
            entry["issue_url"] = found["url"]
            self.report["known"].append({"signature": sig, "number": found["number"],
                                         "state": found.get("state")})
            self.resolved[sig] = (entry["route"], entry["issue_url"])
            return True
        entry.pop("issue_url", None)
        if self.left <= 0:
            entry["route"] = "not filed (issue cap)"
            self.report["skipped_cap"].append(sig)
            return False
        self.left -= 1
        art_dir = f"l1/{run_id}/{entry['id']}/"
        if src is not None and self.a.visual_tests and (src / "scenario.yaml").exists():
            entry["videos"] = record_video(self.a.visual_tests, self.a.server, src / "scenario.yaml",
                                           Path(self.a.pages_dir) / "beta" / art_dir)
        scenario = Path(self.a.pages_dir) / "beta" / art_dir / "scenario.yaml"
        video = f"{self.base}{art_dir}{entry['videos'][0]}" if entry.get("videos") else ""
        finding = dict(entry, source="L1 agent")
        issue = file_beta_issue.create_issue(
            finding, self.a.repo, f"{self.base}#run-{run_id}", self.base + art_dir, video, self.a.gh,
            dry_run=not self.a.file_issues,
            scenario_text=scenario.read_text() if scenario.exists() else "", owner=self.a.owner)
        if not self.a.file_issues:
            entry["route"] = "not filed (dry run)"
            self.report["dry_run"].append({"signature": sig, **issue})
            self.resolved[sig] = (entry["route"], None)
            return False
        entry["route"] = f"#{issue['number']}" if issue.get("number") else "filed"
        entry["issue_url"] = issue["url"]
        self.report["filed"].append({"signature": sig, **issue})
        self.resolved[sig] = (entry["route"], entry["issue_url"])
        return False


def route(a):
    run_dir = Path(a.run_dir)
    pages = Path(a.pages_dir)
    summary = json.loads((run_dir / "summary.json").read_text())
    run_id = summary["run"]
    date = datetime.date.today().isoformat()
    base = a.base_url.rstrip("/") + "/beta/"
    if a.decisions is None:
        a.decisions = str(run_dir / "decisions.json")
    report = {"run": run_id, "filed": [], "known": [], "decided": [], "backlog": [],
              "skipped_cap": [], "dry_run": []}
    router = Router(a, base, report)
    runs_path = pages / "beta" / "l1" / "runs.json"
    runs = json.loads(runs_path.read_text()) if runs_path.exists() else []
    runs = [r for r in runs if r["run"] != run_id]

    # Backlog first: earlier runs' findings that never got an issue (over the
    # cap, a dry run, or listed as "needs triage" before every finding was filed).
    for r in reversed(runs):
        for f in r["findings"]:
            if f.get("status") == "new" and not f.get("issue_url"):
                router.resolve(f, r["run"])
                report["backlog"].append({"run": r["run"], "signature": f["signature"], "route": f["route"]})

    run_out = pages / "beta" / "l1" / run_id
    findings = []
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
        entry = dict(f, files=files, videos=[])
        entry.setdefault("date", date)
        known = router.resolve(entry, run_id, src)
        entry["status"] = "known" if known else "new"
        findings.append(entry)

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
    if a.push:
        report["push"] = push(pages, run_id)
    return report


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--pages-dir", required=True)
    ap.add_argument("--decisions", default=None, help="default: RUN_DIR/decisions.json")
    ap.add_argument("--base-url", default="https://thedeepestspace.github.io/tbgwaf")
    ap.add_argument("--visual-tests", default="")
    ap.add_argument("--server", default="")
    ap.add_argument("--agent-cost", default="")
    ap.add_argument("--file-issues", action="store_true")
    ap.add_argument("--max-issues", type=int, default=10)
    ap.add_argument("--repo", default="TheDeepestSpace/tbgwaf")
    ap.add_argument("--owner", default=file_beta_issue.OWNER)
    ap.add_argument("--gh", default="gh")
    ap.add_argument("--push", action="store_true")
    a = ap.parse_args(argv)
    print(json.dumps(route(a), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
