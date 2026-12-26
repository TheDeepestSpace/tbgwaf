#!/usr/bin/env python3
"""Beta tester, level 0 (issue #458): everything after the fuzzer.

Deterministic and token-free: no agent is involved anywhere.

  beta_tester.py recheck --state STATE.json --pages PREV_BETA_DIR --fuzzer BIN
                         [--server BIN] --out DIR
      Re-runs the repro YAML of every open known finding on this build
      (tactics_beta_fuzzer --recheck) -> DIR/recheck.json.

  beta_tester.py videos --findings DIR --runner tactics_visual_tests
                        [--state STATE.json] [--max-videos 4]
      Films the shrunk repros (tactics_visual_tests --video --skip-goldens),
      new findings first, one WebM per team next to its repro.yaml. Run
      under xvfb-run.

  beta_tester.py publish --findings DIR --pages PREV_BETA_DIR --site OUT_DIR
                         --repo OWNER/REPO --page-url URL [--recheck FILE]
                         [--file-issues] [--max-new 3] [--run-id ID]
      Merges the run into beta-findings.json (dedup by signature; status
      new / known / fixed), copies the run's artifacts under runs/<id>/,
      renders index.html, and -- with --file-issues -- opens one issue per
      new finding (label beta-tester, at most --max-new per run) or comments
      on the existing one when the commit or frequency changed. Issues are
      never closed automatically.

The pure merge step (`merge_run`) is unit-tested in
tests/scripts/test_beta_tester.py.
"""
import argparse
import copy
import datetime as dt
import glob
import html
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path

STATE_FILE = "beta-findings.json"
# The L1 agent's section of the shared page, owned by scripts/beta/beta_route.py.
L1_BEGIN = "<!-- beta-l1:begin -->"
L1_END = "<!-- beta-l1:end -->"
LABEL = "beta-tester"
MAX_RUNS_KEPT = 30  # ~2 months at one run every 2 days.
# Fuzzer-infrastructure failures (the harness, not the game): shown on the
# page, never filed as game bugs.
UNFILED_INVARIANTS = {"harness", "net-harness"}


# --------------------------------------------------------------------------
# Pure state merge

def empty_state():
    return {"version": 1, "findings": {}, "runs": []}


def merge_run(state, run, recheck=None, max_new=3):
    """Folds one fuzzer run (findings.json contents, with `run_id` set) into
    `state`. Returns (new_state, actions, run_entry).

    actions: [("create", signature)] for findings that need a new issue (at
    most `max_new`), [("comment", signature)] for open findings with an
    issue whose commit or frequency changed since it was last reported.
    `recheck`: [{"signature": known_sig, "reproduced": bool}] for known open
    findings re-run on this build; one that no longer reproduces (and was
    not hit by this run) is marked fixed. Nothing is ever closed.
    """
    state = copy.deepcopy(state) if state else empty_state()
    findings = state.setdefault("findings", {})
    runs = state.setdefault("runs", [])
    commit = run.get("commit", "unknown")
    date = run.get("date", "")
    run_id = run["run_id"]
    actions = []
    created = 0
    entry_findings = []
    seen = set()

    for f in run.get("findings", []):
        sig = f["signature"]
        seen.add(sig)
        known = findings.get(sig)
        record = known or {
            "signature": sig,
            "invariant": f.get("invariant", ""),
            "category": f.get("category", ""),
            "first_seen": date,
            "first_commit": commit,
            "issue": None,
            "total_hits": 0,
            "last_reported_commit": None,
            "last_reported_frequency": None,
        }
        was_fixed = known is not None and known.get("status") == "fixed"
        record["status"] = "new" if known is None else ("regressed" if was_fixed else "known")
        record.update({
            "last_seen": date,
            "last_commit": commit,
            "frequency": f.get("frequency", 1),
            "detail": f.get("detail", ""),
            "mode": f.get("mode", ""),
            "map": f.get("map", ""),
            "repro": f"runs/{run_id}/{sig}/repro.yaml",
            "run": run_id,
        })
        record.pop("fixed_at", None)
        record["total_hits"] = record.get("total_hits", 0) + f.get("frequency", 1)
        findings[sig] = record
        status = record["status"]
        entry_findings.append(dict(f, status=status))

        if record.get("invariant") in UNFILED_INVARIANTS:
            continue
        if record.get("issue") is None:
            if created < max_new:
                actions.append(("create", sig))
                created += 1
        elif (record.get("last_reported_commit") != commit or
              record.get("last_reported_frequency") != record["frequency"]):
            actions.append(("comment", sig))

    fixed = []
    for item in recheck or []:
        sig = item.get("signature_expected") or item.get("known")
        if not sig or sig in seen or sig not in findings:
            continue
        record = findings[sig]
        if record.get("status") == "fixed" or item.get("skipped"):
            continue
        reproduced = item.get("reproduced") and item.get("signature") == sig
        if not reproduced:
            record["status"] = "fixed"
            record["fixed_at"] = {"date": date, "commit": commit, "run": run_id}
            fixed.append(sig)
        else:
            record["status"] = "known"
            record["last_seen"] = date
            record["last_commit"] = commit
    # Open findings neither hit nor rechecked keep their status ("new"
    # decays to "known" once a later run has passed).
    for sig, record in findings.items():
        if sig not in seen and record.get("status") == "new":
            record["status"] = "known"

    run_entry = {
        "id": run_id,
        "date": date,
        "commit": commit,
        "cases": run.get("cases", 0),
        "net_cases": run.get("net_cases", 0),
        "base_seed": run.get("base_seed"),
        "seed_count": len(run.get("seeds", [])),
        "duration_s": run.get("duration_s"),
        "inject": run.get("inject", ""),
        "findings": entry_findings,
        "fixed": fixed,
    }
    runs.insert(0, run_entry)
    del runs[MAX_RUNS_KEPT:]
    return state, actions, run_entry


def runs_to_keep(state):
    """Run directories still referenced: the listed runs plus the run each
    finding's latest repro lives in (a long-fixed finding keeps its repro)."""
    keep = {r["id"] for r in state.get("runs", [])}
    keep |= {rec["run"] for rec in state.get("findings", {}).values() if rec.get("run")}
    return keep


def mark_reported(state, sig, commit, issue=None):
    record = state["findings"][sig]
    if issue is not None:
        record["issue"] = issue
    record["last_reported_commit"] = commit
    record["last_reported_frequency"] = record.get("frequency")


# --------------------------------------------------------------------------
# Issue text

def issue_title(record):
    return f"Beta tester: {record['invariant']} ({record['category'][:70]}) [{record['signature']}]"


def issue_body(record, finding, run_entry, page_url, repo, repro_yaml, stack):
    anchor = f"{page_url}#{run_entry['id']}-{record['signature']}"
    media = f"{page_url}runs/{run_entry['id']}/{record['signature']}/"
    lines = [
        f"Found by the scheduled beta tester (issue #458) on `{run_entry['commit']}`.",
        "",
        f"- **Signature:** `{record['signature']}`",
        f"- **Invariant:** `{record['invariant']}` / `{record['category']}`",
        f"- **Detail:** {finding.get('detail', '')}",
    ]
    if finding.get("first_mismatch"):
        lines.append(f"- **First mismatching hash:** {finding['first_mismatch']}")
    if finding.get("frames"):
        lines.append("- **Top frames:** " + " ← ".join(f"`{x}`" for x in finding["frames"]))
    lines += [
        f"- **Mode:** {finding.get('mode', '')}, map {finding.get('map', '')}",
        f"- **Seed:** {finding.get('seed')} (hit {finding.get('frequency', 1)}x this run)",
        f"- **Shrunk:** {finding.get('steps_original')} → {finding.get('steps_shrunk')} steps",
        f"- **Commit:** https://github.com/{repo}/commit/{run_entry['commit']}",
        f"- **Beta page entry:** {anchor}",
        f"- **Videos / ReproLog:** {media} (`blue.webm`, `red.webm`, `repro.jsonl`)",
        "",
        "Reproduce: save the YAML as `repro.yaml`, then "
        "`build/tactics_beta_fuzzer --out /tmp/b"
        + (" --server build/tbgwaf_server_testctl" if finding.get("mode") == "net" else "")
        + " --recheck repro.yaml` (or run it with `tactics_scenario_tests` / "
        "`tactics_visual_tests --video --skip-goldens`; `lenient: true` lets refused clicks pass).",
        "",
        "<details><summary>Repro scenario (YAML)</summary>",
        "",
        "```yaml",
        repro_yaml.rstrip()[:40000],
        "```",
        "</details>",
    ]
    if stack:
        lines += ["", "<details><summary>Crash output</summary>", "", "```", stack[-5000:].rstrip(),
                  "```", "</details>"]
    lines += ["", "_Filed automatically by `.github/workflows/beta-tester.yml`; "
                  "deduped by signature, never auto-closed._"]
    return "\n".join(lines)


def comment_body(record, finding, run_entry, page_url):
    return (f"Still reproduces on `{run_entry['commit']}` ({run_entry['date']}): hit "
            f"{finding.get('frequency', 1)}x in {run_entry['cases']} cases. "
            f"Latest repro: {page_url}#{run_entry['id']}-{record['signature']}")


# --------------------------------------------------------------------------
# gh

def gh(*args, input_text=None):
    return subprocess.run(["gh", *args], check=True, capture_output=True, text=True,
                          input=input_text).stdout


def ensure_label(repo):
    try:
        gh("label", "create", LABEL, "--repo", repo, "--color", "d93f0b", "--force",
           "--description", "Auto-filed by the scheduled beta tester (fuzzer)")
    except subprocess.CalledProcessError as e:
        print(f"warning: could not ensure label: {e.stderr}", file=sys.stderr)


def create_issue(repo, title, body):
    out = gh("api", f"repos/{repo}/issues", "-X", "POST", "-f", f"title={title}",
             "-f", "body=" + body, "-f", f"labels[]={LABEL}")
    return json.loads(out)["number"]


def comment_issue(repo, number, body):
    gh("api", f"repos/{repo}/issues/{number}/comments", "-X", "POST", "-f", "body=" + body)


# --------------------------------------------------------------------------
# Page

PAGE = """<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<title>tbgwaf beta tester</title>
<style>
  body {{ font-family: system-ui, sans-serif; background: #15181d; color: #e8e8e8;
         margin: 2rem auto; max-width: 1200px; padding: 0 1rem; }}
  a {{ color: #7fb4ff; }}
  table {{ border-collapse: collapse; width: 100%; margin: 0.5rem 0 1.5rem; }}
  th, td {{ border-bottom: 1px solid #2c313a; padding: 0.35rem 0.5rem; text-align: left;
           vertical-align: top; font-size: 0.9rem; }}
  code {{ font-size: 0.85rem; }}
  .run {{ border: 1px solid #2c313a; border-radius: 6px; padding: 0.6rem 1rem; margin: 1rem 0; }}
  .finding {{ border-top: 1px solid #2c313a; padding: 0.6rem 0; }}
  .status {{ border-radius: 8px; padding: 0 0.45rem; font-size: 0.8rem; }}
  .status.new, .status.regressed {{ background: #7a2b2b; }}
  .status.known {{ background: #6b5a1e; }}
  .status.fixed {{ background: #1f5a33; }}
  video {{ width: 49%; background: #000; }}
  .muted {{ color: #8a919c; }}
  .pill {{ display: inline-block; padding: 0 .5rem; border-radius: 1rem; font-size: 12px; }}
  .crash {{ background: #7a2b2b; }}
  .triage {{ background: #6b5a1e; }}
  .pill.known {{ background: #3a404a; }}
</style></head>
<body>
<h1>Beta tester</h1>
<p class="nav"><a href="../">&larr; Game</a> · <a href="../scenarios/">Scenario review</a></p>
<p>Level 0 of the beta-tester plan (issue #458): a scheduled, no-LLM fuzzer plays random-valid
and adversarial WEGO rounds on random maps, in-process and through the networked server rig,
checking for crashes/hangs, ReproLog replay determinism, server/client desync,
<code>no_floating</code> after collapses and basic rule invariants. Each finding is shrunk to a
minimal scenario YAML and filmed. New findings are filed as
<a href="https://github.com/{repo}/issues?q=label%3Abeta-tester">beta-tester issues</a>.</p>
<h2>Findings</h2>
{summary}
<h2>Runs</h2>
{runs}
{l1}
</body></html>
"""


def esc(x):
    return html.escape(str(x if x is not None else ""), quote=True)


def l1_section(page):
    """The L1 block of a published page (empty markers if it has none)."""
    start = page.find(L1_BEGIN)
    end = page.find(L1_END, start)
    if start < 0 or end < 0:
        return f"{L1_BEGIN}\n{L1_END}"
    return page[start:end + len(L1_END)]


def render_page(state, repo, previous=""):
    rows = []
    order = {"new": 0, "regressed": 0, "known": 1, "fixed": 2}
    for rec in sorted(state["findings"].values(),
                      key=lambda r: (order.get(r.get("status"), 3), r.get("last_seen", "")),
                      reverse=False):
        issue = rec.get("issue")
        issue_html = (f'<a href="https://github.com/{esc(repo)}/issues/{issue}">#{issue}</a>'
                      if issue else '<span class="muted">—</span>')
        fixed = rec.get("fixed_at")
        rows.append(
            f'<tr><td><span class="status {esc(rec.get("status"))}">{esc(rec.get("status"))}</span></td>'
            f'<td><code>{esc(rec["signature"])}</code></td>'
            f'<td>{esc(rec.get("invariant"))} / {esc(rec.get("category"))}</td>'
            f'<td>{esc(rec.get("first_commit"))} → {esc(rec.get("last_commit"))}'
            + (f'<br>fixed by {esc(fixed.get("commit"))}' if fixed else "") + "</td>"
            f'<td>{esc(rec.get("total_hits"))}</td>'
            f'<td><a href="{esc(rec.get("repro"))}">repro.yaml</a></td><td>{issue_html}</td></tr>')
    summary = ("<table><tr><th>Status</th><th>Signature</th><th>Invariant</th><th>Seen (commits)</th>"
               "<th>Hits</th><th>Repro</th><th>Issue</th></tr>" + "".join(rows) + "</table>"
               if rows else "<p>No findings yet.</p>")

    runs = []
    for run in state.get("runs", []):
        items = []
        for f in run.get("findings", []):
            base = f"runs/{run['id']}/{f['signature']}/"
            vids = "".join(f'<video controls preload="none" src="{esc(base + v)}"></video>'
                           for v in f.get("videos", []))
            files = " · ".join(f'<a href="{esc(base + name)}">{esc(name)}</a>'
                               for name in f.get("files", ["repro.yaml"]))
            items.append(
                f'<div class="finding" id="{esc(run["id"])}-{esc(f["signature"])}">'
                f'<span class="status {esc(f.get("status"))}">{esc(f.get("status"))}</span> '
                f'<code>{esc(f["signature"])}</code> — {esc(f.get("invariant"))} / '
                f'{esc(f.get("category"))} ({esc(f.get("mode"))}, {esc(f.get("map"))}, '
                f'seed {esc(f.get("seed"))}, {esc(f.get("frequency"))}x, '
                f'{esc(f.get("steps_original"))}→{esc(f.get("steps_shrunk"))} steps)'
                f'<br><span class="muted">{esc(f.get("detail"))}</span>'
                + (f'<br><span class="muted">first mismatch: {esc(f["first_mismatch"])}</span>'
                   if f.get("first_mismatch") else "")
                + f"<br>{files}<br>{vids}</div>")
        fixed = ", ".join(f"<code>{esc(s)}</code>" for s in run.get("fixed", []))
        runs.append(
            f'<div class="run" id="{esc(run["id"])}"><b>{esc(run["date"])}</b> · commit '
            f'<a href="https://github.com/{esc(repo)}/commit/{esc(run["commit"])}">'
            f'<code>{esc(run["commit"])}</code></a> · {esc(run["cases"])} cases '
            f'({esc(run.get("net_cases"))} networked) · seeds {esc(run.get("base_seed"))} … '
            f'+{esc(max(0, (run.get("seed_count") or 0) - 1))} · {esc(run.get("duration_s"))} s'
            + (f' · <b>inject={esc(run["inject"])}</b>' if run.get("inject") else "")
            + (f"<br>No longer reproduces (fixed): {fixed}" if fixed else "")
            + ("".join(items) if items else '<p class="muted">No findings.</p>') + "</div>")
    return PAGE.format(repo=esc(repo), summary=summary,
                       runs="".join(runs) if runs else "<p>No runs yet.</p>",
                       l1=l1_section(previous))


# --------------------------------------------------------------------------
# Commands

def load_json(path, default):
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def cmd_recheck(args):
    state = load_json(Path(args.state), empty_state())
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    paths, sigs = [], []
    for sig, rec in state.get("findings", {}).items():
        if rec.get("status") == "fixed" or not rec.get("repro"):
            continue
        p = Path(args.pages) / rec["repro"]
        if p.is_file():
            paths.append(str(p))
            sigs.append(sig)
    results = []
    if paths:
        cmd = [args.fuzzer, "--out", str(out / "work")]
        if args.server:
            cmd += ["--server", args.server]
        subprocess.run(cmd + ["--recheck", *paths], check=False)
        got = load_json(out / "work" / "recheck.json", [])
        for sig, item in zip(sigs, got):
            results.append(dict(item, signature_expected=sig))
    (out / "recheck.json").write_text(json.dumps(results, indent=1))
    print(f"rechecked {len(results)} known finding(s)")


def cmd_videos(args):
    run = load_json(Path(args.findings) / "findings.json", None)
    if not run:
        print("no findings.json", file=sys.stderr)
        return
    # Software-GL filming is slow: new (or regressed) signatures first, then
    # known ones, at most --max-videos per run.
    known = load_json(Path(args.state), empty_state())["findings"] if args.state else {}

    def is_new(f):
        rec = known.get(f["signature"])
        return rec is None or rec.get("status") == "fixed"
    todo = sorted(run.get("findings", []), key=lambda f: not is_new(f))[:args.max_videos]
    for f in todo:
        d = Path(args.findings) / f["dir"]
        media = d / "media"
        try:
            subprocess.run([args.runner, "--skip-goldens", "--video", "--out-dir", str(media),
                            str(d / "repro.yaml")], check=False, timeout=args.timeout)
        except subprocess.TimeoutExpired:
            print(f"video for {f['signature']} timed out", file=sys.stderr)
        for webm in glob.glob(str(media / "*" / "*.webm")):
            shutil.copy(webm, d / Path(webm).name)
        shutil.rmtree(media, ignore_errors=True)
    print("videos recorded")


def cmd_publish(args):
    findings_dir = Path(args.findings)
    run = load_json(findings_dir / "findings.json", None)
    if run is None:
        sys.exit("no findings.json")
    pages = Path(args.pages) if args.pages else None
    state = load_json(pages / STATE_FILE, empty_state()) if pages else empty_state()
    run_id = args.run_id or f"{run.get('date', '')[:10]}-{run.get('commit', 'unknown')}"
    run["run_id"] = run_id
    recheck = load_json(args.recheck, []) if args.recheck else []

    site = Path(args.site)
    if pages and pages.is_dir() and pages.resolve() != site.resolve():
        shutil.copytree(pages, site, dirs_exist_ok=True)
    site.mkdir(parents=True, exist_ok=True)
    # Artifacts of this run: runs/<id>/<signature>/...
    for f in run.get("findings", []):
        src = findings_dir / f["dir"]
        dst = site / "runs" / run_id / f["signature"]
        dst.mkdir(parents=True, exist_ok=True)
        files = []
        for name in ("repro.yaml", "repro.jsonl", "stack.txt"):
            if (src / name).is_file():
                shutil.copy(src / name, dst / name)
                files.append(name)
        f["files"] = files
        f["videos"] = sorted(p.name for p in src.glob("*.webm"))
        for v in f["videos"]:
            shutil.copy(src / v, dst / v)

    state, actions, run_entry = merge_run(state, run, recheck, max_new=args.max_new)
    by_sig = {f["signature"]: f for f in run.get("findings", [])}
    if args.file_issues and actions:
        ensure_label(args.repo)
    for kind, sig in actions:
        record = state["findings"][sig]
        finding = by_sig[sig]
        if not args.file_issues:
            print(f"(dry run) would {kind} issue for {sig}")
            continue
        try:
            if kind == "create":
                d = findings_dir / finding["dir"]
                repro = (d / "repro.yaml").read_text() if (d / "repro.yaml").is_file() else ""
                stack = (d / "stack.txt").read_text() if (d / "stack.txt").is_file() else ""
                number = create_issue(args.repo, issue_title(record),
                                      issue_body(record, finding, run_entry, args.page_url,
                                                 args.repo, repro, stack))
                mark_reported(state, sig, run_entry["commit"], issue=number)
                print(f"opened #{number} for {sig}")
            else:
                comment_issue(args.repo, record["issue"],
                              comment_body(record, finding, run_entry, args.page_url))
                mark_reported(state, sig, run_entry["commit"])
                print(f"commented on #{record['issue']} for {sig}")
        except subprocess.CalledProcessError as e:
            print(f"warning: gh failed for {sig}: {e.stderr}", file=sys.stderr)
    # Reflect issue numbers on the run entry for the page.
    for f in run_entry["findings"]:
        f["issue"] = state["findings"][f["signature"]].get("issue")
    # Drop media of runs that fell off the history (gh-pages stays bounded;
    # the workflow publishes beta/ with REPLACE_DEST=1).
    keep = runs_to_keep(state)
    for d in (site / "runs").glob("*") if (site / "runs").is_dir() else []:
        if d.is_dir() and d.name not in keep:
            shutil.rmtree(d)
    (site / STATE_FILE).write_text(json.dumps(state, indent=1, sort_keys=True))
    index = site / "index.html"  # still the previous page at this point
    previous = index.read_text() if index.is_file() else ""
    index.write_text(render_page(state, args.repo, previous))
    print(f"published run {run_id}: {len(run_entry['findings'])} finding(s), "
          f"{len(run_entry['fixed'])} fixed, {len(actions)} issue action(s)")


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("recheck")
    r.add_argument("--state", required=True)
    r.add_argument("--pages", required=True)
    r.add_argument("--fuzzer", required=True)
    r.add_argument("--server")
    r.add_argument("--out", required=True)
    v = sub.add_parser("videos")
    v.add_argument("--findings", required=True)
    v.add_argument("--runner", required=True)
    v.add_argument("--timeout", type=int, default=1800, help="seconds per repro")
    v.add_argument("--state", help="previous beta-findings.json (films new findings first)")
    v.add_argument("--max-videos", type=int, default=4)
    u = sub.add_parser("publish")
    u.add_argument("--findings", required=True)
    u.add_argument("--pages", help="previously published beta/ directory (state + runs)")
    u.add_argument("--site", required=True)
    u.add_argument("--repo", required=True)
    u.add_argument("--page-url", required=True)
    u.add_argument("--recheck")
    u.add_argument("--run-id")
    u.add_argument("--file-issues", action="store_true")
    u.add_argument("--max-new", type=int, default=3)
    args = p.parse_args()
    {"recheck": cmd_recheck, "videos": cmd_videos, "publish": cmd_publish}[args.cmd](args)


if __name__ == "__main__":
    main()
