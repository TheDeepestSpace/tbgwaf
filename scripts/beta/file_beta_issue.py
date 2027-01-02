#!/usr/bin/env python3
"""Deterministic beta-tester issue filer (no LLM involved).

  file_beta_issue.py FINDING.json [--repo OWNER/NAME] [--page-url URL]
                     [--artifact-url URL] [--video-url URL] [--scenario FILE]
                     [--owner LOGIN] [--gh gh] [--dry-run]

Files one GitHub issue per finding, whatever its kind: crash-class (crash /
assert / hang / desync) and triage-class (gameplay / rule / exploit) alike.
Each issue carries the labels `beta-tester-l1` and `beta-tester` (plus
`needs-triage` for triage-class findings), is assigned to the owner and
mentions them, so they are notified and can close it as not useful.

Dedup: an issue (open or closed) labelled `beta-tester-l1` or `beta-tester`
whose body carries the signature is returned instead of filing a new one.
A closed issue is never reopened or refiled. Prints
{"number", "url", "state", "new"} as JSON (with --dry-run also the title,
labels and body it would file). L1's router (beta_route.py) calls it.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

LABEL = "beta-tester-l1"
LABELS = {  # name -> (color, description); created on first use.
    "beta-tester-l1": ("d93f0b", "Found by the beta tester L1 agent"),
    "beta-tester": ("d93f0b", "Auto-filed by the scheduled beta tester (fuzzer)"),
    "needs-triage": ("fbca04", "Judgement call: the owner decides whether it is a bug"),
}
DEDUP_LABELS = ("beta-tester-l1", "beta-tester")
OWNER = "TheDeepestSpace"
MAX_DETAILS = 6000
MAX_INLINE_SCENARIO = 15000


def run(gh, args, check=True):
    out = subprocess.run([gh] + args, capture_output=True, text=True)
    if check and out.returncode != 0:
        raise RuntimeError(f"{gh} {' '.join(args[:3])} failed: {out.stderr.strip()}")
    return out.stdout


def existing_issue(gh, repo, signature):
    """The filed issue (open or closed) carrying this signature, or None."""
    for label in DEDUP_LABELS:
        out = run(gh, ["issue", "list", "--repo", repo, "--label", label, "--state", "all",
                       "--search", f'"{signature}" in:body', "--json", "number,url,state", "--limit", "5"])
        issues = json.loads(out or "[]")
        if issues:
            return issues[0]
    return None


def labels_for(finding):
    labels = ["beta-tester-l1", "beta-tester"]
    if finding.get("class") != "crash":
        labels.append("needs-triage")
    return labels


def title_for(finding):
    return f"[beta] {finding['kind']}: {finding['title']}"[:180]


def body_for(finding, page_url, artifact_url, video_url, scenario_text="", owner=OWNER):
    details = finding.get("details", "")
    if len(details) > MAX_DETAILS:
        details = details[:MAX_DETAILS] + "\n... (truncated; full text in finding.json)"
    triage = finding.get("class") != "crash"
    art = artifact_url.rstrip("/") + "/" if artifact_url else ""
    lines = [
        f"Beta tester **{finding.get('source', 'L1 agent')}** finding, kind **{finding['kind']}** "
        f"({finding.get('map', '?')} seed {finding.get('seed', '?')}, round {finding.get('round', '?')}"
        f"{', ' + finding['date'] if finding.get('date') else ''}).",
        "",
        f"@{owner}: " + ("judgement call (`needs-triage`). Close as not planned if it isn't useful; "
                         "the beta tester never refiles a closed signature." if triage else
                         "detected automatically by the tool."),
        "",
        "Details (expected vs observed, rules reference):",
        "```",
        details.replace("```", "'''"),
        "```",
        "",
        "Reproduce (files from the artifacts link):",
        "```sh",
        "mkdir -p /tmp/beta && cp scenario.yaml /tmp/beta/",
        "build/tactics_net_scenario_tests build/tbgwaf_server_testctl /tmp/beta",
        "build/tactics_beta_play --replay repro.jsonl",
        "```",
        "",
    ]
    if scenario_text and len(scenario_text) <= MAX_INLINE_SCENARIO:
        lines += ["<details><summary>scenario.yaml</summary>", "", "```yaml",
                  scenario_text.rstrip("\n").replace("```", "'''"), "```", "</details>", ""]
    if page_url:
        lines.append(f"- Beta page entry: {page_url}")
    if art:
        lines.append(f"- Artifacts: {art} ([scenario.yaml]({art}scenario.yaml), "
                     f"[repro.jsonl]({art}repro.jsonl), [finding.json]({art}finding.json))")
    if video_url:
        lines.append(f"- Video: {video_url}")
    lines += ["", f"Signature: `{finding['signature']}` (dedup key; keep it in the body)."]
    return "\n".join(lines) + "\n"


def create_issue(finding, repo, page_url="", artifact_url="", video_url="", gh="gh", dry_run=False,
                 scenario_text="", owner=OWNER):
    """Files the issue without looking for an existing one first."""
    title = title_for(finding)
    labels = labels_for(finding)
    body = body_for(finding, page_url, artifact_url, video_url, scenario_text, owner)
    if dry_run:
        return {"number": None, "url": None, "state": None, "new": True, "title": title,
                "labels": labels, "assignee": owner, "body": body}
    for label in labels:
        color, desc = LABELS[label]
        run(gh, ["label", "create", label, "--repo", repo, "--color", color, "--description", desc],
            check=False)
    args = ["issue", "create", "--repo", repo, "--title", title, "--body", body, "--assignee", owner]
    for label in labels:
        args += ["--label", label]
    url = run(gh, args).strip().splitlines()[-1]
    tail = url.rstrip("/").split("/")[-1]
    return {"number": int(tail) if tail.isdigit() else None, "url": url, "state": "OPEN", "new": True}


def file_issue(finding, repo, page_url="", artifact_url="", video_url="", gh="gh", dry_run=False,
               scenario_text="", owner=OWNER):
    found = None
    try:
        found = existing_issue(gh, repo, finding["signature"])
    except (OSError, RuntimeError):
        if not dry_run:
            raise
    if found:
        return {"number": found["number"], "url": found["url"], "state": found.get("state"), "new": False}
    return create_issue(finding, repo, page_url, artifact_url, video_url, gh, dry_run, scenario_text, owner)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("finding")
    ap.add_argument("--repo", default="TheDeepestSpace/tbgwaf")
    ap.add_argument("--page-url", default="")
    ap.add_argument("--artifact-url", default="")
    ap.add_argument("--video-url", default="")
    ap.add_argument("--scenario", default="", help="scenario.yaml to inline in the body")
    ap.add_argument("--owner", default=OWNER)
    ap.add_argument("--gh", default="gh")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    finding = json.loads(Path(a.finding).read_text())
    scenario = Path(a.scenario).read_text() if a.scenario else ""
    print(json.dumps(file_issue(finding, a.repo, a.page_url, a.artifact_url, a.video_url, a.gh,
                                a.dry_run, scenario, a.owner)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
