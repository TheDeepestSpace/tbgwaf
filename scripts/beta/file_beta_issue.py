#!/usr/bin/env python3
"""Deterministic beta-tester issue filer (no LLM involved).

  file_beta_issue.py FINDING.json [--repo OWNER/NAME] [--page-url URL]
                     [--artifact-url URL] [--video-url URL] [--gh gh] [--dry-run]

Files one GitHub issue for a crash-class finding (crash / assert / hang /
desync) with the `beta-tester` label, unless an issue carrying the same
signature already exists (open or closed): then it returns that one. Prints
{"number", "url", "new"} as JSON. Shared by the beta tester levels: L1's
router (beta_route.py) calls it; the L0 fuzzer is meant to call it the same
way so both dedup on one signature space.
"""
import argparse
import json
import subprocess
import sys
from pathlib import Path

LABEL = "beta-tester"
MAX_DETAILS = 6000


def run(gh, args, check=True):
    out = subprocess.run([gh] + args, capture_output=True, text=True)
    if check and out.returncode != 0:
        raise RuntimeError(f"{gh} {' '.join(args[:3])} failed: {out.stderr.strip()}")
    return out.stdout


def existing_issue(gh, repo, signature):
    out = run(gh, ["issue", "list", "--repo", repo, "--label", LABEL, "--state", "all",
                   "--search", f'"{signature}" in:body', "--json", "number,url,state", "--limit", "5"])
    issues = json.loads(out or "[]")
    return issues[0] if issues else None


def body_for(finding, page_url, artifact_url, video_url):
    details = finding.get("details", "")
    if len(details) > MAX_DETAILS:
        details = details[:MAX_DETAILS] + "\n... (truncated; full text in finding.json)"
    lines = [
        f"Beta tester **{finding.get('source', 'L1 agent')}** found a **{finding['kind']}** "
        f"({finding.get('map', '?')} seed {finding.get('seed', '?')}, round {finding.get('round', '?')}).",
        "",
        "```",
        details.replace("```", "'''"),
        "```",
        "",
        "Reproduce:",
        "```sh",
        "# scenario.yaml / repro.jsonl from the artifacts link below",
        "mkdir -p /tmp/beta && cp scenario.yaml /tmp/beta/",
        "build/tactics_net_scenario_tests build/tbgwaf_server_testctl /tmp/beta",
        "build/tactics_beta_play --replay repro.jsonl",
        "```",
        "",
    ]
    if page_url:
        lines.append(f"- Beta page: {page_url}")
    if artifact_url:
        lines.append(f"- Artifacts: {artifact_url}")
    if video_url:
        lines.append(f"- Video: {video_url}")
    lines += ["", f"Signature: `{finding['signature']}` (dedup key; keep it in the body)."]
    return "\n".join(lines) + "\n"


def file_issue(finding, repo, page_url="", artifact_url="", video_url="", gh="gh", dry_run=False):
    if finding.get("class") != "crash":
        raise ValueError("only crash-class findings are filed; triage findings stay on the page")
    title = f"[beta] {finding['kind']}: {finding['title']}"[:180]
    body = body_for(finding, page_url, artifact_url, video_url)
    if dry_run:
        return {"number": None, "url": None, "new": True, "title": title, "body": body}
    found = existing_issue(gh, repo, finding["signature"])
    if found:
        return {"number": found["number"], "url": found["url"], "new": False}
    run(gh, ["label", "create", LABEL, "--repo", repo, "--color", "d93f0b",
             "--description", "Found by the automated beta tester"], check=False)
    url = run(gh, ["issue", "create", "--repo", repo, "--title", title, "--label", LABEL,
                   "--body", body]).strip().splitlines()[-1]
    number = int(url.rstrip("/").split("/")[-1]) if url.rstrip("/").split("/")[-1].isdigit() else None
    return {"number": number, "url": url, "new": True}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("finding")
    ap.add_argument("--repo", default="TheDeepestSpace/tbgwaf")
    ap.add_argument("--page-url", default="")
    ap.add_argument("--artifact-url", default="")
    ap.add_argument("--video-url", default="")
    ap.add_argument("--gh", default="gh")
    ap.add_argument("--dry-run", action="store_true")
    a = ap.parse_args(argv)
    finding = json.loads(Path(a.finding).read_text())
    print(json.dumps(file_issue(finding, a.repo, a.page_url, a.artifact_url, a.video_url, a.gh, a.dry_run)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
