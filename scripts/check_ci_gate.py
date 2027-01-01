#!/usr/bin/env python3
"""Keep the single `ci-gate` check honest.

  check_ci_gate.py check [--root DIR]   drift check (run early in CI)
  check_ci_gate.py wait                 gate step: wait for external workflows

Every job in every workflow triggered by `pull_request` must be exactly one of:
  * in the `needs:` of the gate job (same workflow as the gate),
  * listed under "external" in .github/ci-gate.json (the gate waits on its
    check for the PR head SHA), or
  * listed under "excluded" there, with a reason.
Stale config entries (job no longer exists) also fail.
"""
import json, os, sys, time, urllib.request
from pathlib import Path

import yaml

CONFIG = ".github/ci-gate.json"


def load_workflows(root):
    out = {}
    for p in sorted((Path(root) / ".github/workflows").glob("*.y*ml")):
        doc = yaml.safe_load(p.read_text())
        triggers = doc.get(True, doc.get("on"))  # YAML 1.1 parses `on` as True
        if isinstance(triggers, str):
            triggers = [triggers]
        if triggers and "pull_request" in triggers:
            out[p.name] = doc.get("jobs") or {}
    return out


def check(root):
    cfg = json.loads((Path(root) / CONFIG).read_text())
    wfs = load_workflows(root)
    gate_wf, gate_job = cfg["gate_workflow"], cfg["gate_job"]
    errors = []
    gate = wfs.get(gate_wf, {}).get(gate_job)
    if gate is None:
        return [f"{gate_wf}: gate job '{gate_job}' not found"]
    needs = gate.get("needs") or []
    needs = [needs] if isinstance(needs, str) else list(needs)
    external = {f"{w}:{j}" for w, js in cfg.get("external", {}).items() for j in js}
    excluded = cfg.get("excluded", {})
    for key, reason in excluded.items():
        if not str(reason).strip():
            errors.append(f"excluded '{key}' has no reason")
    all_keys = set()
    for wf, jobs in wfs.items():
        for job in jobs:
            key = f"{wf}:{job}"
            all_keys.add(key)
            if wf == gate_wf:
                if job == gate_job:
                    continue
                covered = job in needs
            else:
                covered = key in external
            if covered and key in excluded:
                errors.append(f"{key} is both gated and excluded")
            elif not covered and key not in excluded:
                where = f"add it to needs of '{gate_job}'" if wf == gate_wf else f"add it to 'external' in {CONFIG}"
                errors.append(f"{key} is not covered by the gate: {where}, or exclude it with a reason in {CONFIG}")
    for n in needs:
        if n not in wfs[gate_wf]:
            errors.append(f"{gate_wf}: '{gate_job}' needs unknown job '{n}'")
    for key in sorted(external | set(excluded)):
        if key not in all_keys:
            errors.append(f"stale entry in {CONFIG}: {key} is not a pull_request job")
    return errors


def api(path):
    req = urllib.request.Request(
        f"https://api.github.com/repos/{os.environ['GITHUB_REPOSITORY']}/{path}",
        headers={"Authorization": f"Bearer {os.environ['GITHUB_TOKEN']}", "Accept": "application/vnd.github+json"})
    with urllib.request.urlopen(req, timeout=30) as r:
        return json.load(r)


def job_matches(display, job_id):
    # Display names: "id", "id (matrix)", or "caller / inner" for reusable workflows.
    return display == job_id or display.startswith((job_id + " (", job_id + " / "))


def external_state(cfg, sha):
    """Returns (pending, failed) job descriptions for the external workflows."""
    pending, failed = [], []
    runs = api(f"actions/runs?head_sha={sha}&event=pull_request&per_page=100")["workflow_runs"]
    for wf, job_ids in cfg.get("external", {}).items():
        # Newest run per workflow only (re-runs/synchronize supersede older runs).
        mine = [r for r in runs if r["path"].split("@")[0].endswith("/" + wf)]
        if not mine:
            continue  # path-filtered or not triggered: nothing to wait for
        run = max(mine, key=lambda r: r["run_number"])
        jobs = api(f"actions/runs/{run['id']}/jobs?per_page=100&filter=latest")["jobs"]
        for j in jobs:
            if not any(job_matches(j["name"], i) for i in job_ids):
                continue
            if j["status"] != "completed":
                pending.append(f"{wf}: {j['name']} ({j['status']})")
            elif j["conclusion"] not in ("success", "skipped"):
                failed.append(f"{wf}: {j['name']} ({j['conclusion']})")
        if run["status"] != "completed" and not jobs:
            pending.append(f"{wf}: run {run['id']} has no jobs yet")
    return pending, failed


# The pr-preview performance job alone takes up to ~2 h on slower runners.
def wait(timeout=int(os.environ.get("CI_GATE_TIMEOUT", "9000"))):
    cfg = json.loads(Path(CONFIG).read_text())
    sha = os.environ["PR_HEAD_SHA"]
    deadline = time.time() + timeout
    while True:
        pending, failed = external_state(cfg, sha)
        if failed:
            print("::error::failed external jobs:\n" + "\n".join(failed))
            return 1
        if not pending:
            print("external workflows green or absent")
            return 0
        if time.time() > deadline:
            print("::error::timed out waiting for:\n" + "\n".join(pending))
            return 1
        print("waiting for:", *pending, sep="\n  ")
        time.sleep(30)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "check"
    if cmd == "wait":
        sys.exit(wait())
    root = sys.argv[sys.argv.index("--root") + 1] if "--root" in sys.argv else "."
    errs = check(root)
    for e in errs:
        print(f"::error::{e}")
    print("ci-gate drift check:", "FAILED" if errs else "ok")
    sys.exit(1 if errs else 0)
