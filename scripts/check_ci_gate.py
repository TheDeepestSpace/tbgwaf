#!/usr/bin/env python3
"""Keep the single `ci-gate` check honest.

  check_ci_gate.py check [--root DIR]   drift check (run early in CI)

Every job in every workflow triggered by `pull_request` must be exactly one of:
  * in the `needs:` of the gate job (same workflow as the gate), or
  * listed under "excluded" in .github/ci-gate.json, with a reason.
Jobs in other pull_request workflows can only be excluded: the gate has no
way to wait for them, so gated work belongs in the gate's workflow.
Stale config entries (job no longer exists) also fail.
"""
import json, sys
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
    if "external" in cfg:
        errors.append(f"'external' is no longer supported in {CONFIG}: move those jobs into {gate_wf} "
                      f"and add them to needs of '{gate_job}'")
    gate = wfs.get(gate_wf, {}).get(gate_job)
    if gate is None:
        return errors + [f"{gate_wf}: gate job '{gate_job}' not found"]
    needs = gate.get("needs") or []
    needs = [needs] if isinstance(needs, str) else list(needs)
    excluded = cfg.get("excluded", {})
    for key, reason in excluded.items():
        if not str(reason).strip():
            errors.append(f"excluded '{key}' has no reason")
    all_keys = set()
    for wf, jobs in wfs.items():
        for job in jobs:
            key = f"{wf}:{job}"
            all_keys.add(key)
            if wf == gate_wf and job == gate_job:
                continue
            covered = wf == gate_wf and job in needs
            if covered and key in excluded:
                errors.append(f"{key} is both gated and excluded")
            elif not covered and key not in excluded:
                where = (f"add it to needs of '{gate_job}'" if wf == gate_wf
                         else f"move it into {gate_wf} and add it to needs of '{gate_job}'")
                errors.append(f"{key} is not covered by the gate: {where}, or exclude it with a reason in {CONFIG}")
    for n in needs:
        if n not in wfs[gate_wf]:
            errors.append(f"{gate_wf}: '{gate_job}' needs unknown job '{n}'")
    for key in sorted(excluded):
        if key not in all_keys:
            errors.append(f"stale entry in {CONFIG}: {key} is not a pull_request job")
    return errors


if __name__ == "__main__":
    root = sys.argv[sys.argv.index("--root") + 1] if "--root" in sys.argv else "."
    errs = check(root)
    for e in errs:
        print(f"::error::{e}")
    print("ci-gate drift check:", "FAILED" if errs else "ok")
    sys.exit(1 if errs else 0)
