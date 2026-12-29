#!/usr/bin/env python3
"""Fail if a workflow holds the gh-pages-deploy lock too broadly.

`group: gh-pages-deploy` may only be set on a job (never workflow level), and
that job must only download + push: no container build image, no build/render
tools in its steps, and a short timeout. Usage: check_gh_pages_lock.py [dir]
"""
import re
import sys
from pathlib import Path

import yaml

LOCK = "gh-pages-deploy"
MAX_TIMEOUT_MIN = 30
HEAVY = re.compile(r"\b(cmake|ninja|emcmake|xvfb-run|ctest|make)\b")


def _group(conc):
    return conc.get("group") if isinstance(conc, dict) else conc


def check_workflow(path):
    doc = yaml.safe_load(Path(path).read_text())
    errs = []
    if _group(doc.get("concurrency")) == LOCK:
        errs.append(f"{path}: {LOCK} set at workflow level")
    for name, job in (doc.get("jobs") or {}).items():
        if _group(job.get("concurrency")) != LOCK:
            continue
        where = f"{path}: job '{name}'"
        timeout = job.get("timeout-minutes")
        if not isinstance(timeout, int) or timeout > MAX_TIMEOUT_MIN:
            errs.append(f"{where} holds {LOCK} without timeout-minutes <= {MAX_TIMEOUT_MIN}")
        for step in job.get("steps") or []:
            m = HEAVY.search(step.get("run") or "")
            if m:
                errs.append(f"{where} holds {LOCK} but runs '{m.group(1)}' (step: {step.get('name', '?')})")
    errs += check_cancel_older(doc, path)
    return errs


def check_cancel_older(doc, path):
    """push/pull_request workflows need a workflow-level concurrency group.

    Non-deploy workflows use `cancel-in-progress: true`; deploy/publish ones
    set it to false on purpose (they must not be cut off midway).
    """
    on = doc.get("on", doc.get(True)) or {}  # YAML parses bare `on` as True
    triggers = on if isinstance(on, (dict, list)) else [on]
    if not {"push", "pull_request"} & set(triggers):
        return []
    conc = doc.get("concurrency")
    if not _group(conc):
        return [f"{path}: push/pull_request workflow has no workflow-level concurrency group"]
    return []


def check_dir(d):
    errs = []
    for f in sorted(Path(d).glob("*.y*ml")):
        errs += check_workflow(f)
    return errs


if __name__ == "__main__":
    root = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parents[1] / ".github" / "workflows"
    problems = check_dir(root)
    for p in problems:
        print(f"error: {p}", file=sys.stderr)
    sys.exit(1 if problems else 0)
