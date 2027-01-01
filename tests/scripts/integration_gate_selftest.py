#!/usr/bin/env python3
"""ctest integration_gate_selftest (issue #529): failing integration scenarios
must fail the gates, and the review page must agree with them.

Runs the fixtures in tests/integration_selftest/ (one passing control, one
failing assert, one screenshot against a deliberately wrong golden in
tests/integration_selftest_goldens/) through

  * tactics_integration_tests (the integration_tests shards): must exit 1 on
    the failing assert,
  * tactics_integration_visual --strict --no-video (the integration_visual_tests
    ctest and, with video, the integration_video jobs): must exit 1, failing
    both the assert and the golden diff,
  * scripts/generate_integration_review_page.py: results.json and index.html
    must mark exactly the scenarios the runner failed as failed.

  integration_gate_selftest.py --headless BIN --visual BIN --server BIN --out DIR
"""
import argparse
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCENARIOS = "tests/integration_selftest"
GOLDENS = "tests/integration_selftest_goldens"
EXPECT_HEADLESS_FAIL = {"assert_fails"}  # The headless suite ignores screenshots.
EXPECT_VISUAL_FAIL = {"assert_fails", "golden_mismatch"}
ALL = {"passes", "assert_fails", "golden_mismatch"}


def run(cmd):
    print("+", " ".join(map(str, cmd)), flush=True)
    r = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    sys.stdout.write(r.stdout)
    sys.stdout.write(r.stderr)
    return r


def verdicts(stdout):
    """{stem: 'PASS'|'FAIL'} from the runners' 'PASS stem'/'FAIL stem:' lines."""
    return {m.group(2): m.group(1)
            for m in re.finditer(r"^(PASS|FAIL) ([A-Za-z0-9_]+)", stdout, re.M)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--headless", required=True)
    ap.add_argument("--visual", required=True)
    ap.add_argument("--server", required=True)
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()
    errors = []

    def expect(cond, msg):
        if not cond:
            errors.append(msg)

    r = run([a.headless, "--server", a.server, "--dir", SCENARIOS])
    v = verdicts(r.stdout)
    expect(r.returncode == 1, f"integration_tests runner exited {r.returncode}, want 1")
    expect({s for s, x in v.items() if x == "FAIL"} == EXPECT_HEADLESS_FAIL and set(v) == ALL,
           f"integration_tests verdicts {v}, want FAIL only for {sorted(EXPECT_HEADLESS_FAIL)}")

    shutil.rmtree(a.out, ignore_errors=True)
    r = run([a.visual, "--strict", "--no-video", "--server", a.server, "--dir", SCENARIOS,
             "--goldens-dir", GOLDENS, "--out", a.out / "media"])
    runner_failed = {s for s, x in verdicts(r.stdout).items() if x == "FAIL"}
    expect(r.returncode == 1, f"integration_visual --strict exited {r.returncode}, want 1")
    expect(runner_failed == EXPECT_VISUAL_FAIL,
           f"integration_visual failed {sorted(runner_failed)}, want {sorted(EXPECT_VISUAL_FAIL)}")

    r = run([sys.executable, "-B", "scripts/generate_integration_review_page.py",
             "--scenario-dir", SCENARIOS, "--head", "selftest", "--out", a.out])
    expect(r.returncode == 0, f"page generator exited {r.returncode}")
    if r.returncode == 0:
        res = json.loads((a.out / "results.json").read_text())
        page_failed = set(res["failed"])
        expect(set(res["scenarios"]) == ALL, f"page lists {sorted(res['scenarios'])}")
        expect(page_failed == runner_failed,
               f"page fails {sorted(page_failed)} but the runner failed {sorted(runner_failed)}")
        page = (a.out / "index.html").read_text()
        for stem in ALL:
            want = "fail" if stem in EXPECT_VISUAL_FAIL else "pass"
            expect(re.search(rf'href="#{stem}">{stem}\s*<span class="status {want}">', page),
                   f"index.html does not show {stem} as {want}")
        expect('class="summary fail">2 of 3 scenarios failed' in page, "page summary wrong")

    for e in errors:
        print("ERROR:", e, file=sys.stderr)
    print("integration gate selftest:", "FAILED" if errors else "ok")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
