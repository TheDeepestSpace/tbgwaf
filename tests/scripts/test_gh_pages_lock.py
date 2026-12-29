#!/usr/bin/env python3
"""check_gh_pages_lock.py: repo workflows pass; broad lock usage is rejected."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import check_gh_pages_lock as c  # noqa: E402

LOCK = "concurrency:\n  group: gh-pages-deploy\n"


def errs(text):
    with tempfile.TemporaryDirectory() as d:
        p = Path(d) / "w.yml"
        p.write_text(text)
        return c.check_workflow(p)


class T(unittest.TestCase):
    def test_repo_workflows_pass(self):
        self.assertEqual(c.check_dir(ROOT / ".github" / "workflows"), [])

    def test_missing_cancel_group_rejected(self):
        e = errs("on:\n  pull_request:\njobs:\n  a:\n    runs-on: x\n    steps: []\n")
        self.assertTrue(any("no workflow-level concurrency" in x for x in e))
        ok = errs("on: push\nconcurrency:\n  group: g\n  cancel-in-progress: true\njobs: {}\n")
        self.assertEqual(ok, [])

    def test_workflow_level_rejected(self):
        e = errs("on: push\n" + LOCK + "jobs:\n  a:\n    runs-on: x\n    steps: []\n")
        self.assertTrue(any("workflow level" in x for x in e))

    def test_heavy_job_rejected(self):
        e = errs("on: push\njobs:\n  a:\n    timeout-minutes: 10\n    " + LOCK.replace("\n  ", "\n      ").replace("concurrency", "concurrency", 1)
                 + "    steps:\n      - run: cmake --build b\n")
        self.assertTrue(any("cmake" in x for x in e))

    def test_missing_timeout_rejected(self):
        e = errs("on: push\njobs:\n  a:\n    concurrency:\n      group: gh-pages-deploy\n    steps:\n      - run: echo\n")
        self.assertTrue(any("timeout" in x for x in e))

    def test_light_job_ok(self):
        e = errs("on: push\nconcurrency:\n  group: g\n  cancel-in-progress: false\njobs:\n  a:\n    timeout-minutes: 20\n    concurrency:\n      group: gh-pages-deploy\n    steps:\n      - run: scripts/publish_to_preview.sh a b\n")
        self.assertEqual(e, [])


if __name__ == "__main__":
    unittest.main()
