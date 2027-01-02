import json, sys, tempfile, unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "scripts"))
import check_ci_gate as cg

CI = """
on: {pull_request: {}}
jobs:
  a: {runs-on: x}
  b: {runs-on: x}
  ci-gate: {needs: [%s], runs-on: x}
"""
OTHER = "on:\n  pull_request:\n    paths: ['x']\njobs:\n  build: {runs-on: x}\n  deploy: {runs-on: x}\n"
PUSH_ONLY = "on: {push: {}}\njobs:\n  z: {runs-on: x}\n"


def repo(ci_needs="a, b", cfg=None, other=OTHER):
    d = Path(tempfile.mkdtemp())
    (d / ".github/workflows").mkdir(parents=True)
    (d / ".github/workflows/ci.yml").write_text(CI % ci_needs)
    (d / ".github/workflows/other.yml").write_text(other)
    (d / ".github/workflows/push.yml").write_text(PUSH_ONLY)
    base = {"gate_workflow": "ci.yml", "gate_job": "ci-gate",
            "excluded": {"other.yml:build": "builds", "other.yml:deploy": "deploys"}}
    (d / ".github/ci-gate.json").write_text(json.dumps(cfg or base))
    return d


class Test(unittest.TestCase):
    def test_clean(self):
        self.assertEqual(cg.check(repo()), [])

    def test_job_missing_from_gate(self):
        errs = cg.check(repo(ci_needs="a"))
        self.assertEqual(len(errs), 1)
        self.assertIn("ci.yml:b", errs[0])

    def test_new_job_in_other_workflow_unlisted(self):
        errs = cg.check(repo(other=OTHER + "  extra: {runs-on: x}\n"))
        self.assertEqual(len(errs), 1)
        self.assertIn("other.yml:extra", errs[0])
        self.assertIn("move it into ci.yml", errs[0])

    def test_gate_workflow_job_can_be_excluded(self):
        cfg = {"gate_workflow": "ci.yml", "gate_job": "ci-gate",
               "excluded": {"ci.yml:b": "publishes", "other.yml:build": "x", "other.yml:deploy": "x"}}
        self.assertEqual(cg.check(repo(ci_needs="a", cfg=cfg)), [])

    def test_allowlisted_job_ok_and_needs_reason(self):
        cfg = {"gate_workflow": "ci.yml", "gate_job": "ci-gate",
               "excluded": {"other.yml:build": "x", "other.yml:deploy": " "}}
        errs = cg.check(repo(cfg=cfg))
        self.assertEqual(len(errs), 1)
        self.assertIn("no reason", errs[0])

    def test_removed_job_makes_allowlist_stale(self):
        errs = cg.check(repo(other="on: {pull_request: {}}\njobs:\n  build: {runs-on: x}\n"))
        self.assertTrue(any("stale" in e and "other.yml:deploy" in e for e in errs))

    def test_gate_needs_unknown_job(self):
        errs = cg.check(repo(ci_needs="a, b, gone"))
        self.assertTrue(any("unknown job 'gone'" in e for e in errs))

    def test_gated_and_excluded(self):
        cfg = {"gate_workflow": "ci.yml", "gate_job": "ci-gate",
               "excluded": {"ci.yml:a": "x", "other.yml:build": "x", "other.yml:deploy": "x"}}
        self.assertTrue(any("both" in e for e in cg.check(repo(cfg=cfg))))

    def test_external_config_rejected(self):
        cfg = {"gate_workflow": "ci.yml", "gate_job": "ci-gate", "external": {"other.yml": ["build"]},
               "excluded": {"other.yml:build": "x", "other.yml:deploy": "x"}}
        self.assertTrue(any("'external' is no longer supported" in e for e in cg.check(repo(cfg=cfg))))

    def test_real_repo_is_clean(self):
        self.assertEqual(cg.check(Path(__file__).resolve().parents[2]), [])


if __name__ == "__main__":
    unittest.main()
