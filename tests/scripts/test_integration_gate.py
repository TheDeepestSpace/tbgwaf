"""Issue #529: whatever the integration review page marks failed must fail a
check covered by ci-gate. Pins the page's pass/fail rule and the CI wiring
(no ctest -E filter silently drops the screenshot-golden suite, the filming
jobs run --strict and are gated)."""
import json, re, sys, tempfile, unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import generate_integration_review_page as page  # noqa: E402

# ctest names that must run in a gated job of ci.yml.
GATED_CTESTS = ("integration_visual_tests", "integration_gate_selftest")


def workflow(name):
    return yaml.safe_load((ROOT / ".github/workflows" / name).read_text())


def step_runs(job):
    return [s.get("run", "") for s in job.get("steps", [])]


class Verdict(unittest.TestCase):
    def test_rule(self):
        self.assertEqual(page.verdict(None), "not filmed")
        self.assertEqual(page.verdict({"passed": True, "failures": []}), "pass")
        self.assertEqual(page.verdict({"passed": False, "failures": ["x"]}), "fail")
        self.assertEqual(page.verdict({}), "fail")  # No verdict is not a pass.
        self.assertEqual(page.verdict({"passed": "true"}), "fail")

    def test_page_and_results_agree(self):
        d = Path(tempfile.mkdtemp())
        for stem, tl in {"ok": {"passed": True, "failures": []},
                         "bad": {"passed": False, "failures": ["screenshot x: differ"]}}.items():
            (d / "media" / stem).mkdir(parents=True)
            (d / "media" / stem / "timeline.json").write_text(json.dumps(tl))
        stems = ["bad", "missing", "ok"]
        html = page.build_page(stems, d / "media", head="0123456789", repo="o/r", pr="7")
        res = page.results(page.load_timelines(stems, d / "media"), "0123456789")
        self.assertEqual(res["failed"], ["bad", "missing"])
        self.assertEqual(res["scenarios"]["ok"], "pass")
        for stem, cls, label in (("bad", "fail", "fail"), ("missing", "fail", "not filmed"),
                                 ("ok", "pass", "pass")):
            self.assertRegex(html, rf'href="#{stem}">{stem}\s*<span class="status {cls}">{label}<')
        self.assertIn("2 of 3 scenarios failed", html)
        self.assertIn('<code>0123456</code>', html)
        self.assertIn('data-head="0123456789"', html)
        self.assertIn('data-pr="7"', html)


class Wiring(unittest.TestCase):
    def test_golden_suites_not_filtered_out_of_build_and_test(self):
        ci = workflow("ci.yml")
        self.assertIn("build-and-test", ci["jobs"]["ci-gate"]["needs"])
        runs = [r for r in step_runs(ci["jobs"]["build-and-test"]) if "ctest" in r]
        self.assertTrue(runs, "build-and-test runs no ctest")
        for r in runs:
            m = re.search(r"-E\s+'([^']*)'", r)
            for name in GATED_CTESTS:
                self.assertFalse(m and re.search(m.group(1), name),
                                 f"build-and-test's ctest -E filter drops {name}")
            self.assertNotRegex(r, r"\s-R\s", "a -R filter would drop the golden suites")

    def test_ctests_registered_strict(self):
        cmake = (ROOT / "CMakeLists.txt").read_text()
        for name in GATED_CTESTS:
            self.assertIn(f"NAME {name}", cmake)
        block = cmake[cmake.index("NAME integration_visual_tests"):][:400]
        self.assertIn("--strict", block)

    def test_integration_shards_gated(self):
        ci = workflow("ci.yml")
        self.assertIn("test-shard", ci["jobs"]["ci-gate"]["needs"])
        import ci_matrix
        self.assertIn("integration_tests", ci_matrix.BINARIES)

    def test_filming_jobs_strict_and_gated(self):
        job = workflow("pr-preview.yml")["jobs"]["integration_video"]
        film = [s for s in job["steps"] if "tactics_integration_visual" in s.get("run", "")]
        self.assertEqual(len(film), 1)
        self.assertIn("--strict", film[0]["run"])
        self.assertFalse(film[0].get("continue-on-error"), "filming must fail the job")
        self.assertFalse(job.get("continue-on-error"))
        cfg = json.loads((ROOT / ".github/ci-gate.json").read_text())
        self.assertIn("integration_video", cfg["external"]["pr-preview.yml"])


if __name__ == "__main__":
    unittest.main()
