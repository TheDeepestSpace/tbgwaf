#!/usr/bin/env python3
"""Dedup / status / issue-action tests of scripts/beta_tester.py (issue #458)."""
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import beta_tester as bt  # noqa: E402


def finding(sig, freq=1, invariant="crash", category="SIGSEGV"):
    return {"signature": sig, "invariant": invariant, "category": category, "frequency": freq,
            "detail": "boom", "mode": "in-process", "map": "arena 30m", "seed": 7,
            "steps_original": 30, "steps_shrunk": 4, "dir": f"findings/{sig}"}


def run(run_id, commit, *findings, date="2026-12-25T00:00:00Z"):
    return {"run_id": run_id, "commit": commit, "date": date, "cases": 50, "net_cases": 10,
            "seeds": [1, 2, 3], "findings": list(findings)}


def report_all(state, actions, commit):
    """What publish does after the gh calls succeed."""
    n = 100
    for kind, sig in actions:
        n += 1
        bt.mark_reported(state, sig, commit, issue=n if kind == "create" else None)


class MergeTest(unittest.TestCase):
    def test_new_finding_creates_exactly_one_issue(self):
        state, actions, entry = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        self.assertEqual(actions, [("create", "crash-1")])
        self.assertEqual(state["findings"]["crash-1"]["status"], "new")
        self.assertEqual(entry["findings"][0]["status"], "new")

    def test_second_identical_run_adds_no_duplicate(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        report_all(state, actions, "aaa")
        state, actions, entry = bt.merge_run(state, run("r2", "aaa", finding("crash-1")))
        self.assertEqual(actions, [])  # Same commit, same frequency: silent.
        self.assertEqual(state["findings"]["crash-1"]["status"], "known")
        self.assertEqual(state["findings"]["crash-1"]["issue"], 101)
        self.assertEqual(len(state["findings"]), 1)
        self.assertEqual(entry["findings"][0]["status"], "known")

    def test_known_finding_comments_only_when_commit_or_frequency_changes(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1", freq=2)))
        report_all(state, actions, "aaa")
        state, actions, _ = bt.merge_run(state, run("r2", "aaa", finding("crash-1", freq=5)))
        self.assertEqual(actions, [("comment", "crash-1")])
        report_all(state, actions, "aaa")
        state, actions, _ = bt.merge_run(state, run("r3", "bbb", finding("crash-1", freq=5)))
        self.assertEqual(actions, [("comment", "crash-1")])
        report_all(state, actions, "bbb")
        state, actions, _ = bt.merge_run(state, run("r4", "bbb", finding("crash-1", freq=5)))
        self.assertEqual(actions, [])
        self.assertEqual(state["findings"]["crash-1"]["issue"], 101)

    def test_new_issues_capped_per_run_rest_filed_later(self):
        fs = [finding(f"crash-{i}") for i in range(5)]
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", *fs), max_new=3)
        self.assertEqual([a for a, _ in actions], ["create"] * 3)
        report_all(state, actions, "aaa")
        state, actions, _ = bt.merge_run(state, run("r2", "aaa", *fs), max_new=3)
        self.assertEqual(sorted(s for k, s in actions if k == "create"), ["crash-3", "crash-4"])

    def test_failed_issue_creation_is_retried(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        # gh failed: nothing marked reported.
        state, actions, _ = bt.merge_run(state, run("r2", "aaa", finding("crash-1")))
        self.assertEqual(actions, [("create", "crash-1")])

    def test_recheck_marks_fixed_without_closing(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        report_all(state, actions, "aaa")
        recheck = [{"signature_expected": "crash-1", "reproduced": False, "signature": ""}]
        state, actions, entry = bt.merge_run(state, run("r2", "bbb"), recheck)
        self.assertEqual(actions, [])
        self.assertEqual(state["findings"]["crash-1"]["status"], "fixed")
        self.assertEqual(state["findings"]["crash-1"]["fixed_at"]["commit"], "bbb")
        self.assertEqual(state["findings"]["crash-1"]["issue"], 101)  # Still linked.
        self.assertEqual(entry["fixed"], ["crash-1"])

    def test_recheck_still_reproducing_stays_open(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        recheck = [{"signature_expected": "crash-1", "reproduced": True, "signature": "crash-1"}]
        state, _, entry = bt.merge_run(state, run("r2", "bbb"), recheck)
        self.assertEqual(state["findings"]["crash-1"]["status"], "known")
        self.assertEqual(entry["fixed"], [])
        # Reproducing as a *different* signature means this one is gone.
        recheck = [{"signature_expected": "crash-1", "reproduced": True, "signature": "crash-2"}]
        state, _, _ = bt.merge_run(state, run("r3", "ccc"), recheck)
        self.assertEqual(state["findings"]["crash-1"]["status"], "fixed")

    def test_fixed_finding_that_returns_is_regressed_not_duplicated(self):
        state, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        report_all(state, actions, "aaa")
        state, _, _ = bt.merge_run(state, run("r2", "bbb"),
                                   [{"signature_expected": "crash-1", "reproduced": False}])
        state, actions, _ = bt.merge_run(state, run("r3", "ccc", finding("crash-1")))
        self.assertEqual(state["findings"]["crash-1"]["status"], "regressed")
        self.assertEqual(actions, [("comment", "crash-1")])
        self.assertNotIn("fixed_at", state["findings"]["crash-1"])

    def test_harness_failures_are_not_filed(self):
        _, actions, _ = bt.merge_run(None, run("r1", "aaa", finding("net-harness-1", invariant="net-harness")))
        self.assertEqual(actions, [])

    def test_runs_history_is_bounded_and_newest_first(self):
        state = None
        for i in range(bt.MAX_RUNS_KEPT + 5):
            state, _, _ = bt.merge_run(state, run(f"r{i}", "aaa"))
        self.assertEqual(len(state["runs"]), bt.MAX_RUNS_KEPT)
        self.assertEqual(state["runs"][0]["id"], f"r{bt.MAX_RUNS_KEPT + 4}")

    def test_runs_to_keep_retains_repro_of_old_findings(self):
        state, _, _ = bt.merge_run(None, run("r0", "aaa", finding("crash-old")))
        for i in range(1, bt.MAX_RUNS_KEPT + 3):
            state, _, _ = bt.merge_run(state, run(f"r{i}", "aaa"))
        keep = bt.runs_to_keep(state)
        self.assertIn("r0", keep)  # crash-old's repro lives there.
        self.assertNotIn("r1", keep)
        self.assertIn(f"r{bt.MAX_RUNS_KEPT + 2}", keep)

    def test_page_and_issue_text_render(self):
        state, _, entry = bt.merge_run(None, run("r1", "aaa", finding("crash-1")))
        page = bt.render_page(state, "o/r")
        self.assertIn('id="r1-crash-1"', page)
        self.assertIn("runs/r1/crash-1/repro.yaml", page)
        body = bt.issue_body(state["findings"]["crash-1"], finding("crash-1"), entry,
                             "https://x/beta/", "o/r", "name: x\n", "")
        self.assertIn("```yaml\nname: x\n```", body)
        self.assertIn("https://x/beta/#r1-crash-1", body)
        self.assertIn("crash-1", bt.issue_title(state["findings"]["crash-1"]))

    def test_publish_end_to_end_dry_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            d = tmp / "out" / "findings" / "crash-1"
            d.mkdir(parents=True)
            (d / "repro.yaml").write_text("name: x\n")
            (d / "blue.webm").write_bytes(b"x")
            import json
            r = run("r1", "aaa", finding("crash-1"))
            del r["run_id"]
            (tmp / "out" / "findings.json").write_text(json.dumps(r))
            args = type("A", (), dict(findings=str(tmp / "out"), pages=str(tmp / "prev"),
                                      site=str(tmp / "site"), repo="o/r", page_url="https://x/beta/",
                                      recheck=None, run_id="r1", file_issues=False, max_new=3))
            bt.cmd_publish(args)
            self.assertTrue((tmp / "site" / "runs" / "r1" / "crash-1" / "blue.webm").is_file())
            state = json.loads((tmp / "site" / bt.STATE_FILE).read_text())
            self.assertEqual(list(state["findings"]), ["crash-1"])
            self.assertIn("blue.webm", (tmp / "site" / "index.html").read_text())

    def test_publish_page_keeps_the_l1_section(self):
        block = f"{bt.L1_BEGIN}\n<section>L1 {{run}}</section>\n{bt.L1_END}"
        page = bt.render_page(bt.empty_state(), "o/r", f"<body>old{block}</body>")
        self.assertIn(block, page)
        self.assertNotIn("old", page)
        self.assertIn(bt.L1_BEGIN, bt.render_page(bt.empty_state(), "o/r"))


if __name__ == "__main__":
    unittest.main()
