#!/usr/bin/env python3
"""Beta tester L1 routing (issues #459, #552): every finding, crash- or
triage-class, is filed as an assigned `beta-tester-l1` issue (a fake `gh`
records the calls); a signature already in an open or closed issue is linked
but never refiled or reopened; the per-run cap defers extras to the next run;
a dry run only reports what it would file."""
import argparse
import json
import stat
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts" / "beta"))
import beta_route  # noqa: E402

FAKE_GH = """#!/usr/bin/env python3
import json, sys
from pathlib import Path
state = Path(__file__).with_name("gh_state.json")
s = json.loads(state.read_text()) if state.exists() else {"calls": [], "issues": []}
s["calls"].append(sys.argv[1:])
args = sys.argv[1:]
def opts(name):
    return [args[i + 1] for i, a in enumerate(args) if a == name]
if args[:2] == ["issue", "list"]:
    q = opts("--search")[0]
    label = opts("--label")[0]
    print(json.dumps([{k: i[k] for k in ("number", "url", "state")} for i in s["issues"]
                      if i["sig"] in q and label in i["labels"]]))
elif args[:2] == ["issue", "create"]:
    body = opts("--body")[0]
    n = 100 + len(s["issues"])
    sig = body.split("Signature: `")[1].split("`")[0]
    s["issues"].append({"number": n, "url": f"https://github.com/o/r/issues/{n}", "state": "OPEN",
                        "sig": sig, "labels": opts("--label"), "assignees": opts("--assignee"),
                        "body": body})
    print(f"https://github.com/o/r/issues/{n}")
state.write_text(json.dumps(s))
"""


def finding(fid, kind, cls, title, sig):
    return {"id": fid, "kind": kind, "class": cls, "title": title, "signature": sig,
            "details": "Observed: x.\\nExpected: y.\\nRules reference: README.md, Cover",
            "map": "arena", "seed": 5, "round": 2, "game": "g1"}


class RouteTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.pages = self.tmp / "pages"
        self.gh = self.tmp / "gh"
        self.gh.write_text(FAKE_GH)
        self.gh.chmod(self.gh.stat().st_mode | stat.S_IEXEC)
        self.crash = finding("f1", "crash", "crash", "tbgwaf_server killed by signal", "crash-aaaaaaaaaaaa")
        self.triage = finding("f2", "rule", "triage", "Grenade passes through a thin wall", "rule-bbbbbbbbbbbb")
        self.write_run("r1", [self.crash, self.triage])

    def write_run(self, run_id, findings):
        self.run = self.tmp / run_id
        for f in findings:
            d = self.run / "findings" / f["id"]
            d.mkdir(parents=True, exist_ok=True)
            (d / "finding.json").write_text(json.dumps(f))
            (d / "scenario.yaml").write_text("name: x\n")
            (d / "repro.jsonl").write_text("{}\n")
        self.run.mkdir(parents=True, exist_ok=True)
        (self.run / "summary.json").write_text(json.dumps({
            "run": run_id, "calls": 40, "rounds": 6, "tool_tokens_est": 12345,
            "games": [{"game": "g1"}], "findings": findings}))

    def route(self, file_issues=True, max_issues=10, decisions=None):
        args = argparse.Namespace(
            run_dir=str(self.run), pages_dir=str(self.pages), decisions=decisions,
            base_url="https://example.test/tbgwaf", visual_tests="", server="",
            agent_cost="~80k tokens", file_issues=file_issues, max_issues=max_issues, repo="o/r",
            owner="Owner", gh=str(self.gh), push=False)
        return beta_route.route(args)

    def gh_state(self):
        path = self.tmp / "gh_state.json"
        return json.loads(path.read_text()) if path.exists() else {"calls": [], "issues": []}

    def seed_issue(self, sig, state, labels=("beta-tester",)):
        s = self.gh_state()
        n = 100 + len(s["issues"])
        s["issues"].append({"number": n, "url": f"https://github.com/o/r/issues/{n}", "state": state,
                            "sig": sig, "labels": list(labels), "assignees": [], "body": ""})
        (self.tmp / "gh_state.json").write_text(json.dumps(s))
        return n

    def creates(self):
        return [c for c in self.gh_state()["calls"] if c[:2] == ["issue", "create"]]

    def test_triage_finding_files_assigned_labelled_issue(self):
        report = self.route()
        self.assertEqual(sorted(f["signature"] for f in report["filed"]),
                         ["crash-aaaaaaaaaaaa", "rule-bbbbbbbbbbbb"])
        issues = {i["sig"]: i for i in self.gh_state()["issues"]}
        rule = issues["rule-bbbbbbbbbbbb"]
        self.assertEqual(rule["assignees"], ["Owner"])
        self.assertEqual(sorted(rule["labels"]), ["beta-tester", "beta-tester-l1", "needs-triage"])
        self.assertIn("@Owner", rule["body"])
        self.assertIn("Expected: y.", rule["body"])
        self.assertIn("Rules reference: README.md", rule["body"])
        self.assertIn("https://example.test/tbgwaf/beta/#run-r1", rule["body"])
        self.assertIn("https://example.test/tbgwaf/beta/l1/r1/f2/scenario.yaml", rule["body"])
        self.assertIn("name: x", rule["body"])  # scenario inlined
        crash = issues["crash-aaaaaaaaaaaa"]
        self.assertEqual(sorted(crash["labels"]), ["beta-tester", "beta-tester-l1"])
        self.assertEqual(crash["assignees"], ["Owner"])
        page = (self.pages / "beta" / "index.html").read_text()
        self.assertIn('id="l1-agent"', page)
        self.assertIn("Grenade passes through a thin wall", page)
        self.assertIn("issues/100", page)
        self.assertIn("issues/101", page)
        self.assertIn("Not filed yet (0)", page)
        self.assertIn("~12,345 tool tokens", page)
        self.assertTrue((self.pages / "beta" / "l1" / "r1" / "f1" / "scenario.yaml").exists())

    def test_duplicate_signature_not_refiled(self):
        self.route()
        self.write_run("r2", [self.crash, self.triage])
        second = self.route()
        self.assertEqual(second["filed"], [])
        self.assertEqual(sorted(k["signature"] for k in second["known"]),
                         ["crash-aaaaaaaaaaaa", "rule-bbbbbbbbbbbb"])
        self.assertEqual(len(self.gh_state()["issues"]), 2)
        runs = json.loads((self.pages / "beta" / "l1" / "runs.json").read_text())
        self.assertTrue(all(f["status"] == "known" and f["issue_url"] for f in runs[0]["findings"]))

    def test_closed_issue_not_reopened_or_refiled(self):
        n = self.seed_issue("rule-bbbbbbbbbbbb", "CLOSED", labels=("beta-tester-l1", "needs-triage"))
        report = self.route()
        self.assertEqual([f["signature"] for f in report["filed"]], ["crash-aaaaaaaaaaaa"])
        self.assertIn({"signature": "rule-bbbbbbbbbbbb", "number": n, "state": "CLOSED"}, report["known"])
        self.assertFalse([c for c in self.gh_state()["calls"]
                          if c[:2] in (["issue", "reopen"], ["issue", "comment"], ["issue", "edit"])])
        self.assertEqual(len(self.creates()), 1)
        page = (self.pages / "beta" / "index.html").read_text()
        self.assertIn(f"#{n} (closed)", page)

    def test_agent_decision_links_existing_issue(self):
        decisions = self.tmp / "decisions.json"
        decisions.write_text(json.dumps([{"signature": "rule-bbbbbbbbbbbb", "action": "duplicate", "issue": 42}]))
        report = self.route(decisions=str(decisions))
        self.assertEqual([f["signature"] for f in report["filed"]], ["crash-aaaaaaaaaaaa"])
        self.assertEqual(report["decided"], [{"signature": "rule-bbbbbbbbbbbb", "action": "duplicate", "number": 42}])
        self.assertIn("https://github.com/o/r/issues/42", (self.pages / "beta" / "index.html").read_text())

    def test_issue_cap_defers_to_next_run(self):
        extra = [finding(f"f{i}", "exploit", "triage", f"exploit number {i}", f"exploit-{i:012d}")
                 for i in range(3, 8)]
        self.write_run("r1", [self.crash, self.triage] + extra)
        report = self.route(max_issues=3)
        self.assertEqual(len(report["filed"]), 3)
        self.assertEqual(len(report["skipped_cap"]), 4)
        page = (self.pages / "beta" / "index.html").read_text()
        self.assertIn("Not filed yet (4)", page)
        self.assertIn("exploit number 7", page)
        # The next run (no findings of its own) files the backlog first.
        self.write_run("r2", [])
        second = self.route(max_issues=3)
        self.assertEqual(len(second["filed"]), 3)
        self.assertEqual(len(second["skipped_cap"]), 1)
        self.write_run("r3", [])
        third = self.route(max_issues=3)
        self.assertEqual(len(third["filed"]), 1)
        self.assertEqual(len(self.gh_state()["issues"]), 7)
        self.assertEqual(len({i["sig"] for i in self.gh_state()["issues"]}), 7)
        self.assertIn("Not filed yet (0)", (self.pages / "beta" / "index.html").read_text())

    def test_dry_run_reports_would_be_issues(self):
        self.seed_issue("crash-aaaaaaaaaaaa", "OPEN")
        report = self.route(file_issues=False)
        self.assertEqual(self.creates(), [])
        self.assertEqual([d["signature"] for d in report["dry_run"]], ["rule-bbbbbbbbbbbb"])
        would = report["dry_run"][0]
        self.assertEqual(would["assignee"], "Owner")
        self.assertIn("needs-triage", would["labels"])
        self.assertIn("Signature: `rule-bbbbbbbbbbbb`", would["body"])
        self.assertEqual(report["known"][0]["signature"], "crash-aaaaaaaaaaaa")

    def test_keeps_rest_of_page(self):
        index = self.pages / "beta" / "index.html"
        index.parent.mkdir(parents=True)
        index.write_text("<html><body><h1>L0 fuzzer</h1><p>keep me</p></body></html>")
        self.route()
        page = index.read_text()
        self.assertIn("keep me", page)
        self.assertIn(beta_route.BEGIN, page)


if __name__ == "__main__":
    unittest.main()
