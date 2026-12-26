#!/usr/bin/env python3
"""Beta tester L1 routing (issue #459): one crash-class and one triage-class
finding go to the right places -- the crash to the deterministic filer (a
fake `gh` records the calls), the triage one only to the page -- the page's
L1 section and the findings log are written, and a second run of the same
findings dedups (no new issue, no new log lines)."""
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
if args[:2] == ["issue", "list"]:
    q = args[args.index("--search") + 1]
    print(json.dumps([i for i in s["issues"] if i["sig"] in q]))
elif args[:2] == ["issue", "create"]:
    body = args[args.index("--body") + 1]
    n = 100 + len(s["issues"])
    sig = body.split("Signature: `")[1].split("`")[0]
    s["issues"].append({"number": n, "url": f"https://github.com/o/r/issues/{n}", "state": "OPEN", "sig": sig})
    print(f"https://github.com/o/r/issues/{n}")
state.write_text(json.dumps(s))
"""


def finding(fid, kind, cls, title, sig):
    return {"id": fid, "kind": kind, "class": cls, "title": title, "signature": sig,
            "details": "d", "map": "arena", "seed": 5, "round": 2, "game": "g1"}


class RouteTest(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())
        self.run = self.tmp / "run"
        crash = finding("f1", "crash", "crash", "tbgwaf_server killed by signal", "crash-aaaaaaaaaaaa")
        triage = finding("f2", "rule", "triage", "Grenade passes through a thin wall", "rule-bbbbbbbbbbbb")
        for f in (crash, triage):
            d = self.run / "findings" / f["id"]
            d.mkdir(parents=True)
            (d / "finding.json").write_text(json.dumps(f))
            (d / "scenario.yaml").write_text("name: x\n")
            (d / "repro.jsonl").write_text("{}\n")
        (self.run / "summary.json").write_text(json.dumps({
            "run": "r1", "calls": 40, "rounds": 6, "tool_tokens_est": 12345,
            "games": [{"game": "g1"}], "findings": [crash, triage]}))
        self.gh = self.tmp / "gh"
        self.gh.write_text(FAKE_GH)
        self.gh.chmod(self.gh.stat().st_mode | stat.S_IEXEC)
        self.pages = self.tmp / "pages"
        self.log = self.tmp / "beta-findings.md"

    def route(self):
        args = argparse.Namespace(
            run_dir=str(self.run), pages_dir=str(self.pages), log=str(self.log),
            base_url="https://example.test/tbgwaf", visual_tests="", server="",
            agent_cost="~80k tokens", file_issues=True, max_issues=3, repo="o/r",
            gh=str(self.gh), push=False)
        return beta_route.route(args)

    def gh_state(self):
        return json.loads((self.tmp / "gh_state.json").read_text())

    def test_routes_and_dedups(self):
        first = self.route()
        self.assertEqual([f["signature"] for f in first["filed"]], ["crash-aaaaaaaaaaaa"])
        self.assertEqual(first["triage"], ["rule-bbbbbbbbbbbb"])
        self.assertEqual(len(self.gh_state()["issues"]), 1)
        creates = [c for c in self.gh_state()["calls"] if c[:2] == ["issue", "create"]]
        self.assertIn("beta-tester", creates[0])
        page = (self.pages / "beta" / "index.html").read_text()
        self.assertIn('id="l1-agent"', page)
        self.assertIn("Needs triage (1)", page)
        self.assertIn("Grenade passes through a thin wall", page)
        self.assertIn("issues/100", page)
        self.assertIn("~12,345 tool tokens", page)
        self.assertTrue((self.pages / "beta" / "l1" / "r1" / "f1" / "scenario.yaml").exists())
        log = self.log.read_text()
        self.assertIn("`crash-aaaaaaaaaaaa`", log)
        self.assertIn("needs triage", log)
        self.assertEqual(first["logged"], 2)

        # Same findings again (a later run): nothing new filed or logged.
        second = self.route()
        self.assertEqual(second["filed"], [])
        self.assertEqual(sorted(second["known"]), ["crash-aaaaaaaaaaaa", "rule-bbbbbbbbbbbb"])
        self.assertEqual(second["logged"], 0)
        self.assertEqual(len(self.gh_state()["issues"]), 1)

    def test_keeps_rest_of_page(self):
        index = self.pages / "beta" / "index.html"
        index.parent.mkdir(parents=True)
        index.write_text("<html><body><h1>L0 fuzzer</h1><p>keep me</p></body></html>")
        self.route()
        page = index.read_text()
        self.assertIn("keep me", page)
        self.assertIn(beta_route.BEGIN, page)

    def test_issue_cap(self):
        summary = json.loads((self.run / "summary.json").read_text())
        for i in range(3, 8):
            f = finding(f"f{i}", "desync", "crash", f"desync number {i}", f"desync-{i:012d}")
            d = self.run / "findings" / f["id"]
            d.mkdir(parents=True)
            (d / "finding.json").write_text(json.dumps(f))
            summary["findings"].append(f)
        (self.run / "summary.json").write_text(json.dumps(summary))
        report = self.route()
        self.assertEqual(len(report["filed"]), 3)
        self.assertEqual(len(report["skipped_cap"]), 3)
        # Capped ones are not logged, so the next run picks them up.
        self.assertEqual(self.log.read_text().count("desync-"), 2)


if __name__ == "__main__":
    unittest.main()
