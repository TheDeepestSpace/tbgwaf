#!/usr/bin/env python3
"""Plan/collect path of the sharded master scenario review (scenarios-master.yml)."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = str(ROOT / "scripts" / "generate_scenario_review_page.py")
sys.path.insert(0, str(ROOT / "scripts"))
import generate_scenario_review_page as page  # noqa: E402


def run(*args):
    return subprocess.run([sys.executable, "-B", SCRIPT, "--master", "--head", "HEAD",
                           "--repo-root", str(ROOT), *args],
                          capture_output=True, text=True)


class MasterShards(unittest.TestCase):
    def scenarios(self):
        return sorted(page.list_scenario_paths("HEAD", ROOT))

    def test_plan_covers_all_scenarios(self):
        r = run("--plan", "--target-per-shard", "3", "--max-shards", "18")
        self.assertEqual(r.returncode, 0, r.stderr)
        plan = json.loads(r.stdout)
        n = len(self.scenarios())
        self.assertEqual(plan["count"], page.plan_shards(n, 3, 18))
        self.assertEqual(plan["shard"], list(range(plan["count"])))
        seen = [p for i in plan["shard"] for p in page.shard_slice(self.scenarios(), i, plan["count"])]
        self.assertEqual(sorted(seen), self.scenarios())

    def collect(self, drop_shard, allow):
        paths = self.scenarios()
        count = 2
        with tempfile.TemporaryDirectory() as tmp:
            for i in range(count):
                if i == drop_shard:
                    continue
                res = {p: {"stem": Path(p).stem, "ok": True, "have_video": False, "detail": ""}
                       for p in page.shard_slice(paths, i, count)}
                (Path(tmp) / f"shard-{i}.json").write_text(json.dumps(res))
            args = ["--collect", "--out", tmp] + (["--allow-missing"] if allow else [])
            r = run(*args)
            html = (Path(tmp) / "index.html")
            return r, html.read_text() if html.exists() else ""

    def test_collect_complete(self):
        r, html = self.collect(None, False)
        self.assertEqual(r.returncode, 0, r.stderr)
        for p in self.scenarios():
            self.assertIn(Path(p).stem, html)

    def test_collect_missing_strict_fails(self):
        r, _ = self.collect(1, False)
        self.assertEqual(r.returncode, 1)

    def test_collect_missing_allowed_marks_failed(self):
        r, html = self.collect(1, True)
        self.assertEqual(r.returncode, 0, r.stderr)
        self.assertIn("failed during visual playback", html)
        for p in self.scenarios():
            self.assertIn(Path(p).stem, html)


if __name__ == "__main__":
    unittest.main()
