#!/usr/bin/env python3
"""Per-pass Local / Network / Recording pills and recording failure detail on
the gameplay scenario review page (issue #449)."""
import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import generate_scenario_review_page as page  # noqa: E402

RUNNER_OUTPUT = """FAIL overpass_through (tests/scenarios/overpass_through.yaml): scenario script failed during visual playback:
  blue barrier timed out (server stopped answering?)
    server: alive (pid 12)
1 of 1 scenario(s) failed.
MEMORY overpass_through frames=78 client_peak_mib=330.0 server_peak_mib=12.0"""


def write_results(path: Path, pass_name: str, rows: list) -> Path:
    path.write_text(json.dumps({"pass": pass_name, "results": rows}))
    return path


class PillTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        d = Path(self.tmp.name)
        self.local = page.load_pass_results(write_results(d / "local.json", "local", [
            {"stem": "a", "file": "tests/scenarios/a.yaml", "status": "pass", "messages": []},
            {"stem": "b", "file": "tests/scenarios/b.yaml", "status": "fail",
             "messages": ["step 3: unit 1 expected at (1, 2) <got> (3, 4)"]},
        ]))
        self.network = page.load_pass_results(write_results(d / "net.json", "network", [
            {"stem": "a", "file": "tests/scenarios/a.yaml", "status": "skip",
             "messages": ["uses the client-side turn timeline"]},
        ]))

    def tearDown(self):
        self.tmp.cleanup()

    def entry(self, stem, ok=True, detail=""):
        info = {"stem": stem, "ok": ok, "have_video": True, "detail": detail}
        return page.scenario_entry(f"tests/scenarios/{stem}.yaml", info, None,
                                   passes={"local": self.local, "network": self.network})

    def test_failure_lines_keeps_only_fail_blocks(self):
        lines = page.failure_lines(RUNNER_OUTPUT)
        self.assertIn("blue barrier timed out", lines)
        self.assertIn("server: alive", lines)
        self.assertNotIn("MEMORY", lines)
        self.assertNotIn("1 of 1", lines)
        self.assertEqual(page.failure_lines("plain crash"), "plain crash")

    def test_three_pills_with_status(self):
        html = self.entry("a")
        self.assertEqual(html.count('class="pill '), 3)
        self.assertIn('class="pill pass" data-pass="local"', html)
        self.assertIn('class="pill skip" data-pass="network"', html)
        self.assertIn('class="pill pass" data-pass="recording"', html)
        self.assertNotIn("⚠", html)

    def test_failed_pills_reveal_messages(self):
        html = self.entry("b", ok=False, detail=RUNNER_OUTPUT)
        self.assertIn('<details class="pill fail" data-pass="local"', html)
        self.assertIn("expected at (1, 2) &lt;got&gt; (3, 4)", html)
        self.assertIn('class="pill notrun" data-pass="network"', html)  # absent from net.json
        self.assertIn('<details class="pill fail" data-pass="recording"', html)
        # The recording failure detail also sits under the ⚠ note.
        note = html.index("⚠ scenario script failed during visual playback")
        self.assertIn("blue barrier timed out", html[note:])

    def test_missing_pass_files_mean_not_run(self):
        self.assertIsNone(page.load_pass_results(None))
        self.assertIsNone(page.load_pass_results(Path(self.tmp.name) / "absent.json"))
        info = {"stem": "c", "ok": True, "have_video": False, "detail": ""}
        html = page.scenario_entry("tests/scenarios/c.yaml", info, None, passes={})
        self.assertIn('class="pill notrun" data-pass="local"', html)
        self.assertIn('class="pill notrun" data-pass="network"', html)
        self.assertIn('class="pill pass" data-pass="recording"', html)


if __name__ == "__main__":
    unittest.main()
