#!/usr/bin/env python3
"""Checks the master-baseline overlay wiring of the review/performance pages and
renders a sample page: run with --sample DIR to write a browsable demo
(serve DIR over http; the PR page overlays DIR/master's data)."""
import json
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import generate_performance_report as perf  # noqa: E402
import generate_scenario_review_page as page  # noqa: E402


def timing(base_ms, base_mib):
    return {"fps": 30, "actions": [{"index": 0, "frame": 1, "time": 0.1}],
            "frames": [{"frame": i + 1, "ms": base_ms + (i % 7), "client_mib": base_mib + i,
                        "server_mib": 40 + i // 4} for i in range(90)]}


def render_sample(out: Path) -> None:
    """pr/scenarios/ (PR page) + scenarios/ (master) laid out like gh-pages."""
    master = out / "scenarios"
    pr = out / "pr-preview" / "pr-1" / "scenarios"
    for root, ms, mib in ((master, 8, 300), (pr, 12, 340)):
        stems = ["has_baseline"] + (["new_scenario"] if root is pr else [])
        results = {}
        for stem in stems:
            d = root / "media" / stem
            d.mkdir(parents=True, exist_ok=True)
            (d / "timing.json").write_text(json.dumps(timing(ms, mib)))
            results[f"tests/scenarios/{stem}.yaml"] = {"stem": stem, "ok": True,
                                                       "have_video": True, "detail": ""}
        sections = page.build_section("Scenarios", list(results), results)
        (root / "index.html").write_text(page.PAGE_TEMPLATE.format(
            intro="", game_url="../", filters="", sections=sections, page_js=page.PAGE_JS,
            baseline_url="" if root is master else "../../../scenarios",
            performance_url="../performance/", hud_link=""))
    page.write_baseline_meta(master, "HEAD", ROOT)


class OverlayTests(unittest.TestCase):
    def test_pr_page_overlays_master_on_both_charts(self):
        js = page.PAGE_JS
        # one fetch per scenario of master's timing.json, matched by stem
        self.assertIn('baseDir + "/media/" + sc.dataset.stem + "/timing.json"', js)
        # shared axes: maxima cover both runs
        self.assertIn("timing.frames.concat(baseline ? baseline.frames : [])", js)
        self.assertIn("...(baseline ? baseline.frames.map(f => f.ms) : [])", js)
        for key in ('baseline.frames, baseline.fps, "ms"', '"client_mib", M_CLIENT',
                    '"server_mib", M_SERVER', "No master baseline for this scenario"):
            self.assertIn(key, js)
        self.assertIn("baseline.json", js)

    def test_sample_render_and_provenance(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            render_sample(out)
            html = (out / "pr-preview/pr-1/scenarios/index.html").read_text()
            self.assertIn('data-baseline-url="../../../scenarios"', html)
            self.assertEqual(html.count('class="note baseline-note"'), 2)
            meta = json.loads((out / "scenarios/baseline.json").read_text())
            self.assertEqual(len(meta["commit"]), 40)
            self.assertTrue(meta["timestamp"].endswith("Z"))

    def test_page_js_parses(self):
        node = shutil.which("node")
        if not node:
            self.skipTest("node not installed")
        js = page.PAGE_JS.removeprefix("<script>").removesuffix("</script>")
        with tempfile.TemporaryDirectory() as tmp:
            f = Path(tmp) / "page.js"
            f.write_text(js)
            subprocess.run([node, "--check", str(f)], check=True)

    def test_performance_report_names_baseline(self):
        run = {"metadata": {"commit": "abcdef1234567890", "run_id": "7", "timestamp": "2026-01-01T00:00:00Z"}}
        self.assertIn("abcdef1234", perf.baseline_note([run]))
        self.assertIn("No master baseline", perf.baseline_note([]))


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--sample":
        render_sample(Path(sys.argv[2]))
        print(f"sample written to {sys.argv[2]}")
    else:
        unittest.main()
