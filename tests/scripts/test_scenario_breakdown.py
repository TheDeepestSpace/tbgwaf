#!/usr/bin/env python3
"""Checks the review page's Script breakdown (issue #450): every checked-in
scenario renders one, and anything it can't render is reported per file
(with a line when known) instead of silently dropping the pane."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "generate_scenario_review_page.py"
sys.path.insert(0, str(ROOT / "scripts"))
import generate_scenario_review_page as page  # noqa: E402

MINIMAL = """\
description: >
  Folded text keeps issue #138 (a '#' inside a block scalar is not a comment).
units:
  - {id: 0, team: blue, position: [0, 0, 0]}
script:
  - action: pass
    actor: 0
  - action: commit
"""


def run_check(repo_root: Path) -> subprocess.CompletedProcess:
    return subprocess.run([sys.executable, "-B", str(SCRIPT), "--check-breakdowns",
                           "--repo-root", str(repo_root)],
                          capture_output=True, text=True, env={"PATH": "/usr/bin:/bin"})


class BreakdownTests(unittest.TestCase):
    def test_every_checked_in_scenario_has_a_breakdown(self):
        paths = sorted((ROOT / page.SCENARIO_DIR).glob("*.y*ml"))
        self.assertTrue(paths)
        for path in paths:
            with self.subTest(path=path.name):
                result = page.breakdown_or_error(str(path.relative_to(ROOT)), ROOT)
                self.assertNotIsInstance(result, page.BreakdownError, str(result))
                self.assertIn('class="rounds"', result[1])

    def test_block_scalar_keeps_hash(self):
        description, html = page.build_breakdown_html(MINIMAL)
        self.assertIn("issue #138", description)
        self.assertIn('data-action="2"', html)

    def test_assert_only_script_renders_checks(self):
        _, html = page.build_breakdown_html(
            "units: [{id: 0, team: blue}]\nscript:\n  - assert: {flag_visible_to: blue}\n")
        self.assertIn("Checks", html)
        self.assertIn("flag is visible to blue", html)

    def test_unquoted_comma_in_flow_value_is_an_error(self):
        text = MINIMAL + "  - assert: {unit: 0, comment: Held here, then released}\n"
        with self.assertRaises(page.BreakdownError) as ctx:
            page.build_breakdown_html(text)
        self.assertIn("then released", str(ctx.exception))
        self.assertIn("quote", str(ctx.exception))
        self.assertEqual(ctx.exception.line, 9)
        quoted = MINIMAL + '  - assert: {unit: 0, comment: "Held here, then released"}\n'
        self.assertIn("Held here, then released", page.build_breakdown_html(quoted)[1])

    def test_invalid_yaml_reports_line(self):
        with self.assertRaises(page.BreakdownError) as ctx:
            page.build_breakdown_html(MINIMAL + "  - {action: pass, actor: [0}\n")
        self.assertEqual(ctx.exception.line, 9)
        self.assertIn("invalid YAML", str(ctx.exception))

    def test_non_mapping_and_bad_script(self):
        for text in ("- just\n- a list\n", "script: {action: pass}\n"):
            with self.subTest(text=text), self.assertRaises(page.BreakdownError):
                page.build_breakdown_html(text)

    def test_page_entry_shows_error_instead_of_dropping_pane(self):
        err = page.BreakdownError("invalid YAML: boom", 3)
        info = {"stem": "x", "ok": True, "have_video": True, "detail": ""}
        entry = page.scenario_entry("tests/scenarios/x.yaml", info, err)
        self.assertIn("breakdown-error", entry)
        self.assertIn("tests/scenarios/x.yaml:3: script breakdown failed: invalid YAML: boom",
                      entry)

    def test_check_mode_exit_code_and_message(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            scenarios = root / page.SCENARIO_DIR
            scenarios.mkdir(parents=True)
            (scenarios / "good.yaml").write_text(MINIMAL)
            ok = run_check(root)
            self.assertEqual(ok.returncode, 0, ok.stderr)
            self.assertIn("1/1 ok", ok.stderr)
            (scenarios / "bad.yml").write_text("script:\n  - {action: [\n")
            bad = run_check(root)
            self.assertEqual(bad.returncode, 1)
            self.assertIn("tests/scenarios/bad.yml:", bad.stderr)
            self.assertIn("script breakdown failed: invalid YAML", bad.stderr)
            self.assertIn("1/2 ok", bad.stderr)


if __name__ == "__main__":
    unittest.main()
