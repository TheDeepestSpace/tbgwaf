#!/usr/bin/env python3
"""Checks the committed Reactions combination x situation scenarios match
scripts/gen_reaction_scenarios.py: one file per combination x lane (64), each
tagged for the Reactions tab plus its situation, and no stale generated
files (e.g. the old all-lanes reactions_combo_* scenarios) left behind."""
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "gen_reaction_scenarios.py"
SCENARIOS = ROOT / "tests" / "scenarios"
sys.path.insert(0, str(ROOT / "scripts"))
import gen_reaction_scenarios as gen  # noqa: E402


class GenReactionScenariosTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.out = Path(self.tmp.name)
        subprocess.run([sys.executable, "-B", str(SCRIPT), str(self.out)], check=True,
                       capture_output=True)
        self.generated = {p.name: p.read_text() for p in self.out.glob("*.yaml")}

    def tearDown(self):
        self.tmp.cleanup()

    def test_one_scenario_per_combination_and_lane(self):
        self.assertEqual(len(self.generated), 8 * len(gen.LANES))
        for name, text in self.generated.items():
            lane = next(l for l in gen.LANES if name.endswith(f"_{l}.yaml"))
            self.assertIn(f"tags: [reactions, reactions-{lane.replace('_', '-')}]", text)

    def test_committed_files_are_up_to_date(self):
        for name, text in self.generated.items():
            path = SCENARIOS / name
            self.assertTrue(path.exists(), f"{name} missing: re-run {SCRIPT.name}")
            self.assertEqual(path.read_text(), text, f"{name} stale: re-run {SCRIPT.name}")

    def test_no_stale_generated_files(self):
        for path in SCENARIOS.glob("reactions_*.yaml"):
            if path.read_text().startswith(gen.GENERATED):
                self.assertIn(path.name, self.generated, f"stale generated scenario {path.name}")

    def test_names_group_by_combination(self):
        # No combination name is a prefix of another's, so sorting by name
        # keeps each combination's scenarios contiguous on the review page.
        names = sorted(self.generated)
        combos = [n[len("reactions_"):-len(".yaml")] for n in names]
        combos = [c[:-len(l) - 1] for c in combos for l in gen.LANES if c.endswith("_" + l)]
        seen = []
        for c in combos:
            if not seen or seen[-1] != c:
                self.assertNotIn(c, seen, f"combination {c} is split by sorting")
                seen.append(c)
        self.assertEqual(len(seen), 8)


if __name__ == "__main__":
    unittest.main()
