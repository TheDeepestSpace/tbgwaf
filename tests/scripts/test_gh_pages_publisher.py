#!/usr/bin/env python3
"""gh_pages_publisher.py: debounce decision, request selection, apply, prune."""
import json
import sys
import tempfile
import unittest
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
import gh_pages_publisher as g  # noqa: E402

QUIET = 12 * 60
MAX_WAIT = 35 * 60


def req(rid, channel="scenarios", dest="pr-preview/pr-5", replace=False, at=1000):
    return {"id": rid, "channel": channel, "dest": dest, "replace": replace,
            "requested_at": at, "run_id": rid}


class Decide(unittest.TestCase):
    def test_nothing_pending_is_idle(self):
        self.assertEqual(g.decide([], QUIET, MAX_WAIT), ("idle", 0))

    def test_fresh_request_waits(self):
        action, sleep = g.decide([60], QUIET, MAX_WAIT)
        self.assertEqual(action, "wait")
        self.assertGreaterEqual(sleep, 5)

    def test_quiet_period_publishes(self):
        self.assertEqual(g.decide([QUIET + 1], QUIET, MAX_WAIT)[0], "publish")

    def test_new_arrival_resets_quiet(self):
        # An old request alone would publish, but a fresh one keeps waiting...
        self.assertEqual(g.decide([QUIET - 60, 30], QUIET, MAX_WAIT)[0], "wait")

    def test_max_wait_caps_constant_activity(self):
        # ...unless the oldest has already waited the cap.
        self.assertEqual(g.decide([MAX_WAIT + 1, 30], QUIET, MAX_WAIT)[0], "publish")

    def test_zero_quiet_publishes_immediately(self):
        self.assertEqual(g.decide([0], 0, MAX_WAIT)[0], "publish")

    def test_sleep_never_overshoots_either_deadline(self):
        _, sleep = g.decide([QUIET - 10, MAX_WAIT - 7], QUIET, MAX_WAIT)
        self.assertLessEqual(sleep, 11)


class Select(unittest.TestCase):
    def test_burst_of_same_channel_collapses_to_newest(self):
        # Acceptance: 5 publishes for one PR end up as one applied request.
        reqs = [req(i, at=1000 + i) for i in range(5)]
        winners = g.select_requests(reqs)
        self.assertEqual([r["id"] for r in winners], [4])

    def test_distinct_channels_and_dests_all_survive(self):
        reqs = [req(1, channel="preview", replace=True), req(2, channel="hud"),
                req(3, dest="pr-preview/pr-6")]
        self.assertEqual(len(g.select_requests(reqs)), 3)

    def test_winners_apply_oldest_first(self):
        reqs = [req(1, channel="hud", at=3000), req(2, channel="preview", at=1000)]
        self.assertEqual([r["channel"] for r in g.select_requests(reqs)],
                         ["preview", "hud"])

    def test_tie_applies_replace_before_overlay(self):
        reqs = [req(1, channel="hud", at=1000),
                req(2, channel="preview", replace=True, at=1000)]
        self.assertEqual([r["channel"] for r in g.select_requests(reqs)],
                         ["preview", "hud"])


class Manifest(unittest.TestCase):
    def test_good_manifest(self):
        self.assertIsNone(g.validate_manifest(
            {"channel": "pages-root", "dest": ".", "replace": False, "requested_at": 1}))

    def test_bad_values_rejected(self):
        base = {"channel": "x", "dest": "a/b", "replace": False, "requested_at": 1}
        for key, val in [("channel", "UPPER"), ("channel", None), ("dest", "../x"),
                         ("dest", "/abs"), ("dest", "a//b"), ("dest", ".git/hooks"),
                         ("dest", ""), ("replace", "yes"), ("requested_at", "soon")]:
            m = dict(base, **{key: val})
            self.assertIsNotNone(g.validate_manifest(m), m)

    def test_replacing_the_root_rejected(self):
        self.assertIsNotNone(g.validate_manifest(
            {"channel": "x", "dest": ".", "replace": True, "requested_at": 1}))


class Prune(unittest.TestCase):
    PREVIEWS = [(3, "pr-preview/pr-3"), (5, "pr-preview/pr-5"), (7, "pr-7")]

    def test_closed_previews_removed_open_kept(self):
        self.assertEqual(g.prune_plan(self.PREVIEWS, {5}, 0),
                         ["pr-preview/pr-3", "pr-7"])

    def test_cap_removes_lowest_numbers(self):
        plan = g.prune_plan(self.PREVIEWS, {3, 5, 7}, 2)
        self.assertEqual(plan, ["pr-preview/pr-3"])

    def test_no_cap_when_zero(self):
        self.assertEqual(g.prune_plan(self.PREVIEWS, {3, 5, 7}, 0), [])


class ApplyAndExtract(unittest.TestCase):
    def _request_dir(self, tmp, rid, files, channel="scenarios",
                     dest="pr-preview/pr-5", replace=False):
        d = Path(tmp) / f"req-{rid}" / "payload"
        for rel, content in files.items():
            p = d / rel
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text(content)
        return req(rid, channel=channel, dest=dest, replace=replace, at=rid)

    def test_burst_applies_once_with_replace_then_overlays(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "site"
            (site / "pr-preview" / "pr-5").mkdir(parents=True)
            (site / "pr-preview" / "pr-5" / "stale.txt").write_text("old")
            reqs = [self._request_dir(tmp, 1, {"index.html": "v1"},
                                      channel="preview", replace=True),
                    self._request_dir(tmp, 2, {"index.html": "v2"},
                                      channel="preview", replace=True),
                    self._request_dir(tmp, 3, {"scenarios/index.html": "page"})]
            applied = g.apply_requests(site, g.select_requests(reqs), tmp)
            self.assertEqual([r["id"] for r in applied], [2, 3])
            pr = site / "pr-preview" / "pr-5"
            self.assertFalse((pr / "stale.txt").exists())  # replace emptied it
            self.assertEqual((pr / "index.html").read_text(), "v2")
            self.assertEqual((pr / "scenarios" / "index.html").read_text(), "page")

    def test_root_overlay_keeps_existing_dirs(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "site"
            (site / "scenarios").mkdir(parents=True)
            (site / "scenarios" / "manifest.json").write_text("{}")
            r = self._request_dir(tmp, 1, {"index.html": "master"},
                                  channel="pages-root", dest=".")
            g.apply_requests(site, [r], tmp)
            self.assertEqual((site / "index.html").read_text(), "master")
            self.assertTrue((site / "scenarios" / "manifest.json").exists())

    def test_missing_payload_skipped(self):
        with tempfile.TemporaryDirectory() as tmp:
            site = Path(tmp) / "site"
            site.mkdir()
            self.assertEqual(g.apply_requests(site, [req(9)], tmp), [])

    def test_find_previews_umbrella_and_legacy(self):
        with tempfile.TemporaryDirectory() as tmp:
            for d in ["pr-preview/pr-3", "pr-preview/pr-12", "pr-7", "pr-preview/other"]:
                (Path(tmp) / d).mkdir(parents=True)
            found = sorted(g.find_previews(tmp))
            self.assertEqual(found, [(3, "pr-preview/pr-3"), (7, "pr-7"),
                                     (12, "pr-preview/pr-12")])

    def test_safe_extract_rejects_traversal_and_git(self):
        with tempfile.TemporaryDirectory() as tmp:
            for bad in ["../evil.txt", ".git/config"]:
                zp = Path(tmp) / "bad.zip"
                with zipfile.ZipFile(zp, "w") as z:
                    z.writestr(bad, "x")
                with self.assertRaises(ValueError):
                    g.safe_extract(zp, Path(tmp) / "out")

    def test_safe_extract_accepts_normal_request(self):
        with tempfile.TemporaryDirectory() as tmp:
            zp = Path(tmp) / "ok.zip"
            with zipfile.ZipFile(zp, "w") as z:
                z.writestr("manifest.json", json.dumps(
                    {"channel": "x", "dest": "a", "replace": False, "requested_at": 1}))
                z.writestr("payload/index.html", "hi")
            out = Path(tmp) / "out"
            g.safe_extract(zp, out)
            self.assertTrue((out / "payload" / "index.html").exists())


if __name__ == "__main__":
    unittest.main()
