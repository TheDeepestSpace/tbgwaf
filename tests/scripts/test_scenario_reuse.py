#!/usr/bin/env python3
"""Tests the scenario-video reuse pipeline of issue #474: the deny-by-default
safe list, the plan/record/audit partition, the published master manifest,
the review-page marking of reused scenarios, and the end-to-end
plan -> shard -> collect flow (with audits compared against "master" videos
served over file://) using a stub runner that fakes recordings with ffmpeg."""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "scripts" / "generate_scenario_review_page.py"
sys.path.insert(0, str(ROOT / "scripts"))
import generate_scenario_review_page as page  # noqa: E402

FFMPEG = shutil.which("ffmpeg") and shutil.which("ffprobe")

SCENARIO = """\
name: {name}
tags: [combat]
units:
  - {{id: 0, team: blue, position: [0, 0, 0]}}
  - {{id: 1, team: red, position: [4, 0, 0]}}
script:
  - action: {{action: shoot, actor: 0, target: 1}}
  - action: commit
"""

# Stub "tactics_visual_tests": writes a deterministic tiny webm per team into
# --out-dir/<stem>/ (same layout as the real runner). STUB_HUE perturbs the
# content, so a "changed renderer" can be simulated for audit mismatches.
STUB_RUNNER = """\
#!/usr/bin/env bash
set -eu
out=""; scenario=""
while [ $# -gt 0 ]; do
  case "$1" in
    --out-dir) out="$2"; shift 2;;
    --video|--skip-goldens) shift;;
    --server) shift 2;;
    *) scenario="$1"; shift;;
  esac
done
stem="$(basename "${scenario%.*}")"
mkdir -p "$out/$stem"
for team in blue red; do
  ffmpeg -loglevel error -y -f lavfi \\
    -i "color=c=0x2040${STUB_HUE:-60}:size=64x64:rate=30:duration=1" \\
    -c:v libvpx-vp9 -b:v 0 -crf 32 -deadline realtime -cpu-used 5 -row-mt 1 \\
    -pix_fmt yuv420p "$out/$stem/$team.webm"
done
echo '{"fps": 30, "actions": [], "frames": []}' > "$out/$stem/timing.json"
"""


def git(repo: Path, *args: str) -> str:
    return subprocess.run(["git", "-c", "user.email=t@t", "-c", "user.name=t", *args],
                          cwd=repo, check=True, capture_output=True, text=True).stdout.strip()


def make_repo(tmp: Path, scenarios: list[str]) -> Path:
    repo = tmp / "repo"
    (repo / page.SCENARIO_DIR).mkdir(parents=True)
    for name in scenarios:
        (repo / page.SCENARIO_DIR / f"{name}.yaml").write_text(SCENARIO.format(name=name))
    (repo / "docs").mkdir()
    (repo / "docs" / "notes.md").write_text("notes\n")
    (repo / "src").mkdir()
    (repo / "src" / "a.cpp").write_text("int a;\n")
    git(repo, "init", "-q")
    git(repo, "add", "-A")
    git(repo, "commit", "-qm", "base")
    return repo


class SafeListTests(unittest.TestCase):
    def test_deny_by_default(self):
        for path in ("src/game/GameLogic.cpp", "server/fly.toml", "web/index.html",
                     "CMakeLists.txt", "Dockerfile", "package.json",
                     "scripts/generate_scenario_review_page.py",
                     "tests/visual/visual_main.cpp", "tests/net/NetRig.h",
                     "tests/scenario/Scenario.cpp", "assets/figure.glb"):
            self.assertFalse(page.reuse_safe(path), path)

    def test_recording_pipeline_workflows_stay_unsafe(self):
        self.assertFalse(page.reuse_safe(".github/workflows/pr-preview.yml"))
        self.assertFalse(page.reuse_safe(".github/workflows/scenarios-master.yml"))

    def test_safe_paths(self):
        for path in ("docs/turn-timeline.md", "docs/screenshots/a.png", "README.md",
                     ".github/workflows/ci.yml", "tests/goldens/x/turn_00_blue.png",
                     "tests/scripts/test_scenario_reuse.py", "tests/beta/BetaPlay.cpp",
                     "src/README.md"):
            self.assertTrue(page.reuse_safe(path), path)


class PlanReuseTests(unittest.TestCase):
    def manifest(self, repo: Path, paths: list[str]) -> dict:
        return {"commit": git(repo, "rev-parse", "HEAD"),
                "scenarios": {p: {"stem": Path(p).stem, "ok": True, "have_video": True}
                              for p in paths}}

    def test_unsafe_diff_blocks_everything(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = make_repo(Path(tmp), ["alpha", "beta"])
            paths = [f"{page.SCENARIO_DIR}/alpha.yaml", f"{page.SCENARIO_DIR}/beta.yaml"]
            manifest = self.manifest(repo, paths)
            (repo / "src" / "a.cpp").write_text("int b;\n")
            git(repo, "commit", "-aqm", "unsafe change")
            head = git(repo, "rev-parse", "HEAD")
            reused, audit, blockers = page.plan_reuse(paths, manifest, head, repo, 2)
            self.assertEqual(reused, [])
            self.assertEqual(audit, [])
            self.assertEqual(blockers, ["src/a.cpp"])

    def test_safe_diff_reuses_unchanged_scenarios_only(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = make_repo(Path(tmp), ["alpha", "beta", "gamma"])
            paths = [f"{page.SCENARIO_DIR}/{n}.yaml" for n in ("alpha", "beta", "gamma")]
            manifest = self.manifest(repo, paths[:2])  # gamma missing from master
            (repo / "docs" / "notes.md").write_text("more notes\n")
            (repo / paths[1]).write_text(SCENARIO.format(name="beta") + "# tweak\n")
            git(repo, "commit", "-aqm", "safe change + scenario tweak")
            head = git(repo, "rev-parse", "HEAD")
            reused, audit, blockers = page.plan_reuse(paths, manifest, head, repo, 1)
            self.assertEqual(blockers, [])
            # beta changed since master's recording, gamma has no master video.
            self.assertEqual(reused, [paths[0]])
            self.assertEqual(audit, [paths[0]])
            # The audit pick is deterministic for a given head.
            again = page.plan_reuse(paths, manifest, head, repo, 1)
            self.assertEqual(again[1], audit)

    def test_unknown_commit_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo = make_repo(Path(tmp), ["alpha"])
            head = git(repo, "rev-parse", "HEAD")
            manifest = {"commit": "0" * 40, "scenarios": {}}
            reused, audit, blockers = page.plan_reuse([], manifest, head, repo, 2)
            self.assertEqual(reused, [])
            self.assertTrue(blockers)


class PageTests(unittest.TestCase):
    def test_reused_entry_links_master_media(self):
        info = {"stem": "alpha", "ok": True, "have_video": True, "detail": "",
                "reused": True}
        reuse = {"baseline_url": "../../../scenarios", "commit": "a" * 40}
        entry = page.scenario_entry("tests/scenarios/alpha.yaml", info, None,
                                    ["combat"], reuse)
        self.assertIn('src="../../../scenarios/media/alpha/blue.webm"', entry)
        self.assertIn('data-media="../../../scenarios/media/alpha"', entry)
        self.assertIn("reused from", entry)
        self.assertIn("aaaaaaa", entry)

    def test_recorded_entry_uses_local_media(self):
        info = {"stem": "alpha", "ok": True, "have_video": True, "detail": ""}
        entry = page.scenario_entry("tests/scenarios/alpha.yaml", info, None,
                                    ["combat"], {"baseline_url": "x", "commit": "y"})
        self.assertIn('src="media/alpha/blue.webm"', entry)
        self.assertNotIn("data-media", entry)

    def test_panels_video_sits_under_each_view(self):
        # Docked panels get their own video directly under the team's view, in
        # the same figure: still Blue | Red | Script, no extra column.
        info = {"stem": "alpha", "ok": True, "have_video": True, "detail": "",
                "panels": ["blue", "red"], "posters": ["blue_panels"]}
        breakdown = ("", '<div class="rounds"></div>')
        entry = page.scenario_entry("tests/scenarios/alpha.yaml", info, breakdown, ["combat"])
        order = [entry.index(f'src="media/alpha/{v}.webm"')
                 for v in ("blue", "blue_panels", "red", "red_panels")]
        self.assertEqual(order, sorted(order))
        self.assertEqual(entry.count("<figure"), 3)
        blue = entry[entry.index('<figure class="pane blue"'):]
        blue = blue[:blue.index("</figure>")]
        self.assertIn('<video class="panels"', blue)
        self.assertIn('poster="media/alpha/blue_panels.jpg"', blue)
        self.assertIn('src="media/alpha/blue_panels.webm"', blue)
        self.assertLess(entry.index("pane blue"), entry.index("pane red"))
        self.assertLess(entry.index("pane red"), entry.index("pane breakdown"))

    def test_no_panels_video_unless_recorded(self):
        info = {"stem": "alpha", "ok": True, "have_video": True, "detail": ""}
        entry = page.scenario_entry("tests/scenarios/alpha.yaml", info, None, ["combat"])
        self.assertNotIn("_panels", entry)

    def test_js_prefers_data_media_and_skips_self_overlay(self):
        self.assertIn('sc.dataset.media || "media/" + sc.dataset.stem', page.PAGE_JS)
        self.assertIn("baseDir && !sc.dataset.media", page.PAGE_JS)


@unittest.skipUnless(FFMPEG, "ffmpeg/ffprobe not installed")
class CompareVideosTests(unittest.TestCase):
    def encode(self, out: Path, hue: str) -> None:
        subprocess.run(
            ["ffmpeg", "-loglevel", "error", "-y", "-f", "lavfi",
             "-i", f"color=c=0x2040{hue}:size=64x64:rate=30:duration=1",
             "-c:v", "libvpx-vp9", "-b:v", "0", "-crf", "32", "-deadline", "realtime",
             "-cpu-used", "5", "-row-mt", "1", "-pix_fmt", "yuv420p", str(out)],
            check=True)

    def test_identical_sources_match(self):
        with tempfile.TemporaryDirectory() as tmp:
            a, b = Path(tmp) / "a.webm", Path(tmp) / "b.webm"
            self.encode(a, "60")
            self.encode(b, "60")
            self.assertEqual(page.compare_videos(a, b), "")

    def test_changed_pixels_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            a, b = Path(tmp) / "a.webm", Path(tmp) / "b.webm"
            self.encode(a, "60")
            self.encode(b, "90")
            self.assertIn("differ", page.compare_videos(a, b))


@unittest.skipUnless(FFMPEG, "ffmpeg/ffprobe not installed")
class EndToEndTests(unittest.TestCase):
    """plan -> shard -> collect against a temp repo, a stub runner, and a
    file:// "master" page, covering both a clean audit and a mismatch."""

    def run_pipeline(self, tmp: Path, stub_hue: str) -> tuple[Path, "subprocess.CompletedProcess"]:
        repo = make_repo(tmp, ["alpha", "beta", "gamma"])
        base = git(repo, "rev-parse", "HEAD")
        (repo / "docs" / "notes.md").write_text("safe PR change\n")
        (repo / page.SCENARIO_DIR / "delta.yaml").write_text(SCENARIO.format(name="delta"))
        git(repo, "add", "-A")
        git(repo, "commit", "-qm", "pr: docs + new scenario")
        head = git(repo, "rev-parse", "HEAD")

        runner = tmp / "stub_runner.sh"
        runner.write_text(STUB_RUNNER)
        runner.chmod(0o755)

        # "Master" published page: videos recorded at `base` with the pristine
        # stub, plus the manifest master's workflow would have written.
        master = tmp / "master-scenarios"
        env = dict(os.environ, STUB_HUE="60")
        for name in ("alpha", "beta", "gamma"):
            subprocess.run([str(runner), "--video", "--skip-goldens", "--out-dir",
                            str(master / "media"),
                            f"{page.SCENARIO_DIR}/{name}.yaml"], check=True, env=env)
        (master / "manifest.json").write_text(json.dumps({
            "commit": base,
            "scenarios": {f"{page.SCENARIO_DIR}/{n}.yaml":
                          {"stem": n, "ok": True, "have_video": True}
                          for n in ("alpha", "beta", "gamma")}}))

        out = tmp / "out"
        plan_file = tmp / "plan.json"
        run = lambda *a, **kw: subprocess.run(  # noqa: E731
            [sys.executable, "-B", str(SCRIPT), "--repo-root", str(repo), *a],
            capture_output=True, text=True, cwd=repo, **kw)
        plan = run("--base", base, "--head", head, "--plan", "--plan-out", str(plan_file),
                   "--reuse-manifest", str(master / "manifest.json"),
                   "--reuse-url", master.as_uri(), "--audit-sample", "1")
        self.assertEqual(plan.returncode, 0, plan.stderr)
        matrix = json.loads(plan.stdout)
        doc = json.loads(plan_file.read_text())
        # delta is new -> recorded; of alpha/beta/gamma all reusable, 1 audited.
        self.assertEqual(sorted(doc["record"]), [f"{page.SCENARIO_DIR}/delta.yaml"])
        self.assertEqual(len(doc["reused"]), 3)
        self.assertEqual(len(doc["audit"]), 1)
        self.assertEqual(matrix["count"], 1)

        shard_env = dict(os.environ, STUB_HUE=stub_hue)
        shard = subprocess.run(
            [sys.executable, "-B", str(SCRIPT), "--repo-root", str(repo),
             "--plan-file", str(plan_file), "--runner", str(runner),
             "--out", str(out), "--shard", "0/1"],
            capture_output=True, text=True, cwd=repo, env=shard_env)
        self.assertEqual(shard.returncode, 0, shard.stderr)

        collect = run("--plan-file", str(plan_file), "--out", str(out), "--collect",
                      "--baseline-url", "../../../scenarios")
        return out, collect

    def test_reuse_with_clean_audit(self):
        with tempfile.TemporaryDirectory() as tmp:
            out, collect = self.run_pipeline(Path(tmp), stub_hue="60")
            self.assertEqual(collect.returncode, 0, collect.stderr)
            html = (out / "index.html").read_text()
            self.assertIn("3 unchanged scenario(s) reuse the videos", html)
            self.assertIn('src="../../../scenarios/media/alpha/blue.webm"', html)
            self.assertIn('src="media/delta/blue.webm"', html)
            self.assertNotIn("Reuse audit failed", html)
            summary = json.loads((out / "reuse-summary.json").read_text())
            self.assertEqual(summary["reused"], 3)
            self.assertEqual(summary["recorded"], 1)
            self.assertEqual(summary["audit_failures"], {})
            # Clean audits leave no stray media behind.
            self.assertFalse(list((out / "audit").glob("*/")) if (out / "audit").exists() else [])

    def test_audit_mismatch_fails_loudly_but_writes_page(self):
        with tempfile.TemporaryDirectory() as tmp:
            # The PR's stub renders different pixels than master's recording.
            out, collect = self.run_pipeline(Path(tmp), stub_hue="90")
            self.assertEqual(collect.returncode, 4, collect.stderr)
            self.assertIn("::error::reuse audit mismatch", collect.stdout)
            html = (out / "index.html").read_text()
            self.assertIn("Reuse audit failed", html)
            summary = json.loads((out / "reuse-summary.json").read_text())
            self.assertEqual(len(summary["audit_failures"]), 1)


class RecordPanelsTests(unittest.TestCase):
    def test_panels_videos_copied_and_reported(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp = Path(tmp)
            runner = tmp / "runner.sh"
            # Fake runner: blue and red views, panels for blue only.
            runner.write_text(
                "#!/usr/bin/env bash\nset -eu\nout=\"\"\n"
                "while [ $# -gt 0 ]; do case \"$1\" in --out-dir) out=\"$2\"; shift 2;; "
                "*) shift;; esac; done\nmkdir -p \"$out/alpha\"\n"
                "touch \"$out/alpha/blue.webm\" \"$out/alpha/red.webm\" "
                "\"$out/alpha/blue_panels.webm\"\n")
            runner.chmod(0o755)
            media = tmp / "media"
            results = page.record_videos(["tests/scenarios/alpha.yaml"], runner, tmp, media)
            info = results["tests/scenarios/alpha.yaml"]
            self.assertTrue(info["have_video"])
            self.assertEqual(info["panels"], ["blue"])
            self.assertTrue((media / "alpha" / "blue_panels.webm").is_file())
            self.assertFalse((media / "alpha" / "red_panels.webm").exists())


class ManifestTests(unittest.TestCase):
    def test_master_manifest_records_panels(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            results = {"tests/scenarios/a.yaml":
                       {"stem": "a", "ok": True, "have_video": True, "detail": "",
                        "panels": ["blue", "red"]}}
            page.write_reuse_manifest(out, "HEAD", ROOT, results)
            manifest = json.loads((out / "manifest.json").read_text())
            self.assertEqual(manifest["scenarios"]["tests/scenarios/a.yaml"]["panels"],
                             ["blue", "red"])

    def test_master_manifest_shape(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp)
            results = {"tests/scenarios/a.yaml":
                       {"stem": "a", "ok": True, "have_video": True, "detail": ""}}
            page.write_reuse_manifest(out, "HEAD", ROOT, results)
            manifest = json.loads((out / "manifest.json").read_text())
            self.assertEqual(len(manifest["commit"]), 40)
            entry = manifest["scenarios"]["tests/scenarios/a.yaml"]
            self.assertEqual(entry, {"stem": "a", "ok": True, "have_video": True})


if __name__ == "__main__":
    unittest.main()
