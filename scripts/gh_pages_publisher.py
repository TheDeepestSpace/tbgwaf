#!/usr/bin/env python3
"""Debounced gh-pages publisher (issue #496).

Every push to gh-pages restarts the GitHub Pages build (7-17 min), so pushes
arriving every few minutes meant no build ever finished. Publish jobs
therefore no longer push one by one: they stage a request with
scripts/request_gh_pages_publish.sh, upload it as a `gh-pages-request-*`
artifact and dispatch .github/workflows/gh-pages-publisher.yml, which runs
this script:

  wait     poll pending request artifacts until no new one arrived for
           --quiet-minutes, or the oldest waited --max-wait-minutes
  collect  snapshot and download every pending request into --dir
  publish  apply the snapshot to a fresh gh-pages worktree (the newest
           request per (channel, dest) supersedes older ones), prune the
           previews of closed PRs, commit and push ONCE (retrying against
           the remaining direct pushers)
  finish   delete the consumed request artifacts; anything uploaded after
           `collect` ran stays pending for the next cycle

A request artifact contains manifest.json ({channel, dest, replace,
requested_at, ...}) and a payload/ directory that is copied into <dest>
(--replace empties <dest> first). Only artifacts uploaded by runs of this
repository's own branches are honoured: a fork PR can modify a workflow and
upload arbitrary artifacts, but cannot fake its run's head repository.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
import time
import zipfile
from datetime import datetime, timezone
from pathlib import Path, PurePosixPath

ARTIFACT_PREFIX = "gh-pages-request-"
GH_PAGES_BRANCH = "gh-pages"
PREVIEW_DIR = "pr-preview"
PUSH_ATTEMPTS = 6
CHANNEL_RE = re.compile(r"^[a-z0-9][a-z0-9-]{0,39}$")
# GitHub Pages sites are limited to 1 GB; warn before that breaks builds.
SIZE_WARN_BYTES = 900_000_000


def log(msg):
    print(msg, flush=True)


def warn(msg):
    print(f"::warning::{msg}", flush=True)


# --------------------------- pure logic (unit tested) ---------------------


def decide(ages_s, quiet_s, max_wait_s):
    """What to do given the ages (seconds) of all pending requests.

    Returns (action, sleep_s) with action one of "idle" (nothing pending),
    "publish", or "wait" (sleep sleep_s and look again). A new arrival resets
    the quiet clock, but the oldest request never waits past max_wait_s.
    """
    if not ages_s:
        return "idle", 0
    newest, oldest = min(ages_s), max(ages_s)
    if newest >= quiet_s or oldest >= max_wait_s:
        return "publish", 0
    sleep = min(quiet_s - newest, max_wait_s - oldest)
    # Cap the nap so the log shows a heartbeat; the loop re-checks anyway.
    return "wait", max(5, min(300, int(sleep) + 1))


def valid_dest(dest):
    if not isinstance(dest, str) or not dest:
        return False
    if dest == ".":
        return True
    return all(p not in ("", ".", "..", ".git") for p in dest.split("/"))


def validate_manifest(m):
    """Returns None if the manifest is usable, else the reason to drop it."""
    if not isinstance(m, dict):
        return "manifest is not an object"
    if not isinstance(m.get("channel"), str) or not CHANNEL_RE.match(m["channel"]):
        return f"bad channel {m.get('channel')!r}"
    if not valid_dest(m.get("dest")):
        return f"bad dest {m.get('dest')!r}"
    if not isinstance(m.get("replace"), bool):
        return "bad replace flag"
    if m["replace"] and m["dest"] == ".":
        return "replace is not allowed for the site root"
    if not isinstance(m.get("requested_at"), int):
        return "bad requested_at"
    return None


def select_requests(requests):
    """The newest request per (channel, dest) wins; the winners are applied
    oldest first (ties: replace before overlay, then artifact id)."""
    best = {}
    for r in requests:
        key = (r["channel"], r["dest"])
        cur = best.get(key)
        if cur is None or (r["requested_at"], r["id"]) > (cur["requested_at"], cur["id"]):
            best[key] = r
    return sorted(best.values(), key=lambda r: (r["requested_at"], not r["replace"], r["id"]))


def prune_plan(previews, open_prs, max_previews):
    """previews: [(pr_number, relpath)]. Returns the relpaths to delete:
    every preview whose PR is not open, then (when max_previews > 0) the
    lowest-numbered open ones past the cap."""
    remove = [p for n, p in previews if n not in open_prs]
    kept = sorted((n, p) for n, p in previews if n in open_prs)
    if max_previews and max_previews > 0 and len(kept) > max_previews:
        remove += [p for _, p in kept[: len(kept) - max_previews]]
    return remove


def safe_extract(zip_path, dest):
    with zipfile.ZipFile(zip_path) as z:
        for info in z.infolist():
            parts = PurePosixPath(info.filename).parts
            if info.filename.startswith("/") or any(p in ("..", ".git") for p in parts):
                raise ValueError(f"unsafe zip member {info.filename!r}")
        z.extractall(dest)


def apply_requests(worktree, requests, requests_dir):
    """Copy each request's payload into its dest inside the worktree."""
    applied = []
    for r in requests:
        payload = Path(requests_dir) / f"req-{r['id']}" / "payload"
        if not payload.is_dir():
            warn(f"request {r['id']} ({r['channel']} -> {r['dest']}): no payload, skipped")
            continue
        dest = Path(worktree) if r["dest"] == "." else Path(worktree) / r["dest"]
        if r["replace"] and r["dest"] != ".":
            shutil.rmtree(dest, ignore_errors=True)
        dest.mkdir(parents=True, exist_ok=True)
        shutil.copytree(payload, dest, dirs_exist_ok=True)
        applied.append(r)
    return applied


def find_previews(worktree):
    """[(pr_number, relpath)] for pr-preview/pr-N and legacy top-level pr-N."""
    root = Path(worktree)
    out = []
    umbrella = root / PREVIEW_DIR
    for parent, prefix in ((umbrella, f"{PREVIEW_DIR}/"), (root, "")):
        if not parent.is_dir():
            continue
        for child in parent.iterdir():
            m = re.fullmatch(r"pr-(\d+)", child.name)
            if m and child.is_dir():
                out.append((int(m.group(1)), prefix + child.name))
    return out


# --------------------------- gh / git plumbing ----------------------------


def gh(*args, out_path=None):
    cmd = ["gh", *args]
    if out_path is not None:
        with open(out_path, "wb") as f:
            subprocess.run(cmd, check=True, stdout=f)
        return ""
    return subprocess.run(cmd, check=True, capture_output=True, text=True).stdout


def repo():
    return os.environ["GITHUB_REPOSITORY"]


def parse_iso(s):
    return datetime.fromisoformat(s.replace("Z", "+00:00"))


def list_pending():
    """Pending request artifacts, oldest first."""
    raw = gh("api", "--paginate", f"repos/{repo()}/actions/artifacts?per_page=100",
             "--jq", ".artifacts[]")
    pending = []
    for line in raw.splitlines():
        if not line.strip():
            continue
        a = json.loads(line)
        if not a.get("name", "").startswith(ARTIFACT_PREFIX) or a.get("expired"):
            continue
        run = a.get("workflow_run") or {}
        # Fork runs can upload arbitrary artifacts; never publish those.
        if run.get("repository_id") is None or run.get("head_repository_id") != run.get("repository_id"):
            warn(f"ignoring request artifact {a['id']} ({a.get('name')}) from a fork run")
            continue
        pending.append({
            "id": a["id"],
            "name": a["name"],
            "created_at": a["created_at"],
            "run_id": run.get("id"),
        })
    pending.sort(key=lambda a: (a["created_at"], a["id"]))
    return pending


def run_git(repo_dir, *args, check=True, capture=False):
    return subprocess.run(["git", "-C", str(repo_dir), *args], check=check,
                          capture_output=capture, text=True)


def tree_stats(repo_dir, ref):
    """(file_count, total_blob_bytes) of a tree-ish."""
    out = run_git(repo_dir, "ls-tree", "-r", "-l", ref, capture=True).stdout
    files, size = 0, 0
    for line in out.splitlines():
        fields = line.split("\t", 1)[0].split()
        files += 1
        if fields[3].isdigit():
            size += int(fields[3])
    return files, size


def step_summary(text):
    log(text)
    path = os.environ.get("GITHUB_STEP_SUMMARY")
    if path:
        try:
            with open(path, "a") as f:
                f.write(text + "\n")
        except OSError as e:  # the push already succeeded; don't fail on reporting
            warn(f"could not write step summary: {e}")


# --------------------------- subcommands ----------------------------------


def cmd_wait(args):
    quiet_s = args.quiet_minutes * 60
    max_wait_s = args.max_wait_minutes * 60
    failures = 0
    while True:
        try:
            pending = list_pending()
            failures = 0
        except subprocess.CalledProcessError as e:
            failures += 1
            if failures >= 10:
                raise
            warn(f"could not list artifacts (attempt {failures}): {e}")
            time.sleep(30)
            continue
        now = datetime.now(timezone.utc)
        ages = [(now - parse_iso(p["created_at"])).total_seconds() for p in pending]
        action, sleep_s = decide(ages, quiet_s, max_wait_s)
        if action == "idle":
            log("no pending gh-pages requests")
            return
        if action == "publish":
            log(f"quiet period over: {len(pending)} pending request(s), newest "
                f"{min(ages) / 60:.1f} min old, oldest {max(ages) / 60:.1f} min old")
            return
        log(f"{len(pending)} pending request(s); newest {min(ages) / 60:.1f} min old "
            f"(quiet {args.quiet_minutes:g} min, cap {args.max_wait_minutes:g} min); "
            f"sleeping {sleep_s}s")
        time.sleep(sleep_s)


def cmd_collect(args):
    outdir = Path(args.dir)
    outdir.mkdir(parents=True, exist_ok=True)
    requests, consumed = [], []
    for p in list_pending():
        req_dir = outdir / f"req-{p['id']}"
        zip_path = outdir / f"req-{p['id']}.zip"
        try:
            for attempt in range(3):
                try:
                    gh("api", f"repos/{repo()}/actions/artifacts/{p['id']}/zip",
                       out_path=zip_path)
                    break
                except subprocess.CalledProcessError:
                    if attempt == 2:
                        raise
                    time.sleep(5)
            safe_extract(zip_path, req_dir)
            manifest = json.loads((req_dir / "manifest.json").read_text())
            err = validate_manifest(manifest)
            if err:
                raise ValueError(err)
        except Exception as e:  # a broken request must not wedge the queue
            warn(f"dropping request artifact {p['id']} ({p['name']}): {e}")
            consumed.append(p["id"])
            continue
        finally:
            zip_path.unlink(missing_ok=True)
        requests.append({
            "id": p["id"],
            "channel": manifest["channel"],
            "dest": manifest["dest"],
            "replace": manifest["replace"],
            "requested_at": manifest["requested_at"],
            "run_id": manifest.get("run_id") or p.get("run_id"),
            "created_at": p["created_at"],
        })
        consumed.append(p["id"])
    (outdir / "snapshot.json").write_text(
        json.dumps({"requests": requests, "consumed": consumed}, indent=1))
    log(f"collected {len(requests)} request(s); {len(consumed)} artifact(s) to consume")


def cmd_publish(args):
    snap_path = Path(args.dir) / "snapshot.json"
    snapshot = json.loads(snap_path.read_text()) if snap_path.exists() else {"requests": []}
    winners = select_requests(snapshot["requests"])
    superseded = len(snapshot["requests"]) - len(winners)
    cwd = Path.cwd()

    open_prs = None
    try:
        raw = gh("api", "--paginate", f"repos/{repo()}/pulls?state=open&per_page=100",
                 "--jq", ".[].number")
        open_prs = {int(x) for x in raw.split()}
    except Exception as e:  # a failed listing must not prune everything
        warn(f"could not list open PRs; skipping the preview prune: {e}")

    run_git(cwd, "config", "user.name", "github-actions[bot]")
    run_git(cwd, "config", "user.email",
            "41898282+github-actions[bot]@users.noreply.github.com")

    for attempt in range(1, PUSH_ATTEMPTS + 1):
        run_git(cwd, "fetch", "--depth=1", "origin", GH_PAGES_BRANCH)
        base = Path(tempfile.mkdtemp(prefix="ghp-"))
        worktree = base / "tree"
        run_git(cwd, "worktree", "add", "-f", "--detach", str(worktree), "FETCH_HEAD")
        try:
            before_files, before_size = tree_stats(cwd, "FETCH_HEAD")
            applied = apply_requests(worktree, winners, args.dir)
            pruned = []
            if open_prs is not None:
                for rel in prune_plan(find_previews(worktree), open_prs, args.max_previews):
                    shutil.rmtree(Path(worktree) / rel, ignore_errors=True)
                    pruned.append(rel)
            run_git(worktree, "add", "-A")
            if run_git(worktree, "diff", "--cached", "--quiet", check=False).returncode == 0:
                log("nothing to publish: gh-pages is already up to date")
                return
            lines = [f"- {r['channel']} -> {r['dest']}"
                     f"{' (replace)' if r['replace'] else ''} [run {r['run_id']}]"
                     for r in applied]
            lines += [f"- prune {p}" for p in pruned]
            msg = (f"Publish {len(applied)} request(s), prune {len(pruned)} preview(s)\n\n"
                   + "\n".join(lines))
            run_git(worktree, "commit", "-qm", msg)
            after_files, after_size = tree_stats(worktree, "HEAD")
            if args.dry_run:
                log("dry run: not pushing. Would commit:\n" + msg)
                return
            if run_git(worktree, "push", "origin", f"HEAD:{GH_PAGES_BRANCH}",
                       check=False).returncode == 0:
                step_summary(
                    f"### gh-pages publish\n"
                    f"- applied {len(applied)} request(s) ({superseded} superseded), "
                    f"pruned {len(pruned)} preview dir(s)\n"
                    f"- site: {before_files} files / {before_size / 1e6:.1f} MB -> "
                    f"{after_files} files / {after_size / 1e6:.1f} MB\n"
                    + "\n".join(lines))
                if after_size > SIZE_WARN_BYTES:
                    warn(f"gh-pages is {after_size // 1_000_000} MB; "
                         "the GitHub Pages limit is 1 GB")
                return
            warn(f"push attempt {attempt} lost a race with another pusher; retrying")
        finally:
            run_git(cwd, "worktree", "remove", "--force", str(worktree), check=False)
            shutil.rmtree(base, ignore_errors=True)
        time.sleep(attempt * 3)
    sys.exit("failed to push gh-pages after retries")


def cmd_finish(args):
    snap_path = Path(args.dir) / "snapshot.json"
    if not snap_path.exists():
        log("no snapshot; nothing to delete")
        return
    consumed = json.loads(snap_path.read_text()).get("consumed", [])
    deleted = 0
    for aid in consumed:
        try:
            gh("api", "-X", "DELETE", f"repos/{repo()}/actions/artifacts/{aid}")
            deleted += 1
        except subprocess.CalledProcessError as e:
            # Re-applying a leftover request next cycle is idempotent.
            warn(f"could not delete request artifact {aid}: {e}")
    log(f"deleted {deleted}/{len(consumed)} consumed request artifact(s)")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    w = sub.add_parser("wait", help="wait for a quiet period")
    w.add_argument("--quiet-minutes", type=float, required=True)
    w.add_argument("--max-wait-minutes", type=float, required=True)
    w.set_defaults(func=cmd_wait)
    c = sub.add_parser("collect", help="download pending requests")
    c.add_argument("--dir", required=True)
    c.set_defaults(func=cmd_collect)
    p = sub.add_parser("publish", help="apply requests, prune, push once")
    p.add_argument("--dir", required=True)
    p.add_argument("--max-previews", type=int, default=0)
    p.add_argument("--dry-run", action="store_true")
    p.set_defaults(func=cmd_publish)
    f = sub.add_parser("finish", help="delete consumed request artifacts")
    f.add_argument("--dir", required=True)
    f.set_defaults(func=cmd_finish)
    args = ap.parse_args(argv)
    args.func(args)


if __name__ == "__main__":
    main()
