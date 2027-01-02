# Debounced gh-pages publishing (issue #496)

Everything served at `https://thedeepestspace.github.io/tbgwaf/` lives on the
`gh-pages` branch, and every push to it restarts the GitHub Pages build
(observed 7-17 min). PR preview and master publish jobs used to push every
3-8 minutes on a busy day, so builds were cancelled by the next push and
nothing went live (29/29 builds cancelled on 2026-12-28). Publishing is now
debounced: pushes are batched so a quiet gap always follows the last one and
the final Pages build completes.

## How it works

1. **Requesting.** A publish job stages its output with
   `scripts/request_gh_pages_publish.sh <channel> <dest> <src> [--replace]`,
   uploads the staged directory as a `gh-pages-request-<channel>` artifact
   (2-day retention), and nudges the publisher with
   `gh workflow run gh-pages-publisher.yml`. The job finishes immediately; it
   never touches gh-pages and holds no lock.
2. **Debouncing.** `.github/workflows/gh-pages-publisher.yml` (one run at a
   time; extra dispatches coalesce into a single queued follow-up) polls the
   pending request artifacts and sleeps until **no new request arrived for
   `QUIET_MINUTES`** (default 12), or the **oldest pending request has waited
   `MAX_WAIT_MINUTES`** (default 35), so constant activity cannot delay
   publishing forever. The wait happens outside any lock.
3. **Publishing.** The publish job (under the shared `gh-pages-deploy` lock,
   download + one push only) snapshots the pending requests, downloads them,
   applies them oldest-first to a fresh gh-pages worktree — the newest
   request per `(channel, dest)` supersedes older ones, so a same-PR re-push
   wins — prunes previews (below), makes **one commit, one push** (with
   retries against the direct pushers), reports site size / file count before
   and after to the step summary, and only then deletes the consumed
   artifacts. Requests that arrive while it runs are not in the snapshot and
   go to the next cycle; their own dispatch (or the half-hourly scheduled
   sweep) starts it.

A request artifact contains `manifest.json` (`channel`, `dest`, `replace`,
`requested_at`, run metadata) and `payload/`, which is copied into `<dest>`
(`--replace` empties the directory first; the site root `.` is overlay-only).
Only artifacts uploaded by runs of this repository's own branches are
honoured — a fork PR could upload a forged request, but cannot fake its run's
head repository. Logic lives in `scripts/gh_pages_publisher.py`
(`wait` / `collect` / `publish` / `finish`), unit-tested by
`tests/scripts/test_gh_pages_publisher.py`.

## Preview pruning

On every cycle (including scheduled sweeps that publish nothing) the
publisher deletes `pr-preview/pr-N` directories whose PR is no longer open,
and caps the retained open-PR previews at `MAX_PREVIEWS` (default 30, oldest
PR numbers pruned first). This is the guaranteed cleanup path:
`pr-preview-cleanup.yml` still removes a preview immediately on close, but
its `pull_request_target` trigger can be restricted and never fire (#478,
#496). A failed open-PR listing skips the prune rather than pruning
everything.

## Who publishes how

Through requests (debounced): `ci.yml` (`preview`,
`publish_scenarios`, `publish_integration`, `publish_performance`,
`publish_hud`), `pages.yml`
(master WASM site, channel `pages-root`), `scenarios-master.yml` (channel
`scenarios-master`).

Still pushing directly, serialized by the `gh-pages-deploy` lock exactly as
before: `performance.yml` (read-modify-write of `performance/history/`),
`beta-tester.yml` (merges published state and files issues),
`pr-preview-cleanup.yml`, `gh-pages-maintenance.yml`, and the publisher
itself. These are low-frequency; `scripts/check_gh_pages_lock.py` still
enforces that no lock holder builds or renders.

## Configuration

Repository **variables** (Settings → Secrets and variables → Actions →
Variables), read on every run — no code change needed:

| Variable | Default | Meaning |
|---|---|---|
| `GH_PAGES_QUIET_MINUTES` | 12 | publish once no new request arrived for this long |
| `GH_PAGES_MAX_WAIT_MINUTES` | 35 | never delay a pending request longer than this |
| `GH_PAGES_MAX_PREVIEWS` | 30 | cap on retained open-PR preview dirs (0 = no cap) |

The `debounce` job's `timeout-minutes: 50` must stay above
`GH_PAGES_MAX_WAIT_MINUTES`; raise both together. Manual runs can override
per-run: `gh workflow run gh-pages-publisher.yml -f quiet_minutes=0` publishes
everything pending immediately, and `-f dry_run=true` collects and applies but
pushes nothing and keeps the request artifacts.

## The delay tradeoff

Content used to appear (when Pages builds weren't being cancelled) within one
build of each push. Now a page goes live after *quiet period + Pages build*:
typically ~15-30 min after its job finishes, worst case ~`MAX_WAIT` + build
under constant activity. In exchange, a burst of N publishes costs one push
and one Pages build, intermediate states are never built at all, and — the
point of #496 — the last build after activity stops always completes, so the
site can no longer be wedged by its own publishing cadence. Lowering
`GH_PAGES_QUIET_MINUTES` trades more (cancellable) intermediate builds for
lower latency.

## Failure modes

- **Dispatch fails** (e.g. no `actions: write`): the request waits for the
  scheduled sweep (`11,41 * * * *`).
- **Publisher crashes after pushing but before deleting artifacts**: the next
  cycle re-applies them; applying a request is idempotent, so this yields an
  empty diff and no push.
- **Artifact expires unconsumed** (2 days): the request is lost; re-run the
  producing workflow. This only happens if the publisher has been failing for
  days — check its runs.
- **Push race with a direct pusher**: the publisher refetches and retries up
  to 6 times, like `publish_to_preview.sh`.
