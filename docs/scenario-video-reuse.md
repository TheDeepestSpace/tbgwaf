# Scenario video reuse in PR previews (issue #474)

Every PR preview push used to re-record videos for **every** scenario across
up to 18 `scenario_shard` jobs, even when the output could not differ from
what master already published. The `plan_scenarios` job (ci.yml; `plan_shards` in scenarios-master.yml) now decides, per
scenario, whether to record or to reuse master's published video, and sizes
the shard matrix only from what actually needs recording.

## How a scenario qualifies for reuse

Reuse is **deny-by-default**. For a PR push, `plan_scenarios`:

1. Fetches master's published `scenarios/manifest.json` from gh-pages: the
   commit the master videos were recorded at plus each scenario's outcome
   (written by `scenarios-master.yml` via `--master`).
2. Diffs that commit against the PR head (`git diff`, actual tree contents).
   If **any** changed file outside `tests/scenarios/` is not on the explicit
   known-safe list, nothing is reused and everything records as before. The
   safe list lives in one place —
   `scripts/generate_scenario_review_page.py` (`REUSE_SAFE_*`) — and only
   names things that provably cannot change recorded pixels (docs, markdown,
   goldens, the non-recording CI workflows, script/beta tests). All of
   `src/`, `server/`, `web/`, `scripts/`, `CMakeLists.txt` and the
   `Dockerfile` (it pins the renderer/encoder toolchain) force a full
   re-render. When in doubt, leave a path off the list: the only cost is
   re-rendering.
3. Reuses an unchanged scenario only if its YAML is byte-identical between
   that master commit and the PR head *and* master's manifest says its
   recording succeeded. New/modified scenarios always record; anything
   ambiguous (no manifest yet, unknown commit, missing video) records.

The decision travels to the shard and publish jobs as the `scenario-plan`
artifact, which also lets those jobs use shallow checkouts (no more ~5 min
`fetch-depth: 0` per shard).

## Audit

On every push that reuses anything, up to 2 randomly sampled (deterministic
per head SHA) reused scenarios are still re-recorded and compared against
master's published videos: equal frame counts and a minimum per-frame PSNR of
45 dB (`AUDIT_MIN_PSNR_DB`). With the pinned encoder settings, identical
frames re-encode byte-identically (PSNR inf) while even a few changed pixels
measured ~38 dB, so the floor splits the two with margin. A mismatch:

- prints `::error` in the shard log and keeps the fresh + master videos next
  to each other under `scenarios/audit/<stem>/` in the published preview,
- puts a warning banner on the review page,
- fails the `publish_scenarios` job (after publishing), so the run goes red.

That means the safe list let something through — fix the list, or force a
full re-render (below).

## Forcing a full re-render

Apply the `preview-full-rerender` label to the PR, then re-run the CI
workflow (the label is checked live, not from the event snapshot). Master
(`scenarios-master.yml`) always records everything.

## What the reviewer sees

Reused scenarios are embedded from master's media URL and marked
"♻ Unchanged — video reused from master @<sha>", with the page header and
the PR's sticky review comment reporting how many scenarios were re-recorded
vs reused.
