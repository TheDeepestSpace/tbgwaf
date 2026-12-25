# Nightly optimizer

Each night, find and land ONE measurable performance improvement: rendering
speed (CPU or GPU), shaders, frame time, simulation/server speed, memory usage
or memory size, load/build time.

## 0. Skip check
If your previous `optimizer` PR is still open, stop and do nothing tonight.

## 1. Measure first
Read `.the-intern/optimized.md` first so you don't repeat past work.
Build and run the Performance suite (`tactics_performance_suite`, see README
"Performance suite") and look at the published history on gh-pages
(`performance/`). Profile where useful (perf, valgrind/massif, heaptrack,
GL timer queries, `-ftime-report`). Pick the hotspot with the best
expected win for the risk, e.g.:
- Rendering: draw call count, redundant state changes, overdraw, shadow/FOV
  passes, mesh batching/instancing, culling, LOD.
- Shaders: branch/texture-fetch cost, precision, work moved per-vertex or
  precomputed, shader variants.
- CPU: hot loops, allocations per frame, cache-unfriendly layouts, needless
  copies, O(n^2) algorithms (traversal, FOV, map generation).
- Memory: peak/steady usage, struct size/padding, duplicated buffers, leaks.
- Server/netcode: tick cost, snapshot size.

## 2. Rules
- Behaviour must not change: same simulation results, deterministic for a
  given seed, replays and server/client agree. Goldens must stay identical
  unless a visual change is truly invisible and you explain it.
- No quality reductions (lower resolution, fewer shadows, etc.) unless behind
  an existing setting and default unchanged.
- One focused change per PR. Prefer small, reviewable diffs.
- If nothing worthwhile is found, don't open a PR; append a "no change" line
  with what you looked at.

## 3. Prove it
Report before/after numbers from the same machine and build type (Release),
several runs, median and spread: FPS/frame time, the specific pass or
function time, and memory (peak RSS / allocation counts) as relevant.
A change with no measurable win (within noise) is not shipped.
Build and all existing tests must pass; add tests for anything non-trivial.

## 4. Record and open the PR
Append a line to `.the-intern/optimized.md` in the format at the top of that
file. Open ONE PR titled `perf: ...` with the hotspot, why it was slow, the
fix, the before/after table and how determinism/goldens were checked.
