# Optimization log

Past optimizations, plus ideas that were examined and rejected, so later runs
don't repeat them. Newest first.

## 2027-01-01 — Allocation-free `PolygonsOverlap` (map generation)

- **Hotspot:** `PolygonsOverlap` in `src/game/MapGenerator.cpp`, the
  clip-based overlap test behind `EmitCoverItems`, `EmitFacades`, `EmitTrees`
  and most other placement checks. It copied `a`, then ran `KeepSide` once
  per edge of `b`, and each call returned a fresh `std::vector` grown by
  `push_back`. Sampling profile (gprofng, urban-elevated): `KeepSide` +
  `PolygonsOverlap` + malloc/free/realloc were ~35–40% of map build time.
- **Change:** the clip arithmetic moved into `KeepSideInto` (pointer in/out,
  one copy of the code). `KeepSide` calls it. `PolygonsOverlap` ping-pongs
  between two 64-point stack buffers (heap only past that; never hit on
  seeds 1–12) and returns early once the clip is empty. The final area uses a
  new `PolygonSignedArea(const glm::vec2*, size_t)`, which the vector
  overload now calls. Same clip sequence, same float ops, so same answers.
- **Win (x86-64 container, 4 vCPU, GCC 15, Release `-O3`; alternating runs of
  seeds 1–5, per-map mean):** `urban-elevated` 1987 → 1491 ms median
  (−25.0%; ranges 1978–2000 vs 1465–1500, 7 runs each). `urban` 166.5 →
  132.4 ms (−20.5%; 165.9–167.1 vs 131.6–134.1, 5 runs each).
- **Determinism:** field-by-field scene hash (obstacles, walk surfaces,
  massing, facade openings, ziplines, props, trees, units, roads, sidewalks,
  beams) identical for seeds 1–12 on urban-elevated, urban, hills and oil-rig
  at -O3, and on urban-elevated and urban at -O2 (-O2 also matches -O3).
  All 24 ctest suites pass (non-GL build), including the pinned fingerprints.

### Examined, not landed

- **Bounding-box reject before the clip:** not exactly equivalent.
  A degenerate (collinear) `b` keeps a whole line, not its bounds, and
  float interpolation can leave a sliver whose shoelace area isn't exactly
  0. Rejected in favour of the allocation-free clip.

## 2026-12-31 — Zipline deck clearance pre-check (map generation)

- **Hotspot:** `PlaceZiplines` → `clear()` in `src/game/MapGenerator.cpp`.
  On the default `urban-elevated` map, about 200 candidate cables per map
  were each tested against every walk surface (about 2,450 decks and ramps).
  Every test rebuilt the deck's XZ outline and made 42 full
  `DistanceToPolygon` calls (street anchor + 41 cable samples). That was
  ~720 ms of a ~2.3 s map build (Release, `-O3`).
- **Change:** deck outlines and bounds are built once per call.
  `PolygonCertainlyFartherThan` skips the full distance only when the result
  is provably ≥ the threshold: the point is more than `m + 0.01` outside the
  deck bounds, and `DistanceToPolygon`'s own edge-side test (same expression)
  has strictly mixed signs, so it can't return its "inside" 0. Any other case
  still runs the original call, so the answers are identical.
- **Win (x86-64 container, 4 vCPU, Release; 7 alternating runs × 5 seeds):**
  whole-map `GenerateMapByKind("urban-elevated")` 2282 → 1863 ms median
  (−18.4%; ranges 2276–2300 vs 1858–1872). `PlaceZiplines` 722 → 345 ms.
  `hilly` ~2330 → ~1895 ms; `urban` 199 → 162 ms.
- **Determinism:** bitwise scene hash (obstacles, walk surfaces, ziplines,
  trees, massing, units) identical for seeds 1–12 on urban-elevated, urban,
  urban-merge and hilly, across -O2 and -O3 builds. Pinned fingerprint tests pass.

### Examined, not landed (yet)

- **Bounding-box reject in the zipline cable-vs-obstacle loop**
  (`clear()`, the per-step footprint loop): no measurable win. That loop
  already rejects per sample by bounds and costs ~2 ms/map. Rejected.
- **`EmitCoverItems` (~850 ms/map), `EmitFacades` (~420 ms/map), `EmitTrees`
  (~220 ms/map)** on urban-elevated: same brute-force pattern (every
  candidate × every obstacle / walk surface via `RectPolygonGap`,
  `PolygonsOverlap`, per-call outline copies). These are the next-best
  targets, but each spans many loops with different predicates. Needs a
  separate, carefully equivalence-checked change.
- **Remaining `PlaceZiplines` cost (~345 ms/map):** the navmesh build
  (~65 ms) and the per-sample edge-side scan over far decks. A convexity
  certificate could drop the scan, but it isn't exactly equivalent under
  float rounding for slivers. Rejected for now.
