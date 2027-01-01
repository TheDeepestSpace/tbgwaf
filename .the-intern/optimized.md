# Optimization log

Past optimizations, plus ideas that were examined and rejected, so later runs
don't repeat them. Newest first.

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
