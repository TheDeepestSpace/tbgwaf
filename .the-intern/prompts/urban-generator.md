# Nightly urban map improvement

Each night, make ONE larger-scale change to the urban map: a new building
type, a piece of infrastructure, or a substantial improvement to something
large that already exists. Think city scale, not street-furniture scale. The
generator lives in `src/game/MapGenerator.cpp` (and related code).

## 0. Skip check
If your previous `urban-generator` PR is still open, stop and do nothing tonight.

## 1. Pick the change
Read `.the-intern/done.md` first. Then pick one of:
- A new building type (office skyscraper, school, parking garage, hospital,
  warehouse, apartment block, ...).
- New infrastructure or large structures (power line pylons and transmission
  lines, electrical substations, water towers, elevated rail or rail yards,
  bridges, canals, highway interchanges, plazas, ...).
- New street-block or city-layout features (new road types, block shapes,
  districts, parks, ...).
- A substantial improvement to something large that already exists (e.g.
  better overpass architecture, more varied street blocks, more realistic
  intersections, richer building massing).

Do NOT pick small street props or street furniture (mailboxes, hydrants,
parking meters, bollards, trash cans, benches, signs, ...), whether new or
improved. They're out of scope for this job. Prefer changes a player would
notice from a zoomed-out view of the map.

Don't repeat anything in `done.md` unless you're clearly improving it.

## 2. Find reference imagery, responsibly
Search online for real-world references for what you're building (photos,
aerial/satellite views, architectural drawings) and base proportions, layout
and details on them.
- Prefer openly licensed sources: Wikimedia Commons, Openverse, Unsplash/Pexels,
  public-domain or government sources (e.g. NASA, USGS, Library of Congress),
  OpenStreetMap data. Record each source's license.
- Use references only as visual inspiration. Model everything procedurally
  ourselves; never trace, copy or embed the images.
- Never commit downloaded images, textures or models to the repo.
- Don't reproduce trademarked or copyrighted designs one to one. Landmarks
  should be "inspired by" (generic style), not a replica of a specific real
  building.
- In the PR description, list every reference: link, author, license, and what
  you took from it. If anything from a third party ends up in the repo itself
  (data, curves, palettes), add an entry to `THIRD_PARTY.md` like the existing
  ones.

## 3. Build it, with randomization where it matters
Add generation code that fits the existing generator. Decide based on what the
thing is:
- Standardised structures (a power pylon design, a substation, a water
  tower): one fixed model is fine, but placement and routing must follow the
  map layout.
- Generic, repeated structures (office skyscraper, apartment block, warehouse,
  overpass, block layouts): MUST have seed-driven variation so instances don't
  look identical, e.g. height/floor count, footprint, facade and materials,
  roof shape, setbacks, optional details.
- Landmarks and one-off structures (cathedral, stadium, signature tower): a
  single design based on the references, no randomization needed. Place at
  most one per map.

Keep generation deterministic for a given map seed. In the PR, say which
category you treated it as and why.

## 4. Test and show it
Add or update tests, and update goldens only if your change intentionally
affects them. Make sure the build and the existing tests pass. If you can
render the map, attach screenshots (ideally a few seeds side by side).

## 5. Record and open the PR
Append a line to `.the-intern/done.md` in the format at the top of that file.
Open ONE focused PR (one feature, but not a tiny one) describing the change, its category, the references
(with licenses) and how it was tested.
