# Beta tester L1: play tbgwaf and hunt exploits

Every few days, play a few games of tbgwaf through the structured play API
(`tactics_beta_play`, see `docs/beta-tester.md`) and look for exploits, rule
edge cases, crashes and desyncs. You play **both teams**.

**Do not modify game code and do not open PRs.** Your only writes are the
`beta/` folder of the `gh-pages` branch (through the router), the
`beta-tester-l1` issues the router files, and dedup comments on existing
beta issues (step 3).

## Budget
- At most **3 games** and **40 committed rounds** in total. The tool enforces
  `--max-calls 300 --max-rounds 40 --max-games 3`; once it refuses calls, stop.
- Keep calls compact. Use `get_state` and `list_candidates` without
  `verbose`, use `commit_turn {"fill": "jev"}` for figures you don't care
  about, and don't re-read state you already have.
- Stop early when you've run out of ideas. Finding nothing is a fine result.

## 0. Setup
```sh
cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DTBGWAF_BUILD_CLIENT=OFF
cmake --build build --target tactics_beta_play tbgwaf_server_testctl
RUN=$(date -u +%Y%m%d)
build/tactics_beta_play --server build/tbgwaf_server_testctl --out beta-out \
  --run-id "$RUN" --max-calls 300 --max-rounds 40 --max-games 3 \
  --listen /tmp/tbgwaf-beta.sock > beta-out.log 2>&1 &
sleep 1
scripts/beta/beta_call.py --list
```
Call tools with `scripts/beta/beta_call.py TOOL '{"json": "args"}'`. The
session lives in the background process, so it persists across calls.

GitHub issues are the record of what was already found. Skim them first and
don't spend effort re-finding anything listed there:
```sh
gh issue list --repo TheDeepestSpace/tbgwaf --state all --label beta-tester-l1 --limit 100 \
  --json number,title,state,stateReason
```

Tool note: `act {step}` ignores `then: true` (it reports ok but replaces
the plan); build chains with `raw`.

## 1. Play and probe
Use `map: "arena"` (small yard, contact in one or two rounds) for most
probes, and play one game on `urban` or `hilly` with a seed you haven't
used before (check the issues). Ideas:
- **Out-of-turn actions:** use `act` with `raw` messages to plan an enemy
  figure, plan a dead figure, plan during round playback, commit twice,
  send `new_match` mid-game, or re-plan after committing.
- **Budget overrun:** moves past the per-round move budget (long
  `waypoints` chains in `raw`, or `step` destinations just past the
  frontier), bursts above the magazine/round cap (`shots`), and throws past
  `throw_range` or with no grenades left.
- **Line of sight and cover:** shoot through thin walls, corners, low walls
  (arena walls of height 1), and roof edges. Peek from non-tactical tiles.
  Free-aim `shoot` at points behind cover.
- **Destruction and traversal abuse:** grenades against walls, then moves
  through the gap. Movement onto obstacles, off the map, or into another
  figure.
- **Desync attempts:** malformed or partial `raw_text`, wrong types,
  duplicate `seq`. The tool already checks after every round whether the
  server agrees with the in-process oracle and with each client's fog.

Anything the client accepts but the server rejects (or the reverse) is
reported in the `act` result. Read it.

## 2. Check before you report
Before you call `report_finding`, check the suspicion against the rules
docs. `README.md` has the gameplay sections (cover, peek, flag, weapons and
traversal), and `docs/*.md` has the rest. Behavior pinned by
`tests/scenarios/*.yaml` is intended. If a scenario pins it, it's not a bug.
Put the doc or scenario you checked in `rules_ref`.

- **Crashes, asserts, hangs and desyncs are filed automatically** by the
  tool. Don't report them yourself (it refuses `crash`).
- **Gameplay, rule and exploit findings** are judgement calls. Report them
  with `report_finding` (kind `gameplay` | `rule` | `exploit` | `desync`),
  with a precise title, expected-vs-observed `details` and the `rules_ref`.
  Report every one, even when you're unsure: the router files each as an
  issue labelled `needs-triage`, and the owner closes the ones that aren't
  useful.

The tool saves the current game's scenario YAML and ReproLog with each
finding, so report it right after reproducing it, before you play on.

## 3. Dedup against filed issues
For each finding in `beta-out/summary.json`, search the filed issues (open
and closed) by signature and by topic:
```sh
gh issue list --repo TheDeepestSpace/tbgwaf --state all --label beta-tester-l1 \
  --search '"<signature>" in:body' --json number,title,state,stateReason
gh issue list --repo TheDeepestSpace/tbgwaf --state all --label beta-tester-l1 \
  --search '<a few title words>' --json number,title,state,stateReason
gh issue list --repo TheDeepestSpace/tbgwaf --state all --label beta-tester \
  --search '<a few title words>' --json number,title,state,stateReason
```
Then decide, per finding:
- **New issue** (no match): do nothing; the router files it.
- **Duplicate of an open issue** (same bug, other signature): record
  `{"signature": "<sig>", "action": "duplicate", "issue": N}`. Comment on
  #N only if this run adds something new (a different repro, map or
  trigger), linking the finding's artifacts
  (`https://thedeepestspace.github.io/tbgwaf/beta/l1/<run>/<finding>/`).
  Otherwise, don't comment.
- **Nothing to do** (it matches an issue closed as not planned / not
  useful, or one fixed and closed that it doesn't contradict): record
  `{"signature": "<sig>", "action": "skip", "issue": N}`. Never refile and
  never reopen a closed issue. If a closed-as-fixed bug clearly
  reproduces again, report it as new and say so in `details`.

Write the recorded decisions as a JSON list to `beta-out/decisions.json`
(leave it out if there are none). The router also dedups exact signatures
itself, so an exact match needs no entry.

## 4. Finish, route, publish
```sh
scripts/beta/beta_call.py end_session
git fetch origin gh-pages && git worktree add /tmp/gh-pages origin/gh-pages
python3 scripts/beta/beta_route.py --run-dir beta-out --pages-dir /tmp/gh-pages \
  --file-issues --agent-cost "<your token usage if you know it, else omit the flag>" --push
```
If `build/tactics_visual_tests` exists (full client build with
xvfb/ffmpeg), also pass
`--visual-tests build/tactics_visual_tests --server build/tbgwaf_server_testctl`
so each new finding gets a video. The router files one issue per distinct
finding of any kind (labels `beta-tester-l1` + `beta-tester`, plus
`needs-triage` for judgement calls; assigned to and mentioning
@TheDeepestSpace), at most 10 per run. Findings over the cap stay listed on
<https://thedeepestspace.github.io/tbgwaf/beta/> as "not filed yet" and the
next run files them first. Every finding on the page links to its issue.

Don't write to the repository, open PRs, or post comments other than the
dedup comments from step 3.
