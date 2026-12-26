# Beta tester (level 0): the game fuzzer

A scheduled fuzzer for game logic that uses no LLM and costs no tokens
(issue #458). `.github/workflows/beta-tester.yml` runs it on master every 2
days (and on `workflow_dispatch`), publishes the
[Beta tester page](https://thedeepestspace.github.io/tbgwaf/beta/) and files
one `beta-tester` issue per new finding.

## What it does

`build/tactics_beta_fuzzer` (`tests/beta/`) plays random cases until its time
budget runs out. A case is

* a map: a seeded generated city or hills (the same generator
  `TBGWAF_MAP_SEED` drives in the app), or a small random arena of blocks
  (some with ramps) and maybe a destructible building;
* a few WEGO rounds of random-valid and adversarial planning through the
  scenario runner's player-equivalent actions: moves (multi-leg plans that
  carry over rounds, destinations past the 5 s budget, off the map edge, into
  the air, onto itself), shots at odd targets (self, team mates, dead or
  missing figures) with out-of-range shot counts, blind fire at absurd
  points, grenades in and out of range (and so collapses and the replans
  after them), peeks, abandoned planning flows, clicks on dead figures,
  commits with figures unplanned.

Every step is written as a tests/scenarios YAML step before it runs, so even
a crash leaves the exact script behind. Cases use `lenient: true` (see
`tests/scenario/Scenario.h`): an action the game refuses is not a script
failure, the runner backs out to selection and carries on.

Each case runs in a forked child under a watchdog and must hold:

| invariant | checked |
| --- | --- |
| `crash` / `hang` / `exception` | no signal, `assert` (the CI build keeps them on), uncaught exception, or result within the watchdog |
| `rule` | after each committed round: all figures exist, finite coordinates inside the map (square and round disc), plausible height, grenades within `[0, kStartingGrenades]`, no resurrection, the round counter steps by one, the round finished |
| `no-floating` | after a round that changed the world: the `no_floating` assertion (and `debris_inside_circle` on round maps) |
| `replay-divergence` | the case's ReproLog replayed on a fresh `GameLogic` reproduces every recorded `StateHash` |
| `desync` / `net-rig` | every third case also runs through `tbgwaf_server_testctl` with one headless client per team (the `net_scenario_tests` rig): after each round the server's `dump_state` must match each client's mirror (alive/position of what the team may see, nothing it may not, round) and the server must accept every plan a client accepted |

## Findings

A failing case is shrunk by delta debugging over its steps (then actions are
swapped for plain `pass`es where the failure survives), keeping the same
**signature**: `<invariant>-<FNV-1a hash>` of the invariant, a category (the
signal and assert text, the failing rule, the diverging input op, the
`no_floating` message kind; numbers collapsed) and, for crashes, the top
three demangled stack frames. Per finding the fuzzer writes
`findings/<signature>/repro.yaml` (a normal scenario file: it fails
`tactics_scenario_tests` the same way where the invariant is an assertion),
`repro.jsonl` (the ReproLog, see [repro-log.md](repro-log.md)) and
`stack.txt` for crashes, plus `findings.json` for the run. The workflow
films each repro with `tactics_visual_tests --video` (one WebM per team, 30 min timeout per repro).

`scripts/beta_tester.py publish` merges the run into `beta/beta-findings.json`
on gh-pages, keyed by signature:

* a new signature opens one issue (label `beta-tester`, at most 3 per run;
  the rest are filed by later runs) with the signature, invariant, stack or
  first mismatching hash, seed, inline repro YAML, page/video links and
  commit;
* a known one with an issue gets a comment only when the commit or the
  frequency changed;
* before fuzzing, every open finding's repro is re-run on the new commit
  (`--recheck`); one that no longer reproduces is marked **fixed** on the
  page. Issues are never closed automatically.

## Running it locally

```sh
cmake -B build -G Ninja && cmake --build build --target tactics_beta_fuzzer tbgwaf_server_testctl
build/tactics_beta_fuzzer --out /tmp/beta --server build/tbgwaf_server_testctl \
    --seed 1000 --budget-seconds 300
# Re-run one repro (in-process, or networked if its header says beta-mode: net):
build/tactics_beta_fuzzer --out /tmp/beta --server build/tbgwaf_server_testctl \
    --recheck /tmp/beta/findings/<signature>/repro.yaml
```

`TBGWAF_BETA_INJECT=invariant` (or `crash`) plants a deliberate failure --
any committed round with a grenade throw planned -- to exercise shrinking,
filming, dedup and issue filing end to end (the workflow's `inject` input).
Unit tests: `build/tactics_beta_fuzzer_tests` (shrinker, signatures, step
YAML) and `python3 tests/scripts/test_beta_tester.py` (dedup, status, issue
actions).
