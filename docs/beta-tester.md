# Beta tester

Two levels share the `/beta/` page: a no-LLM fuzzer (L0) and an LLM agent (L1).

## Level 0: the game fuzzer

A scheduled fuzzer for game logic that uses no LLM and costs no tokens
(issue #458). `.github/workflows/beta-tester.yml` runs it on master every 2
days (and on `workflow_dispatch`), publishes the
[Beta tester page](https://thedeepestspace.github.io/tbgwaf/beta/) and files
one `beta-tester` issue per new finding.

### What it does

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

### Findings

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

### Running it locally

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

## Level 1: an LLM agent playing through the play API

Issue #459. Every three days the `beta-tester-l1` job
(`.the-intern/schedules.yaml`, prompt `.the-intern/prompts/beta-tester-l1.md`)
plays a few games. It doesn't look at pixels: it uses a structured, fog-filtered
state API and hunts exploits and rule edge cases. Its findings go to the
"L1 agent" section of <https://thedeepestspace.github.io/tbgwaf/beta/>, and
every distinct finding is filed as a GitHub issue (issue #552). The issues are
the record; there is no findings log in the repo.

```mermaid
flowchart LR
  A["agent (LLM)"] -->|"MCP tools / beta_call.py"| P["tactics_beta_play"]
  P -->|"control tap: load_scenario, dump_state"| S["tbgwaf_server_testctl"]
  P -->|"game port: Blue + Red RemoteClient mirrors"| S
  P --> O["in-process oracle (shadow GameLogic) + ReproRecorder"]
  P --> F[("beta-out/: games/, findings/, summary.json")]
  F --> R["beta_route.py (no LLM)"]
  A -->|"gh issue list: duplicate / skip / new"| D[("beta-out/decisions.json")]
  D --> R
  R -->|"every finding"| I["file_beta_issue.py: beta-tester-l1 issues (+ needs-triage), assigned to owner, signature dedup, max 10/run"]
  R --> T["beta page: each finding linked to its issue"]
```

### The tool: `tactics_beta_play`

`tests/beta/` holds the tool, built with the server (`-DTBGWAF_BUILD_SERVER=ON`,
the default). It starts its own `tbgwaf_server_testctl` and plays on it through
the same headless rig as `net_scenario_tests`: one `GameLogic` mirror plus a
`RemoteClient` per team. The agent controls both teams.

| tool | does |
|---|---|
| `new_game {seed?, map?}` | Fresh match. `urban` / `hilly` use the live spawn corners. `arena` is a small seeded yard with contact in a round or two. |
| `get_state {team}` | Compact view of what that team's client sees: own figures `{id, p, yaw, alive, gren, plan}`, visible enemies, hidden enemy ids, unplanned figures per team, budget. |
| `list_candidates {team, verbose?}` | `JevPlanner`'s pre-validated options per unplanned figure. |
| `act {candidate}` / `act {step}` | Plan through the actor's own client. `step` uses the scenario-YAML step shape (`move`, `shoot`, `throw`, `pass`, `peek`, `cancel`). The tool tries it first on a copy of the client and reports whether the client, the server or the oracle rejected it. |
| `act {raw \| raw_text, team}` | Sends a protocol message straight onto that team's socket, so the server's own validation is what gets probed. Out-of-turn actions, malformed JSON and budget overruns go here. |
| `commit_turn {fill?}` | Commits for both teams (optionally first fills unplanned figures with `pass` or the planner's choice) and plays the round out. |
| `get_events {limit?}` | New server notices and errors, simulation log lines (from the oracle) and findings. |
| `report_finding {kind, title, details?, rules_ref?}` | Judgement-call finding: `gameplay`, `rule`, `exploit` or `desync`. |
| `end_session` | Writes the last game and `summary.json`. |

Transports:
- MCP over stdio (default).
- `--listen SOCKET`: the same JSON-RPC on a Unix socket, driven by
  `scripts/beta/beta_call.py TOOL '{json}'`, which is how the scheduled job
  calls it from the shell.
- `--script calls.jsonl`: one `{"tool", "args"}` per line, for manual runs.

#### Automatic checks
- **Desync.** The tool keeps a shadow `GameLogic` in process that receives the
  same scripted inputs. After every round the server's unfiltered
  `dump_state` must match it (round, alive, positions within 0.3), and each
  client mirror must show exactly what the server's fog allows. A plan that
  one of client, server and oracle accepts and another rejects is a desync
  too. Accepted `raw` actions change server state outside the script, so the
  oracle checks are off for the rest of that game.
- **Crash / assert.** The server process died (signal or exit). The
  signature is built from the FATAL line and the top backtrace frames, with
  paths and addresses stripped.
- **Hang.** The server stopped answering a barrier for 10 s.

#### Artifacts (`--out`, default `beta-out/`)
- `games/g<N>/scenario.yaml`: the game as a normal scenario. It has the map
  spec, explicit units and per-figure reactions, the shot rolls, and every accepted step
  (rejections and raw messages appear as comments). It runs through
  `tactics_scenario_tests DIR`, `tactics_net_scenario_tests SERVER DIR` and
  `tactics_visual_tests --video FILE`.
- `games/g<N>/repro.jsonl`: the oracle's [ReproLog](repro-log.md), with
  scene id `beta:<map>:<seed>`. `tactics_beta_play --replay FILE` replays it
  and checks every state hash.
- `findings/f<N>/`: `finding.json` (kind, class, signature, details, game,
  round) plus the scenario and log up to the moment the finding was made.
- `summary.json`: games, rounds, tool calls, bytes and a token estimate for
  the tool traffic, and all findings.

Shots use a per-seed roll list (`shot_rolls`). The server, the oracle, the
YAML and the log all see the same rolls, so a game reproduces exactly.

#### Budget
`--max-calls`, `--max-rounds`, `--max-games` (and 30 rounds per game). Once a
limit is hit, every call except `end_session` is refused. The page shows the
call count, the tool-traffic token estimate and, if the agent passes it, its
own reported token usage for each run.

### Dedup by the agent

Before routing, the agent searches the filed issues (open and closed,
labels `beta-tester-l1` and `beta-tester`) for each finding, by signature and
by topic, and decides: **new** (the router files it), **duplicate** of an
open issue under another signature (it comments there only if the run adds
something, such as a new repro), or **nothing to do** (it matches an issue
closed as not useful: never refiled, never reopened). Duplicate / skip calls
go to `beta-out/decisions.json`:
`[{"signature": "exploit-…", "action": "duplicate" | "skip", "issue": 123}]`.

### Routing: `scripts/beta/beta_route.py`

This step is deterministic and costs no tokens.
- Copies artifacts to `gh-pages:beta/l1/<run>/<finding>/`. With
  `--visual-tests`, it also records a video of each finding it files.
- Files one issue per distinct finding of any kind via
  `scripts/beta/file_beta_issue.py`: labels `beta-tester-l1` and
  `beta-tester`, plus `needs-triage` for gameplay / rule / exploit; assigned
  to and mentioning the owner (`--owner`, default TheDeepestSpace). The body
  has the kind, the details (expected vs observed and the `rules_ref`), repro
  steps with the scenario YAML inlined and links to `scenario.yaml` /
  `repro.jsonl`, the video, the beta page entry and the signature.
- Backstop dedup: a signature already in the body of an open or closed
  `beta-tester-l1` / `beta-tester` issue is linked, not refiled; a closed
  one is never reopened. The agent's decisions link findings to the issue
  it picked.
- At most `--max-issues` (default 10) new issues per run. Extras stay on the
  page under **Not filed yet**; the next run files earlier runs' unfiled
  findings (from `beta/l1/runs.json`) before its own.
- Without `--file-issues` it is a dry run: nothing is created, and the
  report's `dry_run` list has the title, labels, assignee and body of each
  issue it would file.
- Rewrites only the part of `beta/index.html` between `<!-- beta-l1:begin -->`
  and `<!-- beta-l1:end -->`, and keeps the last 30 runs in
  `beta/l1/runs.json`.

Tests: `beta_play_tests` (ctest; covers the tool layer against a real
testctl server, including a full arena game, MCP framing, the budget,
YAML/ReproLog replay and crash routing on a killed server) and
`tests/scripts/test_beta_route.py` (filing, open/closed dedup, agent
decisions, issue cap and backlog, dry run and page merge, with a fake `gh`).
