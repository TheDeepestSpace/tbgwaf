# Beta tester L1: an LLM agent playing through the play API

Issue #459. Every three days the `beta-tester-l1` job
(`.the-intern/schedules.yaml`, prompt `.the-intern/prompts/beta-tester-l1.md`)
plays a few games. It doesn't look at pixels: it uses a structured, fog-filtered
state API and hunts exploits and rule edge cases. Its findings go to the
"L1 agent" section of <https://thedeepestspace.github.io/tbgwaf/beta/>.

```mermaid
flowchart LR
  A["agent (LLM)"] -->|"MCP tools / beta_call.py"| P["tactics_beta_play"]
  P -->|"control tap: load_scenario, dump_state"| S["tbgwaf_server_testctl"]
  P -->|"game port: Blue + Red RemoteClient mirrors"| S
  P --> O["in-process oracle (shadow GameLogic) + ReproRecorder"]
  P --> F[("beta-out/: games/, findings/, summary.json")]
  F --> R["beta_route.py (no LLM)"]
  R -->|"crash / assert / hang / desync"| I["file_beta_issue.py: beta-tester issues, signature dedup, max 3/run"]
  R -->|"gameplay / rule / exploit"| T["beta page: needs triage"]
  R --> L[".the-intern/beta-findings.md"]
```

## The tool: `tactics_beta_play`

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

### Automatic checks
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

### Artifacts (`--out`, default `beta-out/`)
- `games/g<N>/scenario.yaml`: the game as a normal scenario. It has the map
  spec, explicit units and playbooks, the shot rolls, and every accepted step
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

### Budget
`--max-calls`, `--max-rounds`, `--max-games` (and 30 rounds per game). Once a
limit is hit, every call except `end_session` is refused. The page shows the
call count, the tool-traffic token estimate and, if the agent passes it, its
own reported token usage for each run.

## Routing: `scripts/beta/beta_route.py`

This step is deterministic and costs no tokens.
- Dedups each finding by signature against `.the-intern/beta-findings.md`.
- Copies artifacts to `gh-pages:beta/l1/<run>/<finding>/`. With
  `--visual-tests`, it also records a video of each new finding's scenario.
- Crash-class findings go to `scripts/beta/file_beta_issue.py`. It adds the
  `beta-tester` label, links the page, the artifacts and the video, and
  returns an existing issue instead of filing a new one when the signature is
  already in an open or closed issue. At most 3 new issues are filed per run.
  Capped findings are not logged, so the next run files them. L0 (#458) is
  meant to share this filer.
- Triage-class findings are only listed under **Needs triage**.
- Rewrites only the part of `beta/index.html` between `<!-- beta-l1:begin -->`
  and `<!-- beta-l1:end -->`, and keeps the last 30 runs in
  `beta/l1/runs.json`.

Tests: `beta_play_tests` (ctest; covers the tool layer against a real
testctl server, including a full arena game, MCP framing, the budget,
YAML/ReproLog replay and crash routing on a killed server) and
`tests/scripts/test_beta_route.py` (routing, dedup, issue cap and page
merge, with a fake `gh`).
