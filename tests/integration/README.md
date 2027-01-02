# Integration scenarios

`tactics_integration_tests` (ctest `integration_tests`) runs every `*.yaml`
here against a real `tbgwaf_server_testctl` with a temporary SQLite database
on localhost. Build target: `tactics_integration_tests`; run one scenario with
`--only <name>`.

A scenario is `name`, `description`, optional `round_limit: N` (the server ends matches as a draw after N rounds, so a match can finish quickly) and `steps`; each step is a one-key map:

| step | meaning |
| --- | --- |
| `server: start\|stop\|restart\|crash` | `restart` = SIGTERM + start, `crash` = SIGKILL + start; the DB file survives |
| `app: [alice, bob]` | headless apps (menu flow + device token + last game, as in the browser) |
| `click: {app, button, row?}` | press a menu button by its label (`src/ui/MenuButtons.h`); on My games, `Resume`/`Replay`/`Delete` (confirmed) + `row` |
| `type_room_code: {app, from}` | type `from`'s room code into `app`'s Room box |
| `squad: {app, figure: 1..3, weapon}` | on the Squad screen: pick a gun (autosaved; waits for the server's ack). Filmed: the figure's dropdown opens and the cursor picks the gun |
| `round: {apps: [..], count?}` | plan every figure, commit, play the round out |
| `plan: app` / `commit: app` | plan (and commit) one app only |
| `reload: app` | the app is killed / the tab closed: socket dropped, back to the splash (token and last game stay) |
| `download_log: {app, row?, game_of?}` | "Download log" ([debug bundle](../../docs/debug-bundle.md)): presses the button the app shows (the match's Download log window, a menu's Download log, or My games `row`'s Log; the film moves the cursor to it and fails if the screen does not show it), or asks for another app's game (`game_of`, with this app's token). Starts the bundle through the app's own `net::StartDebugBundle`; waits at most the bundle timeout and fails if the file holds any app's device token |
| `snapshot: {app, name}` | remember the app's visible state |
| `screenshot: {app, name}` | the app's picture must match `tests/integration_goldens/<scenario>/<name>.png` (checked by `integration_visual_tests`; the headless suite ignores it) |
| `assert: {app, ...}` | `screen`, `status`, `round`, `self_ready`, `peer_ready`, `peer_away`, `game_over`, `has_reveal`, `error`, `games_total/active/finished`, `same_as` (a snapshot), `game_id_differs_from` (another app), `thumbnails_rendered` (My games cards drawn since the app loaded), `squad` (the Squad screen's guns), `blue_guns` / `red_guns` (what the match's figures carry); on the last downloaded bundle: `bundle_server` (has the server half), `bundle_server_missing` (why not, substring), `bundle_game` (is about that app's game), `bundle_rounds` (rounds recorded by each half), `bundle_replays` (`ReplayDebugBundle` applies every change) |

A `squad` step, and an `assert` / `screenshot` of an app on the Squad screen,
fail while the screen still shows "Loading..." (the filmed runner also checks
the drawn screen has its gun dropdowns).

Every Delete also checks that the card leaves the list before the server
answers and that no other card is redrawn; every Resume / Replay checks that
no other map is ever on screen.

## Filmed review page

`tactics_integration_visual` runs the same scenarios through the same runner
(`tests/net/IntegrationRunner.*`) and films every app as the browser client
draws it — menus through `ui::DrawMenu`, the match through the scene renderer
and HUD — one WebM per app, all on one clock. Clicks (menu buttons, figures,
ground points, HUD buttons) get a cursor marker; rounds play in real time.
Per scenario it writes `<out>/<stem>/{<app>.webm, timeline.json}` (steps with
their sidebar text and frame spans; per-frame 3D scene and GUI render time, cumulative
WebSocket bytes per app, RSS of the filming process and the server).
`scripts/generate_integration_review_page.py` builds the page; the PR preview
workflow publishes it at `pr-preview/pr-<N>/integration/`. With `--base`/`--head`
each scenario gets a new / changed / existing pill.

```sh
xvfb-run --auto-servernum --server-args='-screen 0 1280x1024x24' \
  build/tactics_integration_visual --server build/tbgwaf_server_testctl \
    --out site/integration/media --only restart_rejoin_same_state
python3 scripts/generate_integration_review_page.py --out site/integration
```

The sidebar text of each step comes from `DescribeStep` in
`IntegrationRunner.cpp`; a new step verb should get a phrase there.

## Screenshot goldens

`screenshot` steps pin the important screens (My games cards, the end state,
a resumed match). The `integration_visual_tests` ctest runs every scenario
through `tactics_integration_visual --strict --no-video` and diffs each
screenshot against its golden with a low tolerance (a pixel differs past a
per-channel delta of 6; the step fails past 0.02% differing pixels). The
server runs with `TBGWAF_RNG_SEED=1`, so map seeds and room codes (printed
on the My games cards) are the same every run. On failure the `.actual.png`
and `.diff.png` land under `build/integration_visual_out/<scenario>/screenshots/`
(uploaded as a CI artifact). When a change is intentional:

```sh
scripts/update_golden_baselines.sh   # also refreshes the other goldens
```

## Pass/fail: one rule, page and CI agree

A scenario passes iff its runner reports no failures (a failed step or
assert, a golden diff, a recording error). `tactics_integration_tests`
(`integration_tests` shards), `tactics_integration_visual --strict`
(`integration_visual_tests` in `build-and-test`, and the PR `integration_video`
jobs) exit 1 on any failure, and every one of those jobs is covered by
`ci-gate`. The review page shows `timeline.json`'s `passed` (written from that
same failure list) as is; a scenario with no timeline is "not filmed" (failed).
The page also writes `results.json`, is stamped with the head SHA it was built
for, and warns when the PR head has moved past it.

`integration_gate_selftest` runs the deliberately failing fixtures in
`tests/integration_selftest/` (bad assert, wrong golden under
`tests/integration_selftest_goldens/`) through both runners and the page
generator and fails unless all three agree; `tests/scripts/test_integration_gate.py`
pins the CI wiring (no ctest filter drops the golden suites).
