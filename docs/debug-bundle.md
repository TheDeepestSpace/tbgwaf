# Debug bundles (online games)

**Download log** saves one JSON file describing an online game, at any time and
from any screen. It works whether or not anything went wrong. The player can
send that file over. It is not a crash log: it holds whatever the client has
at that moment, plus the server's record of the same game when the server can
be reached.

Where the button is:

* **In an online match:** bottom-right, always shown. When something went
  wrong it is highlighted with "Something went wrong? Download the log…". That
  covers the map going out of sync with the server ("Map out of sync with the
  server: destruction is not shown."), a refused action, and a lost or refused
  connection.
* **On the menus:** a **Download log** button bottom-right on every menu
  screen, when the page has a game server. With no game in play the bundle
  holds the client context only.
* **On My games:** a **Log** button on every card, finished games included.
  The request goes over the list's own socket.

The download never blocks and never fails. The client sends
`{"t":"debug_bundle"}` over whichever socket is open: the match's, or My
games'. It then waits up to `kDebugBundleTimeoutMs` (4 s) for the answer. If
the server refuses, the socket closes, the server is unreachable or the wait
times out, the file is saved with the client half only. `server_missing` then
says why.

Native builds write the file to `TBGWAF_REPRO_DIR` (else the working
directory). There is no server connection natively, so the bundle is client
only.

## Format (version 1)

The file is named `debug-<game id or "nogame">-<UTC stamp>.json` and holds one
JSON object:

```json
{
  "format": "tbgwaf-debug-bundle",
  "version": 1,
  "created": "2026-12-31T10:15:00Z",
  "client": { ... },
  "server": { ... } | null,
  "server_missing": "server did not answer within 4000 ms"
}
```

A reader must reject any other `format` or an unknown `version`
(`ParseDebugBundle`). `server_missing` is present only when `server` is
`null`. The values it can take:

* `not connected to the server`
* `no game selected (a menu)`
* `server refused: <why>`
* `server connection closed before it answered`
* `server did not answer within N ms`

Bundles are not compressed. Every list the client keeps is capped (below), so
a long match stays within a few MB.

### `client`

| field | meaning |
| --- | --- |
| `build`, `protocol`, `generator_version` | Client build (git short hash), wire protocol, `kMapGeneratorVersion`. |
| `context` | The host's state: `screen` (flow state), `in_match`, `round`; for a My games download, the card as `row` (`id`, `room`, `team`, `seed`, `map`, `ctf`, `finished`, `round`). |
| `match` | From the server's `start`: `game`, `room`, `team`, `seed`, `map`, `ctf`, `scene` (test-control rooms only), `server_protocol`, `resumed`, `finished`, `map_fingerprint` (of the map this client generated) and `started_ms`. A My games download with no match open fills it in from the card. |
| `status` | Right now: `status`, the status `text` the player sees, `room`, `game`, `team`, `round`, `world_out_of_sync`, `world_count`, `state_hash`, ready/away flags, `last_error`, Jev mode/error. |
| `messages` | Every frame in and out, oldest first: `ms` (since the client started), `dir` (`in` or `out`), `t` (message type), `bytes`, and `body` (the frame text). A body over 64 KB is kept as `body_truncated` (its first 2 KB). Past 6 MB of bodies in total, the oldest lose theirs (`body_dropped`). The server's `debug_bundle` answer itself is never kept. At most 4000 entries. |
| `world` | Every world change new to this mirror: `id`, `round`, `at`, `kind` (name), `target`, `applied`. A refused change also has `reason` and its `data`. |
| `rounds` | One per resolved round: `round` (the round after it), `state_hash` (`GameLogic::StateHash` of this client's *fogged* mirror), `world_count`. |
| `inputs` | The player's inputs to the local mirror, with the same op names as [repro logs](repro-log.md): `seq`, `ms`, `round`, `op` and its arguments. The mirror's own `update` / `import_state` / `import_plans` calls are skipped. |
| `log` | This match's client log lines (`INFO`, `WARN`, `ERROR`): refused actions, server errors, closed sockets, refused world changes. |
| `client_log` | The process-wide warning/error lines (`ClientLogLine`, last 500). |
| `dropped` | How many entries each cap pushed out. |

`reason` for a refused world change (`WorldRejectionReason`) is one of:

* an id gap ("this client has changes 0..N, got id M");
* a target the map does not have ("roof detail 1881 does not exist on this
  map (it has 1876)");
* a target already destroyed;
* "the geometry check refused it", when the target exists but its geometry
  differs from the server's.

Device tokens never appear. Every `"token"` value in a kept frame is replaced
by `<redacted>`. Neither half holds another player's token or any server
secret.

### `server`

The server's record, sent only to a **seat of that game**. A client can ask
in two ways:

* `{"t":"debug_bundle","req":N,"game":"<id>","token":"<device token>"}`
  works from any socket, joined or not. The token must hold a seat in the
  stored game. Any other token, an unknown id, or no token gets
  `{"t":"debug_bundle","req":N,"ok":false,"error":".."}` ("no such game" for
  both unknown and not-yours).
* `{"t":"debug_bundle","req":N}` with no id answers for the match the socket
  is seated in. This also covers unstored matches. A spectator is not a seat.

The answer is `{"t":"debug_bundle","req":N,"ok":true,"server":{...}}`:

| field | meaning |
| --- | --- |
| `build`, `protocol`, `generator_version`, `server_ms` | Server build and clock. |
| `seat` | The asker's team. |
| `view` | `own-team` until the game is over, then `full`. Mid-match, states are the seat's fogged view and only its own plans and squad are included: a bundle never shows what the player could not already see. |
| `game`, `room`, `seed`, `map`, `ctf`, `round_limit`, `status`, `winner`, `round`, `created_ms`, `updated_ms`, `vs` | The stored game row (or the live room, for an unstored match). |
| `live` | The match is resident in the server's memory. |
| `world`, `world_source` | The full world-change log (same encoding as the wire). It comes from the live session when resident, debug blasts included. Otherwise it comes from the stored rounds. |
| `map_fingerprint` | The map the server generated (live only). Compare it with `client.match.map_fingerprint`. |
| `current` | Live only: `round`, `state_checksum`, `ready` flags, `state`, `plans` (as visible). |
| `rounds`, `rounds_source` | Per resolved round: `round`, `state_hash` (the server's unfiltered state hash), `state`, `world_changes`, `plans` (`{"blue": {"plans":[..],"reactions":[..]}, ...}`). The source is the store for stored games, else the room's history. |
| `pending_plans` | Stored games: the commits of the round in progress. |
| `squads`, `squads_source` | Figures: `id`, `team`, `weapon`, `alive`, `grenades`, `pos` (live), or the last stored round's units. |
| `log` | The server's own log lines for this game: an in-memory ring of the last 5000 lines, filtered on the game id and `room <name>:`, since the game was created. |

## Replaying a bundle

```sh
build/tactics_debug_bundle_replay debug-g1a2b3c4d5e6f-20261231-101500.json
```

The tool works in four steps:

1. Rebuilds the client's map, exactly as `RemoteClient` does at `start`: the
   seed, map kind, CTF flag, or the test scene.
2. Applies the server's world log to it in order, through the same
   `AcceptWorldChange` the client ran. With no server half it uses the world
   changes in the client's kept `round` / `state` / `world` frames instead.
3. Reports how many changes applied and the first one refused, with its
   reason. It also shows what the client itself recorded as refused.
4. Flags any map fingerprint (client, server, rebuild) that disagrees.

Exit codes:

* 0: every change applied.
* 1: a change was refused, so the desync reproduces offline.
* 2: unreadable bundle.

Reading the result:

* **The server log applies cleanly here, but the client recorded a refusal.**
  The client's map was not the freshly generated one when the change arrived:
  for example, a game resumed after a redeploy, or a stale mirror.
* **The replay refuses the same change the client did.** It is a real
  generator or geometry desync between builds or platforms. Compare `build`
  and the fingerprints.

`ReplayDebugBundle` (net/DebugBundle.h) is the same check for tests.

## Tests

* `net_tests`: bundle round trip, request outcomes (answer, refusal, timeout,
  closed socket), the client log's caps and token redaction, and a replay
  that flags a seeded mismatch.
* `server_tests`:
  * `TestDebugBundleServerRecord`: seat-only access, the own-team fog, the
    record coming from the store once the match leaves memory, and no tokens
    in the answer.
  * `TestDebugBundleUnstoredAndFinished`: an unstored room, a spectator being
    refused, and the full view after game over.
  * `TestDebugBundleClientServer`: client and server in one process, with a
    refused world change reported in the bundle and by the replay.
* Integration scenarios (`tests/integration`):
  * `debug_bundle_mid_match`: both halves mid-match, from a My games row of a
    finished game, and another device being refused.
  * `debug_bundle_server_down`: a client-only bundle with the reason.
