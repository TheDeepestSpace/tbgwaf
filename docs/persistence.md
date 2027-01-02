# Game persistence, resume and "My games"

Two-player matches survive reconnects and server restarts. Finished matches
are kept forever and can be replayed.

## Identity

No accounts. Each browser makes an anonymous random **device token**
(`localStorage["tbgwaf.token"]`, 128 bits) and sends it on `join`. The token is
the only credential: a stored match is seated to the two tokens that started
it, and `my_games` returns only the games of the token it is asked with. A match is stored only if both players sent distinct tokens (token-less
clients stay in memory), or if the player sent a token in a Blue vs Jev match
(`mode:"player-v-ai"`); Jev vs Jev rooms are never stored.

## Store (`src/server/GameStore`, SQLite)

| table | content |
| --- | --- |
| `games` | id, room, seed, map, ctf, `finished`, winner, next round, timestamps |
| `players` | the two seats' tokens (`game_id`, `team`, `token`) |
| `orders` | each team's committed plans + playbook per round (written on commit) |
| `squads` | a token's saved squad (guns per figure), see [squads](squads.md) |
| `game_squads` | the two squads a match started with (replay/resume) |
| `turns` | the three round messages (Blue, Red, unfiltered) and the state hash per resolved round (written on resolve) |

Resolution is deterministic, so a game is rebuilt by re-simulating from the
seed and the stored orders; the state hash after every replayed round is
compared with the stored one and a mismatch refuses the restore. The stored
`turns` feed the post-game replay (`reveal`).

**No migrations.** The schema version is `PRAGMA user_version`
(`GameStore::kSchemaVersion`). If a database has another version it is deleted
and recreated: all stored games are dropped. Bump the version for any change
that would need a backfill.

## Blue vs Jev

Menu: New Game -> mode -> map -> **Play vs AI** (server needs `TBGWAF_JEV_ADAPTER_URL`). Stored
like a human match, with Jev's seat (Red) held by the reserved token `jev`
(`GameStore::kJevToken`; clients can't send it, tokens need 16+ chars), so no
schema change. Jev's orders are stored on its commit and replayed like any
other (`GameSession::ApplyBotPlan` applies them through the same orders path,
so live == replay). While the player is away Jev stops asking (no adapter
spend) and the room doesn't count against `TBGWAF_JEV_MAX_ROOMS`; on resume
Jev plans again. My games flags such rows with `"vs":"ai"`.

## Configuration

`TBGWAF_DB_PATH` or `--db FILE` selects the SQLite file; unset keeps
everything in memory. The server refuses to start if the path cannot be
opened. On start every unfinished game is restored (pending commits included);
players rejoin with their token.

## Resume protocol

See the "Stored matches" block in `src/net/Protocol.h`. A dropped player's
seat is held (opponent sees `opponent_away`); the round waits for them.
Rejoining sends the snapshot, the latest resolved turn, and the plans with the
player's own commit flag.

## Client

The Splash (online only) has **My games** (list: Resume for active, Replay for
finished, plus Delete with a confirm step). Delete (`delete_game`) blanks
only the caller's seat token, so the opponent keeps the game; once no device
holds a seat (or the other seat is Jev) the game's rows are erased, and a
room still in memory plays on unstored. The card is removed on confirm and
put back if the server refuses or never answers. Thumbnails are cached by game
id and state (`ui::ThumbnailCache`) and drawn at most one per frame. After
Resume / Replay a loading screen replaces the scene until the server's state is
applied (`RemoteClient::resumeLoading`). Flow:
`flow/app_flow.yaml` (`my_games` state); logic: `net::GamesClient`,
`RemoteClient::SetToken/SetResume`.

## Tests

* `tests/server_tests.cpp`: store, restart/resume, seat holding, my games, delete, finished replay.
* `tests/integration/*.yaml` run by `tactics_integration_tests` (ctest
  `integration_tests`): headless apps click the menu buttons against a real
  server with a temp DB: play, kill a client mid-turn, restart or SIGKILL the
  server, rejoin via My games -> Resume, commit survives, replay equals live, My games
  lists only own. See `tests/integration/README.md`. CI shards one scenario per
  job (`scripts/ci_matrix.py`).

## Rooms: lobby + one machine per match

One image, two roles, chosen per deployment by `TBGWAF_ROOM_LAUNCHER`:

| deployment | launcher | where matches run |
| --- | --- | --- |
| PR preview (`tbgwaf-server-pr-<N>`) | `inprocess` (default) | inside the one server, as before |
| PR preview with the `preview-room-machines` label | `machines` | `tbgwaf-rooms-pr-<N>`, cap 2 |
| master (`tbgwaf-server`, treated as prod) | `machines` | `tbgwaf-rooms`, cap 10 |

Game code does not know which one runs: in both cases a match is played by
the same `Lobby` / `GameSession` code; only where that code runs differs.

**Lobby** (`TBGWAF_MODE=lobby`, the public app): the only database writer.
With `machines` it keeps the room -> machine map (`RoomRouter`), the free-room
cap and the Jev-room cap, and answers My games, Delete, scenes, finished-game
replays and debug bundles itself. It never plays a match.

**Join flow** (`machines`):
1. The client sends its usual `join` to the lobby.
2. The lobby picks the room (the code for `create`, the stored game's room
   for a resume) and, if no machine runs it, creates one through the Fly
   Machines API (`http://_api.internal:4280`, 1 GB, iad, image = the lobby's
   own `FLY_IMAGE_REF`, env `TBGWAF_MODE=room`). For a resumed stored game it
   pushes the game's rows to the room (`POST /internal/load`).
3. It answers `{"t":"redirect","path":"/room?ticket=..."}`. The ticket is
   HMAC-signed with `TBGWAF_ROOM_SECRET`, names room + machine, and expires
   after 60 s (`RoomTicket`).
4. The page (`tbgwaf_ws_open` in `src/main.cpp`) reconnects to the same
   origin at that path and re-sends the join; the C++ client never sees the
   redirect. The lobby answers `/room?ticket=` with
   `fly-replay: app=<rooms app>;instance=<machine id>`, so Fly's proxy hands
   the WebSocket to that exact machine (no public IP per machine).
5. The room machine accepts the upgrade only with a valid, unexpired ticket
   for itself (HTTP 403 otherwise) and pins the join to the ticket's room.

**Writes:** a room has an in-memory `GameStore`; every write (`create`,
`orders`, `turn`, `forget`) is mirrored to the lobby
(`POST /internal/room-events`, `LobbyLink`, in order, retried with backoff)
and stored there exactly as before (`GameStore::ApplyWriteEvent`). Internal
endpoints require the `X-Tbgwaf-Secret` header.

**Lifecycle:** a room that has had no players and no match for 2 minutes
(`TBGWAF_ROOM_IDLE_MS`) flushes its writes, tells the lobby (`closed`) and
exits; its machine is destroyed (`auto_destroy`, and the lobby deletes it).
A held seat (player away) frees the match from memory as before, so an
abandoned match also ends its machine; resuming starts a new one.

**Crash / restart:** on every join the lobby checks the room's machine is
still `started` and healthy; if not, it destroys it, starts a new machine and
restores the match by replaying seed + stored orders (the existing restore
path, state hashes checked). Players reconnect through the lobby (My games ->
Resume). A lobby restart adopts running room machines from their metadata
(`tbgwaf_room`) and destroys stopped/failed ones; it sweeps again every minute.

**Cap:** `TBGWAF_ROOM_CAP` machines at once (Jev rooms count too; Jev rooms
are also capped by `TBGWAF_JEV_MAX_ROOMS`). Beyond it a join gets
`{"t":"error","code":"no_free_rooms","error":"no free rooms: ..."}` (the hook
for paid overflow rooms later). A failed machine start answers
`code:"room_start_failed"`.

**Configuration (lobby, machines):** `TBGWAF_ROOMS_APP`,
`TBGWAF_ROOMS_FLY_TOKEN` (a deploy token scoped to the rooms app only),
`TBGWAF_ROOM_SECRET`, `TBGWAF_ROOM_CAP`; optional `TBGWAF_ROOM_MEMORY_MB`
(1024), `TBGWAF_ROOM_REGION`, `TBGWAF_ROOM_IMAGE`, `TBGWAF_MACHINES_API`,
`TBGWAF_LOBBY_URL` (default `http://<app>.internal:8080`). The lobby hands a
room its settings (lobby URL, secret, Jev key) in the machine's env, so the
rooms app itself has no secrets. `server-deploy.yml` creates the rooms app,
the token and the secret once, and runs the lobby with
`min_machines_running = 1` (players talk to their room, so the proxy would
otherwise stop the lobby mid-match).

**Dashboard:** every machine of prod and the previews, with player counts and
logs: [dashboard.md](dashboard.md).

**Debugging a room machine:**
* `fly machines list -a tbgwaf-rooms` -- one machine per live room;
  `config.metadata.tbgwaf_room` is its room code.
* `fly logs -a tbgwaf-rooms -i <machine id>` -- the room's log (`room mode: room
  ...`, ticket refusals, `cannot reach the lobby`). The lobby logs
  `rooms: ...` lines (machine created / destroyed / adopted / gone).
* `fly ssh console -a tbgwaf-rooms -s` to get a shell on one.
* A stuck machine can simply be destroyed (`fly machine destroy <id> -a
  tbgwaf-rooms --force`): it holds no data; the next join restores its match.
* Switching a preview to machines: add the `preview-room-machines` label
  (the deploy re-runs); removing it goes back to `inprocess`.

**Tests:** `tests/room_tests.cpp` (ctest `room_tests`): tickets, store
mirroring, one match through each launcher, and, against a fake Machines API
whose machines are real room servers on 127.0.0.N: redirect + ticket checks,
fly-replay header, crash -> restore on a new machine, start failure, cap
reached, idle rooms shutting down.

## Fly.io

`server/fly.toml` mounts the volume `tbgwaf_data` at `/data` and sets
`TBGWAF_DB_PATH=/data/tbgwaf.db`; `server-deploy.yml` creates the volume if
no usable one exists (right name, primary region, state `created`) and deploys
with `--ha=false`. Fly attaches a volume only when it creates a machine, so
the workflow also destroys machines that have no mounts (left over from before
persistence existed) and lets the deploy recreate one with the volume attached;
machines that mount a volume are never destroyed.

**Single-machine constraint:** a Fly volume attaches to one machine and SQLite
needs a single writer, so never run more than one lobby machine (no `fly scale
count`, no HA). Scale-to-zero is fine for an `inprocess` server: the volume
persists, and active games are restored on the next start. Room machines
(above) have no volume and no database. Machines are 1 GB (a resident match
needs ~525 MB).

**Backup:** Fly takes daily volume snapshots, kept `snapshot_retention = 14`
days (`fly volumes snapshots list <volume-id>`; restore by creating a volume
`--snapshot-id`). Take one before risky changes with `fly volumes snapshots
create <volume-id>`. Litestream (continuous replication to object storage) is
the upgrade path if daily granularity is not enough.
