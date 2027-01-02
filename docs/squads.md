# Squads: per-figure guns

Each team fields three figures; the **Squad** screen lets a player pick each
figure's gun. Guns only for now; the data model is per figure
(`FigureLoadout`, `src/game/Squad.h`) so armor/grenades can be added there and
in the codec without touching the flow.

## Player menu (Splash -> **Squad**, online only)

Three green figures on a flat plane, standing still and facing the camera,
figure 1 on the left like its selector (rendered offscreen each frame like the
Builder thumbnails: `RenderSquadPreview` in `src/main.cpp`, layout and camera in
`src/ui/SquadPreview.h`).
One gun selector per figure over every gun (`kSelectableWeapons`); duplicates
allowed, no limits. Switching shows the new model on that figure at once.
Every change is **autosaved**: `net::SquadClient` sends `squad_put` with the
full squad over a short-lived socket (kept open after leaving the screen until
the last change is acknowledged). Identity is the same device token as
[persistence](persistence.md); no token, no server, no save.

Flow: `flow/app_flow.yaml` (`squad` state, `select_squad` event).

## Wire / storage

A squad is `[{"weapon":"assault_rifle"|"sniper_rifle"|"desert_eagle"}, x3]`
(`net/SquadCodec`; strict: exactly 3 figures, known weapons).

* `{"t":"squad_get","token"}` / `{"t":"squad_put","token","squad":[..]}` ->
  `{"t":"squad","squad":[..]}` (`"saved":true` on a put). Usable without a join.
* `start` carries `"squads":{"blue":[..],"red":[..]}`; `RemoteClient` arms the
  mirrored scene with it (a missing/bad entry keeps the default loadout).
* SQLite: table `squads` (token -> JSON) is what a token's next match uses;
  `game_squads` (game, team -> JSON) is what each stored match started with, so
  replay/resume rebuild the same figures even if the owner edits their squad
  later. Both tables are additive: **no schema bump**, existing DBs keep their
  games (a game from before squads has no rows and replays with the default
  loadout).

Figures of a team take the squad in scene order (the i-th unit of the team gets
`figures[i]`); the default squad is three assault rifles, which is what every
figure of a seed-generated match already carried, so goldens, local matches and
players who never open the menu are unchanged.

## Which squad a team gets (server, at match start)

| seat | squad |
| --- | --- |
| human with a token | their saved squad, else default |
| human without a token | default |
| Jev (Red vs a human, or both seats in Jev vs Jev) | `PickJevSquad(seed, team)` |

Jev's pick is a pure function of the match seed and team (same guns, repeats
allowed, default loadout if no gun were selectable), made during game setup
(`Lobby::MatchSquads`), never shown or editable in the UI. A rematch
(`new_match`) re-picks it from the new seed (`GameSession::SetJevSeats`).
Local (hot-seat) matches arm Blue with the squad once the Squad screen has
loaded it this session; Red keeps the default.

## Tests

`tests/camera_tests.cpp` (`TestSquadPreviewMatchesListOrder`: on-screen order
and facing of the preview); `tests/server_tests.cpp` (`TestSquad*`, `TestMatchUsesSavedSquads`,
`TestJevPicksItsSquad`, `TestSessionSquadsAndRematch`);
`tests/integration/squad_menu_autosave.yaml` (menu clicks: pick guns, reload,
play, restart). Jev rooms need the adapter, so Jev's pick is covered in the
server tests.
