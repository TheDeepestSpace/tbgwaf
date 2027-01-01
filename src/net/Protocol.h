#pragma once

#include <optional>
#include <utility>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "game/Types.h"
#include "game/WorldChange.h"
#include "game/Unit.h"
#include "net/Json.h"

namespace tactics {
class GameLogic;
}  // namespace tactics

// Wire protocol between the authoritative server and its clients (JSON text
// frames over WebSocket). Clients send *discrete, validated actions*; the
// server answers with rule state only -- never animation-interpolation
// fields -- and, after a round, a fog-filtered timeline each client plays
// back locally.
//
// Client -> server (all may carry "seq", echoed in the "ack"):
//   {"t":"join","room":"<name>","intent":"create"|"join"}   first message; both optional.
//                                                  create (no room): server picks an unused code;
//                                                  create: fails if the room exists; join: fails
//                                                  if it does not
//   {"t":"join","room":"<name>","spectate":true}   watch an existing room read-only: gets
//                                                  unfiltered state, both teams' plans and
//                                                  unfiltered rounds; any other message is an error
//   {"t":"join",...,"mode":"player-v-ai"|"ai-v-ai"[,"map":"urban"|"urban-x4"|"hills"|"oil-rig"][,"seed":N][,"ctf":true]}   optional map/seed for the new Jev room; start echoes "map" and "ctf"
//   {"t":"join","room":"<name>","mode":"player-v-ai"}   Blue vs Jev: the server seats Jev as Red; with a
//                                                  "token" the match is stored and resumable like a human one
//   {"t":"join","room":"<name>","spectate":true,"mode":"ai-v-ai"}   Jev vs Jev: opens a room of two
//                                                  server-side Jevs (starts paused) and watches it
//                                                  (needs TBGWAF_JEV_ADAPTER_URL on the server)
//   {"t":"place_bomb","pos":[x,y,z],"radius":r[,"impulse":k]} / {"t":"detonate_bomb"[,"at":s]}   debug bomb (#350), any seated player; same as the control tap, own room
//   {"t":"grenade_blast","radius":r,"impulse":k}                debug: blast radius / debris impulse of thrown grenades (they now destroy buildings)
//   {"t":"debug_grenade","pos":[x,y,z],"dir":[x,y,z]}            debug: queue a grenade (any range, explodes on first contact) launched at the next commit
//   {"t":"bot_control","run":bool,"retry":bool,"fallback":bool}   Jev rooms only, any member:
//                                                  run=false/true pauses/starts Jev vs Jev; retry
//                                                  re-asks after an error; fallback=true switches to
//                                                  the explicit deterministic (non-Jev) planner
//   Traversal links are derived on the server. During a crossing, frame
//   rows append kind and phase (then vx,vy,vz, the momentum, once the figure
//   is killed in mid-crossing). State includes "traversal": [kind,phase]
//   with [from,to,sill] appended only for the owner and spectators, and
//   "fall": [vx,vy,vz] for such a casualty.
//   Stored matches (server started with a DB, see docs/persistence.md). "token" is the device's anonymous
//   16-64 char [A-Za-z0-9_-] id; a two-player match whose players both joined with distinct tokens is stored:
//   {"t":"join","room":"<name>","token":"<token>"}   as above, plus the token; start then carries "game":"<id>"
//   {"t":"join","game":"<id>","token":"<token>"}     resume: reseats that token in its stored match (also
//                                                  {"room":..,"token":..} for a room that holds one). Active
//                                                  game: start (+"resumed":true), state, the latest resolved
//                                                  round, plans (own commit flag in "ready"), peer. Finished
//                                                  game: start (+"finished":true), plans, state, reveal
//   {"t":"my_games","token":"<token>"}              -> {"t":"games","games":[{"id","status":"active"|"finished",
//                                                  "team","round","winner"?,"room","seed","map"?,"ctf"?,
//                                                  "units","world" (last committed state, for thumbnails),"created","updated"}]}  own games only,
//                                                  newest first; usable without a join
//   {"t":"delete_game","game":"<id>","token":"<token>"}  -> the refreshed {"t":"games",...} list. Drops the
//                                                  token's seat only (the opponent keeps the game); the
//                                                  game is erased once no device holds a seat. Usable
//                                                  without a join; not one's own game: {"t":"error"}
//   A dropped player's seat is held: the opponent gets {"t":"opponent_away"}, then {"t":"opponent_back"}.
//   {"t":"move","unit":3,"waypoints":[[x,y,z],...],"facing":yaw,"pitch":p}   pitch: up/down look at an
//                                                  attack destination (issue #370), optional
//   {"t":"shoot","unit":3,"target":4}
//   {"t":"pass","unit":3}
//   {"t":"move"|"shoot"|"peek"|"throw",...,"then":[{"t":"shoot","target":4},{"t":"peek","side":"left"}]}
//                                                     multi-action turn (issue #399): the listed actions
//                                                     follow in order inside the 5 s budget; a chain that
//                                                     cannot fit (an action starting at/after 5 s, a move
//                                                     past the remaining range) is rejected whole
//   {"t":"throw","unit":3,"aim":[x,y,z][,"fuse":1.2]} grenade at that point (one past kThrowRange is
//                                                     clamped to the farthest reachable point that way);
//                                                     optional airburst fuse in seconds (issue #513);
//                                                     nacked if the unit has no grenades
//   {"t":"peek","unit":3,"side":"left"|"right"|"over"} tactical peek (issue #291); left/right only valid on a
//                                                     tactical cover tile with that corner open, over
//                                                     on a low-cover (crouch) tile
//   {"t":"cancel","unit":3}                           drop that unit's plan
//   {"t":"focus","unit":3}                            validated no-op (camera is client-side)
//   {"t":"reaction","unit":3,"reactions":[s,r,c]}    that figure's standing reactions (issue #492):
//                                                     shoot on sight, return fire, take cover (bools)
//   {"t":"commit"}             this team is ready; the round runs once both are.
//                              Commit locks the team's plans: further plan
//                              actions (all but focus) are nacked until the round runs
//   {"t":"new_match"}          only after game over
//   Builder scene storage (any connection, before or without a join; see
//   server/SceneStore.h). Scenes are the Builder's serialized JSON text:
//   {"t":"scenes_list"}                         -> {"t":"scenes","scenes":[{"id":"..","scene":"<json>"}]}
//   {"t":"scene_put","id":"..","scene":"<json>"} -> {"t":"scene_saved","id":".."} (create or replace)
//   {"t":"scene_delete","id":".."}              -> {"t":"scene_deleted","id":".."} (also if absent)
//                              failures answer {"t":"error","error":".."}
//   {"t":"debug_bundle","req":N[,"game":"<id>","token":"<token>"]}   debug bundle (issue #532, docs/debug-bundle.md):
//                                 the server's record of a game, for a seat of it only (stored game id + that
//                                 seat's token, from any socket; or no id: the match this socket is seated in)
//                                 -> {"t":"debug_bundle","req":N,"ok":true,"server":{...}} | {..,"ok":false,"error":".."}
//   {"t":"mem_watch","on":bool}   debug memory graph: handled by the transport (server/Server.cpp),
//                                 never the lobby, so it is valid at any time (spectators too)
//                                 and is not acked
//
// Server -> client:
//   {"t":"waiting","room":"<name>"}
//   {"t":"start","team":"blue"|"red"|"spectator","seed":N,"protocol":2[,"scene":<spec>]}   scene only in
//                                                  test-control rooms (net/SceneSpec.h)
//   {"t":"ack","seq":N,"ok":true|false,"error":"..."}
//   {"t":"plans","round":N,"ready":bool,"plans":[<action>...],"reactions":[[id,s,r,c]...]}   own team only;
//                                                  "reactions" lists every own figure (see "reaction")
//   {"t":"peer","ready":bool}
//   {"t":"round","round":N,"duration":s,"frames":[...],"shots":[...],"explosions":[...],
//    "world":[<change>...],"state":{...}}
//                                                  "world": world changes not yet sent (ordered; each
//                                                  carries "at", seconds into this round, when it takes
//                                                  effect during playback)
//                                                  each frame: {"t":s,"u":[[id,x,y,z,yaw,alive,moving],...]
//                                                  [,"g":[[thrower,x,y,z],...]]} -- "g" lists in-flight
//                                                  grenades; an enemy grenade appears only while inside
//                                                  the receiving team's FOV (spectators get all of them)
//                                                  "explosions" (unfiltered): each
//                                                  {"t":s,"pos":[x,y,z],"radius":r,"seed":N,"team":...}
//   {"t":"state","round":N,"over":bool,"winner":"blue"|"red"|"none"|null,"units":[...],"world":[...]}
//                                                  "world": the FULL change log since match start (join,
//                                                  reconnect, spectator); applying it to the seeded map
//                                                  reproduces the server's geometry
//   {"t":"world","world":[<change>...]}   debug/out-of-round world changes, sent as they happen
//   <change> = {"id":N,"round":N,"at":s,"kind":K,"data":"<WriteWorldChange text>"}  (see game/WorldChange.h;
//                                                  ids are gapless from 0, re-applying a known id is a no-op)
//   {"t":"bots","mode":..,"running":bool,"thinking":["red"],"error":"..","fallback":bool}
//                                                  Jev rooms: status after every change
//   {"t":"mem","rss_kb":N,"uptime_s":s}   once a second to connections with mem_watch on:
//                                                  the server process's resident set size
//   {"t":"opponent_left"}   {"t":"error","error":"..."}
namespace tactics::net {

// 2: world-change log ("world") in round/state. 3: WallHole really cuts the
// wall geometry and the FloorHole kind exists (issue #350), so a peer on 2
// would compute different geometry from the same log. 4: WallHole carries a
// fracture outline cutting profiled pieces, the MassingCut and Debris kinds
// exist, and obstacles serialize a wall-plane profile -- a peer on 3 would
// reject the new kinds and compute different geometry. 5: FloorHole and
// MassingCut may carry fracture-cell pieces and debris flights serialize a
// rest yaw and a solid flag (only solid chunks become obstacles). 6: the
// OpeningRemoved kind exists, ObstacleReplaced detaches the target's facade
// openings instead of killing them, FloorHole / MassingCut cell pieces may cut
// sloped patches / sloped-top details, and a change may carry up to 256
// pieces -- a peer on 5 would reject or mis-apply those. 7: debris is a rigid-body
// simulation: a Debris change's pieces are the chunks at launch, its flights are
// sampled pose tracks (not ballistic parameters), and rubble obstacles serialize
// their tilted body -- a peer on 6 would parse none of it. 8: a peek is an
// in-place lean (PR #371), so round frame rows carry the peek beat
// (peekElapsed/peekYaw/peekLean/peekLegYaw) -- a peer on 7 would draw the
// peeker standing idle and its sighting memory would miss the exposure.
// 9: structural collapse (issue #351): the ZiplineRemoved and LitterRemoved
// kinds exist and a change's `at` may be stamped later than the change that
// planned it (chain reactions land when the toppling chunk does) -- a peer on
// 8 would reject the new kinds and desync its geometry.
// 10: round frame rows carry the knockdown axis (x, z; length 1 + blast push) so a
// client throws a blast victim away from the blast -- a peer on 9 would tip it along its
// facing at bullet strength.
// 11: per-figure reactions (issue #492) replace the squad playbook: the
// "reaction" action names a unit and carries three toggles, and "plans"
// carries "reactions" instead of "playbook" -- a peer on 10 would nack every
// toggle and never learn its figures' settings.
constexpr int kProtocolVersion = 11;
constexpr size_t kMaxMessageBytes = 16 * 1024;
constexpr size_t kMaxWaypoints = 32;
constexpr size_t kMaxChainActions = 8;  // Follow-ups in one "then" list (issue #399).

enum class ActionKind { Move, Shoot, Pass, Throw, Peek, Cancel, Focus, Reaction, Commit, NewMatch };

struct Action {
  ActionKind kind = ActionKind::Pass;
  int unit = -1;
  int target = -1;
  // Shoot only: a free-aim shot (issue #129) carries aimPoint instead of a
  // target; shots is the burst size (issue #138).
  // Throw: aimPoint is the required landing point.
  std::optional<glm::vec3> aimPoint;
  // Throw only (issue #513): airburst fuse, seconds from release to blast
  // (absent = the full fuse). Normalized by the game (NormalizeThrowFuse).
  std::optional<float> fuse;
  int shots = 1;
  // Peek only (issue #291): the open corner side to step around,
  // 0 = left / 1 = right of the figure facing its cover wall.
  int side = 0;
  std::vector<glm::vec3> waypoints;
  std::optional<float> facing;
  // Move only: up/down look at an attack-position destination (issue #370).
  std::optional<float> pitch;
  tactics::Reactions reactions;  // Reaction only.
  int seq = 0;
  // Multi-action turns (issue #399), Move/Shoot/Peek/Throw: further actions
  // of the same unit's turn, played after this one in order (each a
  // move/shoot/peek/throw; no nesting, no unit of their own). The whole chain is
  // validated atomically against the 5 s budget.
  std::vector<Action> then;
};

// Parses and structurally validates a client action (types, ranges, sizes
// -- not game rules). On failure returns false with *error set.
bool ParseAction(const Json& message, Action* out, std::string* error);
Json EncodeAction(const Action& action);

const char* TeamName(tactics::Team team);
std::optional<tactics::Team> ParseTeamName(const std::string& name);
const char* PlanName(tactics::PlannedActionType type);
std::optional<tactics::PlannedActionType> ParsePlanName(const std::string& name);

// [shootOnSight, returnFire, takeCover] bools.
Json EncodeReactions(const tactics::Reactions& reactions);
bool DecodeReactions(const Json& j, tactics::Reactions* out);
// Every figure of `team` as [[id, s, r, c], ...] (the "plans" message), and
// back onto `game` (entries for figures not on `team` are ignored).
Json EncodeTeamReactions(const tactics::GameLogic& game, tactics::Team team);
bool DecodeTeamReactions(const Json& j, std::vector<std::pair<int, tactics::Reactions>>* out);

// World-change log entries (game/WorldChange.h). The payload is the exact
// snapshot text so floats round-trip bit-for-bit (the checksum covers them).
Json EncodeWorldChange(const tactics::WorldChange& change);
bool DecodeWorldChange(const Json& j, tactics::WorldChange* out);

Json EncodeVec3(const glm::vec3& v);
bool DecodeVec3(const Json& j, glm::vec3* out);

}  // namespace tactics::net
