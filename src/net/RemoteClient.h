#pragma once

#include <deque>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <glm/glm.hpp>

#include "game/GameLogic.h"
#include "game/TurnTimeline.h"
#include "net/DebugBundle.h"
#include "net/GamesClient.h"
#include "net/Json.h"
#include "net/Protocol.h"

namespace tactics::net {

// Client-side protocol logic for server-authoritative play, kept free of any
// socket / emscripten / SDL code so it is testable natively. The embedding
// layer (src/main.cpp in the WASM build) shuttles text frames between a
// WebSocket and OnMessage()/TakeOutgoing().
//
// The local GameLogic is a presentation mirror: the click/choose flow plans
// into it as usual (so previews, overlays and HUD work unchanged), SyncPlans()
// turns plan changes into discrete actions for the server, and the server's
// replies are applied back -- rule state directly, and a round's fog-filtered
// timeline as locally-synthesized playback (walk cycles, shot beats and falls
// are derived here; none of that crosses the wire). Enemy figures the team
// cannot currently see are parked far off-map, never reconstructed.
class RemoteClient {
 public:
  enum class Status { Connecting, Waiting, Playing, OpponentLeft, Disconnected, Rejected };

  // `intent` is "create", "join" or empty (see Lobby::Join). With "create" and
  // no room, the server picks the code (room_code() once waiting).
  // `spectate` attaches read-only to an existing room: every figure and both
  // teams' plans are mirrored, and nothing is ever sent but the join (and
  // the transport-level mem_watch, see SetMemoryWatch).
  RemoteClient(tactics::GameLogic* game, std::string room, std::string intent = "",
               bool spectate = false);
  // Detaches the debug log's input recorder from the game (if still attached).
  ~RemoteClient();
  RemoteClient(const RemoteClient&) = delete;
  RemoteClient& operator=(const RemoteClient&) = delete;

  // Ask the server to seat Jev: "player-v-ai" (we play Blue against Jev's Red)
  // or, with `spectate`, "ai-v-ai" (watch two Jevs). Empty = a normal match.
  // Call before OnOpen().
  void SetBotMode(std::string mode) { botMode_ = std::move(mode); }
  // Splash map ("urban"|"urban-x4"|"hills"|"oil-rig") and seed for the Jev room the
  // server opens; unset = the server's default random city.
  void SetMatchSetup(std::string mapKind, std::optional<uint32_t> seed, bool ctf = false) {
    ctf_ = ctf;
    mapKind_ = std::move(mapKind);
    mapSeed_ = seed;
  }

  // Anonymous per-device token: sent on join so a two-player match is stored
  // (and listed under "My games") for this device. Call before OnOpen().
  void SetToken(std::string token) { token_ = std::move(token); }
  // Resume the stored match `gameId` (needs SetToken) instead of joining a
  // room; a finished game comes back as its final state plus the full reveal.
  void SetResume(std::string gameId) { resumeGame_ = std::move(gameId); }

  // Transport events.
  void OnOpen();
  void OnMessage(const std::string& text);
  void OnClose();

  // Frames to send, in order (drains the queue).
  std::vector<std::string> TakeOutgoing();

  // Call every frame: advances round playback by `dt` and, while planning,
  // queues actions for any of our plans that differ from what the server has.
  void Update(float dt);

  void RequestCommit();
  void RequestNewMatch();

  Status status() const { return status_; }
  bool spectating() const { return spectate_; }
  std::optional<tactics::Team> team() const { return team_; }
  bool playingBack() const { return playback_.has_value(); }
  // After game over the server sends every round's unfogged timeline (#284).
  bool hasReveal() const { return reveal_.has_value(); }
  struct RevealedHistory {
    std::vector<tactics::TurnTimeline::HistoryFrame> frames;
    std::vector<tactics::TurnTimeline::Tick> ticks;
  };
  // Consumes the reveal and rebuilds the match as full-information timeline
  // frames, starting from `start` (the all-alive initial snapshot). A
  // resumed finished match ignores `start` -- the client never saw that
  // match live, so its timeline begins at the final state -- and starts from
  // the opening state rebuilt at "start" instead. Empty if there is no
  // usable reveal.
  std::optional<RevealedHistory> TakeRevealedHistory(const GameSnapshot& start);
  bool selfReady() const { return selfReady_; }
  bool peerReady() const { return peerReady_; }
  // True from the moment RequestCommit() queues the commit until the server
  // either refuses it or runs the round: the plans are locked in, so planning
  // input (and the Commit button) must be disabled.
  bool CommitLocked() const { return commitPending_ || selfReady_; }
  const std::string& lastError() const { return lastError_; }
  const std::string& room_code() const { return room_; }
  // The stored match this client plays (from the server's "start"); empty if
  // the match is not persisted.
  const std::string& game_id() const { return gameId_; }
  // The server's state for the current match has been applied: until then the
  // local game holds some other (or a not yet restored) map.
  bool synced() const { return synced_; }
  // Resume / Replay still waiting for that state: the host must not draw the scene.
  bool resumeLoading() const { return !resumeGame_.empty() && !synced_; }
  // The resumed game had already finished (only the reveal is available).
  bool gameFinished() const { return gameFinished_; }
  // The opponent's connection dropped; their seat is held until they resume.
  bool peerAway() const { return peerAway_; }
  // True once after a (new) match started so the host can re-frame cameras.
  bool ConsumeMatchStarted() {
    const bool v = matchStarted_;
    matchStarted_ = false;
    return v;
  }
  std::string StatusText() const;
  // Debug bomb (issue #350): asks the server to place/move or detonate it.
  // `at` >= 0 arms it for that time in the next round instead.
  void SendPlaceBomb(const glm::vec3& pos, float radius, float impulse = 1.0f);
  void SendDetonateBomb(float at = -1.0f);
  // Debug menu: queue a grenade from `pos` along `dir`; launches at the next commit.
  void SendDebugGrenade(const glm::vec3& pos, const glm::vec3& dir);
  // Debug menu: tunes thrown grenades' blast radius and debris impulse.
  void SendGrenadeBlast(float radius, float impulse);

  // Debug memory graph: asks the server for (or stops) its once-a-second RSS
  // samples. Safe before OnOpen() (sent with the join) and while spectating.
  void SetMemoryWatch(bool on);
  struct MemorySample {
    float uptimeS = 0.0f;  // Server uptime when sampled.
    float rssMib = 0.0f;
  };
  // Oldest first; the last kMaxMemorySamples received.
  const std::deque<MemorySample>& serverMemory() const { return serverMemory_; }
  static constexpr size_t kMaxMemorySamples = 600;  // 10 minutes at 1 Hz.

  // The server sent a world change this mirror could not apply: its map is
  // not the server's, and no later change is shown.
  bool worldOutOfSync() const { return worldOutOfSync_; }

  // Debug bundle (issue #532): this client's half -- the match, its status,
  // every frame in and out, the world changes applied and refused, a
  // checksum per round, the player's inputs and the client log lines. Valid
  // at any moment, whatever the status.
  Json DebugJson() const;
  ClientDebugLog& debugLog() { return debug_; }
  const std::string& token() const { return token_; }

 private:
  struct Sample {
    int id = -1;
    glm::vec3 pos{0.0f};
    float yaw = 0.0f;
    bool alive = true;
    bool moving = false;
    TraversalState traversal;
    glm::vec3 momentum{0.0f};  // Of a figure killed mid-crossing.
    // Cover pose (issue #292), server-derived: the client can't judge the
    // take-the-pose rules itself (it never simulates the round), so the
    // frames carry the pose like alive/moving.
    uint8_t coverKind = 0;
    float coverBlend = 0.0f;
    float coverYaw = 0.0f;
    glm::vec3 knockdownAxis{0.0f};  // Server's knockdown axis; zero = unknown (use facing).
    float facingPitch = 0.0f;  // Attack-position up/down look (issue #370).
    // Peek beat (issue #291, reworked in PR #371): an in-place lean, so the
    // figure's exposure (Unit::PeekLeanOffset) and drawn twist/lean come
    // from these, not from the position.
    float peekElapsed = -1.0f;
    float peekYaw = 0.0f;
    float peekLean = 0.0f;
    float peekLegYaw = 0.0f;
    float peekWallYaw = 0.0f;
  };
  struct Frame {
    float t = 0.0f;
    std::vector<Sample> units;
    // In-flight grenades visible to us at this frame (issue #349), already
    // fog-filtered by the server.
    std::vector<GameSnapshot::Grenade> grenades;
  };
  struct Shot {
    float t = 0.0f;
    int unit = -1;
    float yaw = 0.0f;
  };
  struct TracerEvent {
    float t = 0.0f;
    Team team = Team::Blue;
    glm::vec3 from{0.0f}, to{0.0f};
  };
  struct Playback {
    std::vector<Frame> frames;
    std::vector<Shot> shots;
    std::vector<TracerEvent> tracers;
    std::vector<tactics::Explosion> explosions;  // Stamped `at` seconds into the round.
    float clock = 0.0f;
    float duration = 0.0f;
    Json finalState;
    std::vector<tactics::WorldChange> world;  // Ordered; applied as the clock passes `at`.
    size_t worldApplied = 0;
    // Throwers whose grenade was already in flight when the round began
    // (carried over from last round, issue #513): not a fresh throw beat.
    std::vector<int> carriedThrowers;
  };

  void Queue(const Json& message) {
    outgoing_.push_back(message.Dump());
    debug_.NoteMessage(true, outgoing_.back());
  }
  // Applies one change from the server, recording it in the debug log.
  bool AcceptChange(const tactics::WorldChange& change, bool decoded, const Json* raw);
  // Assigns the next seq, queues the action, and returns that seq.
  int QueueAction(Action action);
  void HandleStart(const Json& m);
  void HandlePlans(const Json& m);
  void HandleRound(const Json& m);
  void HandleReveal(const Json& m);
  Playback ParseRound(const Json& m) const;
  // Writes the pose of `pb` at pb.clock into `snap` (units, shots, tracers).
  void PosePlayback(GameSnapshot* snap, const Playback& pb, float dt);
  void ApplyPlans(const Json& m);
  // `roundEnded`: `state` is where a round just finished, so the mirror's
  // plans are advanced past it as the simulation's were (issue #470).
  void ApplyState(const Json& state, bool roundEnded = false);
  // Applies every change of `list` (JSON) the local log does not have yet.
  void ApplyWorldList(const Json& list);
  void NoteWorldRejected(int id, const std::string& reason);
  void ApplyWorldUpTo(Playback* pb, float clock);
  void AdvancePlayback(float dt);
  void SyncPlans();
  void NormalizeEnemyPlans();

  tactics::GameLogic* game_;
  std::string room_;
  std::string intent_;
  std::string botMode_;
  std::string token_;
  std::string resumeGame_;
  std::string gameId_;
  bool gameFinished_ = false;
  bool synced_ = false;
  // A finished match's opening state, captured at "start" (before the final
  // "state" overwrites it): the replay's Start tick (TakeRevealedHistory).
  std::optional<tactics::GameSnapshot> finishedStart_;
  bool peerAway_ = false;
  std::string mapKind_;
  std::optional<uint32_t> mapSeed_;
  bool ctf_ = false;
  bool spectate_ = false;
  Status status_ = Status::Connecting;
  std::optional<tactics::Team> team_;
  std::vector<std::string> outgoing_;
  std::optional<Playback> playback_;
  std::optional<Json> reveal_;
  std::optional<Json> pendingPlans_;  // Arrived mid-playback; applied once it ends.
  std::map<int, std::string> syncedPlan_;   // Unit id -> last plan signature the server has.
  std::optional<tactics::SquadPlaybook> syncedPlaybook_;
  bool selfReady_ = false;
  bool peerReady_ = false;
  bool matchStarted_ = false;
  int nextSeq_ = 1;
  // In-flight window: a "plans" echo received while lastAckedSeq_ <
  // lastSentSeq_ describes a server state older than the local mirror (our
  // actions it hasn't processed yet), so it is held, not applied.
  int lastSentSeq_ = 0;
  int lastAckedSeq_ = 0;
  // Commit lock: set when RequestCommit() queues the commit, cleared when the
  // server refuses it (nack of commitSeq_), when a round runs, or on restart.
  bool commitPending_ = false;
  bool worldOutOfSync_ = false;  // A world change was refused (see NoteWorldRejected).
  int commitSeq_ = 0;
  std::string lastError_;
  std::string botError_;  // Server-reported Jev failure (human-v-Jev).

  bool memWatch_ = false;
  bool socketOpen_ = false;
  std::deque<MemorySample> serverMemory_;
  ClientDebugLog debug_;
  tactics::InputRecorder* previousRecorder_ = nullptr;
};

// Where unseen enemies are parked in the local mirror (beyond any shot range).
constexpr float kHiddenCoord = 10000.0f;

// The client half of a debug bundle (net/DebugBundle.h): `remote`'s
// recording when there is a match client (may be null: a menu), the host's
// `context` (screen, the My games row, ...) and the build / client log.
// Without a match client, a `context` "row" (a My games entry: id, seed,
// map, ctf, team) stands in for the match so the bundle still replays.
Json DebugClientHalf(const RemoteClient* remote, Json context);

// A "Download log" press (issue #532): the one start path shared by the app
// (src/main.cpp) and the integration runner, so a filmed press takes the
// app's own route. What the host knows at the press:
struct DebugBundlePress {
  int screen = 0;           // tbgwaf_flow::State, as an int.
  bool inMatch = false;     // On the gameplay screen.
  bool onlineMenu = false;  // A game server is configured.
  int round = 0;            // The page's game round.
  // The match in progress (server mode), or null. Ignored for a row press.
  const RemoteClient* match = nullptr;
  // A My games card's "Log": that stored game, over the list's socket.
  const GamesClient::Entry* row = nullptr;
  bool matchSocket = false;  // The match's WebSocket exists (the web build).
  bool gamesSocket = false;  // My games' socket is open and the list loaded.
  // Non-empty: there is no server connection at all (the native app), why.
  std::string noServer;
  // Tests only: ask for this game instead (another device's game id).
  std::string gameIdOverride;
};
// Which socket the request frame must go out on (with the device token).
enum class DebugBundleSocket { None, Games, Match };
struct DebugBundleStart {
  std::unique_ptr<DebugBundleRequest> request;
  DebugBundleSocket socket = DebugBundleSocket::None;  // None: already finished.
};
DebugBundleStart StartDebugBundle(const DebugBundlePress& press, int64_t nowMs);
// The status line shown next to the button once a bundle is saved to
// `where` (empty: the save failed).
std::string DebugBundleSavedStatus(const DebugBundleRequest& request, const std::string& where);
// The in-match Download log window shouts its hint: the map out of sync with
// the server, a refused action, a lost connection.
bool MatchLogTrouble(const RemoteClient& remote);

}  // namespace tactics::net
