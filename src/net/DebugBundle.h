#pragma once

// Debug bundles for online games (issue #532): one JSON file a player can
// download at any moment -- in a match, on the menus, or for any row of My
// games -- holding everything the client knows right then plus, when the
// server answers in time, the server's record of the same game. The format
// is documented in docs/debug-bundle.md.
//
// Everything here is transport-agnostic (no sockets, no emscripten): the host
// (src/main.cpp, the integration runner) moves frames between a WebSocket and
// DebugBundleRequest, and ReplayDebugBundle reproduces a bundle's world log
// offline (tactics_debug_bundle_replay).

#include <cstdint>
#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "game/WorldChange.h"
#include "net/Json.h"

namespace tactics::net {

constexpr const char* kDebugBundleFormat = "tbgwaf-debug-bundle";
constexpr int kDebugBundleVersion = 1;
// How long a download waits for the server half before it gives up and
// saves the client half alone.
constexpr int kDebugBundleTimeoutMs = 4000;

// Readable name of a world-change kind ("WallHole", ...); "Kind<N>" if unknown.
std::string WorldChangeKindName(int kind);

// FNV-1a (hex) of the generated map's geometry: obstacle boxes and counts of
// buildings, roof details, walk surfaces, openings, ziplines. Two sides that
// generated different maps from the same seed get different fingerprints.
std::string MapFingerprint(const tactics::Scene& scene);

// Why `game` (a follower mirror) refused `change`: an id gap, a target its map
// does not have (or that is already gone), or the geometry check itself.
// `decoded` false: the change's text did not even parse.
std::string WorldRejectionReason(const tactics::GameLogic& game, const tactics::WorldChange& change,
                                 bool decoded);

// Process-wide ring of the client's warning and error lines (the last
// kMaxClientLogLines), also echoed to stderr. Any client code may add to it.
constexpr size_t kMaxClientLogLines = 500;
void ClientLogLine(const char* level, const std::string& text);
Json ClientLogLines();
void ClearClientLog();  // Tests.

// Per-match client recording, owned by RemoteClient: every frame received and
// sent (timestamped; bodies capped), the world changes applied and rejected,
// a state checksum per round, and the player's inputs to the local mirror
// (GameLogic::SetInputRecorder; the same op names as repro logs). Bounded:
// the oldest entries go first once a cap is reached.
class ClientDebugLog : public tactics::InputRecorder {
 public:
  static constexpr size_t kMaxMessages = 4000;
  static constexpr size_t kMaxMessageBodyBytes = 64 * 1024;     // Bigger bodies are cut.
  static constexpr size_t kMaxTotalBodyBytes = 6 * 1024 * 1024;  // Then old bodies are dropped.
  static constexpr size_t kTruncatedBodyBytes = 2048;
  static constexpr size_t kMaxWorldEntries = 20000;
  static constexpr size_t kMaxInputs = 5000;
  static constexpr size_t kMaxRounds = 1000;
  static constexpr size_t kMaxLines = 500;

  ClientDebugLog();
  // Milliseconds for timestamps (default: steady clock since construction).
  void SetClock(std::function<int64_t()> nowMs) { nowMs_ = std::move(nowMs); }
  int64_t NowMs() const;

  // The match this log is about (from the server's "start"): replaces the
  // previous match's header; the message log keeps running.
  void SetMatch(Json match) { match_ = std::move(match); }
  const Json& match() const { return match_; }

  void NoteMessage(bool sent, const std::string& text);
  void NoteWorld(const tactics::WorldChange& change, bool applied, const std::string& reason,
                 const std::string& data = "");
  void NoteRound(int round, uint64_t stateHash, size_t worldCount);
  void NoteLine(const char* level, const std::string& text);

  // InputRecorder: the player's inputs (Update / ImportState / ImportTeamPlans
  // are the mirror's own plumbing and are skipped).
  void OnInput(const tactics::GameLogic& game, const tactics::InputEvent& event) override;
  void OnLog(const tactics::GameLogic&, const std::string&) override {}
  bool WantsSnapshots() const override { return false; }

  // {"match":..,"messages":[..],"world":[..],"rounds":[..],"inputs":[..],"log":[..],
  //  "dropped":{..}}
  Json ToJson() const;

  size_t messageCount() const { return messages_.size(); }
  size_t worldRejectedCount() const { return worldRejected_; }

 private:
  std::function<int64_t()> nowMs_;
  int64_t startMs_ = 0;
  Json match_;
  std::deque<Json> messages_;
  std::deque<size_t> bodySizes_;  // Body bytes kept per message, for the total cap.
  size_t bodyBytes_ = 0;
  std::deque<Json> world_;
  std::deque<Json> rounds_;
  std::deque<Json> inputs_;
  std::deque<Json> lines_;
  size_t worldRejected_ = 0;
  // How many entries each cap pushed out.
  size_t droppedMessages_ = 0, droppedBodies_ = 0, droppedWorld_ = 0, droppedInputs_ = 0,
         droppedRounds_ = 0, droppedLines_ = 0;
  int nextInput_ = 1;
};

// What the client knows outside any match (a menu, a My games row): the
// build, the page's state and the client log lines. `context` is merged in.
Json ClientContext(Json context);

// Assembles the bundle: `client` is the client half (always present),
// `server` the server's record (null Json when it is missing, then
// `serverMissing` says why). `created` is a UTC timestamp.
Json MakeDebugBundle(const Json& client, const Json& server, const std::string& serverMissing,
                     const std::string& created);
// "debug-<game id or 'nogame'>-<stamp>.json", file-name safe.
std::string DebugBundleFilename(const std::string& gameId, const std::string& stamp);
// Parses and checks format/version; false with *error otherwise.
bool ParseDebugBundle(const std::string& text, Json* out, std::string* error);

// One download in progress: holds the client half, asks the server for its
// half ({"t":"debug_bundle"}) and finishes on the answer, a refusal, a closed
// socket or the timeout -- never fails, never blocks.
class DebugBundleRequest {
 public:
  DebugBundleRequest(Json client, std::string gameId, int64_t nowMs,
                     int timeoutMs = kDebugBundleTimeoutMs);

  // The request frame for the server (game + token for a stored game; with
  // no game id the server answers for the room this socket plays in).
  // Call once, when there is a socket to send it on.
  std::string RequestFrame(const std::string& token);
  // There is no server to ask (no socket, disconnected, ...): finishes now.
  void ServerUnavailable(const std::string& why);
  // True if `text` was this request's answer (the host must not pass it on).
  bool OnMessage(const std::string& text);
  // The socket the request went out on closed.
  void OnClose();
  // True once finished; checks the timeout against `nowMs`.
  bool Poll(int64_t nowMs);
  bool done() const { return done_; }
  bool hasServer() const { return !server_.IsNull(); }
  const std::string& serverMissing() const { return missing_; }
  const std::string& gameId() const { return gameId_; }

  Json Bundle(const std::string& created) const;
  std::string Text(const std::string& created) const { return Bundle(created).Dump(true); }

 private:
  Json client_;
  std::string gameId_;
  int64_t deadlineMs_ = 0;
  int64_t sentMs_ = 0;
  int req_ = 0;
  bool sent_ = false;
  bool done_ = false;
  Json server_;
  std::string missing_;
};

// Offline reproduction (tactics_debug_bundle_replay, tests): rebuilds the
// client's map from the bundle (seed, map kind, CTF flag, or the explicit
// test scene) and applies the server's world log to it in order, reporting
// the first change that does not apply and why. Without a server half the
// client's own received log (the bodies of the "round"/"state"/"world"
// frames it kept) is used.
struct DebugReplayReport {
  bool ok = false;           // Every change applied.
  std::string error;         // The bundle could not be replayed at all.
  std::string source;        // "server" | "client-messages".
  int changes = 0;           // Changes in the log replayed.
  int applied = 0;
  int firstRejected = -1;    // Id of the first change that did not apply.
  std::string kind;          // Its kind.
  std::string reason;        // Why (WorldRejectionReason).
  int clientFirstRejected = -1;  // What the client itself recorded, for comparison.
  std::string clientReason;
  std::string mapFingerprint;     // Of the map rebuilt here.
  std::string clientFingerprint;  // Recorded by the client / the server, if any.
  std::string serverFingerprint;
  std::string Summary() const;
};
DebugReplayReport ReplayDebugBundle(const Json& bundle);

}  // namespace tactics::net
