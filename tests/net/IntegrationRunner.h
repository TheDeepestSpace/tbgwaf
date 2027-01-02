#pragma once

// The "integration" scenario runner (tests/integration/*.yaml): headless apps
// driven through the menu flow against a real test-control server. Shared by
// tactics_integration_tests (pass/fail) and tactics_integration_visual (the
// same run, filmed per app for the PR review page) through RunnerHooks.

#include <yaml-cpp/yaml.h>

#include <glm/glm.hpp>

#include <cstdint>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include "NetRig.h"
#include "game/GameLogic.h"
#include "net/DebugBundle.h"
#include "net/GamesClient.h"
#include "net/RemoteClient.h"
#include "net/SquadCodec.h"
#include "ui/ThumbnailCache.h"
#include "ui/MenuButtons.h"

namespace tactics::testing::integration {

namespace flow = tbgwaf_flow;
using net::Json;


// The server replays stored matches (map generation + simulation) when it
// restarts or a game is opened, so allow far more than the unit-test default.
inline constexpr int kIntegrationWaitMs = 120000;

inline const char* ScreenName(flow::State s) {
  switch (s) {
    case flow::State::Splash: return "splash";
    case flow::State::GameMode: return "game_mode";
    case flow::State::MapSelect: return "map_select";
    case flow::State::Builder: return "builder";
    case flow::State::BuilderEdit: return "builder_edit";
    case flow::State::Opponent: return "opponent";
    case flow::State::Room: return "room";
    case flow::State::MyGames: return "my_games";
    case flow::State::Squad: return "squad";
    case flow::State::Gameplay: return "gameplay";
  }
  return "?";
}

inline const char* StatusName(net::RemoteClient::Status s) {
  switch (s) {
    case net::RemoteClient::Status::Connecting: return "connecting";
    case net::RemoteClient::Status::Waiting: return "waiting";
    case net::RemoteClient::Status::Playing: return "playing";
    case net::RemoteClient::Status::OpponentLeft: return "opponent_left";
    case net::RemoteClient::Status::Disconnected: return "disconnected";
    case net::RemoteClient::Status::Rejected: return "rejected";
  }
  return "?";
}

// What a scenario compares: the visible state of one app's match.
struct Snapshot {
  std::string screen;
  int round = 0;
  bool selfReady = false, peerReady = false, over = false;
  std::string gameId;
  std::string units;   // id:alive:x:z of every unit the app can see.
  std::string reveal;  // The full-information timeline, once the game is over.
};

struct App {
  std::string name;
  std::string token;
  flow::State screen = flow::kInitialState;
  GameLogic game{Scene{}};  // A match's start replaces this placeholder.
  std::unique_ptr<net::RemoteClient> remote;
  net::GamesClient games;
  net::SquadClient squad;
  WsClient ws;
  bool wsOpen = false;
  bool wsIsGames = false;
  bool wsIsSquad = false;
  // "localStorage": survives a reload.
  std::string lastGameId;
  // Room screen: the typed code; the code shown while waiting.
  std::string typedCode;
  std::string error;
  std::string reveal;  // Last "reveal" frame received.
  int barrierSeq = 0;
  bool barrierAcked = false, barrierDone = false;
  bool fromResume = false;
  // Which My games cards the app would have drawn by now (no GL here).
  ui::ThumbnailCache thumbnails;
  // Fingerprint of the stored game's map while resuming it: nothing else may be shown.
  std::string resumeMap;
  // WebSocket payload bytes this app sent / received so far (all sockets).
  uint64_t bytesOut = 0, bytesIn = 0;
  // Debug bundle download in flight (`download_log`), and the last bundle saved.
  std::unique_ptr<net::DebugBundleRequest> bundleRequest;
  Json bundle;
  std::string logStatus;  // The Download log buttons' status line (the app's matchLogStatus).

  App(std::string n, std::string t) : name(std::move(n)), token(std::move(t)), games(token), squad(token) {}
  net::RemoteClient* client() { return remote.get(); }
};


// Observation points for a filming driver. Every callback fires *before* the
// effect it announces (so a click marker can close in on the old state),
// except OnStepEnd and OnPlaybackTick. The default (no hooks) run is the
// plain pass/fail suite.
struct RunnerHooks {
  virtual ~RunnerHooks() = default;
  // Game seconds advanced per round-playback tick (the filming driver uses
  // its frame interval; the headless suite plays rounds out in big steps).
  virtual float PlaybackTick() const { return 0.1f; }
  virtual void OnStepBegin(int /*index*/, const YAML::Node& /*step*/) {}
  virtual void OnStepEnd(int /*index*/, const YAML::Node& /*step*/, bool /*ok*/) {}
  virtual void OnAppAdded(App& /*a*/) {}
  // A menu button press (label as drawn; `row` for My games Resume/Replay).
  virtual void OnMenuClick(App& /*a*/, const std::string& /*label*/, int /*row*/) {}
  virtual void OnTypeRoomCode(App& /*a*/, const std::string& /*code*/) {}
  // In-match input: a figure / a ground point / a HUD button ("Move", "Commit Round").
  virtual void OnUnitClick(App& /*a*/, int /*unitId*/) {}
  virtual void OnGroundClick(App& /*a*/, const glm::vec3& /*point*/) {}
  virtual void OnHudClick(App& /*a*/, const char* /*label*/) {}
  // A `squad` step: the gun about to be picked for `figure` (0-based), then,
  // once the change is queued and before the server's ack, the change itself.
  virtual void OnSquadPick(App& /*a*/, int /*figure*/, WeaponType /*weapon*/) {}
  virtual void OnSquadChanged(App& /*a*/) {}
  // Before a `squad` step, or an assert / screenshot of an app on the Squad
  // screen: false + `why` when the screen is not drawn loaded (still "Loading...").
  virtual bool CheckSquadShown(App& /*a*/, std::string* /*why*/) { return true; }
  // After every round-playback tick (all apps that were playing back advanced).
  virtual void OnPlaybackTick() {}
  // A `screenshot` step: the filming driver compares the app's picture with
  // its golden (false + `why` fails the step). The headless suite ignores it.
  virtual bool OnScreenshot(App& /*a*/, const std::string& /*name*/, std::string* /*why*/) {
    return true;
  }
};

class Runner {
 public:
  Runner(std::string serverBinary, std::string scenarioPath, RunnerHooks* hooks = nullptr)
      : serverBinary_(std::move(serverBinary)), path_(std::move(scenarioPath)),
        hooks_(hooks ? hooks : &noHooks_) {}
  ~Runner();

  bool Run(std::vector<std::string>* failures);

  // For filming drivers.
  const std::map<std::string, std::unique_ptr<App>>& apps() const { return apps_; }
  pid_t serverPid() const { return server_.pid; }
  // Answers server pings on every open socket without delivering messages.
  void KeepAlive() {
    for (auto& [name, a] : apps_) {
      if (a->wsOpen) a->ws.KeepAlive();
    }
  }

 private:
  bool Fail(const std::string& why) {
    failures_.push_back("step " + std::to_string(step_ + 1) + ": " + why);
    return false;
  }
  App* Get(const YAML::Node& node, const char* key = "app");
  bool StartServer();
  bool Pump(int ms);
  bool Settle();
  template <typename Pred>
  bool PumpUntil(Pred done) {
    const int64_t deadline = NowMs() + kIntegrationWaitMs;
    while (!done()) {
      if (NowMs() > deadline) return false;
      Pump(5);
    }
    return true;
  }
  void Send(App& a, const std::string& text);
  void Dispatch(App& a, const std::string& text);
  void CheckResumedMap(App& a);
  void SendOutgoing(App& a);
  bool Connect(App& a, bool games, bool squad = false);
  void Disconnect(App& a);
  bool Barrier(App& a);
  bool Sync(App& a);
  bool CommitApp(App& a);
  bool PlayOut();
  void PlanAllLocally(App& a);
  bool PlayRound(const std::vector<App*>& who);
  bool Click(App& a, const std::string& button, int row);
  bool SquadShown(App& a);
  bool StartMatchClient(App& a, std::unique_ptr<net::RemoteClient> client, bool waitForMatch);
  bool Reload(App& a);
  // "Download log": in a match, on a menu, or for My games row `row`.
  // `gameOf` set: ask for that app's game instead (with `a`'s own token).
  bool DownloadLog(App& a, int row, App* gameOf = nullptr);
  Snapshot Take(App& a);
  bool Assert(const YAML::Node& node);
  bool Step(const YAML::Node& step);

  std::string serverBinary_, path_;
  RunnerHooks noHooks_;
  RunnerHooks* hooks_;
  ServerProcess server_;
  std::string dbPath_;
  std::map<std::string, std::unique_ptr<App>> apps_;
  std::map<std::string, Snapshot> snapshots_;
  std::vector<std::string> failures_;
  int step_ = 0;
  int roundLimit_ = 0;  // Scenario `round_limit`: matches end as a draw after N rounds.
};

// The scenario files under `dir`, sorted (the order --shard and --list use).
std::vector<std::string> ListScenarios(const std::string& dir);

// Human-readable text of one step for the review page's sidebar
// ('Click "New Game"', 'Make a move', 'Round is 2'; the page prefixes the
// kind and the apps), and the apps it involves (empty: the server).
struct StepText {
  std::string kind;  // "given" (setup), "when" (an action) or "then" (a check).
  std::string text;
  std::vector<std::string> apps;
};
StepText DescribeStep(const YAML::Node& step);

}  // namespace tactics::testing::integration
