#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "AppFlow.h"
#include "game/Squad.h"

namespace tactics::ui {

// One card on the Builder screen: a player-built scene's rendered thumbnail
// (a GL texture the app rendered offscreen; 0 draws a placeholder) and its
// name.
struct BuilderCard {
  std::string name;
  unsigned int thumbnailTexture = 0;
};

// The Builder screen's inputs (cards, the last game's log) and what the
// user did on it this frame.
struct BuilderMenu {
  std::vector<BuilderCard> cards;
  bool lastLogAvailable = false;  // Shows "Download last log".
  std::string status;             // Shown under the cards (e.g. where a log went).

  // Outputs, reset by DrawMenu every frame.
  int openIndex = -1;         // Card opened (fires OpenBuilderScene).
  bool newScene = false;      // New Scene pressed (also fires OpenBuilderScene).
  int deleteIndex = -1;       // Card whose Delete was pressed.
  bool downloadLastLog = false;
};

// One stored match on the My games screen.
struct GameRow {
  std::string id;
  std::string title;  // e.g. "Room ABCD - seed 7 - Blue - round 4 - active".
  bool finished = false;
  unsigned thumbnailTexture = 0;  // GL texture of the last committed map state; 0 = none yet.
};

// The My games screen's inputs and what the user did on it.
struct GamesMenu {
  std::vector<GameRow> rows;
  bool loaded = false;       // The server's list arrived.
  std::string status;        // Load error / why a game could not be opened.
  int openIndex = -1;        // Output: row opened (fires OpenGame); reset every frame.
  // Delete asks first: the card whose Delete was pressed shows Confirm /
  // Cancel instead (kept across frames, cleared when the list changes).
  std::string confirmDeleteId;
  int deleteIndex = -1;      // Output: row whose deletion was confirmed; reset every frame.
  // Output: row whose "Log" (download its debug bundle, issue #532) was
  // pressed; reset every frame.
  int downloadLogIndex = -1;
};

// The "Download log" button every menu screen shows when set (online play
// available): saves a debug bundle of what the client has right now.
struct LogButton {
  std::string status;    // Shown next to it (e.g. "Saved debug-....json").
  bool pressed = false;  // Output, reset every frame.
};

// The Squad screen: the squad being edited, the preview of it (a GL texture
// the app renders each frame: three green figures turning on a flat plane,
// each holding its gun; 0 draws a placeholder) and what the user changed.
struct SquadMenu {
  Squad squad;
  bool loaded = false;         // The saved squad arrived (or was edited locally).
  bool saved = true;           // Every change reached the server.
  std::string status;          // Load/save error.
  unsigned int previewTexture = 0;
  // Test drivers: draw this figure's gun dropdown open (-1 = none), as if clicked.
  int openFigure = -1;
  // Output, reset every frame: figure whose gun was switched (-1 = none).
  int changedFigure = -1;
  WeaponType changedWeapon = WeaponType::AssaultRifle;
};

// State of the Room screen's join-by-code field. `code` is the normalized
// (upper-case) code once JoinRoom fires; `error` is shown under the field
// (set by the menu for a malformed code, by the host for a refused join).
struct RoomForm {
  std::string code;
  std::string error;
  // When set, the code box shows this text (test drivers film a typed code).
  std::optional<std::string> fill;
};

// Window-space centers of the menu buttons drawn this frame, keyed by label.
// Lets the integration recorder aim its click marker at the real button.
// The Squad screen adds its gun dropdowns ("Figure 1".."Figure 3", only once
// the squad is loaded) and, while one is open, its entries (gun labels).
struct MenuLayout {
  struct Entry {
    std::string label;
    float x = 0.0f, y = 0.0f;
  };
  std::vector<Entry> buttons;

  const Entry* Find(const std::string& label, int nth = 0) const {
    for (const Entry& e : buttons) {
      if (e.label == label && nth-- == 0) return &e;
    }
    return nullptr;
  }
};

// Draws the Splash / Game Mode / Map Select / Opponent / Builder / Room /
// My games screen for `state` (call between ImGui::NewFrame() and Render()).
// The Squad screen shows `squad`'s preview and a gun selector per figure.
// Returns the flow event the user fired this frame, if any. The Splash has New
// Game plus, when `onlineAvailable` (a game server is configured), My games.
// Game Mode offers Regular / CTF /
// Builder; Map Select then picks the map (seed box bound to `*mapSeed`, digits
// only, plus Random; Urban, Urban x4, Hills, Oil Rig); Opponent follows: Local, Online
// (SelectOnline -> Room) or Play vs AI (CreateAiRoom: Blue against Jev). The
// Room screen has New room (CreateRoom: the server issues a code), a code box
// + Join (JoinRoom, `room->code` filled) and Back. Builder lists
// `builder->cards` plus a New Scene card: opening a card fires
// OpenBuilderScene and sets `openIndex`; New Scene fires it with `newScene`
// set (the caller appends the scene); Back fires ExitBuilder. Gameplay and the
// Builder editor draw no menu. `layout`, when set, receives the button positions.
// My games cards each have a "Log" button (GamesMenu::downloadLogIndex); with
// `log`, every screen also ends in a "Download log" button.
std::optional<tbgwaf_flow::Event> DrawMenu(tbgwaf_flow::State state, int windowWidth,
                                           int windowHeight, uint32_t* mapSeed,
                                           bool onlineAvailable = false, RoomForm* room = nullptr,
                                           BuilderMenu* builder = nullptr,
                                           GamesMenu* games = nullptr, SquadMenu* squad = nullptr,
                                           MenuLayout* layout = nullptr,
                                           LogButton* log = nullptr);

// Shown after Resume / Replay until the server's state is in, instead of the
// scene: the card's thumbnail (0 = plain backdrop) and `message`. True when
// Back is pressed.
bool DrawResumeLoading(int windowWidth, int windowHeight, unsigned thumbnailTexture,
                       const char* message);

}  // namespace tactics::ui
