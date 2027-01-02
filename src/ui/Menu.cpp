#include "ui/Menu.h"

#include <imgui.h>
#include <imgui_internal.h>

#include "ui/MenuButtons.h"

#include <algorithm>
#include <cfloat>
#include <cstdint>
#include <cstdio>
#include <cctype>
#include <cstdlib>
#include <random>

namespace tactics::ui {

using tbgwaf_flow::Event;
using tbgwaf_flow::State;

std::optional<Event> DrawMenu(State state, int windowWidth, int windowHeight,
                                  uint32_t* mapSeed, bool onlineAvailable, RoomForm* room,
                                  BuilderMenu* builder, GamesMenu* games, SquadMenu* squad,
                                  MenuLayout* layout, LogButton* log) {
  if (layout) layout->buttons.clear();
  if (games) {
    games->openIndex = -1;
    games->deleteIndex = -1;
    games->downloadLogIndex = -1;
  }
  if (squad) squad->changedFigure = -1;
  if (log) log->pressed = false;
  if (builder) {
    builder->openIndex = -1;
    builder->newScene = false;
    builder->deleteIndex = -1;
    builder->downloadLastLog = false;
  }
  if (state != State::Splash && state != State::GameMode && state != State::MapSelect &&
      state != State::Builder && state != State::Opponent && state != State::Room && state != State::MyGames &&
      state != State::Squad) {
    return std::nullopt;
  }

  const ImGuiWindowFlags flags = ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove |
                                 ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings |
                                 ImGuiWindowFlags_AlwaysAutoResize;
  ImGui::SetNextWindowPos(ImVec2(windowWidth * 0.5f, windowHeight * 0.5f), ImGuiCond_Always,
                          ImVec2(0.5f, 0.5f));
  const ImVec2 button(220.0f, 40.0f);
  std::optional<Event> fired;
  // ImGui::Button that also reports where it was drawn.
  auto Button = [layout](const char* label, const ImVec2& size = ImVec2(0.0f, 0.0f)) {
    const bool pressed = ImGui::Button(label, size);
    if (layout) {
      const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
      layout->buttons.push_back({label, (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f});
    }
    return pressed;
  };

  if (state == State::Splash) {
    ImGui::Begin("Firestep", nullptr, flags | ImGuiWindowFlags_NoTitleBar);
    ImGui::SetWindowFontScale(2.5f);
    ImGui::TextUnformatted("Firestep");
    ImGui::SetWindowFontScale(1.0f);
    ImGui::Spacing();
    if (Button(kButtonNewGame, button)) fired = Event::NewGame;
    if (onlineAvailable && Button(kButtonMyGames, button)) fired = Event::SelectMyGames;
    if (onlineAvailable && Button(kButtonSquad, button)) fired = Event::SelectSquad;
    ImGui::End();
  } else if (state == State::GameMode) {
    ImGui::Begin("Game Mode", nullptr, flags);
    if (Button(kButtonRegular, button)) fired = Event::SelectRegular;
    if (Button(kButtonCtf, button)) fired = Event::SelectCtf;
    if (Button(kButtonBuilder, button)) fired = Event::SelectBuilder;
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  } else if (state == State::Opponent) {
    ImGui::Begin("Opponent", nullptr, flags);
    if (Button(kButtonLocal, button)) fired = Event::StartLocal;
    if (Button(kButtonOnline, button)) fired = Event::SelectOnline;
    if (Button(kButtonPlayAi, button)) fired = Event::CreateAiRoom;
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  } else if (state == State::Room) {
    ImGui::Begin("Online match", nullptr, flags);
    if (Button(kButtonNewRoom, button)) fired = Event::CreateRoom;
    ImGui::Spacing();
    ImGui::TextUnformatted("Room code");
    static char codeText[40] = "";
    if (room && room->fill) std::snprintf(codeText, sizeof codeText, "%s", room->fill->c_str());
    ImGui::SetNextItemWidth(button.x - 70.0f);
    const bool entered = ImGui::InputText("##roomcode", codeText, sizeof codeText,
                                          ImGuiInputTextFlags_CharsUppercase |
                                              ImGuiInputTextFlags_CharsNoBlank |
                                              ImGuiInputTextFlags_EnterReturnsTrue);
    ImGui::SameLine();
    if (Button(kButtonJoin) || entered) {
      // Same alphabet and length the server accepts: [A-Z0-9_-]{1,32}.
      std::string code(codeText);
      bool valid = !code.empty() && code.size() <= 32;
      for (char c : code) {
        valid = valid && (std::isalnum(static_cast<unsigned char>(c)) || c == '_' || c == '-');
      }
      if (valid && room) {
        room->code = code;
        room->error.clear();
        fired = Event::JoinRoom;
      } else if (room) {
        room->error = "Enter the room code from the other player.";
      }
    }
    if (room && !room->error.empty()) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.62f, 0.62f, 1.0f));
      ImGui::PushTextWrapPos(button.x + 20.0f);
      ImGui::TextUnformatted(room->error.c_str());
      ImGui::PopTextWrapPos();
      ImGui::PopStyleColor();
    }
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  } else if (state == State::MyGames) {
    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f),
                                        ImVec2(windowWidth - 20.0f, windowHeight - 20.0f));
    ImGui::Begin("My games", nullptr, flags);
    ImGui::Spacing();
    if (!games || !games->loaded) {
      ImGui::TextUnformatted(games && !games->status.empty() ? games->status.c_str()
                                                              : "Loading...");
    } else if (games->rows.empty()) {
      ImGui::TextUnformatted("No games yet: start an online match.");
    }
    if (games) {
      // Two sections of thumbnail cards: active games (Resume) and finished
      // ones (Replay). The thumbnail shows the last committed state.
      constexpr float kCardWidth = 240.0f;
      constexpr float kThumbHeight = 135.0f;
      constexpr float kCardGap = 16.0f;
      constexpr float kDeleteWidth = 70.0f;
      constexpr float kLogWidth = 44.0f;
      const float kTitleHeight = ImGui::GetTextLineHeight() * 2.0f;  // Two wrapped lines.
      const int cardsPerRow = std::max(
          1, std::min(4, static_cast<int>((windowWidth - 60.0f + kCardGap) / (kCardWidth + kCardGap))));
      for (const bool finishedSection : {false, true}) {
        int shown = 0;
        for (int i = 0; i < static_cast<int>(games->rows.size()); ++i) {
          const GameRow& row = games->rows[i];
          if (row.finished != finishedSection) continue;
          if (shown == 0) {
            ImGui::Spacing();
            ImGui::TextUnformatted(finishedSection ? "Complete games" : "Active games");
          }
          if (shown % cardsPerRow != 0) ImGui::SameLine(0.0f, kCardGap);
          ImGui::PushID(i);
          ImGui::BeginGroup();
          {
            // Fixed-height title block (clipped), so every card has the same
            // size however its title wraps.
            const ImVec2 p = ImGui::GetCursorScreenPos();
            const ImVec4 clip(p.x, p.y, p.x + kCardWidth, p.y + kTitleHeight);
            ImGui::GetWindowDrawList()->AddText(
                ImGui::GetFont(), ImGui::GetFontSize(), p, ImGui::GetColorU32(ImGuiCol_Text),
                row.title.c_str(), nullptr, kCardWidth, &clip);
            ImGui::Dummy(ImVec2(kCardWidth, kTitleHeight));
          }
          if (row.thumbnailTexture != 0) {
            // Offscreen renders come out bottom-up; flip the V axis.
            ImGui::Image(
                static_cast<ImTextureID>(static_cast<std::uintptr_t>(row.thumbnailTexture)),
                ImVec2(kCardWidth, kThumbHeight), ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
          } else {
            const ImVec2 p = ImGui::GetCursorScreenPos();
            ImGui::GetWindowDrawList()->AddRectFilled(
                p, ImVec2(p.x + kCardWidth, p.y + kThumbHeight), IM_COL32(40, 44, 52, 255));
            ImGui::Dummy(ImVec2(kCardWidth, kThumbHeight));
          }
          const float spacing = ImGui::GetStyle().ItemSpacing.x;
          if (games->confirmDeleteId == row.id) {
            const float half = (kCardWidth - spacing) * 0.5f;
            if (Button("Confirm delete", ImVec2(half, 32.0f))) {
              games->deleteIndex = i;
              games->confirmDeleteId.clear();
            }
            ImGui::SameLine();
            if (Button("Cancel", ImVec2(half, 32.0f))) games->confirmDeleteId.clear();
          } else {
            if (Button(row.finished ? "Replay" : "Resume",
                       ImVec2(kCardWidth - kDeleteWidth - kLogWidth - 2.0f * spacing, 32.0f))) {
              fired = Event::OpenGame;
              games->openIndex = i;
            }
            ImGui::SameLine();
            if (Button("Log", ImVec2(kLogWidth, 32.0f))) games->downloadLogIndex = i;
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("Download this game's debug log");
            ImGui::SameLine();
            if (Button("Delete", ImVec2(kDeleteWidth, 32.0f))) games->confirmDeleteId = row.id;
          }
          ImGui::EndGroup();
          ImGui::PopID();
          ++shown;
        }
      }
      if (games->loaded && !games->status.empty()) ImGui::TextUnformatted(games->status.c_str());
    }
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  } else if (state == State::Squad) {
    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f),
                                        ImVec2(windowWidth - 20.0f, windowHeight - 20.0f));
    ImGui::Begin("Squad", nullptr, flags);
    constexpr float kPreviewWidth = 720.0f, kPreviewHeight = 270.0f;
    const float scale = std::min(1.0f, (windowWidth - 60.0f) / kPreviewWidth);
    const ImVec2 previewSize(kPreviewWidth * scale, kPreviewHeight * scale);
    if (squad && squad->previewTexture != 0) {
      // Offscreen renders come out bottom-up; flip the V axis.
      ImGui::Image(static_cast<ImTextureID>(static_cast<std::uintptr_t>(squad->previewTexture)),
                   previewSize, ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
    } else {
      ImGui::Dummy(previewSize);
    }
    if (!squad || !squad->loaded) {
      ImGui::TextUnformatted(squad && !squad->status.empty() ? squad->status.c_str()
                                                              : "Loading...");
    } else {
      const float columnWidth = previewSize.x / kSquadSize;
      for (int i = 0; i < kSquadSize; ++i) {
        if (i > 0) ImGui::SameLine(i * columnWidth + ImGui::GetStyle().WindowPadding.x);
        ImGui::PushID(i);
        ImGui::BeginGroup();
        ImGui::Text("Figure %d", i + 1);
        ImGui::SetNextItemWidth(columnWidth - 16.0f);
        const WeaponType current = squad->squad.figures[i].weapon;
        if (layout) {
          const ImVec2 lo = ImGui::GetCursorScreenPos();
          const std::string label = "Figure " + std::to_string(i + 1);
          layout->buttons.push_back(
              {label, lo.x + (columnWidth - 16.0f) * 0.5f, lo.y + ImGui::GetFrameHeight() * 0.5f});
        }
        if (squad->openFigure == i) {
          // The popup id BeginCombo uses for "##gun".
          const ImGuiID popup = ImHashStr("##ComboPopup", 0, ImGui::GetID("##gun"));
          if (!ImGui::IsPopupOpen(popup, ImGuiPopupFlags_None)) ImGui::OpenPopupEx(popup);
        }
        if (ImGui::BeginCombo("##gun", WeaponLabel(current))) {
          for (WeaponType type : kSelectableWeapons) {
            if (ImGui::Selectable(WeaponLabel(type), type == current) && type != current) {
              squad->changedFigure = i;
              squad->changedWeapon = type;
            }
            if (layout) {
              const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
              layout->buttons.push_back({WeaponLabel(type), (lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f});
            }
          }
          ImGui::EndCombo();
        }
        ImGui::EndGroup();
        ImGui::PopID();
      }
      ImGui::TextUnformatted(!squad->status.empty() ? squad->status.c_str()
                             : squad->saved          ? "Saved"
                                                     : "Saving...");
    }
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  } else if (state == State::Builder) {
    // One card per player-built scene (thumbnail, a button with its name,
    // Delete) plus the New Scene card, in as many columns as fit.
    ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f),
                                        ImVec2(windowWidth - 20.0f, windowHeight - 20.0f));
    ImGui::Begin("Builder", nullptr, flags);
    ImGui::TextUnformatted("Build a scene, then play it hotseat: plan both teams on one screen.");
    ImGui::Spacing();
    constexpr float kCardWidth = 240.0f;
    constexpr float kThumbHeight = 135.0f;
    constexpr float kCardGap = 16.0f;
    const int cardsPerRow = std::max(
        1, std::min(4, static_cast<int>((windowWidth - 60.0f + kCardGap) / (kCardWidth + kCardGap))));
    const int cardCount = builder ? static_cast<int>(builder->cards.size()) : 0;
    auto placeholder = [&](const char* label) {
      const ImVec2 p = ImGui::GetCursorScreenPos();
      ImDrawList* draw = ImGui::GetWindowDrawList();
      draw->AddRectFilled(p, ImVec2(p.x + kCardWidth, p.y + kThumbHeight),
                          IM_COL32(40, 44, 52, 255));
      if (label) {
        const float fontSize = ImGui::GetFontSize() * 4.0f;
        const ImVec2 size =
            ImGui::GetFont()->CalcTextSizeA(fontSize, FLT_MAX, 0.0f, label);
        draw->AddText(ImGui::GetFont(), fontSize,
                      ImVec2(p.x + (kCardWidth - size.x) * 0.5f,
                             p.y + (kThumbHeight - size.y) * 0.5f),
                      IM_COL32(200, 205, 215, 255), label);
      }
      ImGui::Dummy(ImVec2(kCardWidth, kThumbHeight));
    };
    for (int i = 0; i <= cardCount; ++i) {
      if (i % cardsPerRow != 0) ImGui::SameLine(0.0f, kCardGap);
      ImGui::PushID(i);
      ImGui::BeginGroup();
      if (i == cardCount) {
        placeholder("+");
        if (Button("New Scene", ImVec2(kCardWidth, 36.0f))) {
          fired = Event::OpenBuilderScene;
          if (builder) builder->newScene = true;
        }
      } else {
        const BuilderCard& card = builder->cards[i];
        if (card.thumbnailTexture != 0) {
          // Offscreen renders come out bottom-up; flip the V axis.
          ImGui::Image(
              static_cast<ImTextureID>(static_cast<std::uintptr_t>(card.thumbnailTexture)),
              ImVec2(kCardWidth, kThumbHeight), ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
        } else {
          placeholder(nullptr);
        }
        if (Button(card.name.empty() ? "(unnamed)" : card.name.c_str(),
                          ImVec2(kCardWidth, 36.0f))) {
          fired = Event::OpenBuilderScene;
          builder->openIndex = i;
        }
        if (ImGui::SmallButton("Delete")) builder->deleteIndex = i;
      }
      ImGui::EndGroup();
      ImGui::PopID();
    }
    ImGui::Spacing();
    if (builder && builder->lastLogAvailable) {
      if (Button("Download last game's log")) builder->downloadLastLog = true;
    }
    if (builder && !builder->status.empty()) ImGui::TextUnformatted(builder->status.c_str());
    if (Button("Back", ImVec2(100.0f, 0.0f))) fired = Event::ExitBuilder;
    ImGui::End();
  } else {
    ImGui::Begin("Map Select", nullptr, flags);
    // Edit buffer persists across frames; refreshed when the seed changes
    // from outside the box (Random button, first show).
    static char seedText[16] = "";
    static uint32_t shownSeed = 0;
    static bool seedShown = false;
    if (!seedShown || shownSeed != *mapSeed) {
      std::snprintf(seedText, sizeof seedText, "%u", static_cast<unsigned>(*mapSeed));
      shownSeed = *mapSeed;
      seedShown = true;
    }
    ImGui::TextUnformatted("Seed");
    ImGui::SetNextItemWidth(button.x - 80.0f);
    if (ImGui::InputText("##seed", seedText, sizeof seedText,
                         ImGuiInputTextFlags_CharsDecimal)) {
      *mapSeed = static_cast<uint32_t>(std::strtoull(seedText, nullptr, 10));
      shownSeed = *mapSeed;
    }
    ImGui::SameLine();
    if (Button("Random")) *mapSeed = std::random_device{}();
    ImGui::Spacing();
    if (Button(kButtonUrban, button)) fired = Event::SelectUrban;
    if (Button(kButtonUrbanX4, button)) fired = Event::SelectUrbanX4;
    if (Button(kButtonHills, button)) fired = Event::SelectHills;
    if (Button(kButtonOilRig, button)) fired = Event::SelectOilRig;
    ImGui::Spacing();
    if (Button(kButtonBack, ImVec2(100.0f, 0.0f))) fired = Event::Back;
    ImGui::End();
  }
  if (log) {
    // Debug bundle (issue #532), on every menu: bottom-right, out of the way.
    ImGui::SetNextWindowPos(ImVec2(windowWidth - 10.0f, windowHeight - 10.0f), ImGuiCond_Always,
                            ImVec2(1.0f, 1.0f));
    ImGui::SetNextWindowBgAlpha(0.6f);
    // Never takes focus: which window's title bar is lit must not depend on the
    // order the two appeared in (video and --no-video films differed).
    ImGui::Begin("##menulog", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove |
                     ImGuiWindowFlags_NoFocusOnAppearing);
    if (!log->status.empty()) {
      ImGui::TextUnformatted(log->status.c_str());
      ImGui::SameLine();
    }
    if (Button("Download log")) log->pressed = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Save a debug log to send to the developers");
    ImGui::End();
  }
  return fired;
}

bool DrawResumeLoading(int windowWidth, int windowHeight, unsigned thumbnailTexture,
                       const char* message) {
  const ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                                 ImGuiWindowFlags_NoSavedSettings |
                                 ImGuiWindowFlags_AlwaysAutoResize;
  ImGui::SetNextWindowPos(ImVec2(windowWidth * 0.5f, windowHeight * 0.5f), ImGuiCond_Always,
                          ImVec2(0.5f, 0.5f));
  ImGui::Begin("##resuming", nullptr, flags);
  if (thumbnailTexture != 0) {
    // Offscreen renders come out bottom-up; flip the V axis.
    ImGui::Image(static_cast<ImTextureID>(static_cast<std::uintptr_t>(thumbnailTexture)),
                 ImVec2(320.0f, 180.0f), ImVec2(0.0f, 1.0f), ImVec2(1.0f, 0.0f));
  }
  ImGui::TextUnformatted(message);
  const bool back = ImGui::Button(kButtonBack, ImVec2(100.0f, 0.0f));
  ImGui::End();
  return back;
}

}  // namespace tactics::ui
