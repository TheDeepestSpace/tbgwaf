#include "ui/PaneHud.h"

#include <imgui.h>

namespace ui {

PaneHudResult DrawPaneHud(const PaneHudInput& in) {
  PaneHudResult out;
  const tactics::GameLogic& game = *in.game;
  gfx::OrbitCamera& camera = *in.camera;

  // Figure state trackers (2D boxes over the pane team's own figures and
  // every seen enemy figure; these replaced the 3D ground rings).
  out.drawn.trackers = DrawFigureTrackers(game, in.team, in.planning, in.rect, in.windowHeight,
                                          camera, in.time, in.visibility);

  float roundBottom = -1.0f;
  out.hud = DrawHud(game, in.team, in.planning, in.rect, in.windowHeight, camera, &out.layout,
                    &roundBottom, in.net, in.lightPreset);
  if (roundBottom >= 0.0f) out.roundPanelBottom = roundBottom;
  out.drawn.roundPanel = roundBottom >= 0.0f || out.layout.FindButton("New Match") != nullptr;

  // Squad profile cards panel (issue #425): the pane player's own squad,
  // bottom-left, above the timeline strip.
  if (in.squadPanel) {
    out.squad = DrawSquadPanel(game, in.team, in.planning, in.rect, in.windowHeight, camera,
                               in.squadForceCollapsed, in.squadForceHoverUnit, in.time,
                               &out.squadLayout);
    out.drawn.squadPanel = out.squadLayout.collapsed || !out.squadLayout.cards.empty();
  }

  // Turn timeline strip (issue #143); its buttons join the HUD layout.
  if (in.timeline && in.playback) {
    HudLayout timelineLayout;
    out.timeline = DrawTimeline(*in.timeline, *in.playback, in.team, in.rect, in.windowHeight,
                                &timelineLayout);
    out.drawn.timeline = !timelineLayout.buttons.empty();
    out.layout.buttons.insert(out.layout.buttons.end(), timelineLayout.buttons.begin(),
                              timelineLayout.buttons.end());
  }

  // Camera-rotation dome (issue #298), bottom-right of the pane.
  if (in.rotationDome) {
    DrawRotationDome(camera, in.rect, static_cast<float>(in.windowHeight), in.paneId,
                     in.domeBlackHot);
    out.drawn.rotationDome = true;
  }

  // Server mode: the connection / handshake line, bottom centre.
  if (!in.statusText.empty()) {
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(in.rect.x + in.rect.width / 2),
                                   static_cast<float>(in.windowHeight) - 12.0f),
                            ImGuiCond_Always, ImVec2(0.5f, 1.0f));
    ImGui::SetNextWindowBgAlpha(0.7f);
    ImGui::Begin("##netstatus", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
                     ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings);
    ImGui::TextUnformatted(in.statusText.c_str());
    ImGui::End();
    out.drawn.statusLine = true;
  }

  // Web client that joined from the menu: back out of the room (the app
  // reloads the page on a press).
  if (in.leaveRoom) {
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(in.rect.x) + 10.0f, 8.0f),
                            ImGuiCond_Always);
    ImGui::SetNextWindowBgAlpha(0.5f);
    ImGui::Begin("##leaveroom", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove);
    out.leaveRoomPressed = ImGui::Button("Leave room");
    ImGui::End();
    out.drawn.leaveRoom = true;
  }
  return out;
}

const char* MissingPaneHudPanel(const PaneHudInput& in, const PaneHudPanels& drawn) {
  const tactics::GameLogic& game = *in.game;
  if (!drawn.roundPanel) {
    return game.Mode() == tactics::InputMode::GameOver ? "game over panel" : "round panel";
  }
  int trackers = 0;
  bool squad = false;
  for (const tactics::Unit& unit : game.GetScene().units) {
    if (unit.team == in.team) squad = true;
    if (!unit.alive) continue;
    if (unit.team != in.team && in.visibility && !in.visibility->UnitVisible(unit.id)) continue;
    glm::vec2 mn, mx;
    if (FigureTrackerRect(unit, *in.camera, in.rect, in.windowHeight, &mn, &mx)) ++trackers;
  }
  if (drawn.trackers < trackers) return "figure trackers";
  if (in.squadPanel && squad && !drawn.squadPanel) return "squad panel";
  if (in.timeline && !in.timeline->Ticks().empty() && !drawn.timeline) return "turn timeline";
  if (in.rotationDome && !drawn.rotationDome) return "rotation dome";
  if (!in.statusText.empty() && !drawn.statusLine) return "net status line";
  if (in.leaveRoom && !drawn.leaveRoom) return "Leave room button";
  return "";
}

}  // namespace ui
