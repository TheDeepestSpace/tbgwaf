#include "ui/PaneHud.h"

#include <imgui.h>
#include <imgui_internal.h>  // BringWindowToDisplayFront.

namespace ui {
namespace {

// The small overlay windows (status line, Leave room, Download log) overlap
// the Round panel / timeline strip: keep them in front every frame, so what
// shows does not depend on which window ImGui last brought forward (video and
// --no-video films, and the app after a panel reappears, used to differ).
void KeepInFront() { ImGui::BringWindowToDisplayFront(ImGui::GetCurrentWindow()); }

}  // namespace

PaneHudResult DrawPaneHud(const PaneHudInput& in) {
  PaneHudResult out;
  const tactics::GameLogic& game = *in.game;
  gfx::OrbitCamera& camera = *in.camera;

  // Figure state trackers (2D boxes over the pane team's own figures and
  // every seen enemy figure; these replaced the 3D ground rings).
  out.drawn.trackers = DrawFigureTrackers(game, in.team, in.planning, in.rect, in.windowHeight,
                                          camera, in.time, in.visibility);
  DrawOpponentWarnings(game, in.team, in.rect, in.windowHeight, camera, in.visibility);
  DrawGrenadeMarkers(game, in.team, in.rect, in.windowHeight, camera, in.visibility);

  float roundBottom = -1.0f;
  out.hud = DrawHud(game, in.team, in.planning, in.rect, in.windowHeight, camera, &out.layout,
                    &roundBottom, in.net, in.lightPreset);
  if (roundBottom >= 0.0f) out.roundPanelBottom = roundBottom;
  out.drawn.roundPanel = roundBottom >= 0.0f || out.layout.FindButton("New Match") != nullptr;

  // Squad profile cards panel (issue #425): the pane player's own squad,
  // bottom-left, above the timeline strip.
  if (in.squadPanel) {
    out.squad = DrawSquadPanel(game, in.team, in.planning, in.rect, in.windowHeight,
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
    KeepInFront();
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
    KeepInFront();
    out.leaveRoomPressed = ImGui::Button("Leave room");
    ImGui::End();
    out.drawn.leaveRoom = true;
  }

  // Server mode: the match's debug bundle download (issue #532), offered
  // loudly once something went wrong. Right edge, above the rotation dome
  // (which holds the corner). The button joins the HUD layout.
  if (in.matchLog) {
    const MatchLogInfo& log = *in.matchLog;
    ImGui::SetNextWindowPos(ImVec2(static_cast<float>(in.rect.x + in.rect.width) - 10.0f,
                                   static_cast<float>(in.windowHeight) - 170.0f),
                            ImGuiCond_Always, ImVec2(1.0f, 1.0f));
    ImGui::SetNextWindowBgAlpha(log.trouble ? 0.85f : 0.5f);
    ImGui::Begin("##matchlog", nullptr,
                 ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoMove);
    KeepInFront();
    if (log.trouble) {
      ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.0f, 0.75f, 0.45f, 1.0f));
      ImGui::TextUnformatted("Something went wrong? Download the log and send it to us.");
      ImGui::PopStyleColor();
    }
    if (!log.status.empty()) ImGui::TextUnformatted(log.status.c_str());
    if (log.preparing) {
      ImGui::TextUnformatted("Preparing log...");
    } else {
      out.downloadLogPressed = ImGui::Button("Download log");
      const ImVec2 lo = ImGui::GetItemRectMin(), hi = ImGui::GetItemRectMax();
      out.layout.buttons.emplace_back("Download log",
                                      glm::vec2((lo.x + hi.x) * 0.5f, (lo.y + hi.y) * 0.5f));
    }
    ImGui::End();
    out.drawn.matchLog = true;
  }
  return out;
}

void DrawMatchHud(const MatchHudParams& params,
                  const std::function<void(int pane, const PaneHudResult&)>& apply) {
  if (params.thermal) PushThermalHudStyle(params.thermalBlackHot);
  for (int i = 0; i < params.paneCount; ++i) {
    PaneHudInput in = params.panes[i];
    in.windowHeight = params.windowHeight;
    const PaneHudResult result = DrawPaneHud(in);
    if (apply) apply(i, result);
  }
  // Pane divider. Both teams plan at once, so there's no "inactive side" to
  // dim -- each pane is always its own player's live view.
  if (params.paneCount == 2) {
    const float x = static_cast<float>(params.panes[1].rect.x);
    ImGui::GetForegroundDrawList()->AddLine(
        ImVec2(x, 0.0f), ImVec2(x, static_cast<float>(params.windowHeight)),
        IM_COL32(255, 255, 255, 60), 2.0f);
  }
  if (params.thermal) PopThermalHudStyle();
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
  if (in.matchLog && !drawn.matchLog) return "Download log window";
  return "";
}

}  // namespace ui
