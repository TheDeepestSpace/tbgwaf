#include "ui/PaneHud.h"

namespace ui {

PaneHudResult DrawPaneHud(const PaneHudInput& in) {
  PaneHudResult out;
  const tactics::GameLogic& game = *in.game;
  const gfx::OrbitCamera& camera = *in.camera;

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
  return "";
}

}  // namespace ui
