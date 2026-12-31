#include "ui/Hud.h"

#include <imgui_internal.h>

#include <algorithm>
#include <array>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <initializer_list>
#include <string>
#include <vector>

#include <glm/gtc/matrix_transform.hpp>

#include "game/ActionChain.h"
#include "game/Cover.h"
#include "game/Unit.h"
#include "gfx/FigureRig.h"
#include "gfx/RotationDome.h"
#include "gfx/SceneRenderer.h"

using tactics::GameLogic;
using tactics::InputMode;
using tactics::Team;
using tactics::Unit;

namespace ui {

glm::vec2 WorldToWindow(const glm::vec3& world, const gfx::OrbitCamera& camera,
                        const PaneRect& rect, int windowHeight) {
  const glm::mat4 view = camera.ViewMatrix();
  const glm::mat4 proj =
      camera.ProjectionMatrix(static_cast<float>(rect.width) / static_cast<float>(windowHeight));
  const glm::vec4 viewport(static_cast<float>(rect.x), 0.0f, static_cast<float>(rect.width),
                           static_cast<float>(windowHeight));
  const glm::vec3 screen = glm::project(world, view, proj, viewport);
  // glm::project assumes a bottom-left viewport origin; flip Y for ImGui's
  // top-left screen space. X is already absolute window space since the
  // viewport carries the pane's own offset.
  return glm::vec2(screen.x, windowHeight - screen.y);
}

namespace {

bool& PlaybookOpen(Team team) {
  static bool open[2] = {false, false};
  return open[team == Team::Blue ? 0 : 1];
}

// Set while the thermal HUD style is pushed, so draw-list text (the pane
// team label) can follow the green symbology too.
bool g_thermalHudStyle = false;
// Set while the thermal HUD style is pushed for the black-hot (light mode)
// scene, so symbology drawn straight over the pale 3D view switches to the
// dark overlay greens (SceneRenderer kThermalGreenDark) instead of washing out.
bool g_thermalLightScene = false;

const char* ReactionName(tactics::ReactionAction a) {
  static const char* names[] = {"Do Nothing", "Shoot", "Stop", "Continue", "Shoot + Stop",
                                "Shoot + Continue"};
  return names[static_cast<int>(a)];
}

// The squad-wide reaction table as its own centered view: one row per
// (moving|stationary) x (seen|unseen) situation, one checkbox column per
// reaction. Clicking a box selects that reaction for the row; boxes that make
// no sense for the row (e.g. Stop for a stationary figure) are disabled.
void DrawPlaybookView(const GameLogic& game, Team team, const PaneRect& rect, int windowHeight,
                      const std::string& windowId, HudActions& actions) {
  using tactics::ReactionAction;
  ImGui::SetNextWindowPos(ImVec2(rect.x + rect.width * 0.5f, windowHeight * 0.5f),
                          ImGuiCond_Always, ImVec2(0.5f, 0.5f));
  ImGui::Begin(windowId.c_str(), nullptr,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
  ImGui::Text("%s squad playbook (applies to every %s figure)", TeamName(team), TeamName(team));
  ImGui::TextUnformatted("When a sighted enemy is in view, a figure will:");

  struct Row { const char* label; bool moving; bool canSeeMe; };
  const Row rows[] = {{"Moving, seen", true, true},
                      {"Moving, unseen", true, false},
                      {"Stationary, seen", false, true},
                      {"Stationary, unseen", false, false}};
  const ReactionAction columns[] = {ReactionAction::DoNothing,    ReactionAction::Shoot,
                                    ReactionAction::Stop,         ReactionAction::Continue,
                                    ReactionAction::ShootStop,    ReactionAction::ShootContinue};

  tactics::SquadPlaybook edited = game.Playbook(team);
  bool changed = false;
  if (ImGui::BeginTable("playbook", 7, ImGuiTableFlags_Borders | ImGuiTableFlags_SizingFixedFit)) {
    ImGui::TableSetupColumn("");
    for (ReactionAction c : columns) ImGui::TableSetupColumn(ReactionName(c));
    ImGui::TableHeadersRow();
    for (const Row& row : rows) {
      ImGui::TableNextRow();
      ImGui::TableSetColumnIndex(0);
      ImGui::TextUnformatted(row.label);
      ReactionAction& slot = edited.At(row.moving, row.canSeeMe);
      for (int i = 0; i < 6; ++i) {
        const ReactionAction c = columns[i];
        // Moving figures only get stop/continue variants; stationary only
        // do-nothing / shoot.
        const bool stationaryOnly = c == ReactionAction::DoNothing || c == ReactionAction::Shoot;
        ImGui::TableSetColumnIndex(i + 1);
        ImGui::PushID(&row - rows);
        ImGui::PushID(i);
        ImGui::BeginDisabled(stationaryOnly == row.moving);
        bool checked = slot == c;
        if (ImGui::Checkbox("##cell", &checked) && checked) {
          slot = c;
          changed = true;
        }
        ImGui::EndDisabled();
        ImGui::PopID();
        ImGui::PopID();
      }
    }
    ImGui::EndTable();
  }
  if (ImGui::Checkbox("Ignore idle enemies (stationary figures react only to movers)",
                      &edited.ignoreIdle)) {
    changed = true;
  }
  if (ImGui::Checkbox("Take cover on return fire (dive to the nearest reachable cover when "
                      "fired on)",
                      &edited.takeCoverOnFire)) {
    changed = true;
  }
  if (changed) actions.playbook = edited;
  if (ImGui::Button("Close")) PlaybookOpen(team) = false;
  ImGui::End();
}

// Shot-level bar (issue #138): a vertical segmented bar next to the aiming
// figure while it picks its shot. Dragging (mouse or touch -- the backend
// feeds fingers through as mouse input) sets how many shots of the burst to
// fire, 1..maxShots; the whole bar is one ImGui item, so a tap anywhere on
// it also sets the level directly. Drawn only in shooting mode, so no other
// capture/golden ever shows it.
void DrawShotLevelBar(const GameLogic& game, const Unit& shooter,
                      const gfx::OrbitCamera& camera, const PaneRect& rect, int windowHeight,
                      const std::string& windowId, HudActions& actions) {
  const int maxShots = game.MaxShotsForSelected();
  const int level = game.PlannedShotCount();
  constexpr float kBarWidth = 18.0f;
  constexpr float kBarHeight = 120.0f;

  // Anchored beside the figure (torso height), clear of the action menu
  // floating above its head.
  const glm::vec2 anchor = WorldToWindow(shooter.position + glm::vec3(0.0f, 0.9f, 0.0f),
                                         camera, rect, windowHeight);
  ImGui::SetNextWindowPos(ImVec2(anchor.x - 52.0f, anchor.y - kBarHeight * 0.5f),
                          ImGuiCond_Always, ImVec2(0.5f, 0.0f));
  ImGui::SetNextWindowBgAlpha(0.0f);
  ImGui::Begin(windowId.c_str(), nullptr,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoTitleBar |
                   ImGuiWindowFlags_NoScrollbar);
  ImGui::InvisibleButton("##shot_level", ImVec2(kBarWidth, kBarHeight));
  const ImVec2 barMin = ImGui::GetItemRectMin();
  const ImVec2 barMax = ImGui::GetItemRectMax();
  if (ImGui::IsItemActive()) {
    // Top of the bar = full burst, bottom = the 1-shot minimum (never 0).
    const float fraction = 1.0f - (ImGui::GetMousePos().y - barMin.y) / kBarHeight;
    const int dragged = std::max(
        1, std::min(maxShots, static_cast<int>(std::ceil(fraction * static_cast<float>(maxShots)))));
    if (dragged != level) actions.shots = dragged;
  }

  // One segment per shot, capped so a 30-round magazine stays readable; the
  // filled count then scales proportionally and the label carries the exact
  // number.
  constexpr int kMaxVisibleSegments = 12;
  const int segments = std::min(maxShots, kMaxVisibleSegments);
  const int filled = std::max(
      1, static_cast<int>(std::lround(static_cast<float>(level) * segments /
                                      static_cast<float>(maxShots))));
  ImDrawList* drawList = ImGui::GetWindowDrawList();
  constexpr float kGap = 2.0f;
  const float segmentHeight = (kBarHeight - kGap * (segments - 1)) / static_cast<float>(segments);
  for (int i = 0; i < segments; ++i) {
    // Segment 0 sits at the bottom of the bar; fill grows upward.
    const float bottom = barMax.y - i * (segmentHeight + kGap);
    const ImVec2 segMin(barMin.x, bottom - segmentHeight);
    const ImVec2 segMax(barMax.x, bottom);
    const bool on = i < filled;
    drawList->AddRectFilled(segMin, segMax,
                            on ? IM_COL32(70, 220, 90, 230) : IM_COL32(40, 80, 50, 90));
    drawList->AddRect(segMin, segMax, IM_COL32(120, 255, 140, on ? 255 : 110));
  }
  ImGui::Text("%d/%d", level, maxShots);
  ImGui::End();
}


// ---------------------------------------------------------------------------
// Order icons (PR #426 review): hand-drawn line glyphs shared by the floating
// action menu over the selected figure and the squad cards' order rows. Every
// glyph is laid out on a 16 x 16 design grid and scaled into the button.

enum class OrderIcon { Move, Shoot, Throw, Peek, PeekLeft, PeekRight, PeekOver, Pass, Done, Fire, Cancel };

const char* OrderIconLabel(OrderIcon icon) {
  switch (icon) {
    case OrderIcon::Move: return "Move";
    case OrderIcon::Shoot: return "Shoot";
    case OrderIcon::Throw: return "Throw";
    case OrderIcon::Peek: return "Peek";
    case OrderIcon::PeekLeft: return "Peek L";
    case OrderIcon::PeekRight: return "Peek R";
    case OrderIcon::PeekOver: return "Peek over";
    case OrderIcon::Pass: return "Pass";
    case OrderIcon::Done: return "Done";
    case OrderIcon::Fire: return "Fire";
    case OrderIcon::Cancel: return "Cancel";
  }
  return "";
}

OrderIcon PeekIcon(int side) {
  return side == tactics::kPeekOver ? OrderIcon::PeekOver
         : side == 0                ? OrderIcon::PeekLeft
                                    : OrderIcon::PeekRight;
}

void DrawOrderIcon(ImDrawList* dl, OrderIcon icon, const ImVec2& mn, const ImVec2& mx,
                   ImU32 color) {
  // Pixel-aligned: the grid's center (8, 8) lands on a pixel corner and
  // every stroke is an even pixel width, so a stroke centred on a grid line
  // covers whole pixels on both sides. Strokes go through AddPolyline, not
  // AddLine -- AddLine nudges its ends by half a pixel, which left the
  // straight strokes off-centre against the circles and arrowheads.
  const float s = std::min(mx.x - mn.x, mx.y - mn.y) / 16.0f;
  const ImVec2 c(std::round((mn.x + mx.x) * 0.5f), std::round((mn.y + mx.y) * 0.5f));
  auto P = [&](float x, float y) { return ImVec2(c.x + (x - 8.0f) * s, c.y + (y - 8.0f) * s); };
  const float t = 2.0f * std::max(1.0f, std::round(s));  // Stroke weight.
  auto Stroke = [&](std::initializer_list<ImVec2> pts, float weight) {
    dl->AddPolyline(pts.begin(), static_cast<int>(pts.size()), color, 0, weight);
  };
  auto Line = [&](float x0, float y0, float x1, float y1) {
    Stroke({P(x0, y0), P(x1, y1)}, t);
  };
  auto Tri = [&](float x0, float y0, float x1, float y1, float x2, float y2) {
    dl->AddTriangleFilled(P(x0, y0), P(x1, y1), P(x2, y2), color);
  };
  auto Ring = [&](float cx, float cy, float r) {
    dl->AddCircle(P(cx, cy), r * s, color, 32, t);
  };
  auto Dot = [&](float cx, float cy, float r) {
    dl->AddCircleFilled(P(cx, cy), r * s, color, 16);
  };
  // Almond eye with a pupil, `w` half-width, `h` half-height.
  auto Eye = [&](float cx, float cy, float w, float h) {
    constexpr int kHalf = 10;
    ImVec2 pts[2 * kHalf];
    for (int i = 0; i < kHalf; ++i) {
      const float u = -1.0f + 2.0f * i / kHalf;  // Upper lid, left to right.
      pts[i] = P(cx + u * w, cy - h * (1.0f - u * u));
      pts[kHalf + i] = P(cx - u * w, cy + h * (1.0f - u * u));  // Lower lid back.
    }
    dl->AddPolyline(pts, 2 * kHalf, color, ImDrawFlags_Closed, t);
    Dot(cx, cy, 1.6f);
  };
  switch (icon) {
    case OrderIcon::Move:  // Four-way arrows.
      Line(4.0f, 8.0f, 12.0f, 8.0f);
      Line(8.0f, 4.0f, 8.0f, 12.0f);
      Tri(8.0f, 0.5f, 11.5f, 4.5f, 4.5f, 4.5f);
      Tri(8.0f, 15.5f, 4.5f, 11.5f, 11.5f, 11.5f);
      Tri(0.5f, 8.0f, 4.5f, 4.5f, 4.5f, 11.5f);
      Tri(15.5f, 8.0f, 11.5f, 11.5f, 11.5f, 4.5f);
      break;
    case OrderIcon::Shoot:  // Reticle: ring, cross hairs through it, center pip.
      Ring(8.0f, 8.0f, 5.0f);
      Line(8.0f, 0.5f, 8.0f, 5.0f);
      Line(8.0f, 11.0f, 8.0f, 15.5f);
      Line(0.5f, 8.0f, 5.0f, 8.0f);
      Line(11.0f, 8.0f, 15.5f, 8.0f);
      Dot(8.0f, 8.0f, 1.0f);
      break;
    case OrderIcon::Throw:  // Grenade: round body, neck, spoon lever and pull ring.
      Ring(7.0f, 10.0f, 4.5f);
      dl->AddRectFilled(P(5.5f, 3.5f), P(8.5f, 6.0f), color);
      Line(8.5f, 3.5f, 13.0f, 3.5f);  // Lever.
      Stroke({P(8.5f, 3.5f), P(11.5f, 1.5f)}, t);
      Ring(3.0f, 3.5f, 1.5f);
      break;
    case OrderIcon::Fire:  // Reticle closed on the target: filled core, corner brackets.
      Ring(8.0f, 8.0f, 4.0f);
      Dot(8.0f, 8.0f, 2.0f);
      Stroke({P(1.0f, 5.0f), P(1.0f, 1.0f), P(5.0f, 1.0f)}, t);
      Stroke({P(11.0f, 1.0f), P(15.0f, 1.0f), P(15.0f, 5.0f)}, t);
      Stroke({P(15.0f, 11.0f), P(15.0f, 15.0f), P(11.0f, 15.0f)}, t);
      Stroke({P(5.0f, 15.0f), P(1.0f, 15.0f), P(1.0f, 11.0f)}, t);
      break;
    case OrderIcon::Peek:  // Eye alone: "some peek" (side picked from a popup).
      Eye(8.0f, 8.0f, 7.0f, 4.5f);
      break;
    case OrderIcon::PeekLeft:  // Eye leaning out past the wall's left edge.
      dl->AddRectFilled(P(11.0f, 1.0f), P(14.0f, 15.0f), color);
      Eye(5.0f, 8.0f, 4.5f, 3.5f);
      break;
    case OrderIcon::PeekRight:
      dl->AddRectFilled(P(2.0f, 1.0f), P(5.0f, 15.0f), color);
      Eye(11.0f, 8.0f, 4.5f, 3.5f);
      break;
    case OrderIcon::PeekOver:  // Eye raised over a low wall.
      dl->AddRectFilled(P(1.0f, 11.0f), P(15.0f, 15.0f), color);
      Eye(8.0f, 5.5f, 6.0f, 3.5f);
      break;
    case OrderIcon::Pass:  // Prohibition sign: hold, no order.
      Ring(8.0f, 8.0f, 6.5f);
      Line(3.4f, 12.6f, 12.6f, 3.4f);
      break;
    case OrderIcon::Done:  // Check mark.
      Stroke({P(2.0f, 8.5f), P(6.0f, 12.5f), P(14.0f, 3.5f)}, t + 0.5f);
      break;
    case OrderIcon::Cancel:  // Cross.
      Line(3.0f, 3.0f, 13.0f, 13.0f);
      Line(13.0f, 3.0f, 3.0f, 13.0f);
      break;
  }
}

// A square, unrounded button carrying an order glyph. The glyph name shows
// as a tooltip on hover (the labels the text buttons used to carry).
bool OrderIconButton(OrderIcon icon, float side, const char* idSuffix = "") {
  char id[32];
  std::snprintf(id, sizeof(id), "##%s%s", OrderIconLabel(icon), idSuffix);
  ImGui::PushStyleVar(ImGuiStyleVar_FrameRounding, 0.0f);
  const bool pressed = ImGui::Button(id, ImVec2(side, side));
  ImGui::PopStyleVar();
  const ImVec2 mn = ImGui::GetItemRectMin();
  const ImVec2 mx = ImGui::GetItemRectMax();
  const float pad = std::round(side * 0.16f);
  DrawOrderIcon(ImGui::GetWindowDrawList(), icon, ImVec2(mn.x + pad, mn.y + pad),
                ImVec2(mx.x - pad, mx.y - pad), ImGui::GetColorU32(ImGuiCol_Text));
  if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled)) {
    ImGui::SetTooltip("%s", OrderIconLabel(icon));
  }
  return pressed;
}

}  // namespace


HudActions DrawHud(const GameLogic& game, Team team, bool planning, const PaneRect& rect,
                   int windowHeight, const gfx::OrbitCamera& camera, HudLayout* layout,
                   float* roundPanelBottom, const NetHudInfo* net, const bool* lightPreset) {
  HudActions actions;
  // Window ids are suffixed with the team so two panes can share one ImGui
  // context (the visual runner) without their windows colliding.
  const std::string suffix = std::string("##") + TeamName(team);
  auto id = [&](const char* title) { return std::string(title) + suffix; };
  const float left = static_cast<float>(rect.x);
  // All HUD buttons go through this wrapper so their on-screen positions can
  // be reported back via `layout`.
  auto Button = [&](const char* label) {
    const bool pressed = ImGui::Button(label);
    if (layout) {
      const ImVec2 mn = ImGui::GetItemRectMin();
      const ImVec2 mx = ImGui::GetItemRectMax();
      layout->buttons.emplace_back(label,
                                   glm::vec2((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f));
    }
    return pressed;
  };

  if (game.Mode() == InputMode::GameOver) {
    ImGui::SetNextWindowPos(ImVec2(left + rect.width * 0.5f, windowHeight * 0.3f),
                             ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::Begin(id("Game Over").c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize);
    if (const auto winner = game.Winner()) {
      ImGui::Text("%s team wins!", TeamName(*winner));
    } else {
      // Simultaneous execution can down the last figure on both sides in
      // the same instant.
      ImGui::Text("Mutual annihilation -- draw!");
    }
    if (Button("New Match")) actions.newMatch = true;
    ImGui::End();
  } else {
    int plannedCount[2] = {0, 0}, totalCount[2] = {0, 0};
    for (const Unit& unit : game.GetScene().units) {
      if (!unit.alive) continue;
      const int idx = unit.team == Team::Blue ? 0 : 1;
      ++totalCount[idx];
      if (unit.plan.type != tactics::PlannedActionType::None) ++plannedCount[idx];
    }

    ImGui::SetNextWindowPos(ImVec2(left + 10, 10), ImGuiCond_Always);
    ImGui::Begin(id("Round").c_str(), nullptr,
                 ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                     ImGuiWindowFlags_NoMove);
    ImGui::Text("Round %d", game.RoundNumber());
    if (planning) {
      ImGui::Text("Both teams plan every figure, then commit the round.");
      for (int t = 0; t < 2; ++t) {
        ImGui::Text("%s planned: %d / %d", TeamName(static_cast<Team>(t)), plannedCount[t],
                    totalCount[t]);
      }
    }
    switch (game.Mode()) {
      case InputMode::AwaitingSelection:
        ImGui::TextWrapped("Click one of your figures (in your own pane) to plan its action.");
        break;
      case InputMode::ActionMenu:
        ImGui::TextWrapped("Choose an action to plan.");
        break;
      case InputMode::AwaitingMoveDestination:
        ImGui::TextWrapped("Click ground within reach to plan this round's leg; each further click adds a leg for the next round. Enter or Done to finish, Esc to cancel.");
        break;
      case InputMode::AwaitingShootTarget:
        ImGui::TextWrapped(
            "Click an enemy figure to lock on, or any surface point in the green area to place "
            "a free-aim shot ('+'). Set the shot count with the bar, then Fire. Esc cancels.");
        break;
      case InputMode::AwaitingThrowTarget:
        ImGui::TextWrapped(
            "Click a surface point within throw range to place the landing mark; the arc "
            "and blast radius preview. Then Throw to confirm. Esc cancels.");
        break;
      case InputMode::Executing:
        ImGui::TextWrapped("Round executing: both teams' plans are playing out...");
        break;
      default:
        break;
    }
    if (game.HasPlanOverlap()) {
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f),
                         "Planned paths make figures overlap; re-plan a move.");
    } else if (game.MovePreviewBlockedByFigure()) {
      ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f),
                         "Blocked: no route avoids the other figures' moves.");
    }
    const bool committed = net && net->committed;
    ImGui::BeginDisabled(!game.CanCommitRound() || committed);
    if (Button("Commit Round")) actions.commit = true;
    ImGui::EndDisabled();
    // Squad-wide config, not tied to any figure: opens its own view.
    ImGui::SameLine();
    bool& playbookOpen = PlaybookOpen(team);
    if (Button(playbookOpen ? "Close Playbook" : "Playbook")) playbookOpen = !playbookOpen;
    // Player-facing look (issue #515): a popup with only the Dark / Light
    // choice. Nothing covers the view until it is opened; a tap outside
    // closes it.
    if (lightPreset) {
      ImGui::SameLine();
      if (Button("Visual")) ImGui::OpenPopup("visual_settings");
      // Drops down from the button rather than from the tap point.
      ImGui::SetNextWindowPos(
          ImVec2(ImGui::GetItemRectMin().x, ImGui::GetItemRectMax().y + 4.0f),
          ImGuiCond_Appearing);
      if (ImGui::BeginPopup("visual_settings")) {
        ImGui::TextDisabled("Visual");
        bool light = *lightPreset;
        if (DrawVisualPresetButtons(light, layout)) actions.lightPreset = light;
        ImGui::EndPopup();
      }
    }
    if (committed) {
      ImGui::TextColored(ImVec4(0.55f, 0.9f, 0.55f, 1.0f),
                         net->peerReady ? "Both committed -- round starting..."
                                        : "Committed. Waiting for opponent...");
    } else if (net && net->peerReady) {
      ImGui::TextUnformatted("Opponent has committed.");
    }
    // Window height tracks collapse, so anything anchored below follows.
    if (roundPanelBottom) *roundPanelBottom = ImGui::GetWindowPos().y + ImGui::GetWindowHeight();
    ImGui::End();

    if (playbookOpen) DrawPlaybookView(game, team, rect, windowHeight, id("Playbook"), actions);

    // The shared selection belongs to one team's figure; only that team's
    // pane shows its action menu.
    if (const auto selectedId = game.SelectedUnitId()) {
      const Unit* selected = game.FindUnit(*selectedId);
      if (selected && selected->team == team &&
          (game.Mode() == InputMode::ActionMenu ||
           game.Mode() == InputMode::AwaitingMoveDestination ||
           game.Mode() == InputMode::AwaitingShootTarget ||
           game.Mode() == InputMode::AwaitingThrowTarget)) {
        const glm::vec2 pos = WorldToWindow(selected->position + glm::vec3(0.0f, 1.9f, 0.0f),
                                            camera, rect, windowHeight);
        ImGui::SetNextWindowPos(ImVec2(pos.x, pos.y), ImGuiCond_Always, ImVec2(0.5f, 1.0f));
        ImGui::Begin(id("Actions").c_str(), nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoTitleBar);
        // Order glyphs (the same ones the squad cards use), labelled by
        // tooltip; `layout` still records them under their names.
        constexpr float kMenuIcon = 28.0f;
        auto IconButton = [&](OrderIcon icon) {
          const bool pressed = OrderIconButton(icon, kMenuIcon);
          if (layout) {
            const ImVec2 mn = ImGui::GetItemRectMin();
            const ImVec2 mx = ImGui::GetItemRectMax();
            layout->buttons.emplace_back(OrderIconLabel(icon),
                                         glm::vec2((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f));
          }
          return pressed;
        };
        if (game.Mode() == InputMode::ActionMenu) {
          // Issue #399: where the turn stands while chaining on.
          const float used = game.AppendPending() ? game.SlotStartSeconds(*selected)
                                                  : tactics::ChainSeconds(*selected);
          if (game.AppendPending()) {
            ImGui::Text("Then... (%.1f s of 5 s used)", used);
          } else if (used > 0.0f) {
            ImGui::Text("Turn: %.1f s of 5 s", used);
          }
          // Two rows: Move / Shoot / Throw, then every peek glyph (greyed
          // unless that side is open -- tactical peek, issue #291: offered
          // while the figure stands beside an open corner) and Pass.
          if (IconButton(OrderIcon::Move)) actions.move = true;
          ImGui::SameLine();
          if (IconButton(OrderIcon::Shoot)) actions.shoot = true;
          ImGui::SameLine();
          ImGui::BeginDisabled(selected->grenades <= 0);
          if (IconButton(OrderIcon::Throw)) actions.throwGrenade = true;
          ImGui::EndDisabled();
          const std::vector<tactics::PeekOption> peekOptions = game.PeekOptionsForSelected();
          for (int side : {0, tactics::kPeekOver, 1}) {
            const bool open = std::any_of(peekOptions.begin(), peekOptions.end(),
                                          [&](const tactics::PeekOption& o) { return o.side == side; });
            ImGui::BeginDisabled(!open);
            if (IconButton(PeekIcon(side))) actions.peek = side;
            ImGui::EndDisabled();
            ImGui::SameLine();
          }
          if (IconButton(OrderIcon::Pass)) actions.pass = true;
        } else {
          if (game.Mode() == InputMode::AwaitingMoveDestination) {
            if (IconButton(OrderIcon::Done)) actions.done = true;
            ImGui::SameLine();
          }
          // Free-aim: a placed "+" gets its confirm button (the touch flow's
          // tap-to-place -> confirm) -- no hover reliance.
          if (game.Mode() == InputMode::AwaitingShootTarget &&
              (game.GetAimPreview() || game.GetLockPreview())) {
            if (IconButton(OrderIcon::Fire)) actions.fire = true;
            ImGui::SameLine();
          }
          if (game.Mode() == InputMode::AwaitingThrowTarget && game.GetAimPreview()) {
            if (IconButton(OrderIcon::Throw)) actions.fire = true;
            ImGui::SameLine();
          }
          if (IconButton(OrderIcon::Cancel)) actions.cancel = true;
        }
        ImGui::End();

        // Shooting mode only: the burst-size bar beside the aiming figure.
        if (game.Mode() == InputMode::AwaitingShootTarget) {
          DrawShotLevelBar(game, *selected, camera, rect, windowHeight, id("Shot Level"),
                           actions);
        }
      }
    }
  }

  ImGui::GetForegroundDrawList()->AddText(
      ImVec2(left + 10.0f, windowHeight - 24.0f),
      g_thermalHudStyle ? IM_COL32(110, 255, 130, 230) : IM_COL32(255, 255, 255, 220),
      TeamName(team));
  return actions;
}

namespace {

// Weapon glyph for a profile card's corner: a compact side-on silhouette
// (handgun, assault rifle, scoped sniper rifle) built from a few draw-list
// boxes on a 24 x 10 design grid, fitted into `size` at `origin` (top-left).
void DrawWeaponIcon(ImDrawList* dl, tactics::WeaponType weapon, const ImVec2& origin,
                    const ImVec2& size, ImU32 color) {
  const float s = std::min(size.x / 24.0f, size.y / 10.0f);
  const ImVec2 o(origin.x + size.x - 24.0f * s, origin.y + size.y - 10.0f * s);  // Bottom-right.
  auto Box = [&](float x0, float y0, float x1, float y1) {
    dl->AddRectFilled(ImVec2(o.x + x0 * s, o.y + y0 * s), ImVec2(o.x + x1 * s, o.y + y1 * s),
                      color);
  };
  switch (weapon) {
    case tactics::WeaponType::DesertEagle:
      Box(10.0f, 1.0f, 22.0f, 4.0f);   // Slide.
      Box(11.0f, 4.0f, 14.5f, 10.0f);  // Grip, raked by a step.
      Box(14.5f, 4.0f, 17.0f, 5.0f);   // Trigger guard.
      break;
    case tactics::WeaponType::AssaultRifle:
      Box(0.0f, 3.0f, 4.0f, 7.0f);     // Stock.
      Box(4.0f, 3.0f, 16.0f, 5.5f);    // Receiver.
      Box(16.0f, 3.5f, 24.0f, 4.5f);   // Barrel.
      Box(10.0f, 5.5f, 12.5f, 10.0f);  // Magazine.
      Box(6.0f, 5.5f, 7.5f, 8.0f);     // Grip.
      Box(8.0f, 1.5f, 10.0f, 3.0f);    // Rear sight.
      break;
    case tactics::WeaponType::SniperRifle:
      Box(0.0f, 4.0f, 4.0f, 8.0f);     // Stock.
      Box(4.0f, 4.5f, 12.0f, 6.5f);    // Receiver.
      Box(12.0f, 5.0f, 24.0f, 5.8f);   // Long barrel.
      Box(5.0f, 1.0f, 11.0f, 3.0f);    // Scope tube.
      Box(7.5f, 3.0f, 8.5f, 4.5f);     // Scope mount.
      Box(6.0f, 6.5f, 7.5f, 9.0f);     // Grip.
      break;
  }
}

// Profile picture for a card: a hidden-line wireframe of the figure's whole
// body, built from its own rig (gfx::BuildFigureRestPose: standing idle,
// unarmed, arms at its sides -- the weapon is the card's corner glyph), so
// the portrait follows the in-game figure whenever the rig changes.
// Orthographic front view framed head to feet. Each part is painted
// back to front: its projected silhouette filled with `bg` (hiding what it
// covers), then its front-facing wire (lat/long rings on the rounded parts,
// front faces' edges on the boxes) and its outline in `ink`.
void DrawFigurePortrait(ImDrawList* dl, const Unit& unit, const ImVec2& mn, const ImVec2& mx,
                        ImU32 ink, ImU32 faint, ImU32 bg) {
  const gfx::FigureParts parts = gfx::BuildFigureRestPose(unit);

  // Straight front view (the figure faces +X), slightly from above so the
  // pose reads left/right mirror-symmetric, framed on the whole body: feet
  // at 0, crown at ~1.74.
  const glm::vec3 bodyCenter(0.0f, 0.86f, 0.0f);
  const glm::vec3 eyeDir = glm::normalize(glm::vec3(1.0f, 0.12f, 0.0f));
  const glm::mat4 view = glm::lookAt(bodyCenter + eyeDir * 10.0f, bodyCenter, glm::vec3(0, 1, 0));
  const float w = mx.x - mn.x;
  const float h = mx.y - mn.y;
  const float scale = h / 2.0f;  // Pixels per world unit: ~2 units of height in frame.
  const ImVec2 anchor(mn.x + w * 0.5f, mn.y + h * 0.5f);  // Body center on screen.
  auto ToScreen = [&](const glm::vec3& v) {
    return ImVec2(anchor.x + v.x * scale, anchor.y - v.y * scale);
  };

  struct Item {
    const gfx::FigurePart* part;
    glm::mat4 mv;
    float depth;
  };
  std::vector<Item> items;
  items.reserve(parts.size());
  for (const gfx::FigurePart& part : parts) {
    const glm::mat4 mv = view * part.model;
    const glm::vec3 local =
        part.primitive == gfx::FigurePrimitive::Box ? glm::vec3(0.5f) : glm::vec3(0.0f);
    items.push_back({&part, mv, glm::vec3(mv * glm::vec4(local, 1.0f)).z});
  }
  // Farthest first (view space looks down -Z).
  std::sort(items.begin(), items.end(),
            [](const Item& a, const Item& b) { return a.depth < b.depth; });

  // Convex hull (monotone chain) of projected points, for silhouette fills.
  auto Hull = [](std::vector<ImVec2> pts) {
    std::sort(pts.begin(), pts.end(), [](const ImVec2& a, const ImVec2& b) {
      return a.x < b.x || (a.x == b.x && a.y < b.y);
    });
    auto cross = [](const ImVec2& o, const ImVec2& a, const ImVec2& b) {
      return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    };
    std::vector<ImVec2> hull(pts.size() * 2);
    size_t k = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
      while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0.0f) --k;
      hull[k++] = pts[i];
    }
    for (size_t i = pts.size() - 1, lo = k + 1; i-- > 0;) {
      while (k >= lo && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0.0f) --k;
      hull[k++] = pts[i];
    }
    hull.resize(k > 1 ? k - 1 : k);
    return hull;
  };

  constexpr float kPi = 3.14159265f;
  for (const Item& item : items) {
    const glm::mat4& mv = item.mv;
    const glm::mat3 normalMat = glm::transpose(glm::inverse(glm::mat3(mv)));
    auto Project = [&](const glm::vec3& p) { return ToScreen(glm::vec3(mv * glm::vec4(p, 1.0f))); };
    auto Facing = [&](const glm::vec3& n) { return (normalMat * n).z > 0.0f; };

    if (item.part->primitive == gfx::FigurePrimitive::Box) {
      std::vector<ImVec2> corners;
      for (int c = 0; c < 8; ++c) {
        corners.push_back(Project(glm::vec3(c & 1 ? 1.0f : 0.0f, c & 2 ? 1.0f : 0.0f,
                                            c & 4 ? 1.0f : 0.0f)));
      }
      const std::vector<ImVec2> hull = Hull(corners);
      if (hull.size() >= 3) dl->AddConvexPolyFilled(hull.data(), static_cast<int>(hull.size()), bg);
      // Each face: axis, side (0/1) -> its 4 corners in loop order.
      for (int axis = 0; axis < 3; ++axis) {
        for (int side = 0; side < 2; ++side) {
          glm::vec3 n(0.0f);
          n[axis] = side ? 1.0f : -1.0f;
          if (!Facing(n)) continue;
          const int a = 1 << ((axis + 1) % 3), b = 1 << ((axis + 2) % 3);
          const int base = side ? (1 << axis) : 0;
          const int loop[4] = {base, base | a, base | a | b, base | b};
          for (int e = 0; e < 4; ++e) {
            dl->AddLine(corners[loop[e]], corners[loop[(e + 1) % 4]], ink);
          }
        }
      }
      continue;
    }

    // Rounded part: unit sphere under the model matrix.
    auto Sphere = [](float lat, float lon) {
      return glm::vec3(std::cos(lat) * std::cos(lon), std::sin(lat),
                       std::cos(lat) * std::sin(lon));
    };
    std::vector<ImVec2> samples;
    for (int la = -3; la <= 3; ++la) {
      for (int lo = 0; lo < 16; ++lo) {
        samples.push_back(Project(Sphere(la * kPi / 7.0f, lo * kPi / 8.0f)));
      }
    }
    samples.push_back(Project(glm::vec3(0, 1, 0)));
    samples.push_back(Project(glm::vec3(0, -1, 0)));
    const std::vector<ImVec2> hull = Hull(samples);
    if (hull.size() < 3) continue;
    dl->AddConvexPolyFilled(hull.data(), static_cast<int>(hull.size()), bg);
    float extent = 0.0f;
    for (const ImVec2& p : hull) {
      extent = std::max({extent, std::fabs(p.x - hull[0].x), std::fabs(p.y - hull[0].y)});
    }
    // Wire rings only where they'd read (skip on small joint balls/limbs).
    if (extent > 14.0f) {
      constexpr int kSegs = 28;
      auto Ring = [&](auto point) {
        glm::vec3 q0 = point(0.0f);
        for (int i = 1; i <= kSegs; ++i) {
          const glm::vec3 q1 = point(static_cast<float>(i) / kSegs);
          if (Facing(q0) && Facing(q1)) dl->AddLine(Project(q0), Project(q1), faint);
          q0 = q1;
        }
      };
      for (int m = 0; m < 4; ++m) {  // Meridians (great circles) every 45 deg.
        const float lon = m * kPi / 4.0f;
        Ring([&](float u) {
          const float a = u * 2.0f * kPi;
          return glm::vec3(std::cos(a) * std::cos(lon), std::sin(a), std::cos(a) * std::sin(lon));
        });
      }
      for (float latDeg : {-50.0f, -20.0f, 10.0f, 40.0f}) {  // Parallels.
        const float lat = latDeg * kPi / 180.0f;
        Ring([&](float u) { return Sphere(lat, u * 2.0f * kPi); });
      }
    }
    dl->AddPolyline(hull.data(), static_cast<int>(hull.size()), ink, ImDrawFlags_Closed, 1.0f);
  }
}

// Floors a tracker box at kMinSide (so the brackets still read on a
// far-away figure) and snaps its edges to pixel centres.
void SnapTrackerBox(ImVec2& mn, ImVec2& mx) {
  constexpr float kMinSide = 22.0f;
  const ImVec2 mid((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f);
  const float hw = std::max((mx.x - mn.x) * 0.5f, kMinSide * 0.5f);
  const float hh = std::max((mx.y - mn.y) * 0.5f, kMinSide * 0.5f);
  mn = ImVec2(std::floor(mid.x - hw) + 0.5f, std::floor(mid.y - hh) + 0.5f);
  mx = ImVec2(std::floor(mid.x + hw) + 0.5f, std::floor(mid.y + hh) + 0.5f);
}

// Square corner brackets, each leg 28% of its side (at least `minLeg` px).
void DrawTrackerBrackets(ImDrawList* dl, ImVec2 mn, ImVec2 mx, ImU32 color, float thickness,
                         float minLeg = 5.0f) {
  const float lx = std::max(minLeg, (mx.x - mn.x) * 0.28f);
  const float ly = std::max(minLeg, (mx.y - mn.y) * 0.28f);
  auto Corner = [&](ImVec2 p, float dx, float dy) {
    dl->AddLine(p, ImVec2(p.x + dx * lx, p.y), color, thickness);
    dl->AddLine(p, ImVec2(p.x, p.y + dy * ly), color, thickness);
  };
  Corner(mn, 1.0f, 1.0f);
  Corner(ImVec2(mx.x, mn.y), -1.0f, 1.0f);
  Corner(ImVec2(mn.x, mx.y), 1.0f, -1.0f);
  Corner(mx, -1.0f, -1.0f);
}

// Inward ticks on each side's midpoint.
void DrawTrackerTicks(ImDrawList* dl, ImVec2 mn, ImVec2 mx, ImU32 color) {
  constexpr float kTick = 4.0f;
  const ImVec2 c((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f);
  dl->AddLine(ImVec2(c.x, mn.y), ImVec2(c.x, mn.y + kTick), color);
  dl->AddLine(ImVec2(c.x, mx.y), ImVec2(c.x, mx.y - kTick), color);
  dl->AddLine(ImVec2(mn.x, c.y), ImVec2(mn.x + kTick, c.y), color);
  dl->AddLine(ImVec2(mx.x, c.y), ImVec2(mx.x - kTick, c.y), color);
}

// Dashed rectangle outline whose dashes march clockwise with `phase` (px
// along the perimeter): the "selected" symbology on figures and cards.
void DrawMarchingRect(ImDrawList* dl, ImVec2 mn, ImVec2 mx, ImU32 color, float thickness,
                      float phase) {
  constexpr float kDash = 6.0f, kGap = 5.0f, kPeriod = kDash + kGap;
  const ImVec2 corners[5] = {mn, ImVec2(mx.x, mn.y), mx, ImVec2(mn.x, mx.y), mn};
  float walked = std::fmod(phase, kPeriod);
  if (walked < 0.0f) walked += kPeriod;
  walked = kPeriod - walked;  // Pattern offset at the first corner.
  for (int e = 0; e < 4; ++e) {
    const ImVec2 a = corners[e], b = corners[e + 1];
    const float len = std::fabs(b.x - a.x) + std::fabs(b.y - a.y);
    if (len <= 0.0f) continue;
    const ImVec2 dir((b.x - a.x) / len, (b.y - a.y) / len);
    // Pattern position at this edge's start, in [0, kPeriod).
    float u = std::fmod(walked, kPeriod);
    if (u < 0.0f) u += kPeriod;
    // Each dash in absolute pattern coordinates, a fixed number of them per
    // edge. (An incremental walk -- advance by the distance to the next
    // dash/gap boundary -- hangs when that step is smaller than the walked
    // position's float resolution, which froze the whole UI; issue on
    // PR #426.)
    const int dashes = static_cast<int>((len + u) / kPeriod) + 1;
    for (int k = 0; k < dashes; ++k) {
      const float dashStart = static_cast<float>(k) * kPeriod - u;
      const float d0 = std::max(0.0f, dashStart);
      const float d1 = std::min(len, dashStart + kDash);
      if (d1 <= d0) continue;
      dl->AddLine(ImVec2(a.x + dir.x * d0, a.y + dir.y * d0),
                  ImVec2(a.x + dir.x * d1, a.y + dir.y * d1), color, thickness);
    }
    walked += len;
  }
}

// Screen-space bounds of a posed figure's drawn shapes through the pane
// camera: exact for boxes (corners) and ellipsoids (the NDC lines tangent to
// the projected sphere). False when empty or any shape reaches behind the
// camera (no sane 2D box then).
bool ShapesScreenBounds(const std::vector<tactics::BodyShape>& shapes,
                        const gfx::OrbitCamera& camera, const PaneRect& rect, int windowHeight,
                        ImVec2* outMin, ImVec2* outMax) {
  const glm::mat4 viewProj =
      camera.ProjectionMatrix(static_cast<float>(rect.width) / static_cast<float>(windowHeight)) *
      camera.ViewMatrix();
  glm::vec2 mn(1e9f), mx(-1e9f);  // NDC.
  for (const tactics::BodyShape& shape : shapes) {
    const glm::mat4 m = viewProj * shape.model;
    if (!shape.rounded) {
      for (int corner = 0; corner < 8; ++corner) {
        const glm::vec4 clip = m * glm::vec4(corner & 1 ? 1.0f : 0.0f, corner & 2 ? 1.0f : 0.0f,
                                             corner & 4 ? 1.0f : 0.0f, 1.0f);
        if (clip.w <= 1e-3f) return false;
        const glm::vec2 p = glm::vec2(clip) / clip.w;
        mn = glm::min(mn, p);
        mx = glm::max(mx, p);
      }
      continue;
    }
    // Unit sphere: the plane x_clip = u * w_clip touches it where
    // a u^2 - 2 b u + c = 0 (same for y).
    const glm::mat4 rows = glm::transpose(m);
    const glm::vec4 w = rows[3];
    const float a = w.w * w.w - glm::dot(glm::vec3(w), glm::vec3(w));
    if (w.w <= 1e-3f || a <= 1e-6f) return false;
    for (int axis = 0; axis < 2; ++axis) {
      const glm::vec4 r = rows[axis];
      const float b = r.w * w.w - glm::dot(glm::vec3(r), glm::vec3(w));
      const float c = r.w * r.w - glm::dot(glm::vec3(r), glm::vec3(r));
      const float half = std::sqrt(std::max(0.0f, b * b - a * c));
      mn[axis] = std::min(mn[axis], (b - half) / a);
      mx[axis] = std::max(mx[axis], (b + half) / a);
    }
  }
  if (shapes.empty()) return false;
  // NDC to window pixels (y down).
  const auto toWindow = [&](float x, float y) {
    return ImVec2(rect.x + (x + 1.0f) * 0.5f * rect.width, (1.0f - y) * 0.5f * windowHeight);
  };
  *outMin = toWindow(mn.x, mx.y);
  *outMax = toWindow(mx.x, mn.y);
  return true;
}

// The tracker rectangle around `shapes`: their screen bounds plus a small
// margin, floored, pixel-snapped and clamped to the pane. False when behind
// the camera or entirely off the pane.
bool TrackerRectAround(const std::vector<tactics::BodyShape>& shapes,
                       const gfx::OrbitCamera& camera, const PaneRect& rect, int windowHeight,
                       glm::vec2* outMin, glm::vec2* outMax) {
  ImVec2 mn, mx;
  if (!ShapesScreenBounds(shapes, camera, rect, windowHeight, &mn, &mx)) return false;
  constexpr float kBoxPad = 4.0f;
  mn = ImVec2(mn.x - kBoxPad, mn.y - kBoxPad);
  mx = ImVec2(mx.x + kBoxPad, mx.y + kBoxPad);
  SnapTrackerBox(mn, mx);
  // Off-pane figures get no box (and none bleeds into the other pane).
  const ImVec2 clipMin(static_cast<float>(rect.x), 0.0f);
  const ImVec2 clipMax(static_cast<float>(rect.x + rect.width), static_cast<float>(windowHeight));
  if (mx.x < clipMin.x || mn.x > clipMax.x || mx.y < clipMin.y || mn.y > clipMax.y) return false;
  // A figure projected at a grazing angle (tiny positive clip w) can span
  // millions of pixels while still crossing the pane; drawing its dashes
  // would emit millions of segments. Everything beyond the pane is clipped
  // anyway, so clamp the box near the pane bounds.
  constexpr float kClampSlack = 64.0f;
  mn = ImVec2(std::max(mn.x, clipMin.x - kClampSlack), std::max(mn.y, clipMin.y - kClampSlack));
  mx = ImVec2(std::min(mx.x, clipMax.x + kClampSlack), std::min(mx.y, clipMax.y + kClampSlack));
  *outMin = glm::vec2(mn.x, mn.y);
  *outMax = glm::vec2(mx.x, mx.y);
  return true;
}

// The squad number of an own-team tracker: just above the box's top-left
// corner, with a dark drop shadow so it reads over any scene.
void DrawSquadNumber(ImDrawList* dl, const ImVec2& mn, int number, ImU32 color, ImU32 shadow) {
  char label[8];
  std::snprintf(label, sizeof(label), "%d", number);
  const ImVec2 at(mn.x, mn.y - ImGui::GetTextLineHeight() - 1.0f);
  dl->AddText(ImVec2(at.x + 1.0f, at.y + 1.0f), shadow, label);
  dl->AddText(at, color, label);
}

// 1-based slot of `unit` among its team in unit-id order (dead figures keep
// theirs): the squad panel's card order.
int SquadNumber(const std::vector<Unit>& units, const Unit& unit) {
  int number = 1;
  for (const Unit& other : units) {
    if (other.team == unit.team && other.id < unit.id) ++number;
  }
  return number;
}

// Order glyph for a figure's planned action (Move / Shoot / Throw / Peek
// L, over, R / Pass), the same glyphs as the order buttons.
std::optional<OrderIcon> PlannedIcon(const tactics::PlannedAction& plan) {
  using tactics::PlannedActionType;
  switch (plan.type) {
    case PlannedActionType::Move: return OrderIcon::Move;
    case PlannedActionType::Shoot: return OrderIcon::Shoot;
    case PlannedActionType::Throw: return OrderIcon::Throw;
    case PlannedActionType::Peek: return PeekIcon(plan.peekSide);
    case PlannedActionType::Pass: return OrderIcon::Pass;
    case PlannedActionType::None: break;
  }
  return std::nullopt;
}

// Green shades of the figure/card state symbology (the whole HUD stays
// green; states differ by shape, brightness and motion, not hue). The
// thermal view uses the sensor-HUD greens. `overScene` marks symbology drawn
// straight over the 3D view (figure trackers): in light mode (black-hot,
// pale scene) those use dark greens around kThermalGreenDark -- emphasis by
// going darker, not brighter. Card frames sit on the dark squad panel in
// both modes and keep the bright greens.
struct TrackerPalette {
  ImU32 pending, selected, confirmed, tagBg;
};
TrackerPalette TrackerColors(float pendingAlpha, bool overScene = false) {
  const bool thermal = g_thermalHudStyle;
  const int a = static_cast<int>(std::round(255.0f * pendingAlpha));
  TrackerPalette p;
  if (thermal && overScene && g_thermalLightScene) {
    p.pending = IM_COL32(5, 115, 36, a);
    p.selected = IM_COL32(0, 70, 18, 255);
    p.confirmed = IM_COL32(5, 115, 36, 255);
    p.tagBg = IM_COL32(232, 246, 234, 220);
    return p;
  }
  p.pending = thermal ? IM_COL32(70, 170, 85, a) : IM_COL32(50, 160, 70, a);
  p.selected = thermal ? IM_COL32(150, 255, 165, 255) : IM_COL32(130, 255, 150, 255);
  p.confirmed = thermal ? IM_COL32(110, 255, 130, 255) : IM_COL32(60, 230, 90, 255);
  p.tagBg = thermal ? IM_COL32(4, 24, 10, 220) : IM_COL32(8, 30, 14, 220);
  return p;
}

// Slow breathing pulse of the "needs orders" state, in [0.35, 0.8]. At
// time 0 (the headless runner's pinned clock) it sits at its midpoint.
float PendingPulse(bool animate, double time) {
  if (!animate) return 0.55f;
  return 0.575f + 0.225f * static_cast<float>(std::sin(time * 2.0 * 3.14159265 / 2.4));
}

// Marching-dash offset (px) for the selected state.
float MarchPhase(double time) { return static_cast<float>(std::fmod(time * 18.0, 1000.0)); }

FigureTrackerState TrackerStateFor(const GameLogic& game, const Unit& unit, bool planning) {
  // Selected/Confirmed are planning symbology: outside planning (round
  // executing, replay showing) every figure reads as a plain pending track.
  if (!planning) return FigureTrackerState::Pending;
  const auto selectedId = game.SelectedUnitId();
  if (selectedId && *selectedId == unit.id) return FigureTrackerState::Selected;
  if (unit.plan.type != tactics::PlannedActionType::None) return FigureTrackerState::Confirmed;
  return FigureTrackerState::Pending;
}

// Issue #399, folded into the squad cards: the figure's 5 s turn budget as
// a bar across the card. Carried-over remainder first (dimmed, hatched),
// then the chain planned so far with a divider after each action. The bar
// spans exactly 5 s; time chained past it wraps onto a second row of the
// same width just below (5-10 s, the card always reserves the room), keeping
// the action's colour, hatched like carried time since that's what it will
// be next turn. Overflow isn't an error, so it gets no warning styling.
// While a round plays a white playhead marks the clock. Returns the chain's
// total seconds (0 for a dead figure).
float DrawCardBudget(ImDrawList* dl, const GameLogic& game, const Unit& unit, const ImVec2& mn,
                     const ImVec2& mx, float rowPitch, ImU32 trough, ImU32 fill,
                     ImU32 carriedFill, ImU32 frame) {
  const float budget = tactics::kTurnBudgetSeconds;
  const float pxPerSecond = (mx.x - mn.x) / budget;
  const float h = mx.y - mn.y;
  auto hatch = [&](float x0, float x1, float y0) {
    dl->PushClipRect(ImVec2(x0, y0), ImVec2(x1, y0 + h), true);
    for (float x = x0 - h; x < x1; x += 4.0f) {
      dl->AddLine(ImVec2(x, y0 + h), ImVec2(x + h, y0), IM_COL32(20, 20, 20, 170));
    }
    dl->PopClipRect();
  };
  dl->AddRectFilled(mn, mx, trough);
  std::vector<GameLogic::TurnSegment> segments;
  float total = 0.0f;
  if (unit.alive) {
    segments = game.TurnSegments(unit);
    for (const GameLogic::TurnSegment& seg : segments) total += seg.seconds;
  }
  const bool overflow = total > budget + tactics::kChainEpsilon;
  // Second row: the overflow (anything past 10 s is clamped to its end).
  const float y2 = mn.y + rowPitch;
  if (overflow) {
    const float ox1 = mn.x + std::min(total - budget, budget) * pxPerSecond;
    dl->AddRectFilled(ImVec2(mn.x, y2), ImVec2(ox1, y2 + h), trough);
  }
  float t = 0.0f;
  for (const GameLogic::TurnSegment& seg : segments) {
    const float t0 = t;
    t += seg.seconds;
    // Each row covers [row * 5, row * 5 + 5) seconds.
    for (int row = 0; row < 2; ++row) {
      const float rs = row * budget;
      const float a = std::clamp(t0 - rs, 0.0f, budget);
      const float b = std::clamp(t - rs, 0.0f, budget);
      if (b <= a) continue;
      const float y0 = row == 0 ? mn.y : y2;
      const float x0 = mn.x + a * pxPerSecond, x1 = mn.x + b * pxPerSecond;
      dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y0 + h), seg.carried ? carriedFill : fill);
      if (seg.carried || row > 0) hatch(x0, x1, y0);
      // Divider at the action's end (the row edge is framed already).
      if (b < budget) {
        dl->AddLine(ImVec2(x1, y0), ImVec2(x1, y0 + h), IM_COL32(20, 20, 20, 220));
      }
    }
  }
  if (unit.alive && game.Mode() == InputMode::Executing) {
    const float x = mn.x + std::min(game.ExecutionElapsed(), budget) * pxPerSecond;
    dl->AddLine(ImVec2(x, mn.y - 2.0f), ImVec2(x, mx.y + 2.0f), IM_COL32(255, 255, 255, 255),
                2.0f);
  }
  dl->AddRect(mn, mx, frame);
  if (overflow) {
    const float ox1 = mn.x + std::min(total - budget, budget) * pxPerSecond;
    dl->AddRect(ImVec2(mn.x, y2), ImVec2(ox1, y2 + h), frame);
  }
  return total;
}

}  // namespace

bool FigureTrackerRect(const Unit& unit, const gfx::OrbitCamera& camera, const PaneRect& rect,
                       int windowHeight, glm::vec2* outMin, glm::vec2* outMax) {
  return TrackerRectAround(gfx::FigureShapes(unit), camera, rect, windowHeight, outMin, outMax);
}

int PickFigureByTracker(const std::vector<Unit>& units, const gfx::OrbitCamera& camera,
                        const PaneRect& rect, int windowHeight, glm::vec2 point) {
  // Only the part inside the pane is drawn, so only that part is hittable.
  if (point.x < static_cast<float>(rect.x) || point.x > static_cast<float>(rect.x + rect.width) ||
      point.y < 0.0f || point.y > static_cast<float>(windowHeight)) {
    return -1;
  }
  const glm::vec3 eye = camera.Position();
  int bestId = -1;
  float bestDist = 0.0f, bestCentre = 0.0f;
  for (const Unit& unit : units) {
    if (!unit.alive) continue;
    glm::vec2 mn, mx;
    if (!FigureTrackerRect(unit, camera, rect, windowHeight, &mn, &mx)) continue;
    if (point.x < mn.x || point.x > mx.x || point.y < mn.y || point.y > mx.y) continue;
    const glm::vec3 d = unit.position - eye;
    const float dist = glm::dot(d, d);
    const glm::vec2 c = (mn + mx) * 0.5f;
    const float centre = glm::dot(point - c, point - c);
    const bool better = bestId < 0 || dist < bestDist ||
                        (dist == bestDist && (centre < bestCentre ||
                                              (centre == bestCentre && unit.id < bestId)));
    if (better) {
      bestId = unit.id;
      bestDist = dist;
      bestCentre = centre;
    }
  }
  return bestId;
}

void DrawFigureTracker(const Unit& unit, FigureTrackerState state, bool animate, double time,
                       const PaneRect& rect, int windowHeight, const gfx::OrbitCamera& camera,
                       int squadNumber) {
  glm::vec2 boxMin, boxMax;
  if (!FigureTrackerRect(unit, camera, rect, windowHeight, &boxMin, &boxMax)) return;
  const ImVec2 mn(boxMin.x, boxMin.y), mx(boxMax.x, boxMax.y);
  const ImVec2 clipMin(static_cast<float>(rect.x), 0.0f);
  const ImVec2 clipMax(static_cast<float>(rect.x + rect.width), static_cast<float>(windowHeight));
  // Background list: over the 3D scene (so through walls), under HUD windows.
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  dl->PushClipRect(clipMin, clipMax, true);
  const TrackerPalette pal = TrackerColors(PendingPulse(animate, time), /*overScene=*/true);
  switch (state) {
    case FigureTrackerState::Pending:
      DrawTrackerBrackets(dl, mn, mx, pal.pending, 2.0f);
      break;
    case FigureTrackerState::Selected:
      DrawMarchingRect(dl, mn, mx, pal.selected, 2.0f, animate ? MarchPhase(time) : 0.0f);
      DrawTrackerBrackets(dl, mn, mx, pal.selected, 2.0f);
      DrawTrackerTicks(dl, mn, mx, pal.selected);
      break;
    case FigureTrackerState::Confirmed:
      dl->AddRect(mn, mx, pal.confirmed, 0.0f, 0, 1.0f);
      DrawTrackerBrackets(dl, mn, mx, pal.confirmed, 2.0f);
      break;
  }
  // Planned-action tag: the order glyph in a small box hung off the
  // top-right bracket, diagonally outward, so it scales with the box and
  // stays clear of the figure.
  if (state != FigureTrackerState::Pending) {
    if (const std::optional<OrderIcon> icon = PlannedIcon(unit.plan)) {
      const ImU32 ink = state == FigureTrackerState::Selected ? pal.selected : pal.confirmed;
      constexpr float kTag = 16.0f, kStem = 3.0f;
      const ImVec2 corner(mx.x, mn.y);
      const ImVec2 tagMin(corner.x + kStem, corner.y - kStem - kTag);
      const ImVec2 tagMax(tagMin.x + kTag, tagMin.y + kTag);
      dl->AddLine(corner, ImVec2(tagMin.x, tagMax.y), ink);
      dl->AddRectFilled(tagMin, tagMax, pal.tagBg);
      dl->AddRect(tagMin, tagMax, ink);
      DrawOrderIcon(dl, *icon, ImVec2(tagMin.x + 2.0f, tagMin.y + 2.0f),
                    ImVec2(tagMax.x - 2.0f, tagMax.y - 2.0f), ink);
    }
  }
  if (squadNumber > 0) DrawSquadNumber(dl, mn, squadNumber, pal.confirmed, pal.tagBg);
  dl->PopClipRect();
}

void DrawFigureTrackers(const GameLogic& game, Team team, bool planning, const PaneRect& rect,
                        int windowHeight, const gfx::OrbitCamera& camera, double time,
                        const tactics::TeamVisibility* visibility) {
  // Own living figures (never fogged from their own team) carry the full
  // state symbology; a seen living enemy figure gets the plain Pending box
  // (its plan/state is never shown). Pulse/marching only while planning is
  // open -- during a round or a replay the boxes hold still, like the
  // greyed cards.
  for (const Unit& unit : game.GetScene().units) {
    if (!unit.alive) continue;
    if (unit.team != team) {
      if (visibility && !visibility->UnitVisible(unit.id)) continue;
      DrawFigureTracker(unit, FigureTrackerState::Pending, planning, time, rect, windowHeight,
                        camera);
      continue;
    }
    DrawFigureTracker(unit, TrackerStateFor(game, unit, planning), planning, time, rect,
                      windowHeight, camera, SquadNumber(game.GetScene().units, unit));
  }
  DrawDeadFigureMarks(game, team, rect, windowHeight, camera, visibility);
}

namespace {

// Gap between the top of a figure's tracker box and the warning's base.
constexpr float kWarningGap = 6.0f;
constexpr float kWarningCorner = 3.0f;  // Corner rounding radius, px.

// Screen bounds (unpadded) of a figure standing idle at `feet`; false when
// behind the camera. Deliberately not the live pose, so a followed warning
// doesn't bob with the walk cycle and a lingering one leaks nothing.
bool StandingBoxAt(const glm::vec3& feet, const gfx::OrbitCamera& camera, const PaneRect& rect,
                   int windowHeight, ImVec2* mn, ImVec2* mx) {
  Unit proxy;
  proxy.position = feet;
  return ShapesScreenBounds(gfx::FigureShapes(proxy), camera, rect, windowHeight, mn, mx);
}

// Convex outline of a triangle with corners rounded to `radius` (tangent
// arcs), in the vertices' winding order.
void RoundedTriangle(const std::array<ImVec2, 3>& v, float radius, std::vector<ImVec2>* out) {
  constexpr int kArcSteps = 5;
  out->clear();
  for (int i = 0; i < 3; ++i) {
    const glm::vec2 p(v[(i + 2) % 3].x, v[(i + 2) % 3].y), c(v[i].x, v[i].y),
        n(v[(i + 1) % 3].x, v[(i + 1) % 3].y);
    const glm::vec2 toP = glm::normalize(p - c), toN = glm::normalize(n - c);
    const float halfAngle = 0.5f * std::acos(std::clamp(glm::dot(toP, toN), -1.0f, 1.0f));
    const glm::vec2 centre =
        c + glm::normalize(toP + toN) * (radius / std::sin(halfAngle));
    const float along = radius / std::tan(halfAngle);  // Corner to tangent point.
    const glm::vec2 t0 = c + toP * along, t1 = c + toN * along;
    const float a0 = std::atan2(t0.y - centre.y, t0.x - centre.x);
    float a1 = std::atan2(t1.y - centre.y, t1.x - centre.x);
    while (a1 - a0 > 3.14159265f) a1 -= 6.2831853f;
    while (a1 - a0 < -3.14159265f) a1 += 6.2831853f;
    for (int k = 0; k <= kArcSteps; ++k) {
      const float a = a0 + (a1 - a0) * static_cast<float>(k) / kArcSteps;
      out->push_back(ImVec2(centre.x + radius * std::cos(a), centre.y + radius * std::sin(a)));
    }
  }
}

// X'd tracker rectangle of a dead figure: the frame and corner brackets of
// a confirmed box plus both diagonals, in the steady pending green.
void DrawDeadMark(ImDrawList* dl, const ImVec2& mn, const ImVec2& mx, ImU32 color) {
  dl->AddRect(mn, mx, color, 0.0f, 0, 1.0f);
  DrawTrackerBrackets(dl, mn, mx, color, 2.0f);
  dl->AddLine(mn, mx, color, 1.5f);
  dl->AddLine(ImVec2(mx.x, mn.y), ImVec2(mn.x, mx.y), color, 1.5f);
}

}  // namespace

void DrawDeadFigureMarks(const GameLogic& game, Team team, const PaneRect& rect,
                         int windowHeight, const gfx::OrbitCamera& camera,
                         const tactics::TeamVisibility* visibility) {
  const ImVec2 clipMin(static_cast<float>(rect.x), 0.0f);
  const ImVec2 clipMax(static_cast<float>(rect.x + rect.width), static_cast<float>(windowHeight));
  const ImU32 color = TrackerColors(0.85f, /*overScene=*/true).pending;
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  dl->PushClipRect(clipMin, clipMax, true);
  const ImU32 shadow = TrackerColors(1.0f, /*overScene=*/true).tagBg;
  for (const GameLogic::DeadMark& mark : game.DeadMarks(team, visibility)) {
    const Unit* unit = game.FindUnit(mark.unitId);
    std::vector<tactics::BodyShape> shapes = mark.shapes;
    if (shapes.empty() && unit) {  // No body locator installed: pose it here.
      Unit body = *unit;
      body.position = mark.position;
      shapes = gfx::FigureShapes(body);
    }
    glm::vec2 mn, mx;
    if (!TrackerRectAround(shapes, camera, rect, windowHeight, &mn, &mx)) continue;
    DrawDeadMark(dl, ImVec2(mn.x, mn.y), ImVec2(mx.x, mx.y), color);
    if (unit && unit->team == team) {
      DrawSquadNumber(dl, ImVec2(mn.x, mn.y), SquadNumber(game.GetScene().units, *unit), color,
                      shadow);
    }
  }
  dl->PopClipRect();
}

namespace {

// Where the warning triangle goes above a box whose top edge is `boxTop` and
// whose horizontal middle is `cx`: centred, its base just clear of the box,
// pinned to the pane edge when off-pane, on whole pixels.
glm::vec2 WarningCenterAbove(float cx, float boxTop, const PaneRect& rect, int windowHeight) {
  const float halfW = kWarningWidth * 0.5f, halfH = kWarningHeight * 0.5f;
  float cy = boxTop - kWarningGap - halfH;
  // Off-pane: pinned to the pane edge, whole icon inside.
  constexpr float kInset = 2.0f;
  cx = std::clamp(cx, static_cast<float>(rect.x) + halfW + kInset,
                  static_cast<float>(rect.x + rect.width) - halfW - kInset);
  cy = std::clamp(cy, halfH + kInset, static_cast<float>(windowHeight) - halfH - kInset);
  // Whole-pixel edges, so the cutout lands on exact pixel columns/rows.
  return glm::vec2(std::round(cx - halfW) + halfW, std::round(cy - halfH) + halfH);
}

// The warning triangle itself, centred at `c` (from WarningCenterAbove).
void DrawWarningIcon(ImDrawList* dl, const glm::vec2& c, ImU32 fill) {
  std::vector<ImVec2> outline;
  // Pixel grid of the icon: whole-pixel left/top edges (see
  // OpponentWarningCenter), odd width so the 3 px bar is truly centred.
  const float left = c.x - kWarningWidth * 0.5f, top = c.y - kWarningHeight * 0.5f;
  const float right = left + kWarningWidth, bottom = top + kWarningHeight;
  RoundedTriangle({ImVec2(c.x, top), ImVec2(right, bottom), ImVec2(left, bottom)},
                  kWarningCorner, &outline);
  // The "!" is a see-through cutout: the triangle is filled through clip
  // rects that leave out the bar (rows 8-14) and the dot (rows 17-19) of
  // the centre 3 px column, so the scene shows through.
  const float bar0 = c.x - 1.5f, bar1 = c.x + 1.5f;
  const float m = 2.0f;  // AA fringe margin around the outline.
  const ImVec4 pieces[] = {
      {left - m, top - m, bar0, bottom + m},     // Left of the "!".
      {bar1, top - m, right + m, bottom + m},    // Right of it.
      {bar0, top - m, bar1, top + 8.0f},         // Above the bar.
      {bar0, top + 15.0f, bar1, top + 17.0f},    // Between bar and dot.
      {bar0, top + 20.0f, bar1, bottom + m},     // Below the dot.
  };
  for (const ImVec4& r : pieces) {
    dl->PushClipRect(ImVec2(r.x, r.y), ImVec2(r.z, r.w), true);
    dl->AddConvexPolyFilled(outline.data(), static_cast<int>(outline.size()), fill);
    dl->PopClipRect();
  }
}

}  // namespace

bool OpponentWarningCenter(const glm::vec3& position, const PaneRect& rect, int windowHeight,
                           const gfx::OrbitCamera& camera, glm::vec2* center) {
  ImVec2 mn, mx;
  if (!StandingBoxAt(position, camera, rect, windowHeight, &mn, &mx)) return false;
  constexpr float kBoxPad = 4.0f;  // The tracker's framing (FigureTrackerRect).
  *center = WarningCenterAbove(0.5f * (mn.x + mx.x), mn.y - kBoxPad, rect, windowHeight);
  return true;
}

void DrawOpponentWarnings(const GameLogic& game, Team team, const PaneRect& rect,
                          int windowHeight, const gfx::OrbitCamera& camera,
                          const tactics::TeamVisibility* visibility) {
  const ImVec2 clipMin(static_cast<float>(rect.x), 0.0f);
  const ImVec2 clipMax(static_cast<float>(rect.x + rect.width), static_cast<float>(windowHeight));
  const TrackerPalette pal = TrackerColors(1.0f, /*overScene=*/true);
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  dl->PushClipRect(clipMin, clipMax, true);
  for (const auto& w : game.OpponentWarnings(team, visibility)) {
    glm::vec2 c;
    if (!OpponentWarningCenter(w.position, rect, windowHeight, camera, &c)) continue;
    // One solid shape in the confirmed tracker green (shared palette, so the
    // thermal/light-scene variants follow), faded with the marker.
    const float alpha =
        static_cast<float>((pal.confirmed >> IM_COL32_A_SHIFT) & 0xFF) * w.alpha;
    DrawWarningIcon(dl, c,
                    (pal.confirmed & ~IM_COL32_A_MASK) |
                        (static_cast<ImU32>(alpha) << IM_COL32_A_SHIFT));
  }
  dl->PopClipRect();
}

bool GrenadeMarkerRect(const glm::vec3& position, const PaneRect& rect, int windowHeight,
                       const gfx::OrbitCamera& camera, glm::vec2* outMin, glm::vec2* outMax) {
  tactics::BodyShape sphere;
  sphere.rounded = true;
  sphere.model = glm::scale(glm::translate(glm::mat4(1.0f), position),
                            glm::vec3(tactics::constants::kGrenadeRadius));
  ImVec2 mn, mx;
  if (!ShapesScreenBounds({sphere}, camera, rect, windowHeight, &mn, &mx)) return false;
  // One side for both axes (perspective stretches an off-axis sphere a
  // little), never so small that the corner brackets close into a frame.
  constexpr float kBoxPad = 4.0f, kMinSide = 12.0f;
  const float side =
      std::max(kMinSide, std::ceil(std::max(mx.x - mn.x, mx.y - mn.y) + 2.0f * kBoxPad));
  outMin->x = std::floor(0.5f * (mn.x + mx.x - side)) + 0.5f;
  outMin->y = std::floor(0.5f * (mn.y + mx.y - side)) + 0.5f;
  *outMax = *outMin + glm::vec2(side);
  return outMax->x >= static_cast<float>(rect.x) &&
         outMin->x <= static_cast<float>(rect.x + rect.width) && outMax->y >= 0.0f &&
         outMin->y <= static_cast<float>(windowHeight);
}

glm::vec2 GrenadeWarningCenter(const glm::vec2& boxMin, const glm::vec2& boxMax,
                               const PaneRect& rect, int windowHeight) {
  return WarningCenterAbove(0.5f * (boxMin.x + boxMax.x), boxMin.y, rect, windowHeight);
}

void DrawGrenadeMarkers(const GameLogic& game, Team team, const PaneRect& rect,
                        int windowHeight, const gfx::OrbitCamera& camera,
                        const tactics::TeamVisibility* visibility) {
  const ImVec2 clipMin(static_cast<float>(rect.x), 0.0f);
  const ImVec2 clipMax(static_cast<float>(rect.x + rect.width), static_cast<float>(windowHeight));
  const TrackerPalette pal = TrackerColors(1.0f, /*overScene=*/true);
  ImDrawList* dl = ImGui::GetBackgroundDrawList();
  dl->PushClipRect(clipMin, clipMax, true);
  for (const auto& g : game.GrenadeMarkers(team, visibility != nullptr)) {
    glm::vec2 mn, mx;
    if (!GrenadeMarkerRect(g.position, rect, windowHeight, camera, &mn, &mx)) continue;
    DrawTrackerBrackets(dl, ImVec2(mn.x, mn.y), ImVec2(mx.x, mx.y), pal.confirmed, 2.0f,
                        /*minLeg=*/3.0f);
    if (g.warning) {
      DrawWarningIcon(dl, GrenadeWarningCenter(mn, mx, rect, windowHeight), pal.confirmed);
    }
  }
  dl->PopClipRect();
}

int StyleStackDepth() {
  const ImGuiContext* ctx = ImGui::GetCurrentContext();
  return ctx ? ctx->ColorStack.Size + ctx->StyleVarStack.Size : 0;
}

SquadPanelActions DrawSquadPanel(const GameLogic& game, Team team, bool planning,
                                 const PaneRect& rect, int windowHeight,
                                 std::optional<bool> forceCollapsed,
                                 std::optional<int> forceHoverUnit, double time,
                                 SquadPanelLayout* layout) {
  SquadPanelActions actions;
  if (layout) *layout = SquadPanelLayout{};
  // Cards in stable unit-id order, so a figure keeps its slot when others die.
  std::vector<const Unit*> squad;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team) squad.push_back(&unit);
  }
  std::sort(squad.begin(), squad.end(),
            [](const Unit* a, const Unit* b) { return a->id < b->id; });
  if (squad.empty()) return actions;

  const auto selectedId = game.SelectedUnitId();
  int aliveCount = 0;
  for (const Unit* unit : squad) aliveCount += unit->alive ? 1 : 0;

  // Phase tag in the title: the planning HUD (cards with live order rows)
  // and the real-time HUD (cards only) read as distinct states at a glance.
  const char* phase = planning                                  ? "PLANNING"
                      : game.Mode() == InputMode::Executing     ? "LIVE"
                      : game.Mode() == InputMode::GameOver      ? "ENDED"
                                                                : "STANDBY";

  // Bottom-left, lifted above the turn-timeline strip (bottom-center, ~90 px
  // tall) so the two never overlap; the pane team label keeps the corner.
  // A titled window with the stock collapse arrow, like the Round panel --
  // the collapsed title bar is the space saver on small/touch screens. The
  // `###` id keeps the collapse state across title changes.
  ImGui::SetNextWindowPos(ImVec2(rect.x + 10.0f, windowHeight - 96.0f), ImGuiCond_Always,
                          ImVec2(0.0f, 1.0f));
  if (forceCollapsed) ImGui::SetNextWindowCollapsed(*forceCollapsed, ImGuiCond_Always);
  char title[64];
  std::snprintf(title, sizeof(title), "Squad %d/%d  [%s]###Squad%s", aliveCount,
                static_cast<int>(squad.size()), phase, TeamName(team));
  if (!ImGui::Begin(title, nullptr,
                    ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                        ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoScrollbar)) {
    if (layout) layout->collapsed = true;
    ImGui::End();
    return actions;
  }

  const bool thermal = g_thermalHudStyle;
  // Fixed card geometry (the doodle on PR #426): HP bar across the top, the
  // full-body portrait filling the middle with the squad number top-left and the weapon
  // glyph bottom-right, and one row of order icons along the bottom. Every
  // card is this size all game long -- whatever the phase, the figure's
  // state or the selected figure's mode.
  constexpr float kPad = 4.0f;
  constexpr float kSlot = 24.0f;     // Order icon button side.
  constexpr float kSlotGap = 4.0f;
  constexpr float kRowPitch = kSlot + kSlotGap;
  constexpr int kSlots = 4;          // Slots per row: row 1 Move, Shoot, Throw; row 2 Peek L/over/R, Pass.
  constexpr float kCardWidth = 2.0f * kPad + kSlots * kSlot + (kSlots - 1) * kSlotGap;
  constexpr float kBarTop = 4.0f, kBarHeight = 5.0f;
  constexpr float kPhotoTop = kBarTop + kBarHeight + 3.0f;
  constexpr float kPhotoHeight = 70.0f;
  constexpr float kRowTop = kPhotoTop + kPhotoHeight + 4.0f;
  // Turn budget (issue #399) under the order rows: a "x.x / 5 s" readout,
  // then the 5 s bar, then room for a second row that takes any overflow.
  const float kBudgetTextTop = kRowTop + 2.0f * kSlot + kSlotGap + 3.0f;
  const float kBudgetBarTop = kBudgetTextTop + ImGui::GetTextLineHeight() + 1.0f;
  constexpr float kBudgetBarHeight = 7.0f;
  constexpr float kBudgetRowPitch = kBudgetBarHeight + 3.0f;
  const float kCardHeight = kBudgetBarTop + kBudgetRowPitch + kBudgetBarHeight + kPad + 2.0f;

  const ImU32 cardBg = thermal ? IM_COL32(8, 42, 16, 200) : IM_COL32(35, 35, 45, 200);
  const ImU32 photoBg = thermal ? IM_COL32(4, 24, 10, 255) : IM_COL32(20, 20, 28, 255);
  const ImU32 bright = thermal ? IM_COL32(110, 255, 130, 255) : IM_COL32(235, 235, 245, 255);
  const ImU32 dim = thermal ? IM_COL32(60, 110, 70, 255) : IM_COL32(110, 110, 125, 255);
  const ImU32 faint = thermal ? IM_COL32(45, 90, 55, 255) : IM_COL32(80, 80, 95, 255);

  for (size_t i = 0; i < squad.size(); ++i) {
    const Unit& unit = *squad[i];
    const bool isSelected = selectedId && *selectedId == unit.id;
    ImGui::PushID(unit.id);
    ImGui::BeginGroup();

    const ImVec2 top = ImGui::GetCursorScreenPos();
    const ImVec2 bottom(top.x + kCardWidth, top.y + kCardHeight);
    ImDrawList* dl = ImGui::GetWindowDrawList();
    // The card body above the order row -- HP bar, portrait, number, weapon --
    // is one invisible button: a click/tap focuses the figure (dead ones
    // included: focus the corpse), and hovering it puts the tracker box on
    // the figure.
    if (ImGui::InvisibleButton("card", ImVec2(kCardWidth, kRowTop))) {
      actions.card = SquadCardAction{unit.id, SquadCardAction::Kind::Focus, 0};
    }
    SquadPanelLayout::Card* layoutCard = nullptr;
    if (layout) {
      layout->cards.push_back(
          {unit.id, glm::vec2(top.x, top.y), glm::vec2(top.x + kCardWidth, top.y + kRowTop), {}});
      layoutCard = &layout->cards.back();
    }
    const bool hovered =
        ImGui::IsItemHovered() || (forceHoverUnit && *forceHoverUnit == unit.id);
    // Dead card: greyed everywhere (dim portrait/text/icon, empty HP bar).
    const ImU32 ink = unit.alive ? bright : dim;
    dl->AddRectFilled(top, bottom, cardBg);
    // Card frame mirrors the figure's tracker state (DrawFigureTracker):
    // pending = dim pulsing green, selected = bright marching dashes,
    // confirmed = solid steady green. A dead card keeps a plain dim frame.
    if (!unit.alive) {
      dl->AddRect(top, bottom, dim, 0.0f, 0, 1.0f);
    } else {
      const FigureTrackerState state = TrackerStateFor(game, unit, planning);
      const TrackerPalette pal =
          TrackerColors(hovered ? 1.0f : PendingPulse(planning, time));
      switch (state) {
        case FigureTrackerState::Pending:
          dl->AddRect(top, bottom, pal.pending, 0.0f, 0, 1.0f);
          break;
        case FigureTrackerState::Selected:
          DrawMarchingRect(dl, ImVec2(top.x + 1.0f, top.y + 1.0f),
                           ImVec2(bottom.x - 1.0f, bottom.y - 1.0f), pal.selected, 2.0f,
                           MarchPhase(time));
          break;
        case FigureTrackerState::Confirmed:
          dl->AddRect(top, bottom, pal.confirmed, 0.0f, 0, 2.0f);
          break;
      }
    }
    // HP bar across the top. Figures currently have binary health (alive or
    // down), so the bar is full or empty; a future HP stat slots in as the
    // fill fraction.
    const ImVec2 barMin(top.x + kPad, top.y + kBarTop);
    const ImVec2 barMax(bottom.x - kPad, top.y + kBarTop + kBarHeight);
    dl->AddRectFilled(barMin, barMax,
                      thermal ? IM_COL32(25, 60, 32, 255) : IM_COL32(55, 55, 65, 255));
    if (unit.alive) dl->AddRectFilled(barMin, barMax, IM_COL32(70, 220, 90, 230));
    dl->AddRect(barMin, barMax, ink);
    // Full-body portrait, from the figure's own model.
    const ImVec2 photoMin(top.x + kPad, top.y + kPhotoTop);
    const ImVec2 photoMax(bottom.x - kPad, top.y + kPhotoTop + kPhotoHeight);
    dl->AddRectFilled(photoMin, photoMax, photoBg);
    dl->PushClipRect(photoMin, photoMax, true);
    DrawFigurePortrait(dl, unit, photoMin, photoMax, unit.alive ? ink : faint, faint, photoBg);
    dl->PopClipRect();
    dl->AddRect(photoMin, photoMax, unit.alive ? dim : faint);
    if (!unit.alive) {
      // KIA: struck through.
      dl->AddLine(photoMin, photoMax, dim, 1.0f);
      dl->AddLine(ImVec2(photoMax.x, photoMin.y), ImVec2(photoMin.x, photoMax.y), dim, 1.0f);
    }
    // Squad number (stable 1-based slot) top-left, KIA tag under it; weapon
    // glyph bottom-right.
    char label[16];
    std::snprintf(label, sizeof(label), "#%d", static_cast<int>(i) + 1);
    dl->AddText(ImVec2(photoMin.x + 3.0f, photoMin.y + 2.0f), ink, label);
    if (!unit.alive) {
      dl->AddText(ImVec2(photoMin.x + 3.0f, photoMin.y + 2.0f + ImGui::GetTextLineHeight()),
                  ink, "KIA");
    }
    DrawWeaponIcon(dl, unit.weapon, ImVec2(photoMax.x - 3.0f - 30.0f, photoMax.y - 3.0f - 12.0f),
                   ImVec2(30.0f, 12.0f), ink);

    // Order rows: live only in planning, and only for a living figure. Built
    // from the figures' settled positions -- never recomputed while the
    // round plays out. Otherwise (the round playing out, or a dead figure)
    // the default rows stay on the card, greyed out. Unavailable orders are
    // greyed slots too. Row 1: Move, Shoot, Throw; row 2: Peek left, Peek
    // over, Peek right, Pass (every peek glyph is always shown).
    const ImVec2 rowMin(top.x + kPad, top.y + kRowTop);
    auto SlotPos = [&](int row, int col) {
      return ImVec2(rowMin.x + col * kRowPitch, rowMin.y + row * kRowPitch);
    };
    using K = SquadCardAction::Kind;
    // The figure awaiting a move destination / shoot target keeps the
    // default row, greyed out: confirming and cancelling live in the
    // in-world flow (floating action menu, placed-target confirm, keys),
    // not on the card.
    const bool awaitingTarget = isSelected && (game.Mode() == InputMode::AwaitingMoveDestination ||
                                               game.Mode() == InputMode::AwaitingShootTarget);
    if (!(planning && unit.alive) || awaitingTarget) {
      ImGui::BeginDisabled();
      const OrderIcon defaults[2][4] = {
          {OrderIcon::Move, OrderIcon::Shoot, OrderIcon::Throw, OrderIcon::Move},
          {OrderIcon::PeekLeft, OrderIcon::PeekOver, OrderIcon::PeekRight, OrderIcon::Pass}};
      for (int row = 0; row < 2; ++row) {
        for (int col = 0; col < (row == 0 ? 3 : 4); ++col) {
          ImGui::SetCursorScreenPos(SlotPos(row, col));
          OrderIconButton(defaults[row][col], kSlot);
        }
      }
      ImGui::EndDisabled();
    } else {
      auto Slot = [&](OrderIcon icon, bool enabled, K kind, int row, int col, int peekSide = 0) {
        const ImVec2 at = SlotPos(row, col);
        ImGui::SetCursorScreenPos(at);
        ImGui::BeginDisabled(!enabled);
        const bool pressed = OrderIconButton(icon, kSlot);
        ImGui::EndDisabled();
        if (pressed) actions.card = SquadCardAction{unit.id, kind, peekSide};
        if (layoutCard && enabled) {
          layoutCard->orders.push_back(
              {kind, peekSide, glm::vec2(at.x, at.y), glm::vec2(at.x + kSlot, at.y + kSlot)});
        }
        return pressed;
      };
      Slot(OrderIcon::Move, true, K::Move, 0, 0);
      Slot(OrderIcon::Shoot, true, K::Shoot, 0, 1);
      Slot(OrderIcon::Throw, unit.grenades > 0, K::Throw, 0, 2);
      const std::vector<tactics::PeekOption> peeks =
          tactics::PeekOptions(game.SightObstacles(), unit.position);
      int col = 0;
      for (int side : {0, tactics::kPeekOver, 1}) {
        const bool open = std::any_of(peeks.begin(), peeks.end(),
                                      [&](const tactics::PeekOption& o) { return o.side == side; });
        Slot(PeekIcon(side), open, K::Peek, 1, col++, side);
      }
      Slot(OrderIcon::Pass, true, K::Pass, 1, 3);
    }
    // Turn budget: readout + bar under the order rows.
    {
      const ImVec2 bMin(top.x + kPad, top.y + kBudgetBarTop);
      const ImVec2 bMax(bottom.x - kPad, bMin.y + kBudgetBarHeight);
      const float total = DrawCardBudget(
          dl, game, unit, bMin, bMax, kBudgetRowPitch,
          thermal ? IM_COL32(25, 60, 32, 255) : IM_COL32(40, 40, 48, 255),
          thermal ? IM_COL32(110, 255, 130, 230) : IM_COL32(80, 200, 110, 235),
          thermal ? IM_COL32(70, 170, 85, 160) : IM_COL32(80, 200, 110, 150), dim);
      char text[32];
      const ImU32 textColor = ink;
      if (!unit.alive) {
        std::snprintf(text, sizeof(text), "-- / 5 s");
      } else if (total > tactics::kTurnBudgetSeconds + tactics::kChainEpsilon) {
        std::snprintf(text, sizeof(text), "5.0 s +%.1f", total - tactics::kTurnBudgetSeconds);
      } else {
        std::snprintf(text, sizeof(text), "%.1f / 5 s", total);
      }
      dl->AddText(ImVec2(top.x + kPad, top.y + kBudgetTextTop), textColor, text);
    }
    // Reserve the whole card, whatever the row drew.
    ImGui::SetCursorScreenPos(ImVec2(top.x, top.y + kRowTop));
    ImGui::Dummy(ImVec2(kCardWidth, kCardHeight - kRowTop));
    ImGui::EndGroup();
    ImGui::PopID();
    if (i + 1 < squad.size()) ImGui::SameLine();
  }
  ImGui::End();
  return actions;
}
TimelineActions DrawTimeline(const tactics::TurnTimeline& timeline,
                             const tactics::TimelinePlayback& playback, Team team,
                             const PaneRect& rect, int windowHeight, HudLayout* layout) {
  TimelineActions actions;
  const auto& ticks = timeline.Ticks();
  if (ticks.empty()) return actions;  // No history yet (first frame).
  const int tickCount = static_cast<int>(ticks.size());

  const std::string suffix = std::string("##") + TeamName(team);
  auto Button = [&](const char* label) {
    const bool pressed = ImGui::Button(label);
    if (layout) {
      const ImVec2 mn = ImGui::GetItemRectMin();
      const ImVec2 mx = ImGui::GetItemRectMax();
      layout->buttons.emplace_back(label,
                                   glm::vec2((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f));
    }
    return pressed;
  };

  // Taller frames and a wide slider grab so the strip works with a finger,
  // not just a mouse pointer.
  ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(14.0f, 10.0f));
  ImGui::PushStyleVar(ImGuiStyleVar_GrabMinSize, 22.0f);
  // Bottom-centered, above the pane's bottom edge; auto-resize keeps it
  // narrow enough to leave the corners (team label, Round panel) free.
  ImGui::SetNextWindowPos(ImVec2(rect.x + rect.width * 0.5f, windowHeight - 10.0f),
                          ImGuiCond_Always, ImVec2(0.5f, 1.0f));
  ImGui::Begin(("Timeline" + suffix).c_str(), nullptr,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoTitleBar);

  const bool live = !playback.Active();
  // Play only makes sense from a replay position (live has nothing ahead).
  ImGui::BeginDisabled(live || timeline.FrameCount() <= 1);
  if (Button(playback.Playing() ? "Pause" : "Play")) actions.togglePlay = true;
  ImGui::EndDisabled();

  // Half-speed toggle: pushed in while 0.5x is on (visible while playing).
  // Usable any time so the choice can be set before pressing Play.
  ImGui::SameLine();
  const bool half = playback.HalfSpeed();
  if (half) {
    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
  }
  if (Button("0.5x")) actions.toggleSpeed = true;
  if (half) ImGui::PopStyleColor(2);

  // Track: a line with a circle per turn boundary and a draggable handle.
  // Turns get equal widths (see below); the handle sits at the
  // right end while live.
  const float trackW = std::max(140.0f, std::min(static_cast<float>(rect.width) - 280.0f, 420.0f));
  const float trackH = 52.0f;
  const float pad = 14.0f;  // Room for end circles and the handle.
  ImGui::SameLine();
  const ImVec2 origin = ImGui::GetCursorScreenPos();
  ImGui::InvisibleButton(("##track" + suffix).c_str(), ImVec2(trackW, trackH));
  const bool dragging = ImGui::IsItemActive();
  const float x0 = origin.x + pad;
  const float x1 = origin.x + trackW - pad;
  const float lineY = origin.y + 18.0f;
  // Every turn gets an equal share of the track (rounds are the same length
  // in game terms, but a client may record them with different wall-clock
  // durations); frames sit proportionally to recorded time within their turn.
  // Frames after the last tick (a round in progress) form one trailing turn.
  const size_t frameCount = timeline.FrameCount();
  const bool hasTail = ticks.back().frame + 1 < frameCount;
  const int segments = std::max(1, (tickCount - 1) + (hasTail ? 1 : 0));
  auto SegStart = [&](int s) { return timeline.FrameTime(ticks[s].frame); };
  auto SegEnd = [&](int s) {
    return s + 1 < tickCount ? timeline.FrameTime(ticks[s + 1].frame) : timeline.EndTime();
  };
  auto Norm = [&](size_t frame) {  // Frame index -> [0, 1] along the track.
    const int s = std::min(timeline.TickForFrame(frame), segments - 1);
    const float len = SegEnd(s) - SegStart(s);
    const float f = len > 0.0f ? (timeline.FrameTime(frame) - SegStart(s)) / len : 0.0f;
    return (static_cast<float>(s) + std::max(0.0f, std::min(f, 1.0f))) / segments;
  };
  auto FrameAtNorm = [&](float u) {
    const float pos = std::max(0.0f, std::min(u, 1.0f)) * segments;
    const int s = std::min(static_cast<int>(pos), segments - 1);
    return timeline.FrameAtTime(SegStart(s) + (pos - s) * (SegEnd(s) - SegStart(s)));
  };
  auto TickX = [&](int i) { return x0 + (x1 - x0) * std::min(float(i) / segments, 1.0f); };

  float handleX = live ? x1 : x0 + (x1 - x0) * Norm(playback.FrameIndex());
  if (dragging && frameCount > 1) {
    constexpr float kMagnetPx = 14.0f;
    float mx = std::max(x0, std::min(ImGui::GetIO().MousePos.x, x1));
    float best = kMagnetPx;
    float snapped = mx;
    for (int i = 0; i < tickCount; ++i) {
      const float d = std::fabs(TickX(i) - mx);
      if (d < best) {
        best = d;
        snapped = TickX(i);
      }
    }
    handleX = snapped;
    if (handleX >= x1 - 0.5f) {
      if (!live) actions.live = true;
      handleX = x1;
    } else {
      const size_t frame = FrameAtNorm((handleX - x0) / (x1 - x0));
      if (live || frame != playback.FrameIndex()) actions.seekFrame = frame;
    }
  }

  ImDrawList* dl = ImGui::GetWindowDrawList();
  const ImU32 lineCol = g_thermalHudStyle ? IM_COL32(85, 145, 95, 200)
                                         : IM_COL32(200, 200, 210, 200);
  const ImU32 playedCol = g_thermalHudStyle ? IM_COL32(110, 255, 130, 255)
                                           : IM_COL32(110, 190, 255, 255);
  const ImU32 tickCol = g_thermalHudStyle ? IM_COL32(140, 255, 155, 255)
                                         : IM_COL32(235, 235, 245, 255);
  const ImU32 unplayedCol = g_thermalHudStyle ? IM_COL32(40, 70, 45, 255)
                                             : IM_COL32(60, 60, 70, 255);
  dl->AddLine(ImVec2(x0, lineY), ImVec2(x1, lineY), lineCol, 3.0f);
  dl->AddLine(ImVec2(x0, lineY), ImVec2(handleX, lineY), playedCol, 3.0f);
  for (int i = 0; i < tickCount; ++i) {
    const float tx = TickX(i);
    dl->AddCircleFilled(ImVec2(tx, lineY), 6.0f,
                        tx <= handleX + 0.5f ? playedCol : unplayedCol);
    dl->AddCircle(ImVec2(tx, lineY), 6.0f, tickCol, 0, 2.0f);
    const char* label = ticks[i].label.c_str();
    const ImVec2 ts = ImGui::CalcTextSize(label);
    dl->AddText(ImVec2(tx - ts.x * 0.5f, lineY + 12.0f),
                g_thermalHudStyle ? tickCol : IM_COL32(230, 230, 240, 230), label);
  }
  dl->AddCircleFilled(ImVec2(handleX, lineY), 10.0f,
                      g_thermalHudStyle ? tickCol :
                      dragging ? IM_COL32(255, 255, 255, 255) : IM_COL32(245, 245, 250, 255));
  dl->AddCircle(ImVec2(handleX, lineY), 10.0f, playedCol, 0, 3.0f);

  // Live toggle: pushed in while the live game is showing; pressing it while
  // replaying returns to live (and it stays pushed in -- it is a lock).
  ImGui::SameLine();
  if (live) {
    ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
    ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
  }
  if (Button("Live") && !live) actions.live = true;
  if (live) ImGui::PopStyleColor(2);

  ImGui::End();
  ImGui::PopStyleVar(2);
  return actions;
}

void DrawDebugPanel(gfx::RenderDebugOptions& debug, int& aoQualityPreset, bool& lightingReset,
                    bool& darkMode,
                    bool& showFps, bool& showRotationDome, bool& showServerMemory,
                    float fps, float frameMs,
                    float fovMs, const gfx::RenderFrameStats& stats, BombPanelState* bomb,
                    float top,
                    std::optional<size_t> wasmHeapBytes) {
  bool& disableFov = debug.disableFov;
  bool& coverView = debug.coverView;
  bool& disableShadows = debug.disableShadows;
  bool& thermal = debug.thermal;
  bool& thermalBlackHot = debug.thermalBlackHot;
  float& thermalFovAlpha = debug.thermalFovAlpha;
  float& whiteHotGray = debug.thermalWhiteHotGray;
  float& whiteHotContrast = debug.thermalWhiteHotContrast;
  float& aoRadius = debug.thermalAo.radius;
  float& aoStrength = debug.thermalAo.strength;
  int& aoQuality = debug.thermalAo.quality;
  int& aoSoftness = debug.thermalAo.softness;
  gfx::VoxelAoSettings& voxelAo = debug.voxelAo;
  gfx::LightingSettings& lighting = debug.lighting;
  float& shadowVisibility = debug.thermalShadowVisibility;
  float& shadowDarkness = debug.thermalShadowDarkness;
  bool& disableOcclusionFade = debug.disableOcclusionFade;
  bool& npr = debug.npr;
  gfx::NprSettings& nprSettings = debug.nprSettings;
  ImGui::SetNextWindowPos(ImVec2(10.0f, top), ImGuiCond_Always);
  // Once per run (not FirstUseEver) so a saved imgui.ini can't reopen it at startup.
  ImGui::SetNextWindowCollapsed(true, ImGuiCond_Once);
  // Two columns keep it short; still cap it to the space below `top` (small
  // windows / mobile) and scroll past that.
  const float maxHeight = std::max(ImGui::GetIO().DisplaySize.y - top - 10.0f, 120.0f);
  ImGui::SetNextWindowSizeConstraints(ImVec2(0.0f, 0.0f), ImVec2(FLT_MAX, maxHeight));
  ImGui::Begin("Debug", nullptr,
               ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove);
  // Functional (gameplay/tools/stats) on the left, visual (look) on the right.
  if (!ImGui::BeginTable("##debug_columns", 2,
                         ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_BordersInnerV)) {
    ImGui::End();
    return;
  }
  ImGui::TableNextColumn();
  ImGui::TextDisabled("Functional");
  ImGui::Checkbox("Disable FOV cones", &disableFov);
  ImGui::Checkbox("Cover view", &coverView);
  ImGui::Checkbox("Disable occlusion fade", &disableOcclusionFade);
  // Debug bomb (issue #350): a movable explosive for exercising the
  // destructible world. Its position is typed / dragged as world coordinates
  // (a marker in the 3D view shows where that is once placed); Detonate
  // blows it immediately, Arm schedules it for `armAt` seconds into the next
  // committed round (recorded in the world log, so replays agree).
  if (bomb && ImGui::CollapsingHeader("Debug bomb")) {
    bool edited = false;
    ImGui::SetNextItemWidth(190.0f);
    edited |= ImGui::DragFloat3("X / Y / Z", &bomb->position.x, 0.05f, 0.0f, 0.0f, "%.2f");
    if (ImGui::Button("Put on ground")) bomb->requestGround = true;
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Y = 1 m above the ground at X / Z");
    ImGui::SetNextItemWidth(130.0f);
    edited |= ImGui::SliderFloat("Blast radius", &bomb->radius, 0.5f, 10.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    edited |= ImGui::SliderFloat("Blast impulse", &bomb->impulse, 0.0f, 6.0f, "%.2fx");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Scales debris launch velocity (1 = stock)");
    if (!bomb->placed) {
      if (ImGui::Button("Place")) bomb->requestPlace = true;
    } else {
      if (edited) bomb->requestPlace = true;  // Moves / resizes the placed bomb live.
      if (ImGui::Button("Detonate now")) bomb->requestDetonate = true;
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Round time", &bomb->armAt, 0.0f, tactics::constants::kRoundDuration,
                         "%.1f s");
      ImGui::SameLine();
      if (ImGui::Button("Arm")) bomb->requestArm = true;
      if (bomb->armed) ImGui::TextUnformatted("Armed: goes off in the next round");
    }
  }
  // Grenade blast: thrown grenades kill and fracture like the bomb; these
  // tune how far the blast reaches and how hard the debris is thrown.
  if (bomb && ImGui::CollapsingHeader("Grenade blast")) {
    bool edited = false;
    ImGui::SetNextItemWidth(130.0f);
    edited |= ImGui::SliderFloat("Grenade radius", &bomb->grenadeRadius, 0.5f, 10.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    edited |= ImGui::SliderFloat("Grenade impulse", &bomb->grenadeImpulse, 0.0f, 6.0f, "%.2fx");
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("Scales debris launch velocity (1 = stock)");
    if (edited) bomb->grenadeEdited = true;
  }
  // Debug grenade: launched from the camera along its view when the round is
  // committed (never earlier -- the world is frozen while planning), flies
  // unlimited range, explodes on first contact with anything.
  if (bomb && ImGui::CollapsingHeader("Debug grenade")) {
    if (ImGui::Button(bomb->aimingCameraGrenade ? "Cancel aiming" : "Throw from camera...")) {
      bomb->requestCameraGrenade = true;
    }
    if (ImGui::IsItemHovered()) {
      ImGui::SetTooltip("Then click anywhere on the map to pick the landing point.\n"
                        "Launches from the camera on Commit, explodes on first contact.");
    }
    if (bomb->aimingCameraGrenade) ImGui::TextUnformatted("Click the map to place it (Esc cancels)");
    if (bomb->queuedCameraGrenades > 0) {
      ImGui::Text("%d queued: launches on commit", bomb->queuedCameraGrenades);
    }
  }
  ImGui::Checkbox("Rotation dome", &showRotationDome);
  ImGui::Checkbox("Server memory graph", &showServerMemory);
  ImGui::Checkbox("Show FPS", &showFps);
  if (showFps) ImGui::Text("%.1f FPS (%.2f ms)", fps, frameMs);
  ImGui::Text("Draw calls: %d", stats.drawCalls);
  ImGui::Text("Triangles: %lld", stats.triangles);
  ImGui::Text("Vertices: %lld", stats.vertices);
  ImGui::Text("FOV cones: %.2f ms", fovMs);
  if (wasmHeapBytes) {
    ImGui::Text("WASM heap: %.1f MiB", static_cast<double>(*wasmHeapBytes) / (1024.0 * 1024.0));
  } else {
    ImGui::TextUnformatted("WASM heap: N/A (native)");
  }

  ImGui::TableNextColumn();
  ImGui::TextDisabled("Visual");
  ImGui::Checkbox("Disable shadows", &disableShadows);
  ImGui::Checkbox("Diorama", &debug.diorama);
  if (debug.diorama) {
    auto& settings = debug.dioramaSettings;
    ImGui::PushItemWidth(130.0f);
    int mode = settings.screenBand ? 1 : 0;
    if (ImGui::Combo("Focus mode", &mode, "Depth\0Screen band\0")) settings.screenBand = mode == 1;
    if (settings.screenBand) {
      ImGui::SliderFloat("Band width", &settings.screenBandWidth, 0.0f, 1.0f, "%.2f");
    } else {
      ImGui::SliderFloat("Focus offset", &settings.focusOffset, -30.0f, 30.0f, "%.1f m");
      ImGui::SliderFloat("Band width", &settings.bandWidth, 0.0f, 30.0f, "%.1f m");
    }
    ImGui::SliderFloat("Max blur px", &settings.maxBlurPx, 0.0f, 12.0f, "%.1f");
    ImGui::SliderFloat("Vignette strength", &settings.vignetteStrength, 0.0f, 1.0f, "%.2f");
    ImGui::SliderFloat("Vignette radius", &settings.vignetteRadius, 0.0f, 1.0f, "%.2f");
    ImGui::SliderFloat("Vignette softness", &settings.vignetteSoftness, 0.01f, 1.0f, "%.2f");
    ImGui::PopItemWidth();
  }
  // Soft block-edge bevel (issue #448), in both the normal and the AO view;
  // on by default via the AO quality presets. Off = legacy hard cube edges.
  ImGui::Checkbox("Edge bevel", &lighting.bevel);
  if (lighting.bevel) {
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Bevel radius", &lighting.bevelRadius, 0.0f, 0.25f, "%.2f m");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Bevel strength", &lighting.bevelStrength, 0.0f, 1.0f, "%.2f");
  }
  ImGui::Checkbox("AO", &thermal);
  if (thermal) {
    // Polarity toggle, like the white-hot/black-hot switch on a real FLIR.
    ImGui::SameLine();
    ImGui::Checkbox("Black hot", &thermalBlackHot);
    // Look profile: the caller applies its parameter set (polarity, tones,
    // AO, outlines) when this flips; the sliders below then tune from there.
    ImGui::Checkbox("Dark mode", &darkMode);
    // Team FOV tint opacity over the thermal world (normal view: 0.15).
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("FOV opacity", &thermalFovAlpha, 0.0f, 1.0f, "%.2f");
    if (!thermalBlackHot) {
      // White-hot tone tuning: overall gray level and tonal spread.
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Gray level", &whiteHotGray, -0.30f, 0.30f, "%.2f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Gray contrast", &whiteHotContrast, 0.0f, 2.0f, "%.2f");
    }
    // Sun shadows under the AO view (PR #448 review): visibility 0 = off.
    if (!disableShadows) {
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Shadow visibility", &shadowVisibility, 0.0f, 1.0f, "%.2f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Shadow darkness", &shadowDarkness, 0.0f, 1.0f, "%.2f");
    }
    // Contact-shading tuning: radius is the world-space reach of the
    // shadow, strength its darkness, quality the samples per ray, softness
    // the blur half-width.
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("AO radius", &aoRadius, 0.5f, 6.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("AO strength", &aoStrength, 0.0f, 10.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderInt("AO quality", &aoQuality, 1, 20);
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderInt("AO softness", &aoSoftness, 0, 10);
    // Voxel AO (issue #447): preset combo plus the per-knob tunables. The
    // caller re-applies the preset's parameter set when the combo changes;
    // a slider moved afterwards tunes from there.
    ImGui::SetNextItemWidth(130.0f);
    const char* aoPresets[] = {"Off (SSAO only)", "Mobile", "Desktop", "Ultra"};
    aoQualityPreset = std::clamp(aoQualityPreset, 0, 3);
    ImGui::Combo("AO preset", &aoQualityPreset, aoPresets, 4);
    // Restore the active preset's whole look (lighting, voxel AO, contact
    // AO, shadow sliders); edits made since are kept per preset otherwise.
    if (ImGui::Button("Reset to preset")) lightingReset = true;
    // Soft lighting (PR #448 follow-up): hemisphere ambient and the knobs
    // layered on it. Hemisphere off = the legacy flat-tone look; the other
    // sliders then have nothing to act on and are hidden.
    ImGui::Checkbox("Hemisphere light", &lighting.hemisphere);
    if (lighting.hemisphere) {
      ImGui::ColorEdit3("Sky color", &lighting.skyColor.x, ImGuiColorEditFlags_NoInputs);
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Ambient intensity", &lighting.ambientIntensity, 0.0f, 2.0f, "%.2f");
      ImGui::ColorEdit3("Ground color", &lighting.groundColor.x, ImGuiColorEditFlags_NoInputs);
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Sun intensity", &lighting.sunIntensity, 0.0f, 1.5f, "%.2f");
      // 1 = AO darkens only the ambient share of a pixel's light (sunlit
      // surfaces keep their light); 0 = the legacy whole-pixel darkening.
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("AO ambient only", &lighting.aoAmbientOnly, 0.0f, 1.0f, "%.2f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Albedo variation", &lighting.albedoVariation, 0.0f, 1.0f, "%.2f");
      ImGui::Checkbox("Colored bounce", &lighting.colorBounce);
      if (lighting.colorBounce) {
        ImGui::SetNextItemWidth(130.0f);
        ImGui::SliderFloat("Bounce strength", &lighting.colorBounceStrength, 0.0f, 2.0f, "%.2f");
      }
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Exposure", &lighting.exposure, 0.5f, 2.0f, "%.2f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Contrast", &lighting.contrast, 0.5f, 2.0f, "%.2f");
    }
    ImGui::Checkbox("Voxel AO", &voxelAo.enabled);
    if (voxelAo.enabled) {
      ImGui::SameLine();
      ImGui::Checkbox("SSAO", &voxelAo.ssao);
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderInt("Voxel rays", &voxelAo.rayCount, 4, 160);
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Voxel reach", &voxelAo.maxDistance, 2.0f, 48.0f, "%.0f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Voxel size", &voxelAo.voxelSize, 0.5f, 4.0f, "%.2f");
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("Voxel strength", &voxelAo.strength, 0.0f, 3.0f, "%.2f");
      ImGui::Checkbox("Bounce tint", &voxelAo.bounce);
      ImGui::SetNextItemWidth(130.0f);
      ImGui::SliderFloat("AO resolution", &voxelAo.resolutionScale, 0.25f, 1.0f, "%.2f");
    }
  }
  // Grayscale NPR look; with the AO view on, only its outlines are layered on top.
  ImGui::Checkbox("NPR", &npr);
  if (npr) {
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Outline px", &nprSettings.outlineThickness, 0.0f, 4.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Outline strength", &nprSettings.outlineStrength, 0.0f, 1.0f, "%.2f");
    // Distance LOD: edges on features smaller than this (world units) fade
    // out from afar instead of aliasing into dotted lines. 0 disables.
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Outline LOD", &nprSettings.detailSize, 0.0f, 0.5f, "%.2f");
  }
  if (npr && !thermal) {
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderInt("Cel bands", &nprSettings.celBands, 2, 8);
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("Cel softness", &nprSettings.celSoftness, 0.0f, 1.0f, "%.2f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("NPR AO radius", &nprSettings.ao.radius, 0.5f, 6.0f, "%.1f");
    ImGui::SetNextItemWidth(130.0f);
    ImGui::SliderFloat("NPR AO strength", &nprSettings.ao.strength, 0.0f, 3.0f, "%.2f");
  }
  ImGui::EndTable();
  ImGui::End();
}

bool DrawVisualPresetButtons(bool& lightPreset, HudLayout* layout) {
  const ImVec2 button(72.0f, 34.0f);  // Comfortable touch target.
  const ImVec4 active = ImGui::GetStyle().Colors[ImGuiCol_ButtonActive];
  bool changed = false;
  for (int i = 0; i < 2; ++i) {
    const bool light = i == 1;
    const bool selected = lightPreset == light;
    if (i) ImGui::SameLine();
    if (selected) {
      ImGui::PushStyleColor(ImGuiCol_Button, active);
      ImGui::PushStyleColor(ImGuiCol_ButtonHovered, active);
    }
    const char* label = light ? "Light" : "Dark";
    if (ImGui::Button(label, button) && !selected) {
      lightPreset = light;
      changed = true;
    }
    if (layout) {
      const ImVec2 mn = ImGui::GetItemRectMin();
      const ImVec2 mx = ImGui::GetItemRectMax();
      layout->buttons.emplace_back(label, glm::vec2((mn.x + mx.x) * 0.5f, (mn.y + mx.y) * 0.5f));
    }
    if (selected) ImGui::PopStyleColor(2);
  }
  return changed;
}

void DrawServerMemoryPanel(const std::vector<float>& rssMib, float windowWidth, const char* note) {
  // Placed once per run; after that it stays wherever it is dragged.
  ImGui::SetNextWindowPos(ImVec2(windowWidth - 10.0f, 10.0f), ImGuiCond_Once, ImVec2(1.0f, 0.0f));
  ImGui::SetNextWindowBgAlpha(0.75f);
  ImGui::Begin("Server memory", nullptr,
               ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings |
                   ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);
  const ImVec2 plotSize(260.0f, 80.0f);
  if (rssMib.empty()) {
    ImGui::TextUnformatted(note && *note ? note : "Waiting for server samples...");
    ImGui::Dummy(plotSize);
  } else {
    const auto [lo, hi] = std::minmax_element(rssMib.begin(), rssMib.end());
    const float last = rssMib.back();
    ImGui::Text("RSS %.1f MiB  (min %.1f, peak %.1f)", last, *lo, *hi);
    ImGui::Text("Since first sample: %+.1f MiB", last - rssMib.front());
    // Pad the range so a flat line sits mid-plot instead of on an edge.
    const float pad = std::max(1.0f, (*hi - *lo) * 0.1f);
    char overlay[32];
    std::snprintf(overlay, sizeof(overlay), "last %zus", rssMib.size());
    ImGui::PushStyleColor(ImGuiCol_PlotLines, IM_COL32(255, 255, 255, 255));
    ImGui::PlotLines("##server_rss", rssMib.data(), static_cast<int>(rssMib.size()), 0, overlay,
                     std::max(0.0f, *lo - pad), *hi + pad, plotSize);
    ImGui::PopStyleColor();
  }
  ImGui::End();
}

void DrawRotationDome(gfx::OrbitCamera& camera, const PaneRect& rect, float windowHeight, int id,
                      bool blackHot) {
  constexpr float kRadius = 52.0f;
  constexpr float kPad = 10.0f;
  constexpr float kRadiansPerPixel = 0.01f;
  // Compass labels sit at 1.18 * kRadius from the center, so the window must
  // extend past that by half a label or the draw list clips the letters.
  const float side = kRadius * 2.0f + 40.0f;
  ImGui::SetNextWindowPos(ImVec2(rect.x + rect.width - kPad, windowHeight - kPad),
                          ImGuiCond_Always, ImVec2(1.0f, 1.0f));
  ImGui::SetNextWindowSize(ImVec2(side, side), ImGuiCond_Always);
  // Movement-boundary green: dark variant on the black-hot view's white scene
  // (kThermalGreenDark), bright one (kThermalGreen) otherwise.
  const ImVec4 menu = blackHot ? ImVec4(0.02f, 0.45f, 0.14f, 1.0f)
                               : ImVec4(0.30f, 0.90f, 0.40f, 1.0f);
  ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0.0f, 0.0f));
  ImGui::PushStyleColor(ImGuiCol_WindowBg, ImVec4(0, 0, 0, 0));
  ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0, 0, 0, 0));
  ImGui::PushID(id);
  // Window names are global (the ID stack does not apply to Begin), so bake
  // the pane id in or the second pane appends to the first pane's window.
  char name[32];
  std::snprintf(name, sizeof(name), "##rotation_dome_%d", id);
  ImGui::Begin(name, nullptr,
               ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove |
                   ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing |
                   ImGuiWindowFlags_NoNav | ImGuiWindowFlags_NoScrollbar);
  const ImVec2 origin = ImGui::GetCursorScreenPos();
  ImGui::InvisibleButton("drag", ImVec2(side, side));
  // A touch has no hover phase, so on the press frame the pointer teleports from
  // its last position to the finger and MouseDelta is a huge bogus jump; skip it.
  if (ImGui::IsItemActive() && !ImGui::IsItemActivated()) {
    const ImVec2 d = ImGui::GetIO().MouseDelta;
    if (d.x != 0.0f || d.y != 0.0f) {
      const glm::vec2 da = gfx::DomeDragDelta(glm::vec2(d.x, d.y), kRadiansPerPixel);
      camera.Rotate(da.x, da.y);
    }
  }
  const float yaw = camera.Yaw(), pitch = camera.Pitch();
  const ImVec2 c(origin.x + side * 0.5f, origin.y + side * 0.5f);
  auto toScreen = [&](const glm::vec3& p) {
    const glm::vec2 v = gfx::DomeProject(p, yaw, pitch);
    return ImVec2(c.x + v.x * kRadius, c.y + v.y * kRadius);
  };
  auto color = [&](bool front) {
    return ImGui::ColorConvertFloat4ToU32(ImVec4(menu.x, menu.y, menu.z, front ? 1.0f : 0.35f));
  };
  ImDrawList* dl = ImGui::GetWindowDrawList();
  auto line = [&](const glm::vec3& a, const glm::vec3& b, float thickness) {
    const bool front = gfx::DomeDepth(a + b, yaw, pitch) > 0.0f;
    dl->AddLine(toScreen(a), toScreen(b), color(front), thickness);
  };
  // Dome wireframe: latitude rings and longitude arcs.
  constexpr int kSegs = 40;
  const float twoPi = 6.2831853f;
  for (float lat : {0.5236f, 1.0472f}) {
    for (int i = 0; i < kSegs; ++i)
      line(gfx::DomeDirection(twoPi * i / kSegs, lat),
           gfx::DomeDirection(twoPi * (i + 1) / kSegs, lat), 1.0f);
  }
  for (int m = 0; m < 8; ++m) {
    const float a = twoPi * m / 8.0f;
    for (int i = 0; i < 12; ++i)
      line(gfx::DomeDirection(a, 1.5708f * i / 12),
           gfx::DomeDirection(a, 1.5708f * (i + 1) / 12), 1.0f);
  }
  // Compass circle at the dome's base: ring, tick marks, and N/E/S/W labels.
  // North is world -Z (top of the default ground view), east +X.
  for (int i = 0; i < kSegs; ++i)
    line(gfx::DomeDirection(twoPi * i / kSegs, 0.0f),
         gfx::DomeDirection(twoPi * (i + 1) / kSegs, 0.0f), 2.0f);
  struct Cardinal { const char* label; float yaw; };
  for (const Cardinal& k : {Cardinal{"N", -1.5708f}, Cardinal{"E", 0.0f},
                            Cardinal{"S", 1.5708f}, Cardinal{"W", 3.1416f}}) {
    const glm::vec3 edge = gfx::DomeDirection(k.yaw, 0.0f);
    const bool front = gfx::DomeDepth(edge, yaw, pitch) > -0.05f;
    dl->AddLine(toScreen(edge * 0.88f), toScreen(edge), color(front), 2.0f);
    const ImVec2 t = toScreen(edge * 1.18f);
    const ImVec2 sz = ImGui::CalcTextSize(k.label);
    dl->AddText(ImVec2(t.x - sz.x * 0.5f, t.y - sz.y * 0.5f), color(front), k.label);
  }
  ImGui::End();
  ImGui::PopID();
  ImGui::PopStyleColor(2);
  ImGui::PopStyleVar();
}

void DrawMatchHud(const MatchHudParams& params,
                  const std::function<void(int pane, const MatchPaneActions&)>& apply) {
  if (params.thermal) PushThermalHudStyle(params.thermalBlackHot);
  for (int i = 0; i < params.paneCount; ++i) {
    const MatchPaneParams& p = params.panes[i];
    const GameLogic& game = *p.game;
    const gfx::OrbitCamera& camera = *p.camera;
    MatchPaneActions out;
    DrawFigureTrackers(game, p.team, p.planning, p.rect, params.windowHeight, camera, p.time,
                       p.visibility);
    DrawOpponentWarnings(game, p.team, p.rect, params.windowHeight, camera, p.visibility);
    DrawGrenadeMarkers(game, p.team, p.rect, params.windowHeight, camera, p.visibility);
    out.hud = DrawHud(game, p.team, p.planning, p.rect, params.windowHeight, camera, p.hudLayout,
                      p.roundPanelBottom, p.net, p.lightPreset);
    if (p.squadPanel) {
      out.squad = DrawSquadPanel(game, p.team, p.planning, p.rect, params.windowHeight,
                                 p.squadForceCollapsed, p.squadForceHoverUnit, p.time,
                                 p.squadLayout);
    }
    if (p.timeline && p.playback) {
      out.timeline = DrawTimeline(*p.timeline, *p.playback, p.team, p.rect, params.windowHeight,
                                  p.hudLayout);
    }
    if (apply) apply(i, out);
  }
  // Pane divider. Both teams plan at once, so there's no "inactive side" to
  // dim -- each pane is always its own player's live view.
  if (params.paneCount == 2) {
    const float x = static_cast<float>(params.panes[1].rect.x);
    ImGui::GetForegroundDrawList()->AddLine(ImVec2(x, 0.0f), ImVec2(x, static_cast<float>(params.windowHeight)),
                                            IM_COL32(255, 255, 255, 60), 2.0f);
  }
  if (params.thermal) PopThermalHudStyle();
}

void PushThermalHudStyle(bool blackHot) {
  g_thermalHudStyle = true;
  g_thermalLightScene = blackHot;
  const ImVec4 text(0.55f, 1.00f, 0.60f, 1.00f);
  const ImVec4 textDim(0.32f, 0.62f, 0.36f, 1.00f);
  const ImVec4 bright(0.30f, 0.90f, 0.40f, 1.00f);
  const ImVec4 bg(0.00f, 0.07f, 0.02f, 0.62f);
  const ImVec4 bgSolid(0.02f, 0.12f, 0.05f, 1.00f);
  const ImVec4 widget(0.05f, 0.24f, 0.10f, 1.00f);
  const ImVec4 widgetHover(0.09f, 0.36f, 0.15f, 1.00f);
  const ImVec4 widgetActive(0.13f, 0.48f, 0.20f, 1.00f);
  ImGui::PushStyleColor(ImGuiCol_Text, text);
  ImGui::PushStyleColor(ImGuiCol_TextDisabled, textDim);
  ImGui::PushStyleColor(ImGuiCol_WindowBg, bg);
  ImGui::PushStyleColor(ImGuiCol_Border, ImVec4(0.25f, 0.70f, 0.32f, 0.55f));
  ImGui::PushStyleColor(ImGuiCol_TitleBg, bgSolid);
  ImGui::PushStyleColor(ImGuiCol_TitleBgActive, bgSolid);
  ImGui::PushStyleColor(ImGuiCol_TitleBgCollapsed, bgSolid);
  ImGui::PushStyleColor(ImGuiCol_FrameBg, widget);
  ImGui::PushStyleColor(ImGuiCol_FrameBgHovered, widgetHover);
  ImGui::PushStyleColor(ImGuiCol_FrameBgActive, widgetActive);
  ImGui::PushStyleColor(ImGuiCol_Button, widget);
  ImGui::PushStyleColor(ImGuiCol_ButtonHovered, widgetHover);
  ImGui::PushStyleColor(ImGuiCol_ButtonActive, widgetActive);
  ImGui::PushStyleColor(ImGuiCol_CheckMark, bright);
  ImGui::PushStyleColor(ImGuiCol_Header, widget);
  ImGui::PushStyleColor(ImGuiCol_HeaderHovered, widgetHover);
  ImGui::PushStyleColor(ImGuiCol_HeaderActive, widgetActive);
  ImGui::PushStyleColor(ImGuiCol_SliderGrab, bright);
  ImGui::PushStyleColor(ImGuiCol_SliderGrabActive, text);
}

void PopThermalHudStyle() {
  ImGui::PopStyleColor(19);
  g_thermalHudStyle = false;
  g_thermalLightScene = false;
}

}  // namespace ui
