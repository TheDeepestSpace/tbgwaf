#include "ui/Hud.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <glm/gtc/matrix_transform.hpp>

#include "game/Cover.h"
#include "game/Unit.h"
#include "gfx/RotationDome.h"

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

}  // namespace

HudActions DrawHud(const GameLogic& game, Team team, bool planning, const PaneRect& rect,
                   int windowHeight, const gfx::OrbitCamera& camera, HudLayout* layout,
                   float* roundPanelBottom, const NetHudInfo* net) {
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
           game.Mode() == InputMode::AwaitingShootTarget)) {
        const glm::vec2 pos = WorldToWindow(selected->position + glm::vec3(0.0f, 1.9f, 0.0f),
                                            camera, rect, windowHeight);
        ImGui::SetNextWindowPos(ImVec2(pos.x, pos.y), ImGuiCond_Always, ImVec2(0.5f, 1.0f));
        ImGui::Begin(id("Actions").c_str(), nullptr,
                     ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoTitleBar);
        if (game.Mode() == InputMode::ActionMenu) {
          if (Button("Move")) actions.move = true;
          ImGui::SameLine();
          if (Button("Shoot")) actions.shoot = true;
          ImGui::SameLine();
          // Tactical peek (issue #291): offered while the figure stands
          // within the tactical stretch beside an open corner (anywhere in
          // the zone drawn tactical, corner included); one button per side.
          for (const tactics::PeekOption& option : game.PeekOptionsForSelected()) {
            if (Button(option.side == tactics::kPeekOver ? "Peek over"
                                                      : option.side == 0 ? "Peek L" : "Peek R")) actions.peek = option.side;
            ImGui::SameLine();
          }
          if (Button("Pass")) actions.pass = true;
        } else {
          if (game.Mode() == InputMode::AwaitingMoveDestination) {
            if (Button("Done")) actions.done = true;
            ImGui::SameLine();
          }
          // Free-aim: a placed "+" gets its confirm button (the touch flow's
          // tap-to-place -> confirm) -- no hover reliance.
          if (game.Mode() == InputMode::AwaitingShootTarget &&
              (game.GetAimPreview() || game.GetLockPreview())) {
            if (Button("Fire")) actions.fire = true;
            ImGui::SameLine();
          }
          if (Button("Cancel")) actions.cancel = true;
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

// Collapse state of each team's squad panel (issue #425), toggled by the
// panel's header button; per team so the two panes stay independent.
bool& SquadPanelCollapsed(Team team) {
  static bool collapsed[2] = {false, false};
  return collapsed[team == Team::Blue ? 0 : 1];
}

// Weapon silhouette for a profile card, drawn from draw-list rectangles (no
// texture atlas needed): a handgun, an assault rifle or a scoped sniper
// rifle, fitted into `size` at `origin` (top-left) from a 26 x 12 design box.
void DrawWeaponIcon(ImDrawList* dl, tactics::WeaponType weapon, const ImVec2& origin,
                    const ImVec2& size, ImU32 color) {
  const float sx = size.x / 26.0f;
  const float sy = size.y / 12.0f;
  auto Box = [&](float x0, float y0, float x1, float y1) {
    dl->AddRectFilled(ImVec2(origin.x + x0 * sx, origin.y + y0 * sy),
                      ImVec2(origin.x + x1 * sx, origin.y + y1 * sy), color);
  };
  switch (weapon) {
    case tactics::WeaponType::DesertEagle:
      Box(6.0f, 3.0f, 21.0f, 6.0f);    // Slide/barrel.
      Box(8.0f, 6.0f, 12.0f, 12.0f);   // Grip.
      break;
    case tactics::WeaponType::SniperRifle:
      Box(0.0f, 6.0f, 26.0f, 8.0f);    // Long barrel/receiver.
      Box(9.0f, 2.0f, 16.0f, 5.0f);    // Scope.
      Box(17.0f, 8.0f, 20.0f, 12.0f);  // Grip.
      Box(2.0f, 8.0f, 7.0f, 10.0f);    // Stock underline.
      break;
    case tactics::WeaponType::AssaultRifle:
      Box(2.0f, 4.0f, 24.0f, 7.0f);    // Receiver/barrel.
      Box(9.0f, 7.0f, 12.0f, 12.0f);   // Magazine.
      Box(15.0f, 7.0f, 18.0f, 11.0f);  // Grip.
      Box(2.0f, 7.0f, 5.0f, 9.0f);     // Stock underline.
      break;
  }
}

}  // namespace

SquadPanelActions DrawSquadPanel(const GameLogic& game, Team team, bool planning,
                                 const PaneRect& rect, int windowHeight,
                                 const gfx::OrbitCamera& camera,
                                 std::optional<bool> forceCollapsed,
                                 std::optional<int> forceHoverUnit) {
  SquadPanelActions actions;
  // Cards in stable unit-id order, so a figure keeps its slot when others die.
  std::vector<const Unit*> squad;
  for (const Unit& unit : game.GetScene().units) {
    if (unit.team == team) squad.push_back(&unit);
  }
  std::sort(squad.begin(), squad.end(),
            [](const Unit* a, const Unit* b) { return a->id < b->id; });
  if (squad.empty()) return actions;

  bool& collapsed = SquadPanelCollapsed(team);
  if (forceCollapsed) collapsed = *forceCollapsed;

  const auto selectedId = game.SelectedUnitId();
  int aliveCount = 0;
  for (const Unit* unit : squad) aliveCount += unit->alive ? 1 : 0;

  // Bottom-left, lifted above the turn-timeline strip (bottom-center, ~90 px
  // tall) so the two never overlap; the pane team label keeps the corner.
  ImGui::SetNextWindowPos(ImVec2(rect.x + 10.0f, windowHeight - 96.0f), ImGuiCond_Always,
                          ImVec2(0.0f, 1.0f));
  const std::string windowId = std::string("Squad##") + TeamName(team);
  ImGui::Begin(windowId.c_str(), nullptr,
               ImGuiWindowFlags_NoResize | ImGuiWindowFlags_AlwaysAutoResize |
                   ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoTitleBar |
                   ImGuiWindowFlags_NoScrollbar);

  // Header doubles as the collapse toggle (the touch target on mobile, where
  // screen space is scarce). The alive count keeps the collapsed bar useful.
  char header[48];
  std::snprintf(header, sizeof(header), "%s Squad %d/%d##squad_toggle",
                collapsed ? ">" : "v", aliveCount, static_cast<int>(squad.size()));
  if (ImGui::Button(header)) collapsed = !collapsed;

  const bool thermal = g_thermalHudStyle;
  if (!collapsed) {
    constexpr float kCardWidth = 86.0f;
    constexpr float kHeaderHeight = 36.0f;
    for (size_t i = 0; i < squad.size(); ++i) {
      const Unit& unit = *squad[i];
      ImGui::PushID(unit.id);
      ImGui::BeginGroup();

      // Card header -- HP bar on top, squad index, weapon icon -- is one
      // invisible button: a click/tap anywhere on it focuses the figure
      // (dead ones included: focus the corpse), and hovering it outlines
      // the figure in the HUD.
      const ImVec2 top = ImGui::GetCursorScreenPos();
      if (ImGui::InvisibleButton("card", ImVec2(kCardWidth, kHeaderHeight))) {
        actions.card = SquadCardAction{unit.id, SquadCardAction::Kind::Focus, 0};
      }
      const bool hovered =
          ImGui::IsItemHovered() || (forceHoverUnit && *forceHoverUnit == unit.id);
      ImDrawList* dl = ImGui::GetWindowDrawList();
      const ImVec2 bottom(top.x + kCardWidth, top.y + kHeaderHeight);
      const ImU32 cardBg = thermal ? IM_COL32(8, 42, 16, 200) : IM_COL32(35, 35, 45, 200);
      const ImU32 bright = thermal ? IM_COL32(110, 255, 130, 255) : IM_COL32(235, 235, 245, 255);
      const ImU32 dim = thermal ? IM_COL32(60, 110, 70, 255) : IM_COL32(110, 110, 125, 255);
      // Dead card: greyed everywhere (dim text/icon, empty HP bar).
      const ImU32 ink = unit.alive ? bright : dim;
      dl->AddRectFilled(top, bottom, cardBg, 3.0f);
      const ImU32 frame = selectedId && *selectedId == unit.id
                              ? (thermal ? IM_COL32(140, 255, 155, 255)
                                         : IM_COL32(110, 190, 255, 255))
                              : (hovered ? bright : dim);
      dl->AddRect(top, bottom, frame, 3.0f, 0, selectedId && *selectedId == unit.id ? 2.0f : 1.0f);
      // HP bar across the card's top. Figures currently have binary health
      // (alive or down), so the bar is full or empty; a future HP stat slots
      // in as the fill fraction.
      const ImVec2 barMin(top.x + 3.0f, top.y + 3.0f);
      const ImVec2 barMax(bottom.x - 3.0f, top.y + 8.0f);
      dl->AddRectFilled(barMin, barMax,
                        thermal ? IM_COL32(25, 60, 32, 255) : IM_COL32(55, 55, 65, 255));
      if (unit.alive) {
        dl->AddRectFilled(barMin, barMax, IM_COL32(70, 220, 90, 230));
      }
      dl->AddRect(barMin, barMax, ink);
      // Squad index (stable 1-based slot) and the weapon silhouette.
      char label[8];
      std::snprintf(label, sizeof(label), "#%d", static_cast<int>(i) + 1);
      dl->AddText(ImVec2(top.x + 5.0f, top.y + 13.0f), ink, label);
      DrawWeaponIcon(dl, unit.weapon, ImVec2(top.x + 32.0f, top.y + 14.0f),
                     ImVec2(44.0f, 18.0f), ink);

      // Hovering the card outlines its figure in the HUD: project the
      // figure's bounding box through the pane camera and frame the
      // screen-space extent. Own figures are never fogged, so the outline
      // always points at a drawn figure.
      if (hovered) {
        using tactics::constants::kAgentRadius;
        glm::vec2 mn(1e9f), mx(-1e9f);
        for (int corner = 0; corner < 8; ++corner) {
          const glm::vec3 world =
              unit.position + glm::vec3(corner & 1 ? kAgentRadius : -kAgentRadius,
                                        corner & 2 ? tactics::constants::kUnitHeight : 0.0f,
                                        corner & 4 ? kAgentRadius : -kAgentRadius);
          const glm::vec2 p = WorldToWindow(world, camera, rect, windowHeight);
          mn = glm::min(mn, p);
          mx = glm::max(mx, p);
        }
        constexpr float kPad = 4.0f;
        ImGui::GetForegroundDrawList()->AddRect(
            ImVec2(mn.x - kPad, mn.y - kPad), ImVec2(mx.x + kPad, mx.y + kPad),
            IM_COL32(60, 220, 90, 255), 2.0f, 0, 2.0f);
      }

      // Action buttons: the same set as the figure's floating action menu.
      // The selected figure's card follows its planning mode (Done / Fire /
      // Cancel); any other living figure offers the menu-opening set, which
      // the caller applies by selecting the figure first. Greyed while
      // planning is closed (round executing / replay / commit locked).
      if (unit.alive) {
        ImGui::BeginDisabled(!planning);
        auto CardButton = [&](const char* label) {
          return ImGui::Button(label, ImVec2(kCardWidth, 0.0f));
        };
        auto Report = [&](SquadCardAction::Kind kind, int peekSide = 0) {
          actions.card = SquadCardAction{unit.id, kind, peekSide};
        };
        const bool isSelected = selectedId && *selectedId == unit.id;
        if (isSelected && game.Mode() == InputMode::AwaitingMoveDestination) {
          if (CardButton("Done")) Report(SquadCardAction::Kind::Done);
          if (CardButton("Cancel")) Report(SquadCardAction::Kind::Cancel);
        } else if (isSelected && game.Mode() == InputMode::AwaitingShootTarget) {
          if (game.GetAimPreview() || game.GetLockPreview()) {
            if (CardButton("Fire")) Report(SquadCardAction::Kind::Fire);
          }
          if (CardButton("Cancel")) Report(SquadCardAction::Kind::Cancel);
        } else {
          if (CardButton("Move")) Report(SquadCardAction::Kind::Move);
          if (CardButton("Shoot")) Report(SquadCardAction::Kind::Shoot);
          // Peek only where the figure's own tile offers it (same query the
          // floating menu runs for the selected figure).
          for (const tactics::PeekOption& option :
               tactics::PeekOptions(game.SightObstacles(), unit.position)) {
            if (CardButton(option.side == tactics::kPeekOver ? "Peek over"
                           : option.side == 0               ? "Peek L"
                                                            : "Peek R")) {
              Report(SquadCardAction::Kind::Peek, option.side);
            }
          }
          if (CardButton("Pass")) Report(SquadCardAction::Kind::Pass);
        }
        ImGui::EndDisabled();
      }
      ImGui::EndGroup();
      ImGui::PopID();
      if (i + 1 < squad.size()) ImGui::SameLine();
    }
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

void DrawDebugPanel(bool& disableFov, bool& coverView, bool& disableShadows, bool& thermal, bool& thermalBlackHot,
                    bool& darkMode, float& thermalFovAlpha, float& whiteHotGray, float& whiteHotContrast,
                    float& aoRadius, float& aoStrength, int& aoQuality, int& aoSoftness,
                    bool& disableOcclusionFade, bool& npr, gfx::NprSettings& nprSettings,
                    bool& showFps, bool& showRotationDome, bool& showServerMemory,
                    float fps, float frameMs,
                    float fovMs, const gfx::RenderFrameStats& stats, BombPanelState* bomb,
                    float top,
                    std::optional<size_t> wasmHeapBytes) {
  ImGui::SetNextWindowPos(ImVec2(10.0f, top), ImGuiCond_Always);
  // Once per run (not FirstUseEver) so a saved imgui.ini can't reopen it at startup.
  ImGui::SetNextWindowCollapsed(true, ImGuiCond_Once);
  ImGui::Begin("Debug", nullptr,
               ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoMove);
  ImGui::Checkbox("Disable FOV cones", &disableFov);
  ImGui::Checkbox("Cover view", &coverView);
  ImGui::Checkbox("Disable shadows", &disableShadows);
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
  ImGui::Checkbox("Disable occlusion fade", &disableOcclusionFade);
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
  ImGui::End();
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
    ImGui::PlotLines("##server_rss", rssMib.data(), static_cast<int>(rssMib.size()), 0, overlay,
                     std::max(0.0f, *lo - pad), *hi + pad, plotSize);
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

void PushThermalHudStyle() {
  g_thermalHudStyle = true;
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
}

}  // namespace ui
