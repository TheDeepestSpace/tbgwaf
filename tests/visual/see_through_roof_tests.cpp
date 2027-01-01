// Issue #461: the camera see-through pass must fade a building whose roof the
// selected figure stands on once move mode puts its frontier down the hatch
// into the storeys below, the same way it fades a building the figure stands
// next to. Asserts on the renderer's faded-building / faded-surface sets, not
// on pixels. Drives tests/scenarios/see_through_move_mode_on_roof.yaml with
// the visual runner's camera, so the test and the golden show the same thing.
#include <SDL.h>
#include <GLES3/gl3.h>
#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>

#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include "game/GameLogic.h"
#include "game/Scene.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "scenario/Scenario.h"

namespace {
void Require(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

constexpr int kWidth = 640, kHeight = 360;

struct Capture {
  bool buildingFaded = false;
  bool interiorShown = false;  // Faded with its storeys drawn, not as a plain shell.
  bool roofFaded = false;      // Every roof walk piece of the building.
  bool engagedFrontier = false;  // Move frontier up when captured.
  bool parapetFaded = false;     // Any of the building's parapet pieces (issue #514).
  bool blueLeaning = false;      // Blue0 alive at an attack position.
};

// Runs `scenario`, rendering Blue's pane after the initial state and each
// completed action (as the visual runner does), and records whether
// building `b` -- and its whole walkable roof -- was drawn see-through.
std::vector<Capture> Run(const tactics::scenario::Scenario& scenario, int b) {
  gfx::OrbitCamera camera;
  camera.FitToExtent(scenario.scene.mapHalfExtent);
  const glm::vec2 fitted(camera.target.x, camera.target.z);
  const glm::vec2 target = scenario.cameraTarget.value_or(fitted);
  camera.target = glm::vec3(target.x, 0.0f, target.y);
  camera.Rotate(glm::radians(scenario.cameraYawDegrees),
                glm::radians(scenario.cameraPitchDegrees));
  camera.Zoom(scenario.cameraZoom);
  camera.Update(1.0e3f);

  gfx::SceneRenderer renderer;
  Require(renderer.Init(), "Renderer initialization failed");
  gfx::RenderDebugOptions debug;
  debug.disableTrees = true;
  debug.thermal = true;
  std::vector<Capture> captures;
  tactics::scenario::PlaybackHooks hooks;
  hooks.onActionComplete = [&](const tactics::GameLogic& game, int) {
    const tactics::Team team = tactics::Team::Blue;
    const gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(game, team);
    renderer.RenderPane(game, team, true, game.ComputeVisibility(team), camera, 0, 0, kWidth,
                        kHeight, overlays, 0, debug);
    Require(glGetError() == GL_NO_ERROR, "GL error during render");
    const std::vector<char>& buildings = renderer.FadedBuildings(team);
    const std::vector<char>& surfaces = renderer.FadedSurfaces(team);
    const std::vector<char>& plain = renderer.PlainFadedBuildings(team);
    Capture c;
    c.engagedFrontier = overlays.moveFrontier != nullptr;
    c.buildingFaded = b < static_cast<int>(buildings.size()) && buildings[b];
    c.interiorShown = c.buildingFaded && !(b < static_cast<int>(plain.size()) && plain[b]);
    c.roofFaded = true;
    for (int s : game.GetScene().buildings[b].roofSurfaces) {
      c.roofFaded &= s < static_cast<int>(surfaces.size()) && surfaces[s];
    }
    const std::vector<char>& massing = renderer.FadedMassing(team);
    const std::vector<tactics::MassingDetail>& details = game.GetScene().massing;
    for (size_t i = 0; i < details.size() && i < massing.size(); ++i) {
      c.parapetFaded |= massing[i] && details[i].building == b &&
                        details[i].kind == tactics::MassingDetail::Kind::Parapet;
    }
    const tactics::Unit& blue = game.GetScene().units[0];
    c.blueLeaning = blue.alive && blue.coverKind == 3;  // Attack pose.
    captures.push_back(c);
  };
  const tactics::scenario::ScenarioResult result = tactics::scenario::RunScenario(scenario, hooks);
  renderer.Destroy();
  Require(result.Passed(), "Scenario failed: " +
                               (result.failures.empty() ? std::string() : result.failures[0]));
  return captures;
}

void CheckRoofFigureMoveMode() {
  tactics::scenario::Scenario scenario = tactics::scenario::LoadScenarioFromFile(
      "tests/scenarios/see_through_move_mode_on_roof.yaml");
  const tactics::Scene& scene = scenario.scene;
  const int b = tactics::BuildingRoofUnder(scene, scene.units[0].position);
  Require(b >= 0, "Blue's figure does not stand on a walkable roof");
  Require(!scene.buildings[b].roofSurfaces.empty(), "Building has no walkable roof");

  // Figure on the roof.
  std::vector<Capture> roof = Run(scenario, b);
  Require(roof.size() == 2, "Expected the initial capture and the begin_move capture");
  Require(!roof[0].engagedFrontier, "Frontier up before begin_move");
  Require(!roof[0].buildingFaded,
          "Building under a roof-standing figure faded with nothing to show inside");
  Require(roof[1].engagedFrontier, "begin_move left no movement frontier up");
  Require(roof[1].buildingFaded,
          "Building under a roof-standing figure did not fade in move mode");
  Require(roof[1].interiorShown,
          "Building under a roof-standing figure faded as a plain shell, hiding its storeys");
  Require(roof[1].roofFaded, "The roof the figure stands on did not fade with its building");

  // Control: the same building fades for a figure at its door in move mode.
  scenario.scene.units[0].position = glm::vec3(-3.94f, 0.0f, -51.32f);
  // Its asserts pin the roof position; keep only the actions.
  std::vector<tactics::scenario::ScenarioStep> actions;
  for (const tactics::scenario::ScenarioStep& step : scenario.steps) {
    if (step.action) actions.push_back(step);
  }
  scenario.steps = actions;
  std::vector<Capture> ground = Run(scenario, b);
  Require(ground.size() == 2, "Expected two captures for the ground-level control");
  Require(ground[1].engagedFrontier && ground[1].buildingFaded && ground[1].interiorShown,
          "Building next to a ground-level figure did not fade in move mode");
}
// Issue #514: a figure leaning on its roof's parapet (attack position) seen
// from outside past that parapet. The parapet hides the figure's low body
// probes, which used to fade it on its own around the figure; it stays
// solid now, and so does the building.
void CheckParapetLeanStaysSolid() {
  const tactics::scenario::Scenario scenario = tactics::scenario::LoadScenarioFromFile(
      "tests/scenarios/roof_parapet_lean_and_fall.yaml");
  const tactics::Scene& scene = scenario.scene;
  const int b = tactics::BuildingRoofUnder(scene, scene.units[0].position);
  Require(b >= 0, "Blue's figure does not stand on a walkable roof");
  const std::vector<Capture> captures = Run(scenario, b);
  bool leaned = false;
  for (const Capture& c : captures) {
    if (!c.blueLeaning) continue;
    leaned = true;
    Require(!c.parapetFaded, "Parapet faded around the figure leaning on it");
    Require(!c.buildingFaded, "Building faded under the figure leaning on its parapet");
  }
  Require(leaned, "Blue never leaned on the parapet");
}
}  // namespace

int main() {
  if (SDL_Init(SDL_INIT_VIDEO) != 0) return 1;
  SDL_SetHint(SDL_HINT_VIDEO_X11_FORCE_EGL, "1");
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_PROFILE_MASK, SDL_GL_CONTEXT_PROFILE_ES);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 3);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 0);
  SDL_Window* window = SDL_CreateWindow("See-through roof tests", 0, 0, kWidth, kHeight,
                                        SDL_WINDOW_OPENGL | SDL_WINDOW_HIDDEN);
  SDL_GLContext context = window ? SDL_GL_CreateContext(window) : nullptr;
  if (!context) {
    std::fprintf(stderr, "GL context failed: %s\n", SDL_GetError());
    if (window) SDL_DestroyWindow(window);
    SDL_Quit();
    return 1;
  }
  int result = 0;
  try {
    CheckRoofFigureMoveMode();
    std::puts("PASS see-through: roof-standing figure's building fades in move mode");
    CheckParapetLeanStaysSolid();
    std::puts("PASS see-through: parapet stays solid under a figure leaning on it");
  } catch (const std::exception& e) {
    std::fprintf(stderr, "FAIL see-through: %s\n", e.what());
    result = 1;
  }
  SDL_GL_DeleteContext(context);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return result;
}
