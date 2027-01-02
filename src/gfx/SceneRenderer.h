#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>
#include <unordered_map>
#include <chrono>
#include <vector>

#include <GLES3/gl3.h>
#include <glm/glm.hpp>

#include "game/GameLogic.h"
#include "game/Scene.h"
#include "game/Types.h"
#include "game/Visibility.h"
#include "gfx/AmbientOcclusion.h"
#include "gfx/Camera.h"
#include "gfx/Mesh.h"
#include "gfx/FigureMesh.h"
#include "gfx/Shader.h"
#include "gfx/Trees.h"

namespace gfx {

// Sun shadow-map projection (issue #519). The orthographic window is a
// `windowHalfExtent` square around `focus` (snapped to whole texels so the
// grid stays put while panning); its depth range spans exactly the slab of
// the window's light column between `casterMinY` and `casterMaxY`, plus a
// small margin, so nothing inside that height band is clipped and the
// depth range follows what is in view rather than the map's size.
struct SunShadowFit {
  glm::mat4 lightSpace{1.0f};
  float depthRange = 1.0f;   // Light depth (world units) spanned by [0, 1].
  float texelMeters = 1.0f;  // World size of one shadow-map texel.
};
SunShadowFit FitSunShadow(const glm::vec3& lightDir, const glm::vec3& focus,
                          float windowHalfExtent, float casterMinY, float casterMaxY,
                          int mapSize);

// Stage-B fog-of-war: a unit is drawable/pickable in a given team's view if
// it's on the viewing team (you always see your own figures) or, when fog
// is active, currently inside that team's combined FOV. Shared between the
// render pass here and main.cpp's click picking, which must agree exactly:
// a hidden enemy's collision box must not be clickable just because it
// happens to sit behind something that is drawn.
// A downed enemy drawn as a ragdoll is judged by where its falling body
// actually is (a few joints against the viewing team's FOV), not by the spot
// it was shot at, so a figure that drops out of sight behind cover vanishes.
bool IsUnitVisibleForRender(const tactics::Unit& unit, tactics::Team viewingTeam, bool fogActive,
                            const tactics::TeamVisibility& visibility,
                            const tactics::Scene& scene);

// Local-only rendering toggles for the interactive app's debug panel. Not
// game state: never synced. Visual scenarios opt in to individual settings.
struct RenderDebugOptions {
  // Hide the park and tree layer for undecorated map views.
  bool disableTrees = false;
  bool disableFov = false;
  // Cover view (issue #292): style the movement frontier by cover kind (marks
  // at tactical/flat cover). Off: only the thin boundary outline is drawn.
  bool coverView = false;
  bool disableShadows = false;
  // Thermal camera prototype (issue #177): material-based grayscale with
  // pale surfaces and ambient contact shading; figures keep their team
  // color. Sensor blur and grain precede the overlays; sunlight shadows are
  // skipped. Gameplay overlays keep their in-game colors (only the HUD goes
  // green). `thermalBlackHot` picks the polarity, like the toggle on a real
  // FLIR: true renders a washed-out bright world (matching the PR #178
  // review's aerial reference footage), false is white-hot: a mid-gray city
  // with light roofs, darker walls and dark glazing (PR #421 review).
  bool thermal = false;
  bool thermalBlackHot = true;
  // White-hot tone tunables (debug-panel sliders): gray level is added to
  // every world tone and the void; contrast scales tones around mid-gray.
  float thermalWhiteHotGray = 0.0f;
  float thermalWhiteHotContrast = 1.0f;
  // Alpha of the team FOV tint in thermal view (normal view uses 0.15);
  // a debug-panel slider so it can be calibrated against the pale world.
  float thermalFovAlpha = 0.25f;
  // Contact-shading tunables for the thermal view's debug-panel sliders.
  AmbientOcclusionSettings thermalAo;
  // Sun shadows under the AO (thermal) view (PR #448 review), which
  // otherwise skips them. Visibility fades the cast-shadow layer in (0 =
  // off, the shipped look, so goldens are unchanged); darkness is how far a
  // fully shadowed surface is darkened at full visibility. "Disable
  // shadows" still wins.
  float thermalShadowVisibility = 0.0f;
  float thermalShadowDarkness = 0.5f;
  // Voxel AO (issue #447): world-space rays through a baked occupancy grid,
  // layered under the screen-space term above. Off by default so the
  // headless visual runner (and its goldens) is unchanged; the live app
  // applies a quality preset (ApplyAoQualityPreset) per platform.
  VoxelAoSettings voxelAo;
  // Soft-lighting look for the AO view (PR #448 follow-up): hemisphere
  // ambient, ambient-only AO, albedo variation, coloured bounce and
  // exposure/contrast. Neutral defaults are an exact no-op (goldens); the
  // live app and the runner's ao_preset scenarios apply
  // ApplyLightingPreset alongside the AO quality preset.
  LightingSettings lighting;
  // Issue #136: skip the camera-occlusion see-through pass (occluding
  // blocks/decks are then always drawn fully opaque).
  bool disableOcclusionFade = false;
  // Issue #405: ease see-through blocks in/out over wall-clock time. Off by
  // default (snap to target) so renders and goldens stay deterministic; the
  // interactive app turns it on.
  bool animateOcclusionFade = false;
  // With animateOcclusionFade: when > 0, each rendered pane frame advances
  // the fade by this many seconds instead of the wall-clock delta, so a
  // recorded video (fixed frame rate) shows the ease deterministically.
  float occlusionFadeFixedStepSeconds = 0.0f;
  // Drop all surface colour (lit geometry is drawn in greyscale); used by
  // the gallery's map-seed viewer.
  bool monochrome = false;
  // Grayscale NPR look: soft cel shading, half-res AO and screen-space
  // outlines on the opaque world; figures keep saturated team colors and
  // overlays/ghosts/FOV are drawn after the outline pass. Off by default so
  // the headless visual runner (and its goldens) is unchanged. With
  // `thermal` (the AO view) on, only the outlines are layered on top of it.
  bool npr = false;
  NprSettings nprSettings;
  // Tilt-shift and vignette on the full 3D pane. Figures and aim selectors stay sharp.
  bool diorama = false;
  DioramaSettings dioramaSettings;
  // Simplified urban continuation (issues #397/#398): the scene's
  // distantCity prisms (the real street grid, blocks, parcels and overpass
  // continuing past the playable square; see BuildDistantCity) drawn through
  // the regular lit pipeline in the playable map's own style -- same colors
  // and thermal materials, no FoV. Off by default so the headless visual
  // runner's goldens are unchanged; the live app turns it on.
  bool distantCity = false;
  // Optional sink for per-frame draw counters; accumulates across panes, so
  // the caller zeroes it once per frame. Null (default) = not collected.
  RenderFrameStats* stats = nullptr;
};

// The polarity/tone/outline half of the visual presets (gfx/VisualPreset.h;
// the debug panel's "Dark mode" checkbox). Dark is the app default: the
// white-hot arrangement with the tones, contact shading and outlines tuned
// in the PR #421 review. Light is the black-hot look of issue #515. Only the
// listed fields change; ApplyVisualPreset sets the rest of a preset.
inline void ApplyThermalProfile(bool dark, RenderDebugOptions* options) {
  const NprSettings npr = DefaultAppNprSettings();
  options->thermalBlackHot = !dark;
  options->thermalFovAlpha = 0.25f;
  options->thermalWhiteHotGray = dark ? -0.15f : 0.0f;
  options->thermalWhiteHotContrast = dark ? 0.51f : 1.0f;
  options->thermalAo = AmbientOcclusionSettings{};
  options->thermalAo.radius = dark ? options->thermalAo.radius : 3.0f;
  options->thermalAo.strength = dark ? 2.1f : 0.9f;
  options->thermalAo.quality = 4;
  options->thermalAo.softness = 1;
  options->nprSettings.outlineThickness = npr.outlineThickness;
  options->nprSettings.outlineStrength = dark ? 0.62f : npr.outlineStrength;
  options->nprSettings.detailSize = dark ? 0.06f : npr.detailSize;
}

// Per-pane overlay state (selection ring, movement frontier, move-path
// preview). Always build it with BuildPaneOverlays so the interactive app
// and the visual scenario harness show the same overlays.
struct PaneOverlays {
  std::optional<glm::vec3> selectionHighlight;     // Selected figure's position (roof cut, shot cone).
  std::optional<glm::vec3> invalidHoverHighlight;  // Red ring on an unreachable hover point.
  const std::vector<glm::vec3>* movePreviewPath = nullptr;  // Yellow preview polyline.
  const tactics::ReachField* moveFrontier = nullptr;  // Reachable-area gradient + border.
  // Styles the frontier glow by cover kind (#290/#292): full gradient at
  // tactical cover, slanted stripes along flat cover, none on open ground.
  const tactics::CoverMap* moveCover = nullptr;
  bool moveFrontierSubsequentLeg = false;             // Border/path drawn at 50% alpha.
  // Zipline reach (walk -> ride -> walk), drawn as a second, cyan region with
  // the line itself highlighted; the preview/planned path marks its ride.
  const std::vector<tactics::GameLogic::ZiplineFrontier>* ziplineFrontiers = nullptr;
  const std::vector<tactics::PathRide>* movePreviewRides = nullptr;
  bool showShotCone = false;                          // Selected figure is actively choosing a target.
  // Free-aim (issue #129), set while this pane's selected figure is choosing
  // a target: aimShooter gets the acid-green 360-degree LOS surface
  // highlight (everything it could aim at directly). aimMarker is the
  // placed-but-unconfirmed "+" selector.
  const tactics::Unit* aimShooter = nullptr;
  std::optional<glm::vec3> aimMarker;
  // Throw planning: predicted arc/landing/blast for the placed point, else
  // the hovered one (when within range). Planned throws of the pane's own
  // team are drawn from their plan.
  std::optional<tactics::ThrowPreview> throwPreview;
  // Where the preview cone points: the placed marker, else the hovered
  // point, so it never sticks to the facing left by an earlier round's shot.
  std::optional<glm::vec3> aimConeTarget;
  // Debug: walkable-cell boundaries of this navmesh (ground cells cyan,
  // climb-top cells orange), hugging the terrain. Not set by
  // BuildPaneOverlays; the app's debug toggle / the map golden harness
  // supply a mesh built over the whole scene.
  const tactics::NavMesh* navMeshDebug = nullptr;
  // Jev-vs-Jev spectator view: draw both teams' FOV cones (each team's
  // overlap flattened separately, so Blue/Red overlap still reads). Callers
  // also pass fogActive=false so every figure is drawn.
  bool spectatorFov = false;
};

// Overlays `pane` shows for the current game state. They belong to the team
// of the selected figure, so only that player's pane gets them (the other
// side must not see enemy plans). `hoveredGroundPoint` is the cursor's
// ground hit, if any (interactive only; used for the invalid-move ring).
PaneOverlays BuildPaneOverlays(const tactics::GameLogic& game, tactics::Team paneTeam,
                               const std::optional<glm::vec3>& hoveredGroundPoint = std::nullopt);

// How a pane draws its own team's FOV cones (issue #110).
//  - CpuAnalytic (default): the analytic ground overlay in DrawFovCone --
//    corner rays, box/deck ground shadows, deck-top spans. Crisp edges, but
//    it only covers ground and deck tops.
//  - ShadowMap (prototype): per unit, the scene's depth is rendered from the
//    eye into two perspective maps that together span the 150-degree cone;
//    the main pass then re-draws the static geometry with a projective mask
//    shader that flat-tints every fragment inside the cone whose eye
//    sightline passes the depth test. Covers walls, roofs, deck sides and
//    terrain as well as ground; edges are shadow-map-resolution limited.
enum class FovOverlayMode { CpuAnalytic, ShadowMap };

// Owns the GL resources (shaders, meshes, the shadow map) for the per-team
// fog-of-war scene pass, and renders one team's view of the game into a
// caller-specified viewport rect. Extracted from main.cpp's frame loop so
// the interactive app and the headless visual scenario runner (issue #14)
// draw through the exact same code path.
class SceneRenderer {
 public:
  // Requires a current GL context. Returns false if a shader fails to
  // compile or the shadow framebuffer is incomplete.
  bool Init();
  void Destroy();


  void SetFovOverlayMode(FovOverlayMode mode) { fovOverlayMode_ = mode; }
  FovOverlayMode GetFovOverlayMode() const { return fovOverlayMode_; }
  // ShadowMap mode only: height above an upward-facing fragment (ground,
  // deck top, roof) at which its sightline is tested. 0 (default) tints
  // ground wherever the ground point itself is visible -- the same "could a
  // target crouched at ground level hide here" semantics the CPU overlay
  // encodes. Setting it to e.g. kEyeHeight instead tints ground wherever a
  // standing target's eye would be visible (pure target-LOS semantics).
  void SetFovProbeHeight(float height) { fovProbeHeight_ = height; }
  float GetFovProbeHeight() const { return fovProbeHeight_; }

  // `debug` is a local-only dev toggle (interactive app); the default leaves
  // output unchanged, which the visual runner relies on.
  // Renders `team`'s fog-of-war view into the rect [x, x+width) x
  // [y, y+height) of `targetFramebuffer` (0 = default framebuffer): shadow
  // pass with only that team's visible casters, then ground, obstacles,
  // visible units, that team's own FOV cones, the current-actor highlight,
  // and any caller-supplied overlays. Uses scissored clears, so other panes
  // already drawn to the same framebuffer are left intact; scissor is
  // disabled again before returning.
  void RenderPane(const tactics::GameLogic& game, tactics::Team team, bool fogActive,
                  const tactics::TeamVisibility& visibility, const OrbitCamera& camera, int x,
                  int y, int width, int height, const PaneOverlays& overlays = {},
                  GLuint targetFramebuffer = 0, const RenderDebugOptions& debug = {});

  // The camera see-through pass's result from the last RenderPane for
  // `team`'s pane (tests, issue #461), empty before the first pass:
  //  - FadedBuildings: per Scene::buildings entry, faded as a whole.
  //  - PlainFadedBuildings: faded as a plain translucent shell (enterable,
  //    but nothing the pane must show is inside, so no interior is drawn).
  //  - FadedSurfaces: per Scene::walkSurfaces entry, drawn see-through.
  //  - FadedMassing: per Scene::massing entry, drawn see-through.
  const std::vector<char>& FadedBuildings(tactics::Team team) const {
    return fadeCache_[team == tactics::Team::Blue ? 0 : 1].fadeBuilding;
  }
  const std::vector<char>& PlainFadedBuildings(tactics::Team team) const {
    return plainBuilding_[team == tactics::Team::Blue ? 0 : 1];
  }
  const std::vector<char>& FadedSurfaces(tactics::Team team) const {
    return fadeCache_[team == tactics::Team::Blue ? 0 : 1].fadeSurface;
  }
  const std::vector<char>& FadedMassing(tactics::Team team) const {
    return fadeCache_[team == tactics::Team::Blue ? 0 : 1].fadeMassing;
  }

 private:
  Shader unlitShader_;
  Shader litShader_;
  Shader figureLitShader_;
  Shader colorShader_;
  Shader coneSurfaceShader_;
  Shader depthShader_;
  Shader figureDepthShader_;
  Shader thermalSensorShader_;
  AmbientOcclusion thermalOcclusion_;
  // Voxel AO occupancy grids (issue #447), one per pane team: during
  // timeline replay the two panes can render different worlds (separate
  // GameLogic instances), and a shared grid would re-bake on every pane
  // switch. Baked lazily, only while voxel AO is enabled.
  VoxelAoGrid voxelAoGrids_[2];
  GLuint thermalSceneTex_ = 0;
  GLuint thermalSensorVao_ = 0;
  int thermalSceneWidth_ = 0;
  int thermalSceneHeight_ = 0;
  void ApplyThermalSensor(int x, int y, int width, int height);
  // Issue #405: points the overlay shaders' CrossfadeWeight at the pane's
  // crossfade target (pane origin x, y), or switches it off.
  void SetCrossfadeOverlay(bool active, int x, int y);
  CubeMesh cubeMesh_;
  SphereMesh sphereMesh_;
  FigureMesh figureMesh_;
  LineMesh pathLine_;
  ColorTriangleMesh fovConeMesh_;
  ColorTriangleMesh aimOverlayMesh_;  // "+" aim selector / free-aim markers.
  // One planned/aiming shot cone's cached geometry (issue #394): the
  // translucent shell and a single batched world-space receiver mesh (ground
  // slab, in-reach sidewalk slabs and obstacle boxes) for the footprint
  // pass. Rebuilt only when the cone or the obstacles change; drawing each
  // in-reach obstacle as its own uModel'd cube was hundreds of draw calls
  // per cone per frame, which dropped planning-phase frame rates once a few
  // shots were planned.
  struct ShotConeCache {
    int unitId = -1;
    unsigned long long sightRevision = 0;  // 0 = never built.
    glm::vec3 apex{0.0f};
    glm::vec3 axis{0.0f};
    float tanHalf = -1.0f;
    float fadeRange = -1.0f;
    float range = 0.0f;  // Clipped to the first obstacle on the axis.
    unsigned lastUsed = 0;  // shotConeClock_ pane stamp, for eviction.
    ColorTriangleMesh surface;
    LitTriangleMesh receivers;
  };
  std::vector<ShotConeCache> shotConeCache_;
  unsigned shotConeClock_ = 0;
  ShotConeCache& AcquireShotConeCache(int unitId);
  void DrawShotCone(const glm::mat4& viewProj, const tactics::Unit& unit,
                    const std::vector<const tactics::Unit*>& litUnits,
                    const std::vector<tactics::Obstacle>& obstacles,
                    const std::vector<tactics::AABB>& sidewalks, float mapHalfExtent,
                    unsigned long long sightRevision, const glm::vec3* aimPoint);
  // The scene content hashes (FovSceneFingerprint / FadeGeometryKey) walk
  // every obstacle footprint, deck and massing detail -- milliseconds per
  // call on a dense city. Every mutation of that geometry goes through
  // GameLogic::OnWorldChanged (world changes, rubble settling, Reset), which
  // rebuilds the sight obstacles and stamps a process-unique SightRevision,
  // so the hashes only need recomputing when the revision moves.
  unsigned long long sceneFingerprintRevision_ = 0;  // 0 = never computed.
  unsigned long long sceneFingerprintValue_ = 0;
  unsigned long long fadeKeyRevision_ = 0;
  unsigned long long fadeKeyValue_ = 0;
  // Reuse FOV cone geometry until the unit or map changes.
  struct FovConeCache {
    int unitId = -1;
    glm::vec3 eye{0.0f};
    float facingYaw = 0.0f;
    unsigned long long sightRevision = 0;
    std::vector<glm::vec3> points;
  };
  std::vector<FovConeCache> fovConeCache_;
  std::vector<tactics::Obstacle> fovKeyObstacles_;
  std::vector<tactics::AABB> fovKeySidewalks_;
  float fovKeyMapHalfExtent_ = 0.0f;
  // Issue #256: cached result of the camera-occlusion see-through raycasts,
  // one slot per pane team. The fade flags are a pure function of (camera
  // position, probe points, occluder geometry); while planning, frames
  // usually repeat all three exactly, so the O(rays x occluders) pass is
  // skipped. Geometry is content-hashed, not address-keyed, for the same
  // reason as the terrain mesh key below.
  struct FadeCache {
    bool valid = false;
    glm::vec3 cameraPos{0.0f};
    uint64_t geometryKey = 0;
    std::vector<glm::vec3> probes;
    std::vector<char> roofHeld;  // Buildings whose roof holds one of the team's figures.
    std::vector<char> fadeObstacle, fadeSurface, fadeMassing, fadeBuilding;
    std::vector<char> directSurface;  // Surfaces crossing a probe ray themselves.
    std::vector<char> fadeChunk;      // Per debris chunk (debrisChunks_).
    unsigned debrisGeneration = 0;    // debrisGeneration_ the chunk flags were computed for.
    bool anyFaded = false;
  };
  FadeCache fadeCache_[2];
  // Eased see-through transition (0 = opaque, 1 = fully faded) per occluder,
  // one slot per pane team. The cached fade flags above are the *targets*;
  // these levels chase them over kFadeSeconds so a block eases in and out
  // instead of popping. A block is drawn translucent while its level > 0.
  struct FadeLevels {
    bool valid = false;
    std::chrono::steady_clock::time_point last;
    std::vector<float> obstacle, surface, massing, building, chunk;
  };
  FadeLevels fadeLevels_[2];
  std::vector<char> plainBuilding_[2];  // Last pass's plain-shell buildings, per pane.
  // The see-through pass's translucent geometry (issue #400): every faded
  // wall piece, slab and massing detail merged into one mesh, drawn as a few
  // index ranges ("steps", one per run of pieces sharing shader state, in
  // the original nearest-first order) instead of one mesh upload and draw
  // call per piece per frame. Rebuilt only when `key` (a content hash of the
  // piece list and its geometry) changes, i.e. not while the camera rests.
  struct FadedBatch {
    struct Step {
      enum class Kind { Run, Box, TunnelRoof };
      Kind kind = Kind::Run;
      int material = 0;  // ThermalMaterial.
      glm::vec4 color{0.0f};
      int stair = -1;           // Interior surfaces: 1 stair flight, 0 floor slab.
      bool pronounced = false;  // Interior surfaces: drawn at the interior opacity.
      GLsizei firstIndex = 0, indexCount = 0;  // Run.
      int index = -1;  // Box: obstacle index. TunnelRoof: walk-surface index.
    };
    LitTriangleMesh mesh;
    std::vector<Step> steps;
    uint64_t key = 0;
    bool valid = false;
  };
  // Per pane (team), like fadeCache_: interior surfaces, the shell, and the
  // shell as the outline G-buffer pass draws it (wall long faces only).
  FadedBatch fadedInterior_[2], fadedShell_[2], fadedShellMark_[2];
  // Hand-inked outline segments of the see-through pass (window/doorway
  // frames over interiors, floor slabs under other slabs), per pane; rebuilt
  // when the camera or the faded set changes.
  struct OpeningEdgeCache {
    bool valid = false;
    uint64_t key = 0;
    std::vector<glm::vec3> nearSegments, farSegments, coveredSegments;
  };
  OpeningEdgeCache openingEdgeCache_[2];
  TriangleMesh highlightRing_;
  ColorTriangleMesh frontierFill_;
  LineMesh frontierBorder_;
  // Boundary segments lying under a higher reached storey, drawn dimmer so
  // the floor closest to the camera keeps the full-strength line.
  LineMesh frontierBorderDim_;
  // Frontier geometry is rebuilt only when the field changes.
  const tactics::ReachField* frontierKeyField_ = nullptr;
  glm::vec2 frontierKeyOrigin_{0.0f};
  float frontierKeyBudget_ = -1.0f;
  int frontierKeyRevision_ = -1;  // Field contents change with blockers' plans.
  int frontierKeyThermal_ = 0;  // 0 off, 1 white-hot, 2 black-hot.
  bool frontierKeyCover_ = false;  // Whether the frontier was built in cover view.
  ColorTriangleMesh ziplineFill_;
  LineMesh ziplineBorder_;
  LineMesh ziplineBorderDim_;
  std::vector<glm::vec4> ziplineKey_;  // (minX, minZ, budget, zipline) per region.
  // Terrain ground mesh, rebuilt only when the scene's heightfield changes.
  // Keyed on the field's contents, not its address: successive scenes can
  // reuse the same storage address (e.g. stack-allocated GameLogic
  // instances), which an address key would mistake for "unchanged".
  LitTriangleMesh terrainMesh_;
  LitTriangleMesh terrainRaisedMesh_;  // Concrete level tops and cliff faces of a city.
  // Slabs restoring the level over each tunnel bore (issue #156), grouped
  // by roof walk-surface index so the camera see-through pass can skip a
  // roof hiding a figure or frontier in the tunnel and blend it back in.
  LitTriangleMesh tunnelRoofMesh_;
  LitTriangleMesh terrainRoadMesh_, terrainSidewalkMesh_, terrainStairMesh_;
  unsigned long long pavementKey_ = 0;
  // Reused scratch mesh for polygon prisms and road/deck patches. Geometry
  // is already in world space, so the same upload path works in shadow and
  // lit passes without approximating wedges by their AABB.
  LitTriangleMesh geometryMesh_;
  // Static street fixtures are assembled once per scene instead of
  // submitting every small cube separately each frame. The lit prop meshes
  // are grouped by material because the shader color is a uniform. Keep this
  // count in sync with StreetPropMaterial in the .cpp.
  static constexpr size_t kStreetPropMaterialCount = 11;
  LitTriangleMesh streetFurnitureMesh_;
  LitTriangleMesh streetPropDepthMesh_;
  std::array<LitTriangleMesh, kStreetPropMaterialCount> streetPropMeshes_;
  std::vector<tactics::Obstacle> streetFurnitureKey_;
  std::vector<tactics::StreetProp> streetPropKey_;
  // Trees baked into a regular static mesh, like the street fixtures: the
  // same mesh serves the lit pass, the sun shadow pass and the FOV mask
  // (as caster and receiver), with no instancing or tree-specific shader.
  LitTriangleMesh treeMesh_;
  std::vector<tactics::TreeDecoration> treeKey_;
  LitTriangleMesh lawnMesh_, pathMesh_, parkStoneMesh_;
  std::vector<tactics::UrbanPark> parkKey_;
  // Distant-city prisms (issues #397/#398) baked into one static lit mesh
  // per prism kind (ground/road/building/deck/sidewalk), rebuilt when the
  // scene's continuation data changes (contents, not address).
  LitTriangleMesh distantCityMeshes_[5];
  std::vector<tactics::DistantPrism> distantCityKey_;
  tactics::HeightField terrainKey_;
  GLuint shadowFbo_ = 0;
  GLuint shadowDepthTex_ = 0;
  // Issue #405: scratch target of the see-through crossfade, sized to the
  // pane: the nearest transitioning surface's depth and (alpha) eased level.
  GLuint crossfadeFbo_ = 0;
  GLuint crossfadeDepthTex_ = 0;
  GLuint crossfadeFadeTex_ = 0;
  // AO view: the pane composited with the transitioning blocks opaque.
  GLuint crossfadeColorFbo_ = 0, crossfadeColorTex_ = 0, crossfadeVao_ = 0;
  int crossfadeColorWidth_ = 0, crossfadeColorHeight_ = 0;
  int crossfadeWidth_ = 0, crossfadeHeight_ = 0;
  glm::vec3 lightDir_{0.0f, -1.0f, 0.0f};
  glm::mat4 lightSpaceMatrix_{1.0f};
  float shadowDepthRange_ = 1.0f;
  float shadowTexelMeters_ = 1.0f;

  // Issue #110 shadow-map FOV prototype. Two eye-space depth maps per unit
  // (left/right halves of the cone), plus the projective mask shader and a
  // static-geometry mesh (obstacles, decks, sidewalks, roads) built once per
  // scene so the extra passes are a couple of draw calls rather than a
  // re-tessellation.
  FovOverlayMode fovOverlayMode_ = FovOverlayMode::CpuAnalytic;
  float fovProbeHeight_ = 0.0f;
  Shader fovMaskShader_;
  Shader crossfadeHaloShader_;
  LitTriangleMesh fovSceneMesh_;
  // Pavement (sidewalk slabs/patches, roads) receives the tint but does not
  // cast into the depth maps: gameplay LOS ignores it, and a 0.12 curb as a
  // caster combs the mask edge along every sidewalk (issue #319).
  LitTriangleMesh fovPavementMesh_;
  unsigned long long fovSceneKey_ = 0;
  // Each figure's depth maps (and each free-aim sweep sector's) are kept
  // across frames and re-rendered only when its eye, heading or the scene
  // changes: figures stand still most of the time, and on tile-based
  // (mobile) GPUs writing 16 MB of depth per figure per frame is the costly
  // part. Rendered before the pane's main pass so the pane framebuffer is
  // never switched away from mid-pass.
  struct FovMapSlot {
    int unitId = -1;
    int sector = -1;  // -1: the figure's FOV cone; 0-2: a free-aim sector; 3: its planned-move ghost.
    glm::vec3 eye{0.0f};
    float yaw = 0.0f;
    bool drawTerrain = false;
    float mapHalfExtent = 0.0f;
    unsigned long long generation = 0;  // fovMapGeneration_ when rendered.
    unsigned long long lastUsed = 0;    // fovMapClock_ when last requested.
    GLuint fbo[2] = {0, 0};
    GLuint tex[2] = {0, 0};
    glm::mat4 matrix[2]{glm::mat4(1.0f), glm::mat4(1.0f)};
  };
  // One figure's mask in a DrawFovMasks call: its slot and cone half-angle.
  struct FovMask {
    int slot = -1;
    float halfFovDegrees = 0.0f;
    int layer = 0;  // 0: the call's `color`; 1: `color2`, composited over layer 0.
  };
  std::vector<FovMapSlot> fovMaps_;
  unsigned long long fovMapGeneration_ = 1;  // Bumped when the casters change.
  unsigned long long fovMapClock_ = 0;       // Counts RenderPane calls.
  // Visual-only building massing (issue #151: parapets, roof furniture,
  // awnings), one static mesh rebuilt when the scene's massing records
  // change. Drawn in the shadow and lit passes only.
  LitTriangleMesh massingMesh_;
  unsigned long long massingKey_ = 0;
  // One static facade mesh for frames, recesses and near-camera exterior
  // details. Rebuilt on scene change or damage. Only receives FOV tint,
  // never casts. Recessed openings (doors, factory
  // windows) also cut holes into their wall faces: the rectangles per
  // obstacle/edge are cached alongside the meshes.
  LitTriangleMesh facadeMesh_;
  std::unordered_map<int, std::vector<std::vector<glm::vec4>>> facadeRecessHoles_;
  unsigned long long facadeKey_ = 0;
  // All walk surfaces (decks, ramps, roof slabs, facade stoops/platforms)
  // batched into one static mesh for the shadow and lit passes; the
  // per-surface path remains only for the camera-fade re-draw.
  LitTriangleMesh deckMesh_;
  LitTriangleMesh deckCasterMesh_;  // Facade-drawn balcony slabs: shadow pass only.
  std::array<LitTriangleMesh, static_cast<size_t>(tactics::Beam::Paint::Count)> beamMeshes_;
  std::vector<tactics::Beam> beamKey_;
  unsigned long long beamOwnersKey_ = 0;
  unsigned long long deckKey_ = 0;
  LitTriangleMesh obstacleMesh_;        // Drawn prisms, recessed openings cut out.
  LitTriangleMesh obstacleCasterMesh_;  // The same, solid, for the shadow map.
  unsigned long long obstacleKey_ = 0;
  size_t ragdollWorldSeen_ = 0;  // World-log size at the last pane render.
  // Debris replay (WorldChangeKind::Debris): every chunk's rest prism --
  // the fracture cell it was knocked out of -- posed along its recorded
  // flight (tactics::DebrisPose): against the round clock during playback,
  // against a local clock for a detonation outside a round, and at rest
  // afterwards. Rubble is excluded from the static obstacle mesh and drawn
  // from this one, rebuilt only while something is falling.
  void UpdateDebris(const tactics::GameLogic& game);
  LitTriangleMesh debrisMesh_;
  // Every chunk posed as of the last rebuild, kept CPU-side so the camera
  // see-through pass can fade each chunk on its own (a chunk that blocks a
  // figure goes translucent, the rest stay solid). `min`/`max`: world AABB.
  struct DebrisChunk {
    std::vector<LitTriangleMesh::Vertex> vertices;
    std::vector<GLuint> indices;
    std::vector<uint8_t> materials;                     // Per vertex.
    std::vector<LitTriangleMesh::SurfaceFrame> frames;  // Per vertex, posed.
    glm::vec3 min{0.0f}, max{0.0f};
  };
  std::vector<DebrisChunk> debrisChunks_;
  unsigned debrisGeneration_ = 0;  // Bumped whenever debrisChunks_ is rebuilt.
  bool debrisHasGeometry_ = false;
  LitTriangleMesh debrisFovMesh_;  // The solid chunks alone, for the figures' sight maps.
  bool debrisFovHasGeometry_ = false;
  bool debrisMoving_ = false;
  unsigned long long debrisKey_ = 0;
  std::unordered_map<int, double> debrisStarted_;  // Change id -> local clock start.
  // The facade each wall chunk took with it, at launch (AppendChunkExterior),
  // keyed by Debris change id and piece. `prismMaterials` tag the chunk's
  // own faces that were outer wall (AppendChunkWallMaterials); `frames`
  // hold every vertex's masonry frame at launch, prism then trim, so the
  // courses travel with the chunk instead of sliding over it.
  struct DebrisTrim {
    std::vector<LitTriangleMesh::Vertex> vertices;
    std::vector<GLuint> indices;
    std::vector<uint8_t> materials;
    std::vector<uint8_t> prismMaterials;
    std::vector<LitTriangleMesh::SurfaceFrame> frames;
  };
  std::unordered_map<unsigned long long, DebrisTrim> debrisTrim_;
  size_t debrisLogSeen_ = 0;
  std::vector<int> surfaceBuilding_;  // Roof slab -> building, see RoofBuildings.
  unsigned long long surfaceBuildingKey_ = 0;
  // The slot holding `unit`'s depth maps looking along `facingYaw` (for
  // `sector`, see FovMapSlot), rendering them first if the cached ones are
  // stale. Binds the slot's framebuffers when it renders, so call it before
  // the pane's main pass. -1 if the maps could not be allocated.
  int AcquireFovMaps(const tactics::Unit& unit, int sector, float facingYaw, bool drawTerrain,
                     float mapHalfExtent);
  // Re-draws the static scene into the pane with the mask shader, tinted
  // `color` wherever any of `masks`' figures sees it. Leaves the pane
  // framebuffer, viewport, scissor and the FOV-overlay blend/stencil state
  // as it found them.
  void DrawFovMasks(const std::vector<FovMask>& masks, const glm::vec4& color,
                    const glm::mat4& viewProj, bool drawTerrain, float mapHalfExtent,
                    float mapRadius, bool drawTrees, const std::function<bool(int)>& skipFacade,
                    const glm::vec4& color2 = glm::vec4(0.0f));
  void DestroyFovMaps(FovMapSlot* slot);
};

}  // namespace gfx
