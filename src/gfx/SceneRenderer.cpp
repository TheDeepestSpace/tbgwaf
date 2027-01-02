#include "gfx/SceneRenderer.h"
#include "gfx/BuildingExterior.h"
#include "gfx/StreetFixtureMesh.h"

#include "gfx/FrontierField.h"
#include "gfx/Ragdoll.h"

#include "gfx/FigureRig.h"

#include <algorithm>
#include <functional>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <map>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <unordered_set>

#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "game/ActionChain.h"
#include "game/Cover.h"
#include "game/Geometry.h"
#include "game/WorldChange.h"
#include "gfx/AimGizmo.h"

using tactics::AABB;
using tactics::GameLogic;
using tactics::InputMode;
using tactics::Team;
using tactics::TeamVisibility;
using tactics::Unit;

namespace gfx {

PaneOverlays BuildPaneOverlays(const tactics::GameLogic& game, tactics::Team paneTeam,
                               const std::optional<glm::vec3>& hoveredGroundPoint) {
  PaneOverlays overlays;
  const auto selectedId = game.SelectedUnitId();
  if (!selectedId) return overlays;
  const tactics::Unit* selected = game.FindUnit(*selectedId);
  if (!selected || selected->team != paneTeam) return overlays;
  overlays.selectionHighlight = selected->position;
  if (game.Mode() == tactics::InputMode::AwaitingMoveDestination) {
    overlays.moveFrontier = game.MoveFrontier();
    overlays.moveCover = game.MoveCover();
    overlays.ziplineFrontiers = &game.ZiplineFrontiers();
    overlays.movePreviewRides = &game.MovePreviewRides();
    // A later leg is drawn at 50% alpha; the first leg is solid green.
    overlays.moveFrontierSubsequentLeg = selected->plan.type == tactics::PlannedActionType::Move &&
                                         selected->plan.movePath.size() >= 2 &&
                                         !game.AppendAwaitingAction();
    if (game.MovePreviewValid()) {
      overlays.movePreviewPath = &game.MovePreviewPath();
    } else if (hoveredGroundPoint) {
      overlays.invalidHoverHighlight = hoveredGroundPoint;
    }
  }
  if (game.Mode() == tactics::InputMode::AwaitingThrowTarget) {
    // No "+" selector for throws: the arc, bounce marks and blast ring show the aim.
    const auto& preview = game.GetAimPreview();
    const std::optional<glm::vec3> point =
        preview ? std::optional<glm::vec3>(preview->point) : hoveredGroundPoint;
    if (point) overlays.throwPreview = game.PreviewThrow(*point);
  }
  overlays.showShotCone = game.Mode() == tactics::InputMode::AwaitingShootTarget;
  if (overlays.showShotCone) {
    // Free-aim (issue #129): the aiming figure gets its 360-degree LOS
    // highlight, and a placed aim point shows as the "+" selector.
    overlays.aimShooter = selected;
    if (const auto& preview = game.GetAimPreview()) {
      overlays.aimMarker = preview->point;
    } else if (const auto& lock = game.GetLockPreview()) {
      // A staged lock-on shows the cone and "+" on the locked figure's
      // torso -- the exact point the burst will be aimed at, so the cone
      // footprint the shader paints on the figure is the real hit odds.
      if (const tactics::Unit* target = game.FindUnit(*lock)) {
        overlays.aimMarker =
            target->position + glm::vec3(0.0f, tactics::constants::kTorsoAimHeight, 0.0f);
      }
    }
    overlays.aimConeTarget = overlays.aimMarker ? overlays.aimMarker : hoveredGroundPoint;
  }
  return overlays;
}
namespace {

constexpr int kShadowMapSize = 2048;
// Large static meshes are split into this many cells per side (see
// LitTriangleMesh::SetChunkedMesh) so passes that see only part of the map
// -- each FOV depth map, the FOV mask, a zoomed-in camera -- skip the rest.
constexpr int kCullGridCells = 8;

// Keep building chunks about one block wide on the larger maps too.
// At street level a single 8x8 cell could submit several hidden blocks.
int BuildingGrid(const tactics::Scene& scene) {
  return scene.mapHalfExtent > 100.0f ? 12 : kCullGridCells;
}

// Deck/ramp slabs form one continuous ribbon but are submitted as separate
// shadow casters. A stronger-than-default slope bias keeps each shallow
// joint from shadowing the next slab while the deck still shadows geometry
// below its 0.45-unit thickness.
constexpr float kDeckShadowSlopeBias = 16.0f;
constexpr float kDeckShadowConstantBias = 64.0f;
const glm::vec3 kSetupColor(0.2f, 1.0f, 0.3f);
// The thermal HUD's "bright" green (Hud.cpp PushThermalHudStyle), used for
// move paths and reach frontiers in the AO view.
const glm::vec3 kThermalGreen(0.30f, 0.90f, 0.40f);
// Black-hot (light) view: the bright green washes out on the pale background,
// so overlays use a darker shade of it.
const glm::vec3 kThermalGreenDark(0.02f, 0.45f, 0.14f);
// Scene geometry base colors, shared by the opaque pass and the issue #136
// see-through pass so a faded block keeps its normal tint.
const glm::vec3 kObstacleColor(0.55f, 0.55f, 0.6f);
// Facade openings (issue #152): window glazing, door leafs, and the
// frame/sill/mullion trim extruded from (or lining a recess into) the walls.
const glm::vec3 kDeckColor(0.44f, 0.45f, 0.48f);

// Apparent temperatures are art-directed to the aerial black-hot reference,
// independent of visible-light paint colors. Figures are the exception: they
// keep their team color so sides stay readable (PR #178 review). Keep the
// shader IDs in sync.
// Glass (window panes and frames) is only told apart in white-hot, where
// glazing is the darkest tone; black-hot draws it as Building.
// PaintedMetal (rig safety markings) stays distinct from bare steel.
enum class ThermalMaterial { Ground = 0, Concrete, Asphalt, Building, Metal, Figure, Glass, PaintedMetal };
// White-hot void behind the city, before the debug gray-level offset.
constexpr float kWhiteHotVoid = 0.30f;

// Issue #398: half the width of the dark line drawn along a round map's
// playable circle (Scene::mapRadius).
constexpr float kBoundaryLineHalfWidth = 0.5f;
// Issue #398: past the playable circle the city fades into haze (the clear
// colour), fully hidden this far beyond the line -- about two blocks.
constexpr float kBoundaryHazeDepth = 70.0f;
// Issue #136 camera-occlusion see-through: map geometry (buildings, deck/
// ramp slabs) standing between the camera and something the player needs to
// see is drawn at this opacity instead of fully opaque. First guess per the
// issue; tune freely.
constexpr float kOccluderFadeOpacity = 0.5f;
// Inside a faded building, the floors and stairs (WalkSurface::building,
// roadmap 5.4/5.5) are what the player is trying to read through the shell,
// so they are re-drawn first and at this higher opacity, claiming their
// pixels before the walls and roof blend at kOccluderFadeOpacity: a cutaway
// rather than one uniform ghost. A floor slab that itself hides a probe (a
// figure on the storey under it) keeps the shell opacity.
constexpr float kInteriorFadeOpacity = 0.8f;
// Issue #405: a block eases into / out of its see-through opacity over this
// long (smoothstep), instead of popping.
constexpr float kFadeSeconds = 0.5f;
// Eased (smoothstep) fraction of the way to fully faded at fade `level`
// (0 opaque .. 1 fully faded, linear in time). Also the translucent look's
// share of a transitioning block's crossfade (1 - its opaque re-draw's alpha).
float EasedFadeLevel(float level) {
  level = std::clamp(level, 0.0f, 1.0f);
  return level * level * (3.0f - 2.0f * level);
}
// Opacity of a block at fade `level` whose fully faded opacity is `faded`.
float EasedFadeOpacity(float level, float faded) {
  return 1.0f + (faded - 1.0f) * EasedFadeLevel(level);
}
// Walk surfaces (decks, ramps, floors) are drawn as slabs this thick under
// their top plane; matches the gameplay LOS check (LineOfSightClear).
constexpr float kDeckThickness = 0.45f;
// Spacing of the visibility probes laid along paths and across the movement
// frontier. Finer spacing catches narrower slivers of hidden overlay at the
// cost of more camera raycasts per frame.
constexpr float kOcclusionProbeSpacing = 1.0f;

// Flat, unlit shader used for UI-ish overlays (selection highlights, the
// move-path preview line) that should stay crisp regardless of shadowing.
const std::string kUnlitVertexShaderSrc = FigureVertexShader(R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uMVP;
void main() {
  gl_Position = uMVP * SkinPosition(aPos);
}
)");

const char* kCrossfadeOverlayGlsl = R"(
// Issue #405 see-through crossfade, overlay side: an overlay fragment behind
// the nearest surface of a block mid-transition is weighted by the block's
// see-through share, as if it were blended under the block's opaque look at
// 1 - that share (see the crossfade after the see-through pass).
uniform int uCrossfadeActive;
uniform highp sampler2D uCrossfadeDepth;
uniform highp sampler2D uCrossfadeFade;
uniform highp vec2 uCrossfadeOrigin;
highp float CrossfadeWeight() {
  if (uCrossfadeActive == 0) return 1.0;
  ivec2 texel = ivec2(gl_FragCoord.xy - uCrossfadeOrigin);
  highp float nearest = texelFetch(uCrossfadeDepth, texel, 0).r;
  if (gl_FragCoord.z <= nearest + 1e-5) return 1.0;
  return texelFetch(uCrossfadeFade, texel, 0).a;
}
)";

// Splices kCrossfadeOverlayGlsl into an overlay fragment shader in place of
// its "#pragma crossfade_overlay" line.
std::string WithCrossfadeOverlay(const char* source) {
  std::string text(source);
  const std::string marker = "#pragma crossfade_overlay\n";
  const size_t at = text.find(marker);
  if (at != std::string::npos) text.replace(at, marker.size(), kCrossfadeOverlayGlsl);
  return text;
}

// Unlit shader with a per-vertex color, for gradient overlays.
const char* kColorVertexShaderSrc = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec4 aColor;
uniform mat4 uMVP;
out vec4 vColor;
void main() {
  vColor = aColor;
  gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

const char* kColorFragmentShaderSrc = R"(#version 300 es
precision mediump float;
in vec4 vColor;
layout(location = 0) out vec4 FragColor;
// Enabled only for the aim selector. Alpha 1 replaces the mask even
// while the selector's colour blends over the scene.
layout(location = 1) out vec4 BlurMask;
#pragma crossfade_overlay
void main() {
  FragColor = vec4(vColor.rgb, vColor.a * CrossfadeWeight());
  BlurMask = vec4(0.0, 0.0, 0.0, 1.0);
}
)";

// Shot-cone footprint: drawn over world boxes (ground, slabs, obstacles); each
// fragment is kept only if its world position lies inside the cone volume, so
// the cone's true intersection with every surface shows up per pixel.
const std::string kConeSurfaceVertexShaderSrc = FigureVertexShader(R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vWorld;
out vec3 vWorldNormal;
void main() {
  vec4 position = vec4(aPos, 1.0);
  vec3 normal = aNormal;
  SkinVertex(position, normal);
  vWorld = (uModel * position).xyz;
  vWorldNormal = transpose(inverse(mat3(uModel))) * normal;
  gl_Position = uMVP * position;
}
)");

const char* kConeSurfaceFragmentShaderSrc = R"(#version 300 es
precision highp float;
in vec3 vWorld;
in vec3 vWorldNormal;
uniform vec3 uApex;
uniform vec3 uAxis;
uniform vec4 uCone;   // x = tan(half angle), y = clipped range, z = fade range, w = start alpha
uniform vec3 uColor;
uniform int uRequireFacing;
out vec4 FragColor;
#pragma crossfade_overlay
void main() {
  vec3 d = vWorld - uApex;
  float t = dot(d, uAxis);
  if (t <= 0.0 || t >= uCone.y) discard;
  float radial = length(d - uAxis * t);
  if (radial > t * uCone.x) discard;
  // A figure receives the overlay only on the side the shot reaches first.
  // World boxes keep showing every cone/surface intersection (including the ground).
  if (uRequireFacing != 0 && dot(normalize(vWorldNormal), -uAxis) <= 0.0) discard;
  // Brightness tracks ShotProfileHitChance: cosine falloff from the axis to
  // the cone edge times quartic falloff with range, so the brightest part of
  // the mask is where a shot is most likely to land.
  float angleFalloff = cos(atan(radial, t) / atan(uCone.x) * 1.57079632679);
  float rangeFalloff = pow(max(1.0 - t / uCone.z, 0.0), 4.0);
  FragColor = vec4(uColor, uCone.w * angleFalloff * rangeFalloff * CrossfadeWeight());
}
)";

const char* kUnlitFragmentShaderSrc = R"(#version 300 es
precision mediump float;
uniform vec4 uColor;
uniform vec4 uColor2;
out vec4 FragColor;
#pragma crossfade_overlay
void main() {
  FragColor = vec4(uColor.rgb, uColor.a * CrossfadeWeight());
}
)";

// Issue #405 see-through crossfade, AO view: a full-pane triangle blending
// the pane composited with the transitioning blocks still opaque
// (uCrossfadeColor) over the pane at uAlpha, where no transitioning surface
// covers the pixel -- the blocks' contact shading on the ground around them
// fades with them instead of popping at the end of the transition.
const char* kCrossfadeHaloVertexShaderSrc = R"(#version 300 es
void main() {
  vec2 p = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
  gl_Position = vec4(p * 2.0 - 1.0, 0.0, 1.0);
}
)";

const char* kCrossfadeHaloFragmentShaderSrc = R"(#version 300 es
precision highp float;
uniform highp sampler2D uCrossfadeDepth;
uniform highp sampler2D uCrossfadeColor;
uniform vec2 uCrossfadeOrigin;
uniform float uAlpha;
out vec4 FragColor;
void main() {
  ivec2 texel = ivec2(gl_FragCoord.xy - uCrossfadeOrigin);
  if (texelFetch(uCrossfadeDepth, texel, 0).r < 1.0) discard;
  FragColor = vec4(texelFetch(uCrossfadeColor, texel, 0).rgb, uAlpha);
}
)";

// Static geometry and skinned figures share the same directional light,
// shadow map, and normal output for the AO composite.
const char* kLitVertexShaderSrc = R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
// Block box of the soft edge bevel (issue #448), already in world space:
// center.xyz + U-axis x, half extents (U, Y, V) + U-axis z. Zero half
// extents (the default, and the generic attribute value for meshes without
// these arrays) mark non-block geometry, which keeps hard edges.
layout(location = 5) in vec4 aBevelA;
layout(location = 6) in vec4 aBevelB;
uniform mat4 uMVP;
uniform mat4 uModel;
uniform mat4 uLightSpaceMatrix;
layout(location = 2) in float aFinish;
// LitTriangleMesh::SurfaceFrame: a debris chunk's courses, carried from its wall.
layout(location = 3) in vec3 aWallTangent;
layout(location = 4) in vec2 aWallUv;
flat out int vFinish;
out vec3 vWallTangent;
out vec2 vWallUv;
out vec3 vWorldPos;
out vec3 vWorldNormal;
out vec4 vLightSpacePos;
out vec4 vBevelA;
out vec4 vBevelB;
void main() {
  vec4 position = vec4(aPos, 1.0);
  vec3 normal = aNormal;
  SkinVertex(position, normal);
  vec4 world = uModel * position;
  vFinish = int(aFinish);
  vWallTangent = mat3(uModel) * aWallTangent;
  vWallUv = aWallUv;
  vWorldPos = world.xyz;
  vWorldNormal = transpose(inverse(mat3(uModel))) * normal;
  vLightSpacePos = uLightSpaceMatrix * world;
  vBevelA = aBevelA;
  vBevelB = aBevelB;
  gl_Position = uMVP * position;
}
)";

const char* kLitFragmentShaderSrc = R"(#version 300 es
precision highp float;
precision highp int;
flat in int vFinish;
in vec3 vWallTangent;
in vec2 vWallUv;
in vec3 vWorldPos;
in vec3 vWorldNormal;
in vec4 vLightSpacePos;
in vec4 vBevelA;
in vec4 vBevelB;
uniform vec4 uColor;
// Soft block-edge bevel (issue #448): radius in world metres (constant
// whatever the block's scale; 0 = off, the legacy hard edges bit-exactly)
// and how far the normal is turned (0 hard .. 1 fully rounded).
uniform float uBevelRadius;
uniform float uBevelStrength;
uniform vec3 uLightDir;  // Direction the light travels; surfaces face -uLightDir.
uniform vec3 uViewPos;
uniform sampler2D uShadowMap;
uniform int uDisableShadows;
uniform float uShadowDepthRange;   // World units spanned by light depth 0..1.
uniform float uShadowTexelMeters;  // World size of one shadow-map texel.
uniform int uMonochrome;
uniform int uThermal;
uniform int uThermalBlackHot;  // 1 = hot reads dark (the review reference), 0 = white-hot.
uniform vec2 uWhiteHotTone;  // x = gray level offset, y = contrast (debug sliders).
// Sun-shadow darkening under the thermal view: visibility * darkness (0 = none).
uniform float uThermalShadow;
// See-through colour redraw under the AO view only (PR #448 review): the
// composite already darkened the opaque backdrop by its screen-space/voxel
// occlusion, but the ghost blended over it got none, so its slabs read as
// flat white patches whose brightness flips with the camera angle (the
// 0.5/0.8 opacity classes are camera-dependent by design and only stay
// subtle when ghost and backdrop share a tonal range). Shading the ghost by
// the occlusion already computed for its pixel keeps the cutaway consistent
// with the world behind it. uFadedAoRect: xy = pane origin in target
// pixels, zw = pane size. uFadedAoParams: x = strength (0 = off), y = the
// composite's occlusion cap, z = its darkening factor.
uniform sampler2D uFadedAoTex;
uniform vec4 uFadedAoRect;
uniform vec2 uFadedAoUvScale;
uniform vec3 uFadedAoParams;
uniform int uThermalMaterial;  // ThermalMaterial; only figures use uColor.
// Soft-lighting look for the AO view (PR #448 follow-up): albedo lit by a
// sky/ground hemisphere ambient plus a sun diffuse term, instead of the
// flat material tones. 0 keeps the legacy output bit-identical.
uniform int uHemisphere;
uniform vec3 uSkyAmbient;     // skyColor * ambientIntensity.
uniform vec3 uGroundAmbient;  // groundColor * ambientIntensity.
uniform float uSunIntensity;
uniform float uAlbedoVariation;
// Capture pass into the AO G-buffer only: write the pixel's ambient light
// fraction to alpha for the composite's ambient-only AO. Off during the
// see-through redraw, whose alpha must stay the fade opacity for blending.
uniform int uAmbientAlphaOut;
// Exposure/contrast of the soft look, see-through redraw only: the
// composite applies the same affine pair to the captured scene, and the
// ghost blends over that output directly (1/1 = no-op).
uniform vec2 uSceneTone;
uniform int uWater;
uniform int uNpr;
// Issue #405 see-through crossfade: 1 keeps only the fragments on the
// nearest transitioning surface, whose depth the crossfade's depth-only
// pass left in uCrossfadeDepth (pane-local texels: gl_FragCoord minus
// uCrossfadeOrigin). See the crossfade after the see-through pass.
uniform int uCrossfadeNearest;
uniform highp sampler2D uCrossfadeDepth;
uniform vec2 uCrossfadeOrigin;
// With uCrossfadeNearest, AO view: 1 takes the colour from uCrossfadeColor,
// the pane composited with the transitioning blocks still opaque (contact
// shading and outlines included), instead of shading it here.
uniform int uCrossfadeSample;
uniform highp sampler2D uCrossfadeColor;
// G-buffer tags: 1 shell, 2 interior, 3 interior drawn at the shell's
// opacity, 4 stair seen through a slab, 5 solid diorama targets.
uniform int uSurfaceMark;
uniform int uCelBands;
uniform float uCelSoftness;
// Round maps (issue #398): the playable circle drawn as a thick dark line
// over every surface it crosses -- along the ground, up a wall and across
// the roof of a building on the boundary. x = radius (0 = none), y = half
// the line's width, z = depth of the haze past it (uHazeColor, the clear
// colour, reached at z beyond the circle).
uniform vec3 uBoundary;
uniform vec3 uHazeColor;
layout(location = 0) out vec4 FragColor;
// Thermal G-buffer normal. Alpha 1 = grayscale heat surface; alpha 0 = a
// surface drawn in its own color (figures), which the AO composite leaves
// chromatic.
layout(location = 1) out vec4 WorldNormal;

// Integer hash avoids sin()-dependent grain differences across GL drivers.
float ThermalHash(vec2 p) {
  uvec2 q = uvec2(ivec2(floor(p)));
  uint h = (q.x * 1664525u) ^ (q.y * 1013904223u);
  h = (h ^ (h >> 16u)) * 2246822519u;
  return float(h & 65535u) / 65535.0;
}

float ThermalNoise(vec2 p) {
  vec2 i = floor(p);
  vec2 f = fract(p);
  vec2 u = f * f * (3.0 - 2.0 * f);
  return mix(mix(ThermalHash(i), ThermalHash(i + vec2(1.0, 0.0)), u.x),
             mix(ThermalHash(i + vec2(0.0, 1.0)), ThermalHash(i + vec2(1.0, 1.0)), u.x), u.y);
}

// The wall plane at this fragment for `n` (facing the viewer): `t` along
// the courses (unnormalized), `up` across them and (u, y) on the wall. A
// debris chunk carries its frame from the wall it left (vWallTangent set),
// so the courses ride along however it tumbles; everything else projects
// its world position. False for a face that is no wall.
bool WallFrame(vec3 n, out vec3 t, out vec3 up, out vec2 uv) {
  if (dot(vWallTangent, vWallTangent) > 0.25) {
    // Seen from behind, mirror like a static wall does (t follows n).
    float s = dot(n, vWorldNormal) < 0.0 ? -1.0 : 1.0;
    t = s * normalize(vWallTangent);
    up = normalize(cross(t, n));
    uv = vec2(s * vWallUv.x, vWallUv.y);
    return true;
  }
  if (abs(n.y) > 0.01) return false;
  t = vec3(-n.z, 0.0, n.x);
  up = vec3(0.0, 1.0, 0.0);
  uv = vec2(dot(vWorldPos.xz, t.xz), vWorldPos.y);
  return true;
}

// BuildingExterior.h Finish. Project masonry in the plane of the wall
// so angled frontages keep their bond and adjacent jambs line up.
// Fade the courses before they become subpixel. No texture fetches.
vec3 FacadeColor(vec3 n) {
  if (vFinish == 0 || gl_FragCoord.w < 1.0 / 72.0) return uColor.rgb;
  if (vFinish == 4) return vec3(0.76, 0.74, 0.68);
  if (vFinish == 5) return vec3(0.24, 0.28, 0.32);
  if (vFinish == 6) return vec3(0.19, 0.29, 0.36);
  if (vFinish == 7) return vec3(0.23, 0.48, 0.47);
  if (vFinish == 8) return vec3(0.57, 0.35, 0.24);
  vec3 t, up;
  vec2 uv;
  if (!WallFrame(n, t, up, uv)) return uColor.rgb;
  float fade = 1.0 - smoothstep(0.04, 0.12, length(fwidth(uv)));
  if (fade == 0.0) return uColor.rgb;
  float stain = ThermalHash(uv * vec2(2.1, 0.29)) - 0.5;
  vec3 paint = vFinish == 2 ? vec3(0.71, 0.65, 0.56) : vec3(0.57, 0.58, 0.59);
  if (vFinish == 1) {
    vec2 brick = uv * vec2(2.4, 5.8);
    brick.x += 0.5 * mod(floor(brick.y), 2.0);
    vec2 joint = abs(fract(brick) - 0.5);
    float mortar = smoothstep(0.415, 0.5, max(joint.x, joint.y));
    paint = vec3(0.64, 0.44, 0.36) + (ThermalHash(brick) - 0.5) * 0.08 + mortar * 0.10;
  }
  return mix(uColor.rgb, paint + stain * 0.045, fade);
}

// Brick relief (Finish::Brick walls): the bond from FacadeColor as a height
// field -- 1 on a brick face, 0 deep in a mortar joint -- so the courses
// read from shading alone. The thermal views draw no paint, so without it
// a brick wall is as flat as render. Shading only: the G-buffer keeps the
// geometric normal, so contact shading and outlines ignore the relief.
float BrickHeight(vec2 uv) {
  vec2 brick = uv * vec2(2.4, 5.8);
  brick.x += 0.5 * mod(floor(brick.y), 2.0);
  vec2 joint = abs(fract(brick) - 0.5);
  return 1.0 - smoothstep(0.40, 0.48, max(joint.x, joint.y));
}

// Bumped normal for `n` (already facing the viewer) on the flat wall `face`
// (`n` differs from it only along bevelled edges); `cavity` is 1 in a joint.
// Fades out with the painted courses before they go subpixel.
vec3 BrickRelief(vec3 face, vec3 n, out float cavity) {
  cavity = 0.0;
  vec3 t, up;
  vec2 uv;
  if (vFinish != 1 || gl_FragCoord.w < 1.0 / 72.0 || !WallFrame(face, t, up, uv)) return n;
  t = normalize(t);
  float fade = 1.0 - smoothstep(0.04, 0.12, length(fwidth(uv)));
  if (fade == 0.0) return n;
  const float e = 0.003;    // Metres; well under the 15 mm bevel.
  const float depth = 0.012;  // Joint depth in metres.
  vec2 grad = vec2(BrickHeight(uv + vec2(e, 0.0)) - BrickHeight(uv - vec2(e, 0.0)),
                   BrickHeight(uv + vec2(0.0, e)) - BrickHeight(uv - vec2(0.0, e))) / (2.0 * e);
  cavity = (1.0 - BrickHeight(uv)) * fade;
  return normalize(n - fade * depth * (grad.x * t + grad.y * up));
}

vec4 WithBoundary(vec4 color) {
  if (uBoundary.x <= 0.0) return color;
  float past = length(vWorldPos.xz) - uBoundary.x;
  float d = abs(past);
  float aa = max(fwidth(d), 1e-3);
  // Never thinner than a pixel or so, so it still reads zoomed far out.
  float halfWidth = max(uBoundary.y, 0.67 * aa);
  float line = 1.0 - smoothstep(halfWidth - aa, halfWidth + aa, d);
  // Pure black in the white-hot (Dark mode) view; dark gray otherwise.
  vec3 lineColor = (uThermal != 0 && uThermalBlackHot == 0) ? vec3(0.0) : vec3(0.2, 0.2, 0.21);
  vec3 rgb = mix(color.rgb, lineColor, line * 0.95);
  // The surrounding city fades out into the haze past the line: thick
  // exponential fog, normalised to be opaque uBoundary.z beyond it.
  float haze = uBoundary.z > 0.0 && past > 0.0
                   ? clamp((1.0 - exp(-3.0 * past / uBoundary.z)) / 0.950213, 0.0, 1.0)
                   : 0.0;
  return vec4(mix(rgb, uHazeColor, haze), color.a);
}

// Soft, chamfered-looking block edges (issue #448): within uBevelRadius of
// a block edge, follow the surface normal of the block's box with its edges
// rounded at that radius -- the normal turns toward the adjacent face, so
// edges catch light, shadow and AO softly while the geometry stays a hard
// prism. The box comes in per vertex (vBevelA/vBevelB: center, half extents
// along its local U/Y/V axes, U a unit XZ direction for yawed pieces); zero
// half extents mark non-block geometry (ground, figures, debris prisms),
// which keeps hard edges. uBevelStrength blends between the hard and the
// rounded normal.
vec3 BevelNormal(vec3 n) {
  if (uBevelRadius <= 0.0 || uBevelStrength <= 0.0) return n;
  vec3 h = vBevelB.xyz;
  if (h.x <= 0.0 || h.y <= 0.0 || h.z <= 0.0) return n;
  // Thin pieces cap the radius so opposite faces never share a bevel.
  float r = min(uBevelRadius, min(h.x, min(h.y, h.z)) * 0.95);
  if (r <= 0.0) return n;
  vec2 u = vec2(vBevelA.w, vBevelB.w);  // The box's U axis in world XZ.
  vec3 d = vWorldPos - vBevelA.xyz;
  vec3 p = vec3(dot(d.xz, u), d.y, dot(d.xz, vec2(-u.y, u.x)));
  vec3 q = abs(p) - (h - vec3(r));
  vec3 rounded = max(q, vec3(0.0));
  float len = length(rounded);
  if (len < 1e-5) return n;
  vec3 soft = sign(p) * (rounded / len);
  vec3 world = vec3(soft.x * u.x - soft.z * u.y, soft.y, soft.x * u.y + soft.z * u.x);
  return normalize(mix(n, world, uBevelStrength));
}

// `normal` is the shading normal (the terminator must match the diffuse
// term); `surface` is the rasterized triangle's own normal, which is what
// the depth map holds and so what the slope-scaled bias must follow.
// They differ on smooth-shaded meshes: tree canopies carry radial normals
// from the crown's center, so a lobe facet steep to the sun was biased as
// if it faced it and self-shadowed in speckles (issue #576).
float ComputeShadow(vec3 normal, vec3 surface) {
  if (uDisableShadows == 1) return 0.0;
  // 2: a see-through block. Its own shadow-map entry would darken it, so the
  // shadow fades out as it goes translucent (alpha 1 -> 0.8) instead of
  // vanishing the instant it starts to fade, which read as a pop.
  float shadowScale = uDisableShadows == 2 ? clamp((uColor.a - 0.8) / 0.2, 0.0, 1.0) : 1.0;
  if (shadowScale <= 0.0) return 0.0;
  // A face turned away from the sun is in its own shadow whatever the map
  // says. The slope-scaled bias below is at its largest there, so the map
  // alone left such walls lit within a bias of their roof line and corners
  // (the AO view shades by this value without an N.L term). Ramp in over
  // the last few degrees before the terminator.
  float facing = dot(normal, -uLightDir);
  float selfShadow = 1.0 - smoothstep(0.0, 0.08, facing);
  if (selfShadow >= 1.0) return shadowScale;
  vec3 proj = vLightSpacePos.xyz / vLightSpacePos.w;
  proj = proj * 0.5 + 0.5;
  if (proj.x < 0.0 || proj.x > 1.0 || proj.y < 0.0 || proj.y > 1.0 || proj.z > 1.0) {
    return selfShadow * shadowScale;  // Outside the light's frustum: no cast shadow.
  }
  float currentDepth = proj.z;
  // Bias in world units (issue #519), converted to normalized light depth.
  // The texel term is one texel of constant slack plus the depth the
  // receiver's own slope spans across the 3x3 PCF footprint; the floor
  // (5-20 cm, steeper for grazing surfaces) absorbs the gap between drawn
  // surfaces and their simplified shadow casters (solid walls behind
  // recessed facades, prop depth proxies). Neither depends on the map's
  // size or the light depth range.
  float cosTheta = clamp(dot(surface, -uLightDir), 0.0, 1.0);
  float tanTheta = min(sqrt(1.0 - cosTheta * cosTheta) / max(cosTheta, 1e-3), 6.0);
  float biasMeters = max(uShadowTexelMeters * (1.0 + 1.5 * tanTheta),
                         0.05 + 0.15 * (1.0 - cosTheta));
  float bias = biasMeters / uShadowDepthRange;
  vec2 texelSize = 1.0 / vec2(textureSize(uShadowMap, 0));
  float shadow = 0.0;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      float sampledDepth = texture(uShadowMap, proj.xy + vec2(x, y) * texelSize).r;
      shadow += (currentDepth - bias) > sampledDepth ? 1.0 : 0.0;
    }
  }
  return max(shadow / 9.0, selfShadow) * shadowScale;
}

float FadedAoShade() {
  if (uFadedAoParams.x <= 0.0) return 1.0;
  vec2 paneUV = clamp((gl_FragCoord.xy - uFadedAoRect.xy) / uFadedAoRect.zw,
                      vec2(0.0), vec2(1.0));
  vec2 texel = 1.0 / vec2(textureSize(uFadedAoTex, 0));
  // The occlusion texture holds the raw, per-pixel-dithered pass (the
  // composite smooths it with a bilateral blur); a small box average keeps
  // that grain off the ghost. Taps clamp to the pane's corner of the
  // grow-only target: texels beyond it hold stale data.
  vec2 maxUV = uFadedAoUvScale - texel * 0.5;
  float ao = 0.0;
  for (int dy = -1; dy <= 1; ++dy) {
    for (int dx = -1; dx <= 1; ++dx) {
      vec2 uv = paneUV * uFadedAoUvScale + vec2(dx, dy) * texel;
      ao += texture(uFadedAoTex, clamp(uv, vec2(0.0), maxUV)).r;
    }
  }
  float occ = min(ao / 9.0 * uFadedAoParams.x, uFadedAoParams.y);
  return 1.0 - occ * uFadedAoParams.z;
}

// Soft-lighting shading (uHemisphere): the material's grayscale tone as
// albedo, lit by the hemisphere ambient (cool sky above, warm ground bounce
// below) plus a slightly warm sun diffuse. Sun shadows (`shadowAtten`, the
// shadow lookup scaled by the AO view's sliders) attenuate only the sun
// term, so shade settles at the ambient's cool mid tone instead of going
// black. `p` is the caller's dominant-face projection for the albedo noise.
vec4 HemisphereShade(float albedoTone, vec3 normal, vec2 p, float shadowAtten) {
  vec3 albedo = vec3(albedoTone);
  if (uAlbedoVariation > 0.0) {
    // Per-material chroma: faint warm masonry/ground against cool asphalt,
    // metal and glazing -- matte tone shifts, not gloss.
    vec3 tint = vec3(1.0);
    if (uThermalMaterial == 3) tint = vec3(1.03, 1.00, 0.95);
    else if (uThermalMaterial == 2) tint = vec3(0.96, 0.97, 1.01);
    else if (uThermalMaterial == 4) tint = vec3(0.94, 0.97, 1.03);
    else if (uThermalMaterial == 6) tint = vec3(0.90, 0.95, 1.05);
    else if (uThermalMaterial == 0) tint = vec3(1.02, 1.00, 0.96);
    // Low-frequency patchiness at building scale plus a medium grain, so
    // adjacent roofs and wall bays stop reading as one continuous sheet.
    float blotch = (ThermalNoise(p * 0.055) - 0.5) * 0.22 +
                   (ThermalNoise(p * 0.45) - 0.5) * 0.06;
    albedo *= mix(vec3(1.0), tint, uAlbedoVariation);
    albedo *= 1.0 + blotch * uAlbedoVariation;
  }
  float sky = clamp(normal.y * 0.5 + 0.5, 0.0, 1.0);
  vec3 ambient = mix(uGroundAmbient, uSkyAmbient, sky);
  float diffuse = max(dot(normal, -uLightDir), 0.0);
  vec3 direct = vec3(1.0, 0.97, 0.92) * (uSunIntensity * diffuse * (1.0 - shadowAtten));
  vec3 color = albedo * (ambient + direct);
  color *= FadedAoShade();  // See-through redraw only (1.0 elsewhere).
  vec4 result = WithBoundary(vec4(clamp(color, 0.0, 1.0), uColor.a));
  // Tonemap after the boundary haze, matching the composite's order on the
  // captured backdrop (it tonemaps the already-hazed scene).
  if (uSceneTone.x != 1.0) result.rgb *= uSceneTone.x;
  if (uSceneTone.y != 1.0) result.rgb = (result.rgb - 0.5) * uSceneTone.y + 0.5;
  if (uAmbientAlphaOut != 0) {
    float ambientLum = dot(ambient, vec3(0.299, 0.587, 0.114));
    float directLum = dot(direct, vec3(0.299, 0.587, 0.114));
    result.a = ambientLum / max(ambientLum + directLum, 1e-4);
  }
  return result;
}

void main() {
  if (uCrossfadeNearest != 0) {
    float nearest =
        texelFetch(uCrossfadeDepth, ivec2(gl_FragCoord.xy - uCrossfadeOrigin), 0).r;
    // A few 24-bit depth steps of slack: the same draw, so only quantization
    // separates this fragment from the stored nearest depth.
    if (gl_FragCoord.z > nearest + 4.0 / 16777215.0) discard;
    if (uCrossfadeSample != 0) {
      FragColor = vec4(
          texelFetch(uCrossfadeColor, ivec2(gl_FragCoord.xy - uCrossfadeOrigin), 0).rgb,
          uColor.a);
      WorldNormal = vec4(0.5, 1.0, 0.5, 1.0);
      return;
    }
  }
  // `face` is the flat geometric normal the masonry is projected on; a
  // bevelled edge turns `normal` away from it.
  vec3 face = normalize(vWorldNormal);
  vec3 normal = BevelNormal(face);
  vec3 viewDir = normalize(uViewPos - vWorldPos);
  if (dot(normal, viewDir) < 0.0) normal = -normal;
  if (dot(face, viewDir) < 0.0) face = -face;
  // Flat triangle normal from screen-space derivatives (taken here, in
  // uniform control flow), turned to the side `face` is on.
  vec3 surface = normalize(cross(dFdx(vWorldPos), dFdy(vWorldPos)));
  if (dot(surface, face) < 0.0) surface = -surface;
  // Alpha tags see-through geometry for its outline-only pass: 0.75 the
  // faded shell, 0.5 the pronounced interior, 0.625 an interior surface at
  // the shell's opacity, 0.375 a stair seen through a floor slab
  // (AmbientOcclusion kFadedOutline).
  float tag = 1.0;
  if (uSurfaceMark == 1) tag = 0.75;
  if (uSurfaceMark == 2) tag = 0.5;
  if (uSurfaceMark == 3) tag = 0.625;
  if (uSurfaceMark == 4) tag = 0.375;
  // Flags and grenades keep their material shading but stay sharp.
  if (uSurfaceMark == 5) tag = 0.875;
  WorldNormal = vec4(normal * 0.5 + 0.5, tag);
  // Lit and thermal shading see the brick courses; shadows, texture
  // projection and the G-buffer keep the flat wall.
  float cavity;
  vec3 bumped = BrickRelief(face, normal, cavity);

  float diffuse = max(dot(uNpr != 0 ? normal : bumped, -uLightDir), 0.0);
  float shadow = ComputeShadow(face, surface);
  const float kAmbient = 0.35;
  float lit = kAmbient + (1.0 - shadow) * diffuse * 0.65;
  // Masonry finishes (FacadeColor) or the flat colour, plus water streaks.
  vec3 paint = FacadeColor(face);
  if (uWater != 0) {
    // World-anchored wind streaks. Smooth the highlights in the distance.
    vec2 p = vWorldPos.xz * vec2(0.32, 1.6);
    float wave = ThermalNoise(p + 2.0 * ThermalNoise(p * 0.36));
    float glint = smoothstep(0.76, 0.90, wave) * (1.0 - smoothstep(0.25, 1.2, fwidth(p.y)));
    paint += vec3(0.12 * wave + 0.25 * glint);
  }
  if (uNpr != 0) {
    // Soft cel bands: quantise the sun term with smoothstep steps whose
    // width is uCelSoftness of a band, so tones step without harsh seams.
    float bands = float(max(uCelBands, 2));
    float t = (1.0 - shadow) * diffuse * bands;
    float width = max(uCelSoftness, 0.02) * 0.5;
    float stepped = 0.0;
    for (int i = 1; i < 16; ++i) {
      if (i >= uCelBands) break;
      stepped += smoothstep(float(i) - width, float(i) + width, t);
    }
    float cel = stepped / (bands - 1.0);
    if (uThermalMaterial == 5) {
      WorldNormal.a = 0.0;
      float shade = 0.82 + 0.18 * max(dot(normal, viewDir), 0.0);
      FragColor = vec4(uColor.rgb * shade, uColor.a);
      return;
    }
    float gray = dot(paint, vec3(0.299, 0.587, 0.114));
    // Lift toward mid-gray so the comic palette stays soft, not harsh.
    gray = mix(0.55, gray, 0.6);
    FragColor = WithBoundary(vec4(vec3(gray * (kAmbient + cel * 0.65)), uColor.a));
    return;
  }
  if (uThermal != 0) {
    // Pale clay-like surroundings from the AO reference, with subtle
    // material differences. Contact shading is applied in screen space
    // after the opaque pass.
    if (uThermalMaterial == 5) {
      // Figures keep their team color in both polarities so sides stay
      // readable; a small view-dependent falloff rounds limbs without
      // sun lighting.
      float shade = 0.82 + 0.18 * max(dot(normal, viewDir), 0.0);
      WorldNormal.a = 0.0;
      FragColor = vec4(uColor.rgb * shade, uColor.a);
      return;
    }
    // Optional sun shadows (debug sliders; 0 skips the shadow-map lookup).
    float shadowAtten = uThermalShadow > 0.0 ? ComputeShadow(face, surface) * uThermalShadow : 0.0;
    float sunShade = (1.0 - shadowAtten) * FadedAoShade();
    float heat;
    float skyFacing = clamp(bumped.y, 0.0, 1.0);
    // Project onto the dominant face: walls get 2D texture too, instead
    // of stretching ground noise into vertical stripes. Fine detail fades
    // out when smaller than a pixel so distant roofs do not shimmer.
    vec3 axis = abs(normal);
    vec2 p = axis.y >= max(axis.x, axis.z) ? vWorldPos.xz :
             (axis.x > axis.z ? vWorldPos.zy : vWorldPos.xy);
    float fineWeight = 1.0 - smoothstep(0.15, 0.6, length(fwidth(p)));
    float textureHeat = (ThermalNoise(p * 0.45) - 0.5) * 0.45 +
                        (ThermalNoise(p * 2.5) - 0.5) * 0.35 +
                        (ThermalNoise(p * 9.0) - 0.5) * 0.20 * fineWeight;
    if (uThermalBlackHot == 0 && uWater == 0) {
      // White-hot is not an inverted black-hot (issue #420, PR #421 review):
      // tones follow the aerial reference frame -- sky-facing surfaces
      // lightest, walls darker, glazing darkest -- with a mild per-facade
      // offset (sun-warmed sides) so blocks keep their form. Contact
      // shading then darkens crevices exactly as in black-hot.
      const float roofT = 0.62, wallT = 0.38, paveT = 0.50, roadT = 0.44, glassT = 0.15;
      float tone;
      if (uThermalMaterial == 6 || vFinish == 6) {
        tone = glassT + textureHeat * 0.02;
      } else if (uThermalMaterial == 3) {
        tone = mix(wallT, roofT, skyFacing) + textureHeat * mix(0.06, 0.05, skyFacing);
        tone -= max(-bumped.y, 0.0) * 0.15;
      } else if (uThermalMaterial == 2) {
        tone = roadT + textureHeat * 0.05;
      } else if (uThermalMaterial == 1) {
        tone = mix(wallT + 0.04, paveT, skyFacing) + textureHeat * 0.05;
      } else if (uThermalMaterial == 4) {
        tone = 0.80 + textureHeat * 0.03;
      } else if (uThermalMaterial == 7) {
        tone = 0.72 - 0.30 * dot(paint, vec3(0.299, 0.587, 0.114)) + textureHeat * 0.03;
      } else {
        tone = paveT - 0.04 + textureHeat * 0.07;
      }
      if (uThermalMaterial != 6 && vFinish != 6) {
        float side = dot(normalize(vec3(bumped.x, 0.0, bumped.z) + vec3(1e-5)),
                         normalize(vec3(-0.6, 0.0, 0.8)));
        tone += side * (1.0 - abs(bumped.y)) * 0.07;
      }
      // Mortar joints sit back from the face: a shallow crevice.
      tone -= cavity * 0.06;
      // Debug sliders: contrast pivots on the road tone, gray level shifts
      // the whole image (the void follows it on the CPU side).
      tone = (tone - roadT) * uWhiteHotTone.y + roadT + uWhiteHotTone.x;
      if (uHemisphere != 0) {
        FragColor = HemisphereShade(clamp(tone, 0.0, 1.0), bumped, p, shadowAtten);
        return;
      }
      tone *= sunShade;
      FragColor = WithBoundary(vec4(vec3(clamp(tone, 0.0, 1.0)), uColor.a));
      return;
    }
    if (uWater != 0) {
      heat = 0.58 - paint.r;
    } else if (uThermalMaterial == 7) {
      // Keep painted safety markings distinct from bare steel in the AO view.
      heat = 0.42 - 0.40 * dot(paint, vec3(0.299, 0.587, 0.114));
    } else if (uThermalMaterial == 3) {
      heat = mix(0.15, 0.018, skyFacing) +
             textureHeat * mix(0.035, 0.015, skyFacing);
      // Undersides retain a darker tone; never use visible-light shadows.
      heat += max(-bumped.y, 0.0) * 0.15;
    } else if (uThermalMaterial == 2) {
      heat = 0.20 + textureHeat * 0.045;
    } else if (uThermalMaterial == 1) {
      heat = mix(0.17, 0.07, skyFacing) + textureHeat * 0.03;
    } else if (uThermalMaterial == 4) {
      heat = 0.13 + textureHeat * 0.025;
    } else {
      heat = 0.09 + textureHeat * 0.05;
    }
    heat += (1.0 - max(dot(bumped, viewDir), 0.0)) * 0.018;
    heat += cavity * 0.06;  // Recessed mortar joints read dark.
    if (uHemisphere != 0) {
      FragColor = HemisphereShade(clamp(1.0 - heat, 0.0, 1.0), bumped, p, shadowAtten);
      return;
    }
    float gray = (1.0 - heat) * sunShade;
    FragColor = WithBoundary(vec4(vec3(clamp(gray, 0.0, 1.0)), uColor.a));
    return;
  }
  // The plain lit view needs no normals. Reuse attachment 1 for the
  // same blur mask as the AO/NPR composite (red 0 keeps a target sharp).
  WorldNormal = vec4(tag == 1.0 ? 1.0 : 0.0);
  vec3 base = paint;
  if (uMonochrome != 0) base = vec3(dot(base, vec3(0.299, 0.587, 0.114)));
  FragColor = WithBoundary(vec4(base * lit, uColor.a));
}
)";

// Optics act on the world image before symbology is drawn. A small blur
// removes razor-sharp polygon edges; subtle detector grain follows it.
// No temporal noise: paused frames and regression captures stay stable.
const char* kThermalSensorVertexShaderSrc = R"(#version 300 es
out vec2 vUV;
void main() {
  vUV = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
  gl_Position = vec4(vUV * 2.0 - 1.0, 0.0, 1.0);
}
)";

const char* kThermalSensorFragmentShaderSrc = R"(#version 300 es
precision highp float;
precision highp int;
in vec2 vUV;
uniform sampler2D uScene;
out vec4 FragColor;
void main() {
  vec2 size = vec2(textureSize(uScene, 0));
  vec2 texel = 1.0 / size;
  // Per channel: the world is gray, but figures carry their team color.
  vec3 rgb = texture(uScene, vUV).rgb * 0.40;
  rgb += texture(uScene, vUV + vec2(texel.x, 0.0)).rgb * 0.15;
  rgb += texture(uScene, vUV - vec2(texel.x, 0.0)).rgb * 0.15;
  rgb += texture(uScene, vUV + vec2(0.0, texel.y)).rgb * 0.15;
  rgb += texture(uScene, vUV - vec2(0.0, texel.y)).rgb * 0.15;
  uvec2 p = uvec2(vUV * size);
  uint h = (p.x * 1664525u) ^ (p.y * 1013904223u);
  h = (h ^ (h >> 16u)) * 2246822519u;
  rgb += (float(h & 65535u) / 65535.0 - 0.5) * 0.012;
  FragColor = vec4(clamp(rgb, 0.0, 1.0), 1.0);
}
)";

// Depth-only shader for the shadow map pass.
const char* kDepthVertexShaderSrc = R"(
layout(location = 0) in vec3 aPos;
uniform mat4 uLightMVP;
void main() {
  gl_Position = uLightMVP * SkinPosition(aPos);
}
)";

const char* kDepthFragmentShaderSrc = R"(#version 300 es
precision mediump float;
void main() {}
)";

// Issue #110: per-unit projective FOV mask. The static scene is re-drawn
// with this shader after the lit pass (depth test LEQUAL, no depth writes):
// a fragment is tinted when, for any of the pass's figures, it faces that
// figure's eye, lies inside its horizontal cone (analytic, so the cone's
// angular edges stay crisp), and its eye sightline passes a depth test
// against one of the figure's two eye-space depth maps. Flat tint, no
// attenuation or N.L -- this is a mask, not lighting. Everything else is
// discarded, which also keeps the stencil untouched so overlapping masks of
// a team with more figures than one pass takes don't stack (see RenderPane).
constexpr int kFovMapWidth = 1024;
constexpr int kFovMapHeight = 2048;
// Each of the two maps covers half the cone's azimuth plus a small overlap
// so the seam between them never shows; the fragment shader cuts the exact
// cone edge analytically.
constexpr float kFovMapHalfSplitDegrees = tactics::constants::kShootHalfFovDegrees * 0.5f;
constexpr float kFovMapHalfAzimuthDegrees = kFovMapHalfSplitDegrees + 1.5f;
// Vertical half-angle. The ground right under a standing viewer (closer
// than eyeHeight / tan(60 deg) = 0.87 units) and anything steeper than 60
// degrees above the eye fall outside both maps and stay untinted.
constexpr float kFovMapHalfElevationDegrees = 60.0f;
constexpr float kFovMapNear = 0.2f;
// Figures one mask pass tests (two depth maps each, on texture units 1..12).
// Unrolled in the shader below: GLSL ES 3.00 only indexes sampler arrays
// with constant expressions.
constexpr int kFovMasksPerPass = 6;
// Issue #405: texture units of the see-through crossfade's scratch target,
// past the FOV mask maps (units 1 .. 2 * kFovMasksPerPass).
constexpr GLenum kCrossfadeDepthUnit = 2 * kFovMasksPerPass + 1;
constexpr GLenum kCrossfadeFadeUnit = 2 * kFovMasksPerPass + 2;
constexpr GLenum kCrossfadeColorUnit = 2 * kFovMasksPerPass + 3;
// A figure's cached depth maps are freed after this many RenderPane calls
// without being used (it died, stopped aiming, or the scene changed).
constexpr unsigned long long kFovMapIdlePanes = 120;

const char* kFovMaskVertexShaderSrc = R"(#version 300 es
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vWorldPos;
out vec3 vWorldNormal;
void main() {
  vec4 world = uModel * vec4(aPos, 1.0);
  vWorldPos = world.xyz;
  vWorldNormal = transpose(inverse(mat3(uModel))) * aNormal;
  gl_Position = uMVP * vec4(aPos, 1.0);
}
)";

const char* kFovMaskFragmentShaderSrc = R"(#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vWorldNormal;
uniform int uCount;            // Figures in this pass, at most 6.
uniform vec3 uEye[6];
uniform vec3 uFacing[6];       // Unit forward, horizontal, normalized.
uniform float uCosHalfFov[6];
uniform int uLayer[6];         // 0: tinted uColor, 1: tinted uColor2 (over layer 0).
uniform mat4 uFovMatrix0[6];
uniform mat4 uFovMatrix1[6];
// highp is essential: GLSL ES defaults fragment samplers to lowp, and at
// least Mesa llvmpipe then returns depth reads at half-float precision
// (~11 bits), which after linearization is a 0.5-unit sawtooth at 15 units
// out -- far more than any bias can hide. (Diagnosed on this prototype;
// see docs/fov-shadow-map.md.)
uniform highp sampler2D uFovMap0;
uniform highp sampler2D uFovMap1;
uniform highp sampler2D uFovMap2;
uniform highp sampler2D uFovMap3;
uniform highp sampler2D uFovMap4;
uniform highp sampler2D uFovMap5;
uniform highp sampler2D uFovMap6;
uniform highp sampler2D uFovMap7;
uniform highp sampler2D uFovMap8;
uniform highp sampler2D uFovMap9;
uniform highp sampler2D uFovMap10;
uniform highp sampler2D uFovMap11;
uniform float uRange;
uniform float uNear;
uniform float uFar;
uniform float uTexelPerDepth;  // World size of one map texel per unit of map depth.
uniform float uProbeHeight;
uniform float uMapRadius;      // Round map's radius; 0 = no clip.
uniform vec4 uColor;
uniform vec4 uColor2;
out vec4 FragColor;
#pragma crossfade_overlay

// Perspective depth-buffer value -> distance along the map's view axis.
float LinearDepth(float bufferDepth) {
  float ndcZ = bufferDepth * 2.0 - 1.0;
  return 2.0 * uNear * uFar / (uFar + uNear - ndcZ * (uFar - uNear));
}

// 1 = sightline clear, 0 = occluded, in between = PCF edge; -1 = the point
// projects outside this map.
float SampleMap(highp sampler2D map, mat4 matrix, vec3 p, float slope) {
  vec4 clip = matrix * vec4(p, 1.0);
  if (clip.w <= 0.0) return -1.0;
  vec3 ndc = clip.xyz / clip.w;
  if (any(greaterThan(abs(ndc), vec3(1.0)))) return -1.0;
  float depth = LinearDepth(ndc.z * 0.5 + 0.5);
  // Modest slope-scaled bias in linear depth. Grazing angles are handled
  // mainly by the normal offset applied in Tinted() (it pushes the sample
  // along the surface by a couple of texels, however oblique the view);
  // this only has to absorb the residual depth variation across the 3x3
  // PCF kernel on moderately tilted surfaces, so the slope term is capped.
  float texelWorld = uTexelPerDepth * depth;
  float bias = texelWorld * (1.0 + min(slope, 4.0)) + 0.02;
  vec2 uv = ndc.xy * 0.5 + 0.5;
  vec2 texel = 1.0 / vec2(textureSize(map, 0));
  float lit = 0.0;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      float stored = LinearDepth(texture(map, uv + vec2(x, y) * texel).r);
      lit += (depth - bias) <= stored ? 1.0 : 0.0;
    }
  }
  return lit / 9.0;
}

// Whether figure i (depth maps map0/map1) sees this fragment.
bool Tinted(int i, highp sampler2D map0, highp sampler2D map1, vec3 n) {
  vec3 toEye = uEye[i] - vWorldPos;
  float dist = length(toEye);
  if (dist > uRange) return false;
  vec3 dir = toEye / dist;
  // A face turned away from the eye is the back of something; the eye sees
  // its front, which is drawn (and tested) separately.
  float ndotl = dot(n, dir);
  if (ndotl <= 0.0) return false;
  // Analytic azimuth test: the fragment's bearing from the eye must be
  // within the half-FOV of the unit's facing.
  vec2 bearing = vec2(-dir.x, -dir.z);
  float bearingLen = length(bearing);
  if (bearingLen > 1e-5 && dot(bearing / bearingLen, uFacing[i].xz) < uCosHalfFov[i]) {
    return false;
  }
  // Normal-offset sampling: lift the sample point off the surface along its
  // normal by ~2 texels' worth, scaled by sin(theta) so a surface seen
  // head-on isn't moved at all while a grazing one is moved enough that
  // its projection lands a couple of texels further along itself, clear of
  // its own depth. Then (ground semantics) probe at the target height
  // above upward-facing surfaces.
  float sinTheta = sqrt(max(1.0 - ndotl * ndotl, 0.0));
  float slope = sinTheta / max(ndotl, 1e-3);
  vec3 p = vWorldPos + n * (2.0 * uTexelPerDepth * dist * sinTheta);
  if (n.y > 0.7) p.y += uProbeHeight;
  float lit = SampleMap(map0, uFovMatrix0[i], p, slope);
  if (lit < 0.0) lit = SampleMap(map1, uFovMatrix1[i], p, slope);
  // Binary edge: a partially lit fragment would claim the stencil with a
  // faint alpha and block a teammate with a clearer view of the same pixel.
  return lit >= 0.5;
}

// Figure i's test, skipped once its layer is already tinted.
#define TEST(i, map0, map1)                                         \
  if (uCount > i && !(uLayer[i] == 0 ? tint0 : tint1)) {            \
    bool seen = Tinted(i, map0, map1, n);                           \
    tint0 = tint0 || (seen && uLayer[i] == 0);                      \
    tint1 = tint1 || (seen && uLayer[i] != 0);                      \
  }

void main() {
  // Issue #398: nothing past the round map's edge is ever tinted.
  if (uMapRadius > 0.0 && length(vWorldPos.xz) > uMapRadius) discard;
  vec3 n = normalize(vWorldNormal);
  bool tint0 = false;
  bool tint1 = false;
  TEST(0, uFovMap0, uFovMap1)
  TEST(1, uFovMap2, uFovMap3)
  TEST(2, uFovMap4, uFovMap5)
  TEST(3, uFovMap6, uFovMap7)
  TEST(4, uFovMap8, uFovMap9)
  TEST(5, uFovMap10, uFovMap11)
  if (!tint0 && !tint1) discard;
  // Both layers: layer 1 composited over layer 0, as two separate blended
  // passes would, written out as one straight-alpha color.
  if (tint0 && tint1) {
    float a = uColor2.a + uColor.a * (1.0 - uColor2.a);
    vec3 rgb = (uColor2.rgb * uColor2.a + uColor.rgb * uColor.a * (1.0 - uColor2.a)) / a;
    FragColor = vec4(rgb, a);
  } else {
    FragColor = tint1 ? uColor2 : uColor;
  }
  FragColor.a *= CrossfadeWeight();
}
)";

void DrawBox(const Shader& shader, const CubeMesh& cube, const glm::mat4& viewProj,
             const glm::vec3& minCorner, const glm::vec3& size, const glm::vec4& color) {
  const glm::mat4 model =
      glm::translate(glm::mat4(1.0f), minCorner) * glm::scale(glm::mat4(1.0f), size);
  shader.SetMat4("uMVP", viewProj * model);
  shader.SetVec4("uColor", color);
  cube.Draw();
}

// Lit variant that takes a full model matrix rather than an axis-aligned
// minCorner/size pair, for geometry (e.g. the gun box) that needs a
// rotation term a translate*scale composition can't express. Also uploads
// the model matrix (for world-space position/light coordinates in the
// fragment shader) alongside the color. Light direction, view position, and
// the shadow map itself are set once per pane, not per-object, since they
// don't vary between draw calls.
template <typename Mesh>
void DrawLitModel(const Shader& shader, const Mesh& mesh, const glm::mat4& viewProj,
                  const glm::mat4& lightSpaceMatrix, const glm::mat4& model,
                  const glm::vec4& color) {
  shader.SetMat4("uModel", model);
  shader.SetMat4("uMVP", viewProj * model);
  shader.SetMat4("uLightSpaceMatrix", lightSpaceMatrix);
  shader.SetVec4("uColor", color);
  mesh.Draw();
}

// DrawLitModel for a static world-space mesh, drawing only the chunks
// `visible` accepts, minus the triangle groups `skipGroup` rejects.
void DrawLitVisible(const Shader& shader, const LitTriangleMesh& mesh, const glm::mat4& viewProj,
                    const glm::mat4& lightSpaceMatrix, const glm::vec4& color,
                    const ChunkFilter& visible,
                    const std::function<bool(int group)>& skipGroup = nullptr) {
  shader.SetMat4("uModel", glm::mat4(1.0f));
  shader.SetMat4("uMVP", viewProj);
  shader.SetMat4("uLightSpaceMatrix", lightSpaceMatrix);
  shader.SetVec4("uColor", color);
  mesh.DrawVisible(visible, skipGroup);
}

void DrawBoxLitModel(const Shader& shader, const CubeMesh& cube, const glm::mat4& viewProj,
                     const glm::mat4& lightSpaceMatrix, const glm::mat4& model,
                     const glm::vec4& color) {
  DrawLitModel(shader, cube, viewProj, lightSpaceMatrix, model, color);
}

void DrawBoxLit(const Shader& shader, const CubeMesh& cube, const glm::mat4& viewProj,
                const glm::mat4& lightSpaceMatrix, const glm::vec3& minCorner,
                const glm::vec3& size, const glm::vec4& color) {
  const glm::mat4 model =
      glm::translate(glm::mat4(1.0f), minCorner) * glm::scale(glm::mat4(1.0f), size);
  DrawBoxLitModel(shader, cube, viewProj, lightSpaceMatrix, model, color);
}

// Bevel box for a dynamic CubeMesh draw of an axis-aligned block (issue
// #448): CubeMesh VAOs carry no bevel arrays, so attribute locations 5/6
// fall back to the generic current values set here. That state is global
// (not per-VAO), so ClearCubeBevel must follow the draw -- its zero half
// extents are what keep every other CubeMesh/SphereMesh draw unbevelled.
void SetCubeBevel(const glm::vec3& minCorner, const glm::vec3& size) {
  const glm::vec3 center = minCorner + 0.5f * size;
  glVertexAttrib4f(5, center.x, center.y, center.z, 1.0f);
  glVertexAttrib4f(6, 0.5f * size.x, 0.5f * size.y, 0.5f * size.z, 0.0f);
}

void ClearCubeBevel() { glVertexAttrib4f(6, 0.0f, 0.0f, 0.0f, 0.0f); }

void DrawBoxDepth(const Shader& shader, const CubeMesh& cube, const glm::mat4& lightSpaceMatrix,
                  const glm::vec3& minCorner, const glm::vec3& size) {
  const glm::mat4 model =
      glm::translate(glm::mat4(1.0f), minCorner) * glm::scale(glm::mat4(1.0f), size);
  shader.SetMat4("uLightMVP", lightSpaceMatrix * model);
  cube.Draw();
}

struct StreetPropPart {
  glm::mat4 model{1.0f};
  size_t material = 0;
};

enum class StreetPropMaterial : size_t {
  Pole,
  TrafficHousing,
  TrafficRed,
  TrafficYellow,
  TrafficGreen,
  StopRed,
  YieldWhite,
  YieldRed,
  StreetName,
  LampHousing,
  LampGlow,
  Count,
};

// Every street fixture shares the building color so props read as part of
// the same urban fabric.
const glm::vec4& StreetPropColor(StreetPropMaterial) {
  static const glm::vec4 kColor(kObstacleColor, 1.0f);
  return kColor;
}

struct StreetPropParts {
  std::array<StreetPropPart, 8> values{};
  size_t count = 0;

  void Add(const glm::mat4& model, StreetPropMaterial material) {
    values[count++] = {model, static_cast<size_t>(material)};
  }
  const StreetPropPart* begin() const { return values.data(); }
  const StreetPropPart* end() const { return values.data() + count; }
};

// One geometry description feeds the lit, lighting-shadow, and shadow-map
// FOV passes, so fixtures cannot drift between those views of the scene.
StreetPropParts BuildStreetPropParts(const tactics::StreetProp& prop) {
  StreetPropParts parts;
  const auto base = [&](float yaw) {
    // StreetProp yaw follows the gameplay convention: (cos(yaw), 0,
    // sin(yaw)). A positive GLM rotation about +Y sends local +X toward -Z,
    // so use -Y to keep the rendered fixture aligned with its stored yaw.
    return glm::rotate(glm::translate(glm::mat4(1.0f), prop.position), yaw,
                       glm::vec3(0.0f, -1.0f, 0.0f));
  };
  auto box = [&](float yaw, float cx, float y0, float cz, float sx, float sy, float sz,
                 StreetPropMaterial material) {
    const glm::mat4 model =
        base(yaw) *
        glm::translate(glm::mat4(1.0f), glm::vec3(cx - sx * 0.5f, y0, cz - sz * 0.5f)) *
        glm::scale(glm::mat4(1.0f), glm::vec3(sx, sy, sz));
    parts.Add(model, material);
  };
  // A square beam between two local XY points, used to approximate a curved
  // lamp arm with short straight segments.
  auto beam = [&](glm::vec2 a, glm::vec2 b, float thickness, StreetPropMaterial material) {
    const glm::vec2 delta = b - a;
    const float length = glm::length(delta);
    const float angle = std::atan2(delta.y, delta.x);
    const glm::mat4 model =
        base(prop.yaw) * glm::translate(glm::mat4(1.0f), glm::vec3(a.x, a.y, 0.0f)) *
        glm::rotate(glm::mat4(1.0f), angle, glm::vec3(0.0f, 0.0f, 1.0f)) *
        glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -thickness * 0.5f,
                                                  -thickness * 0.5f)) *
        glm::scale(glm::mat4(1.0f), glm::vec3(length, thickness, thickness));
    parts.Add(model, material);
  };

  switch (prop.kind) {
    case tactics::StreetPropKind::TrafficLight:
      box(prop.yaw, 0.0f, 0.0f, 0.0f, 0.14f, 3.1f, 0.14f, StreetPropMaterial::Pole);
      // +X is both the controlled approach's facing and the head/lamp face.
      box(prop.yaw, 0.24f, 2.35f, 0.0f, 0.30f, 0.80f, 0.26f,
          StreetPropMaterial::TrafficHousing);
      box(prop.yaw, 0.40f, 2.88f, 0.0f, 0.06f, 0.16f, 0.16f,
          StreetPropMaterial::TrafficRed);
      box(prop.yaw, 0.40f, 2.67f, 0.0f, 0.06f, 0.16f, 0.16f,
          StreetPropMaterial::TrafficYellow);
      box(prop.yaw, 0.40f, 2.46f, 0.0f, 0.06f, 0.16f, 0.16f,
          StreetPropMaterial::TrafficGreen);
      break;
    case tactics::StreetPropKind::StopSign:
      box(prop.yaw, 0.0f, 0.0f, 0.0f, 0.09f, 2.2f, 0.09f, StreetPropMaterial::Pole);
      box(prop.yaw, 0.07f, 1.62f, 0.0f, 0.05f, 0.52f, 0.52f, StreetPropMaterial::StopRed);
      break;
    case tactics::StreetPropKind::YieldSign:
      box(prop.yaw, 0.0f, 0.0f, 0.0f, 0.09f, 2.2f, 0.09f, StreetPropMaterial::Pole);
      box(prop.yaw, 0.07f, 1.62f, 0.0f, 0.05f, 0.52f, 0.52f,
          StreetPropMaterial::YieldWhite);
      box(prop.yaw, 0.10f, 1.74f, 0.0f, 0.03f, 0.28f, 0.28f,
          StreetPropMaterial::YieldRed);
      break;
    case tactics::StreetPropKind::StreetNameSign:
      box(prop.yaw, 0.0f, 0.0f, 0.0f, 0.08f, 2.5f, 0.08f, StreetPropMaterial::Pole);
      // Each blade follows its actual incident street; secondaryYaw is not
      // assumed perpendicular, so skewed junctions remain skewed here.
      box(prop.yaw, 0.0f, 2.28f, 0.0f, 0.80f, 0.14f, 0.04f,
          StreetPropMaterial::StreetName);
      box(prop.secondaryYaw, 0.0f, 2.10f, 0.0f, 0.80f, 0.14f, 0.04f,
          StreetPropMaterial::StreetName);
      break;
    case tactics::StreetPropKind::LampPost:
      // The nested obstacle remains the collision/LOS pole; this slightly
      // wider visible pole hides its plain obstacle-box rendering.
      box(prop.yaw, 0.0f, 0.0f, 0.0f, 0.18f, 5.40f, 0.18f, StreetPropMaterial::Pole);
      beam({0.0f, 5.20f}, {0.32f, 5.52f}, 0.16f, StreetPropMaterial::Pole);
      beam({0.32f, 5.52f}, {0.82f, 5.72f}, 0.16f, StreetPropMaterial::Pole);
      beam({0.82f, 5.72f}, {1.48f, 5.72f}, 0.16f, StreetPropMaterial::Pole);
      beam({1.48f, 5.72f}, {1.66f, 5.54f}, 0.16f, StreetPropMaterial::Pole);
      box(prop.yaw, 1.66f, 5.38f, 0.0f, 0.54f, 0.18f, 0.32f,
          StreetPropMaterial::LampHousing);
      box(prop.yaw, 1.66f, 5.34f, 0.0f, 0.38f, 0.05f, 0.24f,
          StreetPropMaterial::LampGlow);
      break;
  }
  return parts;
}


// A quad from corner `a` spanned by `right` and `up`, facing up-cross-right
// (the clockwise-outward winding the scene meshes use throughout).
void AppendQuad(glm::vec3 a, glm::vec3 right, glm::vec3 up, LitVertices* vertices,
                std::vector<GLuint>* indices) {
  const glm::vec3 n = glm::normalize(glm::cross(up, right));
  const GLuint i = static_cast<GLuint>(vertices->size());
  vertices->insert(vertices->end(), {{a, n}, {a + right, n}, {a + right + up, n}, {a + up, n}});
  indices->insert(indices->end(), {i, i + 1, i + 2, i, i + 2, i + 3});
}

// One wall face of a prism (edge a->b, heights lo..hi) minus the `holes`
// rectangles (u0, y0, u1, y1 along the edge): recessed facade openings
// (doors, factory windows) show their niche instead of a flat wall. The
// face is split into vertical strips at every hole edge; each strip emits
// the wall pieces between the holes stacked inside it.
void AppendWallFaceWithHoles(glm::vec2 a, glm::vec2 b, float lo, float hi,
                             const std::vector<glm::vec4>& holes, LitVertices* vertices,
                             std::vector<GLuint>* indices) {
  const float len = glm::distance(a, b);
  if (len < 1e-4f) return;
  const glm::vec2 dir = (b - a) / len;
  const glm::vec3 right(dir.x, 0.0f, dir.y);
  constexpr float kEps = 1e-3f;
  std::vector<float> cuts{0.0f, len};
  for (const glm::vec4& h : holes) {
    cuts.push_back(glm::clamp(h.x, 0.0f, len));
    cuts.push_back(glm::clamp(h.z, 0.0f, len));
  }
  std::sort(cuts.begin(), cuts.end());
  const auto rect = [&](float u0, float u1, float y0, float y1) {
    if (u1 - u0 < kEps || y1 - y0 < kEps) return;
    const glm::vec2 p = a + dir * u0;
    AppendQuad(glm::vec3(p.x, y0, p.y), right * (u1 - u0), glm::vec3(0.0f, y1 - y0, 0.0f),
               vertices, indices);
  };
  for (size_t i = 0; i + 1 < cuts.size(); ++i) {
    const float u0 = cuts[i], u1 = cuts[i + 1];
    if (u1 - u0 < kEps) continue;
    std::vector<glm::vec2> spans;  // y-ranges the holes cover in this strip.
    for (const glm::vec4& h : holes) {
      if (h.x <= u0 + kEps && h.z >= u1 - kEps) {
        spans.emplace_back(glm::clamp(h.y, lo, hi), glm::clamp(h.w, lo, hi));
      }
    }
    std::sort(spans.begin(), spans.end(),
              [](const glm::vec2& p, const glm::vec2& q) { return p.x < q.x; });
    float y = lo;
    for (const glm::vec2& s : spans) {
      rect(u0, u1, y, s.x);
      y = std::max(y, s.y);
    }
    rect(u0, u1, y, hi);
  }
}

// A fractured wall piece with a wall-plane silhouette (Obstacle::profile):
// the convex (u, y) polygon extruded through the wall's thickness, so the
// drawn torn edges match the gameplay raycast exactly.
void AppendProfilePiece(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  const std::vector<glm::vec2>& fp = obstacle.footprint;
  const std::vector<glm::vec2>& profile = obstacle.profile;
  const glm::vec2 a = fp[0];
  const glm::vec2 ab = fp[1] - a;
  const float len = glm::length(ab);
  if (len < 1e-5f) return;
  const glm::vec2 d = ab / len;
  const glm::vec2 tv = fp[3] - fp[0];
  auto at = [&](const glm::vec2& p, float side) {
    const glm::vec2 xz = a + d * p.x + tv * side;
    return glm::vec3(xz.x, p.y, xz.y);
  };
  auto triangle = [&](glm::vec3 p, glm::vec3 q, glm::vec3 r, glm::vec3 normal) {
    AppendTriangle(p, q, r, normal, vertices, indices);
  };
  const glm::vec3 outNormal(d.y, 0.0f, -d.x);  // As AppendPolygonPrism's faces.
  // Both wall faces (the profile polygon is CCW seen from the +normal side).
  for (size_t i = 1; i + 1 < profile.size(); ++i) {
    triangle(at(profile[0], 0.0f), at(profile[i], 0.0f), at(profile[i + 1], 0.0f), outNormal);
    triangle(at(profile[0], 1.0f), at(profile[i + 1], 1.0f), at(profile[i], 1.0f), -outNormal);
  }
  // The rim: one quad per profile edge, through the thickness.
  for (size_t i = 0; i < profile.size(); ++i) {
    const glm::vec2 p = profile[i], q = profile[(i + 1) % profile.size()];
    const glm::vec3 p0 = at(p, 0.0f), q0 = at(q, 0.0f);
    const glm::vec3 p1 = at(p, 1.0f), q1 = at(q, 1.0f);
    const glm::vec2 edge = q - p;
    const float edgeLen = glm::length(edge);
    if (edgeLen < 1e-6f) continue;
    // Edge normal in the wall plane (outward for a CCW profile), to world.
    const glm::vec2 n2(edge.y / edgeLen, -edge.x / edgeLen);
    const glm::vec3 normal = glm::normalize(glm::vec3(d.x, 0.0f, d.y) * n2.x +
                                            glm::vec3(0.0f, 1.0f, 0.0f) * n2.y);
    triangle(p0, q1, q0, normal);  // Clockwise outward, as the prism faces.
    triangle(p0, p1, q1, normal);
  }
}

// `holesPerEdge` (optional, indexed like the footprint's edges) cuts the
// listed opening rectangles out of the wall faces; see
// AppendWallFaceWithHoles. Box-bounds obstacles never carry openings.
void AppendPolygonPrism(const tactics::Obstacle& obstacle, LitVertices* vertices,
                        std::vector<GLuint>* indices,
                        const std::vector<std::vector<glm::vec4>>* holesPerEdge = nullptr) {
  if (obstacle.profile.size() >= 3 && obstacle.footprint.size() == 4) {
    AppendProfilePiece(obstacle, vertices, indices);
    return;
  }
  const std::vector<glm::vec2> polygon = tactics::ObstacleFootprint(obstacle);
  auto triangle = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 normal) {
    AppendTriangle(a, b, c, normal, vertices, indices);
  };
  const float lo = obstacle.bounds.min.y, hi = obstacle.bounds.max.y;
  for (size_t i = 1; i + 1 < polygon.size(); ++i) {
    triangle({polygon[0].x, hi, polygon[0].y}, {polygon[i].x, hi, polygon[i].y},
             {polygon[i + 1].x, hi, polygon[i + 1].y}, {0.0f, 1.0f, 0.0f});
    triangle({polygon[0].x, lo, polygon[0].y}, {polygon[i + 1].x, lo, polygon[i + 1].y},
             {polygon[i].x, lo, polygon[i].y}, {0.0f, -1.0f, 0.0f});
  }
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    if (holesPerEdge && i < holesPerEdge->size() && !(*holesPerEdge)[i].empty() &&
        !obstacle.footprint.empty()) {
      AppendWallFaceWithHoles(a, b, lo, hi, (*holesPerEdge)[i], vertices, indices);
      continue;
    }
    const glm::vec2 edge = glm::normalize(b - a);
    const glm::vec3 normal(edge.y, 0.0f, -edge.x);
    const glm::vec3 a0(a.x, lo, a.y), a1(a.x, hi, a.y);
    const glm::vec3 b0(b.x, lo, b.y), b1(b.x, hi, b.y);
    const GLuint j = static_cast<GLuint>(vertices->size());
    vertices->insert(vertices->end(), {{a0, normal}, {b0, normal}, {b1, normal}, {a1, normal}});
    indices->insert(indices->end(), {j, j + 1, j + 2, j, j + 2, j + 3});
  }
}

// A debris chunk's prism at launch (a fracture cell of a wall or slab), as
// the shape every client derives from the Debris piece. The caller poses it
// along the recorded flight.
void AppendDebrisPrism(const tactics::DebrisShape& shape, LitVertices* vertices,
                       std::vector<GLuint>* indices) {
  const size_t n = shape.outline.size();
  if (n < 3) return;
  const float h = 0.5f * shape.thickness;
  const glm::mat3 rot(shape.pose);
  const auto at = [&](const glm::vec2& p, float z) {
    return glm::vec3(shape.pose * glm::vec4(p.x, p.y, z, 1.0f));
  };
  const glm::vec3 up = rot * glm::vec3(0.0f, 0.0f, 1.0f);
  for (size_t i = 1; i + 1 < n; ++i) {
    AppendTriangle(at(shape.outline[0], h), at(shape.outline[i], h), at(shape.outline[i + 1], h),
                   up, vertices, indices);
    AppendTriangle(at(shape.outline[0], -h), at(shape.outline[i + 1], -h),
                   at(shape.outline[i], -h), -up, vertices, indices);
  }
  for (size_t i = 0; i < n; ++i) {
    const glm::vec2 a = shape.outline[i], b = shape.outline[(i + 1) % n];
    const glm::vec2 edge = b - a;
    if (glm::length(edge) < 1e-6f) continue;
    const glm::vec2 e = glm::normalize(edge);
    const glm::vec3 normal = rot * glm::vec3(e.y, -e.x, 0.0f);
    AppendTriangle(at(a, -h), at(b, -h), at(b, h), normal, vertices, indices);
    AppendTriangle(at(a, -h), at(b, h), at(a, h), normal, vertices, indices);
  }
}

void BuildPolygonPrism(const tactics::Obstacle& obstacle, LitTriangleMesh* mesh,
                       const std::vector<std::vector<glm::vec4>>* holesPerEdge = nullptr) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  AppendPolygonPrism(obstacle, &vertices, &indices, holesPerEdge);
  mesh->SetMesh(vertices, indices);
}

// Only the outer and inner faces (footprint sides 0 and 2) of a hollow
// building's wall piece (ObstacleKind::Wall): no ends, top or bottom. Those
// are the window and door reveals (CutWindows splits a wall into jambs, sill
// and head around each opening), and in the see-through outline pass they
// made every window read as two frames, one at the outer wall plane and
// one at the inner (PR #304 review). Without them the edge detector finds
// a single depth step per window: the hole in whichever wall face the
// camera sees. Ends at building corners sit inside the adjacent wall and
// the roof slab covers the tops, so nothing else is lost.
void AppendWallLongFaces(const tactics::Obstacle& obstacle, LitVertices* verticesOut,
                         std::vector<GLuint>* indicesOut) {
  LitVertices& vertices = *verticesOut;
  std::vector<GLuint>& indices = *indicesOut;
  const std::vector<glm::vec2>& fp = obstacle.footprint;
  const float lo = obstacle.bounds.min.y, hi = obstacle.bounds.max.y;
  for (size_t i = 0; fp.size() == 4 && i < 4; i += 2) {
    const glm::vec2 a = fp[i], b = fp[(i + 1) % 4];
    const glm::vec2 edge = glm::normalize(b - a);
    const glm::vec3 normal(edge.y, 0.0f, -edge.x);
    const glm::vec3 a0(a.x, lo, a.y), a1(a.x, hi, a.y);
    const glm::vec3 b0(b.x, lo, b.y), b1(b.x, hi, b.y);
    AppendTriangle(a0, b0, b1, normal, &vertices, &indices);
    AppendTriangle(a0, b1, a1, normal, &vertices, &indices);
  }
}

// --- Facade openings as pane extrusions (issue #152 follow-up) ---------------
//
// Windows carry a rectangular frame extruded out of the wall (plus an
// exterior sill on some residential buildings); doors and factory-style
// commercial windows are pushed into the building body instead: the wall
// face gets a real hole (see AppendWallFaceWithHoles) lined with reveal
// faces, the leaf/glazing sits at the back of the niche, and factory
// windows add a grid of mullion bars. Offices keep flatter, thinner frames
// over their full-floor ribbon glazing. All of it stays visual-only: the
// gameplay Obstacle prism is untouched.

// The opening's frame on its wall: `base` is the world point at (u=0, y=0),
// `right` runs along the edge, `normal` points out of the wall.
struct OpeningBasis {
  glm::vec3 base{0.0f};
  glm::vec3 right{0.0f};
  glm::vec3 normal{0.0f};
  bool valid = false;
};

OpeningBasis OpeningBasisFor(const tactics::Scene& scene,
                             const tactics::FacadeOpening& opening) {
  OpeningBasis basis;
  // The wall edge: the opening's own once its prism was fractured (it then
  // sits on the pieces left standing), else read off the prism's footprint.
  glm::vec2 a, b;
  if (opening.u1 <= opening.u0 || opening.y1 <= opening.y0 ||
      !tactics::FacadeOpeningEdge(scene, opening, &a, &b)) {
    return basis;
  }
  const float len = glm::length(b - a);
  if (len < 1e-4f) return basis;
  const glm::vec2 dir = (b - a) / len;
  basis.base = glm::vec3(a.x, 0.0f, a.y);
  basis.right = glm::vec3(dir.x, 0.0f, dir.y);
  basis.normal = glm::vec3(dir.y, 0.0f, -dir.x);  // Outward, as AppendPolygonPrism.
  basis.valid = true;
  return basis;
}

// How the opening is built, decided from its kind and building archetype.
struct PaneStyle {
  bool recessed = false;  // Pushed into the wall instead of extruded from it.
  float depth = 0.0f;     // Extrusion out of / recess into the wall.
  float bar = 0.0f;       // Frame bar width (0: no frame, doors).
  bool sill = false;      // Exterior sill under the window.
  int gridU = 1, gridV = 1;  // Mullion grid panes (factory windows).
};

PaneStyle PaneStyleFor(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  if (opening.kind == tactics::FacadeOpening::Kind::Door) return {true, 0.22f, 0.0f, false, 1, 1};
  tactics::BuildingKind kind = tactics::BuildingKind::Residential;
  if (opening.building >= 0 && opening.building < static_cast<int>(scene.buildings.size())) {
    kind = scene.buildings[opening.building].kind;
  }
  // Stable per-building draw for the touches that only some buildings get
  // (residential sills, a factory window's mullion grid).
  uint32_t h = static_cast<uint32_t>(opening.building) * 2654435761u;
  h ^= h >> 16;
  switch (kind) {
    case tactics::BuildingKind::Residential:
      return {false, 0.09f, 0.08f, (h % 100u) < 55u, 1, 1};
    case tactics::BuildingKind::MixedUse:
    case tactics::BuildingKind::Civic:
      return {false, 0.09f, 0.08f, false, 1, 1};
    case tactics::BuildingKind::Office:  // Flatter, thinner ribbon framing.
    case tactics::BuildingKind::Garage:
      return {false, 0.03f, 0.05f, false, 1, 1};
    case tactics::BuildingKind::Commercial: {  // Factory-style grid panes.
      constexpr int kGrids[4][2] = {{3, 3}, {4, 4}, {3, 4}, {4, 3}};
      const int* grid = kGrids[h % 4u];
      return {true, 0.16f, 0.06f, false, grid[0], grid[1]};
    }
  }
  return {false, 0.09f, 0.08f, false, 1, 1};
}

bool OpeningRecessed(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  return PaneStyleFor(scene, opening).recessed;
}

// An enterable building's doorway is a real gap in its walls (cut by
// EmitHollowBuilding); its Door record exists so the see-through pass can
// outline it like the windows, and must get no pane geometry or recessed
// niche — a leaf at the back of a niche would plug the open doorway.
bool OpeningIsRealGap(const tactics::Scene& scene, const tactics::FacadeOpening& opening) {
  return opening.kind == tactics::FacadeOpening::Kind::Door && opening.building >= 0 &&
         opening.building < static_cast<int>(scene.buildings.size()) &&
         scene.buildings[opening.building].enterable;
}

// A box in the opening's wall frame: u along the edge, y up, d along the
// outward normal (negative reaches into the wall). `skipBack` leaves out the
// -normal face when it rests flush against the wall.
void AppendOpeningBox(const OpeningBasis& f, float u0, float u1, float y0, float y1, float d0,
                      float d1, bool skipBack, LitVertices* vertices,
                      std::vector<GLuint>* indices) {
  if (u1 - u0 < 1e-4f || y1 - y0 < 1e-4f || d1 - d0 < 1e-4f) return;
  const auto at = [&](float u, float y, float d) {
    return f.base + f.right * u + glm::vec3(0.0f, y, 0.0f) + f.normal * d;
  };
  const glm::vec3 U = f.right * (u1 - u0);
  const glm::vec3 Y(0.0f, y1 - y0, 0.0f);
  const glm::vec3 D = f.normal * (d1 - d0);
  AppendQuad(at(u0, y0, d1), U, Y, vertices, indices);                    // Front.
  if (!skipBack) AppendQuad(at(u1, y0, d0), -U, Y, vertices, indices);    // Back.
  AppendQuad(at(u0, y0, d0), D, Y, vertices, indices);                    // Left.
  AppendQuad(at(u1, y0, d1), -D, Y, vertices, indices);                   // Right.
  AppendQuad(at(u0, y1, d1), U, -D, vertices, indices);                   // Top.
  AppendQuad(at(u0, y0, d0), U, D, vertices, indices);                    // Bottom.
}

// One facade opening's geometry for `part`; see the section comment above
// for the shapes per kind.
void AppendFacadeOpening(const tactics::Scene& scene, const tactics::FacadeOpening& opening,
                         LitVertices* vertices, std::vector<GLuint>* indices) {
  if (OpeningIsRealGap(scene, opening)) return;
  const OpeningBasis f = OpeningBasisFor(scene, opening);
  if (!f.valid) return;
  const PaneStyle style = PaneStyleFor(scene, opening);
  const float u0 = opening.u0, u1 = opening.u1, y0 = opening.y0, y1 = opening.y1;
  const auto quad = [&](float qu0, float qu1, float qy0, float qy1, float d) {
    const glm::vec3 a = f.base + f.right * qu0 + glm::vec3(0.0f, qy0, 0.0f) + f.normal * d;
    AppendQuad(a, f.right * (qu1 - qu0), glm::vec3(0.0f, qy1 - qy0, 0.0f), vertices, indices);
  };
  if (style.recessed && opening.detached) {
    // Its prism was fractured: the standing pieces have no niche cut for it,
    // so the pane and its mullions sit flush on the wall face instead.
    const float bar = style.bar;
    for (int i = 1; i < style.gridU; ++i) {
      const float u = u0 + (u1 - u0) * static_cast<float>(i) / style.gridU;
      AppendOpeningBox(f, u - 0.5f * bar, u + 0.5f * bar, y0, y1, 0.0f, 0.05f, true, vertices,
                       indices);
    }
    for (int i = 1; i < style.gridV; ++i) {
      const float y = y0 + (y1 - y0) * static_cast<float>(i) / style.gridV;
      AppendOpeningBox(f, u0, u1, y - 0.5f * bar, y + 0.5f * bar, 0.0f, 0.05f, true, vertices,
                       indices);
    }
    quad(u0, u1, y0, y1, 0.015f);
    return;
  }
  if (style.recessed) {
    const float d = style.depth;
    {
      // Reveal faces lining the niche, wound to face into it.
      const glm::vec3 Y(0.0f, y1 - y0, 0.0f);
      const glm::vec3 U = f.right * (u1 - u0);
      const glm::vec3 D = f.normal * d;
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y0, 0.0f), -D, Y, vertices, indices);
      AppendQuad(f.base + f.right * u1 + glm::vec3(0.0f, y0, 0.0f) - D, D, Y, vertices, indices);
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y1, 0.0f) - D, U, D, vertices, indices);
      AppendQuad(f.base + f.right * u0 + glm::vec3(0.0f, y0, 0.0f), U, -D, vertices, indices);
      // Factory windows: mullion bars gridding the glazing at the niche back.
      const float bar = style.bar;
      for (int i = 1; i < style.gridU; ++i) {
        const float u = u0 + (u1 - u0) * static_cast<float>(i) / style.gridU;
        AppendOpeningBox(f, u - 0.5f * bar, u + 0.5f * bar, y0, y1, -d, -d + 0.10f, true,
                         vertices, indices);
      }
      for (int i = 1; i < style.gridV; ++i) {
        const float y = y0 + (y1 - y0) * static_cast<float>(i) / style.gridV;
        AppendOpeningBox(f, u0, u1, y - 0.5f * bar, y + 0.5f * bar, -d, -d + 0.10f, true,
                         vertices, indices);
      }
    }
    quad(u0, u1, y0, y1, -d);  // Back of the niche.
    return;
  }
  // Extruded frame: four bars ringing the rect, emitted as one ring (its
  // front, outer and inner faces) rather than four boxes, whose butted
  // faces would only be hidden inside it. Frames are most of a city's
  // facade triangles, so the 24 instead of 40 per window add up.
  const float bar = std::min({style.bar, 0.25f * (y1 - y0), 0.25f * (u1 - u0)});
  if (bar > 1e-3f) {
    const float d = style.depth;
    const auto at = [&](float u, float y, float depth) {
      return f.base + f.right * u + glm::vec3(0.0f, y, 0.0f) + f.normal * depth;
    };
    const glm::vec3 D = f.normal * d;
    const glm::vec3 U = f.right * (u1 - u0), innerU = f.right * (u1 - u0 - 2.0f * bar);
    const glm::vec3 Y(0.0f, y1 - y0, 0.0f), innerY(0.0f, y1 - y0 - 2.0f * bar, 0.0f);
    const glm::vec3 barU = f.right * bar, barY(0.0f, bar, 0.0f);
    AppendQuad(at(u0, y0, d), U, barY, vertices, indices);                    // Front: bottom bar,
    AppendQuad(at(u0, y1 - bar, d), U, barY, vertices, indices);              // top bar,
    AppendQuad(at(u0, y0 + bar, d), barU, innerY, vertices, indices);         // left bar,
    AppendQuad(at(u1 - bar, y0 + bar, d), barU, innerY, vertices, indices);   // right bar.
    AppendQuad(at(u0, y0, 0.0f), U, D, vertices, indices);                    // Outer: bottom,
    AppendQuad(at(u0, y1, d), U, -D, vertices, indices);                      // top,
    AppendQuad(at(u0, y0, 0.0f), D, Y, vertices, indices);                    // left,
    AppendQuad(at(u1, y0, d), -D, Y, vertices, indices);                      // right.
    AppendQuad(at(u0 + bar, y0 + bar, d), innerU, -D, vertices, indices);     // Inner: bottom,
    AppendQuad(at(u0 + bar, y1 - bar, 0.0f), innerU, D, vertices, indices);   // top,
    AppendQuad(at(u0 + bar, y0 + bar, d), -D, innerY, vertices, indices);     // left,
    AppendQuad(at(u1 - bar, y0 + bar, 0.0f), D, innerY, vertices, indices);   // right.
    if (style.sill) {
      AppendOpeningBox(f, u0 - 0.08f, u1 + 0.08f, y0 - 0.08f, y0, 0.0f, 0.14f, true, vertices,
                       indices);
    }
  }
}

// Unnormalised polygon normal (Newell), so collinear leading vertices --
// fracture cells have plenty -- cannot zero it the way a cross product of the
// first three vertices does (a NaN normal made the drawn floor top vanish).
glm::vec3 PolygonNormal(const std::vector<glm::vec3>& polygon) {
  glm::vec3 n(0.0f);
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec3& a = polygon[i];
    const glm::vec3& b = polygon[(i + 1) % polygon.size()];
    n.x += (a.y - b.y) * (a.z + b.z);
    n.y += (a.z - b.z) * (a.x + b.x);
    n.z += (a.x - b.x) * (a.y + b.y);
  }
  return n;
}

// `hiddenEdges[i]` (optional) skips the side wall under polygon edge i, for
// edges butted against a neighbouring slab: the wall would only show as a
// seam, most visibly through the faded see-through pass.
void AppendSurfacePatch(const std::vector<glm::vec3>& polygon, float thickness,
                        LitVertices* vertices, std::vector<GLuint>* indices,
                        const std::vector<char>* hiddenEdges = nullptr) {
  if (polygon.size() < 3) return;
  glm::vec3 topNormal = PolygonNormal(polygon);
  if (glm::length(topNormal) < 1e-9f) return;
  topNormal = glm::normalize(topNormal);
  if (topNormal.y < 0.0f) topNormal = -topNormal;
  auto triangle = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 normal) {
    AppendTriangle(a, b, c, normal, vertices, indices);
  };
  for (size_t i = 1; i + 1 < polygon.size(); ++i) {
    triangle(polygon[0], polygon[i], polygon[i + 1], topNormal);
    if (thickness > 0.0f) {
      triangle(polygon[0] - glm::vec3(0, thickness, 0),
               polygon[i + 1] - glm::vec3(0, thickness, 0),
               polygon[i] - glm::vec3(0, thickness, 0), -topNormal);
    }
  }
  if (thickness > 0.0f) {
    for (size_t i = 0; i < polygon.size(); ++i) {
      if (hiddenEdges && (*hiddenEdges)[i]) continue;
      const glm::vec3 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
      glm::vec3 normal = glm::cross(b - a, glm::vec3(0, -1, 0));
      if (glm::length(normal) > 1e-6f) normal = glm::normalize(normal);
      triangle(a, b - glm::vec3(0, thickness, 0), b, normal);
      triangle(a, a - glm::vec3(0, thickness, 0), b - glm::vec3(0, thickness, 0), normal);
    }
  }
}

// Steps drawn over a stair flight (WalkSurface::stair, roadmap 5.5): the
// flight is a sloped quad whose two lowest vertices form the bottom edge and
// two highest the top edge. Each step is a flat tread at the slope's height
// at its upper end, a vertical riser at its lower end and two side
// triangles, so a sawtooth sits on the slab that movement actually follows.
// Non-quads (or flat patches) fall back to nothing extra.
void AppendStairSteps(const std::vector<glm::vec3>& quad, LitVertices* vertices,
                      std::vector<GLuint>* indices) {
  if (quad.size() != 4) return;
  // Pair the vertices: bottom edge = the two lowest, top edge = the rest,
  // matched so the two side rails do not cross.
  std::vector<int> order = {0, 1, 2, 3};
  std::sort(order.begin(), order.end(), [&](int a, int b) { return quad[a].y < quad[b].y; });
  glm::vec3 b0 = quad[order[0]], b1 = quad[order[1]];
  glm::vec3 t0 = quad[order[2]], t1 = quad[order[3]];
  const float rise = 0.5f * (t0.y + t1.y) - 0.5f * (b0.y + b1.y);
  if (rise < 0.1f) return;
  if (glm::distance(b0, t0) + glm::distance(b1, t1) > glm::distance(b0, t1) + glm::distance(b1, t0)) {
    std::swap(t0, t1);
  }
  constexpr float kRiser = 0.19f;
  const int steps = std::max(1, static_cast<int>(std::lround(rise / kRiser)));
  const glm::vec3 along0 = t0 - b0, along1 = t1 - b1;  // Lower to upper rail.
  glm::vec3 across = b1 - b0;
  const glm::vec3 up(0.0f, 1.0f, 0.0f);
  glm::vec3 forward = glm::normalize(glm::vec3(along0.x + along1.x, 0.0f, along0.z + along1.z));
  if (glm::dot(glm::cross(across, forward), up) < 0.0f) {
    // Make (across, forward, up) right-handed so faces wind outward.
    std::swap(b0, b1);
    std::swap(t0, t1);
    across = -across;
  }
  auto tri = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 n) {
    AppendTriangle(a, b, c, n, vertices, indices);
  };
  for (int i = 0; i < steps; ++i) {
    const float s0 = static_cast<float>(i) / steps, s1 = static_cast<float>(i + 1) / steps;
    // Slope points at the step's lower and upper ends on both rails.
    const glm::vec3 lo0 = b0 + (t0 - b0) * s0, lo1 = b1 + (t1 - b1) * s0;
    const glm::vec3 hi0 = b0 + (t0 - b0) * s1, hi1 = b1 + (t1 - b1) * s1;
    const float treadY = 0.5f * (hi0.y + hi1.y);
    const glm::vec3 r0(lo0.x, treadY, lo0.z), r1(lo1.x, treadY, lo1.z);  // Riser top corners.
    // Tread (up), riser (facing down the flight), two side triangles.
    tri(r0, r1, glm::vec3(hi1.x, treadY, hi1.z), up);
    tri(r0, glm::vec3(hi1.x, treadY, hi1.z), glm::vec3(hi0.x, treadY, hi0.z), up);
    tri(lo0, r1, r0, -forward);
    tri(lo0, lo1, r1, -forward);
    const glm::vec3 side = glm::normalize(across);
    tri(lo1, glm::vec3(hi1.x, treadY, hi1.z), r1, side);   // Right side (b1 rail).
    tri(lo0, r0, glm::vec3(hi0.x, treadY, hi0.z), -side);  // Left side (b0 rail).
  }
}

void BuildSurfacePatch(const std::vector<glm::vec3>& polygon, float thickness,
                       LitTriangleMesh* mesh, const std::vector<char>* hiddenEdges = nullptr) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  AppendSurfacePatch(polygon, thickness, &vertices, &indices, hiddenEdges);
  mesh->SetMesh(vertices, indices);
}

void AppendTankFittings(const tactics::MassingDetail& tank, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  const auto& ring = tank.footprint;
  const glm::vec2 center = (ring[0] + ring[ring.size() / 2]) * 0.5f;
  const float height = tank.y1 - tank.y0;
  // The hoops get closer together towards the bottom of the drum.
  tactics::Obstacle hoop;
  for (const auto& p : ring) hoop.footprint.push_back(center + (p - center) * 1.04f);
  for (float t : {0.04f, 0.16f, 0.32f, 0.53f, 0.76f}) {
    hoop.bounds.min.y = tank.y0 + height * t;
    hoop.bounds.max.y = hoop.bounds.min.y + 0.035f;
    AppendPolygonPrism(hoop, vertices, indices);
  }
  // Overhanging eave and shallow conical lid.
  for (auto& p : hoop.footprint) p += (p - center) * 0.05f;
  hoop.bounds.min.y = tank.y1 - 0.055f;
  hoop.bounds.max.y = tank.y1;
  AppendPolygonPrism(hoop, vertices, indices);
  const glm::vec3 apex(center.x, tank.y1 + tank.tankRoofRise, center.y);
  const auto rim = [&](size_t i) {
    const auto& p = hoop.footprint[i % ring.size()];
    return glm::vec3(p.x, tank.y1, p.y);
  };
  for (size_t i = 0; i < ring.size(); ++i) {
    const auto a = rim(i), b = rim(i + 1);
    AppendTriangle(a, b, apex, glm::normalize(glm::cross(apex - a, b - a)), vertices, indices);
  }

  // Raised vent at the peak.
  for (auto& p : hoop.footprint) p = center + (p - center) * 0.09f;
  hoop.bounds.min.y = apex.y - 0.06f;
  hoop.bounds.max.y = apex.y + 0.07f;
  AppendPolygonPrism(hoop, vertices, indices);

  // A short service ladder, mounted off the first facet to clear the hoops.
  const glm::vec2 mid = (ring[0] + ring[1]) * 0.5f;
  const glm::vec2 dir = glm::normalize(ring[1] - ring[0]);
  const OpeningBasis face{{mid.x, 0, mid.y}, {dir.x, 0, dir.y}, {dir.y, 0, -dir.x}, true};
  for (float x : {-0.17f, 0.17f}) {
    AppendOpeningBox(face, x - 0.02f, x + 0.02f, tank.y0, tank.y1 + 0.12f,
                     0.08f, 0.12f, false, vertices, indices);
    for (float y : {tank.y0 + 0.1f, tank.y1 - 0.1f}) {
      AppendOpeningBox(face, x - 0.02f, x + 0.02f, y, y + 0.04f, -0.04f, 0.08f,
                       true, vertices, indices);
    }
  }
  for (float y = tank.y0 + 0.22f; y < tank.y1; y += 0.25f) {
    AppendOpeningBox(face, -0.15f, 0.15f, y, y + 0.03f, 0.085f, 0.115f, false, vertices, indices);
  }
}

void AppendMassingPrism(const tactics::MassingDetail& detail, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  if (detail.top.size() == detail.footprint.size() && detail.top.size() >= 3 &&
      detail.depth > 0.0f) {
    AppendSurfacePatch(detail.top, detail.depth, vertices, indices);
    return;
  }
  if (detail.footprint.size() < 3 || detail.y1 <= detail.y0) return;
  tactics::Obstacle prism;
  prism.footprint = detail.footprint;
  prism.bounds.min.y = detail.y0;
  prism.bounds.max.y = detail.y1;
  AppendPolygonPrism(prism, vertices, indices);
}

// Keep the lid and fittings out of the FOV depth maps. Sight tests use
// the drum alone, while lighting and the see-through pass use the full mesh.
void AppendMassingDetail(const tactics::MassingDetail& detail, LitVertices* vertices,
                         std::vector<GLuint>* indices, std::vector<uint8_t>* materials = nullptr) {
  const size_t start = vertices->size();
  AppendMassingPrism(detail, vertices, indices);
  if (detail.tankRoofRise <= 0 || detail.dead) return;
  if (materials) {
    materials->resize(start, 0);
    materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Copper));
  }
  AppendTankFittings(detail, vertices, indices);
  if (materials) materials->resize(vertices->size(), static_cast<uint8_t>(Finish::Iron));
}

// A terrain stair as one concrete wedge: the sloped flight and the flat
// landing on top, each extruded down to the stair's base, sides outward.
void AppendTerrainStair(const tactics::TerrainStair& stair, LitVertices* vertices,
                        std::vector<GLuint>* indices) {
  const float baseY = stair.base - 0.05f;
  for (const std::vector<glm::vec3>* top : {&stair.flight, &stair.landing}) {
    if (top->size() < 3) continue;
    glm::vec3 center(0.0f);
    for (const glm::vec3& v : *top) center += v;
    center /= static_cast<float>(top->size());
    glm::vec3 topNormal = glm::cross((*top)[1] - (*top)[0], (*top)[2] - (*top)[0]);
    if (glm::length(topNormal) < 1e-7f) continue;
    topNormal = glm::normalize(topNormal);
    if (topNormal.y < 0.0f) topNormal = -topNormal;
    for (size_t i = 1; i + 1 < top->size(); ++i) {
      AppendTriangle((*top)[0], (*top)[i], (*top)[i + 1], topNormal, vertices, indices);
    }
    for (size_t i = 0; i < top->size(); ++i) {
      const glm::vec3 a = (*top)[i], b = (*top)[(i + 1) % top->size()];
      const glm::vec3 a0(a.x, baseY, a.z), b0(b.x, baseY, b.z);
      glm::vec3 normal = glm::cross(b - a, a0 - a);
      if (glm::length(normal) < 1e-7f) continue;
      normal = glm::normalize(normal);
      if (glm::dot(normal, center - a) > 0.0f) normal = -normal;  // Outward.
      AppendTriangle(a, b0, b, normal, vertices, indices);
      AppendTriangle(a, a0, b0, normal, vertices, indices);
    }
  }
}

void BuildTerrainStairMesh(const std::vector<tactics::TerrainStair>& stairs,
                           LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  for (const tactics::TerrainStair& stair : stairs) AppendTerrainStair(stair, &vertices, &indices);
  mesh->SetMesh(vertices, indices);
}

// Edges of `surface` shared (same endpoints, either direction) with one of its
// chain neighbours, i.e. the joints between consecutive deck/ramp slabs.
std::vector<char> SharedEdges(const std::vector<tactics::WalkSurface>& surfaces,
                              const tactics::WalkSurface& surface) {
  const std::vector<glm::vec3>& v = surface.vertices;
  std::vector<char> shared(v.size(), 0);
  auto same = [](const glm::vec3& p, const glm::vec3& q) { return glm::distance(p, q) < 1e-3f; };
  for (int neighbor : surface.neighbors) {
    const std::vector<glm::vec3>& w = surfaces[neighbor].vertices;
    for (size_t i = 0; i < v.size(); ++i) {
      const glm::vec3& a = v[i];
      const glm::vec3& b = v[(i + 1) % v.size()];
      for (size_t j = 0; j < w.size(); ++j) {
        const glm::vec3& c = w[j];
        const glm::vec3& d = w[(j + 1) % w.size()];
        if ((same(a, c) && same(b, d)) || (same(a, d) && same(b, c))) shared[i] = 1;
      }
    }
  }
  return shared;
}

// Axis-aligned box with outward normals (same faces as CubeMesh, in world
// space), for the legacy sidewalk slabs in the static scene mesh.
void AppendBox(const AABB& box, LitVertices* vertices, std::vector<GLuint>* indices) {
  const glm::vec3 lo = box.min, hi = box.max;
  auto quad = [&](glm::vec3 a, glm::vec3 b, glm::vec3 c, glm::vec3 d, glm::vec3 n) {
    AppendTriangle(a, b, c, n, vertices, indices);
    AppendTriangle(a, c, d, n, vertices, indices);
  };
  quad({lo.x, hi.y, lo.z}, {lo.x, hi.y, hi.z}, {hi.x, hi.y, hi.z}, {hi.x, hi.y, lo.z}, {0, 1, 0});
  quad({lo.x, lo.y, lo.z}, {hi.x, lo.y, lo.z}, {hi.x, lo.y, hi.z}, {lo.x, lo.y, hi.z}, {0, -1, 0});
  quad({lo.x, lo.y, lo.z}, {lo.x, hi.y, lo.z}, {hi.x, hi.y, lo.z}, {hi.x, lo.y, lo.z}, {0, 0, -1});
  quad({lo.x, lo.y, hi.z}, {hi.x, lo.y, hi.z}, {hi.x, hi.y, hi.z}, {lo.x, hi.y, hi.z}, {0, 0, 1});
  quad({lo.x, lo.y, lo.z}, {lo.x, lo.y, hi.z}, {lo.x, hi.y, hi.z}, {lo.x, hi.y, lo.z}, {-1, 0, 0});
  quad({hi.x, lo.y, lo.z}, {hi.x, hi.y, lo.z}, {hi.x, hi.y, hi.z}, {hi.x, lo.y, hi.z}, {1, 0, 0});
}


// Terrain overlays (FOV cones over hills) use the same triangles as the
// ground, clipped to each footprint triangle.
void AppendTerrainOverlay(const tactics::HeightField& terrain,
                          const std::array<glm::vec3, 3>& footprint,
                          std::vector<glm::vec3>* points, float lift = 0.08f);

// The tunnel roof (walk-surface index) a pavement patch lies on, or -1. A
// patch counts as on the roof when it sits at the roof's height and any of
// its corners (or its centroid) is over the bore: the roof is drawn on
// demand (camera see-through, issue #156), and the paving over it must go
// with it or it would hang in the air over the revealed tunnel.
int TunnelRoofUnder(const tactics::RoadSurface& patch,
                    const std::vector<tactics::TerrainTunnel>& tunnels) {
  if (patch.vertices.size() < 3) return -1;
  glm::vec3 centroid(0.0f);
  for (const glm::vec3& v : patch.vertices) centroid += v;
  centroid /= static_cast<float>(patch.vertices.size());
  for (const tactics::TerrainTunnel& tunnel : tunnels) {
    if (tunnel.roofSurface < 0 || tunnel.roof.empty()) continue;
    const float roofY = tunnel.roof.front().y;
    if (std::fabs(centroid.y - roofY) > 0.5f) continue;
    const auto over = [&](const glm::vec3& p) {
      return tactics::PointStrictlyInConvexPolygon(glm::vec2(p.x, p.z), tunnel.bore, 1e-3f);
    };
    if (over(centroid)) return tunnel.roofSurface;
    for (const glm::vec3& v : patch.vertices) {
      if (over(v)) return tunnel.roofSurface;
    }
  }
  return -1;
}

// Streets and sidewalks are planar patches at their own heights (a city's
// levels are planar too), batched into one mesh per material. Patches over
// a tunnel roof form a triangle group keyed by that roof's walk-surface
// index (everything else is group -1), so the opaque pass can leave them
// out together with a camera-faded roof.
void BuildPavementMesh(const std::vector<tactics::RoadSurface>& patches, float thickness,
                       const std::vector<tactics::TerrainTunnel>& tunnels,
                       LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  for (const auto& patch : patches) {
    AppendSurfacePatch(patch.vertices, thickness, &vertices, &indices);
    groups.resize(indices.size() / 3, TunnelRoofUnder(patch, tunnels));
  }
  mesh->SetChunkedMesh(vertices, indices, kCullGridCells, &groups);
}

// Tunnel roofs (issue #156): the slab restoring the raised level over each
// bore, as its own mesh grouped by the roof's walk-surface index. It is
// drawn with the terrain (same concrete, same depth bias) but, unlike the
// tier prisms, it can hide a figure or movement frontier standing in the
// tunnel, so the camera see-through pass skips a crossed roof here and
// re-draws it translucent after the figures.
void BuildTunnelRoofMesh(const std::vector<tactics::TerrainTunnel>& tunnels,
                         LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  for (const tactics::TerrainTunnel& tunnel : tunnels) {
    // The slab's long sides run along the bore inside the solid tier; drawn,
    // their faces poke through the terrain at some camera angles. Only the
    // portal ends (the short edges) keep a face.
    std::vector<char> hidden(tunnel.roof.size(), 0);
    if (tunnel.roof.size() == 4) {
      const float e0 = glm::distance(tunnel.roof[0], tunnel.roof[1]);
      const float e1 = glm::distance(tunnel.roof[1], tunnel.roof[2]);
      for (size_t i = 0; i < 4; ++i) hidden[i] = ((i % 2 == 0) == (e0 > e1)) ? 1 : 0;
    }
    // The top face also butts against the tier tops beside the bore at the
    // same height; float rounding along that shared edge leaves a hairline
    // gap showing the dark bore as a dashed line. Overlap the neighbours by
    // a sliver (same height and colour, so the overlap is invisible).
    std::vector<glm::vec3> roof = tunnel.roof;
    glm::vec3 centre(0.0f);
    for (const glm::vec3& v : roof) centre += v / static_cast<float>(roof.size());
    for (size_t i = 0; i < roof.size(); ++i) {
      if (!hidden[i]) continue;
      const glm::vec3 a = tunnel.roof[i], b = tunnel.roof[(i + 1) % roof.size()];
      glm::vec3 out = glm::cross(b - a, glm::vec3(0, 1, 0));
      out.y = 0.0f;
      if (glm::length(out) < 1e-6f) continue;
      out = glm::normalize(out);
      if (glm::dot(out, 0.5f * (a + b) - centre) < 0.0f) out = -out;
      roof[i] += out * 0.06f;
      roof[(i + 1) % roof.size()] += out * 0.06f;
    }
    AppendSurfacePatch(roof, 0.45f, &vertices, &indices, &hidden);
    groups.resize(indices.size() / 3, tunnel.roofSurface);
  }
  mesh->SetChunkedMesh(vertices, indices, kCullGridCells, &groups);
}

void BuildStreetFixtureMeshes(
    const std::vector<tactics::Obstacle>& obstacles,
    const std::vector<tactics::StreetProp>& props, LitTriangleMesh* furnitureMesh,
    LitTriangleMesh* depthMesh,
    std::array<LitTriangleMesh, static_cast<size_t>(StreetPropMaterial::Count)>* materialMeshes) {
  LitVertices furnitureVertices;
  std::vector<GLuint> furnitureIndices;
  for (const tactics::Obstacle& obstacle : obstacles) {
    if (!tactics::IsStreetFixture(obstacle.kind)) continue;
    AppendStreetFixture(obstacle, &furnitureVertices, &furnitureIndices);
  }
  furnitureMesh->SetChunkedMesh(furnitureVertices, furnitureIndices, kCullGridCells);

  LitVertices depthVertices;
  std::vector<GLuint> depthIndices;
  std::array<LitVertices, static_cast<size_t>(StreetPropMaterial::Count)> vertices;
  std::array<std::vector<GLuint>, static_cast<size_t>(StreetPropMaterial::Count)> indices;
  for (const tactics::StreetProp& prop : props) {
    for (const StreetPropPart& part : BuildStreetPropParts(prop)) {
      AppendBoxModel(part.model, &depthVertices, &depthIndices);
      AppendBoxModel(part.model, &vertices[part.material], &indices[part.material]);
    }
  }
  depthMesh->SetChunkedMesh(depthVertices, depthIndices, kCullGridCells);
  for (size_t i = 0; i < materialMeshes->size(); ++i) {
    (*materialMeshes)[i].SetChunkedMesh(vertices[i], indices[i], kCullGridCells);
  }
}

// Everything static the shadow-map FOV prototype (issue #110) casts from
// and receives on, apart from the ground itself and the pavement (see
// BuildFovPavementMesh): obstacles (walls + roofs), decks/ramps as
// 0.45-thick slabs (matching the gameplay LOS slab in LineOfSightClear and
// the lit pass), and street fixtures. Built once per scene so each per-unit
// pass is one draw.
// Facade openings are left out: they only receive the tint (drawn from the
// facade mesh, see DrawFovMasks). As casters the recessed parts sit
// inside the solid wall and the frames stand a few centimetres proud of it,
// yet they were most of a city's triangles in every depth map.
void BuildFovSceneMesh(const tactics::Scene& scene, LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  for (const tactics::Obstacle& obstacle : scene.obstacles) {
    if (obstacle.navOnly) continue;  // A cliff edge: the terrain mesh is the caster.
    // Rubble occludes where the chunk is right now, not where it will land:
    // it joins the depth maps from the debris mesh (see UpdateDebris).
    if (obstacle.kind == tactics::ObstacleKind::Rubble) continue;
    if (tactics::IsStreetFixture(obstacle.kind)) {
      AppendStreetFixture(obstacle, &vertices, &indices);
    } else {
      AppendPolygonPrism(obstacle, &vertices, &indices);
    }
  }
  for (const tactics::StreetProp& prop : scene.props) {
    for (const StreetPropPart& part : BuildStreetPropParts(prop)) {
      AppendBoxModel(part.model, &vertices, &indices);
    }
  }
  // Parapets, roof furniture and awnings occlude like the gameplay LOS.
  for (const tactics::MassingDetail& d : scene.massing) {
    if (d.dead) continue;
    AppendMassingPrism(d, &vertices, &indices);
  }
  for (const tactics::WalkSurface& surface : scene.walkSurfaces) {
    if (surface.climbProxy) continue;
    AppendSurfacePatch(surface.vertices, 0.45f, &vertices, &indices);
    if (surface.stair) AppendStairSteps(surface.vertices, &vertices, &indices);
  }
  for (const tactics::TerrainStair& stair : scene.terrainStairs) {
    AppendTerrainStair(stair, &vertices, &indices);
  }
  mesh->SetChunkedMesh(vertices, indices, BuildingGrid(scene));
}

// Pavement is a mask receiver but not a caster (issue #319): gameplay LOS
// ignores sidewalks and roads, and a 0.12 curb in the depth maps combs the
// mask boundary along every sidewalk edge (and self-shadow acne stripes the
// pavement at grazing sightlines). The ground box/terrain underneath is the
// caster there instead, matching the CPU overlay.
void BuildFovPavementMesh(const tactics::Scene& scene, LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  for (const AABB& slab : scene.sidewalks) AppendBox(slab, &vertices, &indices);
  for (const tactics::RoadSurface& sidewalk : scene.sidewalkSurfaces) {
    AppendSurfacePatch(sidewalk.vertices, 0.10f, &vertices, &indices);
  }
  for (const tactics::RoadSurface& road : scene.roads) {
    AppendSurfacePatch(road.vertices, 0.0f, &vertices, &indices);
  }
  mesh->SetChunkedMesh(vertices, indices, kCullGridCells);
}

// The trees' visible meshes, baked once per scene like the street fixtures.
// One mesh serves the lit pass, the sun shadow pass and the FOV mask -- where
// it is both caster and receiver, so the overlay self-occludes against the
// same surfaces it tints and trunks/canopies tint on their eye-facing side
// through the plain static-receiver path. (Gameplay LOS still uses each
// tree's TreeOccluder prism; the overlay now follows the visual silhouette.)
void BuildTreeMesh(const std::vector<tactics::TreeDecoration>& trees,
                   LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  for (const tactics::TreeDecoration& tree : trees) {
    AppendTreeMesh(tree, &vertices, &indices);
  }
  mesh->SetChunkedMesh(vertices, indices, kCullGridCells);
}

// One static batch per finish. The edging and plaza inlay share edges with
// the brickwork so the whole park can lie in one plane without z-fighting.
void BuildParkMeshes(const std::vector<tactics::UrbanPark>& parks, LitTriangleMesh* lawns,
                     LitTriangleMesh* paths, LitTriangleMesh* stone) {
  struct Batch {
    LitVertices vertices;
    std::vector<GLuint> indices;
    void Add(const std::vector<glm::vec2>& polygon, float y) {
      const GLuint base = static_cast<GLuint>(vertices.size());
      for (glm::vec2 p : polygon) vertices.push_back({{p.x, y, p.y}, {0, 1, 0}});
      for (GLuint i = 2; i < polygon.size(); ++i) {
        indices.insert(indices.end(), {base, base + i, base + i - 1});
      }
    }
  } grass, brick, trim;
  for (const auto& park : parks) {
    // Just above the ground, below the movement overlays and the sidewalk.
    const float y = park.center.y + 0.025f;
    const auto band = [&](const auto& outer, const auto& inner, Batch& batch) {
      for (size_t i = 0; i < outer.size(); ++i) {
        const size_t j = (i + 1) % outer.size();
        batch.Add({outer[i], outer[j], inner[j], inner[i]}, y);
      }
    };
    for (const auto& lawn : park.lawns) grass.Add(lawn, y);
    for (const auto& path : park.paths) {
      // Scale about an interior point so even a path clipped to a tiny
      // extra edge at a street corner has a continuous border. Long paths
      // get broader stone landings at either end.
      glm::vec2 middle(0.0f);
      for (glm::vec2 p : path) middle += p;
      middle /= static_cast<float>(path.size());
      auto inset = path;
      for (auto& p : inset) p = glm::mix(middle, p, 0.89f);
      band(path, inset, trim);
      brick.Add(inset, y);
    }
    // Subdivide the octagon's sides for a round inlay at the crossing.
    const glm::vec2 center(park.center.x, park.center.z);
    std::vector<glm::vec2> edge, rim, outer, inner;
    for (size_t i = 0; i < park.plaza.size(); ++i) {
      const glm::vec2 a = park.plaza[i], b = park.plaza[(i + 1) % park.plaza.size()];
      for (int j = 0; j < 3; ++j) {
        const glm::vec2 p = glm::mix(a, b, j / 3.0f);
        const glm::vec2 radial = glm::normalize(p - center) * glm::distance(center, a);
        edge.push_back(p);
        rim.push_back(glm::mix(center, p, 0.94f));
        outer.push_back(center + radial * 0.50f);
        inner.push_back(center + radial * 0.42f);
      }
    }
    band(edge, rim, trim);
    band(rim, outer, brick);
    band(outer, inner, trim);
    brick.Add(inner, y);
  }
  lawns->SetChunkedMesh(grass.vertices, grass.indices, kCullGridCells);
  paths->SetChunkedMesh(brick.vertices, brick.indices, kCullGridCells);
  stone->SetChunkedMesh(trim.vertices, trim.indices, kCullGridCells);
}

// The distant-city prisms (issues #397/#398) baked into static lit meshes,
// one per prism kind, so each kind draws through the regular lit pipeline
// with the same color and thermal material as its on-map counterpart
// (ground tiers, asphalt roads, sidewalk aprons, building walls, the deck).
// Per prism: one quad per footprint edge plus a top fan (decks also get a
// bottom face -- they are seen from below).
constexpr int kDistantKindCount = 5;

void BuildDistantCityMeshes(const std::vector<tactics::DistantPrism>& prisms,
                            LitTriangleMesh* meshes) {
  std::vector<LitTriangleMesh::Vertex> vertices[kDistantKindCount];
  std::vector<GLuint> indices[kDistantKindCount];
  for (const tactics::DistantPrism& prism : prisms) {
    const size_t count = prism.footprint.size();
    if (count < 3 || prism.top.size() != count) continue;
    const int kind = std::min(static_cast<int>(prism.kind), kDistantKindCount - 1);
    std::vector<LitTriangleMesh::Vertex>& verts = vertices[kind];
    std::vector<GLuint>& idx = indices[kind];
    const auto quad = [&](GLuint base) {
      idx.insert(idx.end(), {base, base + 1, base + 2, base + 2, base + 3, base});
    };
    // Side faces. The footprint is CCW in XZ, so (e.z, -e.x) points outward.
    for (size_t i = 0; i < count; ++i) {
      const size_t j = (i + 1) % count;
      const glm::vec2 a = prism.footprint[i], b = prism.footprint[j];
      const float len = glm::length(b - a);
      if (len < 1e-4f) continue;
      const glm::vec2 e = (b - a) / len;
      const glm::vec3 normal(e.y, 0.0f, -e.x);
      const GLuint base = static_cast<GLuint>(verts.size());
      verts.push_back({{a.x, prism.base, a.y}, normal});
      verts.push_back({{b.x, prism.base, b.y}, normal});
      verts.push_back({{b.x, prism.top[j], b.y}, normal});
      verts.push_back({{a.x, prism.top[i], a.y}, normal});
      quad(base);
    }
    // Top face, a fan. Newell normal (tops may slope), kept pointing up.
    glm::vec3 topNormal(0.0f);
    for (size_t i = 0; i < count; ++i) {
      const size_t j = (i + 1) % count;
      const glm::vec3 p(prism.footprint[i].x, prism.top[i], prism.footprint[i].y);
      const glm::vec3 q(prism.footprint[j].x, prism.top[j], prism.footprint[j].y);
      topNormal += glm::cross(p, q);
    }
    if (glm::dot(topNormal, topNormal) < 1e-8f) topNormal = glm::vec3(0.0f, 1.0f, 0.0f);
    topNormal = glm::normalize(topNormal);
    if (topNormal.y < 0.0f) topNormal = -topNormal;
    const GLuint topBase = static_cast<GLuint>(verts.size());
    for (size_t i = 0; i < count; ++i) {
      const glm::vec2 p = prism.footprint[i];
      verts.push_back({{p.x, prism.top[i], p.y}, topNormal});
    }
    for (size_t i = 1; i + 1 < count; ++i) {
      idx.insert(idx.end(),
                 {topBase, topBase + static_cast<GLuint>(i), topBase + static_cast<GLuint>(i + 1)});
    }
    if (prism.kind == tactics::DistantPrism::Kind::Deck) {
      const GLuint bottomBase = static_cast<GLuint>(verts.size());
      for (size_t i = 0; i < count; ++i) {
        const glm::vec2 p = prism.footprint[i];
        verts.push_back({{p.x, prism.base, p.y}, {0.0f, -1.0f, 0.0f}});
      }
      for (size_t i = 1; i + 1 < count; ++i) {
        idx.insert(idx.end(), {bottomBase, bottomBase + static_cast<GLuint>(i + 1),
                               bottomBase + static_cast<GLuint>(i)});
      }
    }
  }
  for (int k = 0; k < kDistantKindCount; ++k) {
    meshes[k].SetChunkedMesh(vertices[k], indices[k], kCullGridCells);
  }
}

// Content hash of the static geometry BuildFovSceneMesh consumes, so the
// mesh is rebuilt only when the scene actually changes (successive scenes
// can reuse the same GameLogic address, so an address key won't do).
unsigned long long FovSceneFingerprint(const tactics::Scene& scene) {
  unsigned long long h = 1469598103934665603ULL;
  auto mix = [&](const void* data, size_t bytes) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < bytes; ++i) {
      h ^= p[i];
      h *= 1099511628211ULL;
    }
  };
  auto mixVec3s = [&](const std::vector<glm::vec3>& v) {
    mix(v.data(), v.size() * sizeof(glm::vec3));
  };
  for (const tactics::Obstacle& o : scene.obstacles) {
    if (o.kind == tactics::ObstacleKind::Rubble) continue;  // Not in the mesh.
    mix(&o.bounds, sizeof(o.bounds));
    mix(&o.kind, sizeof(o.kind));
    mix(&o.fixtureModel, sizeof(o.fixtureModel));
    mix(&o.fixtureYaw, sizeof(o.fixtureYaw));
    mix(&o.fixtureBaseY, sizeof(o.fixtureBaseY));
    mix(&o.fixtureRoll, sizeof(o.fixtureRoll));
    mix(o.footprint.data(), o.footprint.size() * sizeof(glm::vec2));
    mix(o.profile.data(), o.profile.size() * sizeof(glm::vec2));
  }
  for (const tactics::StreetProp& prop : scene.props) {
    mix(&prop.kind, sizeof(prop.kind));
    mix(&prop.position, sizeof(prop.position));
    mix(&prop.yaw, sizeof(prop.yaw));
    mix(&prop.secondaryYaw, sizeof(prop.secondaryYaw));
  }
  for (const tactics::MassingDetail& d : scene.massing) {
    mix(d.footprint.data(), d.footprint.size() * sizeof(glm::vec2));
    mix(&d.y0, sizeof(d.y0));
    mix(&d.y1, sizeof(d.y1));
    mix(d.top.data(), d.top.size() * sizeof(glm::vec3));
    mix(&d.depth, sizeof(d.depth));
  }
  for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
    mix(&o.dead, sizeof(o.dead));
    mix(&o.detached, sizeof(o.detached));
    mix(&o.obstacle, sizeof(o.obstacle));
    mix(&o.wallEdge, sizeof(o.wallEdge));
    mix(&o.u0, sizeof(o.u0));
    mix(&o.u1, sizeof(o.u1));
    mix(&o.y0, sizeof(o.y0));
    mix(&o.y1, sizeof(o.y1));
  }
  for (const tactics::WalkSurface& s : scene.walkSurfaces) mixVec3s(s.vertices);
  for (const tactics::TerrainStair& s : scene.terrainStairs) {
    mixVec3s(s.flight);
    mixVec3s(s.landing);
  }
  mix(scene.sidewalks.data(), scene.sidewalks.size() * sizeof(AABB));
  for (const tactics::RoadSurface& s : scene.sidewalkSurfaces) mixVec3s(s.vertices);
  for (const tactics::RoadSurface& s : scene.roads) mixVec3s(s.vertices);
  // Trees change the FOV depth maps (the baked tree mesh is a caster), so a
  // scene differing only in trees must invalidate the cached maps too.
  for (const tactics::TreeDecoration& t : scene.trees) {
    mix(&t.position, sizeof(t.position));
    mix(&t.scale, sizeof(t.scale));
  }
  return h;
}

// Content hash of Scene::massing, so the massing meshes rebuild only when
// the dressing itself changes.
unsigned long long MassingFingerprint(const tactics::Scene& scene) {
  unsigned long long h = 1469598103934665603ULL ^ scene.massing.size();
  auto mix = [&](const void* data, size_t bytes) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < bytes; ++i) {
      h ^= p[i];
      h *= 1099511628211ULL;
    }
  };
  for (const tactics::MassingDetail& d : scene.massing) {
    mix(&d.kind, sizeof(d.kind));
    mix(&d.tankRoofRise, sizeof(d.tankRoofRise));
    mix(&d.dead, sizeof(d.dead));
    mix(&d.y0, sizeof(d.y0));
    mix(&d.y1, sizeof(d.y1));
    mix(&d.building, sizeof(d.building));
    mix(d.footprint.data(), d.footprint.size() * sizeof(glm::vec2));
    mix(d.top.data(), d.top.size() * sizeof(glm::vec3));
    mix(&d.depth, sizeof(d.depth));
  }
  return h;
}

// Hash of opening records and the facade styling inputs. The cache also
// depends on the obstacle and massing keys (wall and roof damage).
unsigned long long FacadeFingerprint(const tactics::Scene& scene) {
  unsigned long long h = 1469598103934665603ULL ^ scene.facadeOpenings.size();
  auto mix = [&](const void* data, size_t bytes) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < bytes; ++i) {
      h ^= p[i];
      h *= 1099511628211ULL;
    }
  };
  for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
    mix(&o.dead, sizeof(o.dead));
    mix(&o.detached, sizeof(o.detached));
    mix(&o.edgeA, sizeof(o.edgeA));
    mix(&o.edgeB, sizeof(o.edgeB));
    mix(&o.kind, sizeof(o.kind));
    mix(&o.building, sizeof(o.building));
    mix(&o.floor, sizeof(o.floor));
    mix(&o.obstacle, sizeof(o.obstacle));
    mix(&o.wallEdge, sizeof(o.wallEdge));
    mix(&o.u0, sizeof(o.u0));
    mix(&o.u1, sizeof(o.u1));
    mix(&o.y0, sizeof(o.y0));
    mix(&o.y1, sizeof(o.y1));
  }
  for (const auto& b : scene.buildings) {
    mix(&b.kind, sizeof(b.kind));
    mix(&b.style, sizeof(b.style));
    mix(&b.obstacle, sizeof(b.obstacle));
    mix(&b.enterable, sizeof(b.enterable));
    mix(&b.dead, sizeof(b.dead));
    mix(&b.simplified, sizeof(b.simplified));
    mix(&b.frontageEdge, sizeof(b.frontageEdge));
    mix(&b.courtyardEdge, sizeof(b.courtyardEdge));
    mix(&b.exteriorSeed, sizeof(b.exteriorSeed));
    mix(&b.baseY, sizeof(b.baseY));
    mix(&b.groundFloorHeight, sizeof(b.groundFloorHeight));
    mix(b.floors.data(), b.floors.size() * sizeof(tactics::Building::Floor));
  }
  for (const auto& line : scene.ziplines) {
    mix(&line.a, sizeof(line.a));
    mix(&line.b, sizeof(line.b));
  }
  return h;
}

// All facade opening geometry merged into a single mesh, its triangles
// grouped by building so camera-faded buildings' openings can be skipped.
void BuildFacadeMesh(const tactics::Scene& scene, LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  for (const tactics::FacadeOpening& opening : scene.facadeOpenings) {
    if (opening.dead) continue;
    AppendFacadeOpening(scene, opening, &vertices, &indices);
    groups.resize(indices.size() / 3, opening.building);
  }
  const size_t firstDetail = indices.size();
  std::vector<uint8_t> materials(vertices.size(), 0);
  AppendBuildingExteriors(scene, &vertices, &indices, &groups, &materials);
  mesh->SetChunkedMesh(vertices, indices, BuildingGrid(scene), &groups, firstDetail);
  mesh->SetMaterials(materials);
}

// Opening rectangles each obstacle's wall faces must cut out (recessed
// doors and factory windows), keyed by obstacle index, per footprint edge:
// (u0, y0, u1, y1) along the edge, as AppendWallFaceWithHoles reads them.
std::unordered_map<int, std::vector<std::vector<glm::vec4>>> RecessHolesByObstacle(
    const tactics::Scene& scene) {
  std::unordered_map<int, std::vector<std::vector<glm::vec4>>> holes;
  for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
    if (o.dead) continue;
    if (o.detached || OpeningIsRealGap(scene, o) || !OpeningRecessed(scene, o)) continue;
    if (o.obstacle < 0 || o.obstacle >= static_cast<int>(scene.obstacles.size())) continue;
    const tactics::Obstacle& wall = scene.obstacles[o.obstacle];
    if (wall.footprint.empty() || o.wallEdge < 0 ||
        o.wallEdge >= static_cast<int>(wall.footprint.size())) {
      continue;
    }
    auto& perEdge = holes[o.obstacle];
    perEdge.resize(wall.footprint.size());
    perEdge[o.wallEdge].emplace_back(o.u0, o.y0, o.u1, o.y1);
  }
  return holes;
}

// Content hash of Scene::walkSurfaces (vertices and neighbour links, which
// SharedEdges reads), so the batched deck mesh rebuilds only on scene change.
unsigned long long DeckFingerprint(const tactics::Scene& scene) {
  unsigned long long h = 1469598103934665603ULL ^ scene.walkSurfaces.size();
  auto mix = [&](const void* data, size_t bytes) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < bytes; ++i) {
      h ^= p[i];
      h *= 1099511628211ULL;
    }
  };
  for (const tactics::WalkSurface& s : scene.walkSurfaces) {
    mix(&s.overpass, sizeof(s.overpass));
    mix(&s.terrain, sizeof(s.terrain));
    mix(s.vertices.data(), s.vertices.size() * sizeof(glm::vec3));
    mix(s.neighbors.data(), s.neighbors.size() * sizeof(int));
    mix(s.groundConnections.data(), s.groundConnections.size() * sizeof(glm::vec3));
    mix(&s.stair, sizeof(s.stair));
    mix(&s.climbProxy, sizeof(s.climbProxy));
    mix(&s.facadeDrawn, sizeof(s.facadeDrawn));
  }
  return h;
}

// One lit batch per paint, with groups for the owning slab or obstacle's
// see-through pass. Local X follows the beam, Y its depth and Z its width.
void BuildBeams(const tactics::Scene& scene, tactics::Beam::Paint paint, LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  for (size_t i = 0; i < scene.beams.size(); ++i) {
    const auto& b = scene.beams[i];
    if (b.paint != paint || (b.obstacle >= 0 && scene.obstacles[b.obstacle].dead) ||
        (b.surface >= 0 && scene.walkSurfaces[b.surface].dead)) continue;
    const glm::vec3 x = b.b - b.a;
    const glm::vec3 up = std::abs(glm::normalize(x).y) < 0.99f ? glm::vec3(0, 1, 0)
                                                               : glm::vec3(1, 0, 0);
    const glm::vec3 z = glm::normalize(glm::cross(x, up)) * b.width;
    const glm::vec3 y = glm::normalize(glm::cross(z, x)) * b.depth;
    const glm::mat4 model(glm::vec4(x, 0), glm::vec4(y, 0), glm::vec4(z, 0),
                          glm::vec4(b.a - 0.5f * (y + z), 1));
    AppendBoxModel(model, &vertices, &indices);
    groups.resize(indices.size() / 3, static_cast<int>(i));
  }
  mesh->SetChunkedMesh(vertices, indices, kCullGridCells, &groups);
}

// Every walk surface as one static mesh (0.45-thick slabs, shared chain
// edges hidden): decks, ramps, roof slabs, stoops and rear platforms are
// scene-static, so re-tessellating them per frame (and per pane) is wasted
// work once facade stoops multiply their count (issue #152).
// `facadeDrawn` balcony slabs go to `casterOnly` instead: the facade draws
// their visible top, but the facade isn't a shadow caster, so the slab
// still casts from the depth pass.
void BuildDeckMesh(const tactics::Scene& scene, LitTriangleMesh* mesh,
                   LitTriangleMesh* casterOnly) {
  LitVertices vertices, casterVertices;
  std::vector<GLuint> indices, casterIndices;
  std::vector<int> groups, casterGroups;
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    if (scene.walkSurfaces[i].terrain) continue;
    if (scene.walkSurfaces[i].facadeDrawn) {
      AppendSurfacePatch(scene.walkSurfaces[i].vertices, kDeckThickness, &casterVertices,
                         &casterIndices);
      casterGroups.resize(casterIndices.size() / 3, static_cast<int>(i));
    }
    if (scene.walkSurfaces[i].climbProxy || scene.walkSurfaces[i].facadeDrawn) {
      groups.resize(indices.size() / 3, static_cast<int>(i));
      continue;
    }
    const std::vector<char> hidden = SharedEdges(scene.walkSurfaces, scene.walkSurfaces[i]);
    AppendSurfacePatch(scene.walkSurfaces[i].vertices, kDeckThickness, &vertices, &indices,
                       &hidden);
    if (scene.walkSurfaces[i].stair) {
      AppendStairSteps(scene.walkSurfaces[i].vertices, &vertices, &indices);
    }
    groups.resize(indices.size() / 3, static_cast<int>(i));
  }
  mesh->SetChunkedMesh(vertices, indices, BuildingGrid(scene), &groups);
  casterOnly->SetChunkedMesh(casterVertices, casterIndices, BuildingGrid(scene), &casterGroups);
}

// One walk surface exactly as the deck mesh draws it (slab with shared chain
// edges hidden, steps over a stair flight), for the per-surface see-through
// re-draw.
void AppendWalkSurface(const std::vector<tactics::WalkSurface>& surfaces, int index,
                       LitVertices* vertices, std::vector<GLuint>* indices) {
  const tactics::WalkSurface& surface = surfaces[index];
  const std::vector<char> hidden = SharedEdges(surfaces, surface);
  AppendSurfacePatch(surface.vertices, kDeckThickness, vertices, indices, &hidden);
  if (surface.stair) AppendStairSteps(surface.vertices, vertices, indices);
}

// One prism per massing detail, merged into a single mesh, grouped by
// building like the facade mesh.
void BuildMassingMesh(const tactics::Scene& scene, LitTriangleMesh* mesh) {
  LitVertices vertices;
  std::vector<GLuint> indices;
  std::vector<int> groups;
  std::vector<uint8_t> materials;
  for (const tactics::MassingDetail& d : scene.massing) {
    if (d.dead) continue;
    AppendMassingDetail(d, &vertices, &indices, &materials);
    groups.resize(indices.size() / 3, static_cast<int>(&d - scene.massing.data()));
  }
  mesh->SetChunkedMesh(vertices, indices, BuildingGrid(scene), &groups);
  if (!materials.empty()) {
    materials.resize(vertices.size(), 0);
    mesh->SetMaterials(materials);
  }
}

// For each walk surface, the building it belongs to: its explicit tag
// (interior floors and stairs), else the building whose roof slab it is (all
// its vertices on one building obstacle's top), or -1.
std::vector<int> RoofBuildings(const tactics::Scene& scene) {
  std::vector<int> buildings(scene.walkSurfaces.size(), -1);
  for (size_t i = 0; i < scene.walkSurfaces.size(); ++i) {
    const tactics::WalkSurface& surface = scene.walkSurfaces[i];
    if (surface.building >= 0) {
      buildings[i] = surface.building;
      continue;
    }
    for (const tactics::Obstacle& o : scene.obstacles) {
      if (o.building < 0) continue;
      bool inside = !surface.vertices.empty();
      for (const glm::vec3& v : surface.vertices) {
        inside &= v.x >= o.bounds.min.x - 0.05f && v.x <= o.bounds.max.x + 0.05f &&
                  v.z >= o.bounds.min.z - 0.05f && v.z <= o.bounds.max.z + 0.05f &&
                  std::fabs(v.y - o.bounds.max.y) < 0.1f;
      }
      if (inside) {
        buildings[i] = o.building;
        break;
      }
    }
  }
  return buildings;
}

// Content hash of what BuildObstacleMeshes reads from Scene::obstacles.
unsigned long long ObstacleFingerprint(const tactics::Scene& scene) {
  unsigned long long h = 1469598103934665603ULL ^ scene.obstacles.size();
  auto mix = [&](const void* data, size_t bytes) {
    const unsigned char* p = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < bytes; ++i) {
      h ^= p[i];
      h *= 1099511628211ULL;
    }
  };
  for (const tactics::Obstacle& o : scene.obstacles) {
    mix(&o.bounds, sizeof(o.bounds));
    mix(&o.kind, sizeof(o.kind));
    mix(&o.navOnly, sizeof(o.navOnly));
    mix(&o.dead, sizeof(o.dead));
    mix(&o.building, sizeof(o.building));
    mix(o.footprint.data(), o.footprint.size() * sizeof(glm::vec2));
    mix(o.profile.data(), o.profile.size() * sizeof(glm::vec2));
  }
  return h;
}

// The box frame of an obstacle the soft edge bevel (issue #448) can treat
// as a block: a plain bounds box, or a 4-point rectangular footprint (yawed
// building wall pieces, collapse slabs). Out-params are the box center,
// half extents along (U, world Y, V) and the unit U axis in world XZ.
// False for everything else: fractured pieces with a torn `profile` keep
// their hard edges, and non-rectangular convex footprints have no box frame
// (noted in the PR as the chamfered-mesh follow-up).
bool ObstacleBevelBox(const tactics::Obstacle& o, glm::vec3* center, glm::vec3* half,
                      glm::vec2* axis) {
  if (!o.profile.empty()) return false;
  const float midY = 0.5f * (o.bounds.min.y + o.bounds.max.y);
  const float halfY = 0.5f * (o.bounds.max.y - o.bounds.min.y);
  if (o.footprint.empty()) {
    *center = glm::vec3(0.5f * (o.bounds.min.x + o.bounds.max.x), midY,
                        0.5f * (o.bounds.min.z + o.bounds.max.z));
    *half = glm::vec3(0.5f * (o.bounds.max.x - o.bounds.min.x), halfY,
                      0.5f * (o.bounds.max.z - o.bounds.min.z));
    *axis = glm::vec2(1.0f, 0.0f);
    return true;
  }
  if (o.footprint.size() != 4) return false;
  const std::vector<glm::vec2>& f = o.footprint;
  const glm::vec2 e0 = f[1] - f[0], e1 = f[2] - f[1];
  const float lenU = glm::length(e0), lenV = glm::length(e1);
  if (lenU < 1e-4f || lenV < 1e-4f) return false;
  // A rectangle: opposite edges cancel and adjacent edges are perpendicular.
  if (glm::length(e0 + (f[3] - f[2])) > 1e-3f || glm::length(e1 + (f[0] - f[3])) > 1e-3f ||
      std::fabs(glm::dot(e0, e1)) > 1e-3f * lenU * lenV) {
    return false;
  }
  const glm::vec2 c = 0.25f * (f[0] + f[1] + f[2] + f[3]);
  *center = glm::vec3(c.x, midY, c.y);
  *half = glm::vec3(0.5f * lenU, halfY, 0.5f * lenV);
  *axis = e0 / lenU;
  return true;
}

// Fills the bevel boxes of the vertices appended for one obstacle:
// `boxes` is the parallel per-vertex array handed to SetBevelBoxes, grown
// (zero-filled) to the vertex count either way so the two stay aligned.
void StampBevelBox(const tactics::Obstacle& obstacle, size_t firstVertex, size_t vertexCount,
                   std::vector<LitTriangleMesh::BevelBox>* boxes) {
  boxes->resize(vertexCount);
  glm::vec3 center, half;
  glm::vec2 axis;
  if (!ObstacleBevelBox(obstacle, &center, &half, &axis)) return;
  for (size_t v = firstVertex; v < vertexCount; ++v) {
    (*boxes)[v].a = glm::vec4(center, axis.x);
    (*boxes)[v].b = glm::vec4(half, axis.y);
  }
}

// Every drawn obstacle (not nav-only cliff edges or street furniture, which
// has its own batch) as one static mesh, grouped by obstacle index so the
// camera-faded ones can be skipped: `drawn` with the recessed facade
// openings cut into its walls, `caster` solid for the shadow map.
void BuildObstacleMeshes(const tactics::Scene& scene,
                         const std::unordered_map<int, std::vector<std::vector<glm::vec4>>>& holes,
                         LitTriangleMesh* drawn, LitTriangleMesh* caster) {
  LitVertices drawnVertices, casterVertices;
  std::vector<uint8_t> materials;
  std::vector<GLuint> drawnIndices, casterIndices;
  std::vector<LitTriangleMesh::BevelBox> bevelBoxes;
  std::vector<int> groups;
  for (size_t i = 0; i < scene.obstacles.size(); ++i) {
    const tactics::Obstacle& obstacle = scene.obstacles[i];
    if (obstacle.navOnly || tactics::IsStreetFixture(obstacle.kind)) continue;
    // Rubble is drawn dynamically (DrawDebris): chunks animate their fall
    // before coming to rest, so they stay out of the static mesh.
    if (obstacle.kind == tactics::ObstacleKind::Rubble) continue;
    const size_t firstDrawnVertex = drawnVertices.size();
    if (obstacle.footprint.empty()) {
      AppendBox(obstacle.bounds, &drawnVertices, &drawnIndices);
      AppendBox(obstacle.bounds, &casterVertices, &casterIndices);
    } else {
      const auto obstacleHoles = holes.find(static_cast<int>(i));
      AppendPolygonPrism(obstacle, &drawnVertices, &drawnIndices,
                         obstacleHoles == holes.end() ? nullptr : &obstacleHoles->second);
      AppendPolygonPrism(obstacle, &casterVertices, &casterIndices);
    }
    StampBevelBox(obstacle, firstDrawnVertex, drawnVertices.size(), &bevelBoxes);
    AppendWallMaterials(scene, i, drawnVertices, &materials);
    groups.resize(drawnIndices.size() / 3, static_cast<int>(i));
  }
  drawn->SetChunkedMesh(drawnVertices, drawnIndices, BuildingGrid(scene), &groups);
  drawn->SetMaterials(materials);
  // SetChunkedMesh reorders only the indices, so the per-vertex bevel boxes
  // stay aligned. The caster feeds depth-only passes and skips them.
  drawn->SetBevelBoxes(bevelBoxes);
  caster->SetChunkedMesh(casterVertices, casterIndices, BuildingGrid(scene));
}

// Grid-bucketed index over the sidewalk surface patches: answers "which
// patches contain this XZ point" without scanning every patch. The frontier
// overlay rebuild asks this once per grid-cell corner; on a dense city map a
// linear PatchContainsXZ scan there was almost the whole rebuild cost
// (hundreds of milliseconds of planning-stage lag).
class SidewalkPatchIndex {
 public:
  explicit SidewalkPatchIndex(const std::vector<tactics::RoadSurface>& patches)
      : patches_(patches) {
    glm::vec2 lo(1e9f), hi(-1e9f);
    bounds_.resize(patches.size());
    signs_.resize(patches.size(), 1.0f);
    for (size_t i = 0; i < patches.size(); ++i) {
      const std::vector<glm::vec3>& verts = patches[i].vertices;
      if (verts.size() < 3) {
        bounds_[i] = {glm::vec2(1.0f), glm::vec2(-1.0f)};  // Empty.
        continue;
      }
      glm::vec2 bmin(1e9f), bmax(-1e9f);
      float area = 0.0f;
      for (size_t k = 0; k < verts.size(); ++k) {
        const glm::vec3& a = verts[k];
        const glm::vec3& b = verts[(k + 1) % verts.size()];
        area += a.x * b.z - a.z * b.x;
        bmin = glm::min(bmin, glm::vec2(a.x, a.z));
        bmax = glm::max(bmax, glm::vec2(a.x, a.z));
      }
      // Pad past the containment test's own tolerance so the box never
      // rejects a point the edge test would accept.
      bounds_[i] = {bmin - kPad, bmax + kPad};
      signs_[i] = area >= 0.0f ? 1.0f : -1.0f;
      lo = glm::min(lo, bounds_[i].first);
      hi = glm::max(hi, bounds_[i].second);
    }
    if (lo.x > hi.x) return;  // No usable patch; buckets stay empty.
    origin_ = lo;
    nx_ = static_cast<int>((hi.x - lo.x) / kCell) + 1;
    nz_ = static_cast<int>((hi.y - lo.y) / kCell) + 1;
    buckets_.resize(static_cast<size_t>(nx_) * nz_);
    for (size_t i = 0; i < patches.size(); ++i) {
      if (bounds_[i].first.x > bounds_[i].second.x) continue;
      const int x0 = CellX(bounds_[i].first.x), x1 = CellX(bounds_[i].second.x);
      const int z0 = CellZ(bounds_[i].first.y), z1 = CellZ(bounds_[i].second.y);
      for (int cz = z0; cz <= z1; ++cz)
        for (int cx = x0; cx <= x1; ++cx)
          buckets_[cz * nx_ + cx].push_back(static_cast<int>(i));
    }
  }

  // Highest patch surface among the patches containing (x, z), or nothing.
  // Matches PatchContainsXZ, patch by patch.
  std::optional<float> TopAt(float x, float z) const {
    if (buckets_.empty()) return std::nullopt;
    std::optional<float> top;
    for (int i : buckets_[CellZ(z) * nx_ + CellX(x)]) {
      const std::pair<glm::vec2, glm::vec2>& b = bounds_[i];
      if (x < b.first.x || x > b.second.x || z < b.first.y || z > b.second.y) continue;
      const std::vector<glm::vec3>& verts = patches_[i].vertices;
      const float sign = signs_[i];
      bool inside = true;
      for (size_t k = 0; k < verts.size() && inside; ++k) {
        const glm::vec3& a = verts[k];
        const glm::vec3& c = verts[(k + 1) % verts.size()];
        inside = sign * ((c.x - a.x) * (z - a.z) - (c.z - a.z) * (x - a.x)) >= -1e-4f;
      }
      if (inside) top = std::max(top.value_or(-1e9f), verts.front().y);
    }
    return top;
  }

 private:
  static constexpr float kCell = 4.0f;  // World units per bucket.
  static constexpr float kPad = 1e-3f;
  // Queries outside the grid clamp onto the border buckets; the per-patch
  // box test still rejects, so the answer stays exact.
  int CellX(float x) const {
    return std::clamp(static_cast<int>((x - origin_.x) / kCell), 0, nx_ - 1);
  }
  int CellZ(float z) const {
    return std::clamp(static_cast<int>((z - origin_.y) / kCell), 0, nz_ - 1);
  }

  const std::vector<tactics::RoadSurface>& patches_;
  std::vector<std::pair<glm::vec2, glm::vec2>> bounds_;  // Padded XZ boxes.
  std::vector<float> signs_;                             // Winding of each patch.
  glm::vec2 origin_{0.0f};
  int nx_ = 0, nz_ = 0;
  std::vector<std::vector<int>> buckets_;
};

bool PatchContainsXZ(const tactics::RoadSurface& patch, float x, float z) {
  if (patch.vertices.size() < 3) return false;
  float area = 0.0f;
  for (size_t i = 0; i < patch.vertices.size(); ++i) {
    const glm::vec3& a = patch.vertices[i];
    const glm::vec3& b = patch.vertices[(i + 1) % patch.vertices.size()];
    area += a.x * b.z - a.z * b.x;
  }
  const float sign = area >= 0.0f ? 1.0f : -1.0f;
  for (size_t i = 0; i < patch.vertices.size(); ++i) {
    const glm::vec3& a = patch.vertices[i];
    const glm::vec3& b = patch.vertices[(i + 1) % patch.vertices.size()];
    if (sign * ((b.x - a.x) * (z - a.z) - (b.z - a.z) * (x - a.x)) < -1e-4f) {
      return false;
    }
  }
  return true;
}

void DrawUnit(const Shader& shader, const CubeMesh& cube, const SphereMesh& sphere,
              const FigureMesh& body, const glm::mat4& viewProj, const glm::mat4& lightSpaceMatrix,
              const Unit& unit) {
  const Figure figure = BuildFigure(unit);
  shader.SetMat4("uModel", glm::mat4(1));
  shader.SetMat4("uMVP", viewProj);
  shader.SetMat4("uLightSpaceMatrix", lightSpaceMatrix);
  shader.SetVec4("uColor", figure.color);
  body.Draw(shader, figure.world);
  for (const FigurePart& part : figure.attachments) {
    if (part.primitive == FigurePrimitive::Rounded) {
      DrawLitModel(shader, sphere, viewProj, lightSpaceMatrix, part.model, part.color);
    } else {
      DrawLitModel(shader, cube, viewProj, lightSpaceMatrix, part.model, part.color);
    }
  }
}

// The neutral flag at rest / dropped (a carried one is part of its carrier's
// figure). Visible to both teams regardless of fog: it is a neutral objective.
bool FlagPlantedOnGround(const GameLogic& game) {
  return game.Flag().enabled && game.Flag().carrierId < 0;
}

void DrawPlantedFlag(const Shader& shader, const CubeMesh& cube, const SphereMesh& sphere,
                     const glm::mat4& viewProj, const glm::mat4& lightSpaceMatrix,
                     const GameLogic& game) {
  if (!FlagPlantedOnGround(game)) return;
  for (const FigurePart& part :
       BuildPlantedFlag(game.Flag().position, game.Flag().dropElapsed)) {
    if (part.primitive == FigurePrimitive::Rounded) {
      DrawLitModel(shader, sphere, viewProj, lightSpaceMatrix, part.model, part.color);
    } else {
      DrawLitModel(shader, cube, viewProj, lightSpaceMatrix, part.model, part.color);
    }
  }
}

void DrawPlantedFlagDepth(const Shader& shader, const CubeMesh& cube, const SphereMesh& sphere,
                          const glm::mat4& lightSpaceMatrix, const GameLogic& game) {
  if (!FlagPlantedOnGround(game)) return;
  for (const FigurePart& part :
       BuildPlantedFlag(game.Flag().position, game.Flag().dropElapsed)) {
    shader.SetMat4("uLightMVP", lightSpaceMatrix * part.model);
    if (part.primitive == FigurePrimitive::Rounded) {
      sphere.Draw();
    } else {
      cube.Draw();
    }
  }
}

// Per-frame callers (ghost FOV and ghost drawing, every pane) ask the same
// obstacle queries about the same tile; the answer only changes when the
// sight obstacles are rebuilt or the tile moves, so remember the last few.
struct GhostQueryKey {
  unsigned long long revision = 0;
  glm::vec3 feet{0.0f};
  bool operator==(const GhostQueryKey& o) const { return revision == o.revision && feet == o.feet; }
};
constexpr size_t kGhostQueryCacheSize = 16;

const std::vector<tactics::PeekOption>& CachedPeekOptions(const GameLogic& game,
                                                          const glm::vec3& feet) {
  static std::vector<std::pair<GhostQueryKey, std::vector<tactics::PeekOption>>> cache;
  const GhostQueryKey key{game.SightRevision(), feet};
  for (const auto& entry : cache) {
    if (entry.first == key) return entry.second;
  }
  if (cache.size() >= kGhostQueryCacheSize) cache.erase(cache.begin());
  cache.emplace_back(key, tactics::PeekOptions(game.SightObstacles(), feet));
  return cache.back().second;
}

struct ArrivalCover {
  tactics::CoverTile tile;
  float coverYaw = 0.0f;
  bool attack = false;
  float attackNormalYaw = 0.0f;
};

const ArrivalCover& CachedArrivalCover(const GameLogic& game, const glm::vec3& feet) {
  static std::vector<std::pair<GhostQueryKey, ArrivalCover>> cache;
  const GhostQueryKey key{game.SightRevision(), feet};
  for (const auto& entry : cache) {
    if (entry.first == key) return entry.second;
  }
  if (cache.size() >= kGhostQueryCacheSize) cache.erase(cache.begin());
  ArrivalCover result;
  result.tile = tactics::ClassifyCover(game.SightObstacles(), feet, &result.coverYaw);
  result.attack =
      tactics::ClassifyAttackPosition(game.SightObstacles(), feet, &result.attackNormalYaw);
  cache.emplace_back(key, result);
  return cache.back().second;
}

// The planned peek's stand-in: the figure on the tile the peek starts from
// (`from`: its own tile, or the end of a move chained before it), held at the
// fully leaned-out aimed stance (so EyePosition() is the corner-peeking eye,
// and its facing is the wall it peeks around). `legYaw` is the facing the
// figure arrives with. False if the peek's corner isn't open from `from`.
bool BuildPeekGhost(const GameLogic& game, const Unit& unit, const tactics::PlannedAction& peek,
                    const glm::vec3& from, float legYaw, Unit* out,
                    tactics::PeekOption* optionOut = nullptr) {
  for (const tactics::PeekOption& option : CachedPeekOptions(game, from)) {
    if (option.side != peek.peekSide) continue;
    Unit ghost = unit;
    ghost.traversal = {};
    ghost.position = from;
    ghost.facingYaw = option.wallYaw;
    ghost.facingPitch = 0.0f;
    ghost.turnLag = 0.0f;
    ghost.idleElapsed = 0.0f;
    ghost.walkPhase = 0.0f;
    ghost.walkBlend = 0.0f;
    ghost.climbBlend = 0.0f;
    ghost.coverKind = 0;
    ghost.coverBlend = 0.0f;
    ghost.shootElapsed = -1.0f;
    ghost.rideTravel = -1.0f;
    ghost.grabElapsed = -1.0f;
    // peekWallYaw drives the drawn swing (the rig sweeps it on the beat's
    // envelope), so the ghost must carry the option's wall.
    ghost.peekElapsed = tactics::constants::kPeekOutSeconds;
    // A peek that overruns the turn freezes at the 5 s mark: the ghost holds
    // that last frame (still mid-lean), not the fully leaned-out pose. Only
    // the last action of the chain (`plan`) can overrun.
    if (&peek == &unit.plan && tactics::OverrunSeconds(unit) > tactics::kChainEpsilon) {
      const float frozenAt = tactics::kTurnBudgetSeconds - tactics::PlanStartSeconds(unit) +
                             unit.plan.progress;
      ghost.peekElapsed = glm::clamp(frozenAt, 0.0f, tactics::constants::kPeekTotalSeconds);
    }
    ghost.peekYaw = option.stepYaw;
    ghost.peekLean = option.lean;
    ghost.peekLegYaw = legYaw;
    ghost.peekWallYaw = option.wallYaw;
    *out = ghost;
    if (optionOut) *optionOut = option;
    return true;
  }
  return false;
}

// Frozen stand-in for `unit` at the end of a planned move: the destination,
// the planned final facing and the pose (cover crouch/lean, attack-position
// lean) the figure will take on arrival. Drawn as the translucent ghost, and its
// eye is where the preview FOV is cast from.
Unit BuildMoveGhost(const GameLogic& game, const Unit& unit, const tactics::PlannedAction& move) {
  Unit ghost = unit;
  ghost.traversal = {};
  ghost.position = move.movePath.back();
  ghost.facingYaw = move.endFacingYaw;
  ghost.turnLag = 0.0f;
  // Frozen stand-in: the copy would otherwise inherit the live figure's
  // idle/walk clocks and cover pose (which belongs to its current tile).
  ghost.idleElapsed = 0.0f;
  ghost.walkPhase = 0.0f;
  ghost.walkBlend = 0.0f;
  ghost.climbBlend = 0.0f;
  ghost.facingPitch = 0.0f;
  // A figure frozen mid-peek still carries the beat's clock and lean; the
  // destination stand-in is a regular standing pose, not the frozen lean.
  ghost.peekElapsed = -1.0f;
  ghost.peekLean = 0.0f;
  // The cover pose belongs to the destination, not the current tile:
  // classify it so a ghost ending behind cover crouches (or leans) as
  // the figure will on arrival.
  {
    const ArrivalCover& arrival = CachedArrivalCover(game, ghost.position);
    const tactics::CoverTile& tile = arrival.tile;
    ghost.coverKind = tile.kind == tactics::CoverKind::None ? 0 : (tile.crouch ? 2 : 1);
    ghost.coverYaw = arrival.coverYaw;
    // Attack position (issue #369): the ghost leans on the sill/railing
    // at the chosen facing, which stays inside the position's arc. The
    // planned up/down look (issue #370) deepens the lean or crouches it,
    // so the preview (and its FOV eye) matches the arrival pose.
    if (arrival.attack) {
      ghost.coverKind = 3;
      ghost.coverYaw = tactics::ClampAttackFacing(ghost.facingYaw, arrival.attackNormalYaw);
      ghost.facingPitch = tactics::ClampAttackPitch(move.endFacingPitch);
    }
    ghost.coverBlend = ghost.coverKind != 0 ? 1.0f : 0.0f;
  }
  ghost.shootElapsed = -1.0f;
  ghost.rideTravel = -1.0f;
  ghost.grabElapsed = -1.0f;
  if (!unit.plan.moveRides.empty()) {
    const auto atCut = tactics::PathPositionAt(unit.plan.movePath, unit.plan.moveRides, unit.runSpeed,
        tactics::constants::kRoundDuration - unit.traversal.Remaining(), &ghost.traversal);
    if (ghost.traversal.Active()) {
      ghost.position = atCut;
      const auto& link = ghost.traversal.link;
      ghost.facingYaw = std::atan2(link.to.z - link.from.z, link.to.x - link.from.x);
      ghost.coverKind = 0;
      ghost.coverBlend = 0.0f;
    }
  }
  return ghost;
}

// One translucent stand-in of a figure's planned chain this turn.
struct ChainGhost {
  Unit figure;
  const tactics::PlannedAction* action = nullptr;  // The move/peek it stands for.
  bool peek = false;
  glm::vec3 peekFrom{0.0f};  // Peek only: the tile it leans from...
  glm::vec3 peekSpot{0.0f};  // ...and the lean point past the corner.
};

// Multi-action turns (issue #399): a ghost for every move and peek planned
// this turn (planPrefix, then plan), each placed where the chain has taken the
// figure by then -- so a move keeps its destination ghost after another
// action is chained behind it, and a chained peek leans from the end of the
// move before it. A move directly followed by a peek leaves no standing ghost
// of its own: the peek's ghost stands on that same tile. Last round's carried
// remainder only advances the start position (it is drawn in amber).
std::vector<ChainGhost> BuildChainGhosts(const GameLogic& game, const Unit& unit) {
  std::vector<ChainGhost> out;
  glm::vec3 pos = unit.position;
  float yaw = unit.facingYaw;
  for (const tactics::PlannedAction& a : unit.carry) {
    if (a.type == tactics::PlannedActionType::Move && a.movePath.size() >= 2) {
      pos = a.movePath.back();
      yaw = a.endFacingYaw;
    }
  }
  std::vector<const tactics::PlannedAction*> planned;
  for (const tactics::PlannedAction& a : unit.planPrefix) planned.push_back(&a);
  if (unit.plan.type != tactics::PlannedActionType::None) planned.push_back(&unit.plan);
  for (size_t i = 0; i < planned.size(); ++i) {
    const tactics::PlannedAction& a = *planned[i];
    if (a.type == tactics::PlannedActionType::Move && a.movePath.size() >= 2) {
      const bool peekNext =
          i + 1 < planned.size() && planned[i + 1]->type == tactics::PlannedActionType::Peek;
      if (!peekNext) {
        ChainGhost g;
        g.figure = BuildMoveGhost(game, unit, a);
        g.action = &a;
        out.push_back(std::move(g));
      }
      pos = a.movePath.back();
      yaw = a.endFacingYaw;
    } else if (a.type == tactics::PlannedActionType::Peek) {
      ChainGhost g;
      tactics::PeekOption option;
      if (BuildPeekGhost(game, unit, a, pos, yaw, &g.figure, &option)) {
        g.action = &a;
        g.peek = true;
        g.peekFrom = pos;
        g.peekSpot = option.spot;
        out.push_back(std::move(g));
      }
    }
  }
  return out;
}

// Translucent ghost with a wire grid over its front surfaces. A depth-only
// prepass first keeps just the nearest surface per pixel,
// so overlapping limbs/torso blend once instead of stacking darker. Expects
// blending on and depth writes off (the caller's ghost state); restores both.
void DrawGhostFigure(const Shader& shader, const CubeMesh& cube, const SphereMesh& sphere,
                     const FigureMesh& body, const glm::mat4& viewProj, const Unit& unit,
                     const glm::vec4& color) {
  const Figure figure = BuildFigure(unit);
  shader.SetVec4("uColor", color);
  const auto drawParts = [&]() {
    shader.SetMat4("uMVP", viewProj);
    body.Draw(shader, figure.world);
    for (const FigurePart& part : figure.attachments) {
      shader.SetMat4("uMVP", viewProj * part.model);
      if (part.primitive == FigurePrimitive::Rounded) {
        sphere.Draw();
      } else {
        cube.Draw();
      }
    }
  };
  glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
  glDepthMask(GL_TRUE);
  drawParts();
  glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  glDepthMask(GL_FALSE);
  glDepthFunc(GL_LEQUAL);
  drawParts();
  // Keep the translucent fill legible at distance. Only the front grid
  // survives the depth prepass, including when an arm crosses the chest.
  shader.SetMat4("uMVP", viewProj);
  shader.SetVec4("uColor", glm::vec4(glm::vec3(color), color.a * 0.5f));
  body.Draw(shader, figure.world, true);
  glDepthFunc(GL_LESS);
}

// Aim gizmo for a planned attack position (issue #370): two angled slider
// arcs floating just outside the window frame -- the left/right facing arc
// swept at the current pitch, the up/down arc at the current yaw -- crossing
// at the planned aim direction. End ticks mark each axis' stops; the diamond
// at the intersection is the handle the player drags (main.cpp picks it via
// the same AimGizmo math).
void DrawAimGizmo(const Shader& shader, LineMesh& lines, const glm::mat4& viewProj,
                  const glm::vec3& feet, float normalYaw, float yaw, float pitch,
                  const glm::vec4& color) {
  constexpr int kSegments = 24;
  const glm::vec3 center = AimGizmoCenter(feet, normalYaw);
  shader.SetMat4("uMVP", viewProj);
  shader.SetVec4("uColor", color);
  const auto strip = [&](const std::vector<glm::vec3>& points) {
    lines.SetPoints(points);
    lines.Draw();
  };
  std::vector<glm::vec3> arc;
  arc.reserve(kSegments + 1);
  for (int i = 0; i <= kSegments; ++i) {  // Yaw slider, at the current pitch.
    const float a = normalYaw + tactics::kAttackArc * (2.0f * i / kSegments - 1.0f);
    arc.push_back(center + AimGizmoDirection(a, pitch) * kAimGizmoRadius);
  }
  strip(arc);
  arc.clear();
  for (int i = 0; i <= kSegments; ++i) {  // Pitch slider, at the current yaw.
    const float a = tactics::constants::kAttackPitchArc * (2.0f * i / kSegments - 1.0f);
    arc.push_back(center + AimGizmoDirection(yaw, a) * kAimGizmoRadius);
  }
  strip(arc);
  // Radial end ticks at the four stops.
  const auto tick = [&](float tickYaw, float tickPitch) {
    const glm::vec3 d = AimGizmoDirection(tickYaw, tickPitch);
    strip({center + d * (kAimGizmoRadius - 0.1f), center + d * (kAimGizmoRadius + 0.1f)});
  };
  tick(normalYaw - tactics::kAttackArc, pitch);
  tick(normalYaw + tactics::kAttackArc, pitch);
  tick(yaw, -tactics::constants::kAttackPitchArc);
  tick(yaw, tactics::constants::kAttackPitchArc);
  // The handle: a small diamond in the sphere's tangent plane at the
  // intersection, its corners along the two sliders' travel directions.
  const glm::vec3 handle = AimGizmoHandle(center, yaw, pitch);
  const glm::vec3 alongYaw(-std::sin(yaw), 0.0f, std::cos(yaw));
  const glm::vec3 alongPitch(-std::sin(pitch) * std::cos(yaw), std::cos(pitch),
                             -std::sin(pitch) * std::sin(yaw));
  constexpr float kHandleSize = 0.12f;
  strip({handle + alongYaw * kHandleSize, handle + alongPitch * kHandleSize,
         handle - alongYaw * kHandleSize, handle - alongPitch * kHandleSize,
         handle + alongYaw * kHandleSize});
}

// Faded, team-colored translucent figure of a remembered sighting plus a floor arrow
// along its movement direction (if it was moving).
void DrawSighting(const Shader& shader, LineMesh& lines, const CubeMesh& cube,
                  const SphereMesh& sphere, const FigureMesh& body, const glm::mat4& viewProj,
                  const Unit& sighted, const GameLogic::EnemySighting& s,
                  const std::vector<AABB>& sidewalks, float alpha,
                  const tactics::HeightField& terrain) {
  const glm::vec4 base = sighted.team == Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, 1.0f)
                                                    : glm::vec4(0.9f, 0.25f, 0.22f, 1.0f);
  const glm::vec4 color(base.r, base.g, base.b, alpha);
  // Sidewalk slabs are raised but cosmetic (unit y stays 0), so lift the ghost
  // and arrow onto whatever slab the remembered position stands over, else
  // they render buried under it.
  glm::vec3 position = s.position;
  for (const AABB& slab : sidewalks) {
    if (position.x >= slab.min.x && position.x <= slab.max.x && position.z >= slab.min.z &&
        position.z <= slab.max.z) {
      position.y = std::max(position.y, slab.max.y);
    }
  }
  Unit ghost = sighted;
  ghost.position = position;
  ghost.facingYaw = s.facingYaw;
  ghost.turnLag = 0.0f;
  ghost.walkPhase = s.walkPhase;
  ghost.walkBlend = s.walkBlend;
  ghost.traversal = s.traversal;
  ghost.climbBlend = s.climbBlend;
  ghost.idleElapsed = s.idleElapsed;
  ghost.alive = s.alive;
  ghost.knockdownElapsed = s.knockdownElapsed;
  ghost.knockdownAxis = s.knockdownAxis;
  // Ghosts are frozen snapshots: drop every live one-shot animation overlay.
  ghost.shootElapsed = -1.0f;
  ghost.rideTravel = -1.0f;
  ghost.grabElapsed = -1.0f;
  ghost.throwElapsed = -1.0f;
  if (glm::length(s.moveDirection) > 0.0f) {
    const glm::vec3 d = s.moveDirection;
    const glm::vec3 side(-d.z, 0.0f, d.x);
    // Centre the arrow's overall length on the ghost.
    const float kLength = 1.2f;
    const glm::vec3 tail = position - d * (kLength * 0.5f);
    const glm::vec3 tip = tail + d * kLength;
    // Closed outline of a fat arrow (shaft + head), traced as a line strip.
    const float kShaftHalfWidth = 0.08f;
    const float kHeadHalfWidth = 0.22f;
    const float kHeadLength = 0.4f;
    const glm::vec3 headBase = tip - d * kHeadLength;
    // Each arrow vertex sits a hair above the terrain under it (a no-op on
    // flat maps), so the outline drapes over slopes instead of burying into
    // them.
    const auto onGround = [&](const glm::vec3& p) {
      if (terrain.Empty()) return p + glm::vec3(0.0f, 0.02f, 0.0f);
      return glm::vec3(p.x, terrain.HeightAt(p.x, p.z) + 0.02f, p.z);
    };
    const std::vector<glm::vec3> arrow = {
        onGround(tail + side * kShaftHalfWidth),
        onGround(headBase + side * kShaftHalfWidth),
        onGround(headBase + side * kHeadHalfWidth), onGround(tip),
        onGround(headBase - side * kHeadHalfWidth),
        onGround(headBase - side * kShaftHalfWidth),
        onGround(tail - side * kShaftHalfWidth),
        onGround(tail + side * kShaftHalfWidth)};
    lines.SetPoints(arrow);
    shader.SetMat4("uMVP", viewProj);
    shader.SetVec4("uColor", color);
    lines.Draw();
  }
  DrawGhostFigure(shader, cube, sphere, body, viewProj, ghost, color);
}

void DrawUnitDepth(const Shader& shader, const CubeMesh& cube, const SphereMesh& sphere,
                   const FigureMesh& body, const glm::mat4& lightSpaceMatrix, const Unit& unit) {
  const Figure figure = BuildFigure(unit);
  shader.SetMat4("uLightMVP", lightSpaceMatrix);
  body.Draw(shader, figure.world);
  for (const FigurePart& part : figure.attachments) {
    shader.SetMat4("uLightMVP", lightSpaceMatrix * part.model);
    if (part.primitive == FigurePrimitive::Rounded) {
      sphere.Draw();
    } else {
      cube.Draw();
    }
  }
}

// Flat ring (annulus) in the XZ plane, unit-sized and centred on the origin.
std::vector<glm::vec3> BuildRingPoints() {
  constexpr int kSegments = 32;
  constexpr float kOuter = 0.5f;
  constexpr float kInner = 0.35f;
  constexpr float kTwoPi = 6.28318530717958647692f;
  std::vector<glm::vec3> pts;
  pts.reserve(kSegments * 6);
  for (int i = 0; i < kSegments; ++i) {
    const float a0 = kTwoPi * static_cast<float>(i) / kSegments;
    const float a1 = kTwoPi * static_cast<float>(i + 1) / kSegments;
    const glm::vec3 o0(kOuter * std::cos(a0), 0.0f, kOuter * std::sin(a0));
    const glm::vec3 o1(kOuter * std::cos(a1), 0.0f, kOuter * std::sin(a1));
    const glm::vec3 i0(kInner * std::cos(a0), 0.0f, kInner * std::sin(a0));
    const glm::vec3 i1(kInner * std::cos(a1), 0.0f, kInner * std::sin(a1));
    // Counter-clockwise seen from above (+Y).
    pts.insert(pts.end(), {o0, o1, i0, i0, o1, i1});
  }
  return pts;
}

// `normal` is the unit surface normal the ring lies flat against (a ring on a
// ramp or hillside tilts with it instead of poking into the slope).
void DrawHighlight(const Shader& shader, const TriangleMesh& ring, const glm::mat4& viewProj,
                   const glm::vec3& position, const glm::vec4& color,
                   const glm::vec3& normal = glm::vec3(0.0f, 1.0f, 0.0f)) {
  glm::mat4 model = glm::translate(glm::mat4(1.0f), position + normal * 0.02f);
  const glm::vec3 axis = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), normal);
  if (glm::length(axis) > 1e-5f) {
    model = glm::rotate(model, std::acos(std::clamp(normal.y, -1.0f, 1.0f)), glm::normalize(axis));
  }
  shader.SetMat4("uMVP", viewProj * model);
  shader.SetVec4("uColor", color);
  ring.Draw();
}

// 3x5 digit glyphs, one row per entry, MSB = leftmost column.
constexpr unsigned char kDigitGlyphs[10][5] = {
    {7, 5, 5, 5, 7}, {2, 6, 2, 2, 7}, {7, 1, 7, 4, 7}, {7, 1, 7, 1, 7}, {5, 5, 7, 1, 1},
    {7, 4, 7, 1, 7}, {7, 4, 7, 5, 7}, {7, 1, 1, 1, 1}, {7, 5, 7, 5, 7}, {7, 5, 7, 1, 7}};

// Snaps a ground-plane direction to the nearest world axis.
glm::vec3 SnapToAxis(const glm::vec3& v) {
  if (std::abs(v.x) >= std::abs(v.z)) return glm::vec3(v.x < 0.0f ? -1.0f : 1.0f, 0.0f, 0.0f);
  return glm::vec3(0.0f, 0.0f, v.z < 0.0f ? -1.0f : 1.0f);
}

// The thick-rim ring with the number `n` (1-99) drawn inside it as flat
// yellow digits. Digits are built from axis-aligned cells and oriented to
// read upright for `view`'s camera (snapped to the nearest world axis).
void DrawNumberedHighlight(const Shader& shader, const TriangleMesh& ring, const CubeMesh& cube,
                           const glm::mat4& viewProj, const glm::mat4& view,
                           const glm::vec3& position, const glm::vec4& color, int n,
                           const glm::vec3& normal) {
  DrawHighlight(shader, ring, viewProj, position, color, normal);
  n = std::clamp(n, 0, 99);
  const int digitCount = n >= 10 ? 2 : 1;
  const float cell = 0.07f;  // Two digits (7 cells wide) still fit inside the rim.
  const float textWidth = (digitCount * 3 + (digitCount - 1)) * cell;
  const glm::vec3 right = SnapToAxis(glm::vec3(view[0][0], 0.0f, view[2][0]));
  const glm::vec3 up = SnapToAxis(glm::vec3(-view[0][2], 0.0f, -view[2][2]));
  for (int d = 0; d < digitCount; ++d) {
    const int digit = digitCount == 2 ? (d == 0 ? n / 10 : n % 10) : n;
    for (int row = 0; row < 5; ++row) {
      for (int col = 0; col < 3; ++col) {
        if (!(kDigitGlyphs[digit][row] & (4 >> col))) continue;
        const float u0 = -textWidth / 2 + (d * 4 + col) * cell;
        const float v0 = 2.5f * cell - (row + 1) * cell;
        const glm::vec3 a = position + right * u0 + up * v0;
        const glm::vec3 b = position + right * (u0 + cell) + up * (v0 + cell);
        const glm::vec3 lo = glm::min(a, b);
        const glm::vec3 hi = glm::max(a, b);
        // Lift each cell onto the ring's plane so digits don't sink into slopes.
        const glm::vec3 mid = 0.5f * (lo + hi) - position;
        const float planeY = position.y - (normal.x * mid.x + normal.z * mid.z) / normal.y;
        DrawBox(shader, cube, viewProj, glm::vec3(lo.x, planeY + 0.01f, lo.z),
                glm::vec3(hi.x - lo.x, 0.04f, hi.z - lo.z), color);
      }
    }
  }
}

// Tessellate flat pads and gentle grades coarsely, retaining the full grid
// at cliffs. The maximum geometric error is 1 cm (below the pavement lift).
// Terrain, pavement and FOV overlays all use the same tile decomposition.
constexpr int kTerrainTileCells = 8;
bool MergeableTerrainTile(const tactics::HeightField& hf, int x0, int z0, int x1, int z1) {
  const float a = hf.At(x0, z0), b = hf.At(x1, z0), c = hf.At(x0, z1), d = hf.At(x1, z1);
  for (int z = z0; z <= z1; ++z) {
    for (int x = x0; x <= x1; ++x) {
      const float u = static_cast<float>(x - x0) / (x1 - x0);
      const float v = static_cast<float>(z - z0) / (z1 - z0);
      const float height = u >= v ? a + (b - a) * u + (d - b) * v
                                 : a + (d - c) * u + (c - a) * v;
      if (std::fabs(hf.At(x, z) - height) > 0.01f) return false;
    }
  }
  return true;
}

template <typename Emit>
void TerrainPatches(const tactics::HeightField& hf, int x0, int z0, int x1, int z1, Emit emit) {
  if ((x1 - x0 == 1 && z1 - z0 == 1) || MergeableTerrainTile(hf, x0, z0, x1, z1)) {
    emit(x0, z0, x1, z1);
    return;
  }
  if (x1 - x0 >= z1 - z0) {
    const int mid = (x0 + x1) / 2;
    TerrainPatches(hf, x0, z0, mid, z1, emit);
    TerrainPatches(hf, mid, z0, x1, z1, emit);
  } else {
    const int mid = (z0 + z1) / 2;
    TerrainPatches(hf, x0, z0, x1, mid, emit);
    TerrainPatches(hf, x0, mid, x1, z1, emit);
  }
}

// A flat-topped convex prism from `bottom` up to `top`, like a building:
// the top face and one vertical quad per edge, normals outward.
void AppendPrism(const std::vector<glm::vec2>& polygon, float bottom, float top, bool topFace,
                 LitVertices* vertices, std::vector<GLuint>* indices) {
  if (polygon.size() < 3) return;
  glm::vec2 center(0.0f);
  for (glm::vec2 p : polygon) center += p;
  center /= static_cast<float>(polygon.size());
  if (topFace) {
    const glm::vec3 a(polygon[0].x, top, polygon[0].y);
    for (size_t i = 1; i + 1 < polygon.size(); ++i) {
      AppendTriangle(a, {polygon[i].x, top, polygon[i].y},
                     {polygon[i + 1].x, top, polygon[i + 1].y}, {0.0f, 1.0f, 0.0f}, vertices,
                     indices);
    }
  }
  if (top - bottom < 1e-4f) return;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
    if (glm::distance(a, b) < 1e-4f) continue;
    glm::vec2 n(-(b - a).y, (b - a).x);
    if (glm::dot(n, center - a) > 0.0f) n = -n;  // Outward.
    const glm::vec3 normal(glm::normalize(glm::vec3(n.x, 0.0f, n.y)));
    const glm::vec3 a0(a.x, bottom, a.y), a1(a.x, top, a.y), b0(b.x, bottom, b.y), b1(b.x, top, b.y);
    AppendTriangle(a0, b0, b1, normal, vertices, indices);
    AppendTriangle(a0, b1, a1, normal, vertices, indices);
  }
}

// Urban levels are deliberately geometric, like the buildings: each tier is
// a convex polygon prism (the map square split by every step line, minus
// the ramp corridors), flat on top and sheer on its sides down to the base
// plane. Where a lower tier meets a higher one, the higher prism's exposed
// side is the cliff; the rest of that side is hidden inside the lower
// prism. The sampled heightfield stays the movement model and never shows.
void BuildUrbanTierMeshes(const tactics::HeightField& hf,
                          const std::vector<tactics::TerrainWall>& walls,
                          const std::vector<std::vector<glm::vec2>>& cutouts,
                          const std::vector<tactics::TerrainTunnel>& tunnels,
                          LitTriangleMesh* base, LitTriangleMesh* raised) {
  LitVertices baseVertices, raisedVertices;
  std::vector<GLuint> baseIndices, raisedIndices;
  const float minX = hf.minX, minZ = hf.minZ;
  const float maxX = hf.minX + (hf.nx - 1) * hf.step;
  const float maxZ = hf.minZ + (hf.nz - 1) * hf.step;
  const std::vector<glm::vec2> square = {{minX, minZ}, {maxX, minZ}, {maxX, maxZ}, {minX, maxZ}};

  // The base plane and its skirt, as the flat city's ground slab.
  constexpr float kSkirt = 0.5f;
  AppendPrism(square, -kSkirt, 0.0f, /*topFace=*/true, &baseVertices, &baseIndices);

  // Tier polygons: the map square split by each step line, minus the ramp
  // corridors (shared with the tests, so what they check is what is drawn).
  //
  // Cutting a corridor or bore out of a tier splits it along the cut's
  // (infinite) edge lines, so pieces of one level butt against each other.
  // A side wall buried against a neighbour at least as tall is left out:
  // drawn, it shares its top edge with the neighbour's top face, and the
  // slope-scaled depth bias (see the terrain pass) pushes that grazing top
  // back further than the wall, which then shows through as a dashed line.
  // A tunnel's side walls (the tier faces along its bore) sit under the
  // roof's long edges the same way, so they stop just short of the top; the
  // roof slab, wider and thicker than that gap, closes the bore above them.
  constexpr float kBoreWallDrop = 0.2f;
  // Bore edges running along each tunnel (its long sides).
  std::vector<std::pair<glm::vec2, glm::vec2>> boreSides;
  for (const tactics::TerrainTunnel& tunnel : tunnels) {
    const glm::vec2 along(tunnel.exit.x - tunnel.entrance.x, tunnel.exit.z - tunnel.entrance.z);
    if (glm::length(along) < 1e-4f) continue;
    for (size_t i = 0; i < tunnel.bore.size(); ++i) {
      const glm::vec2 a = tunnel.bore[i], b = tunnel.bore[(i + 1) % tunnel.bore.size()];
      if (glm::distance(a, b) < 1e-4f) continue;
      const glm::vec2 e = glm::normalize(b - a), d = glm::normalize(along);
      if (std::fabs(e.x * d.y - e.y * d.x) < 0.1f) boreSides.emplace_back(a, b);
    }
  }
  const std::vector<tactics::TerrainTier> tiers = tactics::TerrainTiers(walls, cutouts, square);
  for (size_t t = 0; t < tiers.size(); ++t) {
    const tactics::TerrainTier& tier = tiers[t];
    if (tier.height < 0.01f) continue;  // The base plane already shows here.
    const std::vector<glm::vec2>& polygon = tier.polygon;
    AppendPrism(polygon, tier.height, tier.height, /*topFace=*/true, &raisedVertices,
                &raisedIndices);
    glm::vec2 center(0.0f);
    for (glm::vec2 p : polygon) center += p;
    center /= static_cast<float>(polygon.size());
    for (size_t i = 0; i < polygon.size(); ++i) {
      const glm::vec2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
      const float length = glm::distance(a, b);
      if (length < 1e-4f) continue;
      const glm::vec2 dir = (b - a) / length;
      // Stretches of this edge (as params along it) covered by a neighbour,
      // and those running along a tunnel bore.
      constexpr float kOnLine = 2e-3f;
      std::vector<std::pair<float, float>> covered, bored;
      const auto overlap = [&](glm::vec2 c, glm::vec2 e, std::vector<std::pair<float, float>>* out) {
        c -= a;
        e -= a;
        if (std::fabs(dir.x * c.y - dir.y * c.x) > kOnLine ||
            std::fabs(dir.x * e.y - dir.y * e.x) > kOnLine) {
          return;
        }
        const float t0 = std::max(0.0f, std::min(glm::dot(c, dir), glm::dot(e, dir)));
        const float t1 = std::min(length, std::max(glm::dot(c, dir), glm::dot(e, dir)));
        if (t1 - t0 > kOnLine) out->emplace_back(t0, t1);
      };
      for (const auto& [c, e] : boreSides) overlap(c, e, &bored);
      for (size_t o = 0; o < tiers.size(); ++o) {
        if (o == t || tiers[o].height < tier.height - 1e-3f) continue;
        const std::vector<glm::vec2>& other = tiers[o].polygon;
        for (size_t k = 0; k < other.size(); ++k) {
          overlap(other[k], other[(k + 1) % other.size()], &covered);
        }
      }
      // Cut the edge at every interval end; each stretch between two cuts is
      // then wholly covered, wholly along a bore, or a plain cliff face.
      std::vector<float> cuts = {0.0f, length};
      for (const auto* list : {&covered, &bored}) {
        for (const auto& [t0, t1] : *list) {
          cuts.push_back(t0);
          cuts.push_back(t1);
        }
      }
      std::sort(cuts.begin(), cuts.end());
      const auto within = [](const std::vector<std::pair<float, float>>& list, float t) {
        for (const auto& [t0, t1] : list) {
          if (t > t0 && t < t1) return true;
        }
        return false;
      };
      glm::vec2 n(-dir.y, dir.x);
      if (glm::dot(n, center - a) > 0.0f) n = -n;  // Outward.
      const glm::vec3 normal(n.x, 0.0f, n.y);
      for (size_t k = 0; k + 1 < cuts.size(); ++k) {
        const float t0 = cuts[k], t1 = cuts[k + 1];
        if (t1 - t0 < kOnLine) continue;
        const float mid = 0.5f * (t0 + t1);
        if (within(covered, mid)) continue;
        const float top = tier.height - (within(bored, mid) ? kBoreWallDrop : 0.0f);
        // The edge's own corners where a stretch ends on one, so the wall
        // stays watertight against its neighbours there.
        const glm::vec2 p = t0 <= 0.0f ? a : a + dir * t0;
        const glm::vec2 q = t1 >= length ? b : a + dir * t1;
        const glm::vec3 a0(p.x, 0.0f, p.y), a1(p.x, top, p.y);
        const glm::vec3 b0(q.x, 0.0f, q.y), b1(q.x, top, q.y);
        AppendTriangle(a0, b0, b1, normal, &raisedVertices, &raisedIndices);
        AppendTriangle(a0, b1, a1, normal, &raisedVertices, &raisedIndices);
      }
    }
  }
  // Tunnel roofs are a separate mesh (BuildTunnelRoofMesh): the camera
  // see-through pass needs to leave a crossed roof out of the opaque pass.
  base->SetChunkedMesh(baseVertices, baseIndices, kCullGridCells);
  raised->SetChunkedMesh(raisedVertices, raisedIndices, kCullGridCells);
}

// Triangulated terrain heightfield with central-difference normals, plus a
// border skirt dropping below the lowest sample so the map edge reads as a
// solid block instead of a paper-thin sheet. A city with levels is drawn
// geometrically instead (BuildUrbanTierMeshes); `raised` is then the
// concrete tiers and `base` the ground plane. Hills use the heightfield.
void BuildTerrainMesh(const tactics::HeightField& hf,
                      const std::vector<tactics::TerrainWall>& walls,
                      const std::vector<std::vector<glm::vec2>>& cutouts,
                      const std::vector<tactics::TerrainTunnel>& tunnels, LitTriangleMesh* base,
                      LitTriangleMesh* raised) {
  if (!walls.empty()) {
    BuildUrbanTierMeshes(hf, walls, cutouts, tunnels, base, raised);
    return;
  }
  const int nx = hf.nx, nz = hf.nz;
  std::vector<LitTriangleMesh::Vertex> vertices;
  std::vector<GLuint> indices;
  vertices.reserve(static_cast<size_t>(nx) * nz);
  float skirtBottom = 0.0f;
  for (int iz = 0; iz < nz; ++iz) {
    for (int ix = 0; ix < nx; ++ix) {
      const float x = hf.minX + ix * hf.step;
      const float z = hf.minZ + iz * hf.step;
      const float y = hf.At(ix, iz);
      skirtBottom = std::min(skirtBottom, y);
      const float dx = (hf.At(ix + 1, iz) - hf.At(ix - 1, iz)) / (2.0f * hf.step);
      const float dz = (hf.At(ix, iz + 1) - hf.At(ix, iz - 1)) / (2.0f * hf.step);
      vertices.push_back({glm::vec3(x, y, z), glm::normalize(glm::vec3(-dx, 1.0f, -dz))});
    }
  }
  indices.reserve(static_cast<size_t>(nx - 1) * (nz - 1) * 6);
  const auto quad = [&](int x0, int z0, int x1, int z1) {
    const GLuint a = static_cast<GLuint>(z0 * nx + x0), b = z0 * nx + x1;
    const GLuint c = z1 * nx + x0, d = z1 * nx + x1;
    indices.insert(indices.end(), {a, b, d, a, d, c});
  };
  for (int z = 0; z + 1 < nz; z += kTerrainTileCells) {
    for (int x = 0; x + 1 < nx; x += kTerrainTileCells) {
      const int x1 = std::min(x + kTerrainTileCells, nx - 1);
      const int z1 = std::min(z + kTerrainTileCells, nz - 1);
      TerrainPatches(hf, x, z, x1, z1, quad);
    }
  }
  skirtBottom -= 0.5f;
  // Skirt: one quad per border edge, with an outward horizontal normal.
  auto skirtQuad = [&](int ix0, int iz0, int ix1, int iz1, const glm::vec3& normal) {
    const GLuint start = static_cast<GLuint>(vertices.size());
    const glm::vec3 a = vertices[iz0 * nx + ix0].pos;
    const glm::vec3 b = vertices[iz1 * nx + ix1].pos;
    vertices.push_back({a, normal});
    vertices.push_back({b, normal});
    vertices.push_back({glm::vec3(b.x, skirtBottom, b.z), normal});
    vertices.push_back({glm::vec3(a.x, skirtBottom, a.z), normal});
    indices.insert(indices.end(), {start, start + 1, start + 2, start, start + 2, start + 3});
  };
  for (int ix = 0; ix + 1 < nx; ++ix) {
    skirtQuad(ix, 0, ix + 1, 0, glm::vec3(0.0f, 0.0f, -1.0f));
    skirtQuad(ix, nz - 1, ix + 1, nz - 1, glm::vec3(0.0f, 0.0f, 1.0f));
  }
  for (int iz = 0; iz + 1 < nz; ++iz) {
    skirtQuad(0, iz, 0, iz + 1, glm::vec3(-1.0f, 0.0f, 0.0f));
    skirtQuad(nx - 1, iz, nx - 1, iz + 1, glm::vec3(1.0f, 0.0f, 0.0f));
  }
  base->SetChunkedMesh(vertices, indices, kCullGridCells);
  raised->SetMesh({}, {});
}

// Debug overlay of the navmesh's walkable-cell boundaries: each cell's
// rectangle drawn as line segments lifted a hair above its walkable surface
// -- terrain-following for ground cells (edges subdivided so they hug the
// slope), flat at the obstacle top for climb-top cells.
void DrawNavMeshDebug(const Shader& shader, LineMesh& lines, const glm::mat4& viewProj,
                      const tactics::NavMesh& navmesh, const tactics::HeightField& terrain) {
  // Lines can't use polygon offset in GLES, so they need a real lift above
  // the drawn terrain. The drawn mesh triangulates each heightfield cell,
  // which on a steep diagonal slope can bow above the bilinear HeightAt
  // sampled here, so the lift must clear that bow (plus depth precision at
  // distance), not just a z-fighting epsilon.
  constexpr float kLift = 0.2f;
  constexpr float kEdgeStep = 0.75f;  // Terrain-sampling interval along an edge.
  std::vector<glm::vec3> groundSegs;
  for (const tactics::NavCell& cell : navmesh.Cells()) {
    const glm::vec2 corners[4] = {{cell.xMin, cell.zMin},
                                  {cell.xMax, cell.zMin},
                                  {cell.xMax, cell.zMax},
                                  {cell.xMin, cell.zMax}};
    for (int e = 0; e < 4; ++e) {
      const glm::vec2 a = corners[e];
      const glm::vec2 b = corners[(e + 1) % 4];
      const int pieces =
          terrain.Empty()
              ? 1
              : std::max(1, static_cast<int>(std::ceil(glm::distance(a, b) / kEdgeStep)));
      for (int k = 0; k < pieces; ++k) {
        const glm::vec2 p = a + (b - a) * (static_cast<float>(k) / pieces);
        const glm::vec2 q = a + (b - a) * (static_cast<float>(k + 1) / pieces);
        groundSegs.emplace_back(p.x, terrain.HeightAt(p.x, p.y) + kLift, p.y);
        groundSegs.emplace_back(q.x, terrain.HeightAt(q.x, q.y) + kLift, q.y);
      }
    }
  }
  shader.SetMat4("uMVP", viewProj);
  shader.SetVec4("uColor", glm::vec4(0.25f, 0.9f, 0.95f, 1.0f));
  lines.SetPoints(groundSegs);
  lines.DrawSegments();
  std::vector<glm::vec3> surfaceSegs;
  for (const tactics::WalkSurface& surface : navmesh.WalkSurfaces()) {
    for (size_t i = 0; i < surface.vertices.size(); ++i) {
      surfaceSegs.push_back(surface.vertices[i] + glm::vec3(0, 0.03f, 0));
      surfaceSegs.push_back(surface.vertices[(i + 1) % surface.vertices.size()] +
                            glm::vec3(0, 0.03f, 0));
    }
  }
  if (!surfaceSegs.empty()) {
    shader.SetVec4("uColor", glm::vec4(0.95f, 0.25f, 0.9f, 1.0f));
    lines.SetPoints(surfaceSegs);
    lines.DrawSegments();
  }
}

// A [begin, end) stretch of ground along one sight ray, as horizontal
// distances from the eye.
struct GroundSpan {
  float begin = 0.0f;
  float end = 0.0f;
};

// Horizontal distances at which a ray from `eye` along the XZ direction
// `dir` enters and exits `box`'s footprint. False if the footprint is missed
// entirely (or lies fully behind the eye).
bool FootprintSpan(const glm::vec3& eye, const glm::vec2& dir, const AABB& box, float* outEnter,
                   float* outExit) {
  float enter = 0.0f;
  float exit = std::numeric_limits<float>::max();
  const float origin[2] = {eye.x, eye.z};
  const float d[2] = {dir.x, dir.y};
  const float boxMin[2] = {box.min.x, box.min.z};
  const float boxMax[2] = {box.max.x, box.max.z};
  for (int axis = 0; axis < 2; ++axis) {
    if (std::abs(d[axis]) < 1e-8f) {
      if (origin[axis] < boxMin[axis] || origin[axis] > boxMax[axis]) return false;
      continue;
    }
    float t0 = (boxMin[axis] - origin[axis]) / d[axis];
    float t1 = (boxMax[axis] - origin[axis]) / d[axis];
    if (t0 > t1) std::swap(t0, t1);
    enter = std::max(enter, t0);
    exit = std::min(exit, t1);
  }
  if (exit < enter) return false;
  *outEnter = enter;
  *outExit = exit;
  return true;
}

bool FootprintSpan(const glm::vec3& eye, const glm::vec2& dir,
                   const std::vector<glm::vec2>& polygon, float* outEnter, float* outExit) {
  // With no edges to clip against the ray would "cross" from 0 to infinity
  // and shadow everything.
  if (polygon.size() < 3) return false;
  float enter = 0.0f;
  float exit = std::numeric_limits<float>::max();
  const float orientation = tactics::PolygonSignedArea(polygon) >= 0.0f ? 1.0f : -1.0f;
  for (size_t i = 0; i < polygon.size(); ++i) {
    const glm::vec2 a = polygon[i];
    const glm::vec2 edge = polygon[(i + 1) % polygon.size()] - a;
    const glm::vec2 rel(eye.x - a.x, eye.z - a.y);
    const float value = orientation * (edge.x * rel.y - edge.y * rel.x);
    const float rate = orientation * (edge.x * dir.y - edge.y * dir.x);
    if (std::fabs(rate) < 1e-8f) {
      if (value < 0.0f) return false;
      continue;
    }
    const float t = -value / rate;
    if (rate > 0.0f) enter = std::max(enter, t);
    else exit = std::min(exit, t);
    if (exit < enter) return false;
  }
  *outEnter = enter;
  *outExit = exit;
  return true;
}

// An obstacle or deck prepared once per cone for the per-ray tests: its
// footprint and the bearings (world yaw, centre +- halfWidth) it spans as seen from the eye,
// so rays that cannot touch it skip it.
struct SightOccluder {
  std::vector<glm::vec2> polygon;
  AABB bounds;
  float bearing = 0.0f;
  float halfWidth = 0.0f;
};

SightOccluder MakeSightOccluder(const glm::vec3& eye, std::vector<glm::vec2> polygon,
                                const AABB& bounds) {
  constexpr float kPi = 3.14159265358979323846f;
  // Slack for float error: over-testing a ray is harmless, skipping is not.
  constexpr float kSlack = 0.01f;
  SightOccluder occluder{std::move(polygon), bounds};
  float first = 0.0f;
  float lo = 0.0f;
  float hi = 0.0f;
  for (size_t i = 0; i < occluder.polygon.size(); ++i) {
    const glm::vec2& p = occluder.polygon[i];
    const float angle = std::atan2(p.y - eye.z, p.x - eye.x);
    if (i == 0) first = angle;
    const float delta = std::remainder(angle - first, 2.0f * kPi);
    lo = std::min(lo, delta);
    hi = std::max(hi, delta);
  }
  occluder.bearing = first + 0.5f * (lo + hi);
  // Half a turn or more means the eye may be inside (or on) the footprint.
  occluder.halfWidth = hi - lo >= kPi - kSlack ? 2.0f * kPi : 0.5f * (hi - lo) + kSlack;
  return occluder;
}

// For each ray (offsets from `yaw`, sorted), the indices in ascending order of
// the occluders it may hit. Walking each occluder's own bearing range avoids
// testing every ray against every occluder, which on urban maps is millions of
// tests per cone.
std::vector<std::vector<int>> OccludersPerRay(const std::vector<const SightOccluder*>& occluders,
                                              const std::vector<float>& offsets, float yaw) {
  constexpr float kTwoPi = 6.28318530717958647692f;
  std::vector<std::vector<int>> perRay(offsets.size());
  for (int i = 0; i < static_cast<int>(occluders.size()); ++i) {
    const float centre = std::remainder(occluders[i]->bearing - yaw, kTwoPi);
    const float halfWidth = occluders[i]->halfWidth;
    if (halfWidth >= 0.5f * kTwoPi) {
      for (auto& ray : perRay) ray.push_back(i);
      continue;
    }
    // The range may wrap past +-180 degrees.
    for (const float turn : {-kTwoPi, 0.0f, kTwoPi}) {
      const auto begin =
          std::lower_bound(offsets.begin(), offsets.end(), centre + turn - halfWidth);
      const auto end = std::upper_bound(begin, offsets.end(), centre + turn + halfWidth);
      for (auto it = begin; it != end; ++it) perRay[it - offsets.begin()].push_back(i);
    }
  }
  return perRay;
}

// `range` clipped to where the ray leaves the playable map footprint (the
// square, and the round map's circle when `radius` > 0), so the FOV cone
// stops at the boundary. Zero if the eye stands outside the map and the ray
// never enters it.
float ClipToMap(const glm::vec3& eye, const glm::vec2& dir, float range, float half,
                float radius) {
  AABB map;
  map.min = glm::vec3(-half, 0.0f, -half);
  map.max = glm::vec3(half, 0.0f, half);
  float enter = 0.0f;
  float exit = 0.0f;
  if (!FootprintSpan(eye, dir, map, &enter, &exit)) return 0.0f;
  float clipped = std::min(range, exit);
  if (radius > 0.0f) {
    // Exit of the ray eye.xz + t*dir from the circle |p| = radius.
    const glm::vec2 o(eye.x, eye.z);
    const float b = glm::dot(o, dir);
    const float disc = b * b - (glm::dot(o, o) - radius * radius);
    if (disc <= 0.0f) return 0.0f;
    const float circleExit = -b + std::sqrt(disc);
    if (circleExit <= 0.0f) return 0.0f;
    clipped = std::min(clipped, circleExit);
  }
  return clipped;
}

// The stretch of ground along one sight ray that the eye cannot see, i.e.
// where a target could hide crouched at ground level. The sightline from the
// eye down to the ground point at distance t drops linearly from eye.y to 0,
// so the box hides the ground from its near face until the sightline over
// its top far edge lands: t = exit * eye.y / (eye.y - top). A box whose top
// reaches eye level hides everything behind it.
bool GroundShadow(const glm::vec3& eye, const glm::vec2& dir, const SightOccluder& occluder,
                  float range, GroundSpan* outShadow) {
  float enter = 0.0f;
  float exit = 0.0f;
  if (!FootprintSpan(eye, dir, occluder.polygon, &enter, &exit)) return false;
  const AABB& box = occluder.bounds;
  if (box.min.y >= eye.y) return false;  // Sightlines only descend; a box above the eye never blocks.
  // A raised box bottom lets sightlines pass underneath: the shadow only
  // starts once the sightline through the bottom near edge lands.
  const float begin = enter / (1.0f - box.min.y / eye.y);
  const float end =
      box.max.y >= eye.y ? range : std::min(range, exit * eye.y / (eye.y - box.max.y));
  if (begin >= end || begin >= range) return false;
  *outShadow = GroundSpan{begin, end};
  return true;
}

// A walk surface as a thin occluder: its XZ footprint plus the slab beneath
// the top plane. Thickness matches the gameplay LOS check (LineOfSightClear).
struct DeckOccluder {
  const tactics::WalkSurface* surface = nullptr;
  SightOccluder footprint;
  // The eye is above the deck's plane, so its top face is the one in view.
  bool topFacesEye = false;
};

// The ground shadow a deck casts along one sight ray and, when the eye looks
// down on it, the stretch of its top face the ray lands on. A sightline to
// ground distance T is blocked if it crosses the slab somewhere in the
// footprint span; the blocking distance T = s * eye.y / (eye.y - h) is
// monotonic in s, so the extremes sit at the span ends. Slab faces at or
// above eye level are never reached by (descending) ground sightlines.
void DeckSpans(const glm::vec3& eye, const glm::vec2& dir, const DeckOccluder& deck,
               float range, std::vector<GroundSpan>* shadows, GroundSpan* outTop,
               bool* hasTop) {
  *hasTop = false;
  float enter = 0.0f;
  float exit = 0.0f;
  if (!FootprintSpan(eye, dir, deck.footprint.polygon, &enter, &exit)) return;
  if (enter >= range) return;
  if (deck.topFacesEye) {
    *outTop = GroundSpan{enter, std::min(exit, range)};
    *hasTop = outTop->begin < outTop->end;
  }
  const auto landing = [&](float s, float h) {
    h = std::max(h, 0.0f);
    return h >= eye.y - 1e-4f ? std::numeric_limits<float>::infinity()
                              : s * eye.y / (eye.y - h);
  };
  float begin = std::numeric_limits<float>::infinity();
  float end = 0.0f;
  for (const float s : {enter, exit}) {
    const float top = tactics::SurfaceHeightAt(*deck.surface, eye.x + dir.x * s,
                                               eye.z + dir.y * s);
    begin = std::min(begin, landing(s, top - kDeckThickness));
    end = std::max(end, landing(s, top));
  }
  end = std::min(end, range);
  if (begin < end) shadows->push_back(GroundSpan{begin, end});
}

// The visible stretches of ground along one sight ray within [0, range]:
// the complement of the union of every obstacle's and deck's ground shadow.
// Decks also report, via `deckTops`, the visible stretch of their top face.
struct DeckTop {
  int deck = 0;
  GroundSpan span;
};
std::vector<GroundSpan> VisibleGroundSpans(const glm::vec3& eye, const glm::vec2& dir,
                                           const std::vector<SightOccluder>& occluders,
                                           const std::vector<int>& rayOccluders,
                                           const std::vector<DeckOccluder>& decks,
                                           const std::vector<int>& rayDecks, float range,
                                           std::vector<DeckTop>* deckTops) {
  std::vector<GroundSpan> shadows;
  for (const int i : rayOccluders) {
    GroundSpan shadow;
    if (GroundShadow(eye, dir, occluders[i], range, &shadow)) shadows.push_back(shadow);
  }
  for (const int i : rayDecks) {
    GroundSpan top;
    bool hasTop = false;
    DeckSpans(eye, dir, decks[i], range, &shadows, &top, &hasTop);
    if (hasTop) deckTops->push_back(DeckTop{i, top});
  }
  std::sort(shadows.begin(), shadows.end(),
            [](const GroundSpan& a, const GroundSpan& b) { return a.begin < b.begin; });

  std::vector<GroundSpan> visible;
  float cursor = 0.0f;
  for (const auto& shadow : shadows) {
    if (shadow.begin > cursor) visible.push_back(GroundSpan{cursor, shadow.begin});
    cursor = std::max(cursor, shadow.end);
    if (cursor >= range) break;
  }
  if (cursor < range) visible.push_back(GroundSpan{cursor, range});
  return visible;
}

// Clip the rendered terrain tiles to an overlay footprint, retaining
// their interpolated heights. Sampling only the footprint's vertices (even
// with radial subdivisions) cuts across ridges, and bilinear HeightAt does
// not match the rendered surface within a non-planar heightfield cell.
void AppendTerrainOverlay(const tactics::HeightField& terrain,
                          const std::array<glm::vec3, 3>& footprint,
                          std::vector<glm::vec3>* points, float lift) {
  const auto crossXZ = [](const glm::vec3& a, const glm::vec3& b) {
    return a.x * b.z - a.z * b.x;
  };
  const float area = crossXZ(footprint[1] - footprint[0], footprint[2] - footprint[0]);
  if (std::abs(area) < 1e-8f) return;  // The cone's tip can make a degenerate triangle.
  const float winding = area > 0.0f ? 1.0f : -1.0f;
  const glm::vec3 lo = glm::min(footprint[0], glm::min(footprint[1], footprint[2]));
  const glm::vec3 hi = glm::max(footprint[0], glm::max(footprint[1], footprint[2]));
  const auto cellIndex = [&](float value, float origin, int count) {
    return std::clamp(static_cast<int>(std::floor((value - origin) / terrain.step)),
                      0, count - 2);
  };
  const int z0 = cellIndex(lo.z, terrain.minZ, terrain.nz);
  const int z1 = cellIndex(hi.z, terrain.minZ, terrain.nz);
  const auto vertex = [&](int ix, int iz) {
    return glm::vec3(terrain.minX + ix * terrain.step, terrain.At(ix, iz) + lift,
                     terrain.minZ + iz * terrain.step);
  };
  const auto clipTriangle = [&](const std::array<glm::vec3, 3>& triangle) {
    // A triangle clipped by three half-planes has at most six vertices.
    std::array<glm::vec3, 6> poly{}, clipped{};
    std::copy(triangle.begin(), triangle.end(), poly.begin());
    int count = 3;
    for (int edge = 0; edge < 3 && count > 0; ++edge) {
      const glm::vec3& origin = footprint[edge];
      const glm::vec3 direction = footprint[(edge + 1) % 3] - origin;
      const auto side = [&](const glm::vec3& p) {
        return winding * crossXZ(direction, p - origin);
      };
      int clippedCount = 0;
      glm::vec3 prev = poly[count - 1];
      float prevSide = side(prev);
      for (int v = 0; v < count; ++v) {
        const glm::vec3 cur = poly[v];
        const float curSide = side(cur);
        if ((prevSide >= 0.0f) != (curSide >= 0.0f)) {
          clipped[clippedCount++] = glm::mix(prev, cur, prevSide / (prevSide - curSide));
        }
        if (curSide >= 0.0f) clipped[clippedCount++] = cur;
        prev = cur;
        prevSide = curSide;
      }
      poly.swap(clipped);
      count = clippedCount;
    }
    for (int v = 1; v + 1 < count; ++v) {
      points->insert(points->end(), {poly[0], poly[v], poly[v + 1]});
    }
  };
  const auto quad = [&](int x0, int z0, int x1, int z1) {
    const glm::vec3 a = vertex(x0, z0), b = vertex(x1, z0);
    const glm::vec3 c = vertex(x0, z1), d = vertex(x1, z1);
    clipTriangle({a, b, d});
    clipTriangle({a, d, c});
  };
  const int tile = kTerrainTileCells;
  for (int iz = (z0 / tile) * tile; iz <= z1; iz += tile) {
    const int endZ = std::min(iz + tile, terrain.nz - 1);
    // Restrict each tile row to the triangle's X interval. Cone slices can
    // have large bounding boxes while covering very little of each row.
    const float rowMinZ = terrain.minZ + iz * terrain.step;
    const float rowMaxZ = terrain.minZ + endZ * terrain.step;
    float minX = std::numeric_limits<float>::infinity();
    float maxX = -std::numeric_limits<float>::infinity();
    const auto includeX = [&](float x) {
      minX = std::min(minX, x);
      maxX = std::max(maxX, x);
    };
    for (int edge = 0; edge < 3; ++edge) {
      const glm::vec3& p = footprint[edge];
      const glm::vec3& q = footprint[(edge + 1) % 3];
      if (p.z >= rowMinZ && p.z <= rowMaxZ) includeX(p.x);
      if (p.z == q.z) continue;
      for (float z : {rowMinZ, rowMaxZ}) {
        if (z >= std::min(p.z, q.z) && z <= std::max(p.z, q.z)) {
          includeX(glm::mix(p.x, q.x, (z - p.z) / (q.z - p.z)));
        }
      }
    }
    if (minX > maxX) continue;
    const int x0 = cellIndex(minX, terrain.minX, terrain.nx);
    const int x1 = cellIndex(maxX, terrain.minX, terrain.nx);
    for (int ix = (x0 / tile) * tile; ix <= x1; ix += tile) {
      const int endX = std::min(ix + tile, terrain.nx - 1);
      TerrainPatches(terrain, ix, iz, endX, endZ, quad);
    }
  }
}

// Builds a unit's ground-following FOV overlay spanning kShootHalfFovDegrees around
// FacingDirection(), capped at kFovConeVisualRange (bigger than the map
// diagonal) and clipped at the map boundary. Occlusion is 3D:
// the cone's tip is the unit's eye, so an obstacle below eye level only
// shadows the strip of ground it actually hides -- the overlay resumes where
// the sightline over its top edge lands, and only a target crouched at
// ground level right behind the obstacle stays hidden. Obstacles at or above
// eye level shadow everything behind them. Walk surfaces (decks/ramps) are
// thin slab occluders too, and the cone is laid on the top faces the viewer
// looks down on -- including the deck underfoot when the viewer stands on
// one, so the cone runs along the whole bridge chain and drops onto the
// ground beyond its edges. Top faces are not occluded by obstacles or by
// other decks (approximation).
std::vector<glm::vec3> BuildFovCone(const Unit& unit,
                                    const std::vector<tactics::Obstacle>& obstacles,
                                    const std::vector<AABB>& sidewalks, float mapHalfExtent,
                                    float mapRadius, const tactics::HeightField& terrain,
                                    const std::vector<tactics::RoadSurface>& polygonSidewalks,
                                    const std::vector<tactics::WalkSurface>& walkSurfaces) {
  constexpr int kArcSegments = 24;
  constexpr float kGroundOffset = 0.015f;
  // Angular nudge to either side of an obstacle corner: one ray lands on the
  // occluding face right at the corner, the other shoots past it.
  constexpr float kCornerEpsilon = 1e-3f;
  const float halfFovRad = glm::radians(tactics::constants::kShootHalfFovDegrees);
  const float range = tactics::constants::kFovConeVisualRange;
  const glm::vec3 eye = unit.EyePosition();

  std::vector<DeckOccluder> decks;
  for (const tactics::WalkSurface& surface : walkSurfaces) {
    if (surface.vertices.size() < 3) continue;
    // Knee-high slabs (facade stoops and rear-door platforms, issue #152)
    // cast no meaningful eye-level shadow; keeping them out of the occluder
    // set keeps the per-ray cost at the deck/ramp/roof count, not the far
    // larger stoop count. Gameplay LOS stays exact in Raycast.
    float clearance = 0.0f;
    for (const glm::vec3& v : surface.vertices) {
      clearance = std::max(clearance, v.y - terrain.HeightAt(v.x, v.z));
    }
    if (clearance < 0.6f) continue;
    DeckOccluder deck;
    deck.surface = &surface;
    std::vector<glm::vec2> polygon;
    for (const glm::vec3& v : surface.vertices) polygon.emplace_back(v.x, v.z);
    deck.footprint = MakeSightOccluder(eye, std::move(polygon), AABB{});
    deck.topFacesEye = eye.y > tactics::SurfaceHeightAt(surface, eye.x, eye.z) + 1e-3f;
    decks.push_back(std::move(deck));
  }

  // Boundary ray angles as offsets from facingYaw in [-halfFov, +halfFov].
  // A uniform fan alone puts the occlusion edge on a chord between the two
  // samples straddling an obstacle corner, which reads as a skewed edge that
  // misses the corner; casting extra rays at each obstacle
  // corner (nudged to either side) pins the edge exactly onto the corner.
  std::vector<float> offsets;
  offsets.reserve(kArcSegments + 1 + (obstacles.size() + walkSurfaces.size()) * 12);
  for (int i = 0; i <= kArcSegments; ++i) {
    const float t = static_cast<float>(i) / static_cast<float>(kArcSegments);
    offsets.push_back(-halfFovRad + 2.0f * halfFovRad * t);
  }
  constexpr float kTwoPi = 6.28318530717958647692f;
  for (const auto& obstacle : obstacles) {
    for (const glm::vec2& p : tactics::ObstacleFootprint(obstacle)) {
      const float delta =
          std::remainder(std::atan2(p.y - eye.z, p.x - eye.x) - unit.VisualYaw(), kTwoPi);
      for (const float nudged : {delta - kCornerEpsilon, delta, delta + kCornerEpsilon}) {
        if (nudged >= -halfFovRad && nudged <= halfFovRad) offsets.push_back(nudged);
      }
    }
  }
  for (const DeckOccluder& deck : decks) {
    for (const glm::vec2& p : deck.footprint.polygon) {
      const float delta =
          std::remainder(std::atan2(p.y - eye.z, p.x - eye.x) - unit.VisualYaw(), kTwoPi);
      for (const float nudged : {delta - kCornerEpsilon, delta, delta + kCornerEpsilon}) {
        if (nudged >= -halfFovRad && nudged <= halfFovRad) offsets.push_back(nudged);
      }
    }
  }
  std::sort(offsets.begin(), offsets.end());

  std::vector<SightOccluder> occluders;
  occluders.reserve(obstacles.size());
  for (const auto& obstacle : obstacles) {
    // Destroyed obstacles and ones wholly above the eye never cast a shadow.
    if (obstacle.dead || obstacle.bounds.min.y >= eye.y) continue;
    occluders.push_back(
        MakeSightOccluder(eye, tactics::ObstacleFootprint(obstacle), obstacle.bounds));
  }

  std::vector<const SightOccluder*> occluderRefs;
  for (const SightOccluder& occluder : occluders) occluderRefs.push_back(&occluder);
  std::vector<const SightOccluder*> deckRefs;
  for (const DeckOccluder& deck : decks) deckRefs.push_back(&deck.footprint);
  const auto rayOccluders = OccludersPerRay(occluderRefs, offsets, unit.VisualYaw());
  const auto rayDecks = OccludersPerRay(deckRefs, offsets, unit.VisualYaw());

  std::vector<glm::vec2> dirs;
  std::vector<std::vector<GroundSpan>> spansPerRay;
  std::vector<std::vector<DeckTop>> deckTopsPerRay;
  deckTopsPerRay.reserve(offsets.size());
  dirs.reserve(offsets.size());
  spansPerRay.reserve(offsets.size());
  for (size_t ray = 0; ray < offsets.size(); ++ray) {
    const float offset = offsets[ray];
    const float angle = unit.VisualYaw() + offset;
    const glm::vec2 dir(std::cos(angle), std::sin(angle));
    dirs.push_back(dir);
    const float clippedRange = ClipToMap(eye, dir, range, mapHalfExtent, mapRadius);
    deckTopsPerRay.emplace_back();
    spansPerRay.push_back(VisibleGroundSpans(eye, dir, occluders, rayOccluders[ray], decks,
                                             rayDecks[ray], clippedRange,
                                             &deckTopsPerRay.back()));
  }

  // Stitch adjacent rays into quads, one per matching visible span. Corner
  // rays keep the span structure identical across a slice except in the
  // epsilon-thin slivers at corners, where dropping unmatched spans is
  // invisible. Shadow boundaries of straight box edges are straight lines on
  // the ground, so the quads trace them exactly. Over terrain the footprint
  // is clipped to the rendered ground triangles and lifted slightly above
  // them; the occlusion spans are still computed against the flat ground plane.
  const auto groundPoint = [&](const glm::vec2& dir, float t) {
    const float x = eye.x + dir.x * t;
    const float z = eye.z + dir.y * t;
    float y = terrain.HeightAt(x, z);
    // Polygon sidewalks are NOT lifted per vertex here: a triangle straddling
    // the curb would slope across the 0.12 step and sink partly under the
    // sidewalk top (sawtooth gaps along the curb). They get their own clipped
    // copy at curb height below, like the slabs.
    return glm::vec3(x, y + kGroundOffset, z);
  };
  std::vector<glm::vec3> points;
  points.reserve(offsets.size() * 6);
  for (size_t i = 0; i + 1 < offsets.size(); ++i) {
    const auto& left = spansPerRay[i];
    const auto& right = spansPerRay[i + 1];
    const size_t pairCount = std::min(left.size(), right.size());
    for (size_t k = 0; k < pairCount; ++k) {
      const glm::vec3 l0 = groundPoint(dirs[i], left[k].begin);
      const glm::vec3 l1 = groundPoint(dirs[i], left[k].end);
      const glm::vec3 r0 = groundPoint(dirs[i + 1], right[k].begin);
      const glm::vec3 r1 = groundPoint(dirs[i + 1], right[k].end);
      if (terrain.Empty()) {
        points.insert(points.end(), {l0, r0, r1, l0, r1, l1});
      } else {
        AppendTerrainOverlay(terrain, {l0, r0, r1}, &points);
        AppendTerrainOverlay(terrain, {l0, r1, l1}, &points);
      }
    }
  }
  const size_t groundPointCount = points.size();
  // Deck/ramp tops in view: stitch matching decks across adjacent rays and
  // lay the quad on the (planar) top face.
  const auto deckPoint = [&](int deck, const glm::vec2& dir, float t) {
    const float x = eye.x + dir.x * t;
    const float z = eye.z + dir.y * t;
    return glm::vec3(x, tactics::SurfaceHeightAt(*decks[deck].surface, x, z) + kGroundOffset, z);
  };
  for (size_t i = 0; i + 1 < offsets.size(); ++i) {
    for (const DeckTop& left : deckTopsPerRay[i]) {
      for (const DeckTop& right : deckTopsPerRay[i + 1]) {
        if (right.deck != left.deck) continue;
        const glm::vec3 l0 = deckPoint(left.deck, dirs[i], left.span.begin);
        const glm::vec3 l1 = deckPoint(left.deck, dirs[i], left.span.end);
        const glm::vec3 r0 = deckPoint(left.deck, dirs[i + 1], right.span.begin);
        const glm::vec3 r1 = deckPoint(left.deck, dirs[i + 1], right.span.end);
        for (const glm::vec3& p : {l0, r0, r1, l0, r1, l1}) points.push_back(p);
      }
    }
  }
  // Every walkable surface gets its own copy of the cone at its own height:
  // the ground-level cone above is buried under raised sidewalk slabs, so
  // clip the cone to each slab's footprint and lay that piece on its top.
  for (const AABB& slab : sidewalks) {
    for (size_t i = 0; i + 2 < groundPointCount; i += 3) {
      std::vector<glm::vec2> poly = {{points[i].x, points[i].z},
                                     {points[i + 1].x, points[i + 1].z},
                                     {points[i + 2].x, points[i + 2].z}};
      // Sutherland-Hodgman against the four slab edges.
      for (int edge = 0; edge < 4 && !poly.empty(); ++edge) {
        const auto inside = [&](const glm::vec2& v) {
          switch (edge) {
            case 0: return v.x >= slab.min.x;
            case 1: return v.x <= slab.max.x;
            case 2: return v.y >= slab.min.z;
            default: return v.y <= slab.max.z;
          }
        };
        const auto cross = [&](const glm::vec2& a, const glm::vec2& b) {
          const float bound = edge == 0 ? slab.min.x : edge == 1 ? slab.max.x
                              : edge == 2 ? slab.min.z : slab.max.z;
          const float t = edge < 2 ? (bound - a.x) / (b.x - a.x) : (bound - a.y) / (b.y - a.y);
          return a + (b - a) * t;
        };
        std::vector<glm::vec2> out;
        for (size_t v = 0; v < poly.size(); ++v) {
          const glm::vec2& cur = poly[v];
          const glm::vec2& prev = poly[(v + poly.size() - 1) % poly.size()];
          if (inside(cur)) {
            if (!inside(prev)) out.push_back(cross(prev, cur));
            out.push_back(cur);
          } else if (inside(prev)) {
            out.push_back(cross(prev, cur));
          }
        }
        poly = std::move(out);
      }
      const float y = slab.max.y + kGroundOffset;
      for (size_t v = 1; v + 1 < poly.size(); ++v) {
        points.emplace_back(poly[0].x, y, poly[0].y);
        points.emplace_back(poly[v].x, y, poly[v].y);
        points.emplace_back(poly[v + 1].x, y, poly[v + 1].y);
      }
    }
  }
  // Polygon sidewalks (convex patches): clip each ground triangle to the
  // patch outline and lay the piece on the sidewalk top. Bounding-box reject
  // keeps the cost near the number of triangles actually touching a curb.
  for (const tactics::RoadSurface& sidewalk : polygonSidewalks) {
    const auto& sv = sidewalk.vertices;
    if (sv.size() < 3) continue;
    float minX = sv[0].x, maxX = sv[0].x, minZ = sv[0].z, maxZ = sv[0].z;
    float area = 0.0f;
    for (size_t i = 0; i < sv.size(); ++i) {
      const glm::vec3& a = sv[i];
      const glm::vec3& b = sv[(i + 1) % sv.size()];
      minX = std::min(minX, a.x); maxX = std::max(maxX, a.x);
      minZ = std::min(minZ, a.z); maxZ = std::max(maxZ, a.z);
      area += a.x * b.z - a.z * b.x;
    }
    const float sign = area >= 0.0f ? 1.0f : -1.0f;
    for (size_t i = 0; i + 2 < groundPointCount; i += 3) {
      const glm::vec3& p0 = points[i];
      const glm::vec3& p1 = points[i + 1];
      const glm::vec3& p2 = points[i + 2];
      if (std::max({p0.x, p1.x, p2.x}) < minX || std::min({p0.x, p1.x, p2.x}) > maxX ||
          std::max({p0.z, p1.z, p2.z}) < minZ || std::min({p0.z, p1.z, p2.z}) > maxZ) {
        continue;
      }
      std::vector<glm::vec2> poly = {{p0.x, p0.z}, {p1.x, p1.z}, {p2.x, p2.z}};
      for (size_t e = 0; e < sv.size() && !poly.empty(); ++e) {
        const glm::vec3& a = sv[e];
        const glm::vec3& b = sv[(e + 1) % sv.size()];
        const auto side = [&](const glm::vec2& v) {
          return sign * ((b.x - a.x) * (v.y - a.z) - (b.z - a.z) * (v.x - a.x));
        };
        std::vector<glm::vec2> out;
        for (size_t v = 0; v < poly.size(); ++v) {
          const glm::vec2& cur = poly[v];
          const glm::vec2& prev = poly[(v + poly.size() - 1) % poly.size()];
          const float sc = side(cur), sp = side(prev);
          if ((sc >= 0.0f) != (sp >= 0.0f)) out.push_back(prev + (cur - prev) * (sp / (sp - sc)));
          if (sc >= 0.0f) out.push_back(cur);
        }
        poly = std::move(out);
      }
      const auto top = [&](const glm::vec2& v) {
        const float h = terrain.Empty() ? sv.front().y : terrain.MeshHeightAt(v.x, v.y) + 0.12f;
        return glm::vec3(v.x, h + kGroundOffset, v.y);
      };
      for (size_t v = 1; v + 1 < poly.size(); ++v) {
        points.push_back(top(poly[0]));
        points.push_back(top(poly[v]));
        points.push_back(top(poly[v + 1]));
      }
    }
  }
  return points;
}

// Caller enables blending and caps overlapping cones with the stencil buffer.
// Alpha fades linearly from kFovAlpha at the unit to zero at the visual range.
void DrawFovCone(const Shader& shader, ColorTriangleMesh& mesh, const glm::mat4& viewProj,
                 const Unit& unit, const std::vector<glm::vec3>& points,
                 const glm::vec3* colorOverride = nullptr, float alpha = 0.15f) {
  const float kFovAlpha = alpha;
  const glm::vec3 eye = unit.EyePosition();
  const float range = tactics::constants::kFovConeVisualRange;
  const glm::vec3 baseColor = colorOverride ? *colorOverride
                              : unit.team == Team::Blue ? glm::vec3(0.2f, 0.45f, 0.95f)
                                                        : glm::vec3(0.9f, 0.25f, 0.22f);
  std::vector<ColorTriangleMesh::Vertex> vertices;
  vertices.reserve(points.size());
  for (const glm::vec3& p : points) {
    const float dist = glm::length(glm::vec2(p.x - eye.x, p.z - eye.z));
    const float fade = std::clamp(1.0f - dist / range, 0.0f, 1.0f);
    vertices.push_back({p, glm::vec4(baseColor, kFovAlpha * fade)});
  }
  mesh.SetVertices(vertices);
  shader.SetMat4("uMVP", viewProj);
  mesh.Draw();
}

// Quartic falloff (matches the footprint shader) so the cone fades early.
inline float ShotConeFade(float u) {
  const float k = std::max(1.0f - u, 0.0f);
  return k * k * k * k;
}

// The selected figure's shot cone as a real 3D cone: apex at the gun tip, axis
// along the aim, fading out by the shot range. The side surface is depth
// tested, so ground and walls cut it off rather than receiving a projection;
// where it meets them, the footprint pass lights up exactly the part of each
// surface lying inside the cone volume, bright where the hit probability is
// high. Every figure standing in the cone (`litUnits`) catches the light,
// so a would-be target reads as highlighted before it is ever clicked.
// Caller is responsible for blending, polygon offset and depth state.
// Defined after the anonymous namespace: SceneRenderer::DrawShotCone caches
// each cone's geometry in shotConeCache_ (declared in the header).

// Acid-green overlays for the free-aim flow (issue #129).
const glm::vec3 kAimColor(0.55f, 1.0f, 0.1f);

// The "+" aim selector: a 3D plus sign (three thin axis-aligned bars) so a
// point placed on a surface or in the sky reads from any camera angle.
void DrawAimMarker(const Shader& colorShader, ColorTriangleMesh& mesh,
                   const glm::mat4& viewProj, const glm::vec3& point, const glm::vec3& aimColor) {
  constexpr float kArm = 0.55f;
  constexpr float kThick = 0.06f;
  constexpr float kAlpha = 0.95f;
  std::vector<ColorTriangleMesh::Vertex> vertices;
  const glm::vec4 color(aimColor, kAlpha);
  const auto appendBox = [&](const glm::vec3& halfExtents) {
    const glm::vec3 mn = point - halfExtents;
    const glm::vec3 mx = point + halfExtents;
    const glm::vec3 corners[8] = {
        {mn.x, mn.y, mn.z}, {mx.x, mn.y, mn.z}, {mx.x, mx.y, mn.z}, {mn.x, mx.y, mn.z},
        {mn.x, mn.y, mx.z}, {mx.x, mn.y, mx.z}, {mx.x, mx.y, mx.z}, {mn.x, mx.y, mx.z}};
    static const int faces[6][4] = {{0, 1, 2, 3}, {5, 4, 7, 6}, {4, 0, 3, 7},
                                    {1, 5, 6, 2}, {3, 2, 6, 7}, {4, 5, 1, 0}};
    for (const auto& face : faces) {
      const int quad[6] = {face[0], face[1], face[2], face[0], face[2], face[3]};
      for (int index : quad) vertices.push_back({corners[index], color});
    }
  };
  appendBox(glm::vec3(kArm, kThick, kThick));
  appendBox(glm::vec3(kThick, kArm, kThick));
  appendBox(glm::vec3(kThick, kThick, kArm));
  colorShader.Use();
  mesh.SetVertices(vertices);
  colorShader.SetMat4("uMVP", viewProj);
  mesh.Draw();
}

// Issue #136: everything `team`'s pane must keep visible this frame -- the
// team's own living figures, the movement-frontier overlay, movement
// indicators (preview/planned paths, destination ghosts) and remembered-
// sighting ghosts/arrows -- as world-space probe points. Any obstacle or
// deck slab crossing a camera->probe segment is drawn see-through. The
// frontier is probed everywhere, including down the hatch into the storeys
// of the building the selected figure stands on (issue #461): that reach is
// only readable with the building faded.
std::vector<glm::vec3> CollectSeeThroughProbes(const GameLogic& game, Team team, bool fogActive,
                                               const PaneOverlays& overlays) {
  // The omniscient spectator keeps both teams' figures and plans visible.
  const bool allTeams = overlays.spectatorFov;
  // Probes hover slightly above their surface so grazing contact with the
  // ground/deck they sit on never reads as occlusion.
  constexpr float kSurfaceLift = 0.3f;
  constexpr float kGhostLift = 0.9f;  // Mid-torso of a ghost/figure wireframe.
  // Own figures (dead included) and dead opponents in the squad FOV.
  const tactics::Scene& scene = game.GetScene();
  std::vector<glm::vec3> probes = tactics::FigureSeeThroughProbes(
      team, allTeams, fogActive, scene.units, scene.obstacles, scene.walkSurfaces, scene.ground);
  const auto addPolyline = [&](const std::vector<glm::vec3>& path) {
    for (size_t i = 0; i < path.size(); ++i) {
      probes.push_back(path[i] + glm::vec3(0.0f, kSurfaceLift, 0.0f));
      if (i + 1 == path.size()) continue;
      // Subdivide long chords so a stretch hidden mid-segment still probes.
      const int pieces = static_cast<int>(glm::distance(path[i], path[i + 1]) /
                                          kOcclusionProbeSpacing);
      for (int k = 1; k <= pieces; ++k) {
        probes.push_back(glm::mix(path[i], path[i + 1],
                                  static_cast<float>(k) / static_cast<float>(pieces + 1)) +
                         glm::vec3(0.0f, kSurfaceLift, 0.0f));
      }
    }
  };
  if (overlays.movePreviewPath) addPolyline(*overlays.movePreviewPath);
  if (overlays.moveFrontier && overlays.moveFrontier->nx > 0) {
    const tactics::ReachField& f = *overlays.moveFrontier;
    const int stride =
        std::max(1, static_cast<int>(std::round(kOcclusionProbeSpacing / f.step)));
    for (int iz = 0; iz < f.nz; iz += stride) {
      for (int ix = 0; ix < f.nx; ix += stride) {
        if (!f.Reached(ix, iz)) continue;
        const glm::vec3 node = f.Node(ix, iz);
        probes.push_back(node + glm::vec3(0.0f, kSurfaceLift, 0.0f));
      }
    }
  }
  const bool planning =
      game.Mode() != InputMode::GameOver && game.Mode() != InputMode::Executing;
  if (planning) {
    for (const Unit& unit : game.GetScene().units) {
      if (!unit.alive || (!allTeams && unit.team != team)) continue;
      if (unit.plan.type != tactics::PlannedActionType::Move || unit.plan.movePath.size() < 2) {
        continue;
      }
      addPolyline(unit.plan.movePath);
      probes.push_back(unit.plan.movePath.back() +
                       glm::vec3(0.0f, kGhostLift, 0.0f));  // Destination ghost.
      for (const auto& leg : unit.plan.queuedLegs) addPolyline(leg);
    }
  }
  if (fogActive) {
    for (const Unit& unit : game.GetScene().units) {
      if (unit.team == team) continue;
      for (const auto& s : game.Sightings(team, unit.id)) {
        if (game.GhostAlpha(s.at) <= 0.0f) continue;
        probes.push_back(s.position + glm::vec3(0.0f, kGhostLift, 0.0f));  // Ghost + arrow.
      }
    }
  }
  return probes;
}

// Issue #256: identity of the occluder geometry feeding the see-through fade
// (everything the raycasts below depend on besides camera and probes).
// Content-hashed (FNV-1a), not address-keyed: successive scenes can reuse the
// same storage addresses.
uint64_t FadeGeometryKey(const tactics::Scene& scene) {
  uint64_t hash = 1469598103934665603ull;
  const auto mix = [&hash](const void* data, size_t size) {
    const unsigned char* bytes = static_cast<const unsigned char*>(data);
    for (size_t i = 0; i < size; ++i) {
      hash ^= bytes[i];
      hash *= 1099511628211ull;
    }
  };
  for (const tactics::Obstacle& o : scene.obstacles) {
    mix(&o.bounds, sizeof(o.bounds));
    mix(o.footprint.data(), o.footprint.size() * sizeof(glm::vec2));
    mix(&o.building, sizeof(o.building));
    const int kind = static_cast<int>(o.kind);
    mix(&kind, sizeof(kind));
    const char navOnly = o.navOnly ? 1 : 0;
    mix(&navOnly, sizeof(navOnly));
  }
  for (const tactics::WalkSurface& s : scene.walkSurfaces) {
    mix(s.vertices.data(), s.vertices.size() * sizeof(glm::vec3));
    const char overpass = s.overpass ? 1 : 0;
    mix(&overpass, sizeof(overpass));
  }
  for (const tactics::MassingDetail& d : scene.massing) {
    mix(d.footprint.data(), d.footprint.size() * sizeof(glm::vec2));
    mix(&d.y0, sizeof(d.y0));
    mix(&d.y1, sizeof(d.y1));
    mix(&d.building, sizeof(d.building));
    const int kind = static_cast<int>(d.kind);
    mix(&kind, sizeof(kind));
  }
  const size_t buildings = scene.buildings.size();
  mix(&buildings, sizeof(buildings));
  return hash;
}

}  // namespace

bool IsUnitVisibleForRender(const Unit& unit, Team viewingTeam, bool fogActive,
                            const TeamVisibility& visibility, const tactics::Scene& scene) {
  if (unit.team == viewingTeam) return true;
  if (!fogActive) return true;
  if (RagdollActive(unit)) {
    // The body has left the spot the unit was shot at: see it only if some
    // part of it is in the viewing team's FOV with clear line of sight.
    const RagdollPose pose = JointPositions(BuildFigurePose(unit).World());
    for (const RagdollJoint joint : {kRagHead, kRagPelvis, kRagFootL, kRagFootR}) {
      if (IsPointVisibleToTeam(viewingTeam, pose[joint], scene.units, scene.obstacles,
                               scene.walkSurfaces, scene.ground)) {
        return true;
      }
    }
    return false;
  }
  return visibility.UnitVisible(unit.id);
}

SceneRenderer::ShotConeCache& SceneRenderer::AcquireShotConeCache(int unitId) {
  for (ShotConeCache& cache : shotConeCache_) {
    if (cache.unitId == unitId) {
      cache.lastUsed = shotConeClock_;
      return cache;
    }
  }
  shotConeCache_.emplace_back();
  ShotConeCache& cache = shotConeCache_.back();
  cache.unitId = unitId;
  cache.lastUsed = shotConeClock_;
  cache.surface.Init();
  cache.receivers.Init();
  return cache;
}

void SceneRenderer::DrawShotCone(const glm::mat4& viewProj, const Unit& unit,
                                 const std::vector<const Unit*>& litUnits,
                                 const std::vector<tactics::Obstacle>& obstacles,
                                 const std::vector<AABB>& sidewalks, float mapHalfExtent,
                                 unsigned long long sightRevision, const glm::vec3* aimPoint) {
  constexpr int kSegments = 40;
  constexpr int kRings = 12;  // Along the axis, so the alpha fade interpolates smoothly.
  constexpr float kSurfaceAlpha = 0.18f;
  constexpr float kFootprintAlpha = 0.7f;
  constexpr float kTwoPi = 6.28318530717958647692f;
  // Keep the setup preview identical to the trajectory scatter used when
  // the action executes.  In particular, the sniper and Deagle must not
  // inherit the AR's 3-degree cone.
  const float tanHalf =
      std::tan(glm::radians(tactics::StatsOf(unit.weapon).scatterHalfAngleDegrees));
  // Free-aim (issue #129): the cone leaves the muzzle of the figure as it
  // will stand when it fires -- turned toward the aim point -- and its axis
  // may pitch up/down (sky or elevated aim).
  Unit aimed = unit;
  if (aimPoint) {
    const glm::vec2 flat(aimPoint->x - unit.position.x, aimPoint->z - unit.position.z);
    if (glm::length(flat) > 1e-4f) aimed.facingYaw = std::atan2(flat.y, flat.x);
  }
  const glm::vec3 apex = aimed.MuzzlePosition();
  glm::vec3 axis = aimed.FacingDirection();
  if (aimPoint && glm::distance(*aimPoint, apex) > 1e-4f) {
    axis = glm::normalize(*aimPoint - apex);
  }
  const float fadeRange = tactics::kDefaultShotProfile.range;
  ShotConeCache& cache = AcquireShotConeCache(unit.id);
  if (cache.sightRevision != sightRevision || cache.apex != apex || cache.axis != axis ||
      cache.tanHalf != tanHalf || cache.fadeRange != fadeRange) {
    cache.sightRevision = sightRevision;
    cache.apex = apex;
    cache.axis = axis;
    cache.tanHalf = tanHalf;
    cache.fadeRange = fadeRange;
    // The cone ends where its axis first meets an obstacle, so it never pokes
    // out the far side of a wall.
    float range = fadeRange;
    for (const auto& obstacle : obstacles) {
      float tEnter = 0.0f;
      float tExit = range;
      bool hit = true;
      for (int i = 0; i < 3 && hit; ++i) {
        if (std::abs(axis[i]) < 1e-6f) {
          hit = apex[i] >= obstacle.bounds.min[i] && apex[i] <= obstacle.bounds.max[i];
          continue;
        }
        float t0 = (obstacle.bounds.min[i] - apex[i]) / axis[i];
        float t1 = (obstacle.bounds.max[i] - apex[i]) / axis[i];
        if (t0 > t1) std::swap(t0, t1);
        tEnter = std::max(tEnter, t0);
        tExit = std::min(tExit, t1);
        hit = tEnter <= tExit;
      }
      if (hit && tEnter > 0.0f) range = tEnter;
    }
    cache.range = range;
    // Basis perpendicular to the (possibly pitched) axis.
    glm::vec3 right = glm::cross(glm::vec3(0.0f, 1.0f, 0.0f), axis);
    right = glm::length(right) < 1e-5f ? glm::vec3(1.0f, 0.0f, 0.0f) : glm::normalize(right);
    const glm::vec3 up = glm::normalize(glm::cross(axis, right));
    const auto vertex = [&](int ring, int seg) {
      const float u = static_cast<float>(ring) / static_cast<float>(kRings);
      const float a = kTwoPi * static_cast<float>(seg) / static_cast<float>(kSegments);
      const float t = range * u;
      const glm::vec3 p =
          apex + axis * t + (right * std::cos(a) + up * std::sin(a)) * (t * tanHalf);
      return ColorTriangleMesh::Vertex{
          p, glm::vec4(kSetupColor, kSurfaceAlpha * ShotConeFade(t / fadeRange))};
    };
    std::vector<ColorTriangleMesh::Vertex> vertices;
    vertices.reserve(static_cast<size_t>(kRings * kSegments * 6));
    for (int ring = 0; ring < kRings; ++ring) {
      for (int seg = 0; seg < kSegments; ++seg) {
        vertices.push_back(vertex(ring, seg));
        vertices.push_back(vertex(ring + 1, seg));
        vertices.push_back(vertex(ring + 1, seg + 1));
        vertices.push_back(vertex(ring, seg));
        vertices.push_back(vertex(ring + 1, seg + 1));
        vertices.push_back(vertex(ring, seg + 1));
      }
    }
    cache.surface.SetVertices(vertices);
    // The footprint pass: one batched world-space mesh of every surface that
    // could catch the cone's light -- the ground slab, in-reach sidewalk
    // slabs and in-reach obstacle boxes. The footprint shader only lights
    // what lies inside the cone, so a box farther from the apex than the
    // cone's longest edge cannot contribute. One draw call instead of one
    // per obstacle per frame (issue #394: a dense city has thousands of
    // obstacles, hundreds in reach of each planned cone).
    const float reach = (range + 0.05f) * std::sqrt(1.0f + tanHalf * tanHalf);
    const float reachSq = reach * reach;
    const auto inReach = [&](const AABB& box) {
      const glm::vec3 nearest = glm::clamp(apex, box.min, box.max);
      const glm::vec3 d = nearest - apex;
      return glm::dot(d, d) <= reachSq;
    };
    LitVertices receiverVertices;
    std::vector<GLuint> receiverIndices;
    AppendBox(AABB{glm::vec3(-mapHalfExtent, -0.05f, -mapHalfExtent),
                   glm::vec3(mapHalfExtent, 0.0f, mapHalfExtent)},
              &receiverVertices, &receiverIndices);
    for (const AABB& slab : sidewalks) {
      if (inReach(slab)) AppendBox(slab, &receiverVertices, &receiverIndices);
    }
    for (const auto& obstacle : obstacles) {
      if (inReach(obstacle.bounds)) {
        AppendBox(obstacle.bounds, &receiverVertices, &receiverIndices);
      }
    }
    cache.receivers.SetMesh(receiverVertices, receiverIndices);
  }
  const float range = cache.range;

  colorShader_.Use();
  colorShader_.SetMat4("uMVP", viewProj);
  cache.surface.Draw();

  coneSurfaceShader_.Use();
  coneSurfaceShader_.SetVec3("uApex", apex);
  coneSurfaceShader_.SetVec3("uAxis", axis);
  coneSurfaceShader_.SetVec4("uCone",
                             glm::vec4(tanHalf, range + 0.05f, fadeRange, kFootprintAlpha));
  coneSurfaceShader_.SetVec3("uColor", kSetupColor);
  // The batched receivers are already in world space.
  coneSurfaceShader_.SetMat4("uModel", glm::mat4(1.0f));
  coneSurfaceShader_.SetMat4("uMVP", viewProj);
  coneSurfaceShader_.SetInt("uRequireFacing", 0);
  cache.receivers.Draw();
  const auto drawModel = [&](const glm::mat4& model, const auto& modelMesh, bool requireFacing) {
    coneSurfaceShader_.SetMat4("uModel", model);
    coneSurfaceShader_.SetMat4("uMVP", viewProj * model);
    coneSurfaceShader_.SetInt("uRequireFacing", requireFacing ? 1 : 0);
    modelMesh.Draw();
  };
  // Only figures the cone can actually touch get the footprint pass: the
  // fragment shader discards everything outside the cone volume, so skipping
  // a figure whose bounding sphere (generous slack for limbs and leans)
  // stays clear of it cannot change the picture. Ragdolls can come to rest
  // away from the unit's tile, so they always draw.
  const auto coneTouches = [&](const Unit& other) {
    constexpr float kFigureRadius = 2.5f;
    const glm::vec3 d = other.position + glm::vec3(0.0f, 0.9f, 0.0f) - apex;
    const float t = glm::dot(d, axis);
    if (t < -kFigureRadius || t > range + kFigureRadius) return false;
    const float tt = std::max(t, 0.0f);
    return glm::length(d - axis * tt) - kFigureRadius <= tt * tanHalf;
  };
  for (const Unit* lit : litUnits) {
    if (!RagdollActive(*lit) && !coneTouches(*lit)) continue;
    const Figure figure = BuildFigure(*lit);
    coneSurfaceShader_.SetMat4("uModel", glm::mat4(1.0f));
    coneSurfaceShader_.SetMat4("uMVP", viewProj);
    coneSurfaceShader_.SetInt("uRequireFacing", 1);
    figureMesh_.Draw(coneSurfaceShader_, figure.world);
    for (const FigurePart& part : figure.attachments) {
      if (part.primitive == FigurePrimitive::Rounded) {
        drawModel(part.model, sphereMesh_, true);
      } else {
        drawModel(part.model, cubeMesh_, true);
      }
    }
  }
}

bool SceneRenderer::Init() {
  if (!unlitShader_.Compile(kUnlitVertexShaderSrc,
                            WithCrossfadeOverlay(kUnlitFragmentShaderSrc).c_str())) {
    std::fprintf(stderr, "Failed to compile the unlit shader\n");
    return false;
  }
  if (!litShader_.Compile(RigidVertexShader(kLitVertexShaderSrc), kLitFragmentShaderSrc) ||
      !figureLitShader_.Compile(FigureVertexShader(kLitVertexShaderSrc), kLitFragmentShaderSrc)) {
    std::fprintf(stderr, "Failed to compile the lit shader\n");
    return false;
  }
  if (!depthShader_.Compile(RigidVertexShader(kDepthVertexShaderSrc), kDepthFragmentShaderSrc) ||
      !figureDepthShader_.Compile(FigureVertexShader(kDepthVertexShaderSrc), kDepthFragmentShaderSrc)) {
    std::fprintf(stderr, "Failed to compile the shadow depth shader\n");
    return false;
  }
  if (!colorShader_.Compile(kColorVertexShaderSrc,
                            WithCrossfadeOverlay(kColorFragmentShaderSrc).c_str())) {
    std::fprintf(stderr, "Failed to compile the vertex-color shader\n");
    return false;
  }
  if (!coneSurfaceShader_.Compile(kConeSurfaceVertexShaderSrc,
                                  WithCrossfadeOverlay(kConeSurfaceFragmentShaderSrc).c_str())) {
    std::fprintf(stderr, "Failed to compile the shot-cone surface shader\n");
    return false;
  }
  if (!crossfadeHaloShader_.Compile(kCrossfadeHaloVertexShaderSrc,
                                    kCrossfadeHaloFragmentShaderSrc)) {
    std::fprintf(stderr, "Failed to compile crossfade halo shader\n");
    return false;
  }
  if (!fovMaskShader_.Compile(kFovMaskVertexShaderSrc,
                              WithCrossfadeOverlay(kFovMaskFragmentShaderSrc).c_str())) {
    std::fprintf(stderr, "Failed to compile the FOV mask shader\n");
    return false;
  }
  if (!thermalSensorShader_.Compile(kThermalSensorVertexShaderSrc,
                                    kThermalSensorFragmentShaderSrc)) {
    std::fprintf(stderr, "Failed to compile the thermal sensor shader\n");
    return false;
  }
  if (!thermalOcclusion_.Init()) {
    std::fprintf(stderr, "Failed to compile the scene post-processing shaders\n");
    return false;
  }
  cubeMesh_.Init();
  sphereMesh_.Init();
  figureMesh_.Init();
  frontierFill_.Init();
  frontierBorder_.Init();
  frontierBorderDim_.Init();
  ziplineFill_.Init();
  ziplineBorder_.Init();
  ziplineBorderDim_.Init();
  pathLine_.Init();
  fovConeMesh_.Init();
  aimOverlayMesh_.Init();
  terrainMesh_.Init();
  terrainRaisedMesh_.Init();
  tunnelRoofMesh_.Init();
  terrainRoadMesh_.Init();
  terrainSidewalkMesh_.Init();
  terrainStairMesh_.Init();
  geometryMesh_.Init();
  for (FadedBatch* batches : {fadedInterior_, fadedShell_, fadedShellMark_}) {
    for (int i = 0; i < 2; ++i) batches[i].mesh.Init();
  }
  debrisMesh_.Init();
  debrisFovMesh_.Init();
  streetFurnitureMesh_.Init();
  streetPropDepthMesh_.Init();
  for (LitTriangleMesh& mesh : streetPropMeshes_) mesh.Init();
  fovSceneMesh_.Init();
  fovPavementMesh_.Init();
  treeMesh_.Init();
  lawnMesh_.Init();
  pathMesh_.Init();
  parkStoneMesh_.Init();
  for (LitTriangleMesh& mesh : distantCityMeshes_) mesh.Init();
  massingMesh_.Init();
  facadeMesh_.Init();
  deckMesh_.Init();
  deckCasterMesh_.Init();
  for (auto& mesh : beamMeshes_) mesh.Init();
  obstacleMesh_.Init();
  obstacleCasterMesh_.Init();
  highlightRing_.Init();
  highlightRing_.SetPoints(BuildRingPoints());

  // Stage-C: a single directional light (simulating overhead factory
  // lighting) casting a PCF-filtered shadow map. The
  // light and the static map geometry are shared by all panes; only the
  // *casters* (which units are drawn into it) change per pane, since each
  // team's shadow map must not leak the position of units hidden by their
  // own fog-of-war. The single FBO/texture is simply re-rendered once per
  // pane, immediately before that pane's color pass consumes it.
  glGenFramebuffers(1, &shadowFbo_);
  glGenTextures(1, &shadowDepthTex_);
  glBindTexture(GL_TEXTURE_2D, shadowDepthTex_);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kShadowMapSize, kShadowMapSize, 0,
               GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, shadowDepthTex_, 0);
  {
    const GLenum noColorBuffer = GL_NONE;
    glDrawBuffers(1, &noColorBuffer);
    glReadBuffer(GL_NONE);
  }
  if (glCheckFramebufferStatus(GL_FRAMEBUFFER) != GL_FRAMEBUFFER_COMPLETE) {
    std::fprintf(stderr, "Shadow map framebuffer incomplete\n");
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    return false;
  }
  glBindFramebuffer(GL_FRAMEBUFFER, 0);

  // The light direction is fixed; the light-space matrix depends on the
  // scene's map size and camera framing and is recomputed per RenderPane.
  lightDir_ = glm::normalize(glm::vec3(0.35f, -1.0f, 0.25f));

  glEnable(GL_DEPTH_TEST);
  return true;
}

void SceneRenderer::Destroy() {
  voxelAoGrids_[0].Destroy();
  voxelAoGrids_[1].Destroy();
  frontierFill_.Destroy();
  frontierBorder_.Destroy();
  frontierBorderDim_.Destroy();
  ziplineFill_.Destroy();
  ziplineBorder_.Destroy();
  ziplineBorderDim_.Destroy();
  pathLine_.Destroy();
  fovConeMesh_.Destroy();
  aimOverlayMesh_.Destroy();
  for (ShotConeCache& cache : shotConeCache_) {
    cache.surface.Destroy();
    cache.receivers.Destroy();
  }
  shotConeCache_.clear();
  sceneFingerprintRevision_ = 0;
  fadeKeyRevision_ = 0;
  fovConeCache_.clear();
  fovKeyObstacles_.clear();
  fovKeySidewalks_.clear();
  fovKeyMapHalfExtent_ = 0.0f;
  terrainMesh_.Destroy();
  terrainRaisedMesh_.Destroy();
  tunnelRoofMesh_.Destroy();
  terrainRoadMesh_.Destroy();
  terrainSidewalkMesh_.Destroy();
  terrainStairMesh_.Destroy();
  pavementKey_ = 0;
  geometryMesh_.Destroy();
  for (FadedBatch* batches : {fadedInterior_, fadedShell_, fadedShellMark_}) {
    for (int i = 0; i < 2; ++i) {
      batches[i].mesh.Destroy();
      batches[i].steps.clear();
      batches[i].valid = false;
    }
  }
  for (OpeningEdgeCache& cache : openingEdgeCache_) cache = OpeningEdgeCache();
  debrisMesh_.Destroy();
  debrisFovMesh_.Destroy();
  debrisHasGeometry_ = false;
  debrisFovHasGeometry_ = false;
  debrisKey_ = 0;
  debrisTrim_.clear();
  streetFurnitureMesh_.Destroy();
  streetPropDepthMesh_.Destroy();
  for (LitTriangleMesh& mesh : streetPropMeshes_) mesh.Destroy();
  streetFurnitureKey_.clear();
  streetPropKey_.clear();
  fovSceneMesh_.Destroy();
  fovPavementMesh_.Destroy();
  treeMesh_.Destroy();
  lawnMesh_.Destroy();
  pathMesh_.Destroy();
  parkStoneMesh_.Destroy();
  parkKey_.clear();
  for (LitTriangleMesh& mesh : distantCityMeshes_) mesh.Destroy();
  treeKey_.clear();
  fovSceneKey_ = 0;
  massingMesh_.Destroy();
  massingKey_ = 0;
  facadeMesh_.Destroy();
  facadeRecessHoles_.clear();
  facadeKey_ = 0;
  deckMesh_.Destroy();
  deckCasterMesh_.Destroy();
  for (auto& mesh : beamMeshes_) mesh.Destroy();
  beamKey_.clear();
  obstacleMesh_.Destroy();
  obstacleCasterMesh_.Destroy();
  obstacleKey_ = 0;
  surfaceBuilding_.clear();
  surfaceBuildingKey_ = 0;
  deckKey_ = 0;
  terrainKey_ = tactics::HeightField{};
  highlightRing_.Destroy();
  figureMesh_.Destroy();
  sphereMesh_.Destroy();
  cubeMesh_.Destroy();
  if (shadowDepthTex_) glDeleteTextures(1, &shadowDepthTex_);
  if (shadowFbo_) glDeleteFramebuffers(1, &shadowFbo_);
  shadowDepthTex_ = 0;
  shadowFbo_ = 0;
  if (crossfadeDepthTex_) glDeleteTextures(1, &crossfadeDepthTex_);
  if (crossfadeFadeTex_) glDeleteTextures(1, &crossfadeFadeTex_);
  if (crossfadeFbo_) glDeleteFramebuffers(1, &crossfadeFbo_);
  crossfadeDepthTex_ = crossfadeFadeTex_ = crossfadeFbo_ = 0;
  if (crossfadeColorTex_) glDeleteTextures(1, &crossfadeColorTex_);
  if (crossfadeColorFbo_) glDeleteFramebuffers(1, &crossfadeColorFbo_);
  if (crossfadeVao_) glDeleteVertexArrays(1, &crossfadeVao_);
  crossfadeColorTex_ = crossfadeColorFbo_ = crossfadeVao_ = 0;
  crossfadeColorWidth_ = crossfadeColorHeight_ = 0;
  crossfadeWidth_ = crossfadeHeight_ = 0;
  for (FovMapSlot& slot : fovMaps_) DestroyFovMaps(&slot);
  fovMaps_.clear();
  if (thermalSceneTex_) glDeleteTextures(1, &thermalSceneTex_);
  if (thermalSensorVao_) glDeleteVertexArrays(1, &thermalSensorVao_);
  thermalSceneTex_ = thermalSensorVao_ = 0;
  thermalSceneWidth_ = thermalSceneHeight_ = 0;
  thermalOcclusion_.Destroy();
}

void SceneRenderer::ApplyThermalSensor(int x, int y, int width, int height) {
  // Copy only this pane, including on non-default caller framebuffers. Its
  // depth/stencil stay in place for the overlays that follow. Clamp sampling
  // to the pane edges so the other team's image can never bleed into it.
  glActiveTexture(GL_TEXTURE0);
  if (!thermalSceneTex_) {
    glGenTextures(1, &thermalSceneTex_);
    glGenVertexArrays(1, &thermalSensorVao_);
    glBindTexture(GL_TEXTURE_2D, thermalSceneTex_);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
  }
  glBindTexture(GL_TEXTURE_2D, thermalSceneTex_);
  if (width != thermalSceneWidth_ || height != thermalSceneHeight_) {
    // RGB, not RGBA: CopyTexSubImage2D may only copy into a texture whose
    // components the read buffer has, and the WebGL2 canvas has no alpha.
    // An RGBA copy fails there with GL_INVALID_OPERATION and the sensor
    // pass then shows an uninitialized (black) image. Only .r is sampled.
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGB, width, height, 0, GL_RGB,
                 GL_UNSIGNED_BYTE, nullptr);
    thermalSceneWidth_ = width;
    thermalSceneHeight_ = height;
  }
  glCopyTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, x, y, width, height);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  thermalSensorShader_.Use();
  thermalSensorShader_.SetInt("uScene", 0);
  glBindVertexArray(thermalSensorVao_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  glBindVertexArray(0);
  glDepthMask(GL_TRUE);
  glEnable(GL_DEPTH_TEST);
}

void SceneRenderer::DestroyFovMaps(FovMapSlot* slot) {
  if (slot->tex[0]) glDeleteTextures(2, slot->tex);
  if (slot->fbo[0]) glDeleteFramebuffers(2, slot->fbo);
  slot->tex[0] = slot->tex[1] = 0;
  slot->fbo[0] = slot->fbo[1] = 0;
}

int SceneRenderer::AcquireFovMaps(const Unit& unit, int sector, float facingYaw, bool drawTerrain,
                                  float mapHalfExtent) {
  const glm::vec3 eye = unit.EyePosition();
  int index = -1;
  for (size_t i = 0; i < fovMaps_.size(); ++i) {
    if (fovMaps_[i].unitId == unit.id && fovMaps_[i].sector == sector) index = static_cast<int>(i);
  }
  if (index < 0) {
    // A new pair of maps (16 MB of depth), allocated on first use.
    FovMapSlot slot;
    slot.unitId = unit.id;
    slot.sector = sector;
    glGenFramebuffers(2, slot.fbo);
    glGenTextures(2, slot.tex);
    bool complete = true;
    for (int half = 0; half < 2; ++half) {
      glBindTexture(GL_TEXTURE_2D, slot.tex[half]);
      glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, kFovMapWidth, kFovMapHeight, 0,
                   GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
      glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
      glBindFramebuffer(GL_FRAMEBUFFER, slot.fbo[half]);
      glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, slot.tex[half],
                             0);
      const GLenum noColorBuffer = GL_NONE;
      glDrawBuffers(1, &noColorBuffer);
      glReadBuffer(GL_NONE);
      complete &= glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    }
    glBindTexture(GL_TEXTURE_2D, 0);
    if (!complete) {
      std::fprintf(stderr, "FOV depth map framebuffer incomplete\n");
      DestroyFovMaps(&slot);
      return -1;
    }
    fovMaps_.push_back(slot);
    index = static_cast<int>(fovMaps_.size()) - 1;
  }
  FovMapSlot& slot = fovMaps_[index];
  slot.lastUsed = fovMapClock_;
  if (slot.generation == fovMapGeneration_ && slot.eye == eye && slot.yaw == facingYaw &&
      slot.drawTerrain == drawTerrain && slot.mapHalfExtent == mapHalfExtent) {
    return index;  // Still current: nothing to render.
  }
  slot.eye = eye;
  slot.yaw = facingYaw;
  slot.drawTerrain = drawTerrain;
  slot.mapHalfExtent = mapHalfExtent;
  slot.generation = fovMapGeneration_;

  // Far plane: the cone's visual range, which already exceeds any map's
  // diagonal; the depth comparison is done in linearized depth so the
  // far-plane choice only affects precision, not correctness.
  const float far = tactics::constants::kFovConeVisualRange;
  const float aspect = std::tan(glm::radians(kFovMapHalfAzimuthDegrees)) /
                       std::tan(glm::radians(kFovMapHalfElevationDegrees));
  const glm::mat4 proj = glm::perspective(glm::radians(2.0f * kFovMapHalfElevationDegrees),
                                          aspect, kFovMapNear, far);
  for (int half = 0; half < 2; ++half) {
    const float yaw = facingYaw + glm::radians(kFovMapHalfSplitDegrees) * (half == 0 ? -1.0f : 1.0f);
    const glm::vec3 dir(std::cos(yaw), 0.0f, std::sin(yaw));
    slot.matrix[half] = proj * glm::lookAt(eye, eye + dir, glm::vec3(0.0f, 1.0f, 0.0f));
  }

  // Depth passes: the static scene from the eye, into each half-map. The
  // ground/terrain is included so hills occlude; units are not (gameplay
  // LOS ignores them, and so does the CPU overlay).
  glDisable(GL_SCISSOR_TEST);
  glDisable(GL_STENCIL_TEST);
  glDisable(GL_BLEND);
  glDisable(GL_POLYGON_OFFSET_FILL);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_LESS);
  // Each map sees only the wedge of the map in front of the eye, so the
  // chunked static meshes are culled to it (and the mask to the camera as
  // well): on a large city most of the scene is skipped.
  depthShader_.Use();
  for (int half = 0; half < 2; ++half) {
    const Frustum mapFrustum(slot.matrix[half]);
    const auto inMap = [&](const glm::vec3& min, const glm::vec3& max) {
      return mapFrustum.Intersects(min, max);
    };
    glBindFramebuffer(GL_FRAMEBUFFER, slot.fbo[half]);
    glViewport(0, 0, kFovMapWidth, kFovMapHeight);
    glClear(GL_DEPTH_BUFFER_BIT);
    if (drawTerrain) {
      depthShader_.SetMat4("uLightMVP", slot.matrix[half]);
      terrainMesh_.DrawVisible(inMap);
      terrainRaisedMesh_.DrawVisible(inMap);
      tunnelRoofMesh_.DrawVisible(inMap);
      terrainStairMesh_.Draw();
    } else {
      DrawBoxDepth(depthShader_, cubeMesh_, slot.matrix[half],
                   glm::vec3(-mapHalfExtent, -0.05f, -mapHalfExtent),
                   glm::vec3(mapHalfExtent * 2.0f, 0.05f, mapHalfExtent * 2.0f));
    }
    if (fovSceneMesh_.HasGeometry() || treeMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", slot.matrix[half]);
      fovSceneMesh_.DrawVisible(inMap);
      // Trees block the mask whether or not they are drawn, matching
      // gameplay LOS (their solid obstacles always block sight lines).
      treeMesh_.DrawVisible(inMap);
    }
    if (debrisFovHasGeometry_) {
      // Rubble blocks sight where it is this very moment.
      depthShader_.SetMat4("uLightMVP", slot.matrix[half]);
      debrisFovMesh_.Draw();
    }
  }
  return index;
}

void SceneRenderer::DrawFovMasks(const std::vector<FovMask>& masks, const glm::vec4& color,
                                 const glm::mat4& viewProj, bool drawTerrain,
                                 float mapHalfExtent, float mapRadius, bool drawTrees,
                                 const std::function<bool(int)>& skipFacade,
                                 const glm::vec4& color2) {
  std::vector<FovMask> live;
  for (const FovMask& mask : masks) {
    if (mask.slot >= 0) live.push_back(mask);
  }
  if (live.empty()) return;
  // Same blend/stencil/no-depth-write state as the CPU overlay, with the
  // mask drawn over the already-lit geometry (LEQUAL plus a small offset so
  // the identical surfaces pass their own depth).
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glDepthMask(GL_FALSE);
  glDepthFunc(GL_LEQUAL);
  glEnable(GL_STENCIL_TEST);
  glStencilFunc(GL_EQUAL, 0, 0xFF);
  glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(-1.0f, -2.0f);

  fovMaskShader_.Use();
  fovMaskShader_.SetFloat("uRange", tactics::constants::kFovConeVisualRange);
  fovMaskShader_.SetFloat("uNear", kFovMapNear);
  fovMaskShader_.SetFloat("uFar", tactics::constants::kFovConeVisualRange);
  // The larger of the two texel footprints (vertical: the whole elevation
  // range over the map's height) per unit of map depth.
  fovMaskShader_.SetFloat(
      "uTexelPerDepth",
      std::max(2.0f * std::tan(glm::radians(kFovMapHalfElevationDegrees)) / kFovMapHeight,
               2.0f * std::tan(glm::radians(kFovMapHalfAzimuthDegrees)) / kFovMapWidth));
  fovMaskShader_.SetFloat("uProbeHeight", fovProbeHeight_);
  fovMaskShader_.SetFloat("uMapRadius", mapRadius);
  fovMaskShader_.SetVec4("uColor", color);
  fovMaskShader_.SetVec4("uColor2", color2);
  const Frustum cameraFrustum(viewProj);
  // Up to kFovMasksPerPass figures per pass; a larger team takes several
  // passes, kept from stacking by the stencil cap.
  for (size_t first = 0; first < live.size(); first += kFovMasksPerPass) {
    const int count =
        static_cast<int>(std::min<size_t>(kFovMasksPerPass, live.size() - first));
    std::vector<Frustum> mapFrustums;
    for (int i = 0; i < kFovMasksPerPass; ++i) {
      // Unused figure slots still get valid depth textures bound (WebGL
      // validates every sampler); the shader never reads them.
      const FovMask& mask = live[first + std::min(i, count - 1)];
      const FovMapSlot& slot = fovMaps_[mask.slot];
      for (int half = 0; half < 2; ++half) {
        glActiveTexture(GL_TEXTURE0 + 1 + 2 * i + half);
        glBindTexture(GL_TEXTURE_2D, slot.tex[half]);
        if (i < count) mapFrustums.emplace_back(slot.matrix[half]);
      }
    }
    glActiveTexture(GL_TEXTURE0);
    const auto setPassUniforms = [&](Shader& shader) {
      shader.Use();
      for (int i = 0; i < kFovMasksPerPass; ++i) {
        const FovMask& mask = live[first + std::min(i, count - 1)];
        const FovMapSlot& slot = fovMaps_[mask.slot];
        const std::string index = "[" + std::to_string(i) + "]";
        shader.SetVec3(("uEye" + index).c_str(), slot.eye);
        shader.SetVec3(("uFacing" + index).c_str(),
                       glm::vec3(std::cos(slot.yaw), 0.0f, std::sin(slot.yaw)));
        shader.SetInt(("uLayer" + index).c_str(), mask.layer);
        shader.SetFloat(("uCosHalfFov" + index).c_str(),
                        std::cos(glm::radians(mask.halfFovDegrees)));
        shader.SetMat4(("uFovMatrix0" + index).c_str(), slot.matrix[0]);
        shader.SetMat4(("uFovMatrix1" + index).c_str(), slot.matrix[1]);
        for (int half = 0; half < 2; ++half) {
          shader.SetInt(("uFovMap" + std::to_string(2 * i + half)).c_str(), 1 + 2 * i + half);
        }
      }
      shader.SetInt("uCount", count);
    };
    setPassUniforms(fovMaskShader_);

    // A fragment outside every figure's maps is always discarded, so only
    // chunks on screen and inside some map can be tinted.
    const auto receives = [&](const glm::vec3& min, const glm::vec3& max) {
      if (!cameraFrustum.Intersects(min, max)) return false;
      for (const Frustum& map : mapFrustums) {
        if (map.Intersects(min, max)) return true;
      }
      return false;
    };
    const auto drawReceiver = [&](const LitTriangleMesh& mesh) {
      fovMaskShader_.SetMat4("uModel", glm::mat4(1.0f));
      fovMaskShader_.SetMat4("uMVP", viewProj);
      mesh.DrawVisible(receives);
    };
    if (drawTerrain) {
      drawReceiver(terrainMesh_);
      drawReceiver(terrainRaisedMesh_);
      drawReceiver(tunnelRoofMesh_);
    } else {
      const glm::mat4 model =
          BoxModel(glm::vec3(-mapHalfExtent, -0.05f, -mapHalfExtent),
                   glm::vec3(mapHalfExtent * 2.0f, 0.05f, mapHalfExtent * 2.0f));
      fovMaskShader_.SetMat4("uModel", model);
      fovMaskShader_.SetMat4("uMVP", viewProj * model);
      cubeMesh_.Draw();
    }
    if (fovSceneMesh_.HasGeometry()) drawReceiver(fovSceneMesh_);
    // Pavement is tinted like everything else but casts nothing: its 0.12
    // curbs in the depth maps combed the mask edge along every sidewalk and
    // striped the pavement with self-shadow acne (issue #319).
    if (fovPavementMesh_.HasGeometry()) drawReceiver(fovPavementMesh_);
    if (debrisFovHasGeometry_) drawReceiver(debrisFovMesh_);
    // Facade pane extrusions receive the tint like the walls they sit on: the
    // extruded frames stand proud of the wall and need their own coverage.
    if (facadeMesh_.HasGeometry()) {
      fovMaskShader_.SetMat4("uModel", glm::mat4(1.0f));
      fovMaskShader_.SetMat4("uMVP", viewProj);
      facadeMesh_.DrawVisible(receives, skipFacade);
    }
    // Trees receive the tint like any other static mesh: their own geometry
    // is in the depth maps, so self-occlusion works the regular way (only
    // when drawn -- tinting undrawn trees would paint mid-air ghosts).
    if (drawTrees && treeMesh_.HasGeometry()) drawReceiver(treeMesh_);
    if (drawTrees && lawnMesh_.HasGeometry()) {
      drawReceiver(lawnMesh_);
      drawReceiver(pathMesh_);
      drawReceiver(parkStoneMesh_);
    }
  }
  glDepthFunc(GL_LESS);
}

void SceneRenderer::UpdateDebris(const tactics::GameLogic& game) {
  const auto& log = game.WorldLog();
  if (log.size() < debrisLogSeen_) {  // New match / rewind.
    debrisStarted_.clear();
    debrisTrim_.clear();
  }
  debrisLogSeen_ = log.size();
  const double now =
      std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
          .count();
  // Solid chunks are live Rubble obstacles; one a later blast blew away is
  // gone from the picture too.
  const auto rubbleKey = [](const tactics::Obstacle& o) {
    unsigned long long key = 1469598103934665603ull;
    const auto mix = [&key](float v) {
      unsigned int bits;
      std::memcpy(&bits, &v, sizeof bits);
      key = (key ^ bits) * 1099511628211ull;
    };
    mix(o.bounds.min.x);
    mix(o.bounds.min.y);
    mix(o.bounds.min.z);
    mix(o.bounds.max.x);
    mix(o.bounds.max.z);
    return key;
  };
  std::unordered_set<unsigned long long> liveRubble;
  for (const tactics::Obstacle& o : game.GetScene().obstacles) {
    if (!o.dead && o.kind == tactics::ObstacleKind::Rubble) liveRubble.insert(rubbleKey(o));
  }
  // Litter a later blast or collapse picked up (LitterRemoved) is carried on
  // by that plan's own Debris flight: its old flight is no longer drawn.
  std::unordered_set<unsigned long long> liveLitter;
  for (const tactics::Obstacle& o : game.GetScene().litter) {
    if (!o.dead) liveLitter.insert(rubbleKey(o));
  }
  bool moving = false;
  unsigned long long key =
      (log.size() * 1099511628211ull + liveRubble.size()) * 31ull + liveLitter.size();
  // Every debris change with the age of its flight.
  std::vector<std::pair<const tactics::WorldChange*, float>> falls;
  for (const tactics::WorldChange& c : log) {
    if (c.kind != tactics::WorldChangeKind::Debris) continue;
    if (c.pieces.size() != c.flights.size()) continue;
    // A blast inside a round runs on the round clock alone, so it starts
    // from the launch pose on the frame it goes off, and a replay paused or
    // scrubbed anywhere -- that first frame included -- shows that moment.
    float t = tactics::DebrisRoundAge(c, game.RoundNumber(),
                                      game.Mode() == tactics::InputMode::Executing,
                                      game.ExecutionElapsed());
    if (t < 0.0f) {
      // Outside a round (debug detonation while planning): run the fall once
      // on a local clock from when this renderer first saw it.
      const auto [it, inserted] = debrisStarted_.try_emplace(c.id, now);
      t = static_cast<float>(now - it->second);
    }
    for (const tactics::DebrisFlight& flight : c.flights) moving |= t < flight.Duration();
    falls.emplace_back(&c, t);
  }
  // Settled debris keeps its mesh; only falling chunks re-tessellate.
  if (!moving && !debrisMoving_ && key == debrisKey_) return;
  LitVertices vertices, fovVertices;
  std::vector<GLuint> indices, fovIndices;
  std::vector<uint8_t> materials;
  std::vector<LitTriangleMesh::SurfaceFrame> frames;
  debrisChunks_.clear();
  for (const auto& [change, t] : falls) {
    const tactics::WorldChange& c = *change;
    for (size_t i = 0; i < c.pieces.size(); ++i) {
      const tactics::Obstacle& piece = c.pieces[i];
      const tactics::DebrisFlight& flight = c.flights[i];
      tactics::DebrisShape shape;
      if (!tactics::DebrisPieceShape(piece, &shape)) continue;
      if (!(flight.solid ? liveRubble : liveLitter)
               .count(rubbleKey(tactics::DebrisRestObstacle(piece, flight)))) {
        continue;
      }
      // A cell of a dressed wall takes its share of the facade with it,
      // worked out once at launch and carried like the prism.
      const auto [trim, fresh] =
          debrisTrim_.try_emplace((static_cast<unsigned long long>(c.id) << 24) ^ i);
      DebrisTrim& dress = trim->second;
      if (fresh) {
        AppendChunkExterior(game.GetScene(), piece, &dress.vertices, &dress.indices,
                            &dress.materials);
        LitVertices prism;
        std::vector<GLuint> prismIndices;
        AppendDebrisPrism(shape, &prism, &prismIndices);
        AppendChunkWallMaterials(game.GetScene(), piece, prism, &dress.prismMaterials);
        // Masonry frames at launch, where the chunk still lies in its wall:
        // the same projection FacadeColor makes of a standing wall.
        const auto frame = [](const LitTriangleMesh::Vertex& v, uint8_t* material) {
          LitTriangleMesh::SurfaceFrame f;
          const bool coursed = *material >= static_cast<uint8_t>(Finish::Brick) &&
                               *material <= static_cast<uint8_t>(Finish::Concrete);
          if (!coursed) return f;
          if (std::abs(v.normal.y) > 0.01f) {
            *material = 0;  // Drawn in the base color all the same.
            return f;
          }
          f.tangent = glm::normalize(glm::vec3(-v.normal.z, 0.0f, v.normal.x));
          f.uv = glm::vec2(v.pos.x * -v.normal.z + v.pos.z * v.normal.x, v.pos.y);
          return f;
        };
        bool any = false;
        for (size_t v = 0; v < prism.size(); ++v) {
          dress.frames.push_back(frame(prism[v], &dress.prismMaterials[v]));
          any |= dress.prismMaterials[v] != 0;
        }
        for (size_t v = 0; v < dress.vertices.size(); ++v) {
          dress.frames.push_back(frame(dress.vertices[v], &dress.materials[v]));
          any |= dress.materials[v] != 0;
        }
        if (!any) {
          dress.prismMaterials.clear();
          dress.frames.clear();
        }
      }
      // The chunk's launch prism, carried along its recorded track.
      const glm::mat4 pose = tactics::DebrisPose(flight, t);
      const glm::mat3 turn(pose);
      const auto append = [&](LitVertices* vs, std::vector<GLuint>* is, bool dressed) {
        const size_t first = vs->size();
        AppendDebrisPrism(shape, vs, is);
        if (dressed) {
          const GLuint base = static_cast<GLuint>(vs->size());
          vs->insert(vs->end(), dress.vertices.begin(), dress.vertices.end());
          for (const GLuint k : dress.indices) is->push_back(base + k);
        }
        for (size_t v = first; v < vs->size(); ++v) {
          (*vs)[v].pos = glm::vec3(pose * glm::vec4((*vs)[v].pos, 1.0f));
          (*vs)[v].normal = turn * (*vs)[v].normal;
        }
      };
      // Material and posed frame per vertex of append(..., true), prism first.
      const auto dressing = [&](size_t count, std::vector<uint8_t>* ms,
                                std::vector<LitTriangleMesh::SurfaceFrame>* fs) {
        const size_t prismCount = count - dress.vertices.size();
        if (dress.frames.size() != count) {
          ms->resize(ms->size() + prismCount, 0);
          ms->insert(ms->end(), dress.materials.begin(), dress.materials.end());
          fs->resize(fs->size() + count);
          return;
        }
        ms->insert(ms->end(), dress.prismMaterials.begin(), dress.prismMaterials.end());
        ms->insert(ms->end(), dress.materials.begin(), dress.materials.end());
        for (LitTriangleMesh::SurfaceFrame f : dress.frames) {
          f.tangent = turn * f.tangent;
          fs->push_back(f);
        }
      };
      const size_t before = vertices.size();
      append(&vertices, &indices, true);
      materials.resize(before, 0);
      frames.resize(before);
      dressing(vertices.size() - before, &materials, &frames);
      {
        DebrisChunk chunk;
        append(&chunk.vertices, &chunk.indices, true);
        dressing(chunk.vertices.size(), &chunk.materials, &chunk.frames);
        if (!chunk.indices.empty()) {
          chunk.min = glm::vec3(std::numeric_limits<float>::infinity());
          chunk.max = glm::vec3(-std::numeric_limits<float>::infinity());
          for (const auto& v : chunk.vertices) {
            chunk.min = glm::min(chunk.min, v.pos);
            chunk.max = glm::max(chunk.max, v.pos);
          }
          debrisChunks_.push_back(std::move(chunk));
        }
      }
      // Solid chunks block sight like any obstacle -- from where they are
      // now, mid-flight included -- so they join the figures' depth maps.
      if (flight.solid) append(&fovVertices, &fovIndices, false);
    }
  }
  ++debrisGeneration_;
  debrisMesh_.SetMesh(vertices, indices);
  if (std::any_of(materials.begin(), materials.end(), [](uint8_t m) { return m != 0; })) {
    materials.resize(vertices.size(), 0);
    debrisMesh_.SetMaterials(materials);
    frames.resize(vertices.size());
    debrisMesh_.SetSurfaceFrames(frames);
  }
  debrisHasGeometry_ = !indices.empty();
  debrisFovMesh_.SetMesh(fovVertices, fovIndices);
  debrisFovHasGeometry_ = !fovIndices.empty();
  // The figures' sight maps were rendered against the old chunk poses.
  ++fovMapGeneration_;
  debrisMoving_ = moving;
  debrisKey_ = key;
}

void SceneRenderer::RenderPane(const GameLogic& game, Team team, bool fogActive,
                               const TeamVisibility& visibility, const OrbitCamera& camera, int x,
                               int y, int width, int height, const PaneOverlays& overlays,
                               GLuint targetFramebuffer, const RenderDebugOptions& debug) {
  const ScopedDrawStats drawStats(debug.stats);
  // Bake the trees into a regular static mesh when the scene's trees change
  // (contents, not address: GameLogic storage can be reused for a new map).
  if (game.GetScene().trees != treeKey_) {
    BuildTreeMesh(game.GetScene().trees, &treeMesh_);
    treeKey_ = game.GetScene().trees;
  }
  if (game.GetScene().parks != parkKey_) {
    BuildParkMeshes(game.GetScene().parks, &lawnMesh_, &pathMesh_, &parkStoneMesh_);
    parkKey_ = game.GetScene().parks;
  }
  const auto& obstacles = game.GetScene().obstacles;
  UpdateDebris(game);
  // World changes append to the log: keep in-flight falls on their original
  // colliders. A shorter/empty log (new map, rewind) drops them as before.
  SetRagdollKeepInFlight(!game.WorldLog().empty() && game.WorldLog().size() >= ragdollWorldSeen_);
  ragdollWorldSeen_ = game.WorldLog().size();
  SetRagdollObstacles(obstacles);
  SetRagdollRails(game.GetScene().massing);
  SetRagdollGround(game.GetScene().walkSurfaces, game.GetScene().ground);
  {
    std::vector<RagdollFigureCollider> figures;
    for (const Unit& u : game.GetScene().units) {
      if (u.alive) figures.push_back({u.position, 0.30f, 1.75f});
    }
    SetRagdollFigures(figures);
  }
  const auto& sidewalks = game.GetScene().sidewalks;
  const auto& streetProps = game.GetScene().props;
  const float mapHalfExtent = game.GetScene().mapHalfExtent;
  const tactics::HeightField& terrain = game.GetScene().ground;
  // (Re)triangulate the terrain only when the scene's heightfield changes.
  const bool terrainChanged =
      terrainKey_.heights != terrain.heights || terrainKey_.nx != terrain.nx ||
      terrainKey_.nz != terrain.nz || terrainKey_.minX != terrain.minX ||
      terrainKey_.minZ != terrain.minZ || terrainKey_.step != terrain.step;
  if (terrainChanged) {
    if (!terrain.Empty()) {
      BuildTerrainMesh(terrain, game.GetScene().terrainWalls, game.GetScene().terrainCutouts,
                       game.GetScene().terrainTunnels, &terrainMesh_, &terrainRaisedMesh_);
      BuildTunnelRoofMesh(game.GetScene().terrainTunnels, &tunnelRoofMesh_);
    }
    terrainKey_ = terrain;
    fovSceneKey_ = 0;
    ++fovMapGeneration_;
  }
  // FovSceneFingerprint / FadeGeometryKey walk every obstacle footprint and
  // deck -- milliseconds per call on a dense city, and this runs per pane
  // per frame. All mutations of that geometry pass through
  // GameLogic::OnWorldChanged, which stamps a process-unique SightRevision,
  // so the hashes are reused until the revision moves.
  if (sceneFingerprintRevision_ != game.SightRevision()) {
    sceneFingerprintRevision_ = game.SightRevision();
    sceneFingerprintValue_ = FovSceneFingerprint(game.GetScene());
  }
  if (!terrain.Empty()) {
    const auto key = sceneFingerprintValue_;
    if (terrainChanged || pavementKey_ != key) {
      BuildPavementMesh(game.GetScene().roads, 0.0f, game.GetScene().terrainTunnels,
                        &terrainRoadMesh_);
      BuildPavementMesh(game.GetScene().sidewalkSurfaces, 0.10f,
                        game.GetScene().terrainTunnels, &terrainSidewalkMesh_);
      BuildTerrainStairMesh(game.GetScene().terrainStairs, &terrainStairMesh_);
      pavementKey_ = key;
    }
  }
  // Building a cone casts thousands of rays. Reuse each unit's geometry
  // while it stands still, invalidating on map contents rather
  // than scene addresses (which can be reused between scenarios).
  const auto sameBox = [](const AABB& a, const AABB& b) {
    return a.min == b.min && a.max == b.max;
  };
  if (terrainChanged || mapHalfExtent != fovKeyMapHalfExtent_ ||
      !std::equal(obstacles.begin(), obstacles.end(), fovKeyObstacles_.begin(),
                  fovKeyObstacles_.end(), [&](const auto& a, const auto& b) {
                    return sameBox(a.bounds, b.bounds);
                  }) ||
      !std::equal(sidewalks.begin(), sidewalks.end(), fovKeySidewalks_.begin(),
                  fovKeySidewalks_.end(), sameBox)) {
    fovConeCache_.clear();
    fovKeyObstacles_ = obstacles;
    fovKeySidewalks_ = sidewalks;
    fovKeyMapHalfExtent_ = mapHalfExtent;
  }
  const bool drawTerrain = !terrain.Empty() && terrainMesh_.HasGeometry();

  // Street fixtures are static and consist of hundreds of tiny cubes in a
  // typical city. Rebuild only when the scene changes, then submit one
  // furniture mesh and one prop mesh per material instead of one draw per
  // cube.
  size_t furnitureIndex = 0;
  bool sameStreetFurniture = true;
  for (const tactics::Obstacle& obstacle : obstacles) {
    if (tactics::IsStreetFixture(obstacle.kind)) {
      sameStreetFurniture &= furnitureIndex < streetFurnitureKey_.size() &&
          obstacle.bounds.min == streetFurnitureKey_[furnitureIndex].bounds.min &&
          obstacle.bounds.max == streetFurnitureKey_[furnitureIndex].bounds.max &&
          obstacle.fixtureModel == streetFurnitureKey_[furnitureIndex].fixtureModel &&
          obstacle.fixtureYaw == streetFurnitureKey_[furnitureIndex].fixtureYaw &&
          obstacle.fixtureBaseY == streetFurnitureKey_[furnitureIndex].fixtureBaseY &&
          obstacle.fixtureRoll == streetFurnitureKey_[furnitureIndex].fixtureRoll;
      ++furnitureIndex;
    }
  }
  sameStreetFurniture &= furnitureIndex == streetFurnitureKey_.size();
  const bool sameStreetProps =
      streetProps.size() == streetPropKey_.size() &&
      std::equal(streetProps.begin(), streetProps.end(), streetPropKey_.begin(),
                 [](const tactics::StreetProp& a, const tactics::StreetProp& b) {
                   return a.kind == b.kind && a.position == b.position && a.yaw == b.yaw &&
                          a.secondaryYaw == b.secondaryYaw;
                 });
  if (!sameStreetFurniture || !sameStreetProps) {
    BuildStreetFixtureMeshes(obstacles, streetProps, &streetFurnitureMesh_,
                             &streetPropDepthMesh_, &streetPropMeshes_);
    streetFurnitureKey_.clear();
    streetFurnitureKey_.reserve(furnitureIndex);
    for (const tactics::Obstacle& obstacle : obstacles) {
      if (tactics::IsStreetFixture(obstacle.kind)) {
        streetFurnitureKey_.push_back(obstacle);
      }
    }
    streetPropKey_ = streetProps;
  }

  // Building massing (visual only), rebuilt when the scene's records change.
  {
    const unsigned long long massingKey = MassingFingerprint(game.GetScene());
    if (massingKey != massingKey_) {
      BuildMassingMesh(game.GetScene(), &massingMesh_);
      massingKey_ = massingKey;
    }
  }
  // A wall piece can break without changing a single opening.
  const auto obstacleKey = ObstacleFingerprint(game.GetScene());
  {
    const auto facadeKey = FacadeFingerprint(game.GetScene()) ^ obstacleKey ^ massingKey_;
    if (facadeKey != facadeKey_) {
      BuildFacadeMesh(game.GetScene(), &facadeMesh_);
      facadeRecessHoles_ = RecessHolesByObstacle(game.GetScene());
      facadeKey_ = facadeKey;
      obstacleKey_ = 0;
    }
  }
  // Building prisms and other obstacles, rebuilt when they (or the facade
  // holes cut into them) change.
  if (obstacleKey != obstacleKey_) {
    BuildObstacleMeshes(game.GetScene(), facadeRecessHoles_, &obstacleMesh_,
                        &obstacleCasterMesh_);
    obstacleKey_ = obstacleKey;
  }
  // Batched walk-surface slabs, rebuilt when the surfaces change.
  {
    const unsigned long long deckKey = DeckFingerprint(game.GetScene());
    if (deckKey != deckKey_) {
      BuildDeckMesh(game.GetScene(), &deckMesh_, &deckCasterMesh_);
      deckKey_ = deckKey;
    }
  }
  const auto& beams = game.GetScene().beams;
  const auto sameBeam = [](const tactics::Beam& a, const tactics::Beam& b) {
    return a.a == b.a && a.b == b.b && a.width == b.width && a.depth == b.depth &&
           a.paint == b.paint && a.obstacle == b.obstacle && a.surface == b.surface;
  };
  if (beams.size() != beamKey_.size() ||
      (!beams.empty() && (beamOwnersKey_ != (deckKey_ ^ obstacleKey_) ||
                          !std::equal(beams.begin(), beams.end(), beamKey_.begin(), sameBeam)))) {
    for (size_t i = 0; i < beamMeshes_.size(); ++i) {
      BuildBeams(game.GetScene(), static_cast<tactics::Beam::Paint>(i), &beamMeshes_[i]);
    }
    beamKey_ = beams;
    beamOwnersKey_ = deckKey_ ^ obstacleKey_;
  }
  // The building whose roof each walk surface is (-1: none), for fading a
  // building as a whole; it depends on both the surfaces and the obstacles.
  if (surfaceBuildingKey_ != (deckKey_ ^ obstacleKey_)) {
    surfaceBuilding_ = RoofBuildings(game.GetScene());
    surfaceBuildingKey_ = deckKey_ ^ obstacleKey_;
  }

  // Fit the light frustum to the camera's current zoom instead of spreading
  // the shadow map over the whole scene. Cap it at the previous whole-map
  // coverage so zoomed-out views retain the same bounds. Its depth range
  // covers the height band of everything that casts (issue #519).
  {
    const float cameraDistance = glm::distance(camera.Position(), camera.target);
    const float orthoHalfExtent = std::min(mapHalfExtent * 1.5f, cameraDistance);
    float casterMinY = 0.0f, casterMaxY = 0.0f;
    const auto include = [&](const LitTriangleMesh& mesh) {
      glm::vec3 lo, hi;
      if (!mesh.Bounds(&lo, &hi)) return;
      casterMinY = std::min(casterMinY, lo.y);
      casterMaxY = std::max(casterMaxY, hi.y);
    };
    for (const LitTriangleMesh* mesh :
         {&terrainMesh_, &terrainRaisedMesh_, &tunnelRoofMesh_, &terrainStairMesh_,
          &obstacleCasterMesh_, &streetFurnitureMesh_, &streetPropDepthMesh_, &massingMesh_,
          &deckMesh_, &debrisMesh_, &treeMesh_}) {
      include(*mesh);
    }
    for (const auto& mesh : beamMeshes_) include(mesh);
    // Figures and planted flags stand on that geometry; ragdolls and
    // thrown figures can briefly rise above it.
    constexpr float kFigureHeadroom = 4.0f;
    casterMaxY += kFigureHeadroom;
    for (const Unit& unit : game.GetScene().units) {
      if (!IsUnitVisibleForRender(unit, team, fogActive, visibility, game.GetScene())) continue;
      casterMinY = std::min(casterMinY, unit.position.y - 1.0f);
      casterMaxY = std::max(casterMaxY, unit.position.y + kFigureHeadroom);
    }
    const SunShadowFit fit = FitSunShadow(lightDir_, camera.target, orthoHalfExtent, casterMinY,
                                          casterMaxY, kShadowMapSize);
    lightSpaceMatrix_ = fit.lightSpace;
    shadowDepthRange_ = fit.depthRange;
    shadowTexelMeters_ = fit.texelMeters;
  }

  // Shadow pass: only casters this team can currently see.
  glDisable(GL_SCISSOR_TEST);
  // Thermal view skips sun shadows unless its shadow sliders bring them back.
  const float thermalShadow =
      debug.thermal ? std::clamp(debug.thermalShadowVisibility, 0.0f, 1.0f) *
                          std::clamp(debug.thermalShadowDarkness, 0.0f, 1.0f)
                    : 0.0f;
  const bool sunShadows = !debug.disableShadows && (!debug.thermal || thermalShadow > 0.0f);
  if (sunShadows) {
    const Frustum lightFrustum(lightSpaceMatrix_);
    const auto inShadowMap = [&](const glm::vec3& min, const glm::vec3& max) {
      return lightFrustum.Intersects(min, max);
    };
    glBindFramebuffer(GL_FRAMEBUFFER, shadowFbo_);
    glViewport(0, 0, kShadowMapSize, kShadowMapSize);
    glClear(GL_DEPTH_BUFFER_BIT);
    depthShader_.Use();
    // Hills cast shadows (into valleys, onto units); the flat ground never
    // could, so flat scenes skip the extra caster exactly as before.
    if (drawTerrain) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      terrainMesh_.DrawVisible(inShadowMap);
      terrainRaisedMesh_.DrawVisible(inShadowMap);
      tunnelRoofMesh_.DrawVisible(inShadowMap);
      terrainStairMesh_.Draw();
    }
    if (obstacleCasterMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      obstacleCasterMesh_.DrawVisible(inShadowMap);
    }
    if (streetFurnitureMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      streetFurnitureMesh_.DrawVisible(inShadowMap);
    }
    if (streetPropDepthMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      streetPropDepthMesh_.DrawVisible(inShadowMap);
    }
    if (massingMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      massingMesh_.DrawVisible(inShadowMap);
    }
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(kDeckShadowSlopeBias, kDeckShadowConstantBias);
    if (deckMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      deckMesh_.DrawVisible(inShadowMap);
    }
    if (deckCasterMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      deckCasterMesh_.DrawVisible(inShadowMap);
    }
    for (const auto& mesh : beamMeshes_) {
      if (!mesh.HasGeometry()) continue;
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      mesh.DrawVisible(inShadowMap);
    }
    glDisable(GL_POLYGON_OFFSET_FILL);
    figureDepthShader_.Use();
    for (const Unit& unit : game.GetScene().units) {
      if (!IsUnitVisibleForRender(unit, team, fogActive, visibility, game.GetScene())) continue;
      DrawUnitDepth(figureDepthShader_, cubeMesh_, sphereMesh_, figureMesh_, lightSpaceMatrix_, unit);
    }
    depthShader_.Use();
    if (debrisHasGeometry_) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      debrisMesh_.Draw();
    }
    DrawPlantedFlagDepth(depthShader_, cubeMesh_, sphereMesh_, lightSpaceMatrix_, game);
    if (!debug.disableTrees && treeMesh_.HasGeometry()) {
      depthShader_.SetMat4("uLightMVP", lightSpaceMatrix_);
      treeMesh_.DrawVisible(inShadowMap);
    }
  }

  // Shadow-map FOV masks: this pane's figures' depth maps (and the free-aim
  // sweep's), re-rendered only where stale, all before the main pass so the
  // pane framebuffer is not switched away from once it is in use.
  ++fovMapClock_;
  // Shot-cone geometry of cones no pane has drawn in a while (plan cleared,
  // round executing) is freed, like idle FOV maps below.
  ++shotConeClock_;
  constexpr unsigned kShotConeIdlePanes = 16;
  for (auto it = shotConeCache_.begin(); it != shotConeCache_.end();) {
    if (it->lastUsed + kShotConeIdlePanes < shotConeClock_) {
      it->surface.Destroy();
      it->receivers.Destroy();
      it = shotConeCache_.erase(it);
    } else {
      ++it;
    }
  }
  std::vector<FovMask> teamFovMasks, otherFovMasks, aimFovMasks, ghostFovMasks;
  const bool planningMoves =
      game.Mode() != InputMode::GameOver && game.Mode() != InputMode::Executing;
  const bool shadowMapFov = fovOverlayMode_ == FovOverlayMode::ShadowMap && !debug.disableFov;
  const bool aimSweep = overlays.aimShooter && overlays.aimShooter->alive && !debug.disableFov;
  // Aim overlays: acid green normally, the thermal HUD green (dark in black-hot) otherwise.
  const glm::vec3 aimColor =
      !debug.thermal ? kAimColor : (debug.thermalBlackHot ? kThermalGreenDark : kThermalGreen);
  if (shadowMapFov || aimSweep || (planningMoves && !debug.disableFov)) {
    // Static receivers/casters for the shadow-map mask, cached per scene.
    const unsigned long long sceneKey = sceneFingerprintValue_;
    if (sceneKey != fovSceneKey_) {
      BuildFovSceneMesh(game.GetScene(), &fovSceneMesh_);
      BuildFovPavementMesh(game.GetScene(), &fovPavementMesh_);
      fovSceneKey_ = sceneKey;
      ++fovMapGeneration_;
    }
    // Free the maps of figures no pane has asked for in a while.
    for (FovMapSlot& slot : fovMaps_) {
      if (slot.lastUsed + kFovMapIdlePanes < fovMapClock_) DestroyFovMaps(&slot);
    }
    fovMaps_.erase(std::remove_if(fovMaps_.begin(), fovMaps_.end(),
                                  [](const FovMapSlot& slot) { return slot.fbo[0] == 0; }),
                   fovMaps_.end());
    if (shadowMapFov) {
      const Team otherTeam = team == Team::Blue ? Team::Red : Team::Blue;
      for (const Unit& unit : game.GetScene().units) {
        if (!unit.alive) continue;
        std::vector<FovMask>* masks = unit.team == team ? &teamFovMasks
                                      : overlays.spectatorFov && unit.team == otherTeam
                                          ? &otherFovMasks
                                          : nullptr;
        if (!masks) continue;
        masks->push_back({AcquireFovMaps(unit, -1, unit.VisualYaw(), drawTerrain, mapHalfExtent),
                          tactics::constants::kShootHalfFovDegrees});
      }
    }
    // Planned moves' ghosts (sector 3): the FOV the figure will have at its
    // destination and final facing, so rotating the ghost swings the cone.
    if (planningMoves && !debug.disableFov) {
      for (const Unit& unit : game.GetScene().units) {
        if (!unit.alive || (!overlays.spectatorFov && unit.team != team)) continue;
        // Every ghost of the chain previews the FOV from its pose: a move's
        // at the destination and final facing, a peek's from its furthest
        // lean, facing the wall it peeks around.
        for (const ChainGhost& g : BuildChainGhosts(game, unit)) {
          ghostFovMasks.push_back({AcquireFovMaps(g.figure, 3, g.figure.facingYaw, drawTerrain,
                                                  mapHalfExtent),
                                   tactics::constants::kShootHalfFovDegrees});
        }
      }
    }
    // Free-aim (issue #129): three 120-degree sectors (each within the two
    // depth maps' reach) tile the full circle around the aiming figure.
    if (aimSweep) {
      const Unit& shooter = *overlays.aimShooter;
      for (int sector = 0; sector < 3; ++sector) {
        aimFovMasks.push_back(
            {AcquireFovMaps(shooter, sector, shooter.facingYaw + glm::radians(120.0f * sector),
                            drawTerrain, mapHalfExtent),
             61.0f});
      }
    }
  }
  glBindFramebuffer(GL_FRAMEBUFFER, targetFramebuffer);

  // Scissor, not just viewport, is required here: glClear() would
  // otherwise clear the whole framebuffer (including other panes'
  // already-drawn rects) regardless of the glViewport rect.
  glEnable(GL_SCISSOR_TEST);
  glViewport(x, y, width, height);
  glScissor(x, y, width, height);
  // Off-map void; the city past a round map's circle fades into it too.
  glm::vec3 voidColor(0.10f, 0.11f, 0.13f);
  const float whiteHotVoid = std::clamp(kWhiteHotVoid + debug.thermalWhiteHotGray, 0.0f, 1.0f);
  if (debug.thermal) {
    // Matches the scene's overall tone: washed-out bright for black-hot
    // (the review's reference footage), dark gray for white-hot.
    voidColor = glm::vec3(debug.thermalBlackHot ? 0.86f : whiteHotVoid);
  }
  glClearColor(voidColor.r, voidColor.g, voidColor.b, 1.0f);
  glClearStencil(0);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);

  const glm::mat4 view = camera.ViewMatrix();
  const glm::mat4 proj =
      camera.ProjectionMatrix(static_cast<float>(width) / static_cast<float>(height));
  const glm::mat4 viewProj = proj * view;
  // The static scene meshes are chunked; skip the chunks off screen.
  const Frustum cameraFrustum(viewProj);
  const auto onScreen = [&](const glm::vec3& min, const glm::vec3& max) {
    return cameraFrustum.Intersects(min, max);
  };

  // Only opaque, visible geometry contributes to AO. Faded buildings are
  // blended afterward, so they cannot leave opaque contact shadows over
  // the figures and paths the see-through pass is meant to reveal.
  // NPR on its own replaces the lit look; with the AO (thermal) view on it
  // layers screen-space outlines over that view instead.
  const bool npr = debug.npr && !debug.thermal;
  const bool shade = debug.thermal || debug.npr;
  const bool postProcess = shade || debug.diorama;
  const bool captured = postProcess && thermalOcclusion_.Begin(
      width, height, npr ? glm::vec3(0.10f) : voidColor, debug.diorama, shade);
  // AO/NPR need the shaded composite; a diorama-only capture does not.
  const bool thermalAo = captured && shade;
  if (postProcess && !captured) {
    glBindFramebuffer(GL_FRAMEBUFFER, targetFramebuffer);
    glViewport(x, y, width, height);
    glScissor(x, y, width, height);
  }

  // Issue #136 camera-occlusion see-through: per frame, raycast from the
  // camera to every point the player needs to see (own figures, movement
  // frontier, move paths/ghosts, sighting ghosts) and mark each obstacle,
  // deck slab or massing detail actually crossing a sightline. Marked
  // occluders are skipped by the opaque pass below and re-drawn translucent
  // after the figures.
  const auto& walkSurfaces = game.GetScene().walkSurfaces;
  const auto& massing = game.GetScene().massing;
  std::vector<char> fadeObstacle(obstacles.size(), 0);
  std::vector<char> fadeSurface(walkSurfaces.size(), 0);
  std::vector<char> fadeMassing(massing.size(), 0);
  std::vector<char> fadeBuilding;
  // Debris chunks (debrisChunks_) that block a sightline. Each chunk fades
  // on its own: a chunk is not part of any building group.
  std::vector<char> fadeChunk(debrisChunks_.size(), 0);
  // Surfaces that themselves cross a sightline (before the building and
  // overpass grouping below): a faded building's floors keep the shell
  // opacity where they hide a probe, see kInteriorFadeOpacity.
  std::vector<char> directSurface(walkSurfaces.size(), 0);
  // Enterable buildings that fade only because they block the view: drawn as
  // a plain translucent solid, no interior. A faded enterable building keeps
  // its interior view only while a figure (own, or a visible opponent) is
  // inside, or the movement frontier, a path or a plan runs through it.
  std::vector<char> plainBuilding;
  bool anyFaded = false;
  FadeLevels& fadeLevels = fadeLevels_[team == tactics::Team::Blue ? 0 : 1];
  float maxFadeLevel = 0.0f;  // Most-faded occluder, for the shared outline ink.
  uint64_t fadeGeometryKey = 0;
  if (!debug.disableOcclusionFade) {
    const tactics::Scene& scene = game.GetScene();
    // Roofs the player's figures stand on (issue #160 review): a figure on a
    // walkable roof sees its own rooftop -- parapet, bulkhead -- right next
    // to it, and any of those hiding a corner of its body used to fade the
    // whole building down to the street. Those rooftop parts now fade on
    // their own (below) and the building stays solid under the figure.
    std::vector<char> roofHeld(scene.buildings.size(), 0);
    for (const Unit& unit : scene.units) {
      if (!overlays.spectatorFov && unit.team != team) continue;
      const int b = tactics::BuildingRoofUnder(scene, unit.position);
      if (b >= 0) roofHeld[b] = 1;
    }
    std::vector<glm::vec3> probes = CollectSeeThroughProbes(game, team, fogActive, overlays);
    std::vector<char> engagedBuilding = BuildingsContainingPoints(game.GetScene(), probes);
    // Issue #461: once something the pane must show lies inside a held
    // building's storeys (the movement frontier down the hatch, a path or a
    // figure in there), the building fades as a whole, roof included, like
    // any engaged building; only its rooftop-only hits stay local.
    for (size_t b = 0; b < roofHeld.size(); ++b) {
      if (engagedBuilding[b]) roofHeld[b] = 0;
    }
    {
      std::vector<glm::vec3> opponents;
      for (const Unit& unit : game.GetScene().units) {
        if (!unit.alive || unit.team == team) continue;
        if (!IsUnitVisibleForRender(unit, team, fogActive, visibility, game.GetScene())) continue;
        opponents.push_back(unit.position + glm::vec3(0.0f, 0.3f, 0.0f));
        opponents.push_back(unit.EyePosition());
      }
      const std::vector<char> byOpponent = BuildingsContainingPoints(game.GetScene(), opponents);
      for (size_t b = 0; b < engagedBuilding.size(); ++b) engagedBuilding[b] |= byOpponent[b];
    }
    const glm::vec3 cameraPos = camera.Position();
    if (fadeKeyRevision_ != game.SightRevision()) {
      fadeKeyRevision_ = game.SightRevision();
      fadeKeyValue_ = FadeGeometryKey(game.GetScene());
    }
    const uint64_t geometryKey = fadeKeyValue_;
    fadeGeometryKey = geometryKey;
    FadeCache& fadeCache = fadeCache_[team == tactics::Team::Blue ? 0 : 1];
    if (fadeCache.valid && fadeCache.cameraPos == cameraPos &&
        fadeCache.geometryKey == geometryKey && fadeCache.probes == probes &&
        fadeCache.roofHeld == roofHeld &&
        fadeCache.debrisGeneration == debrisGeneration_) {
      fadeObstacle = fadeCache.fadeObstacle;
      fadeSurface = fadeCache.fadeSurface;
      fadeMassing = fadeCache.fadeMassing;
      fadeBuilding = fadeCache.fadeBuilding;
      directSurface = fadeCache.directSurface;
      fadeChunk = fadeCache.fadeChunk;
      anyFaded = fadeCache.anyFaded;
    } else {
      struct ProbeRay {
        glm::vec3 direction;
        float length;
        float azimuth;  // atan2(direction.z, direction.x).
      };
      std::vector<ProbeRay> rays;
      rays.reserve(probes.size());
      for (const glm::vec3& probe : probes) {
        const glm::vec3 segment = probe - cameraPos;
        const float length = glm::length(segment);
        if (length > 1e-4f) {
          const glm::vec3 direction = segment / length;
          rays.push_back({direction, length, std::atan2(direction.z, direction.x)});
        }
      }
      // Angular broadphase (issue #256): with the frontier open there are
      // hundreds of probes, and testing every occluder against every ray is
      // O(rays x occluders). Sorted by azimuth, an occluder only tests the
      // rays inside its XZ angular span as seen from the camera; a crossing
      // ray's hit lies in the occluder's bounding circle, hence inside that
      // span, so the pruning cannot change any result.
      std::sort(rays.begin(), rays.end(),
                [](const ProbeRay& a, const ProbeRay& b) { return a.azimuth < b.azimuth; });
      std::vector<float> rayAzimuths;
      rayAzimuths.reserve(rays.size());
      for (const ProbeRay& ray : rays) rayAzimuths.push_back(ray.azimuth);
      const glm::vec2 cameraXZ(cameraPos.x, cameraPos.z);
      const auto anyRayHits = [&](const glm::vec2& center, float radius, const auto& test) {
        const glm::vec2 toCenter = center - cameraXZ;
        const float distance = glm::length(toCenter);
        // Padding absorbs float error at the span ends; camera over the
        // occluder tests every ray (its span is the whole circle).
        const float padded = radius + 0.05f;
        if (distance <= padded) {
          for (const ProbeRay& ray : rays) {
            if (test(ray)) return true;
          }
          return false;
        }
        const float halfSpan = std::asin(std::min(1.0f, padded / distance));
        const float centerAzimuth = std::atan2(toCenter.y, toCenter.x);
        const auto scan = [&](float lo, float hi) {
          const size_t begin =
              std::lower_bound(rayAzimuths.begin(), rayAzimuths.end(), lo) - rayAzimuths.begin();
          const size_t end =
              std::upper_bound(rayAzimuths.begin(), rayAzimuths.end(), hi) - rayAzimuths.begin();
          for (size_t r = begin; r < end; ++r) {
            if (test(rays[r])) return true;
          }
          return false;
        };
        constexpr float kPi = 3.14159265358979f;
        const float lo = centerAzimuth - halfSpan;
        const float hi = centerAzimuth + halfSpan;
        if (lo < -kPi) return scan(lo + 2.0f * kPi, kPi) || scan(-kPi, hi);
        if (hi > kPi) return scan(lo, kPi) || scan(-kPi, hi - 2.0f * kPi);
        return scan(lo, hi);
      };
      // Same endpoint handling as LineOfSightClear: a hit at (or essentially
      // at) the probe itself does not count, so a figure hugging a wall does
      // not fade that wall.
      constexpr float kEndpointEpsilon = 1e-2f;
      const auto crossesProbeRay = [&](const tactics::Obstacle& obstacle) {
        // Bounding circle over both the footprint and the bounds: hits are
        // clipped by the footprint in XZ, but fall back to bounds corners.
        glm::vec2 lo(obstacle.bounds.min.x, obstacle.bounds.min.z);
        glm::vec2 hi(obstacle.bounds.max.x, obstacle.bounds.max.z);
        for (const glm::vec2& p : obstacle.footprint) {
          lo = glm::min(lo, p);
          hi = glm::max(hi, p);
        }
        return anyRayHits(0.5f * (lo + hi), 0.5f * glm::length(hi - lo), [&](const ProbeRay& ray) {
          float t = 0.0f;
          return tactics::RayIntersectsObstacle(cameraPos, ray.direction, obstacle, &t) &&
                 t > kEndpointEpsilon && t < ray.length - kEndpointEpsilon;
        });
      };
      for (size_t i = 0; i < obstacles.size(); ++i) {
        // Post-sized furniture is too small to hide a useful target and is kept
        // in one static render batch below.
        if (obstacles[i].navOnly || obstacles[i].dead ||
            tactics::IsStreetFixture(obstacles[i].kind)) {
          continue;
        }
        // Settled chunks are drawn (and faded) per chunk below, from their
        // posed prisms, not as the rubble obstacle's vertical envelope.
        if (obstacles[i].kind == tactics::ObstacleKind::Rubble) continue;
        if (crossesProbeRay(obstacles[i])) {
          fadeObstacle[i] = 1;
          anyFaded = true;
        }
      }
      for (size_t i = 0; i < walkSurfaces.size(); ++i) {
        const tactics::WalkSurface& surface = walkSurfaces[i];
        if (surface.dead || surface.vertices.size() < 3) continue;  // Never intersected.
        glm::vec2 lo(surface.vertices[0].x, surface.vertices[0].z);
        glm::vec2 hi = lo;
        for (const glm::vec3& v : surface.vertices) {
          lo = glm::min(lo, glm::vec2(v.x, v.z));
          hi = glm::max(hi, glm::vec2(v.x, v.z));
        }
        const bool crossed =
            anyRayHits(0.5f * (lo + hi), 0.5f * glm::length(hi - lo), [&](const ProbeRay& ray) {
              float t = 0.0f;
              return tactics::RayIntersectsWalkSurface(cameraPos, ray.direction, surface,
                                                       kDeckThickness, &t) &&
                     t > kEndpointEpsilon && t < ray.length - kEndpointEpsilon;
            });
        if (crossed) {
          fadeSurface[i] = 1;
          anyFaded = true;
        }
      }
      directSurface = fadeSurface;
      // Rails, pier caps and building massing can occlude a probe even when
      // the slab/prism they belong to does not. Test the same conservative
      // sight prisms used by gameplay LOS so those hits trigger group fading.
      for (size_t i = 0; i < massing.size(); ++i) {
        const tactics::MassingDetail& d = massing[i];
        if (d.dead || d.footprint.size() < 3 || d.y1 <= d.y0) continue;
        // Issue #514: a parapet around a held roof (see roofHeld) never fades
        // on its own. It is a waist-high wall right beside the figures up
        // there: one leaning on it (an attack position) or standing behind it
        // always has its low body probes hidden by it from outside, which
        // used to cut a see-through hole where the figure rests its elbows.
        // The figure's head and torso stay above it; the parapet still fades
        // with its building when the building as a whole must (below).
        if (d.kind == tactics::MassingDetail::Kind::Parapet && d.building >= 0 &&
            d.building < static_cast<int>(roofHeld.size()) && roofHeld[d.building]) {
          continue;
        }
        tactics::Obstacle prism;
        prism.footprint = d.footprint;
        prism.bounds.min = glm::vec3(std::numeric_limits<float>::infinity(), d.y0,
                                    std::numeric_limits<float>::infinity());
        prism.bounds.max = glm::vec3(-std::numeric_limits<float>::infinity(), d.y1,
                                    -std::numeric_limits<float>::infinity());
        for (const glm::vec2& p : d.footprint) {
          prism.bounds.min.x = std::min(prism.bounds.min.x, p.x);
          prism.bounds.max.x = std::max(prism.bounds.max.x, p.x);
          prism.bounds.min.z = std::min(prism.bounds.min.z, p.y);
          prism.bounds.max.z = std::max(prism.bounds.max.z, p.y);
        }
        if (crossesProbeRay(prism)) {
          fadeMassing[i] = 1;
          anyFaded = true;
        }
      }
      // Debris chunks: each one is its own occluder. Broadphase by the
      // chunk's bounding circle, then its AABB (slab test) and posed
      // triangles, so a chunk fades only where it really crosses a sightline.
      for (size_t c = 0; c < debrisChunks_.size(); ++c) {
        const DebrisChunk& chunk = debrisChunks_[c];
        const glm::vec2 lo(chunk.min.x, chunk.min.z), hi(chunk.max.x, chunk.max.z);
        const bool crossed =
            anyRayHits(0.5f * (lo + hi), 0.5f * glm::length(hi - lo), [&](const ProbeRay& ray) {
              const float tMax = ray.length - kEndpointEpsilon;
              float t0 = kEndpointEpsilon, t1 = tMax;
              for (int axis = 0; axis < 3; ++axis) {
                if (std::fabs(ray.direction[axis]) < 1e-8f) {
                  if (cameraPos[axis] < chunk.min[axis] || cameraPos[axis] > chunk.max[axis]) {
                    return false;
                  }
                  continue;
                }
                float a = (chunk.min[axis] - cameraPos[axis]) / ray.direction[axis];
                float b = (chunk.max[axis] - cameraPos[axis]) / ray.direction[axis];
                if (a > b) std::swap(a, b);
                t0 = std::max(t0, a);
                t1 = std::min(t1, b);
                if (t0 > t1) return false;
              }
              for (size_t k = 0; k + 2 < chunk.indices.size(); k += 3) {
                const glm::vec3& p0 = chunk.vertices[chunk.indices[k]].pos;
                const glm::vec3 e1 = chunk.vertices[chunk.indices[k + 1]].pos - p0;
                const glm::vec3 e2 = chunk.vertices[chunk.indices[k + 2]].pos - p0;
                const glm::vec3 pv = glm::cross(ray.direction, e2);
                const float det = glm::dot(e1, pv);
                if (std::fabs(det) < 1e-9f) continue;
                const float inv = 1.0f / det;
                const glm::vec3 tv = cameraPos - p0;
                const float u = glm::dot(tv, pv) * inv;
                if (u < 0.0f || u > 1.0f) continue;
                const glm::vec3 qv = glm::cross(tv, e1);
                const float v = glm::dot(ray.direction, qv) * inv;
                if (v < 0.0f || u + v > 1.0f) continue;
                const float t = glm::dot(e2, qv) * inv;
                if (t > kEndpointEpsilon && t < tMax) return true;
              }
              return false;
            });
        if (crossed) {
          fadeChunk[c] = 1;
          anyFaded = true;
        }
      }
      // A building fades as a whole: if any part of it (either prism, its roof
      // slab, massing detail) blocks a sightline, all of it goes see-through
      // together.
      const std::vector<int>& surfaceBuilding = surfaceBuilding_;
      fadeBuilding.assign(game.GetScene().buildings.size(), 0);
      const auto markBuilding = [&](int b) {
        if (b >= 0 && b < static_cast<int>(fadeBuilding.size())) fadeBuilding[b] = 1;
      };
      // A part standing on a held roof (see roofHeld) fades alone.
      const auto rooftopPart = [&](int b, float minY) {
        return b >= 0 && b < static_cast<int>(roofHeld.size()) && roofHeld[b] &&
               minY >= tactics::RoofSlabTop(scene, scene.buildings[b]) - 0.1f;
      };
      for (size_t i = 0; i < obstacles.size(); ++i) {
        if (fadeObstacle[i] && !rooftopPart(obstacles[i].building, obstacles[i].bounds.min.y)) {
          markBuilding(obstacles[i].building);
        }
      }
      for (size_t i = 0; i < walkSurfaces.size(); ++i) {
        if (!fadeSurface[i]) continue;
        float minY = std::numeric_limits<float>::infinity();
        for (const glm::vec3& v : walkSurfaces[i].vertices) minY = std::min(minY, v.y);
        if (!rooftopPart(surfaceBuilding[i], minY)) markBuilding(surfaceBuilding[i]);
      }
      for (size_t i = 0; i < massing.size(); ++i) {
        if (fadeMassing[i] && !rooftopPart(massing[i].building, massing[i].y0)) {
          markBuilding(massing[i].building);
        }
      }
      // Only what still stands joins the group: a part a blast removed is
      // gone from the picture, so it must not fade (or draw) as a silhouette.
      for (size_t i = 0; i < obstacles.size(); ++i) {
        const int b = obstacles[i].building;
        if (obstacles[i].dead || obstacles[i].kind == tactics::ObstacleKind::Rubble) continue;
        if (b >= 0 && b < static_cast<int>(fadeBuilding.size()) && fadeBuilding[b]) {
          fadeObstacle[i] = 1;
          anyFaded = true;
        }
      }
      for (size_t i = 0; i < walkSurfaces.size(); ++i) {
        const int b = surfaceBuilding[i];
        if (walkSurfaces[i].dead) continue;
        if (b >= 0 && b < static_cast<int>(fadeBuilding.size()) && fadeBuilding[b]) {
          fadeSurface[i] = 1;
          anyFaded = true;
        }
      }
      for (size_t i = 0; i < massing.size(); ++i) {
        const int b = massing[i].building;
        if (massing[i].dead) continue;
        if (b >= 0 && b < static_cast<int>(fadeBuilding.size()) && fadeBuilding[b]) {
          fadeMassing[i] = 1;
          anyFaded = true;
        }
      }

      // The highway is one visual structure. A hit on any slab, deck rail,
      // pier cap, column or footing fades every part, like a building group.
      bool fadeOverpass = false;
      for (size_t i = 0; i < obstacles.size(); ++i) {
        fadeOverpass |= fadeObstacle[i] && obstacles[i].kind == tactics::ObstacleKind::Pier;
      }
      for (size_t i = 0; i < walkSurfaces.size(); ++i) {
        fadeOverpass |= fadeSurface[i] && walkSurfaces[i].overpass;
      }
      const auto overpassDetail = [](const tactics::MassingDetail& d) {
        return d.kind == tactics::MassingDetail::Kind::PierCap ||
               d.kind == tactics::MassingDetail::Kind::DeckRail;
      };
      for (size_t i = 0; i < massing.size(); ++i) {
        fadeOverpass |= fadeMassing[i] && overpassDetail(massing[i]);
      }
      if (fadeOverpass) {
        for (size_t i = 0; i < obstacles.size(); ++i) {
          if (obstacles[i].kind == tactics::ObstacleKind::Pier && !obstacles[i].dead) {
            fadeObstacle[i] = 1;
          }
        }
        for (size_t i = 0; i < walkSurfaces.size(); ++i) {
          if (walkSurfaces[i].overpass && !walkSurfaces[i].dead) fadeSurface[i] = 1;
        }
        for (size_t i = 0; i < massing.size(); ++i) {
          if (overpassDetail(massing[i]) && !massing[i].dead) fadeMassing[i] = 1;
        }
        anyFaded = true;
      }
      fadeCache.valid = true;
      fadeCache.cameraPos = cameraPos;
      fadeCache.geometryKey = geometryKey;
      fadeCache.probes = std::move(probes);
      fadeCache.roofHeld = roofHeld;
      fadeCache.fadeObstacle = fadeObstacle;
      fadeCache.fadeSurface = fadeSurface;
      fadeCache.fadeMassing = fadeMassing;
      fadeCache.fadeBuilding = fadeBuilding;
      fadeCache.directSurface = directSurface;
      fadeCache.fadeChunk = fadeChunk;
      fadeCache.debrisGeneration = debrisGeneration_;
      fadeCache.anyFaded = anyFaded;
    }
    // Issue #405: ease the target flags into per-occluder levels. Anything
    // with level > 0 counts as faded from here on (skipped by the opaque pass
    // and re-drawn translucent at its eased opacity).
    {
      const auto now = std::chrono::steady_clock::now();
      // Clamped so a stall does not skip the animation; the first frame (or
      // a geometry change, via the size check) snaps to the target.
      const float step =
          fadeLevels.valid && debug.animateOcclusionFade
              ? (debug.occlusionFadeFixedStepSeconds > 0.0f
                     ? debug.occlusionFadeFixedStepSeconds
                     : std::min(std::chrono::duration<float>(now - fadeLevels.last).count(),
                                0.1f)) /
                    kFadeSeconds
              : 1.0f;
      fadeLevels.last = now;
      fadeLevels.valid = true;
      const auto advance = [&](std::vector<float>& level, std::vector<char>& flags) {
        const bool snap = level.size() != flags.size();
        if (snap) level.assign(flags.size(), 0.0f);
        for (size_t i = 0; i < flags.size(); ++i) {
          const float target = flags[i] ? 1.0f : 0.0f;
          if (snap) {
            level[i] = target;
          } else if (level[i] < target) {
            level[i] = std::min(level[i] + step, target);
          } else {
            level[i] = std::max(level[i] - step, target);
          }
          flags[i] = level[i] > 0.0f ? 1 : 0;
        }
      };
      advance(fadeLevels.obstacle, fadeObstacle);
      advance(fadeLevels.surface, fadeSurface);
      advance(fadeLevels.massing, fadeMassing);
      advance(fadeLevels.building, fadeBuilding);
      advance(fadeLevels.chunk, fadeChunk);
      anyFaded = false;
      for (const auto* flags : {&fadeObstacle, &fadeSurface, &fadeMassing, &fadeBuilding,
                                &fadeChunk}) {
        for (const char f : *flags) anyFaded |= f != 0;
      }
      for (const auto* level : {&fadeLevels.obstacle, &fadeLevels.surface, &fadeLevels.massing,
                                &fadeLevels.building, &fadeLevels.chunk}) {
        for (const float l : *level) maxFadeLevel = std::max(maxFadeLevel, l);
      }
    }
    plainBuilding.assign(fadeBuilding.size(), 0);
    for (size_t b = 0; b < fadeBuilding.size(); ++b) {
      plainBuilding[b] = fadeBuilding[b] && game.GetScene().buildings[b].enterable &&
                         !engagedBuilding[b];
    }
    plainBuilding_[team == tactics::Team::Blue ? 0 : 1] = plainBuilding;
  }

  // Thermal view only restyles the world: gameplay overlays (selection,
  // paths, ropes, FOV, cones) keep their in-game colors on top of it.
  // Uniform values stick to each program across Use() switches, so setting
  // them once per pane covers all later draws.
  const bool nprActive = npr && captured;
  const auto bindLighting = [&](const Shader& shader) {
    shader.Use();
    shader.SetVec3("uLightDir", lightDir_);
    shader.SetVec3("uViewPos", camera.Position());
    shader.SetInt("uShadowMap", 0);
    shader.SetInt("uDisableShadows", sunShadows ? 0 : 1);
    shader.SetFloat("uShadowDepthRange", shadowDepthRange_);
    shader.SetFloat("uShadowTexelMeters", shadowTexelMeters_);
    shader.SetInt("uMonochrome", debug.monochrome ? 1 : 0);
    shader.SetInt("uThermal", debug.thermal ? 1 : 0);
    shader.SetInt("uNpr", nprActive ? 1 : 0);
    shader.SetInt("uCelBands", std::clamp(debug.nprSettings.celBands, 2, 16));
    shader.SetFloat("uCelSoftness", std::clamp(debug.nprSettings.celSoftness, 0.0f, 1.0f));
    // Both lit programs declare these; left on unit 0 they would collide with
    // the shadow sampler.
    shader.SetInt("uCrossfadeDepth", static_cast<int>(kCrossfadeDepthUnit));
    shader.SetInt("uCrossfadeColor", static_cast<int>(kCrossfadeColorUnit));
  };
  bindLighting(litShader_);
  litShader_.SetInt("uThermalBlackHot", debug.thermalBlackHot ? 1 : 0);
  litShader_.SetFloat("uThermalShadow", sunShadows ? thermalShadow : 0.0f);
  // Soft-lighting look (PR #448 follow-up): hemisphere ambient uniforms,
  // premultiplied by the ambient intensity. The capture pass writes the
  // per-pixel ambient fraction to alpha (for the composite's ambient-only
  // AO) only while rendering into the AO G-buffer; the see-through redraw
  // later flips uAmbientAlphaOut off, alpha being its fade opacity there.
  const LightingSettings& lighting = debug.lighting;
  // Soft block-edge bevel (issue #448), in both the normal and the thermal
  // paths: radius in world metres, constant whatever the block's scale.
  // Radius 0 (or the flag off) keeps the legacy hard edges bit-exactly.
  const bool bevel = lighting.bevel && lighting.bevelStrength > 0.0f;
  litShader_.SetFloat("uBevelRadius",
                      bevel ? std::clamp(lighting.bevelRadius, 0.0f, 0.25f) : 0.0f);
  litShader_.SetFloat("uBevelStrength", bevel ? std::min(lighting.bevelStrength, 1.0f) : 0.0f);
  const bool softLighting = debug.thermal && lighting.hemisphere;
  litShader_.SetInt("uHemisphere", softLighting ? 1 : 0);
  if (softLighting) {
    // Normalised so a fully sunlit, sky-facing surface gets exactly its
    // albedo brightness: the hemisphere look keeps each profile's tuned
    // tonal ceiling (clay stays clay-bright, Dark mode stays dark), and
    // the ambient/sun sliders shape the shade depth and hue rather than
    // re-exposing the whole image -- that's the exposure slider's job.
    const float ambientIntensity = std::max(lighting.ambientIntensity, 0.0f);
    glm::vec3 skyAmbient = lighting.skyColor * ambientIntensity;
    glm::vec3 groundAmbient = lighting.groundColor * ambientIntensity;
    float sunIntensity = std::max(lighting.sunIntensity, 0.0f);
    const glm::vec3 lumWeights(0.299f, 0.587f, 0.114f);
    const float ceiling = glm::dot(skyAmbient, lumWeights) +
                          sunIntensity * glm::dot(glm::vec3(1.0f, 0.97f, 0.92f), lumWeights);
    if (ceiling > 1e-4f) {
      skyAmbient /= ceiling;
      groundAmbient /= ceiling;
      sunIntensity /= ceiling;
    }
    litShader_.SetVec3("uSkyAmbient", skyAmbient);
    litShader_.SetVec3("uGroundAmbient", groundAmbient);
    litShader_.SetFloat("uSunIntensity", sunIntensity);
    litShader_.SetFloat("uAlbedoVariation", std::clamp(lighting.albedoVariation, 0.0f, 1.0f));
  }
  litShader_.SetInt("uAmbientAlphaOut", softLighting && thermalAo ? 1 : 0);
  litShader_.SetVec2("uSceneTone", glm::vec2(1.0f, 1.0f));
  litShader_.SetVec2("uWhiteHotTone", glm::vec2(debug.thermalWhiteHotGray,
                                                std::max(debug.thermalWhiteHotContrast, 0.0f)));
  litShader_.SetInt("uCrossfadeNearest", 0);
  litShader_.SetInt("uCrossfadeSample", 0);
  SetCrossfadeOverlay(false, x, y);
  litShader_.Use();
  // Issue #398: the round map's boundary line and the haze past it
  // (figures excepted, below).
  const glm::vec3 boundaryLine(game.GetScene().mapRadius, kBoundaryLineHalfWidth,
                               kBoundaryHazeDepth);
  litShader_.SetVec3("uBoundary", boundaryLine);
  litShader_.SetVec3("uHazeColor", voidColor);
  thermalOcclusion_.SetHaze(game.GetScene().mapRadius, kBoundaryHazeDepth);
  // Last material set, so a deferred crossfade draw (below) can restore it.
  ThermalMaterial currentThermalMaterial = ThermalMaterial::Building;
  const auto thermalMaterial = [&](ThermalMaterial material) {
    currentThermalMaterial = material;
    if (debug.thermal || nprActive) {
      litShader_.SetInt("uThermalMaterial", static_cast<int>(material));
    }
  };
  glActiveTexture(GL_TEXTURE0);
  glBindTexture(GL_TEXTURE_2D, shadowDepthTex_);

  // Tunnel roofs and the paving on them are grouped by the roof's walk-surface
  // index (-1 for paving elsewhere); a roof crossed by a sightline to a figure
  // or frontier in the tunnel is left out of the opaque pass and blended back
  // in after the figures (issue #156).
  const std::function<bool(int)> skipFadedRoofGroup =
      anyFaded ? std::function<bool(int)>([&](int i) { return i >= 0 && fadeSurface[i] != 0; })
               : std::function<bool(int)>();
  // Issue #405 endpoint smoothing: easing the translucent re-draw's opacity
  // is not enough on its own -- the moment a piece's fade level leaves 0 it
  // is dropped from the opaque pass, so its real look (window cuts, facade
  // relief, received shadows, and everything the depth buffer hid behind
  // it) would swap for the translucent prism in a single frame, and swap
  // back just as sharply when the level returned to 0. A transitioning
  // piece (0 < level < 1) is therefore recorded here and re-drawn opaque
  // after the see-through pass, alpha-blended at 1 - eased level over the
  // translucent result (see the crossfade there), so the two looks
  // cross-fade per pixel and both ends of the transition match the steady
  // states exactly.
  struct FadeTransition {
    float fade;  // Eased level: the translucent look's share.
    ThermalMaterial material;
    std::function<void(float alpha)> draw;  // Opaque re-draw at this alpha.
  };
  std::vector<FadeTransition> fadeTransitions;
  bool crossfadeComposited = false;  // AO view: crossfadeColorTex_ is this pane's.
  const auto drawFadeTransitions = [&](const LitTriangleMesh& mesh, const glm::vec4& color,
                                       size_t groupCount,
                                       const std::function<float(int)>& levelOf) {
    if (debug.disableOcclusionFade || !mesh.HasGeometry()) return;
    // Pieces that started their transition together share one level, so one
    // draw per distinct value (almost always a single one).
    std::vector<float> fades;
    for (size_t g = 0; g < groupCount; ++g) {
      const float level = levelOf(static_cast<int>(g));
      if (level <= 0.0f || level >= 1.0f) continue;
      const float fade = EasedFadeLevel(level);
      if (std::find(fades.begin(), fades.end(), fade) == fades.end()) fades.push_back(fade);
    }
    for (const float fade : fades) {
      fadeTransitions.push_back(
          {fade, currentThermalMaterial, [&, meshPtr = &mesh, color, levelOf, fade](float alpha) {
             DrawLitVisible(litShader_, *meshPtr, viewProj, lightSpaceMatrix_,
                            glm::vec4(glm::vec3(color), alpha), onScreen, [&](int g) {
                              const float level = levelOf(g);
                              return level <= 0.0f || level >= 1.0f ||
                                     EasedFadeLevel(level) != fade;
                            });
           }});
    }
  };
  const auto surfaceFadeLevel = [&](int i) {
    return i >= 0 && i < static_cast<int>(fadeLevels.surface.size()) ? fadeLevels.surface[i]
                                                                     : 0.0f;
  };
  const auto obstacleFadeLevel = [&](int i) {
    return i >= 0 && i < static_cast<int>(fadeLevels.obstacle.size()) ? fadeLevels.obstacle[i]
                                                                      : 0.0f;
  };
  if (drawTerrain) {
    // Retaining-wall tops coincide with the high pad. Bias the terrain
    // behind the solid geometry to keep their shared edge free of z-fighting.
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.0f, 1.0f);
    // Earthy green-brown so the hills read as terrain rather than factory
    // floor; a city with levels is concrete throughout, base ground, raised
    // tiers, cliff faces and stairs alike, like its decks.
    const bool city = !game.GetScene().roads.empty();
    thermalMaterial(city ? ThermalMaterial::Concrete : ThermalMaterial::Ground);
    DrawLitVisible(litShader_, terrainMesh_, viewProj, lightSpaceMatrix_,
                   city ? glm::vec4(kDeckColor, 1.0f) : glm::vec4(0.30f, 0.36f, 0.22f, 1.0f),
                   onScreen);
    thermalMaterial(ThermalMaterial::Concrete);
    DrawLitVisible(litShader_, terrainRaisedMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kDeckColor, 1.0f), onScreen);
    if (tunnelRoofMesh_.HasGeometry()) {
      DrawLitVisible(litShader_, tunnelRoofMesh_, viewProj, lightSpaceMatrix_,
                     glm::vec4(kDeckColor, 1.0f), onScreen, skipFadedRoofGroup);
      drawFadeTransitions(tunnelRoofMesh_, glm::vec4(kDeckColor, 1.0f), walkSurfaces.size(),
                          surfaceFadeLevel);
    }
    DrawLitModel(litShader_, terrainStairMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                 glm::vec4(kDeckColor, 1.0f));
    glDisable(GL_POLYGON_OFFSET_FILL);
  } else {
    thermalMaterial(ThermalMaterial::Ground);
    const bool water = game.GetScene().water;
    const float extent = water ? 440.f : mapHalfExtent;
    if (water) litShader_.SetInt("uWater", 1);
    DrawBoxLit(litShader_, cubeMesh_, viewProj, lightSpaceMatrix_,
               glm::vec3(-extent, -0.05f, -extent), glm::vec3(extent * 2, 0.05f, extent * 2),
               water ? glm::vec4(0.035f, 0.24f, 0.32f, 1) : glm::vec4(0.16f, 0.18f, 0.20f, 1));
    if (water) litShader_.SetInt("uWater", 0);
  }

  thermalMaterial(ThermalMaterial::Concrete);
  for (const AABB& slab : game.GetScene().sidewalks) {
    DrawBoxLit(litShader_, cubeMesh_, viewProj, lightSpaceMatrix_, slab.min, slab.max - slab.min,
               glm::vec4(0.36f, 0.37f, 0.39f, 1.0f));
  }

  if (drawTerrain) {
    DrawLitVisible(litShader_, terrainSidewalkMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(0.36f, 0.37f, 0.39f, 1.0f), onScreen, skipFadedRoofGroup);
    drawFadeTransitions(terrainSidewalkMesh_, glm::vec4(0.36f, 0.37f, 0.39f, 1.0f),
                        walkSurfaces.size(), surfaceFadeLevel);
    thermalMaterial(ThermalMaterial::Asphalt);
    DrawLitVisible(litShader_, terrainRoadMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(0.13f, 0.14f, 0.16f, 1.0f), onScreen, skipFadedRoofGroup);
    drawFadeTransitions(terrainRoadMesh_, glm::vec4(0.13f, 0.14f, 0.16f, 1.0f),
                        walkSurfaces.size(), surfaceFadeLevel);
  }
  thermalMaterial(ThermalMaterial::Concrete);
  for (const tactics::RoadSurface& sidewalk : game.GetScene().sidewalkSurfaces) {
    if (drawTerrain) break;
    BuildSurfacePatch(sidewalk.vertices, 0.10f, &geometryMesh_);
    DrawLitModel(litShader_, geometryMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                 glm::vec4(0.36f, 0.37f, 0.39f, 1.0f));
  }

  thermalMaterial(ThermalMaterial::Asphalt);
  for (const tactics::RoadSurface& road : game.GetScene().roads) {
    if (drawTerrain) break;
    BuildSurfacePatch(road.vertices, 0.0f, &geometryMesh_);
    DrawLitModel(litShader_, geometryMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                 glm::vec4(0.13f, 0.14f, 0.16f, 1.0f));
  }

  // Issues #397/#398: the simplified continuation of the generated city past
  // the playable square, drawn through this same lit pipeline with the same
  // colors and thermal materials as the playable map. No FoV and no shadow
  // casting; the shadow frustum covers the playable square, so outside it
  // the lit shader reads unshadowed.
  if (debug.distantCity && !game.GetScene().distantCity.empty()) {
    if (game.GetScene().distantCity != distantCityKey_) {
      BuildDistantCityMeshes(game.GetScene().distantCity, distantCityMeshes_);
      distantCityKey_ = game.GetScene().distantCity;
    }
    const auto drawKind = [&](tactics::DistantPrism::Kind kind, ThermalMaterial material,
                              const glm::vec4& color) {
      LitTriangleMesh& mesh = distantCityMeshes_[static_cast<int>(kind)];
      if (!mesh.HasGeometry()) return;
      thermalMaterial(material);
      DrawLitVisible(litShader_, mesh, viewProj, lightSpaceMatrix_, color, onScreen);
    };
    // Ground tiers match the on-map terrain (concrete city / dark flat
    // ground), road slabs the asphalt, block aprons the sidewalks, buildings
    // the obstacle walls, and the continuing highway band the deck concrete.
    drawKind(tactics::DistantPrism::Kind::Ground, ThermalMaterial::Concrete,
             drawTerrain ? glm::vec4(kDeckColor, 1.0f) : glm::vec4(0.16f, 0.18f, 0.20f, 1.0f));
    drawKind(tactics::DistantPrism::Kind::Road, ThermalMaterial::Asphalt,
             glm::vec4(0.13f, 0.14f, 0.16f, 1.0f));
    drawKind(tactics::DistantPrism::Kind::Sidewalk, ThermalMaterial::Concrete,
             glm::vec4(0.36f, 0.37f, 0.39f, 1.0f));
    drawKind(tactics::DistantPrism::Kind::Deck, ThermalMaterial::Concrete,
             glm::vec4(kDeckColor, 1.0f));
    drawKind(tactics::DistantPrism::Kind::Building, ThermalMaterial::Building,
             glm::vec4(kObstacleColor, 1.0f));
  }
  thermalMaterial(ThermalMaterial::Concrete);
  // Every static batch below is grouped (per surface, obstacle or building)
  // so camera-faded occluders are skipped here and re-drawn translucent
  // after the figures, without re-tessellating the rest every frame.
  // The posed debris chunks whose fade flag equals `faded`, as one mesh.
  // Uploads them to geometryMesh_ (with their facade materials); false when
  // there are none.
  const auto buildChunkMesh = [&](bool faded) {
    std::vector<LitTriangleMesh::Vertex> vertices;
    std::vector<GLuint> indices;
    std::vector<uint8_t> materials;
    std::vector<LitTriangleMesh::SurfaceFrame> frames;
    bool dressed = false;
    for (size_t c = 0; c < debrisChunks_.size(); ++c) {
      if ((c < fadeChunk.size() && fadeChunk[c] != 0) != faded) continue;
      const DebrisChunk& chunk = debrisChunks_[c];
      const GLuint base = static_cast<GLuint>(vertices.size());
      vertices.insert(vertices.end(), chunk.vertices.begin(), chunk.vertices.end());
      for (const GLuint i : chunk.indices) indices.push_back(base + i);
      materials.insert(materials.end(), chunk.materials.begin(), chunk.materials.end());
      frames.insert(frames.end(), chunk.frames.begin(), chunk.frames.end());
      dressed |= std::any_of(chunk.materials.begin(), chunk.materials.end(),
                             [](uint8_t m) { return m != 0; });
    }
    if (indices.empty()) return false;
    geometryMesh_.SetMesh(vertices, indices);
    if (dressed) {
      geometryMesh_.SetMaterials(materials);
      geometryMesh_.SetSurfaceFrames(frames);
    }
    return true;
  };
  const auto fadedBuilding = [&](int b) {
    return b >= 0 && b < static_cast<int>(fadeBuilding.size()) && fadeBuilding[b];
  };
  // Eased translucent opacity of one occluder (issue #405); `faded` is its
  // fully faded opacity. Out-of-range indices read as fully faded.
  const auto easedOpacity = [](const std::vector<float>& levels, int i, float faded) {
    const float level = i >= 0 && i < static_cast<int>(levels.size()) ? levels[i] : 1.0f;
    return EasedFadeOpacity(level, faded);
  };
  // Grouped by building, so crossing a cull cell never splits a balcony
  // or stair flight. Both the opaque pass and FOV receivers use this LOD.
  const auto& buildings = game.GetScene().buildings;
  const int buildingCount = static_cast<int>(buildings.size());
  const auto eye = camera.Position();
  // A 9 cm frame at less than 0.4 px is mostly aliasing. On hollow
  // buildings the actual wall cutouts still read at city scale. Solid
  // buildings always retain their closed recesses, even at a distance.
  const float frameDistance = std::max(55.0f, 0.09f * height * proj[1][1] / 0.8f);
  const auto culledFacade = [&](int group) {
    const bool detail = group >= buildingCount;
    const int b = detail ? group - buildingCount : group;
    if (b < 0 || b >= buildingCount) return false;
    const auto& building = buildings[b];
    if (building.obstacle < 0 || building.obstacle >= static_cast<int>(obstacles.size()))
      return false;
    const auto& base = obstacles[building.obstacle];
    // A fractured prism is parked below the world. Its surviving openings
    // keep their own world-space edges and the mesh's normal chunk culling.
    if (base.dead) return false;
    auto bounds = base.bounds;
    bounds.min.y = building.baseY;
    if (!detail && building.enterable) {
      const float distance = frameDistance;
      const glm::vec3 delta = bounds.Center() - eye;
      if (glm::dot(delta, delta) > distance * distance) return true;
    }
    const glm::vec3 pad = detail ? glm::vec3(1.6f, 2.8f, 1.6f) : glm::vec3(0.3f);
    return !cameraFrustum.Intersects(bounds.min - pad, bounds.max + pad);
  };
  const auto skipFacade = [&](int group) {
    return fadedBuilding(buildingCount > 0 ? group % buildingCount : -1) || culledFacade(group);
  };
  const auto skipFadedMassing = [&](int i) { return fadeMassing[i] != 0; };
  const auto skipFadedSurface = [&](int i) { return fadeSurface[i] != 0; };
  const auto skipFadedObstacle = [&](int i) { return fadeObstacle[i] != 0; };
  const auto unlessFaded = [&](const std::function<bool(int)>& skip) {
    return anyFaded ? skip : std::function<bool(int)>();
  };
  // Concrete, clearly lighter than the asphalt below: the elevated deck and
  // its ramps must read as a bridge, not as more ground road.
  if (deckMesh_.HasGeometry()) {
    DrawLitVisible(litShader_, deckMesh_, viewProj, lightSpaceMatrix_, glm::vec4(kDeckColor, 1.0f),
                   onScreen, unlessFaded(skipFadedSurface));
    drawFadeTransitions(deckMesh_, glm::vec4(kDeckColor, 1.0f), walkSurfaces.size(),
                        surfaceFadeLevel);
  }

  thermalMaterial(ThermalMaterial::Building);
  // Recessed facade openings (doors, factory windows) cut real holes into
  // the drawn walls; the niche geometry lands with the facade mesh below.
  // Shadow/FOV casters keep the solid wall: the niches are shallow and sit
  // behind it.
  if (obstacleMesh_.HasGeometry()) {
    DrawLitVisible(litShader_, obstacleMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kObstacleColor, 1.0f), onScreen, unlessFaded(skipFadedObstacle));
    drawFadeTransitions(obstacleMesh_, glm::vec4(kObstacleColor, 1.0f), obstacles.size(),
                        obstacleFadeLevel);
  }
  if (streetFurnitureMesh_.HasGeometry()) {
    DrawLitVisible(litShader_, streetFurnitureMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kObstacleColor, 1.0f), onScreen);
  }

  if (!beams.empty()) {
    static const glm::vec4 paint[] = {
        {0.18f, 0.22f, 0.25f, 1}, {0.94f, 0.95f, 0.94f, 1}, {1, 0.77f, 0.14f, 1},
        {0.98f, 0.31f, 0.10f, 1}, {0.07f, 0.43f, 0.42f, 1}};
    const auto hidden = [&](int i) {
      const auto& b = beams[i];
      return (b.obstacle >= 0 && fadeObstacle[b.obstacle]) ||
             (b.surface >= 0 && fadeSurface[b.surface]);
    };
    // A beam is simply hidden while its obstacle/surface is faded, so it
    // dissolves with that occluder's transition.
    const auto beamFadeLevel = [&](int i) {
      const auto& b = beams[i];
      return std::max(b.obstacle >= 0 ? obstacleFadeLevel(b.obstacle) : 0.0f,
                      b.surface >= 0 ? surfaceFadeLevel(b.surface) : 0.0f);
    };
    thermalMaterial(ThermalMaterial::PaintedMetal);
    for (size_t i = 0; i < beamMeshes_.size(); ++i) {
      DrawLitVisible(litShader_, beamMeshes_[i], viewProj, lightSpaceMatrix_, paint[i],
                     onScreen, unlessFaded(hidden));
      drawFadeTransitions(beamMeshes_[i], paint[i], beams.size(), beamFadeLevel);
    }
    thermalMaterial(ThermalMaterial::Building);
  }

  // Visual-only street props (issue #150), batched by material.
  for (size_t i = 0; i < streetPropMeshes_.size(); ++i) {
    if (!streetPropMeshes_[i].HasGeometry()) continue;
    DrawLitVisible(litShader_, streetPropMeshes_[i], viewProj, lightSpaceMatrix_,
                   StreetPropColor(static_cast<StreetPropMaterial>(i)), onScreen);
  }

  // Facade pane extrusions (issue #152) over the walls just drawn. A
  // camera-faded building keeps its openings out of both passes (they would
  // otherwise hang opaque in front of its translucent walls).
  if (facadeMesh_.HasGeometry()) {
    DrawLitVisible(litShader_, facadeMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kObstacleColor, 1.0f), onScreen, skipFacade);
    // Frame and detail groups each cover every building; a culled group
    // reads as level 0 so the transition re-draw leaves it out too.
    drawFadeTransitions(facadeMesh_, glm::vec4(kObstacleColor, 1.0f),
                        2 * fadeLevels.building.size(), [&](int group) {
                          if (culledFacade(group)) return 0.0f;
                          const int b = group - (group >= buildingCount ? buildingCount : 0);
                          return b >= 0 && b < static_cast<int>(fadeLevels.building.size())
                                     ? fadeLevels.building[b]
                                     : 0.0f;
                        });
  }

  // Building and overpass massing: parapets, roof furniture, awnings,
  // support bars and deck sides (issues #151 and #223).
  const auto detailFaded = [&](size_t i) {
    return i < fadeMassing.size() && fadeMassing[i];
  };
  if (massingMesh_.HasGeometry()) {
    DrawLitVisible(litShader_, massingMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kObstacleColor, 1.0f), onScreen, unlessFaded(skipFadedMassing));
    drawFadeTransitions(massingMesh_, glm::vec4(kObstacleColor, 1.0f), massing.size(),
                        [&](int i) {
                          return i >= 0 && i < static_cast<int>(fadeLevels.massing.size())
                                     ? fadeLevels.massing[i]
                                     : 0.0f;
                        });
  }

  // Zipline anchor posts (the cable itself is drawn with the line overlays).
  thermalMaterial(ThermalMaterial::Metal);
  for (const tactics::Zipline& line : game.GetScene().ziplines) {
    if (line.dead) continue;
    for (const glm::vec3& foot : {line.a, line.b}) {
      constexpr float kPostHalf = 0.12f;
      DrawBoxLit(litShader_, cubeMesh_, viewProj, lightSpaceMatrix_,
                 foot + glm::vec3(-kPostHalf, 0.0f, -kPostHalf),
                 glm::vec3(2.0f * kPostHalf, tactics::constants::kZiplinePostHeight,
                           2.0f * kPostHalf),
                 glm::vec4(kObstacleColor, 1.0f));
    }
  }

  if (!debug.disableTrees && lawnMesh_.HasGeometry()) {
    thermalMaterial(ThermalMaterial::Ground);
    DrawLitVisible(litShader_, lawnMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(0.34f, 0.45f, 0.28f, 1.0f), onScreen);
    thermalMaterial(ThermalMaterial::Asphalt);
    DrawLitVisible(litShader_, pathMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(0.64f, 0.41f, 0.30f, 1.0f), onScreen);
    thermalMaterial(ThermalMaterial::Concrete);
    DrawLitVisible(litShader_, parkStoneMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(0.82f, 0.76f, 0.61f, 1.0f), onScreen);
  }
  // Trees, as a regular static mesh in the building color (issue #270).
  if (!debug.disableTrees && treeMesh_.HasGeometry()) {
    thermalMaterial(ThermalMaterial::Building);
    DrawLitVisible(litShader_, treeMesh_, viewProj, lightSpaceMatrix_,
                   glm::vec4(kObstacleColor, 1.0f), onScreen);
  }
  // Debris chunks: falling ones along their recorded flight, settled ones on
  // their rubble obstacle (excluded from the static mesh above).
  if (debrisHasGeometry_) {
    thermalMaterial(ThermalMaterial::Building);
    if (std::find(fadeChunk.begin(), fadeChunk.end(), char(1)) == fadeChunk.end()) {
      DrawLitModel(litShader_, debrisMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                   glm::vec4(kObstacleColor * 0.82f, 1.0f));
    } else if (buildChunkMesh(false)) {
      // Chunks that block a sightline are re-drawn translucent below.
      DrawLitModel(litShader_, geometryMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                   glm::vec4(kObstacleColor * 0.82f, 1.0f));
    }
    // Chunks in see-through transition, cross-faded like the static
    // batches above (see drawFadeTransitions).
    if (!debug.disableOcclusionFade) {
      const size_t chunkCount = std::min(debrisChunks_.size(), fadeLevels.chunk.size());
      std::vector<float> fades;
      for (size_t c = 0; c < chunkCount; ++c) {
        const float level = fadeLevels.chunk[c];
        if (level <= 0.0f || level >= 1.0f) continue;
        const float fade = EasedFadeLevel(level);
        if (std::find(fades.begin(), fades.end(), fade) == fades.end()) fades.push_back(fade);
      }
      for (const float fade : fades) {
        fadeTransitions.push_back({fade, ThermalMaterial::Building, [&, chunkCount,
                                                                      fade](float alpha) {
          std::pair<std::vector<LitTriangleMesh::Vertex>, std::vector<GLuint>> mesh;
          for (size_t c = 0; c < chunkCount; ++c) {
            const float level = fadeLevels.chunk[c];
            if (level <= 0.0f || level >= 1.0f || EasedFadeLevel(level) != fade) continue;
            const GLuint base = static_cast<GLuint>(mesh.first.size());
            mesh.first.insert(mesh.first.end(), debrisChunks_[c].vertices.begin(),
                              debrisChunks_[c].vertices.end());
            for (const GLuint i : debrisChunks_[c].indices) mesh.second.push_back(base + i);
          }
          if (mesh.second.empty()) return;
          geometryMesh_.SetMesh(mesh.first, mesh.second);
          DrawLitModel(litShader_, geometryMesh_, viewProj, lightSpaceMatrix_, glm::mat4(1.0f),
                       glm::vec4(kObstacleColor * 0.82f, alpha));
        }});
      }
    }
  }
  // Figures, flags and grenades are diorama targets: they stay sharp.
  const bool diorama = captured && debug.diorama;
  bindLighting(figureLitShader_);
  figureLitShader_.SetInt("uThermalMaterial", static_cast<int>(ThermalMaterial::Figure));
  figureLitShader_.SetInt("uSurfaceMark", diorama ? 5 : 0);
  for (const Unit& unit : game.GetScene().units) {
    if (!IsUnitVisibleForRender(unit, team, fogActive, visibility, game.GetScene())) continue;
    DrawUnit(figureLitShader_, cubeMesh_, sphereMesh_, figureMesh_, viewProj, lightSpaceMatrix_, unit);
  }
  litShader_.Use();
  if (diorama) litShader_.SetInt("uSurfaceMark", 5);
  litShader_.SetVec3("uBoundary", glm::vec3(0.0f));  // The line paints the world, not figures.
  thermalMaterial(ThermalMaterial::Metal);
  DrawPlantedFlag(litShader_, cubeMesh_, sphereMesh_, viewProj, lightSpaceMatrix_, game);
  // In-flight grenades (issue #349): a solid team-coloured sphere. Fogged like a
  // figure: an enemy's grenade only shows while inside this pane's FOV.
  for (const auto& grenade : game.Grenades()) {
    if (fogActive && grenade.team != team &&
        !game.GrenadePointVisibleTo(team, grenade.position)) {
      continue;
    }
    const glm::vec4 teamColor = grenade.team == Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, 1.0f)
                                                           : glm::vec4(0.9f, 0.25f, 0.22f, 1.0f);
    const glm::mat4 model =
        glm::translate(glm::mat4(1.0f), grenade.position) *
        glm::scale(glm::mat4(1.0f), glm::vec3(tactics::constants::kGrenadeRadius));
    DrawLitModel(litShader_, sphereMesh_, viewProj, lightSpaceMatrix_, model, teamColor);
  }
  if (diorama) litShader_.SetInt("uSurfaceMark", 0);
  litShader_.SetVec3("uBoundary", boundaryLine);

  // Keep the whole 3D pane together until after FOV, tracers, blasts and
  // plan previews. Only the final diorama composite uses the pane offset.
  const GLuint sceneTarget = diorama ? thermalOcclusion_.DioramaTarget() : targetFramebuffer;
  const int sceneX = diorama ? 0 : x, sceneY = diorama ? 0 : y;
  if (thermalAo) {
    // Voxel AO (issue #447): bake/refresh this pane's occupancy grid and
    // hand its binding to the composite. The bake is revision-gated, so a
    // quiet frame costs one counter compare; destruction re-rasterises and
    // re-uploads only the chunks around the changed primitives.
    VoxelAoBinding voxelBinding;
    const VoxelAoBinding* voxelGrid = nullptr;
    // The crossfade composite's variant of the binding (issue #405): the
    // same grid, minus the faded volumes of the mid-transition pieces it
    // re-draws opaque into its G-buffer.
    VoxelAoBinding crossfadeBinding;
    if (debug.voxelAo.enabled) {
      VoxelAoGrid& grid = voxelAoGrids_[team == Team::Blue ? 0 : 1];
      if (grid.Update(game.GetScene(), game.SightRevision(), debug.voxelAo.voxelSize)) {
        voxelBinding.texture = grid.Texture();
        voxelBinding.origin = grid.Origin();
        voxelBinding.invExtent = grid.InvExtent();
        voxelBinding.voxelSize = grid.VoxelSize();
        voxelGrid = &voxelBinding;
        crossfadeBinding = voxelBinding;
        // Camera-faded volumes (PR #407 review): see-through geometry stays
        // in the bake, so a ghost keeps shading its surroundings like the
        // standing building it still is -- fading must not lift the AO off
        // the wall next door. Instead, receivers inside one of these boxes
        // skip occupancy hits inside that box (the cutaway shows the shell
        // as gone, so its shading must read that way too; the screen-space
        // term already does, the opaque pass skipping faded geometry --
        // PR #448 review). Every faded piece must lie in a box: what the
        // cutaway reveals beneath it (the street under a ghost overpass
        // deck, the top floor left by a roofline cut) is otherwise shaded by
        // the still-baked piece overhead and slams to the occlusion cap,
        // with a hard edge at the piece's footprint (the rectangles reported
        // on this PR). Building-owned pieces share their building's box even
        // when the building as a whole is not faded (roofline cuts); free
        // pieces (overpass decks, piers, rails, street props) cluster into
        // boxes by overlap.
        struct FadedVolume {
          glm::vec3 lo, hi;
          bool steady;  // Fade level 1: absent from the crossfade G-buffer too.
        };
        std::vector<FadedVolume> volumes;
        std::vector<FadedVolume> freeVolumes;
        std::vector<int> buildingVolume(fadeBuilding.size(), -1);
        const auto levelOf = [](const std::vector<float>& levels, size_t i) {
          return i < levels.size() ? levels[i] : 1.0f;
        };
        const auto extend = [&](int b, const glm::vec3& lo, const glm::vec3& hi, float level) {
          int& slot = buildingVolume[b];
          if (slot < 0) {
            slot = static_cast<int>(volumes.size());
            volumes.push_back({lo, hi, level >= 1.0f});
          } else {
            volumes[slot].lo = glm::min(volumes[slot].lo, lo);
            volumes[slot].hi = glm::max(volumes[slot].hi, hi);
            volumes[slot].steady &= level >= 1.0f;
          }
        };
        // Free pieces merge into a cluster their padded box overlaps. The
        // area guard stops a chain of deck segments along a diagonal artery
        // from unioning into one map-sized box whose interior is mostly
        // empty (its skips would reach streets far from any ghost).
        const auto addFree = [&](const glm::vec3& lo, const glm::vec3& hi, float level) {
          constexpr float kPad = 2.0f;
          const auto areaXZ = [](const glm::vec3& l, const glm::vec3& h) {
            return std::max(h.x - l.x, 0.0f) * std::max(h.z - l.z, 0.0f);
          };
          for (FadedVolume& v : freeVolumes) {
            if (glm::all(glm::lessThanEqual(lo - glm::vec3(kPad), v.hi)) &&
                glm::all(glm::lessThanEqual(v.lo, hi + glm::vec3(kPad)))) {
              const glm::vec3 unionLo = glm::min(v.lo, lo), unionHi = glm::max(v.hi, hi);
              if (areaXZ(unionLo, unionHi) <=
                  3.0f * (areaXZ(v.lo, v.hi) + areaXZ(lo, hi))) {
                v.lo = unionLo;
                v.hi = unionHi;
                v.steady &= level >= 1.0f;
                return;
              }
            }
          }
          freeVolumes.push_back({lo, hi, level >= 1.0f});
        };
        for (size_t i = 0; i < obstacles.size(); ++i) {
          if (!fadeObstacle[i] || obstacles[i].dead) continue;
          const int b = obstacles[i].building;
          const float level = levelOf(fadeLevels.obstacle, i);
          if (b >= 0 && b < static_cast<int>(buildingVolume.size())) {
            extend(b, obstacles[i].bounds.min, obstacles[i].bounds.max, level);
          } else {
            addFree(obstacles[i].bounds.min, obstacles[i].bounds.max, level);
          }
        }
        for (size_t i = 0; i < walkSurfaces.size(); ++i) {
          if (!fadeSurface[i] || walkSurfaces[i].dead) continue;
          const int b = i < surfaceBuilding_.size() ? surfaceBuilding_[i] : -1;
          glm::vec3 lo(std::numeric_limits<float>::max());
          glm::vec3 hi(-std::numeric_limits<float>::max());
          for (const glm::vec3& v : walkSurfaces[i].vertices) {
            lo = glm::min(lo, v);
            hi = glm::max(hi, v);
          }
          if (lo.x > hi.x) continue;
          lo.y -= kDeckThickness;
          const float level = levelOf(fadeLevels.surface, i);
          if (b >= 0 && b < static_cast<int>(buildingVolume.size())) {
            extend(b, lo, hi, level);
          } else {
            addFree(lo, hi, level);
          }
        }
        for (size_t i = 0; i < massing.size(); ++i) {
          if (!fadeMassing[i] || massing[i].dead || massing[i].footprint.empty()) continue;
          const int b = massing[i].building;
          glm::vec2 lo(std::numeric_limits<float>::max());
          glm::vec2 hi(-std::numeric_limits<float>::max());
          for (const glm::vec2& v : massing[i].footprint) {
            lo = glm::min(lo, v);
            hi = glm::max(hi, v);
          }
          const glm::vec3 boxLo(lo.x, massing[i].y0, lo.y);
          const glm::vec3 boxHi(hi.x, massing[i].y1, hi.y);
          const float level = levelOf(fadeLevels.massing, i);
          if (b >= 0 && b < static_cast<int>(buildingVolume.size())) {
            extend(b, boxLo, boxHi, level);
          } else {
            addFree(boxLo, boxHi, level);
          }
        }
        volumes.insert(volumes.end(), freeVolumes.begin(), freeVolumes.end());
        // A box reaches down to the bake's floor: the receivers a cutaway
        // reveals sit *under* the faded piece (the street below a ghost
        // deck, the floor a roofline cut exposes), outside a box fit to the
        // piece alone. The shader's covered-march keeps the skip from
        // touching anything that is not actually under in-box occupancy, so
        // ground beside the piece keeps the ghost's shade as before.
        for (FadedVolume& v : volumes) v.lo.y = std::min(v.lo.y, grid.Origin().y);
        // The shader holds kMaxFadedVolumes; keep the volumes nearest the
        // camera, the ones whose inside the pane can actually show.
        if (volumes.size() > static_cast<size_t>(VoxelAoBinding::kMaxFadedVolumes)) {
          const glm::vec3 cameraPos = camera.Position();
          const auto distanceSq = [&](const FadedVolume& v) {
            const glm::vec3 d = glm::clamp(cameraPos, v.lo, v.hi) - cameraPos;
            return glm::dot(d, d);
          };
          std::sort(volumes.begin(), volumes.end(),
                    [&](const FadedVolume& a, const FadedVolume& b) {
                      return distanceSq(a) < distanceSq(b);
                    });
          volumes.resize(VoxelAoBinding::kMaxFadedVolumes);
        }
        for (const FadedVolume& v : volumes) {
          voxelBinding.fadedVolumes.push_back({v.lo, v.hi});
          if (v.steady) crossfadeBinding.fadedVolumes.push_back({v.lo, v.hi});
        }
      }
    }
    // Coloured bounce sources (PR #448 follow-up): the saturated objects of
    // this pane's view -- its visible figures (team colours) and in-flight
    // grenades. Capped to the sources nearest the camera; the composite's
    // uniform array holds 16.
    std::vector<BounceLight> bounceLights;
    if (!nprActive && debug.thermal && lighting.hemisphere && lighting.colorBounce &&
        lighting.colorBounceStrength > 0.0f) {
      const auto teamColor = [](Team t) {
        return t == Team::Blue ? glm::vec3(0.2f, 0.45f, 0.95f) : glm::vec3(0.9f, 0.25f, 0.22f);
      };
      for (const Unit& unit : game.GetScene().units) {
        if (!unit.alive) continue;
        if (!IsUnitVisibleForRender(unit, team, fogActive, visibility, game.GetScene())) continue;
        bounceLights.push_back(
            {unit.position + glm::vec3(0.0f, 0.9f, 0.0f), 3.2f, teamColor(unit.team)});
      }
      for (const auto& grenade : game.Grenades()) {
        if (fogActive && grenade.team != team &&
            !game.GrenadePointVisibleTo(team, grenade.position)) {
          continue;
        }
        bounceLights.push_back({grenade.position, 1.8f, teamColor(grenade.team)});
      }
      if (bounceLights.size() > 16) {
        const glm::vec3 cameraPos = camera.Position();
        const auto distanceSq = [&](const glm::vec3& p) {
          const glm::vec3 d = p - cameraPos;
          return glm::dot(d, d);
        };
        std::sort(bounceLights.begin(), bounceLights.end(),
                  [&](const BounceLight& a, const BounceLight& b) {
                    return distanceSq(a.position) < distanceSq(b.position);
                  });
        bounceLights.resize(16);
      }
    }
    // Issue #405 crossfade, AO view: the opaque look of a block mid
    // transition includes its contact shading (on itself and on the ground
    // around it) and outlines, which only the composite produces. So the
    // pane is composited an extra time, into crossfadeColorTex_, with the
    // transitioning pieces drawn opaque into the G-buffer; the crossfade
    // after the see-through pass blends from that image. It runs before the
    // main composite so the occlusion texture the see-through redraw reads
    // is left holding the scene without those pieces.
    if (!fadeTransitions.empty()) {
      glActiveTexture(GL_TEXTURE0 + kCrossfadeColorUnit);
      glBindTexture(GL_TEXTURE_2D, 0);
      if (crossfadeColorWidth_ != width || crossfadeColorHeight_ != height ||
          !crossfadeColorFbo_) {
        if (!crossfadeColorFbo_) glGenFramebuffers(1, &crossfadeColorFbo_);
        if (!crossfadeColorTex_) glGenTextures(1, &crossfadeColorTex_);
        glBindTexture(GL_TEXTURE_2D, crossfadeColorTex_);
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE,
                     nullptr);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        glBindTexture(GL_TEXTURE_2D, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, crossfadeColorFbo_);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                               crossfadeColorTex_, 0);
        crossfadeColorWidth_ = width;
        crossfadeColorHeight_ = height;
      }
      glActiveTexture(GL_TEXTURE0);
      thermalOcclusion_.SaveScene();
      litShader_.Use();
      glBindTexture(GL_TEXTURE_2D, shadowDepthTex_);
      for (const FadeTransition& t : fadeTransitions) {
        thermalMaterial(t.material);
        t.draw(1.0f);
      }
      const VoxelAoBinding* crossfadeGrid = voxelGrid ? &crossfadeBinding : nullptr;
      if (nprActive) {
        thermalOcclusion_.CompositeNpr(crossfadeColorFbo_, 0, 0, view, proj, debug.nprSettings,
                                       &debug.voxelAo, crossfadeGrid);
      } else {
        thermalOcclusion_.Composite(crossfadeColorFbo_, 0, 0, view, proj, debug.thermalBlackHot,
                                    debug.thermalAo, &debug.voxelAo, crossfadeGrid,
                                    debug.npr ? &debug.nprSettings : nullptr, &lighting,
                                    &bounceLights);
      }
      thermalOcclusion_.RestoreScene();
      crossfadeComposited = true;
    }
    if (nprActive) {
      thermalOcclusion_.CompositeNpr(sceneTarget, sceneX, sceneY, view, proj, debug.nprSettings,
                                     &debug.voxelAo, voxelGrid);
    } else {
      thermalOcclusion_.Composite(sceneTarget, sceneX, sceneY, view, proj, debug.thermalBlackHot,
                                  debug.thermalAo, &debug.voxelAo, voxelGrid,
                                  debug.npr ? &debug.nprSettings : nullptr, &lighting,
                                  &bounceLights);
    }
    litShader_.Use();
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, shadowDepthTex_);
  }
  if (diorama) AmbientOcclusion::SetMaskWrites(false);

  // Issue #136: alpha-blended re-draw of the occluders marked above, sorted
  // front-to-back and stencil-capped so each pixel is blended exactly once
  // (the nearest occluder): stacked buildings read as one flat
  // kOccluderFadeOpacity instead of compounding toward opaque. Depth writes
  // off -- the figures already drawn and the depth-tested overlays drawn
  // later (frontier fill, FOV cones, paths) all show through them. Shadow
  // casting and the FOV depth maps are left untouched: a faded block is
  // still physically there and still blocks unit sightlines; only the
  // camera gets to see through it.
  // A faded building's interior (its floors and stairs) goes first and more
  // opaque (kInteriorFadeOpacity): having claimed its pixels, the shell
  // (walls, roof, ceilings, massing) is skipped over it, so the inside reads
  // as a cutaway through the walls instead of vanishing behind the nearest
  // one.
  if (anyFaded) {
    struct FadedOccluder {
      float viewDistance;
      int obstacle;  // Index into obstacles, or -1 when `surface` is set.
      int surface;   // Index into walkSurfaces, or -1.
      int plain = -1;  // Index into buildings: one solid translucent prism, or -1.
    };
    const glm::vec3 cameraPos = camera.Position();
    std::vector<FadedOccluder> shell, interior;
    const auto isPlain = [&](int b) {
      return b >= 0 && b < static_cast<int>(plainBuilding.size()) && plainBuilding[b];
    };
    // Plain buildings: the walls, window cuts and floor slabs are replaced by
    // the building's full footprint extruded floor to roof.
    // A damaged building (something of it blown away) has no intact outline
    // to extrude: its standing parts fade as themselves, floors included, so
    // neither the original silhouette nor a vanished building shows.
    std::vector<char> damaged(plainBuilding.size(), 0);
    const auto markDamaged = [&](int b) {
      if (b >= 0 && b < static_cast<int>(damaged.size())) damaged[b] = 1;
    };
    for (const tactics::Obstacle& o : obstacles) {
      if (o.dead) markDamaged(o.building);
    }
    for (size_t i = 0; i < walkSurfaces.size(); ++i) {
      if (walkSurfaces[i].dead) markDamaged(walkSurfaces[i].building);
    }
    for (const tactics::MassingDetail& d : massing) {
      if (d.dead) markDamaged(d.building);
    }
    const auto isPlainSolid = [&](int b) { return isPlain(b) && !damaged[b]; };
    std::vector<tactics::Obstacle> plainPrisms(plainBuilding.size());
    // A plain building's prism stops at its roof slab (PR #436 review): what
    // stands on the roof -- the roof-access bulkhead's walls -- fades as
    // itself on top of the prism (like the bulkhead cap and the rest of the
    // massing), instead of stretching the whole prism up to its height.
    const auto onPlainRoof = [&](const tactics::Obstacle& o) {
      return o.bounds.min.y >=
             tactics::RoofSlabTop(game.GetScene(), game.GetScene().buildings[o.building]) - 0.1f;
    };
    for (size_t i = 0; i < obstacles.size(); ++i) {
      if (!fadeObstacle[i] || obstacles[i].dead) continue;
      const int b = obstacles[i].building;
      if (obstacles[i].kind == tactics::ObstacleKind::Interior) {
        // Partitions and furniture: gone with a plain translucent shell, drawn
        // with the floors once a figure or plan is inside (or when the
        // building is damaged and fades as its standing parts).
        if (isPlainSolid(b)) continue;
        (isPlain(b) ? shell : interior)
            .push_back({glm::distance(cameraPos, obstacles[i].bounds.Center()),
                        static_cast<int>(i), -1});
        continue;
      }
      if (isPlainSolid(b) && !onPlainRoof(obstacles[i])) {
        tactics::Obstacle& prism = plainPrisms[b];
        if (prism.footprint.empty()) {
          prism.bounds.min = obstacles[i].bounds.min;
          prism.bounds.max = obstacles[i].bounds.max;
        }
        prism.bounds.min.y = std::min(prism.bounds.min.y, obstacles[i].bounds.min.y);
        prism.bounds.max.y = std::max(prism.bounds.max.y, obstacles[i].bounds.max.y);
        // A roof-access building's `obstacle` is one piece of its split slab
        // (issue #160); the full outline lives in Building::footprint.
        const tactics::Building& building = game.GetScene().buildings[b];
        const int roof = building.obstacle;
        const std::vector<glm::vec2>* outline = nullptr;
        if (building.footprint.size() >= 3) {
          outline = &building.footprint;
        } else if (roof >= 0 && roof < static_cast<int>(obstacles.size()) &&
                   obstacles[roof].footprint.size() >= 3) {
          outline = &obstacles[roof].footprint;
        }
        if (outline) {
          prism.footprint = *outline;
          glm::vec2 lo((*outline)[0]), hi((*outline)[0]);
          for (const glm::vec2& v : *outline) {
            lo = glm::min(lo, v);
            hi = glm::max(hi, v);
          }
          prism.bounds.min.x = lo.x;
          prism.bounds.min.z = lo.y;
          prism.bounds.max.x = hi.x;
          prism.bounds.max.z = hi.y;
        }
        continue;
      }
      shell.push_back({glm::distance(cameraPos, obstacles[i].bounds.Center()),
                       static_cast<int>(i), -1});
    }
    for (size_t b = 0; b < plainPrisms.size(); ++b) {
      if (plainPrisms[b].footprint.empty()) continue;
      shell.push_back({glm::distance(cameraPos, plainPrisms[b].bounds.Center()), -1, -1,
                       static_cast<int>(b)});
    }
    for (size_t i = 0; i < walkSurfaces.size(); ++i) {
      const int b = walkSurfaces[i].building;
      // A plain building hides its whole interior behind the prism, the
      // roof-access flight included (PR #436 review).
      if (fadeSurface[i] && !walkSurfaces[i].dead && !walkSurfaces[i].climbProxy &&
          !walkSurfaces[i].facadeDrawn && !isPlainSolid(b)) {
        const bool inInterior = b >= 0 && !isPlain(b);
        (inInterior ? interior : shell)
            .push_back({glm::distance(cameraPos, tactics::SurfaceCenter(walkSurfaces[i])), -1,
                        static_cast<int>(i)});
      }
    }
    const auto nearestFirst = [](const FadedOccluder& a, const FadedOccluder& b) {
      return a.viewDistance < b.viewDistance;
    };
    std::sort(shell.begin(), shell.end(), nearestFirst);
    std::sort(interior.begin(), interior.end(), nearestFirst);
    // Front faces only: with no culling the stencil cap lets whichever
    // triangle draws first claim the pixel, often a back face, which shows as
    // striped bands and dark slabs through the faded block. Scene meshes use
    // clockwise outward winding (matching CubeMesh), rather than OpenGL's
    // default counter-clockwise front-face convention.
    glFrontFace(GL_CW);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_BACK);
    // The faded block would otherwise be shadowed by its own shadow-map
    // entry (it is a caster), darkening its faces into patchy slabs.
    litShader_.SetInt("uDisableShadows", (debug.disableShadows || debug.thermal) ? 1 : 2);
    // AO (thermal) view: shade the ghost by the occlusion the composite
    // already applied to the opaque backdrop at each pixel, so the cutaway
    // sits in the same tonal range as the world it blends over (see the
    // uFadedAoParams comment in the shader). The ghost's own geometry never
    // reached the AO G-buffer, so this backdrop term is the only occlusion
    // available for it.
    const bool fadedAo = thermalAo && debug.thermal;
    if (fadedAo) {
      litShader_.SetInt("uFadedAoTex", 1);
      glActiveTexture(GL_TEXTURE1);
      glBindTexture(GL_TEXTURE_2D, thermalOcclusion_.OcclusionTexture());
      glActiveTexture(GL_TEXTURE0);
      litShader_.SetVec4("uFadedAoRect",
                         glm::vec4(static_cast<float>(x), static_cast<float>(y),
                                   static_cast<float>(width), static_cast<float>(height)));
      litShader_.SetVec2("uFadedAoUvScale", thermalOcclusion_.OcclusionUvScale());
      // The thermal composite's darkening: occlusion * strength capped at
      // 0.78, softened to 0.85 in the white-hot polarity. Under the soft
      // look the composite applied the AO to the ambient share only, so the
      // ghost scales its strength by the look's typical ambient fraction
      // (per-pixel on the backdrop; a scene-average is enough for a
      // translucent ghost) to stay in the same tonal range.
      float fadedStrength = std::max(debug.thermalAo.strength, 0.0f);
      if (softLighting) {
        const glm::vec3 lum(0.299f, 0.587f, 0.114f);
        const float ambientLum = glm::dot((lighting.skyColor + lighting.groundColor) * 0.5f, lum) *
                                 std::max(lighting.ambientIntensity, 0.0f);
        const float directLum =
            glm::dot(glm::vec3(1.0f, 0.97f, 0.92f), lum) * std::max(lighting.sunIntensity, 0.0f) *
            0.5f;  // Average diffuse over orientations.
        const float frac = ambientLum / std::max(ambientLum + directLum, 1e-4f);
        fadedStrength *= 1.0f + std::clamp(lighting.aoAmbientOnly, 0.0f, 1.0f) * (frac - 1.0f);
      }
      litShader_.SetVec3("uFadedAoParams",
                         glm::vec3(fadedStrength, 0.78f,
                                   debug.thermalBlackHot ? 1.0f : 0.85f));
    }
    // See-through redraw: alpha is the fade opacity again, and the ghost
    // tonemaps itself to match the composited backdrop it blends over.
    if (softLighting) {
      litShader_.SetInt("uAmbientAlphaOut", 0);
      if (thermalAo) {
        litShader_.SetVec2("uSceneTone", glm::vec2(std::max(lighting.exposure, 0.01f),
                                                   std::max(lighting.contrast, 0.0f)));
      }
    }
    // Outlines apply to the see-through blocks in both the NPR view and the
    // NPR-over-AO view.
    const bool fadedOutlines = captured && debug.npr;
    // The faded pieces are not drawn one by one (a mesh upload and a draw
    // call each, thousands per frame once the movement frontier fades the
    // enterable buildings around it, issue #400): each list is merged into
    // one cached mesh, see FadedBatch. Pieces keep their order, so the
    // stencil cap still hands every pixel to the nearest one.
    enum class PieceType { Chunks, Massing, Plain, Obstacle, WallFaces, Box, TunnelRoof, Surface };
    struct Piece {
      PieceType type;
      int index;
      ThermalMaterial material;
      glm::vec4 color;
      int stair = -1;
      bool pronounced = false;
    };
    const auto refreshBatch = [&](FadedBatch& batch, const std::vector<Piece>& pieces) {
      // Content hash (FNV-1a) of everything the merged mesh is built from.
      uint64_t key = 1469598103934665603ull;
      const auto mix = [&key](const void* data, size_t size) {
        const unsigned char* bytes = static_cast<const unsigned char*>(data);
        for (size_t i = 0; i < size; ++i) {
          key ^= bytes[i];
          key *= 1099511628211ull;
        }
      };
      const auto mixObstacle = [&](const tactics::Obstacle& o) {
        mix(&o.bounds, sizeof(o.bounds));
        mix(o.footprint.data(), o.footprint.size() * sizeof(glm::vec2));
        mix(o.profile.data(), o.profile.size() * sizeof(o.profile[0]));
      };
      mix(&fadeGeometryKey, sizeof(fadeGeometryKey));
      for (const Piece& p : pieces) {
        const int head[4] = {static_cast<int>(p.type), p.index, p.stair, p.pronounced ? 1 : 0};
        mix(head, sizeof(head));
        mix(&p.color, sizeof(p.color));
        const int material = static_cast<int>(p.material);
        mix(&material, sizeof(material));
        switch (p.type) {
          case PieceType::Chunks:
            mix(&debrisGeneration_, sizeof(debrisGeneration_));
            mix(fadeChunk.data(), fadeChunk.size());
            break;
          case PieceType::Massing: {
            const tactics::MassingDetail& d = massing[p.index];
            mix(d.footprint.data(), d.footprint.size() * sizeof(glm::vec2));
            mix(d.top.data(), d.top.size() * sizeof(glm::vec3));
            const float scalars[3] = {d.y0, d.y1, d.depth};
            mix(scalars, sizeof(scalars));
            break;
          }
          case PieceType::Plain:
            mixObstacle(plainPrisms[p.index]);
            break;
          case PieceType::Obstacle:
          case PieceType::WallFaces:
          case PieceType::Box:
            mixObstacle(obstacles[p.index]);
            break;
          case PieceType::TunnelRoof:
            break;
          case PieceType::Surface: {
            const tactics::WalkSurface& surface = walkSurfaces[p.index];
            mix(surface.vertices.data(), surface.vertices.size() * sizeof(glm::vec3));
            mix(surface.neighbors.data(), surface.neighbors.size() * sizeof(int));
            const char stair = surface.stair ? 1 : 0;
            mix(&stair, sizeof(stair));
            break;
          }
        }
      }
      if (batch.valid && batch.key == key) return;
      batch.valid = true;
      batch.key = key;
      batch.steps.clear();
      LitVertices vertices;
      std::vector<GLuint> indices;
      std::vector<LitTriangleMesh::BevelBox> bevelBoxes;
      for (const Piece& p : pieces) {
        FadedBatch::Step step;
        step.material = static_cast<int>(p.material);
        step.color = p.color;
        step.stair = p.stair;
        step.pronounced = p.pronounced;
        if (p.type == PieceType::Box || p.type == PieceType::TunnelRoof) {
          step.kind = p.type == PieceType::Box ? FadedBatch::Step::Kind::Box
                                               : FadedBatch::Step::Kind::TunnelRoof;
          step.index = p.index;
          batch.steps.push_back(step);
          continue;
        }
        const size_t firstIndex = indices.size();
        const size_t firstVertex = vertices.size();
        switch (p.type) {
          case PieceType::Chunks:
            for (size_t c = 0; c < debrisChunks_.size(); ++c) {
              if (c >= fadeChunk.size() || fadeChunk[c] == 0) continue;
              const GLuint base = static_cast<GLuint>(vertices.size());
              vertices.insert(vertices.end(), debrisChunks_[c].vertices.begin(),
                              debrisChunks_[c].vertices.end());
              for (const GLuint i : debrisChunks_[c].indices) indices.push_back(base + i);
            }
            break;
          case PieceType::Massing:
            AppendMassingDetail(massing[p.index], &vertices, &indices);
            break;
          case PieceType::Plain:
            AppendPolygonPrism(plainPrisms[p.index], &vertices, &indices);
            StampBevelBox(plainPrisms[p.index], firstVertex, vertices.size(), &bevelBoxes);
            break;
          case PieceType::Obstacle:
            AppendPolygonPrism(obstacles[p.index], &vertices, &indices);
            StampBevelBox(obstacles[p.index], firstVertex, vertices.size(), &bevelBoxes);
            break;
          case PieceType::WallFaces:
            AppendWallLongFaces(obstacles[p.index], &vertices, &indices);
            StampBevelBox(obstacles[p.index], firstVertex, vertices.size(), &bevelBoxes);
            break;
          case PieceType::Surface:
            AppendWalkSurface(walkSurfaces, p.index, &vertices, &indices);
            break;
          case PieceType::Box:
          case PieceType::TunnelRoof:
            break;
        }
        const size_t count = indices.size() - firstIndex;
        if (count == 0) continue;
        if (!batch.steps.empty()) {
          FadedBatch::Step& last = batch.steps.back();
          if (last.kind == FadedBatch::Step::Kind::Run && last.material == step.material &&
              last.color == step.color && last.stair == step.stair &&
              last.pronounced == step.pronounced) {
            last.indexCount += static_cast<GLsizei>(count);
            continue;
          }
        }
        step.firstIndex = static_cast<GLsizei>(firstIndex);
        step.indexCount = static_cast<GLsizei>(count);
        batch.steps.push_back(step);
      }
      batch.mesh.SetMesh(vertices, indices);
      // Zero-pad to the full vertex count (pieces appended after the last
      // stamped one), so the arrays stay parallel; all-zero stays off.
      if (!bevelBoxes.empty()) bevelBoxes.resize(vertices.size());
      batch.mesh.SetBevelBoxes(bevelBoxes);
    };
    const int fadedPane = team == tactics::Team::Blue ? 0 : 1;
    FadedBatch& interiorBatch = fadedInterior_[fadedPane];
    {
      // A floor slab that itself hides a probe (a figure on the storey under
      // it) keeps the shell opacity, so what is below it still shows through.
      std::vector<Piece> pieces;
      pieces.reserve(interior.size());
      // Partitions and furniture first, so they claim their pixels over the
      // floor slab they stand on. They count as floor slabs (stair 0).
      for (const FadedOccluder& f : interior) {
        if (f.obstacle < 0) continue;
        pieces.push_back({obstacles[f.obstacle].footprint.empty() ? PieceType::Box
                                                                  : PieceType::Obstacle,
                          f.obstacle, ThermalMaterial::Building,
                          glm::vec4(kObstacleColor, easedOpacity(fadeLevels.obstacle, f.obstacle,
                                                                 kInteriorFadeOpacity)),
                          0, true});
      }
      for (const FadedOccluder& f : interior) {
        if (f.surface < 0) continue;
        const bool pronounced = !directSurface[f.surface];
        pieces.push_back({PieceType::Surface, f.surface, ThermalMaterial::Concrete,
                          glm::vec4(kDeckColor, easedOpacity(fadeLevels.surface, f.surface,
                                                             pronounced ? kInteriorFadeOpacity
                                                                        : kOccluderFadeOpacity)),
                          walkSurfaces[f.surface].stair ? 1 : 0, pronounced});
      }
      refreshBatch(interiorBatch, pieces);
    }
    // `mark`: the outline pass's variant, where a wall piece contributes
    // just its outer and inner faces, so each window is outlined once (see
    // AppendWallLongFaces). The colour pass keeps the full prism. Fractured
    // pieces with a wall-plane profile keep their torn silhouette (no window
    // decals land on them anyway).
    const auto refreshShell = [&](FadedBatch& batch, bool mark) {
      std::vector<Piece> pieces;
      // Debris chunks that block a sightline: each faded on its own.
      if (std::find(fadeChunk.begin(), fadeChunk.end(), char(1)) != fadeChunk.end()) {
        // One draw for all faded chunks: the most opaque of them sets it.
        float chunkOpacity = kOccluderFadeOpacity;
        for (size_t c = 0; c < fadeChunk.size(); ++c) {
          if (!fadeChunk[c]) continue;
          chunkOpacity = std::max(
              chunkOpacity, easedOpacity(fadeLevels.chunk, static_cast<int>(c), kOccluderFadeOpacity));
        }
        pieces.push_back({PieceType::Chunks, 0, ThermalMaterial::Building,
                          glm::vec4(kObstacleColor * 0.82f, chunkOpacity)});
      }
      // Massing first: it stands proud of the grouped prisms/slabs, so it claims
      // its pixels in the stencil cap instead of being hidden behind them.
      for (size_t i = 0; i < massing.size(); ++i) {
        if (!detailFaded(i) || massing[i].footprint.size() < 3 || massing[i].y1 <= massing[i].y0) {
          continue;
        }
        pieces.push_back({PieceType::Massing, static_cast<int>(i), ThermalMaterial::Building,
                          glm::vec4(kObstacleColor, easedOpacity(fadeLevels.massing, i,
                                                                 kOccluderFadeOpacity))});
      }
      for (const FadedOccluder& f : shell) {
        if (f.plain >= 0) {
          pieces.push_back({PieceType::Plain, f.plain, ThermalMaterial::Building,
                            glm::vec4(kObstacleColor, easedOpacity(fadeLevels.building, f.plain,
                                                                   kOccluderFadeOpacity))});
        } else if (f.obstacle >= 0) {
          const tactics::Obstacle& obstacle = obstacles[f.obstacle];
          const PieceType type =
              obstacle.footprint.empty()
                  ? PieceType::Box
                  : (mark && obstacle.kind == tactics::ObstacleKind::Wall &&
                             obstacle.footprint.size() == 4 && obstacle.profile.empty()
                         ? PieceType::WallFaces
                         : PieceType::Obstacle);
          pieces.push_back({type, f.obstacle, ThermalMaterial::Building,
                            glm::vec4(kObstacleColor, easedOpacity(fadeLevels.obstacle, f.obstacle,
                                                                   kOccluderFadeOpacity))});
        } else if (walkSurfaces[f.surface].terrain) {
          pieces.push_back({PieceType::TunnelRoof, f.surface, ThermalMaterial::Concrete,
                            glm::vec4(kDeckColor, easedOpacity(fadeLevels.surface, f.surface,
                                                             kOccluderFadeOpacity))});
        } else {
          pieces.push_back({PieceType::Surface, f.surface, ThermalMaterial::Concrete,
                            glm::vec4(kDeckColor, easedOpacity(fadeLevels.surface, f.surface,
                                                             kOccluderFadeOpacity))});
        }
      }
      refreshBatch(batch, pieces);
    };
    const auto drawRun = [&](const FadedBatch& batch, const FadedBatch::Step& step) {
      litShader_.SetMat4("uModel", glm::mat4(1.0f));
      litShader_.SetMat4("uMVP", viewProj);
      litShader_.SetMat4("uLightSpaceMatrix", lightSpaceMatrix_);
      litShader_.SetVec4("uColor", step.color);
      batch.mesh.DrawIndexRange(step.firstIndex, step.indexCount);
    };
    // `stairs`: -1 draws every interior surface (the colour pass), 1 only
    // the stair flights, 0 only the floor slabs. With `mark` the draws carry
    // the uSurfaceMark class tag for the G-buffer pass feeding
    // CompositeFadedOutlines: a building's floor or stair stays an interior
    // there even at the shell's opacity (3), so its edge against the shell
    // is still outlined; `coveredTag` re-tags the draw as a stair seen
    // through a slab (4).
    const auto drawInteriorGeometry = [&](bool mark, int stairs, bool coveredTag) {
      const std::vector<FadedBatch::Step>& steps = interiorBatch.steps;
      for (size_t i = 0; i < steps.size(); ++i) {
        if (stairs >= 0 && steps[i].stair != stairs) continue;
        FadedBatch::Step step = steps[i];
        // Consecutive runs differing only in what this pass ignores (stair
        // or slab in the colour pass, the opacity class under `coveredTag`)
        // go out as one draw.
        while (step.kind == FadedBatch::Step::Kind::Run && i + 1 < steps.size() &&
               steps[i + 1].kind == FadedBatch::Step::Kind::Run &&
               (stairs < 0 || steps[i + 1].stair == stairs) &&
               steps[i + 1].color == step.color &&
               (!mark || coveredTag || steps[i + 1].pronounced == step.pronounced) &&
               steps[i + 1].firstIndex == step.firstIndex + step.indexCount) {
          step.indexCount += steps[++i].indexCount;
        }
        thermalMaterial(static_cast<ThermalMaterial>(step.material));
        if (mark) litShader_.SetInt("uSurfaceMark", coveredTag ? 4 : (step.pronounced ? 2 : 3));
        if (step.kind == FadedBatch::Step::Kind::Box) {
          const tactics::Obstacle& obstacle = obstacles[step.index];
          DrawBoxLit(litShader_, cubeMesh_, viewProj, lightSpaceMatrix_, obstacle.bounds.min,
                     obstacle.bounds.max - obstacle.bounds.min, step.color);
          continue;
        }
        drawRun(interiorBatch, step);
      }
    };
    const auto drawShellGeometry = [&](bool mark) {
      FadedBatch& batch = (mark ? fadedShellMark_ : fadedShell_)[fadedPane];
      refreshShell(batch, mark);
      if (mark) litShader_.SetInt("uSurfaceMark", 1);
      for (const FadedBatch::Step& step : batch.steps) {
        thermalMaterial(static_cast<ThermalMaterial>(step.material));
        if (step.kind == FadedBatch::Step::Kind::Run) {
          drawRun(batch, step);
        } else if (step.kind == FadedBatch::Step::Kind::Box) {
          const tactics::Obstacle& obstacle = obstacles[step.index];
          // A camera-faded block keeps the soft edge bevel of its opaque
          // drawing (issue #448); the generic attributes carry the box.
          SetCubeBevel(obstacle.bounds.min, obstacle.bounds.max - obstacle.bounds.min);
          DrawBoxLit(litShader_, cubeMesh_, viewProj, lightSpaceMatrix_, obstacle.bounds.min,
                     obstacle.bounds.max - obstacle.bounds.min, step.color);
          ClearCubeBevel();
        } else {
          // A tunnel roof: its drawn slab is the bore (the walk footprint
          // overhangs onto the solid tier), and the paving on it stands
          // proud of the slab, so it goes first to claim its pixels.
          const std::function<bool(int)> otherRoofs = [&](int i) { return i != step.index; };
          const float surfaceOpacity = step.color.a;
          thermalMaterial(ThermalMaterial::Concrete);
          DrawLitVisible(litShader_, terrainSidewalkMesh_, viewProj, lightSpaceMatrix_,
                         glm::vec4(0.36f, 0.37f, 0.39f, surfaceOpacity), onScreen,
                         otherRoofs);
          thermalMaterial(ThermalMaterial::Asphalt);
          DrawLitVisible(litShader_, terrainRoadMesh_, viewProj, lightSpaceMatrix_,
                         glm::vec4(0.13f, 0.14f, 0.16f, surfaceOpacity), onScreen,
                         otherRoofs);
          thermalMaterial(ThermalMaterial::Concrete);
          DrawLitVisible(litShader_, tunnelRoofMesh_, viewProj, lightSpaceMatrix_,
                         glm::vec4(kDeckColor, surfaceOpacity), onScreen, otherRoofs);
        }
      }
    };
    // Window and doorway edges through the floors (PR #304 review): the
    // outline pass only sees the shell where no interior claimed the pixel,
    // so a window or doorway (a real gap between an enterable building's
    // wall pieces) lost its edges wherever a floor slab overlaps it on
    // screen, and the player could not tell where to stand to look (or
    // walk) out. The opening rectangles of every faded enterable building
    // are therefore drawn as faint ink segments. A near wall's (camera on
    // its outer side) everywhere the wall itself did not claim the pixel,
    // at the shell outline's own intensity: where it did,
    // CompositeFadedOutlines sees the wall and draws the frame. A far wall
    // (seen through the building) never reaches the outline pass where the
    // nearer shell covers it on screen, so its openings are drawn
    // everywhere, dimmer than a regular edge (PR #313 review).
    // Depth-tested against the opaque scene like the rest of the
    // see-through pass. A window's rectangle sits on the wall face the
    // camera sees (the outer face of a near wall, the inner face of the far
    // wall seen through the building), which is where the edge pass puts
    // its single frame per opening, so the two line up. A doorway's always
    // sits on the outer face (see below).
    // The same hand-ink draw also carries the outlines of floor slabs
    // covered by other slabs (see coveredSegments below).
    // The segments themselves are costly to work out (the covered-slab
    // sampling below ran ~10 ms per pane per frame with one building's
    // interior in view, issue #400) and only change with the camera or the
    // faded set, so drawOpeningEdgesOverInterior keeps them in
    // openingEdgeCache_ and calls this on a change only.
    const auto buildOpeningEdges = [&](std::vector<glm::vec3>& nearSegments,
                                       std::vector<glm::vec3>& farSegments,
                                       std::vector<glm::vec3>& coveredSegments) {
      const tactics::Scene& scene = game.GetScene();
      // Wall thickness per faded enterable building, read off its wall
      // pieces (ObstacleKind::Wall: sides 0 and 2 are the outer and inner
      // faces); 0 when a building has none.
      std::unordered_map<int, float> wallThickness;
      for (const tactics::Obstacle& w : obstacles) {
        if (w.kind != tactics::ObstacleKind::Wall || w.footprint.size() != 4 ||
            w.building < 0 || !fadedBuilding(w.building) ||
            wallThickness.count(w.building)) {
          continue;
        }
        const glm::vec2 d = w.footprint[1] - w.footprint[0];
        const float len = glm::length(d);
        if (len < 1e-4f) continue;
        const glm::vec2 in(-d.y / len, d.x / len);
        wallThickness[w.building] = std::max(0.0f, glm::dot(w.footprint[3] - w.footprint[0], in));
      }
      for (const tactics::FacadeOpening& o : scene.facadeOpenings) {
        if (o.dead) continue;
        // Enterable buildings only: their windows and doorways are real
        // gaps (a solid building's painted openings have no hole to mark).
        if (o.building < 0 || o.building >= static_cast<int>(scene.buildings.size()) ||
            !fadedBuilding(o.building) || isPlain(o.building) ||
            !scene.buildings[o.building].enterable) {
          continue;
        }
        glm::vec2 a, b;
        if (!tactics::FacadeOpeningEdge(scene, o, &a, &b)) continue;
        const float len = glm::distance(a, b);
        if (len < 1e-4f) continue;
        const glm::vec2 dir = (b - a) / len;
        const glm::vec2 out(dir.y, -dir.x);  // Outward, as OpeningBasisFor.
        glm::vec2 p0 = a + dir * o.u0, p1 = a + dir * o.u1;
        const bool farWall = glm::dot(glm::vec2(cameraPos.x, cameraPos.z) - a, out) < 0.0f;
        // A doorway keeps its frame on the outer wall face from every side:
        // flipping to the inner face whenever the camera looks at the wall
        // from within read as two different doorway outlines (PR #313
        // review). Window frames on a far wall stay on the inner face the
        // camera actually sees, where the edge pass puts its frame.
        if (farWall && o.kind != tactics::FacadeOpening::Kind::Door) {
          const auto t = wallThickness.find(o.building);
          const glm::vec2 inset = out * (t == wallThickness.end() ? 0.0f : t->second);
          p0 -= inset;
          p1 -= inset;
        }
        const glm::vec3 corners[4] = {{p0.x, o.y0, p0.y}, {p1.x, o.y0, p1.y},
                                      {p1.x, o.y1, p1.y}, {p0.x, o.y1, p0.y}};
        std::vector<glm::vec3>& segments = farWall ? farSegments : nearSegments;
        for (int k = 0; k < 4; ++k) {
          segments.push_back(corners[k]);
          segments.push_back(corners[(k + 1) % 4]);
        }
      }
      // Floor slabs underneath other slabs (PR #313 review): the covered
      // part of a slab's outline shows through the slab(s) in front of it,
      // dimmer, like the covered stairs. The outline G-buffer keeps one
      // surface per pixel -- the nearest slab -- so the covered slab's
      // edge can never come out of the edge pass (unlike the stair, whose
      // pixels survive under a slab because the two are distinct classes);
      // it is inked by hand instead: each boundary edge is sampled down to
      // the pieces a nearer faded slab blocks from the camera, and those
      // draw as dim depth-tested lines -- only what would be visible were
      // the covering slabs absent (the opaque scene, figures included,
      // still wins the depth test).
      {
        // XZ bounds of every interior surface, so the per-sample tests below
        // only look at the few surfaces near the sample (a pure prefilter:
        // kNearPad exceeds every reach those tests have).
        constexpr float kNearPad = 0.5f;
        struct SurfaceBox {
          glm::vec2 lo, hi;
          glm::vec3 normal;
        };
        std::vector<SurfaceBox> boxes(walkSurfaces.size());
        for (const FadedOccluder& f : interior) {
          if (f.surface < 0) continue;
          const std::vector<glm::vec3>& v = walkSurfaces[f.surface].vertices;
          if (v.size() < 3) continue;
          SurfaceBox& box = boxes[f.surface];
          box.lo = box.hi = glm::vec2(v[0].x, v[0].z);
          for (const glm::vec3& c : v) {
            box.lo = glm::min(box.lo, glm::vec2(c.x, c.z));
            box.hi = glm::max(box.hi, glm::vec2(c.x, c.z));
          }
          box.normal = PolygonNormal(v);
        }
        const auto nearBox = [&](int surface, float x, float z) {
          const SurfaceBox& box = boxes[surface];
          return x >= box.lo.x - kNearPad && x <= box.hi.x + kNearPad &&
                 z >= box.lo.y - kNearPad && z <= box.hi.y + kNearPad;
        };
        // Non-stair interior surfaces: stairs already show through slabs
        // via the G-buffer re-tag, and nothing meaningfully hides under
        // a stair flight.
        std::vector<int> slabs;
        for (const FadedOccluder& f : interior) {
          if (f.surface >= 0 && !walkSurfaces[f.surface].stair && walkSurfaces[f.surface].vertices.size() >= 3) {
            slabs.push_back(f.surface);
          }
        }
        const auto coveredByOtherSlab = [&](const glm::vec3& p, int self) {
          const glm::vec3 ray = p - cameraPos;
          const float rayLength = glm::length(ray);
          if (rayLength < 1e-3f) return false;
          // The blocker's plane crossing must sit a real step in front of
          // the point, not graze it (an adjacent coplanar patch crosses at
          // the point itself).
          const float tMax = 1.0f - 0.5f / rayLength;
          for (int j : slabs) {
            if (j == self) continue;
            const std::vector<glm::vec3>& v = walkSurfaces[j].vertices;
            const glm::vec3 n = boxes[j].normal;
            const float denom = glm::dot(ray, n);
            if (std::fabs(denom) < 1e-6f) continue;
            const float t = glm::dot(v[0] - cameraPos, n) / denom;
            if (t < 0.01f || t > tMax) continue;
            const glm::vec3 hit = cameraPos + ray * t;
            if (!nearBox(j, hit.x, hit.z)) continue;
            if (tactics::SurfaceContainsXZ(walkSurfaces[j], hit.x, hit.z)) return true;
          }
          return false;
        };
        // A boundary piece with walkable floor just outside at the same
        // height is an internal seam (floors split into convex patches
        // around stairwells; a stair's top edge): the edge pass never inks
        // it in plain view, so it gets no ink through a slab either.
        const auto seamAt = [&](const glm::vec3& p, const glm::vec2& outward, int self) {
          const glm::vec2 q(p.x + outward.x * 0.12f, p.z + outward.y * 0.12f);
          for (const FadedOccluder& f : interior) {
            if (f.surface < 0 || f.surface == self) continue;
            const tactics::WalkSurface& s = walkSurfaces[f.surface];
            if (s.vertices.size() < 3 || !nearBox(f.surface, p.x, p.z)) continue;
            if (tactics::SurfaceContainsXZ(s, q.x, q.y)) {
              if (std::fabs(tactics::SurfaceHeightAt(s, q.x, q.y) - p.y) < 0.2f) return true;
              continue;
            }
            // Where patches meet at a shallow corner, the neighbouring patch
            // is narrower there than the probe distance and the probe lands
            // beyond it, which inked a short stray whisker at the corner
            // (PR #313 review). Lying on the neighbour's outline is the same
            // seam whether or not the probe hit its interior.
            float d2 = std::numeric_limits<float>::max();
            for (size_t e = 0; e < s.vertices.size(); ++e) {
              const glm::vec2 e0(s.vertices[e].x, s.vertices[e].z);
              const glm::vec2 e1(s.vertices[(e + 1) % s.vertices.size()].x,
                                 s.vertices[(e + 1) % s.vertices.size()].z);
              const glm::vec2 d = e1 - e0;
              const float len2 = glm::dot(d, d);
              const glm::vec2 pp(p.x, p.z);
              const float t =
                  len2 < 1e-8f ? 0.0f : std::clamp(glm::dot(pp - e0, d) / len2, 0.0f, 1.0f);
              const glm::vec2 c = e0 + d * t;
              d2 = std::min(d2, glm::dot(pp - c, pp - c));
            }
            if (d2 <= 0.15f * 0.15f &&
                std::fabs(tactics::SurfaceHeightAt(s, p.x, p.z) - p.y) < 0.2f) {
              return true;
            }
          }
          return false;
        };
        for (int i : slabs) {
          const std::vector<glm::vec3>& v = walkSurfaces[i].vertices;
          glm::vec3 centroid(0.0f);
          for (const glm::vec3& c : v) centroid += c;
          centroid /= static_cast<float>(v.size());
          for (size_t k = 0; k < v.size(); ++k) {
            const glm::vec3 a = v[k], b = v[(k + 1) % v.size()];
            const float len = glm::distance(a, b);
            if (len < 1e-4f) continue;
            const glm::vec2 dir((b.x - a.x) / len, (b.z - a.z) / len);
            glm::vec2 outward(dir.y, -dir.x);
            const glm::vec3 mid = 0.5f * (a + b);
            if (outward.x * (mid.x - centroid.x) + outward.y * (mid.z - centroid.z) < 0.0f) {
              outward = -outward;
            }
            const int steps = std::max(1, static_cast<int>(std::ceil(len / 0.4f)));
            int runStart = -1;
            const auto flush = [&](int endStep) {
              if (runStart < 0) return;
              coveredSegments.push_back(glm::mix(a, b, static_cast<float>(runStart) / steps));
              coveredSegments.push_back(glm::mix(a, b, static_cast<float>(endStep) / steps));
              runStart = -1;
            };
            for (int s = 0; s < steps; ++s) {
              const glm::vec3 p = glm::mix(a, b, (s + 0.5f) / steps);
              const bool ink = !seamAt(p, outward, i) && coveredByOtherSlab(p, i);
              if (ink && runStart < 0) runStart = s;
              if (!ink) flush(s);
            }
            flush(steps);
          }
        }
      }
    };
    const auto drawOpeningEdgesOverInterior = [&]() {
      OpeningEdgeCache& cache = openingEdgeCache_[fadedPane];
      uint64_t key = 1469598103934665603ull;
      const auto mix = [&key](const void* data, size_t size) {
        const unsigned char* bytes = static_cast<const unsigned char*>(data);
        for (size_t i = 0; i < size; ++i) {
          key ^= bytes[i];
          key *= 1099511628211ull;
        }
      };
      mix(&cameraPos, sizeof(cameraPos));
      // The batch keys cover the faded pieces and their geometry (the colour
      // pass refreshed both just above).
      mix(&interiorBatch.key, sizeof(interiorBatch.key));
      mix(&fadedShell_[fadedPane].key, sizeof(fadedShell_[fadedPane].key));
      mix(fadeBuilding.data(), fadeBuilding.size());
      mix(plainBuilding.data(), plainBuilding.size());
      for (const tactics::FacadeOpening& o : game.GetScene().facadeOpenings) {
        const int ints[5] = {static_cast<int>(o.kind), o.building, o.obstacle, o.wallEdge,
                             (o.dead ? 1 : 0) | (o.detached ? 2 : 0)};
        const float floats[8] = {o.u0, o.u1, o.y0, o.y1, o.edgeA.x, o.edgeA.y, o.edgeB.x, o.edgeB.y};
        mix(ints, sizeof(ints));
        mix(floats, sizeof(floats));
      }
      if (!cache.valid || cache.key != key) {
        cache.valid = true;
        cache.key = key;
        cache.nearSegments.clear();
        cache.farSegments.clear();
        cache.coveredSegments.clear();
        buildOpeningEdges(cache.nearSegments, cache.farSegments, cache.coveredSegments);
      }
      const std::vector<glm::vec3>& nearSegments = cache.nearSegments;
      const std::vector<glm::vec3>& farSegments = cache.farSegments;
      const std::vector<glm::vec3>& coveredSegments = cache.coveredSegments;
      if (nearSegments.empty() && farSegments.empty() && coveredSegments.empty()) return;
      // Same ink as CompositeFadedOutlines gives a full-strength shell edge.
      const float ink = std::clamp(debug.nprSettings.outlineStrength, 0.0f, 1.0f) *
                        EasedFadeOpacity(maxFadeLevel, kOccluderFadeOpacity) * 0.88f;
      unlitShader_.Use();
      glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
      // GL lines are 1px; the slab outlines are the NPR edge pass at
      // outlineThickness px of reach. Match them by drawing each frame as
      // four taps nudged by half that reach in screen space (NDC offsets).
      const float reach = std::max(debug.nprSettings.outlineThickness, 1.0f) * 0.5f;
      const auto drawThick = [&](const std::vector<glm::vec3>& segments) {
        pathLine_.SetPoints(segments);
        for (int sx = -1; sx <= 1; sx += 2) {
          for (int sy = -1; sy <= 1; sy += 2) {
            const glm::vec3 shift(2.0f * reach * sx / std::max(width, 1),
                                  2.0f * reach * sy / std::max(height, 1), 0.0f);
            unlitShader_.SetMat4("uMVP", glm::translate(glm::mat4(1.0f), shift) * viewProj);
            pathLine_.DrawSegments();
          }
        }
      };
      if (!nearSegments.empty()) {
        // Everywhere the shell did not claim the pixel (bit 2 clear): a
        // floor or stair claimed it (1) or the opening's real hole shows
        // what is behind (0) -- in both cases the outline pass never sees
        // the wall there, so the frame must be inked by hand. Where the
        // wall did claim the pixel (2), CompositeFadedOutlines draws the
        // frame at this same strength, and inking it again would double
        // it. Ground-floor openings rely on the hole case: no slab
        // overlaps them on screen (PR #313 review).
        unlitShader_.SetVec4("uColor", glm::vec4(0.0f, 0.0f, 0.0f, ink));
        glStencilFunc(GL_EQUAL, 0, 0x02);
        drawThick(nearSegments);
      }
      if (!farSegments.empty()) {
        // Far-wall openings get no frame from CompositeFadedOutlines where
        // the nearer shell or a slab hides the wall, which is almost the
        // whole wall, so these draw on every pixel; through a near opening
        // the dim line lands on the outline pass's frame, a slight
        // darkening that still reads as one line.
        unlitShader_.SetVec4("uColor", glm::vec4(0.0f, 0.0f, 0.0f, ink * 0.5f));
        glStencilFunc(GL_ALWAYS, 0, 0xFF);
        drawThick(farSegments);
      }
      if (!coveredSegments.empty()) {
        // Same dim ink as a stair seen through a slab: half the interior
        // layer's outline strength. The four taps of drawThick overlap on
        // most pixels, and blending each one in compounded the dim ink
        // toward a full-strength line (PR #313 review); a free stencil bit
        // (0x04 -- the colour pass leaves 0, 1 and 2) caps every pixel to
        // one blended tap. Nothing reads the stencil after this draw before
        // the pass clears it.
        const float coveredInk = std::clamp(debug.nprSettings.outlineStrength, 0.0f, 1.0f) *
                                 EasedFadeOpacity(maxFadeLevel, kInteriorFadeOpacity) * 0.5f *
                                 0.88f;
        unlitShader_.SetVec4("uColor", glm::vec4(0.0f, 0.0f, 0.0f, coveredInk));
        glStencilFunc(GL_EQUAL, 0, 0x04);
        glStencilOp(GL_KEEP, GL_KEEP, GL_INVERT);
        glStencilMask(0x04);
        drawThick(coveredSegments);
        glStencilMask(0xFF);
        glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
      }
      glStencilFunc(GL_EQUAL, 0, 0xFF);
      glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
      litShader_.Use();
    };
    // NPR: the opaque composite never saw the faded blocks, so they would
    // lose their edges. First re-draw them (depth-tested against the opaque
    // scene) into the G-buffer, tagged; the outlines of just those pixels
    // are composited over the blended result below, at each layer's
    // opacity. The same stencil cap as the colour pass keeps the interior
    // in front of its shell there too.
    if (fadedOutlines) {
      thermalOcclusion_.BeginFaded();
      litShader_.Use();
      glEnable(GL_STENCIL_TEST);
      // Interiors resolve among themselves by depth (BeginFaded leaves
      // depth writes on); the stencil records which class claimed the pixel
      // so later draws can be gated per class. A first-claim cap (GL_EQUAL
      // 0, as the colour pass uses) would let the slab drawn first --
      // nearest surface *center*, not nearest at this pixel -- own pixels
      // where another slab is actually in front, and the slab seen through
      // a window then lost its outline to whatever glancing slab happened
      // to claim its pixels (PR #313 review).
      // Stairs draw first and keep their pixels even under a slab, so the
      // stair outline shows through the floor slabs -- exactly the part
      // that would be visible were the slabs absent (the depth buffer still
      // holds the opaque scene, so anything else occluding the stair wins),
      // dimmer than ink in plain view (PR #313 review). Stencil bits:
      // 0x01 an interior claimed the pixel (the shell is skipped there),
      // 0x02 a stair owns it, 0x04 a slab is nearer (the stair shows
      // through that slab).
      glStencilFunc(GL_ALWAYS, 0x03, 0xFF);
      glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
      glStencilMask(0x03);
      drawInteriorGeometry(true, 1, false);
      // Which stair pixels does a slab cover? Depth-test the slabs against
      // the stair depths, writing nothing but the stencil bit.
      glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
      glDepthMask(GL_FALSE);
      glStencilFunc(GL_EQUAL, 0x06, 0x02);
      glStencilMask(0x04);
      drawInteriorGeometry(true, 0, false);
      glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
      // Re-tag the covered stair pixels as seen-through-a-slab (dim ink);
      // GL_LEQUAL re-accepts exactly the fragments the first pass kept.
      glDepthFunc(GL_LEQUAL);
      glStencilFunc(GL_EQUAL, 0x04, 0x04);
      glStencilMask(0x00);
      drawInteriorGeometry(true, 1, true);
      glDepthFunc(GL_LESS);
      glDepthMask(GL_TRUE);
      // Slabs, by depth among themselves, everywhere no stair owns the pixel.
      glStencilFunc(GL_EQUAL, 0x01, 0x02);
      glStencilOp(GL_KEEP, GL_KEEP, GL_REPLACE);
      glStencilMask(0x01);
      drawInteriorGeometry(true, 0, false);
      // Shell pieces only where no interior claimed the pixel; among
      // themselves the depth test keeps the nearest.
      glStencilFunc(GL_EQUAL, 0, 0x01);
      glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
      glStencilMask(0x00);
      drawShellGeometry(true);
      glStencilMask(0xFF);
      litShader_.SetInt("uSurfaceMark", 0);
      glDisable(GL_STENCIL_TEST);
      glBindFramebuffer(GL_FRAMEBUFFER, sceneTarget);
      glViewport(sceneX, sceneY, width, height);
      glScissor(sceneX, sceneY, width, height);
      glDepthMask(GL_TRUE);
    }
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    glEnable(GL_STENCIL_TEST);
    glStencilFunc(GL_EQUAL, 0, 0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
    drawInteriorGeometry(false, -1, false);
    // Shell claims its pixels as stencil 2 (bit-invert under a 0x02 write
    // mask) so the opening edges can tell them from interior pixels (1).
    glStencilMask(0x02);
    glStencilOp(GL_KEEP, GL_KEEP, GL_INVERT);
    drawShellGeometry(false);
    glStencilMask(0xFF);
    glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
    if (fadedOutlines) drawOpeningEdgesOverInterior();
    litShader_.SetInt("uDisableShadows", sunShadows ? 0 : 1);
    if (fadedAo) {
      // Later lit draws (overlays, the other pane) must not pick up the
      // ghost's backdrop-occlusion shading or keep the AO target bound.
      litShader_.SetVec3("uFadedAoParams", glm::vec3(0.0f));
      glActiveTexture(GL_TEXTURE1);
      glBindTexture(GL_TEXTURE_2D, 0);
      glActiveTexture(GL_TEXTURE0);
    }
    // Later lit draws are not the ghost: no tonemap, and the next pane's
    // capture writes the ambient fraction again.
    if (softLighting) {
      litShader_.SetVec2("uSceneTone", glm::vec2(1.0f, 1.0f));
      litShader_.SetInt("uAmbientAlphaOut", thermalAo ? 1 : 0);
    }
    glDisable(GL_CULL_FACE);
    glFrontFace(GL_CCW);
    glDisable(GL_STENCIL_TEST);
    // Issue #405 crossfade: the transitioning pieces recorded in the opaque
    // pass are blended back over the see-through result at 1 - eased level
    // f, so each pixel reads (1 - f) * opaque + f * see-through. Only the
    // nearest transitioning surface may blend (a building's far walls or
    // floors must not stack up behind its front wall), and the pane's depth
    // buffer must stay as the see-through state has it. So a first pass
    // renders the pieces into a scratch target -- depth, plus each piece's f
    // in the alpha channel -- and the blended pass keeps only the fragments
    // at that depth, depth-tested against the scene but writing no depth.
    // The overlays drawn later read the same target to weight whatever lies
    // behind such a surface by f (CrossfadeWeight in their shaders), so a
    // FOV cone seen through the block fades in and out with it instead of
    // popping.
    if (!fadeTransitions.empty()) {
      litShader_.Use();
      glDisable(GL_BLEND);
      glDisable(GL_STENCIL_TEST);
      // Neither texture may be bound for sampling while it is the target.
      for (const GLenum unit : {kCrossfadeDepthUnit, kCrossfadeFadeUnit}) {
        glActiveTexture(GL_TEXTURE0 + unit);
        glBindTexture(GL_TEXTURE_2D, 0);
      }
      glActiveTexture(GL_TEXTURE0);
      if (crossfadeWidth_ != width || crossfadeHeight_ != height || !crossfadeFbo_) {
        if (!crossfadeFbo_) glGenFramebuffers(1, &crossfadeFbo_);
        if (!crossfadeDepthTex_) glGenTextures(1, &crossfadeDepthTex_);
        if (!crossfadeFadeTex_) glGenTextures(1, &crossfadeFadeTex_);
        const auto allocate = [&](GLuint tex, GLint internalFormat, GLenum format, GLenum type) {
          glBindTexture(GL_TEXTURE_2D, tex);
          glTexImage2D(GL_TEXTURE_2D, 0, internalFormat, width, height, 0, format, type, nullptr);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
          glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
        };
        allocate(crossfadeDepthTex_, GL_DEPTH_COMPONENT24, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT);
        allocate(crossfadeFadeTex_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE);
        glBindTexture(GL_TEXTURE_2D, 0);
        glBindFramebuffer(GL_FRAMEBUFFER, crossfadeFbo_);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D,
                               crossfadeDepthTex_, 0);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D,
                               crossfadeFadeTex_, 0);
        const GLenum colorBuffer = GL_COLOR_ATTACHMENT0;
        glDrawBuffers(1, &colorBuffer);
        crossfadeWidth_ = width;
        crossfadeHeight_ = height;
        glActiveTexture(GL_TEXTURE0);
        glBindTexture(GL_TEXTURE_2D, shadowDepthTex_);
      }
      glBindFramebuffer(GL_FRAMEBUFFER, crossfadeFbo_);
      glViewport(0, 0, width, height);
      glScissor(0, 0, width, height);
      glDepthMask(GL_TRUE);
      glClearColor(0.0f, 0.0f, 0.0f, 0.0f);
      glClear(GL_DEPTH_BUFFER_BIT | GL_COLOR_BUFFER_BIT);
      glDepthFunc(GL_LESS);
      // The lit shader writes the draw's alpha straight through: f.
      for (const FadeTransition& t : fadeTransitions) t.draw(t.fade);
      glBindFramebuffer(GL_FRAMEBUFFER, sceneTarget);
      glViewport(sceneX, sceneY, width, height);
      glScissor(sceneX, sceneY, width, height);
      glActiveTexture(GL_TEXTURE0 + kCrossfadeDepthUnit);
      glBindTexture(GL_TEXTURE_2D, crossfadeDepthTex_);
      glActiveTexture(GL_TEXTURE0 + kCrossfadeFadeUnit);
      glBindTexture(GL_TEXTURE_2D, crossfadeFadeTex_);
      glActiveTexture(GL_TEXTURE0);
      if (crossfadeComposited) {
        glActiveTexture(GL_TEXTURE0 + kCrossfadeColorUnit);
        glBindTexture(GL_TEXTURE_2D, crossfadeColorTex_);
        glActiveTexture(GL_TEXTURE0);
        litShader_.SetInt("uCrossfadeSample", 1);
      }
      litShader_.SetInt("uCrossfadeNearest", 1);
      litShader_.SetVec2("uCrossfadeOrigin", glm::vec2(static_cast<float>(sceneX),
                                                       static_cast<float>(sceneY)));
      glEnable(GL_BLEND);
      glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
      glDepthMask(GL_FALSE);
      glDepthFunc(GL_LEQUAL);
      for (const FadeTransition& t : fadeTransitions) {
        thermalMaterial(t.material);
        t.draw(1.0f - t.fade);
      }
      glDepthFunc(GL_LESS);
      litShader_.SetInt("uCrossfadeNearest", 0);
      litShader_.SetInt("uCrossfadeSample", 0);
      // AO view: the rest of the opaque image (the contact shading the
      // blocks cast around them) blends in too, except where see-through
      // geometry was drawn (stencil set above), whose look it would wash
      // out. Pieces that started together share one level; with several,
      // the most opaque one sets the weight.
      if (crossfadeComposited) {
        float fade = 1.0f;
        for (const FadeTransition& t : fadeTransitions) fade = std::min(fade, t.fade);
        glEnable(GL_STENCIL_TEST);
        glStencilFunc(GL_EQUAL, 0, 0xFF);
        glStencilOp(GL_KEEP, GL_KEEP, GL_KEEP);
        glDisable(GL_DEPTH_TEST);
        crossfadeHaloShader_.Use();
        crossfadeHaloShader_.SetInt("uCrossfadeDepth", static_cast<int>(kCrossfadeDepthUnit));
        crossfadeHaloShader_.SetInt("uCrossfadeColor", static_cast<int>(kCrossfadeColorUnit));
        crossfadeHaloShader_.SetVec2("uCrossfadeOrigin", glm::vec2(static_cast<float>(sceneX),
                                                                   static_cast<float>(sceneY)));
        crossfadeHaloShader_.SetFloat("uAlpha", 1.0f - fade);
        if (!crossfadeVao_) glGenVertexArrays(1, &crossfadeVao_);
        glBindVertexArray(crossfadeVao_);
        glDrawArrays(GL_TRIANGLES, 0, 3);
        glBindVertexArray(0);
        glEnable(GL_DEPTH_TEST);
        glDisable(GL_STENCIL_TEST);
        litShader_.Use();
      }
      glDepthMask(GL_TRUE);
      glDisable(GL_BLEND);
    }
    glClear(GL_STENCIL_BUFFER_BIT);  // Later passes expect a clean stencil.
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
    if (fadedOutlines) {
      thermalOcclusion_.CompositeFadedOutlines(sceneTarget, sceneX, sceneY, view, proj,
                                               debug.nprSettings,
                                               EasedFadeOpacity(maxFadeLevel, kOccluderFadeOpacity),
                                               EasedFadeOpacity(maxFadeLevel, kInteriorFadeOpacity));
    }
  }

  // The overlays below fade with any block mid-transition (see the crossfade).
  SetCrossfadeOverlay(!fadeTransitions.empty(), sceneX, sceneY);

  if (debug.thermal) ApplyThermalSensor(sceneX, sceneY, width, height);

  // Navmesh boundary debug overlay (opaque lines, depth-tested like the
  // scene geometry so cells hidden behind obstacles/hills read correctly).
  if (overlays.navMeshDebug) {
    unlitShader_.Use();
    DrawNavMeshDebug(unlitShader_, pathLine_, viewProj, *overlays.navMeshDebug, terrain);
  }

  // Rings sit on whatever flat slab (sidewalk) is under them, not inside it.
  const auto OnSurface = [&](glm::vec3 position) {
    for (const AABB& slab : game.GetScene().sidewalks) {
      if (position.x >= slab.min.x && position.x <= slab.max.x && position.z >= slab.min.z &&
          position.z <= slab.max.z) {
        position.y = std::max(position.y, slab.max.y);
      }
    }
    for (const tactics::RoadSurface& sidewalk : game.GetScene().sidewalkSurfaces) {
      if (PatchContainsXZ(sidewalk, position.x, position.z)) {
        position.y = std::max(position.y, terrain.Empty() ? sidewalk.vertices.front().y
                         : terrain.MeshHeightAt(position.x, position.z) + 0.12f);
      }
    }
    return position;
  };
  // Unit normal of the walk surface under `position`: a ramp/deck plane, the
  // terrain slope, or straight up on flat slabs and ground.
  const auto SurfaceNormal = [&](const glm::vec3& position) {
    for (const tactics::WalkSurface& surface : game.GetScene().walkSurfaces) {
      if (surface.vertices.size() < 3) continue;
      if (!tactics::SurfaceContainsXZ(surface, position.x, position.z)) continue;
      if (std::fabs(tactics::SurfaceHeightAt(surface, position.x, position.z) - position.y) > 0.3f)
        continue;
      glm::vec3 n = PolygonNormal(surface.vertices);
      if (glm::length(n) < 1e-6f) continue;
      n = glm::normalize(n);
      return n.y < 0.0f ? -n : n;
    }
    const tactics::HeightField& ground = game.GetScene().ground;
    if (!ground.Empty() && std::fabs(ground.HeightAt(position.x, position.z) - position.y) < 0.3f) {
      const float h = 0.5f * ground.step;
      const float dx = ground.HeightAt(position.x + h, position.z) - ground.HeightAt(position.x - h, position.z);
      const float dz = ground.HeightAt(position.x, position.z + h) - ground.HeightAt(position.x, position.z - h);
      return glm::normalize(glm::vec3(-dx / (2.0f * h), 1.0f, -dz / (2.0f * h)));
    }
    return glm::vec3(0.0f, 1.0f, 0.0f);
  };
  const auto DrawHighlightOnSurface = [&](const glm::vec3& position, const glm::vec4& color) {
    DrawHighlight(unlitShader_, highlightRing_, viewProj, OnSurface(position), color,
                  SurfaceNormal(position));
  };
  // Each pane shows only its own team's FOV cones -- your own vision,
  // not intel about what the enemy can see. Translucent overlay: blend
  // on, no depth writes (so it never occludes anything drawn after it).
  // Every cone in a pane shares identical color+alpha, so where
  // teammates' cones overlap, blending each one in would compound into
  // a darker/more opaque patch that isn't actually meaningful (it's
  // still just this team's own vision). The stencil buffer (cleared per
  // pane above) caps each pixel to a single cone's worth of blending:
  // the first cone to touch a pixel blends and claims it (stencil
  // 0 -> 1), any later cone covering that same pixel is discarded, so
  // overlaps read as one flat shade instead of stacking.
  colorShader_.Use();
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  glDepthMask(GL_FALSE);
  glEnable(GL_STENCIL_TEST);
  glStencilFunc(GL_EQUAL, 0, 0xFF);
  glStencilOp(GL_KEEP, GL_KEEP, GL_INCR);
  // The cone sits a hair above the ground; on a large map the depth buffer's
  // resolution at distance exceeds that gap, so bias it toward the camera to
  // avoid z-fighting speckle.
  glEnable(GL_POLYGON_OFFSET_FILL);
  glPolygonOffset(-2.0f, -4.0f);
  // Thermal view: the tint strength is a debug-panel slider (the pale
  // black-hot world needs a different level than the normal view).
  const float fovAlpha = debug.thermal ? debug.thermalFovAlpha : 0.15f;
  const glm::vec3 ghostFovColor =
      !debug.thermal ? glm::vec3(0.3f, 0.9f, 0.4f)
                     : (debug.thermalBlackHot ? kThermalGreenDark : kThermalGreen);
  const glm::vec4 ghostFovTint(ghostFovColor, 0.11f);
  // Planned-move ghosts' preview FOV rides in the own team's mask pass as a
  // second tint layer (composited over the team's), saving a full re-draw of
  // the receiver scene per ghost pass.
  bool ghostsInTeamPass = false;
  const auto drawTeamFov = [&](Team fovTeam) {
    if (fovOverlayMode_ == FovOverlayMode::ShadowMap) {
      // Issue #110 prototype: projective per-unit mask instead of the
      // analytic ground overlay, one pass for the whole team.
      const glm::vec4 teamColor = fovTeam == Team::Blue ? glm::vec4(0.2f, 0.45f, 0.95f, fovAlpha)
                                                        : glm::vec4(0.9f, 0.25f, 0.22f, fovAlpha);
      std::vector<FovMask> masks = fovTeam == team ? teamFovMasks : otherFovMasks;
      if (fovTeam == team) {
        for (FovMask ghost : ghostFovMasks) {
          ghost.layer = 1;
          masks.push_back(ghost);
        }
        ghostsInTeamPass = true;
      }
      DrawFovMasks(masks, teamColor, viewProj, drawTerrain, mapHalfExtent, game.GetScene().mapRadius,
                   !debug.disableTrees, skipFacade, ghostFovTint);
      colorShader_.Use();
    } else {
      const auto build = [&](const Unit& unit) {
        return BuildFovCone(unit, game.SightObstacles(), sidewalks, mapHalfExtent,
                            game.GetScene().mapRadius, terrain,
                            game.GetScene().sidewalkSurfaces, game.GetScene().walkSurfaces);
      };
      for (const Unit& unit : game.GetScene().units) {
        if (debug.disableFov || !unit.alive || unit.team != fovTeam) continue;
        auto cached = std::find_if(fovConeCache_.begin(), fovConeCache_.end(),
                                   [&](const auto& entry) { return entry.unitId == unit.id; });
        const glm::vec3 eye = unit.EyePosition();
        if (cached == fovConeCache_.end()) {
          fovConeCache_.push_back(
              {unit.id, eye, unit.VisualYaw(), game.SightRevision(), build(unit)});
          cached = fovConeCache_.end() - 1;
        } else if (cached->eye != eye || cached->facingYaw != unit.VisualYaw() ||
                   cached->sightRevision != game.SightRevision()) {
          cached->sightRevision = game.SightRevision();
          cached->eye = eye;
          cached->facingYaw = unit.VisualYaw();
          cached->points = build(unit);
        }
        DrawFovCone(colorShader_, fovConeMesh_, viewProj, unit, cached->points, nullptr, fovAlpha);
      }
    }
  };
  drawTeamFov(team);
  if (overlays.spectatorFov) {
    // Fresh stencil so the other team's cones blend over (not instead of) these.
    glStencilMask(0xFF);
    glClear(GL_STENCIL_BUFFER_BIT);
    drawTeamFov(team == Team::Blue ? Team::Red : Team::Blue);
  }
  glDisable(GL_STENCIL_TEST);
  // Free-aim (issue #129): the aiming figure's acid-green 360-degree LOS
  // highlight -- the shadow-map mask shader, so it tints every surface the
  // figure could aim at directly (building walls and roofs included, not
  // just the ground). The figure turns to shoot, so its facing doesn't gate
  // the sweep: three 120-degree sectors tile the full circle, in one pass.
  // Own stencil pass so it layers over the team's FOV tint.
  if (aimSweep) {
    glEnable(GL_STENCIL_TEST);
    glStencilMask(0xFF);
    glClear(GL_STENCIL_BUFFER_BIT);
    DrawFovMasks(aimFovMasks, glm::vec4(aimColor, 0.22f), viewProj, drawTerrain, mapHalfExtent,
                 game.GetScene().mapRadius, !debug.disableTrees, skipFacade);
    colorShader_.Use();
  }
  // Planned-move ghosts' preview FOV (when not already folded into the team pass), in the highlight green of the ghost
  // wireframe. Own stencil pass so it layers over the team's FOV tint.
  if (!ghostFovMasks.empty() && !ghostsInTeamPass) {
    glEnable(GL_STENCIL_TEST);
    glStencilMask(0xFF);
    glClear(GL_STENCIL_BUFFER_BIT);
    DrawFovMasks(ghostFovMasks, ghostFovTint, viewProj, drawTerrain, mapHalfExtent,
                 game.GetScene().mapRadius, !debug.disableTrees, skipFacade, glm::vec4(0.0f));
    colorShader_.Use();
  }
  glDisable(GL_STENCIL_TEST);
  // Shot probability cones are setup feedback, drawn over the FOV overlay:
  // the selected figure gets one while choosing a target, and every planned
  // shot keeps its cone until the round is committed (like a planned move's
  // path and destination ghost).
  const bool planning =
      game.Mode() != InputMode::GameOver && game.Mode() != InputMode::Executing;
  // Every rendered figure other than the shooter can catch the cone's light,
  // so anything standing in the beam is highlighted before it is targeted.
  const auto coneLitUnits = [&](const Unit& shooter) {
    std::vector<const Unit*> lit;
    for (const Unit& other : game.GetScene().units) {
      if (other.id == shooter.id) continue;
      if (!IsUnitVisibleForRender(other, team, fogActive, visibility, game.GetScene())) continue;
      lit.push_back(&other);
    }
    return lit;
  };
  const auto drawSelector = [&](const glm::vec3& point) {
    if (diorama) AmbientOcclusion::SetMaskWrites(true);
    DrawAimMarker(colorShader_, aimOverlayMesh_, viewProj, point, aimColor);
    if (diorama) AmbientOcclusion::SetMaskWrites(false);
  };
  const Unit* aimingShooter = nullptr;
  if (overlays.selectionHighlight && overlays.showShotCone) {
    if (const Unit* selected = game.FindUnit(*game.SelectedUnitId())) {
      if (selected->alive) {
        // Depth-tested against the world so ground, slabs and walls cut the
        // cone off; LEQUAL lets the footprint pass land on the very surfaces
        // already in the depth buffer.
        glEnable(GL_DEPTH_TEST);
        glDepthFunc(GL_LEQUAL);
        // With a free-aim point placed, the cone previews that shot: it
        // leaves the turned figure and may pitch toward a sky/elevated aim.
        // After a chained move the shot leaves from where the figure will
        // stand, not where it stands now.
        const Unit shooterAtStart = game.SlotStartUnit(*selected);
        DrawShotCone(viewProj, shooterAtStart, coneLitUnits(*selected), obstacles,
                     game.GetScene().sidewalks, game.GetScene().mapHalfExtent,
                     game.SightRevision(),
                     overlays.aimConeTarget ? &*overlays.aimConeTarget : nullptr);
        glDepthFunc(GL_LESS);
        aimingShooter = selected;
      }
    }
  }
  if (planning) {
    for (const Unit& unit : game.GetScene().units) {
      if (!unit.alive || (!overlays.spectatorFov && unit.team != team) ||
          unit.plan.type != tactics::PlannedActionType::Shoot || &unit == aimingShooter) {
        continue;
      }
      // A planned locked shot aims its cone at the target's torso -- the
      // same point the burst's bullets will be aimed at (and the same
      // marker used while staging the lock), so the footprint shader keeps
      // painting the hit odds on the figure until the commit instead of
      // falling back to the figure's old facing.
      std::optional<glm::vec3> coneAim;
      if (unit.plan.hasAimPoint) {
        coneAim = unit.plan.aimPoint;
      } else if (const Unit* lockTarget = game.FindUnit(unit.plan.shootTargetId)) {
        coneAim = lockTarget->position +
                  glm::vec3(0.0f, tactics::constants::kTorsoAimHeight, 0.0f);
      }
      // The shot leaves from where the chain before it has taken the figure.
      std::vector<const tactics::PlannedAction*> before;
      for (const tactics::PlannedAction& a : unit.carry) before.push_back(&a);
      for (const tactics::PlannedAction& a : unit.planPrefix) before.push_back(&a);
      const Unit shooterAtStart = tactics::ChainStandIn(unit, before);
      glEnable(GL_DEPTH_TEST);
      glDepthFunc(GL_LEQUAL);
      DrawShotCone(viewProj, shooterAtStart, coneLitUnits(unit), obstacles,
                   game.GetScene().sidewalks, game.GetScene().mapHalfExtent,
                   game.SightRevision(), coneAim ? &*coneAim : nullptr);
      glDepthFunc(GL_LESS);
      // A planned shot keeps its "+" selector until the commit, like a
      // planned move keeps its destination ghost.
      if (coneAim) drawSelector(*coneAim);
    }
  }
  // The unconfirmed "+" selector the aiming player has placed, acid green
  // like the LOS highlight.
  if (overlays.aimMarker) {
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LEQUAL);
    drawSelector(*overlays.aimMarker);
    glDepthFunc(GL_LESS);
  }
  glDisable(GL_POLYGON_OFFSET_FILL);
  unlitShader_.Use();

  // Zipline cable: post top to post top, with a slight sag.
  const auto cablePoints = [](const tactics::Zipline& line) {
    constexpr int kPieces = 10;
    constexpr float kSag = 0.3f;
    const glm::vec3 up(0.0f, tactics::constants::kZiplinePostHeight, 0.0f);
    std::vector<glm::vec3> points;
    for (int i = 0; i <= kPieces; ++i) {
      const float t = static_cast<float>(i) / kPieces;
      points.push_back(glm::mix(line.a, line.b, t) + up -
                       glm::vec3(0.0f, kSag * 4.0f * t * (1.0f - t), 0.0f));
    }
    return points;
  };
  unlitShader_.SetMat4("uMVP", viewProj);
  unlitShader_.SetVec4("uColor", glm::vec4(0.12f, 0.12f, 0.12f, 1.0f));
  for (const tactics::Zipline& line : game.GetScene().ziplines) {
    if (line.dead) continue;
    pathLine_.SetPoints(cablePoints(line));
    pathLine_.Draw();
  }

  // Builds one reach field's glow + boundary geometry (see below) in `color`,
  // appending to `fill`/`border`. Shared by the walk region and the zipline
  // regions, which only differ in tint. With `cover` given, the fill is the
  // schematic cover marks instead of the budget glow (issue #292): a solid
  // rectangle at tactical cover (a corner or car side to peek from), 45-degree
  // stripes along flat wall cover, and nothing at all -- no gradient -- where
  // the boundary is only the movement budget running out.
  // Turns segment endpoint pairs into a flat ribbon of constant world width
  // (a GL line is always one pixel), up-facing, ends extended by half the
  // width so consecutive segments overlap instead of leaving joint gaps.
  const auto ribbonize = [](const std::vector<glm::vec3>& segs, float width) {
    std::vector<glm::vec3> tris;
    tris.reserve(segs.size() * 3);
    const float h = 0.5f * width;
    for (size_t i = 0; i + 1 < segs.size(); i += 2) {
      glm::vec3 d = segs[i + 1] - segs[i];
      glm::vec2 dir(d.x, d.z);
      const float len = glm::length(dir);
      if (len < 1e-6f) continue;
      dir /= len;
      const glm::vec3 t(dir.x * h, 0.0f, dir.y * h);
      const glm::vec3 n(-dir.y * h, 0.0f, dir.x * h);
      const glm::vec3 a = segs[i] - t, b = segs[i + 1] + t;
      glm::vec3 q[4] = {a - n, b - n, b + n, a + n};
      // Wind counter-clockwise seen from above.
      const float facing = (q[1].z - q[0].z) * (q[2].x - q[0].x) -
                           (q[1].x - q[0].x) * (q[2].z - q[0].z);
      if (facing < 0.0f) std::swap(q[1], q[3]);
      for (int k : {0, 1, 2, 0, 2, 3}) tris.push_back(q[k]);
    }
    return tris;
  };
  constexpr float kBoundaryWidth = 0.07f;  // World units.
  // Alpha factor for boundary segments running under a higher reached storey
  // (issue #292 follow-up): still visible through the faded building, but
  // clearly behind the floor drawn over them.
  constexpr float kOccludedBoundaryAlpha = 0.35f;
  const auto appendFrontier = [&](const tactics::ReachField& f,
                                  const tactics::CoverMap* cover, const glm::vec3& color,
                                  std::vector<ColorTriangleMesh::Vertex>& fill,
                                  std::vector<glm::vec3>& border,
                                  std::vector<glm::vec3>& borderDim) {
    constexpr float kY = 0.03f;
    constexpr float kSlabOffset = 0.015f;  // Above a sidewalk slab's top face.
    constexpr float kFadeWidth = 0.8f;   // World units from boundary to transparent.
    constexpr float kEdgeAlpha = 0.65f;  // Fill alpha right at the boundary.
    const int nx = f.nx, nz = f.nz;
    const SidewalkPatchIndex sidewalkIndex(game.GetScene().sidewalkSurfaces);

    // Nodes whose surface heights differ by more than a step belong to
    // different walk layers (deck vs. ground, or either side of a deck
    // edge). Nothing -- distance, blur, triangles -- may span them, or the
    // frontier hangs off the deck edge as vertical curtains.
    constexpr float kLayerStep = 0.6f;
    const auto sameLayer = [&](int ax, int az, int bx, int bz) {
      if (f.surfaceY.size() != static_cast<size_t>(nx) * nz) return true;
      return std::abs(f.surfaceY[az * nx + ax] - f.surfaceY[bz * nx + bx]) <= kLayerStep;
    };
    const std::vector<float> g = SmoothFrontierSignedDepth(f);

    struct Pt {
      glm::vec3 p;
      float g;
      // Budget-glow weight: 1 where the nearby boundary is the move budget
      // running out, 0 where it is an obstacle outline (per field.wallDist),
      // so the gradient glow marks only the budget arc and obstacles carry
      // nothing but their cover marks (issue #292).
      float w = 1.0f;
    };

    // Cover-zone rectangles (issue #292), per feet height so decks and the
    // ground see their own walls. Obstacles are pre-filtered to the field's
    // bounds; the full list can be huge.
    std::vector<tactics::Obstacle> nearbyObstacles;
    if (cover) {
      const float margin = kFadeWidth + tactics::kCoverEdgeReach + 1.0f;
      const float x0 = f.minX - margin, x1 = f.minX + nx * f.step + margin;
      const float z0 = f.minZ - margin, z1 = f.minZ + nz * f.step + margin;
      for (const tactics::Obstacle& o : game.SightObstacles()) {
        const tactics::AABB& b = o.bounds;
        if (b.max.x >= x0 && b.min.x <= x1 && b.max.z >= z0 && b.min.z <= z1) {
          nearbyObstacles.push_back(o);
        }
      }
    }
    // Each rect carries its XZ bounds so the per-cell loop below can reject
    // far-away rects without clipping.
    struct BoundedRect {
      tactics::CoverZoneRect r;
      glm::vec2 bmin{0.0f}, bmax{0.0f};
    };
    std::map<int, std::vector<BoundedRect>> rectsByLevel;
    const auto rectsFor = [&](float feetY) -> const std::vector<BoundedRect>& {
      const int key = static_cast<int>(std::lround(feetY / kLayerStep));
      auto it = rectsByLevel.find(key);
      if (it == rectsByLevel.end()) {
        std::vector<BoundedRect> bounded;
        for (const tactics::CoverZoneRect& r :
             tactics::CoverZoneRects(nearbyObstacles, feetY, kFadeWidth)) {
          BoundedRect br{r, r.origin, r.origin};
          for (const glm::vec2& c : {r.origin + r.along * r.length,
                                     r.origin + r.out * r.depth,
                                     r.origin + r.along * r.length + r.out * r.depth}) {
            br.bmin = glm::min(br.bmin, c);
            br.bmax = glm::max(br.bmax, c);
          }
          bounded.push_back(br);
        }
        it = rectsByLevel.emplace(key, std::move(bounded)).first;
      }
      return it->second;
    };
    const std::vector<AABB>& slabs = game.GetScene().sidewalks;
    // Clips a convex polygon to a slab's XZ footprint (Sutherland-Hodgman),
    // interpolating the field value, and lifts it onto the slab's top.
    auto clipToSlab = [&](const std::vector<Pt>& in, const AABB& slab) {
      std::vector<Pt> poly = in;
      for (int edge = 0; edge < 4 && !poly.empty(); ++edge) {
        const float bound = edge == 0 ? slab.min.x : edge == 1 ? slab.max.x
                            : edge == 2 ? slab.min.z : slab.max.z;
        const auto coord = [&](const Pt& q) { return edge < 2 ? q.p.x : q.p.z; };
        const auto inside = [&](const Pt& q) {
          return edge % 2 == 0 ? coord(q) >= bound : coord(q) <= bound;
        };
        std::vector<Pt> out;
        for (size_t v = 0; v < poly.size(); ++v) {
          const Pt& cur = poly[v];
          const Pt& prev = poly[(v + poly.size() - 1) % poly.size()];
          if (inside(cur) != inside(prev)) {
            const float t = (bound - coord(prev)) / (coord(cur) - coord(prev));
            out.push_back({prev.p + (cur.p - prev.p) * t, prev.g + (cur.g - prev.g) * t,
                           prev.w + (cur.w - prev.w) * t});
          }
          if (inside(cur)) out.push_back(cur);
        }
        poly = std::move(out);
      }
      for (Pt& q : poly) q.p.y = slab.max.y + kSlabOffset;
      return poly;
    };
    auto toVertex = [&](const Pt& q) {
      const float open = q.w * std::clamp(1.0f - q.g / kFadeWidth, 0.0f, 1.0f);
      return ColorTriangleMesh::Vertex{q.p, glm::vec4(color, kEdgeAlpha * open)};
    };
    // Fans around the vertex average rather than vertex 0: a fan from a
    // corner interpolates alpha along one diagonal, which shows as faint
    // diagonal stripes in the gradient. The centre carries the mean field
    // value, so the ramp is symmetric.
    auto emitFan = [&](const std::vector<Pt>& poly) {
      if (poly.size() < 3) return;
      Pt c{glm::vec3(0.0f), 0.0f};
      c.w = 0.0f;
      for (const Pt& q : poly) {
        c.p += q.p;
        c.g += q.g;
        c.w += q.w;
      }
      c.p /= static_cast<float>(poly.size());
      c.g /= static_cast<float>(poly.size());
      c.w /= static_cast<float>(poly.size());
      for (size_t k = 0; k < poly.size(); ++k) {
        fill.push_back(toVertex(c));
        fill.push_back(toVertex(poly[k]));
        fill.push_back(toVertex(poly[(k + 1) % poly.size()]));
      }
    };
    // Schematic cover marks (issue #292): tactical cover is a solid
    // rectangle along the wall stretch beside an open corner, flat cover the
    // same rectangle filled with crisp 45-degree world-space stripes --
    // constant alpha, no gradients, so the two read apart at a glance. The
    // marks are the only fill in cover mode: open ground and obstacle
    // outlines get just the thin boundary line. Each cell's reach polygon is
    // clipped to the cover rectangles exactly, so mark edges are the walls'
    // own lines, not the sampling grid.
    // Clips a convex polygon in place to dot(p.xz, dir) <= bound.
    const auto clipHalfPlane = [](std::vector<glm::vec3>& poly, const glm::vec2& dir,
                                  float bound) {
      std::vector<glm::vec3> out;
      out.reserve(poly.size() + 2);
      for (size_t v = 0; v < poly.size(); ++v) {
        const glm::vec3& cur = poly[v];
        const glm::vec3& prev = poly[(v + poly.size() - 1) % poly.size()];
        const float dc = cur.x * dir.x + cur.z * dir.y - bound;
        const float dp = prev.x * dir.x + prev.z * dir.y - bound;
        if ((dc <= 0.0f) != (dp <= 0.0f)) out.push_back(prev + (cur - prev) * (dp / (dp - dc)));
        if (dc <= 0.0f) out.push_back(cur);
      }
      poly = std::move(out);
    };
    // Emits one convex mark polygon (and its copies on raised sidewalk
    // slabs) at the flat mark alpha.
    const auto emitMarkPoly = [&](const std::vector<glm::vec3>& poly) {
      const auto fan = [&](const std::vector<glm::vec3>& q) {
        for (size_t k = 1; k + 1 < q.size(); ++k) {
          fill.push_back({q[0], glm::vec4(color, kEdgeAlpha)});
          fill.push_back({q[k], glm::vec4(color, kEdgeAlpha)});
          fill.push_back({q[k + 1], glm::vec4(color, kEdgeAlpha)});
        }
      };
      if (poly.size() < 3) return;
      fan(poly);
      for (const AABB& slab : slabs) {
        std::vector<glm::vec3> onSlab = poly;
        clipHalfPlane(onSlab, {-1.0f, 0.0f}, -slab.min.x);
        clipHalfPlane(onSlab, {1.0f, 0.0f}, slab.max.x);
        clipHalfPlane(onSlab, {0.0f, -1.0f}, -slab.min.z);
        clipHalfPlane(onSlab, {0.0f, 1.0f}, slab.max.z);
        if (onSlab.size() < 3) continue;
        for (glm::vec3& p : onSlab) p.y = slab.max.y + kSlabOffset;
        fan(onSlab);
      }
    };
    // Stripe pattern for flat cover, in u = x + z (unnormalized 45-degree
    // coordinate): a stripe covers the first half of each period.
    constexpr float kStripePeriod = 0.6f;
    const auto emitMarks = [&](const std::vector<Pt>& region, float feetY) {
      if (region.size() < 3) return;
      std::vector<glm::vec3> base(region.size());
      glm::vec2 cellMin(region[0].p.x, region[0].p.z), cellMax = cellMin;
      for (size_t k = 0; k < region.size(); ++k) {
        base[k] = region[k].p;
        cellMin = glm::min(cellMin, glm::vec2(base[k].x, base[k].z));
        cellMax = glm::max(cellMax, glm::vec2(base[k].x, base[k].z));
      }
      for (const BoundedRect& br : rectsFor(feetY)) {
        if (br.bmin.x > cellMax.x || br.bmax.x < cellMin.x || br.bmin.y > cellMax.y ||
            br.bmax.y < cellMin.y) {
          continue;
        }
        const tactics::CoverZoneRect& r = br.r;
        const float o = glm::dot(r.origin, r.out);
        const float a = glm::dot(r.origin, r.along);
        std::vector<glm::vec3> piece = base;
        clipHalfPlane(piece, -r.out, -o);
        clipHalfPlane(piece, r.out, o + r.depth);
        clipHalfPlane(piece, -r.along, -a);
        clipHalfPlane(piece, r.along, a + r.length);
        if (piece.size() < 3) continue;
        if (r.tactical) {
          emitMarkPoly(piece);
          continue;
        }
        float umin = piece[0].x + piece[0].z, umax = umin;
        for (const glm::vec3& p : piece) {
          umin = std::min(umin, p.x + p.z);
          umax = std::max(umax, p.x + p.z);
        }
        for (int k = static_cast<int>(std::floor(umin / kStripePeriod));
             k <= static_cast<int>(std::floor(umax / kStripePeriod)); ++k) {
          std::vector<glm::vec3> stripe = piece;
          clipHalfPlane(stripe, {-1.0f, -1.0f}, -k * kStripePeriod);
          clipHalfPlane(stripe, {1.0f, 1.0f}, (k + 0.5f) * kStripePeriod);
          emitMarkPoly(stripe);
        }
      }
    };
    for (int iz = 0; iz + 1 < nz; ++iz) {
      for (int ix = 0; ix + 1 < nx; ++ix) {
        const int cx[4] = {ix, ix + 1, ix + 1, ix};
        const int cz[4] = {iz, iz, iz + 1, iz + 1};
        Pt quad[4];
        bool anyIn = false;
        for (int k = 0; k < 4; ++k) {
          const int idx = cz[k] * nx + cx[k];
          // Glow only where the boundary is the budget: beside an obstacle
          // outline (wallDist and the boundary depth agree) the gradient is
          // muted, so the obstacle carries only its cover marks.
          float openGlow = 1.0f;
          if (f.wallDist.size() == g.size() && std::isfinite(f.wallDist[idx])) {
            openGlow = std::clamp((f.wallDist[idx] - std::max(g[idx], 0.0f)) / (2.0f * f.step),
                                  0.0f, 1.0f);
          }
          quad[k] = {f.Node(cx[k], cz[k]), g[idx], openGlow};
          // Each node rides the terrain under it (HeightAt is 0 on flat
          // maps); the 0.25-unit grid is fine enough that the linear
          // contour/edge interpolation below stays on the slope.
          if (const std::optional<float> top =
                  sidewalkIndex.TopAt(quad[k].p.x, quad[k].p.z)) {
            quad[k].p.y = std::max(quad[k].p.y, terrain.Empty()
                              ? *top
                              : terrain.MeshHeightAt(quad[k].p.x, quad[k].p.z) + 0.12f);
          }
          quad[k].p.y += kY;
          anyIn |= quad[k].g > 0.0f;
        }
        if (!anyIn) continue;
        // Never triangulate across a layer step (deck/roof edge): each layer
        // present in the cell renders its own piece, with the corners on the
        // other layer(s) turned into virtual unreached nodes at its height.
        // Rendering every layer (not just the deepest) keeps both sides' fill
        // and line continuous along the step instead of alternating by which
        // layer happens to dominate each cell. The virtual corner carries the
        // exact distance to the level-edge line where one was measured
        // (issue #292), so the crossing interpolates onto the real cliff /
        // deck-edge geometry instead of the grid rasterisation of the step.
        bool used[4] = {false, false, false, false};
        for (int g0 = 0; g0 < 4; ++g0) {
          if (used[g0]) continue;
          bool member[4];
          int dom = g0;
          for (int k = 0; k < 4; ++k) {
            member[k] = !used[k] && sameLayer(cx[g0], cz[g0], cx[k], cz[k]);
            if (member[k]) {
              used[k] = true;
              if (quad[k].g > quad[dom].g) dom = k;
            }
          }
          if (quad[dom].g <= 0.0f) continue;
          Pt cell[4];
          for (int k = 0; k < 4; ++k) {
            cell[k] = quad[k];
            if (member[k]) continue;
            const int idx = cz[k] * nx + cx[k];
            float virtualG = -0.5f * f.step;
            if (f.edgeDist.size() == g.size() && std::isfinite(f.edgeDist[idx]) &&
                f.edgeDist[idx] <= 3.0f * f.step) {
              virtualG = -(f.edgeDist[idx] + kLevelEdgeInset);
            }
            cell[k].p.y = quad[dom].p.y;
            cell[k].g = virtualG;
            cell[k].w = quad[dom].w;
          }
          // Clip the cell to g >= 0 (Sutherland-Hodgman against the field).
          std::vector<Pt> poly;
          for (int k = 0; k < 4; ++k) {
            const Pt& a = cell[k];
            const Pt& b = cell[(k + 1) % 4];
            const bool ain = a.g >= 0.0f, bin = b.g >= 0.0f;
            if (ain) poly.push_back(a);
            if (ain != bin) {
              const float t = a.g / (a.g - b.g);
              const Pt c{a.p + (b.p - a.p) * t, 0.0f, a.w + (b.w - a.w) * t};
              poly.push_back(c);
            }
          }
          if (cover) {
            // Cover marks only: the clip to the cover rectangles happens
            // against this reach polygon, so marks never cross the movement
            // boundary, and emitMarkPoly lays the slab copies itself.
            emitMarks(poly, f.Node(cx[dom], cz[dom]).y);
            continue;
          }
          emitFan(poly);
          // The ground-level copy is buried under raised sidewalk slabs, so
          // lay a clipped copy on top of each slab the cell overlaps.
          for (const AABB& slab : slabs) emitFan(clipToSlab(poly, slab));
        }
      }
    }
    // The boundary line itself is not contoured from the grid: it is the
    // vector outline (issue #292), every wall / cliff side one exact
    // straight line, the budget arc smooth.
    const auto liftY = [&](glm::vec3 p) {
      if (const std::optional<float> top = sidewalkIndex.TopAt(p.x, p.z)) {
        p.y = std::max(p.y, terrain.Empty() ? *top : terrain.MeshHeightAt(p.x, p.z) + 0.12f);
      }
      p.y += kY;
      return p;
    };
    // True when another reached walk layer sits above `yRef` at node `idx`
    // (per the sheet's CSR layer list, which holds every sibling sheet's
    // reached heights too): the spot lies behind a floor nearer the
    // overhead camera.
    const auto layerAbove = [&](int idx, float yRef) {
      if (f.layerStart.size() != static_cast<size_t>(nx) * nz + 1) return false;
      for (int t = f.layerStart[idx]; t < f.layerStart[idx + 1]; ++t) {
        if (f.layerY[t] > yRef + kLayerStep) return true;
      }
      return false;
    };
    const auto occludedAt = [&](const glm::vec3& p) {
      const int ix =
          std::clamp(static_cast<int>(std::lround((p.x - f.minX) / f.step)), 0, nx - 1);
      const int iz =
          std::clamp(static_cast<int>(std::lround((p.z - f.minZ) / f.step)), 0, nz - 1);
      return layerAbove(iz * nx + ix, p.y);
    };
    for (const FrontierOutline& outline : TraceFrontierOutline(f)) {
      const size_t count = outline.points.size();
      if (count < 2) continue;
      std::vector<glm::vec3> lifted(count);
      for (size_t k = 0; k < count; ++k) lifted[k] = liftY(outline.points[k]);
      const size_t segCount = outline.closed ? count : count - 1;
      for (size_t k = 0; k < segCount; ++k) {
        const glm::vec3 a = lifted[k], d = lifted[(k + 1) % count] - a;
        // A segment spanning a layer step would hang in the air: skip it.
        if (std::abs(d.y) > kLayerStep) continue;
        // A boundary running under a higher reached storey stays visible but
        // dimmer, so where floors overlap the storey closest to the camera
        // keeps the full-strength line (issue #292 follow-up). Floors that do
        // not overlap each other both render the regular color.
        const bool dim = occludedAt(outline.points[k]) &&
                         occludedAt(outline.points[(k + 1) % count]);
        std::vector<glm::vec3>& out = dim ? borderDim : border;
        out.push_back(a);
        out.push_back(a + d);
        // Copy on top of each raised sidewalk slab it crosses (Liang-Barsky
        // clip of the segment to the slab footprint).
        for (const AABB& slab : slabs) {
          float t0 = 0.0f, t1 = 1.0f;
          const float lo[2] = {slab.min.x, slab.min.z}, hi[2] = {slab.max.x, slab.max.z};
          const float a2[2] = {a.x, a.z}, d2[2] = {d.x, d.z};
          bool vis = true;
          for (int ax = 0; ax < 2 && vis; ++ax) {
            if (std::abs(d2[ax]) < 1e-9f) {
              vis = a2[ax] >= lo[ax] && a2[ax] <= hi[ax];
              continue;
            }
            float ta = (lo[ax] - a2[ax]) / d2[ax], tb = (hi[ax] - a2[ax]) / d2[ax];
            if (ta > tb) std::swap(ta, tb);
            t0 = std::max(t0, ta);
            t1 = std::min(t1, tb);
            vis = t0 < t1;
          }
          if (vis) {
            const float y = slab.max.y + kSlabOffset;
            out.emplace_back(a.x + d.x * t0, y, a.z + d.z * t0);
            out.emplace_back(a.x + d.x * t1, y, a.z + d.z * t1);
          }
        }
      }
    }
  };

  // Stacked walk layers (issue #292 follow-up): where the reach covers
  // several floors of one XZ spot (a multi-storey interior, a deck over the
  // street), the single-valued field cannot show them all at once, so it is
  // split into per-layer sheets and each sheet rendered like a field of its
  // own, with the level-edge lines re-measured against the sheet's own
  // storey. Fields without stacked reach render directly, unchanged.
  const auto appendFrontierLayers = [&](const tactics::ReachField& f,
                                        const tactics::CoverMap* cover, const glm::vec3& color,
                                        std::vector<ColorTriangleMesh::Vertex>& fill,
                                        std::vector<glm::vec3>& border,
                                        std::vector<glm::vec3>& borderDim) {
    std::vector<tactics::ReachField> sheets = tactics::SplitReachSheets(f);
    if (sheets.empty()) {
      appendFrontier(f, cover, color, fill, border, borderDim);
      return;
    }
    for (tactics::ReachField& sheet : sheets) {
      tactics::FillLevelEdgeDistances(game.GetScene(), &sheet);
      appendFrontier(sheet, cover, color, fill, border, borderDim);
    }
  };

  // Overlay green in the thermal view; thermalKey tags it for the mesh caches.
  const int thermalKey = debug.thermal ? (debug.thermalBlackHot ? 2 : 1) : 0;
  const glm::vec3 thermalGreen = debug.thermalBlackHot ? kThermalGreenDark : kThermalGreen;
  // Path/marker green: solid for the first leg, 50% alpha for later ones.
  const glm::vec3 pathGreen = debug.thermal ? thermalGreen : glm::vec3(0.3f, 0.9f, 0.4f);
  // Movement frontier: a glow hugging the reach boundary -- brightest at the
  // boundary, fading to fully transparent within kFadeWidth inside it. The
  // boundary is the zero contour of a blurred signed-distance field, so it
  // is smooth rather than following the sampling grid.
  if (overlays.moveFrontier && overlays.moveFrontier->nx > 0) {
    const tactics::ReachField& f = *overlays.moveFrontier;
    const tactics::CoverMap* cover =
        debug.coverView && overlays.moveCover && overlays.moveCover->nx == f.nx && overlays.moveCover->nz == f.nz
            ? overlays.moveCover
            : nullptr;
    const glm::vec2 origin(f.minX, f.minZ);
    const bool frontierRebuilt = frontierKeyField_ != &f || frontierKeyOrigin_ != origin ||
                                 frontierKeyBudget_ != f.budget ||
                                 frontierKeyRevision_ != f.revision ||
                                 frontierKeyThermal_ != thermalKey ||
                                 frontierKeyCover_ != debug.coverView;
    if (frontierRebuilt) {
      frontierKeyField_ = &f;
      frontierKeyOrigin_ = origin;
      frontierKeyBudget_ = f.budget;
      frontierKeyRevision_ = f.revision;
      frontierKeyThermal_ = thermalKey;
      frontierKeyCover_ = debug.coverView;
      std::vector<ColorTriangleMesh::Vertex> fill;
      std::vector<glm::vec3> border, borderDim;
      appendFrontierLayers(f, cover, debug.thermal ? thermalGreen : kSetupColor, fill, border,
                           borderDim);
      // Without the cover view the frontier is just its boundary outline.
      if (!debug.coverView) fill.clear();
      frontierFill_.SetVertices(fill);
      frontierBorder_.SetPoints(ribbonize(border, kBoundaryWidth));
      frontierBorderDim_.SetPoints(ribbonize(borderDim, kBoundaryWidth));
    }
    // Same depth bias as the FOV cone, against z-fighting at distance.
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-2.0f, -4.0f);
    colorShader_.Use();
    colorShader_.SetMat4("uMVP", viewProj);
    frontierFill_.Draw();
    unlitShader_.Use();
    unlitShader_.SetMat4("uMVP", viewProj);
    // Same green and width for every leg; later legs are slightly more transparent.
    const glm::vec3 frontierColor = debug.thermal ? thermalGreen : kSetupColor;
    const float frontierAlpha = overlays.moveFrontierSubsequentLeg ? 0.75f : 1.0f;
    unlitShader_.SetVec4("uColor", glm::vec4(frontierColor, frontierAlpha));
    frontierBorder_.DrawTriangles();
    unlitShader_.SetVec4("uColor",
                         glm::vec4(frontierColor, frontierAlpha * kOccludedBoundaryAlpha));
    frontierBorderDim_.DrawTriangles();
    glDisable(GL_POLYGON_OFFSET_FILL);
  }
  // Zipline regions: where a walk -> ride -> walk plan can reach, in a second
  // (cyan) tint, with the usable line's cable highlighted.
  if (overlays.ziplineFrontiers && !overlays.ziplineFrontiers->empty()) {
    // Region, cable and entry marker all match the regular move frontier.
    const glm::vec3 regionColor = debug.thermal ? thermalGreen : kSetupColor;
    const auto& frontiers = *overlays.ziplineFrontiers;
    std::vector<glm::vec4> key;
    key.emplace_back(static_cast<float>(thermalKey), 0.0f, 0.0f, 0.0f);
    for (const auto& fr : frontiers) {
      key.emplace_back(fr.field.minX, fr.field.minZ, fr.field.budget,
                       static_cast<float>(fr.zipline));
      // Contents change with the other figures' plans even at a fixed window.
      key.emplace_back(static_cast<float>(fr.field.revision), 0.0f, 0.0f, 0.0f);
    }
    if (key != ziplineKey_) {
      ziplineKey_ = key;
      std::vector<ColorTriangleMesh::Vertex> fill;
      std::vector<glm::vec3> border, borderDim;
      for (const auto& fr : frontiers) {
        if (fr.field.nx > 0) {
          appendFrontierLayers(fr.field, nullptr, regionColor, fill, border, borderDim);
        }
      }
      ziplineFill_.SetVertices(fill);
      ziplineBorder_.SetPoints(ribbonize(border, kBoundaryWidth));
      ziplineBorderDim_.SetPoints(ribbonize(borderDim, kBoundaryWidth));
    }
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(-2.0f, -4.0f);
    colorShader_.Use();
    colorShader_.SetMat4("uMVP", viewProj);
    ziplineFill_.Draw();
    unlitShader_.Use();
    unlitShader_.SetMat4("uMVP", viewProj);
    const float legAlpha = overlays.moveFrontierSubsequentLeg ? 0.75f : 1.0f;
    unlitShader_.SetVec4("uColor", glm::vec4(regionColor, legAlpha));
    ziplineBorder_.DrawTriangles();
    unlitShader_.SetVec4("uColor", glm::vec4(regionColor, legAlpha * kOccludedBoundaryAlpha));
    ziplineBorderDim_.DrawTriangles();
    glDisable(GL_POLYGON_OFFSET_FILL);
    for (const auto& fr : frontiers) {
      // The ring below overwrites uMVP/uColor, so restore them per line.
      unlitShader_.SetMat4("uMVP", viewProj);
      unlitShader_.SetVec4("uColor", glm::vec4(regionColor, legAlpha));
      pathLine_.SetPoints(cablePoints(game.GetScene().ziplines[fr.zipline]));
      pathLine_.Draw();
      DrawHighlightOnSurface(fr.entry, glm::vec4(regionColor, legAlpha));
    }
  }
  glDepthMask(GL_TRUE);
  glDisable(GL_BLEND);

  // Enemy ghosts: 50% see-through figures shown during the turn, fading after it.
  if (fogActive) {
    constexpr float kSightingMaxAlpha = 0.5f;
    unlitShader_.Use();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    for (const Unit& unit : game.GetScene().units) {
      if (unit.team == team) continue;
      for (const auto& s : game.Sightings(team, unit.id)) {
        const float life = game.GhostAlpha(s.at);
        if (life <= 0.0f) continue;
        DrawSighting(unlitShader_, pathLine_, cubeMesh_, sphereMesh_, figureMesh_, viewProj,
                     unit, s, game.GetScene().sidewalks,
                     life * kSightingMaxAlpha, terrain);
      }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
  }

  // Diorama (issue #563): tracers and blast spikes blend without writing
  // depth, so each of their pixels would blur like the world behind it.
  // Their segments are collected here and replayed depth-only just before
  // the composite (below), so the blur follows each line's own distance --
  // varying along a long tracer -- without changing how any later overlay
  // depth-tests. Sighting and plan ghosts already write their own depth
  // (DrawGhostFigure's prepass); the see-through blast sphere keeps the
  // depth of what it shows.
  std::vector<glm::vec3> ownDepthLines;
  // Below this opacity a line is mostly the world behind it: leave that
  // world's blur alone instead of a sharp 1-px stripe of background.
  constexpr float kOwnDepthMinAlpha = 0.15f;
  const auto ownDepthLine = [&](const glm::vec3& a, const glm::vec3& b, float alpha) {
    if (!diorama || alpha < kOwnDepthMinAlpha) return;
    ownDepthLines.push_back(a);
    ownDepthLines.push_back(b);
  };

  // Bullet tracers: a team-colored dotted path from the muzzle to where the
  // shot ended, fading out within 0.5 s of its shot.  A new
  // shot briefly overlays the dots with a full white-hot line.
  {
    constexpr float kTracerMaxAlpha = 0.9f;
    constexpr float kTracerDotLength = 0.04f;
    constexpr float kTracerDotStride = 0.2f;
    unlitShader_.Use();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glDepthMask(GL_FALSE);
    for (const tactics::Tracer& tracer : game.Tracers()) {
      const float life = game.TracerAlpha(tracer);
      if (life <= 0.0f) continue;
      const glm::vec3 teamColor = tracer.team == Team::Blue ? glm::vec3(0.2f, 0.45f, 0.95f)
                                                            : glm::vec3(0.9f, 0.25f, 0.22f);
      const glm::vec3 delta = tracer.to - tracer.from;
      const float length = glm::length(delta);
      if (length <= 1e-4f) continue;
      const glm::vec3 direction = delta / length;
      std::vector<glm::vec3> dots;
      dots.reserve(static_cast<size_t>(std::ceil(length / kTracerDotStride)) * 2);
      for (float start = 0.0f; start < length; start += kTracerDotStride) {
        dots.push_back(tracer.from + direction * start);
        dots.push_back(tracer.from + direction * std::min(start + kTracerDotLength, length));
      }
      pathLine_.SetPoints(dots);
      unlitShader_.SetMat4("uMVP", viewProj);
      unlitShader_.SetVec4("uColor", glm::vec4(teamColor, life * kTracerMaxAlpha));
      pathLine_.DrawSegments();
      for (size_t i = 0; i + 1 < dots.size(); i += 2) {
        ownDepthLine(dots[i], dots[i + 1], life * kTracerMaxAlpha);
      }

      // Each shot of a burst still pops as a full white-hot line, but that
      // continuous overlay disappears quickly and leaves only the dots.
      constexpr float kTracerFlashSeconds = 0.25f;
      const float flash = glm::clamp(1.0f - game.TracerAge(tracer) / kTracerFlashSeconds, 0.0f, 1.0f);
      if (flash > 0.0f) {
        pathLine_.SetPoints({tracer.from, tracer.to});
        unlitShader_.SetVec4("uColor", glm::vec4(1.0f, 0.97f, 0.8f, flash));
        pathLine_.Draw();
        ownDepthLine(tracer.from, tracer.to, flash);
      }
    }
    // Grenade blasts (issue #349): a translucent sphere expanding to the blast radius that
    // fades out within kExplosionVisualSeconds, plus a brief white-hot spike
    // at the centre. Blasts are not fogged -- everyone sees/hears one.
    for (const tactics::Explosion& explosion : game.Explosions()) {
      const float life = 1.0f - explosion.age / tactics::constants::kExplosionVisualSeconds;
      if (life <= 0.0f) continue;
      const float grow = glm::clamp(explosion.age / 0.25f, 0.15f, 1.0f);
      const float radius = explosion.radius * grow;
      const glm::vec3 blastColor = explosion.team == Team::Blue ? glm::vec3(0.2f, 0.45f, 0.95f)
                                                                : glm::vec3(0.9f, 0.25f, 0.22f);
      // See-through team-coloured sphere (both faces blend, no depth write).
      unlitShader_.SetMat4(
          "uMVP", viewProj * glm::translate(glm::mat4(1.0f), explosion.position) *
                      glm::scale(glm::mat4(1.0f), glm::vec3(radius)));
      unlitShader_.SetVec4("uColor", glm::vec4(blastColor, 0.45f * life));
      sphereMesh_.Draw();
      unlitShader_.SetMat4("uMVP", viewProj);
      const float flash = glm::clamp(1.0f - explosion.age / 0.3f, 0.0f, 1.0f);
      if (flash > 0.0f) {
        const glm::vec3 spikeTop =
            explosion.position + glm::vec3(0.0f, 0.5f + 2.5f * flash, 0.0f);
        pathLine_.SetPoints({explosion.position, spikeTop});
        unlitShader_.SetVec4("uColor", glm::vec4(1.0f, 0.95f, 0.75f, flash));
        pathLine_.Draw();
        ownDepthLine(explosion.position, spikeTop, flash);
      }
    }
    glDepthMask(GL_TRUE);
    glDisable(GL_BLEND);
  }

  // Figure state (needs orders / selected / plan set) is no longer marked
  // with ground rings here: the HUD draws a 2D tracker box over each own
  // figure instead (ui::DrawFigureTrackers).
  // Move-path polylines carry terrain-height waypoints, but the straight
  // chord between two waypoints can still dip into the drawn surface (and
  // GLES lines get no polygon offset), so over terrain they ride slightly
  // above their sampled heights.
  const auto liftedPath = [&](const std::vector<glm::vec3>& points) {
    std::vector<glm::vec3> lifted = points;
    if (!terrain.Empty()) {
      constexpr float kPathLift = 0.2f;
      for (glm::vec3& p : lifted) p.y += kPathLift;
    }
    return lifted;
  };
  // A move path as walk -> ride -> walk: walked stretches in `walkColor`,
  // each zipline ride in the zipline tint.
  const auto drawMovePath = [&](const std::vector<glm::vec3>& path,
                                const std::vector<tactics::PathRide>& rides,
                                const glm::vec4& walkColor) {
    const glm::vec4& rideColor = walkColor;
    unlitShader_.SetMat4("uMVP", viewProj);
    const auto drawPoints = [&](const std::vector<glm::vec3>& points, const glm::vec4& color) {
      const std::vector<glm::vec3> lifted = liftedPath(points);
      pathLine_.SetPoints(lifted);
      unlitShader_.SetVec4("uColor", color);
      pathLine_.Draw();
      // GL line width is fixed at 1px, so thicken the path with parallel
      // copies shifted sideways (screen-right) by a few centimetres.
      const glm::vec3 right(view[0][0], view[1][0], view[2][0]);
      for (const float offset : {-0.06f, -0.03f, 0.03f, 0.06f}) {
        std::vector<glm::vec3> shifted = lifted;
        for (glm::vec3& p : shifted) p += right * offset;
        pathLine_.SetPoints(shifted);
        pathLine_.Draw();
      }
    };
    const auto drawRange = [&](size_t first, size_t last, const glm::vec4& color) {
      if (last <= first) return;
      drawPoints(std::vector<glm::vec3>(path.begin() + first, path.begin() + last + 1), color);
    };
    std::vector<tactics::PathRide> sorted = rides;
    std::sort(sorted.begin(), sorted.end(),
              [](const tactics::PathRide& a, const tactics::PathRide& b) {
                return a.segment < b.segment;
              });
    size_t begin = 0;
    for (const tactics::PathRide& ride : sorted) {
      const size_t seg = static_cast<size_t>(std::max(ride.segment, 0));
      if (seg + 1 >= path.size() || seg < begin) continue;
      drawRange(begin, seg, walkColor);
      if (ride.traversal.Active()) {
        // Window, ledge and roof crossings are just part of the route: the
        // same green line, following the curve the feet take.
        const auto& link = ride.traversal.link;
        constexpr int kArcSteps = 12;
        std::vector<glm::vec3> arc;
        arc.reserve(kArcSteps + 1);
        for (int i = 0; i <= kArcSteps; ++i) {
          arc.push_back(link.Position(glm::mix(ride.traversal.phase, 1.0f,
                                               static_cast<float>(i) / kArcSteps)));
        }
        drawPoints(arc, walkColor);
      } else {
        drawRange(seg, seg + 1, rideColor);
      }
      begin = seg + 1;
    }
    drawRange(begin, path.size() - 1, walkColor);
  };
  if (overlays.movePreviewPath && overlays.movePreviewPath->size() >= 2) {
    static const std::vector<tactics::PathRide> kNoRides;
    const glm::vec4 previewColor(pathGreen, overlays.moveFrontierSubsequentLeg ? 0.5f : 1.0f);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    drawMovePath(*overlays.movePreviewPath,
                 overlays.movePreviewRides ? *overlays.movePreviewRides : kNoRides,
                 previewColor);
    // Mark the final position with the same ring used for selection.
    DrawHighlightOnSurface(overlays.movePreviewPath->back(), previewColor);
    glDisable(GL_BLEND);
  } else if (overlays.invalidHoverHighlight) {
    DrawHighlightOnSurface(*overlays.invalidHoverHighlight,
                  glm::vec4(0.9f, 0.15f, 0.15f, 1.0f));
  }
  // Throw arc + blast radius ring; a ring is a flat polyline at the landing
  // height, drawn with the same line routine as move paths. Whatever of the
  // flight falls past this round's 5 s mark (arc, bounce marks, blast ring)
  // is drawn dotted: that part plays out next turn (issue #513). A small
  // ball marks where the grenade goes off -- on the ground, or mid-air for
  // an airburst.
  static const std::vector<tactics::PathRide> kNoThrowRides;
  const auto drawDashed = [&](const std::vector<glm::vec3>& line, const glm::vec4& color) {
    constexpr float kDash = 0.35f;
    constexpr float kGap = 0.3f;
    if (line.size() < 2) return;
    std::vector<glm::vec3> dash{line.front()};
    bool on = true;
    float left = kDash;  // Of the current dash / gap.
    for (size_t i = 0; i + 1 < line.size(); ++i) {
      const glm::vec3 a = line[i];
      const glm::vec3 b = line[i + 1];
      const float len = glm::distance(a, b);
      float pos = 0.0f;
      while (len - pos > left) {
        pos += left;
        const glm::vec3 p = glm::mix(a, b, pos / len);
        if (on) {
          dash.push_back(p);
          drawMovePath(dash, kNoThrowRides, color);
          dash.clear();
        } else {
          dash.assign(1, p);
        }
        on = !on;
        left = on ? kDash : kGap;
      }
      left -= len - pos;
      if (on) dash.push_back(b);
    }
    if (on && dash.size() >= 2) drawMovePath(dash, kNoThrowRides, color);
  };
  const auto ringAround = [](const glm::vec3& centre, float radius) {
    std::vector<glm::vec3> ring;
    constexpr int kRingSegments = 32;
    for (int i = 0; i <= kRingSegments; ++i) {
      const float a = 6.2831853f * static_cast<float>(i) / static_cast<float>(kRingSegments);
      ring.push_back(centre + glm::vec3(std::cos(a) * radius, 0.05f, std::sin(a) * radius));
    }
    return ring;
  };
  const auto drawThrow = [&](const tactics::ThrowPreview& throwPreview, float alpha) {
    if (throwPreview.arc.empty()) return;
    const glm::vec4 color(pathGreen, alpha);
    unlitShader_.Use();
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    // Seconds after release at which the next turn begins.
    const float split = tactics::constants::kRoundDuration - throwPreview.releaseAt;
    if (split >= throwPreview.fuse) {
      drawMovePath(throwPreview.arc, kNoThrowRides, color);
    } else {
      const float dt = tactics::constants::kSimStepSeconds;
      const glm::vec3 cut = tactics::ThrowPositionAt(throwPreview, std::max(split, 0.0f));
      const size_t last = throwPreview.arc.size() - 1;
      const size_t k = split <= 0.0f ? 0 : std::min(last, static_cast<size_t>(split / dt));
      if (split > 0.0f) {
        std::vector<glm::vec3> now(throwPreview.arc.begin(), throwPreview.arc.begin() + k + 1);
        now.push_back(cut);
        drawMovePath(now, kNoThrowRides, color);
      }
      std::vector<glm::vec3> next{cut};
      next.insert(next.end(), throwPreview.arc.begin() + std::min(last, k + 1),
                  throwPreview.arc.end());
      drawDashed(next, color);
    }
    const std::vector<glm::vec3> ring = ringAround(throwPreview.landing, throwPreview.blastRadius);
    if (throwPreview.fuse > split) {
      drawDashed(ring, color);
    } else {
      drawMovePath(ring, kNoThrowRides, color);
    }
    for (size_t i = 0; i < throwPreview.bounces.size(); ++i) {
      const float at = i < throwPreview.bounceTimes.size() ? throwPreview.bounceTimes[i] : 0.0f;
      if (at > split) {
        drawDashed(ringAround(throwPreview.bounces[i], 0.35f), color);
      } else {
        DrawHighlightOnSurface(throwPreview.bounces[i], color);
      }
    }
    // The blast point.
    unlitShader_.Use();
    unlitShader_.SetMat4("uMVP", viewProj *
                                     glm::translate(glm::mat4(1.0f), throwPreview.landing) *
                                     glm::scale(glm::mat4(1.0f), glm::vec3(0.2f)));
    unlitShader_.SetVec4("uColor", color);
    sphereMesh_.Draw();
    unlitShader_.SetMat4("uMVP", viewProj);
    glDisable(GL_BLEND);
  };
  if (overlays.throwPreview) drawThrow(*overlays.throwPreview, 1.0f);
  // Visual feedback for the whole squad's plan so far: a planned move reuses
  // the same path-line rendering as the live preview above; a planned shot
  // gets a simple shooter->target line. Own team only -- the enemy's plans
  // stay hidden even where its figures are visible (except to the spectator).
  if (planning) {
    for (const Unit& unit : game.GetScene().units) {
      if (!unit.alive || (!overlays.spectatorFov && unit.team != team)) continue;
      // Multi-action turns (issue #399): the rest of a move frozen at last
      // round's 5 s mark (amber: it resumes first, not editable) and moves
      // chained earlier in this turn (the plan's green).
      for (const tactics::PlannedAction& carried : unit.carry) {
        if (carried.type == tactics::PlannedActionType::Move && carried.movePath.size() >= 2) {
          drawMovePath(carried.movePath, carried.moveRides, glm::vec4(1.0f, 0.65f, 0.2f, 1.0f));
        }
      }
      for (const tactics::PlannedAction& earlier : unit.planPrefix) {
        if (earlier.type == tactics::PlannedActionType::Move && earlier.movePath.size() >= 2) {
          drawMovePath(earlier.movePath, earlier.moveRides, glm::vec4(pathGreen, 1.0f));
        }
      }
      // Half-transparent figures for the chain's moves and peeks: a move's at
      // its destination with the planned final facing, a peek's leaning out
      // from the tile it starts on (plus a short line to the lean point past
      // the corner). They persist until the turn is committed.
      // Common highlight green for both teams (darker in the black-hot view).
      const glm::vec3 ghostGreen = debug.thermal ? thermalGreen : glm::vec3(0.3f, 0.9f, 0.4f);
      for (const ChainGhost& g : BuildChainGhosts(game, unit)) {
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        if (g.peek) {
          static const std::vector<tactics::PathRide> kNoPeekRides;
          drawMovePath({g.peekFrom, g.peekSpot}, kNoPeekRides, glm::vec4(pathGreen, 1.0f));
        }
        DrawGhostFigure(unlitShader_, cubeMesh_, sphereMesh_, figureMesh_, viewProj, g.figure,
                        glm::vec4(ghostGreen, 0.5f));
        glDepthMask(GL_TRUE);
        glDisable(GL_BLEND);
        // Attack position: the two-axis aim gizmo floats in front of the
        // editable move's ghost, outside the window frame (issue #370), in
        // the same green as the ghost it steers.
        float gizmoNormal = 0.0f;
        if (g.action == &unit.plan && !g.peek && g.figure.coverKind == 3 &&
            tactics::ClassifyAttackPosition(game.SightObstacles(), g.figure.position,
                                            &gizmoNormal)) {
          DrawAimGizmo(unlitShader_, pathLine_, viewProj, g.figure.position, gizmoNormal,
                       g.figure.coverYaw, g.figure.facingPitch, glm::vec4(ghostGreen, 1.0f));
        }
      }
      if (unit.plan.type == tactics::PlannedActionType::Move && unit.plan.movePath.size() >= 2) {
        drawMovePath(unit.plan.movePath, unit.plan.moveRides,
                     glm::vec4(pathGreen, 1.0f));
        // Chained legs for later rounds: the same green at 50% alpha, with a
        // marker at each leg end so they read apart from the leg about to
        // execute (solid).
        const glm::vec4 later(pathGreen, 0.5f);
        const glm::vec4 firstRingColor(pathGreen, 1.0f);
        glEnable(GL_BLEND);
        glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
        const bool chaining = game.Mode() == InputMode::AwaitingMoveDestination &&
                              game.SelectedUnitId() == unit.id;
        if (chaining || !unit.plan.queuedLegs.empty()) {
          DrawNumberedHighlight(unlitShader_, highlightRing_, cubeMesh_, viewProj, view,
                                OnSurface(unit.plan.movePath.back()), firstRingColor, 1,
                                SurfaceNormal(unit.plan.movePath.back()));
        }
        int legNumber = 1;
        for (const auto& leg : unit.plan.queuedLegs) {
          ++legNumber;
          if (leg.size() < 2) continue;
          const size_t legIndex = static_cast<size_t>(legNumber - 2);
          static const std::vector<tactics::PathRide> kNoLegRides;
          drawMovePath(leg,
                       legIndex < unit.plan.queuedLegRides.size() ? unit.plan.queuedLegRides[legIndex]
                                                                  : kNoLegRides,
                       later);
          DrawNumberedHighlight(unlitShader_, highlightRing_, cubeMesh_, viewProj, view,
                                OnSurface(leg.back()), later, legNumber,
                                SurfaceNormal(leg.back()));
        }
        glDisable(GL_BLEND);
      }
      // Every throw of the chain, from where the chain leaves the figure.
      for (const tactics::ThrowPreview& planned : game.PlannedThrowsFor(unit)) {
        drawThrow(planned, 1.0f);
      }
      // Planned locked shots draw no line here: the shot cone aimed at the
      // target's torso (plus the "+" marker) is the whole preview, same as
      // a planned free-aim shot.
    }
  }
  SetCrossfadeOverlay(false, x, y);
  if (diorama && !ownDepthLines.empty()) {
    // Depth only: colour and the blur mask stay as drawn. Depth-tested, so
    // a line hidden behind geometry keeps that geometry's blur.
    glEnable(GL_DEPTH_TEST);
    glDepthFunc(GL_LESS);
    glDepthMask(GL_TRUE);
    glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
    unlitShader_.Use();
    unlitShader_.SetMat4("uMVP", viewProj);
    pathLine_.SetPoints(ownDepthLines);
    pathLine_.DrawSegments();
    glColorMask(GL_TRUE, GL_TRUE, GL_TRUE, GL_TRUE);
  }
  if (diorama) {
    thermalOcclusion_.CompositeDiorama(targetFramebuffer, x, y, proj,
                                       glm::length(camera.Position() - camera.target),
                                       debug.dioramaSettings);
  }
  glDisable(GL_SCISSOR_TEST);
}

void SceneRenderer::SetCrossfadeOverlay(bool active, int x, int y) {
  for (Shader* shader : {&unlitShader_, &colorShader_, &coneSurfaceShader_, &fovMaskShader_}) {
    shader->Use();
    shader->SetInt("uCrossfadeActive", active ? 1 : 0);
    shader->SetInt("uCrossfadeDepth", static_cast<int>(kCrossfadeDepthUnit));
    shader->SetInt("uCrossfadeFade", static_cast<int>(kCrossfadeFadeUnit));
    shader->SetVec2("uCrossfadeOrigin", glm::vec2(static_cast<float>(x), static_cast<float>(y)));
  }
}

SunShadowFit FitSunShadow(const glm::vec3& lightDir, const glm::vec3& focus,
                          float windowHalfExtent, float casterMinY, float casterMaxY,
                          int mapSize) {
  SunShadowFit fit;
  const glm::vec3 light = glm::normalize(lightDir);
  const glm::vec3 up(0.0f, 1.0f, 0.0f);
  fit.texelMeters = windowHalfExtent * 2.0f / float(mapSize);
  // Keep the shadow texel grid fixed in world space while panning. Snap in
  // the light's X/Y basis (rather than world X/Z), since those are the axes
  // that map onto the shadow texture.
  const glm::mat4 lightBasis = glm::lookAt(-light, glm::vec3(0.0f), up);
  glm::vec4 center = lightBasis * glm::vec4(focus, 1.0f);
  center.x = std::round(center.x / fit.texelMeters) * fit.texelMeters;
  center.y = std::round(center.y / fit.texelMeters) * fit.texelMeters;
  const glm::vec3 snapped = glm::vec3(glm::inverse(lightBasis) * center);
  const glm::mat4 lightView = glm::lookAt(snapped - light, snapped, up);
  // World point at light-view (a, b) and depth d: eye + a*right + b*upAxis +
  // d*light. Solving its height for the band's two ends at the window's four
  // corners bounds the depth of anything in the band that maps into the
  // window (the sun must come from above: light.y < 0).
  const glm::mat4 toWorld = glm::inverse(lightView);
  const glm::vec3 eye(toWorld[3]), right(toWorld[0]), upAxis(toWorld[1]);
  const float lightY = std::min(light.y, -0.05f);
  float nearDepth = INFINITY, farDepth = -INFINITY;
  for (float y : {casterMinY, casterMaxY}) {
    for (float a : {-windowHalfExtent, windowHalfExtent}) {
      for (float b : {-windowHalfExtent, windowHalfExtent}) {
        const float d = (y - eye.y - a * right.y - b * upAxis.y) / lightY;
        nearDepth = std::min(nearDepth, d);
        farDepth = std::max(farDepth, d);
      }
    }
  }
  // Margin so geometry exactly on the band's ends is never clipped.
  constexpr float kDepthMargin = 1.0f;
  nearDepth -= kDepthMargin;
  farDepth += kDepthMargin;
  fit.depthRange = farDepth - nearDepth;
  fit.lightSpace = glm::ortho(-windowHalfExtent, windowHalfExtent, -windowHalfExtent,
                              windowHalfExtent, nearDepth, farDepth) *
                   lightView;
  return fit;
}

}  // namespace gfx
