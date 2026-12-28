#include "gfx/AmbientOcclusion.h"

#include <algorithm>
#include <cstdio>
#include <string>

#include "gfx/Mesh.h"

namespace gfx {
namespace {
const char* kVertex = R"(#version 300 es
out vec2 vUV;
void main() {
  vUV = vec2(float((gl_VertexID << 1) & 2), float(gl_VertexID & 2));
  gl_Position = vec4(vUV * 2.0 - 1.0, 0.0, 1.0);
}
)";

// Both passes address the pane in pane-relative UVs (vUV, uPaneSize) and
// scale by uUvScale only when sampling: the targets may be larger than the
// pane (grow-only allocation shared by panes of different sizes), and the
// texels beyond the pane hold stale data that must never be sampled.
const char* kOcclusion = R"(#version 300 es
precision highp float;
precision highp int;
precision highp sampler2D;
precision highp sampler3D;
in vec2 vUV;
uniform sampler2D uDepth;
uniform sampler2D uNormal;
uniform mat4 uInverseViewProjection;
uniform mat4 uProjection;
uniform mat4 uView;
uniform vec2 uPaneSize;  // Pane size in pixels.
uniform vec2 uUvScale;   // Pane size / target texture size.
uniform float uRadius;   // World-space reach of the shading.
uniform int uSteps;      // Depth samples marched per ray.
uniform int uSsaoEnabled;  // 0 drops the screen-space term (voxel-only view).
// Voxel AO (issue #447): world-space hemisphere rays marched through a baked
// occupancy grid. uVoxelRays == 0 disables the term; .r output is then
// bit-identical to the screen-space-only build.
uniform highp sampler3D uVoxels;
uniform vec3 uVoxelOrigin;      // World min corner of the grid.
uniform vec3 uVoxelInvExtent;   // 1 / (dims * voxelSize).
uniform float uVoxelSizeWorld;  // World units per voxel.
uniform int uVoxelRays;
uniform float uVoxelMaxDistance;
uniform float uVoxelStrength;
// Reduced-resolution pass only (uAoSnap != 0): world units of one AO
// fragment in full-res pane pixels. A half-res fragment's interpolated vUV
// lands exactly on a full-res texel boundary, where NEAREST depth/normal
// lookups flip per row (stripes); snapping the receiver to a fixed texel of
// its footprint makes the reconstruction deterministic.
uniform int uAoSnap;
uniform vec2 uAoPixel;
out vec4 FragColor;

vec3 WorldPosition(vec2 uv, float depth) {
  vec4 p = uInverseViewProjection * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
  return p.xyz / p.w;
}

void main() {
  vec2 rUV = vUV;
  if (uAoSnap != 0) rUV = (floor(gl_FragCoord.xy) * uAoPixel + vec2(0.5)) / uPaneSize;
  float depth = texture(uDepth, rUV * uUvScale).r;
  if (depth >= 1.0) { FragColor = vec4(0.0); return; }
  vec3 p = WorldPosition(rUV, depth);
  vec3 normal = normalize(texture(uNormal, rUV * uUvScale).xyz * 2.0 - 1.0);
  // World-space radius: the contact shading keeps its scale as we zoom.
  float radius = uRadius;
  float viewDepth = -(uView * vec4(p, 1.0)).z;
  vec2 uvRadius = 0.5 * radius * vec2(uProjection[0][0], uProjection[1][1]) / viewDepth;
  vec2 size = uPaneSize;
  // Stable rotation breaks up radial bands without temporal shimmer.
  uvec2 pixel = uvec2(gl_FragCoord.xy);
  uint hash = (pixel.x * 1664525u) ^ (pixel.y * 1013904223u);
  hash = (hash ^ (hash >> 16u)) * 2246822519u;
  float rotation = float(hash & 65535u) / 65535.0 * 6.2831853;
  float occlusion = 0.0;
  if (uSsaoEnabled != 0) {
    for (int direction = 0; direction < 8; ++direction) {
      float angle = rotation + float(direction) * 0.78539816;
      vec2 ray = vec2(cos(angle), sin(angle)) * uvRadius;
      float horizon = 0.0;
      for (int step = 0; step < uSteps; ++step) {
        float fraction = (float(step) + 0.5) / float(uSteps);
        vec2 uv = (floor((rUV + ray * fraction * fraction) * size) + 0.5) / size;
        // Missing/offscreen geometry contributes no occlusion, never a
        // clamped silhouette or information from the other player's pane.
        if (any(lessThan(uv, vec2(0.0))) || any(greaterThanEqual(uv, vec2(1.0)))) continue;
        float sampleDepth = texture(uDepth, uv * uUvScale).r;
        if (sampleDepth >= 1.0) continue;
        vec3 delta = WorldPosition(uv, sampleDepth) - p;
        float distance = length(delta);
        if (distance < 0.02) continue;
        float falloff = 1.0 - smoothstep(0.0, radius, distance);
        // A small normal bias avoids self-occlusion on flat planes. Only
        // nearby geometry above the receiver's tangent plane can shade it.
        float obscurance = max(dot(normal, delta / distance) - 0.08, 0.0) * falloff;
        horizon = max(horizon, obscurance);
      }
      occlusion += horizon;
    }
  }
  float combined = clamp(occlusion / 8.0, 0.0, 1.0);
  float voxel = 0.0;
  if (uVoxelRays > 0) {
    // Cosine-weighted hemisphere above the receiver's tangent plane, spread
    // by the golden angle and the per-pixel rotation. Each ray marches the
    // occupancy grid at 3/4-voxel steps; the first blocked sample ends the
    // ray with a quadratic distance falloff.
    vec3 tangent = normalize(abs(normal.y) < 0.9 ? cross(vec3(0.0, 1.0, 0.0), normal)
                                                 : cross(vec3(1.0, 0.0, 0.0), normal));
    vec3 bitangent = cross(normal, tangent);
    // Start clear of the receiver's own surface voxel.
    vec3 start = p + normal * (uVoxelSizeWorld * 0.75);
    float stepLength = uVoxelSizeWorld * 0.75;
    float sum = 0.0;
    for (int i = 0; i < uVoxelRays; ++i) {
      float u = (float(i) + 0.5) / float(uVoxelRays);
      float phi = rotation + float(i) * 2.39996323;
      float sinT = sqrt(u);
      float cosT = sqrt(1.0 - u);
      vec3 dir = tangent * (cos(phi) * sinT) + bitangent * (sin(phi) * sinT) + normal * cosT;
      for (float d = stepLength; d < uVoxelMaxDistance; d += stepLength) {
        vec3 q = start + dir * d;
        vec3 uvw = (q - uVoxelOrigin) * uVoxelInvExtent;
        // Outside the grid there is nothing left to hit.
        if (any(lessThan(uvw, vec3(0.0))) || any(greaterThan(uvw, vec3(1.0)))) break;
        if (texture(uVoxels, uvw).r > 0.55) {
          float f = d / uVoxelMaxDistance;
          sum += 1.0 - f * f;
          break;
        }
      }
    }
    voxel = clamp(sum / float(uVoxelRays) * uVoxelStrength, 0.0, 1.0);
    // Multiply visibilities: SSAO keeps the tight contact detail, the voxel
    // term adds the long-reach street/courtyard darkening.
    combined = 1.0 - (1.0 - combined) * (1.0 - voxel);
  }
  // .g carries the voxel-only term for the composite's bounce tint.
  FragColor = vec4(combined, voxel, 0.0, 1.0);
}
)";

// Shared by the thermal and NPR composites (spliced at //EDGE_FUNCTION):
// depth/normal discontinuities from 4 neighbour taps at uThickness pixels.
// Plane-distance depth test so sloped ground never outlines itself.
// Distance LOD: once a uDetailSize-sized feature spans under ~3 pixels its
// edges alias into dotted lines, so fine edges (normal creases, shallow
// depth steps: window frames, sills, niches) fade out with distance and
// only steps large in world units -- silhouettes -- keep their outline.
const char* kEdgeFunction = R"(
uniform float uPixelScale;  // World size of one pixel at unit view distance.
uniform float uDetailSize;  // World size of the finest outlined detail (0 = no LOD).

// 1 on the playable map, falling to 0 as `p` sinks into the haze past a
// round map's circle (uHaze; the lit shader's fade).
float HazeClear(vec3 p) {
  if (uHaze.x <= 0.0 || uHaze.y <= 0.0) return 1.0;
  float past = max(length(p.xz) - uHaze.x, 0.0);
  return 1.0 - clamp((1.0 - exp(-3.0 * past / uHaze.y)) / 0.950213, 0.0, 1.0);
}

float OutlineEdge(vec3 p, vec3 n) {
  float edge = 0.0;
  if (uThickness > 0.0 && uOutline > 0.0) {
    vec2 texel = 1.0 / uPaneSize;
    float viewDist = max(length(p - WorldPosition(vUV, 0.0)), 0.001);
    float detail = uDetailSize > 0.0
        ? smoothstep(1.5, 3.0, uDetailSize / max(viewDist * uPixelScale, 1e-6))
        : 1.0;
    vec2 offsets[4] = vec2[4](vec2(1, 0), vec2(-1, 0), vec2(0, 1), vec2(0, -1));
    for (int i = 0; i < 4; ++i) {
      vec2 uv = vUV + offsets[i] * uThickness * texel;
      if (any(lessThan(uv, vec2(0.0))) || any(greaterThanEqual(uv, vec2(1.0)))) continue;
      float d = texture(uDepth, uv * uUvScale).r;
      if (d >= 1.0) { edge = 1.0; continue; }  // Silhouette against the void.
      vec3 q = WorldPosition(uv, d);
      float plane = abs(dot(q - p, n));
      float major = smoothstep(0.3, 0.9, plane);  // Step size in world units.
      float depthEdge = smoothstep(0.006, 0.03, plane / viewDist) * max(detail, major);
      vec3 sn = normalize(texture(uNormal, uv * uUvScale).xyz * 2.0 - 1.0);
      float normalEdge = smoothstep(0.3, 0.7, 1.0 - dot(n, sn)) * detail;
      edge = max(edge, max(depthEdge, normalEdge));
    }
  }
  return edge;
}
)";

std::string WithEdgeFunction(const char* source) {
  std::string text = source;
  const std::string marker = "//EDGE_FUNCTION";
  text.replace(text.find(marker), marker.size(), kEdgeFunction);
  return text;
}

const char* kComposite = R"(#version 300 es
precision highp float;
precision highp sampler2D;
in vec2 vUV;
uniform sampler2D uScene;
uniform sampler2D uNormal;
uniform sampler2D uDepth;
uniform sampler2D uOcclusion;
uniform mat4 uInverseViewProjection;
uniform vec2 uPaneSize;  // Pane size in pixels.
uniform vec2 uUvScale;   // Pane size / target texture size.
uniform int uBlackHot;
uniform float uStrength;  // Occlusion-to-darkening multiplier.
uniform int uBlurRadius;  // Bilateral blur half-width in pixels.
uniform vec2 uAoScale;    // Occlusion texture resolution relative to the pane, per axis.
uniform float uBounce;      // Voxel bounce-tint amount (0 = off).
uniform vec3 uBounceTint;   // Multiplicative tint where voxel occlusion is high.
// Soft-lighting look (PR #448 follow-up). All defaults are exact no-ops.
uniform float uAoAmbient;   // Scale AO by the scene's ambient fraction (its alpha).
uniform float uExposure;    // Post multiply on the composited pane...
uniform float uContrast;    // ...then a pivot around mid-gray.
// Coloured bounce: occluded pixels near a saturated object lean toward its
// albedo. 0 lights = off; positions/radii in world space.
uniform int uBounceLightCount;
uniform vec4 uBounceLightPos[16];   // xyz world position, w radius.
uniform vec3 uBounceLightColor[16];
uniform float uBounceLightStrength;
uniform float uThickness;  // NPR outline reach in pixels (0 = no outlines).
uniform float uOutline;    // NPR outline opacity.
// Round maps (issue #398): x = playable radius (0 = none), y = haze depth.
// The lit pass already faded the city past the circle into the haze; its
// contact shading and outlines fade out with it.
uniform vec2 uHaze;
out vec4 FragColor;

vec3 WorldPosition(vec2 uv, float depth) {
  vec4 p = uInverseViewProjection * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
  return p.xyz / p.w;
}
//EDGE_FUNCTION

void main() {
  float depth = texture(uDepth, vUV * uUvScale).r;
  vec4 sceneSample = texture(uScene, vUV * uUvScale);
  vec3 rgb = sceneSample.rgb;
  if (depth < 1.0) {
    vec3 p = WorldPosition(vUV, depth);
    vec4 normalSample = texture(uNormal, vUV * uUvScale);
    vec3 n = normalize(normalSample.xyz * 2.0 - 1.0);
    // Alpha 0 marks a surface drawn in its own color (team-colored figures).
    bool keepsColor = normalSample.a < 0.5;
    vec2 texel = 1.0 / uPaneSize;
    // Project the receiver plane once. Each blur tap then needs only
    // the distance along its normal, not a complete world position.
    // dot(q - p, n) = dot(clip, plane) / dot(clip, worldW).
    vec4 plane = vec4(n, -dot(p, n)) * uInverseViewProjection;
    vec4 worldW = vec4(0.0, 0.0, 0.0, 1.0) * uInverseViewProjection;
    vec2 total = vec2(0.0);
    float weightSum = 0.0;
    // Bilateral blur removes sampling grain without smearing contact
    // shading across roof silhouettes, thin parapets or distant surfaces.
    for (int y = -uBlurRadius; y <= uBlurRadius; ++y) {
      for (int x = -uBlurRadius; x <= uBlurRadius; ++x) {
        vec2 uv = clamp(vUV + vec2(x, y) * texel, texel * 0.5, 1.0 - texel * 0.5);
        float d = texture(uDepth, uv * uUvScale).r;
        if (d >= 1.0) continue;
        vec4 clip = vec4(uv * 2.0 - 1.0, d * 2.0 - 1.0, 1.0);
        float separation = dot(clip, plane) / dot(clip, worldW);
        vec3 sampleNormal = normalize(texture(uNormal, uv * uUvScale).xyz * 2.0 - 1.0);
        float cosine = max(dot(n, sampleNormal), 0.0);
        float squared = cosine * cosine;
        float fourth = squared * squared;
        float weight = fourth * fourth * exp(-abs(separation) * 20.0) / float(1 + x*x + y*y);
        total += texture(uOcclusion, uv * uUvScale * uAoScale).rg * weight;
        weightSum += weight;
      }
    }
    float ao = total.x / max(weightSum, 0.001);
    float clear = HazeClear(p);
    float occ = min(ao * uStrength, 0.78) * clear;
    // Soft-lighting look: AO multiplies only the ambient share of the
    // pixel's light (the capture pass wrote that fraction to its alpha), so
    // contact shading lives in the shade tones and never crushes sunlit
    // surfaces. uAoAmbient 0 keeps the legacy whole-pixel darkening.
    if (uAoAmbient > 0.0) occ *= mix(1.0, sceneSample.a, uAoAmbient);
    if (keepsColor) {
      // Contact shading darkens a figure's color in both polarities.
      rgb *= 1.0 - occ;
    } else {
      // Crevices go dark in both polarities (PR #421 review): white-hot is
      // its own gray look, not an inversion, so heat no longer pools white
      // in corners. It runs slightly softer on its darker base tones.
      rgb *= 1.0 - occ * (uBlackHot != 0 ? 1.0 : 0.85);
    }
    // Voxel bounce tint (issue #447): light reaching an occluded spot came
    // off nearby sunlit surfaces, so the darkened fraction leans subtly
    // warm instead of neutral gray. Exact no-op at uBounce == 0.
    float voxAo = total.y / max(weightSum, 0.001);
    rgb *= mix(vec3(1.0), uBounceTint, clamp(voxAo * uBounce, 0.0, 1.0) * clear);
    // Per-object coloured bounce (PR #448 follow-up): the light reaching an
    // occluded pixel near a saturated object partly bounced off it, so the
    // shaded fraction leans toward that object's albedo (a red crate casts
    // a faint red glow into the corner it sits in). A cheap approximation:
    // distance-weighted chroma of the nearby sources, applied as a
    // luminance-neutral multiplicative tint scaled by the occlusion.
    if (uBounceLightCount > 0) {
      vec3 sum = vec3(0.0);
      float wsum = 0.0;
      for (int i = 0; i < 16; ++i) {
        if (i >= uBounceLightCount) break;
        float w = max(1.0 - distance(p, uBounceLightPos[i].xyz) /
                                max(uBounceLightPos[i].w, 0.01), 0.0);
        w *= w;
        sum += uBounceLightColor[i] * w;
        wsum += w;
      }
      if (wsum > 1e-4) {
        vec3 chroma = sum / wsum;
        chroma /= max(dot(chroma, vec3(0.299, 0.587, 0.114)), 1e-3);
        float amount = clamp(wsum, 0.0, 1.0) * clamp(ao * 1.6, 0.0, 1.0) *
                       uBounceLightStrength * clear;
        rgb *= mix(vec3(1.0), chroma, clamp(amount, 0.0, 1.0));
      }
    }
    // NPR outlines over the AO view (no-op unless enabled).
    float amount = OutlineEdge(p, n) * uOutline * (keepsColor ? 0.5 : 1.0) * clear;
    rgb = mix(rgb, rgb * 0.12, clamp(amount, 0.0, 1.0));
  }
  // Exposure/contrast of the soft-lighting look, void background included.
  // Branch-guarded so the 1/1 defaults are an exact no-op (goldens). The
  // mapping is affine, so the see-through redraw blended on top afterwards
  // can apply the same pair to its own pixels and stay consistent.
  if (uExposure != 1.0) rgb *= uExposure;
  if (uContrast != 1.0) rgb = (rgb - 0.5) * uContrast + 0.5;
  FragColor = vec4(rgb, 1.0);
  // Preserve opaque depth for see-through buildings and gameplay overlays.
  // Writing it avoids format-dependent depth blits to the browser canvas.
  gl_FragDepth = depth;
}
)";

// One full-res pass: half-res AO (small bilateral blur) + outlines from
// depth/normal discontinuities. 4 neighbour taps at the configured pixel
// offset; plane-distance depth test so sloped ground never outlines itself.
const char* kNpr = R"(#version 300 es
precision highp float;
precision highp sampler2D;
in vec2 vUV;
uniform sampler2D uScene;
uniform sampler2D uNormal;
uniform sampler2D uDepth;
uniform sampler2D uOcclusion;
uniform mat4 uInverseViewProjection;
uniform vec2 uPaneSize;
uniform vec2 uUvScale;
uniform vec2 uAoScale;    // Occlusion texture resolution relative to the pane, per axis.
uniform float uStrength;
uniform int uBlurRadius;
uniform float uBounce;     // Voxel bounce-tint amount (0 = off).
uniform vec3 uBounceTint;
uniform float uThickness;  // Pixels.
uniform float uOutline;    // Opacity.
uniform vec2 uHaze;        // As the thermal composite's.
out vec4 FragColor;

vec3 WorldPosition(vec2 uv, float depth) {
  vec4 p = uInverseViewProjection * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
  return p.xyz / p.w;
}
//EDGE_FUNCTION

void main() {
  float depth = texture(uDepth, vUV * uUvScale).r;
  vec3 rgb = texture(uScene, vUV * uUvScale).rgb;
  if (depth < 1.0) {
    vec3 p = WorldPosition(vUV, depth);
    vec4 normalSample = texture(uNormal, vUV * uUvScale);
    vec3 n = normalize(normalSample.xyz * 2.0 - 1.0);
    bool keepsColor = normalSample.a < 0.5;
    vec2 texel = 1.0 / uPaneSize;
    vec2 total = vec2(0.0);
    float weightSum = 0.0;
    for (int y = -uBlurRadius; y <= uBlurRadius; ++y) {
      for (int x = -uBlurRadius; x <= uBlurRadius; ++x) {
        vec2 uv = clamp(vUV + vec2(x, y) * texel * 2.0, texel * 0.5, 1.0 - texel * 0.5);
        float d = texture(uDepth, uv * uUvScale).r;
        if (d >= 1.0) continue;
        vec3 q = WorldPosition(uv, d);
        vec3 sn = normalize(texture(uNormal, uv * uUvScale).xyz * 2.0 - 1.0);
        float w = pow(max(dot(n, sn), 0.0), 8.0) * exp(-abs(dot(q - p, n)) * 20.0) /
                  float(1 + x * x + y * y);
        total += texture(uOcclusion, uv * uUvScale * uAoScale).rg * w;
        weightSum += w;
      }
    }
    float ao = total.x / max(weightSum, 0.001);
    float clear = HazeClear(p);
    float shade = 1.0 - min(ao * uStrength, 0.7) * clear;
    rgb *= shade;
    // Voxel bounce tint (issue #447); exact no-op at uBounce == 0.
    float voxAo = total.y / max(weightSum, 0.001);
    rgb *= mix(vec3(1.0), uBounceTint, clamp(voxAo * uBounce, 0.0, 1.0) * clear);

    // Figures keep their saturated team color: a lighter outline.
    float amount = OutlineEdge(p, n) * uOutline * (keepsColor ? 0.5 : 1.0) * clear;
    rgb = mix(rgb, rgb * 0.12, clamp(amount, 0.0, 1.0));
  }
  FragColor = vec4(rgb, 1.0);
  gl_FragDepth = depth;
}
)";

// Outline-only pass for see-through geometry: only pixels the faded redraw
// tagged get an edge, blended as dark ink at that layer's opacity (normal
// alpha 0.75 = the shell at uOpacity, 0.5 = a faded building's floors and
// stairs at uInteriorOpacity, 0.625 = such a floor at uOpacity, 0.375 = a
// stair seen through a floor slab, at half the interior's ink).
// This pass does not use the shared OutlineEdge: its edge taps are
// layer-aware (see the loop below), so it carries its own copy of the
// depth/normal test and LOD from kEdgeFunction.
const char* kFadedOutline = R"(#version 300 es
precision highp float;
precision highp sampler2D;
in vec2 vUV;
uniform sampler2D uNormal;
uniform sampler2D uDepth;
uniform mat4 uInverseViewProjection;
uniform vec2 uPaneSize;
uniform vec2 uUvScale;
uniform float uThickness;
uniform float uOutline;
uniform float uOpacity;          // Opacity of the see-through shell.
uniform float uInteriorOpacity;  // Opacity of a faded building's floors and stairs.
uniform float uPixelScale;  // World size of one pixel at unit view distance.
uniform float uDetailSize;  // World size of the finest outlined detail (0 = no LOD).
out vec4 FragColor;

vec3 WorldPosition(vec2 uv, float depth) {
  vec4 p = uInverseViewProjection * vec4(uv * 2.0 - 1.0, depth * 2.0 - 1.0, 1.0);
  return p.xyz / p.w;
}

// 0 = not see-through, 1 = shell, 2 = pronounced interior, 3 = interior at
// the shell's opacity, 4 = a stair seen through a floor slab (the faded
// redraw kept the stair's depth/normal under the slab that covers it).
int FadedLayer(float tag) {
  if (abs(tag - 0.75) < 0.05) return 1;
  if (abs(tag - 0.5) < 0.05) return 2;
  if (abs(tag - 0.625) < 0.05) return 3;
  if (abs(tag - 0.375) < 0.05) return 4;
  return 0;
}

void main() {
  float depth = texture(uDepth, vUV * uUvScale).r;
  vec4 normalSample = texture(uNormal, vUV * uUvScale);
  if (depth >= 1.0) discard;
  int layer = FadedLayer(normalSample.a);
  if (layer == 0) discard;
  // A stair behind a slab inks at half the interior's opacity, like the
  // far-wall opening frames: visible, but clearly the blocked part.
  float opacity = layer == 2 ? uInteriorOpacity
                : (layer == 4 ? uInteriorOpacity * 0.5 : uOpacity);
  vec3 p = WorldPosition(vUV, depth);
  vec3 n = normalize(normalSample.xyz * 2.0 - 1.0);
  float edge = 0.0;
  if (uThickness > 0.0 && uOutline > 0.0) {
    vec2 texel = 1.0 / uPaneSize;
    float viewDist = max(length(p - WorldPosition(vUV, 0.0)), 0.001);
    float detail = uDetailSize > 0.0
        ? smoothstep(1.5, 3.0, uDetailSize / max(viewDist * uPixelScale, 1e-6))
        : 1.0;
    vec2 offsets[4] = vec2[4](vec2(1, 0), vec2(-1, 0), vec2(0, 1), vec2(0, -1));
    for (int i = 0; i < 4; ++i) {
      vec2 uv = vUV + offsets[i] * uThickness * texel;
      if (any(lessThan(uv, vec2(0.0))) || any(greaterThanEqual(uv, vec2(1.0)))) continue;
      float d = texture(uDepth, uv * uUvScale).r;
      if (d >= 1.0) { edge = 1.0; continue; }  // Silhouette against the void.
      vec4 sampleNormal = texture(uNormal, uv * uUvScale);
      int other = FadedLayer(sampleNormal.a);
      vec3 q = WorldPosition(uv, d);
      float plane = abs(dot(q - p, n));
      // A floor or stair against its building's shell is always an edge.
      // Through a wall the shell pixel next to the slab is that near wall, a
      // depth step the plain test picks up; seen directly through a window
      // opening it is the wall the slab butts against, a contact crease with
      // no depth step, which the outline LOD fades out -- the slab then lost
      // its outline exactly where it was in plain view (PR #313 review).
      if (other != 0 && (other == 1) != (layer == 1)) { edge = 1.0; continue; }
      if (layer > 1 && other > 1 && (other == 4) != (layer == 4)) {
        // Direct-to-covered stair boundary. When the surface runs on
        // continuously, the tag flip is the covering slab's silhouette
        // crossing the stair: ink it. A depth step instead is the stair's
        // own silhouette against the slab that covers it; only the stair
        // side inks that line, at its dim opacity -- the slab, which really
        // continues over the stair, must not ink a full-strength edge there.
        if (plane / viewDist < 0.012) { edge = 1.0; continue; }
        if (layer != 4) continue;
      }
      float major = smoothstep(0.3, 0.9, plane);  // Step size in world units.
      float depthEdge = smoothstep(0.006, 0.03, plane / viewDist) * max(detail, major);
      vec3 sn = normalize(sampleNormal.xyz * 2.0 - 1.0);
      float normalEdge = smoothstep(0.3, 0.7, 1.0 - dot(n, sn)) * detail;
      edge = max(edge, max(depthEdge, normalEdge));
    }
  }
  float amount = edge * uOutline * opacity;
  FragColor = vec4(vec3(0.0), clamp(amount, 0.0, 1.0) * 0.88);
}
)";

void BindTexture(GLuint texture, int unit) {
  glActiveTexture(GL_TEXTURE0 + unit);
  glBindTexture(GL_TEXTURE_2D, texture);
}

// Occlusion-pass voxel uniforms (issue #447). The sampler always points at
// unit 2 (unused by the pass's 2D samplers) even when the term is off, so the
// program never has two sampler types aliasing one unit. Returns whether the
// voxel texture was bound (the caller unbinds it afterwards).
bool SetVoxelUniforms(const Shader& shader, const VoxelAoSettings* voxel,
                      const VoxelAoBinding* grid) {
  shader.SetInt("uVoxels", 2);
  shader.SetInt("uSsaoEnabled", voxel && !voxel->ssao ? 0 : 1);
  const bool on = voxel && voxel->enabled && grid && grid->texture;
  shader.SetInt("uVoxelRays", on ? std::max(voxel->rayCount, 1) : 0);
  if (!on) return false;
  glActiveTexture(GL_TEXTURE2);
  glBindTexture(GL_TEXTURE_3D, grid->texture);
  shader.SetVec3("uVoxelOrigin", grid->origin);
  shader.SetVec3("uVoxelInvExtent", grid->invExtent);
  shader.SetFloat("uVoxelSizeWorld", std::max(grid->voxelSize, 0.01f));
  shader.SetFloat("uVoxelMaxDistance", std::max(voxel->maxDistance, grid->voxelSize));
  shader.SetFloat("uVoxelStrength", std::max(voxel->strength, 0.0f));
  return true;
}

// Composite-pass bounce uniforms; an exact no-op when the tint is off.
void SetBounceUniforms(const Shader& shader, const VoxelAoSettings* voxel, bool voxelBound) {
  const bool on = voxelBound && voxel && voxel->bounce;
  shader.SetFloat("uBounce", on ? 0.9f : 0.0f);
  // Warm multiplicative tint: reds survive, blues sink -- reads as sun
  // bounced off the pale walls even in the grayscale thermal world.
  shader.SetVec3("uBounceTint", glm::vec3(1.06f, 0.99f, 0.90f));
}

// Soft-lighting composite uniforms (PR #448 follow-up); neutral/null
// settings set the exact no-op values every pre-existing golden pins.
void SetLightingUniforms(const Shader& shader, const LightingSettings* lighting,
                         const std::vector<BounceLight>* bounceLights) {
  const bool soft = lighting && lighting->hemisphere;
  shader.SetFloat("uAoAmbient",
                  soft ? std::clamp(lighting->aoAmbientOnly, 0.0f, 1.0f) : 0.0f);
  shader.SetFloat("uExposure", soft ? std::max(lighting->exposure, 0.01f) : 1.0f);
  shader.SetFloat("uContrast", soft ? std::max(lighting->contrast, 0.0f) : 1.0f);
  int count = 0;
  if (soft && lighting->colorBounce && lighting->colorBounceStrength > 0.0f && bounceLights) {
    count = static_cast<int>(std::min<size_t>(bounceLights->size(), 16));
    for (int i = 0; i < count; ++i) {
      const BounceLight& light = (*bounceLights)[i];
      char name[32];
      std::snprintf(name, sizeof(name), "uBounceLightPos[%d]", i);
      shader.SetVec4(name, glm::vec4(light.position, std::max(light.radius, 0.01f)));
      std::snprintf(name, sizeof(name), "uBounceLightColor[%d]", i);
      shader.SetVec3(name, light.color);
    }
    shader.SetFloat("uBounceLightStrength", std::max(lighting->colorBounceStrength, 0.0f));
  }
  shader.SetInt("uBounceLightCount", count);
}

void Allocate(GLuint& texture, GLint format, GLenum channels, GLenum type, int width, int height) {
  if (!texture) glGenTextures(1, &texture);
  glBindTexture(GL_TEXTURE_2D, texture);
  glTexImage2D(GL_TEXTURE_2D, 0, format, width, height, 0, channels, type, nullptr);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
}
}  // namespace

void ApplyLightingPreset(AoQualityPreset preset, LightingSettings* lighting,
                         AmbientOcclusionSettings* contact, float* shadowVisibility,
                         float* shadowDarkness) {
  if (preset == AoQualityPreset::Off) {
    // The legacy neutral look; the contact AO and shadow sliders keep
    // whatever the active profile set.
    *lighting = LightingSettings{};
    return;
  }
  LightingSettings l;
  l.hemisphere = true;
  l.skyColor = glm::vec3(0.60f, 0.67f, 0.78f);
  l.groundColor = glm::vec3(0.78f, 0.74f, 0.68f);
  l.ambientIntensity = 0.85f;
  l.sunIntensity = 0.35f;
  l.aoAmbientOnly = 1.0f;
  l.albedoVariation = 0.55f;
  l.colorBounce = preset != AoQualityPreset::Mobile;  // Off on Mobile (cost).
  l.colorBounceStrength = 0.6f;
  l.exposure = 1.0f;
  l.contrast = 1.08f;
  // Soft block edges (issue #448), on at every quality tier: the bevel is
  // one fragment-shader branch on block geometry, cheap enough for Mobile.
  l.bevel = true;
  l.bevelRadius = 0.06f;
  l.bevelStrength = 1.0f;
  *lighting = l;
  if (contact) {
    // Short, gentle contact gradients; the voxel term owns the long reach.
    contact->radius = 3.0f;
    contact->strength = 0.85f;
  }
  // Shadows on by default under the soft look: they only attenuate the sun
  // term there, so shade lifts to the hemisphere ambient, never near black.
  if (shadowVisibility) *shadowVisibility = 1.0f;
  if (shadowDarkness) *shadowDarkness = 0.7f;
}

bool AmbientOcclusion::Init() {
  return occlusionShader_.Compile(kVertex, kOcclusion) &&
         compositeShader_.Compile(kVertex, WithEdgeFunction(kComposite).c_str()) &&
         nprShader_.Compile(kVertex, WithEdgeFunction(kNpr).c_str()) &&
         fadedOutlineShader_.Compile(kVertex, kFadedOutline);
}

void AmbientOcclusion::Destroy() {
  const GLuint textures[] = {color_, normal_, depth_, occlusion_};
  glDeleteTextures(4, textures);
  if (sceneFbo_) glDeleteFramebuffers(1, &sceneFbo_);
  if (occlusionFbo_) glDeleteFramebuffers(1, &occlusionFbo_);
  if (vao_) glDeleteVertexArrays(1, &vao_);
  color_ = normal_ = depth_ = occlusion_ = sceneFbo_ = occlusionFbo_ = vao_ = 0;
  const GLuint backups[] = {backupColor_, backupNormal_, backupDepth_};
  glDeleteTextures(3, backups);
  if (backupFbo_) glDeleteFramebuffers(1, &backupFbo_);
  backupFbo_ = backupColor_ = backupNormal_ = backupDepth_ = 0;
  backupWidth_ = backupHeight_ = 0;
  width_ = height_ = allocatedWidth_ = allocatedHeight_ = 0;
}

bool AmbientOcclusion::Begin(int width, int height, float background) {
  // Grow-only: the two panes of a split window can differ by a pixel, and
  // re-specifying four targets twice per frame would be the thermal view's
  // biggest cost. A smaller pane renders into the lower-left corner.
  if (width > allocatedWidth_ || height > allocatedHeight_) {
    const int allocWidth = std::max(width, allocatedWidth_);
    const int allocHeight = std::max(height, allocatedHeight_);
    if (!sceneFbo_) {
      glGenFramebuffers(1, &sceneFbo_);
      glGenFramebuffers(1, &occlusionFbo_);
      glGenVertexArrays(1, &vao_);
    }
    glActiveTexture(GL_TEXTURE0);
    Allocate(color_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, allocWidth, allocHeight);
    Allocate(normal_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, allocWidth, allocHeight);
    // Depth with stencil: the see-through re-draw (BeginFaded) stencil-caps
    // a faded building's interior over its shell, as the colour pass does.
    Allocate(depth_, GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8, allocWidth,
             allocHeight);
    // .r combined occlusion, .g the voxel-only term for the bounce tint.
    Allocate(occlusion_, GL_RG8, GL_RG, GL_UNSIGNED_BYTE, allocWidth, allocHeight);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, occlusionFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, occlusion_, 0);
    bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, color_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, normal_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D, depth_,
                           0);
    const GLenum buffers[] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
    glDrawBuffers(2, buffers);
    complete = complete && glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
    if (!complete) {
      if (!warned_) {
        std::fprintf(stderr, "Thermal AO framebuffer incomplete; using unoccluded thermal view\n");
        warned_ = true;
      }
      Destroy();
      return false;
    }
    allocatedWidth_ = allocWidth;
    allocatedHeight_ = allocHeight;
  }
  width_ = width;
  height_ = height;
  glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo_);
  glViewport(0, 0, width, height);
  glScissor(0, 0, width, height);
  const GLfloat color[] = {background, background, background, 1.0f};
  const GLfloat normal[] = {0.5f, 1.0f, 0.5f, 1.0f};
  glClearBufferfv(GL_COLOR, 0, color);
  glClearBufferfv(GL_COLOR, 1, normal);
  glClear(GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT);
  return true;
}

void AmbientOcclusion::Composite(GLuint target, int x, int y, const glm::mat4& view,
                                 const glm::mat4& projection, bool blackHot,
                                 const AmbientOcclusionSettings& settings,
                                 const VoxelAoSettings* voxel, const VoxelAoBinding* grid,
                                 const NprSettings* outlines, const LightingSettings* lighting,
                                 const std::vector<BounceLight>* bounceLights) {
  const glm::mat4 inverse = glm::inverse(projection * view);
  const glm::vec2 paneSize(static_cast<float>(width_), static_cast<float>(height_));
  const glm::vec2 uvScale(paneSize.x / static_cast<float>(allocatedWidth_),
                          paneSize.y / static_cast<float>(allocatedHeight_));
  // Reduced-resolution AO (mobile preset): the occlusion pass renders into
  // the lower-left corner, like the NPR path's fixed half-res. Scale 1 keeps
  // the exact full-res pass.
  const float scale = voxel ? std::clamp(voxel->resolutionScale, 0.25f, 1.0f) : 1.0f;
  const int aoW = scale == 1.0f ? width_ : std::max(static_cast<int>(width_ * scale), 1);
  const int aoH = scale == 1.0f ? height_ : std::max(static_cast<int>(height_ * scale), 1);
  glBindFramebuffer(GL_FRAMEBUFFER, occlusionFbo_);
  glViewport(0, 0, aoW, aoH);
  glScissor(0, 0, aoW, aoH);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  BindTexture(depth_, 0);
  BindTexture(normal_, 1);
  occlusionShader_.Use();
  occlusionShader_.SetInt("uDepth", 0);
  occlusionShader_.SetInt("uNormal", 1);
  occlusionShader_.SetMat4("uInverseViewProjection", inverse);
  occlusionShader_.SetMat4("uProjection", projection);
  occlusionShader_.SetMat4("uView", view);
  occlusionShader_.SetVec2("uPaneSize", paneSize);
  occlusionShader_.SetVec2("uUvScale", uvScale);
  occlusionShader_.SetFloat("uRadius", std::max(settings.radius, 0.01f));
  occlusionShader_.SetInt("uSteps", std::max(settings.quality, 1));
  occlusionShader_.SetInt("uAoSnap", scale == 1.0f ? 0 : 1);
  occlusionShader_.SetVec2("uAoPixel", glm::vec2(paneSize.x / static_cast<float>(aoW),
                                                 paneSize.y / static_cast<float>(aoH)));
  const bool voxelBound = SetVoxelUniforms(occlusionShader_, voxel, grid);
  glBindVertexArray(vao_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  if (voxelBound) {
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_3D, 0);
  }

  glBindFramebuffer(GL_FRAMEBUFFER, target);
  glViewport(x, y, width_, height_);
  glScissor(x, y, width_, height_);
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_ALWAYS);
  BindTexture(color_, 2);
  BindTexture(occlusion_, 3);
  compositeShader_.Use();
  compositeShader_.SetInt("uDepth", 0);
  compositeShader_.SetInt("uNormal", 1);
  compositeShader_.SetInt("uScene", 2);
  compositeShader_.SetInt("uOcclusion", 3);
  compositeShader_.SetInt("uBlackHot", blackHot ? 1 : 0);
  compositeShader_.SetMat4("uInverseViewProjection", inverse);
  compositeShader_.SetVec2("uPaneSize", paneSize);
  compositeShader_.SetVec2("uUvScale", uvScale);
  // Exact per-axis ratios: a rounded shared scalar would sample stale rows
  // past the rendered region when height * scale is fractional (stripes).
  const glm::vec2 aoScale = scale == 1.0f ? glm::vec2(1.0f)
                                          : glm::vec2(static_cast<float>(aoW) / paneSize.x,
                                                      static_cast<float>(aoH) / paneSize.y);
  compositeShader_.SetVec2("uAoScale", aoScale);
  occlusionUvScale_ = uvScale * aoScale;
  SetBounceUniforms(compositeShader_, voxel, voxelBound);
  SetLightingUniforms(compositeShader_, lighting, bounceLights);
  compositeShader_.SetFloat("uStrength", std::max(settings.strength, 0.0f));
  compositeShader_.SetInt("uBlurRadius", std::max(settings.softness, 0));
  compositeShader_.SetFloat("uThickness",
                            outlines ? std::max(outlines->outlineThickness, 0.0f) : 0.0f);
  compositeShader_.SetFloat("uOutline",
                            outlines ? std::clamp(outlines->outlineStrength, 0.0f, 1.0f) : 0.0f);
  compositeShader_.SetFloat("uPixelScale", 2.0f / std::max(projection[1][1] * paneSize.y, 1e-4f));
  compositeShader_.SetFloat("uDetailSize",
                            outlines ? std::max(outlines->detailSize, 0.0f) : 0.0f);
  compositeShader_.SetVec2("uHaze", haze_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  glBindVertexArray(0);
  glDepthFunc(GL_LESS);
  // No AO attachments stay bound when the next pane starts capturing.
  for (int unit = 3; unit >= 0; --unit) BindTexture(0, unit);
}

void AmbientOcclusion::CompositeNpr(GLuint target, int x, int y, const glm::mat4& view,
                                    const glm::mat4& projection, const NprSettings& settings,
                                    const VoxelAoSettings* voxel, const VoxelAoBinding* grid) {
  const glm::mat4 inverse = glm::inverse(projection * view);
  const glm::vec2 paneSize(static_cast<float>(width_), static_cast<float>(height_));
  const glm::vec2 uvScale(paneSize.x / static_cast<float>(allocatedWidth_),
                          paneSize.y / static_cast<float>(allocatedHeight_));
  // Half-res AO: the occlusion shader renders into the lower-left corner of
  // its target; the pane UVs still span the whole pane.
  const int halfW = std::max(width_ / 2, 1), halfH = std::max(height_ / 2, 1);
  glBindFramebuffer(GL_FRAMEBUFFER, occlusionFbo_);
  glViewport(0, 0, halfW, halfH);
  glScissor(0, 0, halfW, halfH);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  BindTexture(depth_, 0);
  BindTexture(normal_, 1);
  occlusionShader_.Use();
  occlusionShader_.SetInt("uDepth", 0);
  occlusionShader_.SetInt("uNormal", 1);
  occlusionShader_.SetMat4("uInverseViewProjection", inverse);
  occlusionShader_.SetMat4("uProjection", projection);
  occlusionShader_.SetMat4("uView", view);
  occlusionShader_.SetVec2("uPaneSize", paneSize);
  occlusionShader_.SetVec2("uUvScale", uvScale);
  occlusionShader_.SetFloat("uRadius", std::max(settings.ao.radius, 0.01f));
  occlusionShader_.SetInt("uSteps", std::max(settings.ao.quality, 1));
  // The NPR half-res pass predates the snap and its goldens pin the
  // unsnapped reconstruction.
  occlusionShader_.SetInt("uAoSnap", 0);
  const bool voxelBound = SetVoxelUniforms(occlusionShader_, voxel, grid);
  glBindVertexArray(vao_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  if (voxelBound) {
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_3D, 0);
  }

  glBindFramebuffer(GL_FRAMEBUFFER, target);
  glViewport(x, y, width_, height_);
  glScissor(x, y, width_, height_);
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_ALWAYS);
  BindTexture(color_, 2);
  BindTexture(occlusion_, 3);
  nprShader_.Use();
  nprShader_.SetInt("uDepth", 0);
  nprShader_.SetInt("uNormal", 1);
  nprShader_.SetInt("uScene", 2);
  nprShader_.SetInt("uOcclusion", 3);
  nprShader_.SetMat4("uInverseViewProjection", inverse);
  nprShader_.SetVec2("uPaneSize", paneSize);
  nprShader_.SetVec2("uUvScale", uvScale);
  const glm::vec2 aoScale(static_cast<float>(halfW) / paneSize.x,
                          static_cast<float>(halfH) / paneSize.y);
  nprShader_.SetVec2("uAoScale", aoScale);
  occlusionUvScale_ = uvScale * aoScale;
  SetBounceUniforms(nprShader_, voxel, voxelBound);
  nprShader_.SetFloat("uStrength", std::max(settings.ao.strength, 0.0f));
  nprShader_.SetInt("uBlurRadius", std::max(settings.ao.softness, 0));
  nprShader_.SetFloat("uThickness", std::max(settings.outlineThickness, 0.0f));
  nprShader_.SetFloat("uOutline", std::clamp(settings.outlineStrength, 0.0f, 1.0f));
  nprShader_.SetFloat("uPixelScale", 2.0f / std::max(projection[1][1] * paneSize.y, 1e-4f));
  nprShader_.SetFloat("uDetailSize", std::max(settings.detailSize, 0.0f));
  nprShader_.SetVec2("uHaze", haze_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  glBindVertexArray(0);
  glDepthFunc(GL_LESS);
  for (int unit = 3; unit >= 0; --unit) BindTexture(0, unit);
}

namespace {
// Copies the color attachments 0 and 1 and depth/stencil of `from` into the
// same attachments of `to` (identical formats), over a width x height corner.
void CopyGBuffer(GLuint from, GLuint to, int width, int height) {
  glDisable(GL_SCISSOR_TEST);
  glBindFramebuffer(GL_READ_FRAMEBUFFER, from);
  glBindFramebuffer(GL_DRAW_FRAMEBUFFER, to);
  for (int i = 0; i < 2; ++i) {
    const GLenum attachment = GL_COLOR_ATTACHMENT0 + i;
    const GLenum drawBuffers[] = {i == 0 ? attachment : GL_NONE, i == 1 ? attachment : GL_NONE};
    glReadBuffer(attachment);
    glDrawBuffers(2, drawBuffers);
    glBlitFramebuffer(0, 0, width, height, 0, 0, width, height, GL_COLOR_BUFFER_BIT, GL_NEAREST);
  }
  glBlitFramebuffer(0, 0, width, height, 0, 0, width, height,
                    GL_DEPTH_BUFFER_BIT | GL_STENCIL_BUFFER_BIT, GL_NEAREST);
  const GLenum both[] = {GL_COLOR_ATTACHMENT0, GL_COLOR_ATTACHMENT1};
  glDrawBuffers(2, both);
  glReadBuffer(GL_COLOR_ATTACHMENT0);
  glBindFramebuffer(GL_READ_FRAMEBUFFER, from);
  glDrawBuffers(2, both);
  glReadBuffer(GL_COLOR_ATTACHMENT0);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  glEnable(GL_SCISSOR_TEST);
}
}  // namespace

void AmbientOcclusion::SaveScene() {
  if (!sceneFbo_) return;
  if (backupWidth_ != allocatedWidth_ || backupHeight_ != allocatedHeight_) {
    if (!backupFbo_) glGenFramebuffers(1, &backupFbo_);
    glActiveTexture(GL_TEXTURE0);
    Allocate(backupColor_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, allocatedWidth_, allocatedHeight_);
    Allocate(backupNormal_, GL_RGBA8, GL_RGBA, GL_UNSIGNED_BYTE, allocatedWidth_,
             allocatedHeight_);
    Allocate(backupDepth_, GL_DEPTH24_STENCIL8, GL_DEPTH_STENCIL, GL_UNSIGNED_INT_24_8,
             allocatedWidth_, allocatedHeight_);
    glBindTexture(GL_TEXTURE_2D, 0);
    glBindFramebuffer(GL_FRAMEBUFFER, backupFbo_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, backupColor_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT1, GL_TEXTURE_2D, backupNormal_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_TEXTURE_2D,
                           backupDepth_, 0);
    backupWidth_ = allocatedWidth_;
    backupHeight_ = allocatedHeight_;
  }
  CopyGBuffer(sceneFbo_, backupFbo_, width_, height_);
  glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo_);
  glViewport(0, 0, width_, height_);
  glScissor(0, 0, width_, height_);
  glDisable(GL_BLEND);
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_LESS);
}

void AmbientOcclusion::RestoreScene() {
  if (!sceneFbo_ || !backupFbo_) return;
  CopyGBuffer(backupFbo_, sceneFbo_, width_, height_);
}

void AmbientOcclusion::BeginFaded() {
  glBindFramebuffer(GL_FRAMEBUFFER, sceneFbo_);
  glViewport(0, 0, width_, height_);
  glScissor(0, 0, width_, height_);
  glDisable(GL_BLEND);
  glDisable(GL_STENCIL_TEST);
  glClear(GL_STENCIL_BUFFER_BIT);  // The caller's own stencil cap starts clean.
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_LESS);
}

void AmbientOcclusion::CompositeFadedOutlines(GLuint target, int x, int y,
                                              const glm::mat4& view,
                                              const glm::mat4& projection,
                                              const NprSettings& settings, float opacity,
                                              float interiorOpacity) {
  const glm::mat4 inverse = glm::inverse(projection * view);
  const glm::vec2 paneSize(static_cast<float>(width_), static_cast<float>(height_));
  const glm::vec2 uvScale(paneSize.x / static_cast<float>(allocatedWidth_),
                          paneSize.y / static_cast<float>(allocatedHeight_));
  glBindFramebuffer(GL_FRAMEBUFFER, target);
  glViewport(x, y, width_, height_);
  glScissor(x, y, width_, height_);
  glDisable(GL_DEPTH_TEST);
  glDepthMask(GL_FALSE);
  glEnable(GL_BLEND);
  glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
  BindTexture(depth_, 0);
  BindTexture(normal_, 1);
  fadedOutlineShader_.Use();
  fadedOutlineShader_.SetInt("uDepth", 0);
  fadedOutlineShader_.SetInt("uNormal", 1);
  fadedOutlineShader_.SetMat4("uInverseViewProjection", inverse);
  fadedOutlineShader_.SetVec2("uPaneSize", paneSize);
  fadedOutlineShader_.SetVec2("uUvScale", uvScale);
  fadedOutlineShader_.SetFloat("uThickness", std::max(settings.outlineThickness, 0.0f));
  fadedOutlineShader_.SetFloat("uOutline", std::clamp(settings.outlineStrength, 0.0f, 1.0f));
  fadedOutlineShader_.SetFloat("uOpacity", opacity);
  fadedOutlineShader_.SetFloat("uInteriorOpacity", interiorOpacity);
  fadedOutlineShader_.SetFloat("uPixelScale", 2.0f / std::max(projection[1][1] * paneSize.y, 1e-4f));
  fadedOutlineShader_.SetFloat("uDetailSize", std::max(settings.detailSize, 0.0f));
  glBindVertexArray(vao_);
  glDrawArrays(GL_TRIANGLES, 0, 3);
  RecordDraw(3, 1);
  glBindVertexArray(0);
  glDisable(GL_BLEND);
  glEnable(GL_DEPTH_TEST);
  glDepthMask(GL_TRUE);
  glDepthFunc(GL_LESS);
  for (int unit = 1; unit >= 0; --unit) BindTexture(0, unit);
}

}  // namespace gfx
