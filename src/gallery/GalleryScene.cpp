#include "gallery/GalleryScene.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#include <GLES3/gl3.h>
#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include "game/Cover.h"
#include "game/Types.h"
#include "game/Weapon.h"
#include "gfx/FigureRig.h"
#include "gfx/StreetFixtureMesh.h"
#include "gallery/BuildingShowcase.h"

using tactics::Unit;
using tactics::WeaponType;

namespace gallery {
namespace {

constexpr float kTwoPi = 6.28318530717958647692f;
constexpr float kTurntableSeconds = 8.0f;
// Buildings are big: circle them slower so the facades read.
constexpr float kBuildingOrbitSeconds = 16.0f;
// One full gait cycle at the game's default run: walkPhase advances 2*pi per
// kWalkStrideLength world units covered at kMoveSpeed.
constexpr float kRunCycleSeconds =
    tactics::constants::kWalkStrideLength / tactics::constants::kMoveSpeed;
// Demo zipline ride: a 12-unit cable at a 0.6 slope, covered in kZipRideSeconds.
constexpr float kZipRideLength = 12.0f;
constexpr float kZipRideSlope = 0.6f;
constexpr float kZipRideSeconds = 3.0f;
// Flag grab loop: the game's pickup dip, then a stretch standing with the
// grabbed flag on the back before the loop restarts.
constexpr float kFlagGrabLoopSeconds =
    tactics::constants::kGrabAnimDuration + 1.4f;

// Same single directional light as the game scene, minus the shadow map:
// the gallery shows one model on an empty stage, so shadows would only
// add cross-driver noise to the goldens.
const std::string kLitVertexShaderSrc = gfx::FigureVertexShader(R"(
layout(location = 0) in vec3 aPos;
layout(location = 1) in vec3 aNormal;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vWorldPos;
out vec3 vWorldNormal;
void main() {
  vec4 position = vec4(aPos, 1.0);
  vec3 normal = aNormal;
  SkinVertex(position, normal);
  vec4 world = uModel * position;
  vWorldPos = world.xyz;
  vWorldNormal = transpose(inverse(mat3(uModel))) * normal;
  gl_Position = uMVP * position;
}
)");

const char* kLitFragmentShaderSrc = R"(#version 300 es
precision highp float;
in vec3 vWorldPos;
in vec3 vWorldNormal;
uniform vec4 uColor;
uniform vec3 uLightDir;  // Direction the light travels; surfaces face -uLightDir.
uniform vec3 uViewPos;
out vec4 FragColor;
void main() {
  vec3 normal = normalize(vWorldNormal);
  vec3 viewDir = normalize(uViewPos - vWorldPos);
  if (dot(normal, viewDir) < 0.0) normal = -normal;
  float diffuse = max(dot(normal, -uLightDir), 0.0);
  const float kAmbient = 0.35;
  float lit = kAmbient + diffuse * 0.65;
  FragColor = vec4(uColor.rgb * lit, uColor.a);
}
)";

const glm::vec3 kLightDir = glm::normalize(glm::vec3(0.35f, -1.0f, 0.25f));
const glm::vec4 kGroundColor(0.16f, 0.18f, 0.20f, 1.0f);

// Street fixtures (issue #153). The game draws them all in its obstacle
// grey; the gallery gives each model a flat colour of its own so the sheet
// reads at a glance. Vehicles first, then the sidewalk and alley items.
struct FixtureEntry {
  tactics::StreetFixtureModel model;
  const char* slug;
  const char* label;
  glm::vec4 color;
};
const FixtureEntry kFixtures[] = {
    {tactics::StreetFixtureModel::ParkedCar, "car", "Parked car (sedan)",
     {0.62f, 0.66f, 0.70f, 1.0f}},
    {tactics::StreetFixtureModel::Suv, "suv", "SUV", {0.30f, 0.38f, 0.52f, 1.0f}},
    {tactics::StreetFixtureModel::Pickup, "pickup", "Pickup truck",
     {0.58f, 0.30f, 0.22f, 1.0f}},
    {tactics::StreetFixtureModel::CoachBus, "coach_bus", "Coach bus",
     {0.82f, 0.80f, 0.74f, 1.0f}},
    {tactics::StreetFixtureModel::Bench, "bench", "Bench", {0.45f, 0.34f, 0.22f, 1.0f}},
    {tactics::StreetFixtureModel::Newsstand, "newsstand", "Newsstand",
     {0.28f, 0.45f, 0.32f, 1.0f}},
    {tactics::StreetFixtureModel::Planter, "planter", "Planter", {0.50f, 0.46f, 0.40f, 1.0f}},
    {tactics::StreetFixtureModel::Dumpster, "dumpster", "Dumpster",
     {0.22f, 0.42f, 0.30f, 1.0f}},
    {tactics::StreetFixtureModel::TrashBin, "trash_bin", "Trash bin",
     {0.36f, 0.38f, 0.40f, 1.0f}},
    {tactics::StreetFixtureModel::FireHydrant, "fire_hydrant", "Fire hydrant",
     {0.78f, 0.14f, 0.09f, 1.0f}},
    {tactics::StreetFixtureModel::ParkingMeter, "parking_meter", "Parking meter",
     {0.38f, 0.44f, 0.45f, 1.0f}},
    {tactics::StreetFixtureModel::Mailbox, "mailbox", "Mailbox",
     {0.70f, 0.12f, 0.14f, 1.0f}},
};

glm::vec4 FixtureColor(tactics::StreetFixtureModel model) {
  for (const FixtureEntry& f : kFixtures) {
    if (f.model == model) return f.color;
  }
  return glm::vec4(0.5f, 0.5f, 0.5f, 1.0f);
}

// Empty-mag animation (issue #140): shot k leaves at k * the weapon's fire
// interval, the same pacing a committed burst uses in the game.
constexpr float kEmptyMagHoldSeconds = 1.0f;  // Rest after the last shot.
constexpr float kTracerRange = 6.0f;          // How far the demo bullets fly.

float EmptyMagDuration(tactics::WeaponType weapon) {
  const tactics::WeaponStats& stats = tactics::StatsOf(weapon);
  return (stats.magazineSize - 1) * stats.shotIntervalSeconds +
         tactics::constants::kShootAnimDuration + kEmptyMagHoldSeconds;
}

// Shots fired by loop time `t` (0 before the first) and the shoot-beat time
// the shooter is at, replaying GameLogic's rule: a follow-up shot landing
// while the beat still plays only re-triggers the recoil kick, otherwise the
// weapon is drawn afresh.
struct EmptyMagState {
  int fired = 0;
  float shootElapsed = -1.0f;
};

EmptyMagState SampleEmptyMag(tactics::WeaponType weapon, double t) {
  const tactics::WeaponStats& stats = tactics::StatsOf(weapon);
  EmptyMagState state;
  if (t < 0.0) return state;
  const int last = std::min(stats.magazineSize - 1,
                            static_cast<int>(std::floor(t / stats.shotIntervalSeconds)));
  float elapsed = -1.0f;
  for (int i = 0; i <= last; ++i) {
    if (i > 0 && elapsed >= 0.0f) {
      elapsed += stats.shotIntervalSeconds;
      if (elapsed >= tactics::constants::kShootAnimDuration) elapsed = -1.0f;
    }
    elapsed = elapsed >= 0.0f ? tactics::constants::kShootRecoilStart : 0.0f;
  }
  elapsed += static_cast<float>(t - last * stats.shotIntervalSeconds);
  state.fired = last + 1;
  state.shootElapsed = elapsed < tactics::constants::kShootAnimDuration ? elapsed : -1.0f;
  return state;
}

// End point of bullet `index`: a uniformly scattered ray inside the weapon's
// cone (same hash as the game), flown kTracerRange from the muzzle.
glm::vec3 BulletEnd(const Unit& unit, int index) {
  const float scatter =
      glm::radians(tactics::StatsOf(unit.weapon).scatterHalfAngleDegrees);
  const float radius = std::sqrt(tactics::ScatterUnit(0, 1, index, 1)) * scatter;
  const float theta = kTwoPi * tactics::ScatterUnit(0, 1, index, 2);
  const float yaw = radius * std::cos(theta);
  const float pitch = radius * std::sin(theta);
  const glm::vec3 dir(std::cos(pitch) * std::cos(yaw), std::sin(pitch),
                      std::cos(pitch) * std::sin(yaw));
  return unit.MuzzlePosition() + dir * kTracerRange;
}

// A thin box from `a` to `b` (tracer line) as a lit part.
gfx::FigurePart TracerPart(const glm::vec3& a, const glm::vec3& b, const glm::vec4& color) {
  constexpr float kThickness = 0.02f;
  const glm::vec3 delta = b - a;
  const float length = glm::length(delta);
  const glm::vec3 dir = delta / length;
  // Box local +X runs along the line.
  const glm::vec3 side = glm::normalize(glm::cross(dir, glm::vec3(0.0f, 1.0f, 0.0f)));
  const glm::vec3 up = glm::cross(side, dir);
  glm::mat4 frame(1.0f);
  frame[0] = glm::vec4(dir, 0.0f);
  frame[1] = glm::vec4(up, 0.0f);
  frame[2] = glm::vec4(side, 0.0f);
  frame[3] = glm::vec4(a, 1.0f);
  gfx::FigurePart part;
  part.model = frame * glm::translate(glm::mat4(1.0f), glm::vec3(0.0f, -kThickness * 0.5f, -kThickness * 0.5f)) *
               glm::scale(glm::mat4(1.0f), glm::vec3(length, kThickness, kThickness));
  part.color = color;
  part.primitive = gfx::FigurePrimitive::Box;
  return part;
}

}  // namespace

const std::vector<GalleryItem>& Catalog() {
  static const std::vector<GalleryItem> items = [] {
    std::vector<GalleryItem> v;
    struct W {
      WeaponType type;
      const char* slug;
      const char* label;
    };
    const W weapons[] = {
        {WeaponType::DesertEagle, "deagle", "Desert Eagle"},
        {WeaponType::AssaultRifle, "ar", "Assault rifle"},
        {WeaponType::SniperRifle, "sniper", "Sniper rifle"},
    };
    for (const W& w : weapons) {
      v.push_back({w.slug, w.label, ItemKind::WeaponModel, w.type, AnimKind::Idle,
                   kTurntableSeconds});
    }
    struct A {
      AnimKind kind;
      const char* slug;
      const char* label;
      float duration;
    };
    const A anims[] = {
        {AnimKind::Idle, "idle", "idle", tactics::constants::kIdleAnimDuration},
        {AnimKind::Run, "run", "run", kRunCycleSeconds},
        {AnimKind::Shoot, "shoot", "shoot", tactics::constants::kShootAnimDuration},
        {AnimKind::ZipDown, "zip_down", "zipline (downhill)", kZipRideSeconds},
        {AnimKind::ZipUp, "zip_up", "zipline (uphill)", kZipRideSeconds},
        {AnimKind::EmptyMag, "empty_mag", "empty mag", 0.0f},  // Per weapon, below.
        {AnimKind::Throw, "throw", "grenade throw", tactics::constants::kThrowAnimDuration},
        {AnimKind::CoverLean, "cover_lean", "cover (wall lean)",
         gfx::kCoverLeanLoopSeconds},
        {AnimKind::CoverCrouch, "cover_crouch", "cover (crouch)",
         gfx::kCoverCrouchLoopSeconds},
        {AnimKind::PeekLeft, "peek_l", "tactical peek L",
         tactics::constants::kPeekTotalSeconds},
        {AnimKind::PeekRight, "peek_r", "tactical peek R",
         tactics::constants::kPeekTotalSeconds},
        {AnimKind::FlagGrab, "flag_grab", "flag grab", kFlagGrabLoopSeconds},
        {AnimKind::AttackLean, "attack_lean", "attack (elbows on sill)",
         gfx::kCoverLeanLoopSeconds},
    };
    for (const W& w : weapons) {
      for (A a : anims) {
        if (a.kind == AnimKind::EmptyMag) a.duration = EmptyMagDuration(w.type);
        // Leaked once at startup; ids/labels must outlive the catalog.
        char* id = new char[64];
        char* label = new char[64];
        std::snprintf(id, 64, "%s_%s", w.slug, a.slug);
        std::snprintf(label, 64, "%s - %s", w.label, a.label);
        v.push_back({id, label, ItemKind::Animation, w.type, a.kind, a.duration});
      }
    }
    for (const FixtureEntry& f : kFixtures) {
      GalleryItem item{f.slug, f.label, ItemKind::StreetFixture, WeaponType::DesertEagle,
                       AnimKind::Idle, kTurntableSeconds};
      item.fixture = f.model;
      v.push_back(item);
    }
    for (int k = 0; k < tactics::kBuildingKindCount; ++k) {
      const auto kind = static_cast<tactics::BuildingKind>(k);
      char* id = new char[64];  // Leaked once at startup, like the animation ids.
      std::snprintf(id, 64, "building_%s", BuildingShowcaseSlug(kind));
      GalleryItem item{id, BuildingShowcaseLabel(kind), ItemKind::Building,
                       WeaponType::DesertEagle, AnimKind::Idle, kBuildingOrbitSeconds};
      item.building = kind;
      v.push_back(item);
    }
    return v;
  }();
  return items;
}

tactics::Obstacle FixtureObstacle(const GalleryItem& item) {
  const glm::vec3 extent = tactics::StreetFixtureExtent(item.fixture);
  tactics::Obstacle obstacle;
  obstacle.bounds = tactics::AABB{glm::vec3(-0.5f * extent.x, 0.0f, -0.5f * extent.z),
                                  glm::vec3(0.5f * extent.x, extent.y, 0.5f * extent.z)};
  obstacle.kind = tactics::ObstacleKind::Cover;
  obstacle.fixtureModel = item.fixture;
  obstacle.fixtureYaw = 0.0f;
  obstacle.fixtureBaseY = 0.0f;
  return obstacle;
}

glm::vec3 ViewState::Position() const {
  return target + distance * glm::vec3(std::cos(pitchRadians) * std::cos(yawRadians),
                                       std::sin(pitchRadians),
                                       std::cos(pitchRadians) * std::sin(yawRadians));
}

glm::mat4 ViewState::ViewMatrix() const {
  return glm::lookAt(Position(), target, glm::vec3(0.0f, 1.0f, 0.0f));
}

glm::mat4 ViewState::ProjectionMatrix(float aspectRatio) const {
  return glm::perspective(glm::radians(45.0f), aspectRatio, 0.05f, 100.0f);
}

ViewState DefaultView(int itemIndex) {
  const GalleryItem& item = Catalog()[itemIndex];
  ViewState view;
  if (item.kind == ItemKind::WeaponModel) {
    glm::vec3 lo, hi;
    gfx::WeaponLocalBounds(item.weapon, &lo, &hi);
    view.target = (lo + hi) * 0.5f;
    // Side profile (+X muzzle pointing screen-right), close enough to fill
    // the frame at any weapon length.
    view.yawRadians = glm::radians(90.0f);
    view.pitchRadians = glm::radians(10.0f);
    view.distance = glm::length(hi - lo) * 1.15f;
  } else if (item.kind == ItemKind::StreetFixture) {
    // Three-quarter view from a little above, far enough for the whole box.
    const glm::vec3 extent = tactics::StreetFixtureExtent(item.fixture);
    view.target = glm::vec3(0.0f, extent.y * 0.45f, 0.0f);
    view.yawRadians = glm::radians(35.0f);
    view.pitchRadians = glm::radians(18.0f);
    view.distance = glm::length(extent) * 1.25f;
  } else {
    // Front-right three-quarter view of the whole figure (it faces +X).
    view.target = glm::vec3(0.0f, 0.8f, 0.0f);
    view.yawRadians = glm::radians(30.0f);
    view.pitchRadians = glm::radians(14.0f);
    view.distance = 3.6f;
    if (item.anim == AnimKind::PeekLeft || item.anim == AnimKind::PeekRight) {
      // The peek travels its full lean toward the corner (world +/-Z for
      // the L/R items): frame the midpoint of that travel from further out
      // so the leaned-out hold stays on screen.
      view.target.z = item.anim == AnimKind::PeekLeft ? 0.55f : -0.55f;
      view.distance = 4.6f;
    }
    if (item.anim == AnimKind::EmptyMag) {
      // Over the shooter's shoulder, so the fan of scattered bullet lines
      // downrange (+X) toward the backstop reads as a spread.
      view.target = glm::vec3(kTracerRange * 0.45f, 1.0f, 0.0f);
      view.yawRadians = glm::radians(200.0f);
      view.pitchRadians = glm::radians(22.0f);
      view.distance = 7.5f;
    }
  }
  return view;
}

Unit AnimationUnit(const GalleryItem& item, double t) {
  Unit unit;
  unit.id = 0;
  unit.team = tactics::Team::Blue;
  unit.position = glm::vec3(0.0f);
  unit.facingYaw = 0.0f;
  unit.weapon = item.weapon;
  switch (item.anim) {
    case AnimKind::Idle:
      unit.idleElapsed = static_cast<float>(t);
      break;
    case AnimKind::Run:
      unit.walkBlend = 1.0f;
      unit.walkPhase = static_cast<float>(kTwoPi * t / kRunCycleSeconds);
      break;
    case AnimKind::Shoot:
      unit.shootElapsed =
          static_cast<float>(std::fmod(t, tactics::constants::kShootAnimDuration));
      unit.shootAimYaw = unit.facingYaw;
      break;
    case AnimKind::ZipDown:
    case AnimKind::ZipUp:
      unit.idleElapsed = static_cast<float>(t);
      unit.rideLength = kZipRideLength;
      unit.rideTravel = static_cast<float>(std::fmod(t, kZipRideSeconds) / kZipRideSeconds) *
                        kZipRideLength;
      unit.rideSlope = item.anim == AnimKind::ZipDown ? -kZipRideSlope : kZipRideSlope;
      break;
    case AnimKind::EmptyMag:
      unit.shootElapsed = SampleEmptyMag(item.weapon, t).shootElapsed;
      unit.shootAimYaw = unit.facingYaw;
      break;
    case AnimKind::Throw:
      unit.throwElapsed =
          static_cast<float>(std::fmod(t, tactics::constants::kThrowAnimDuration));
      break;
    case AnimKind::CoverLean:
    case AnimKind::CoverCrouch:
      // Holding cover that sits behind the figure (toward -X), so the pose
      // leans back onto the prop while the figure faces the camera side.
      unit.idleElapsed = static_cast<float>(t);
      unit.coverKind = item.anim == AnimKind::CoverLean ? 1 : 2;
      unit.coverBlend = 1.0f;
      unit.coverYaw = glm::pi<float>();
      break;
    case AnimKind::AttackLean:
      // Attack position (issue #369): the sill sits ahead of the figure, so
      // it leans forward with the elbows on the edge, weapon level.
      unit.idleElapsed = static_cast<float>(t);
      unit.coverKind = 3;
      unit.coverBlend = 1.0f;
      unit.coverYaw = 0.0f;
      break;
    case AnimKind::PeekLeft:
    case AnimKind::PeekRight:
      // One full peek beat, in place, around the far corner of a wall
      // behind the figure's starting heading -- the deepest tactical spot,
      // so the beat shows everything: the half-turn to the wall sweeping
      // out smoothly with the lean, the step the deep lean needs, the
      // exposed hold, and the unwind. L/R matches the game's Peek L /
      // Peek R buttons: the side relative to the figure once it faces
      // the wall.
      unit.idleElapsed = static_cast<float>(t);
      unit.peekElapsed =
          static_cast<float>(std::fmod(t, tactics::constants::kPeekTotalSeconds));
      unit.peekLegYaw = unit.facingYaw;
      unit.peekWallYaw = unit.peekLegYaw + glm::pi<float>();
      unit.peekYaw = unit.peekWallYaw + (item.anim == AnimKind::PeekRight
                                             ? glm::half_pi<float>()
                                             : -glm::half_pi<float>());
      unit.peekLean = tactics::kPeekHeadClearance + tactics::kCoverEdgeReach;
      unit.facingYaw = unit.peekWallYaw;  // As the sim holds it mid-beat.
      break;
    case AnimKind::FlagGrab:
      // The pickup dip (kGrabAnimDuration), then standing with the grabbed
      // flag on the back for the rest of the loop.
      unit.idleElapsed = static_cast<float>(t);
      unit.grabElapsed = static_cast<float>(std::fmod(t, kFlagGrabLoopSeconds));
      unit.carryingFlag = unit.grabElapsed >= tactics::constants::kGrabAnimDuration;
      break;
  }
  return unit;
}

bool GalleryRenderer::Init() {
  if (!litShader_.Compile(kLitVertexShaderSrc, kLitFragmentShaderSrc)) {
    return false;
  }
  cubeMesh_.Init();
  sphereMesh_.Init();
  figureMesh_.Init();
  fixtureMesh_.Init();
  glEnable(GL_DEPTH_TEST);
  return true;
}

void GalleryRenderer::Destroy() {
  fixtureMesh_.Destroy();
  fixtureMeshItem_ = -1;
  figureMesh_.Destroy();
  sphereMesh_.Destroy();
  cubeMesh_.Destroy();
}

void GalleryRenderer::Render(int itemIndex, double t, const ViewState& view, int width,
                             int height) {
  const GalleryItem& item = Catalog()[itemIndex];

  glViewport(0, 0, width, height);
  glClearColor(0.10f, 0.11f, 0.13f, 1.0f);
  glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

  const glm::mat4 viewProj =
      view.ProjectionMatrix(static_cast<float>(width) / static_cast<float>(height)) *
      view.ViewMatrix();
  litShader_.Use();
  litShader_.SetVec3("uLightDir", kLightDir);
  litShader_.SetVec3("uViewPos", view.Position());

  gfx::FigureParts parts;
  if (item.kind == ItemKind::Building) return;  // Drawn by MapView::RenderBuilding.
  if (item.kind == ItemKind::StreetFixture) {
    // Turntable like the weapons, with the stage floor sized to the model's
    // footprint; the mesh is the game's own batched fixture geometry.
    if (fixtureMeshItem_ != itemIndex) {
      gfx::LitVertices vertices;
      std::vector<GLuint> indices;
      gfx::AppendStreetFixture(FixtureObstacle(item), &vertices, &indices);
      fixtureMesh_.SetMesh(vertices, indices);
      fixtureMeshItem_ = itemIndex;
    }
    const glm::vec3 extent = tactics::StreetFixtureExtent(item.fixture);
    const float stage = std::max(extent.x, extent.z) * 0.8f + 1.0f;
    const glm::mat4 spin =
        glm::rotate(glm::mat4(1.0f), static_cast<float>(kTwoPi * t / item.duration),
                    glm::vec3(0.0f, 1.0f, 0.0f));
    gfx::FigurePart ground;
    ground.model = spin * glm::translate(glm::mat4(1.0f), glm::vec3(-stage, -0.05f, -stage)) *
                   glm::scale(glm::mat4(1.0f), glm::vec3(2.0f * stage, 0.05f, 2.0f * stage));
    ground.color = kGroundColor;
    ground.primitive = gfx::FigurePrimitive::Box;
    litShader_.SetMat4("uModel", ground.model);
    litShader_.SetMat4("uMVP", viewProj * ground.model);
    litShader_.SetVec4("uColor", ground.color);
    cubeMesh_.Draw();
    litShader_.SetMat4("uModel", spin);
    litShader_.SetMat4("uMVP", viewProj * spin);
    litShader_.SetVec4("uColor", FixtureColor(item.fixture));
    fixtureMesh_.Draw();
    return;
  }
  if (item.kind == ItemKind::WeaponModel) {
    // Turntable: one revolution per item.duration around the vertical axis
    // through the weapon's center.
    const float yaw = static_cast<float>(kTwoPi * t / item.duration);
    glm::vec3 lo, hi;
    gfx::WeaponLocalBounds(item.weapon, &lo, &hi);
    const glm::vec3 center = (lo + hi) * 0.5f;
    const glm::mat4 spin = glm::translate(glm::mat4(1.0f), center) *
                           glm::rotate(glm::mat4(1.0f), yaw, glm::vec3(0.0f, 1.0f, 0.0f)) *
                           glm::translate(glm::mat4(1.0f), -center);
    parts = gfx::BuildWeaponParts(item.weapon);
    for (gfx::FigurePart& part : parts) part.model = spin * part.model;
  } else {
    // Stage floor under the figure, matching the game's ground color.
    gfx::FigurePart ground;
    ground.model = glm::translate(glm::mat4(1.0f), glm::vec3(-1.6f, -0.05f, -1.6f)) *
                   glm::scale(glm::mat4(1.0f), glm::vec3(3.2f, 0.05f, 3.2f));
    ground.color = kGroundColor;
    ground.primitive = gfx::FigurePrimitive::Box;
    parts.push_back(ground);
    const Unit unit = AnimationUnit(item, t);
    if (item.anim == AnimKind::CoverLean || item.anim == AnimKind::CoverCrouch) {
      // The prop the cover pose is using (it sits behind the figure, toward
      // -X, where AnimationUnit put the cover): a wall segment to lean back
      // against, or a chest-high block to crouch behind.
      gfx::FigurePart prop;
      if (item.anim == AnimKind::CoverLean) {
        prop.model = glm::translate(glm::mat4(1.0f), glm::vec3(-0.70f, 0.0f, -1.1f)) *
                     glm::scale(glm::mat4(1.0f), glm::vec3(0.24f, 1.9f, 2.2f));
      } else {
        prop.model = glm::translate(glm::mat4(1.0f), glm::vec3(-0.95f, 0.0f, -0.55f)) *
                     glm::scale(glm::mat4(1.0f), glm::vec3(0.6f, 1.05f, 1.1f));
      }
      prop.color = glm::vec4(0.45f, 0.45f, 0.48f, 1.0f);
      prop.primitive = gfx::FigurePrimitive::Box;
      parts.push_back(prop);
    }
    if (item.anim == AnimKind::AttackLean) {
      // The sill the attack pose rests its elbows on: a waist-high ledge in
      // front of the figure (toward +X, where AnimationUnit put it).
      gfx::FigurePart sill;
      sill.model = glm::translate(glm::mat4(1.0f), glm::vec3(0.45f, 0.0f, -1.1f)) *
                   glm::scale(glm::mat4(1.0f), glm::vec3(0.30f, 0.9f, 2.2f));
      sill.color = glm::vec4(0.45f, 0.45f, 0.48f, 1.0f);
      sill.primitive = gfx::FigurePrimitive::Box;
      parts.push_back(sill);
    }
    if (item.anim == AnimKind::PeekLeft || item.anim == AnimKind::PeekRight) {
      // The wall the beat peeks around: its face toward the figure (the
      // figure turns to -X), with the open corner kCoverEdgeReach along
      // the peek side, so the held lean puts the drawn head exactly
      // kPeekHeadClearance past it (the catalog's lean).
      const float side = item.anim == AnimKind::PeekLeft ? 1.0f : -1.0f;
      const float corner = side * tactics::kCoverEdgeReach;
      constexpr float kWallLength = 2.2f;
      gfx::FigurePart prop;
      prop.model =
          glm::translate(glm::mat4(1.0f),
                         glm::vec3(-0.69f, 0.0f,
                                   std::min(corner, corner - side * kWallLength))) *
          glm::scale(glm::mat4(1.0f), glm::vec3(0.24f, 1.9f, kWallLength));
      prop.color = glm::vec4(0.45f, 0.45f, 0.48f, 1.0f);
      prop.primitive = gfx::FigurePrimitive::Box;
      parts.push_back(prop);
    }
    if (item.anim == AnimKind::EmptyMag) {
      // Longer stage with a backstop plate, plus one tracer per bullet fired
      // so far; the newest flashes white-hot like in the game.
      parts.back().model =
          glm::translate(glm::mat4(1.0f), glm::vec3(-1.6f, -0.05f, -1.6f)) *
          glm::scale(glm::mat4(1.0f), glm::vec3(kTracerRange + 2.4f, 0.05f, 3.2f));
      gfx::FigurePart plate;
      plate.model = glm::translate(glm::mat4(1.0f), glm::vec3(kTracerRange + 0.1f, 0.0f, -1.2f)) *
                    glm::scale(glm::mat4(1.0f), glm::vec3(0.08f, 2.0f, 2.4f));
      plate.color = glm::vec4(0.35f, 0.18f, 0.16f, 1.0f);
      plate.primitive = gfx::FigurePrimitive::Box;
      parts.push_back(plate);
      const EmptyMagState mag = SampleEmptyMag(item.weapon, t);
      const tactics::WeaponStats& stats = tactics::StatsOf(item.weapon);
      Unit aimed = unit;
      aimed.facingYaw = unit.shootAimYaw;
      for (int i = 0; i < mag.fired; ++i) {
        const float age = static_cast<float>(t) - i * stats.shotIntervalSeconds;
        const float flash = glm::clamp(1.0f - age / 0.25f, 0.0f, 1.0f);
        const glm::vec4 color(glm::mix(glm::vec3(0.2f, 0.45f, 0.95f),
                                       glm::vec3(1.0f, 0.97f, 0.8f), flash),
                              1.0f);
        parts.push_back(TracerPart(aimed.MuzzlePosition(), BulletEnd(aimed, i), color));
      }
    }
    const gfx::Figure figure = gfx::BuildFigure(unit);
    litShader_.SetMat4("uModel", glm::mat4(1));
    litShader_.SetMat4("uMVP", viewProj);
    litShader_.SetVec4("uColor", figure.color);
    figureMesh_.Draw(litShader_, figure.world);
    parts.insert(parts.end(), figure.attachments.begin(), figure.attachments.end());
  }

  for (const gfx::FigurePart& part : parts) {
    litShader_.SetMat4("uModel", part.model);
    litShader_.SetMat4("uMVP", viewProj * part.model);
    litShader_.SetVec4("uColor", part.color);
    if (part.primitive == gfx::FigurePrimitive::Rounded) {
      sphereMesh_.Draw();
    } else {
      cubeMesh_.Draw();
    }
  }
}

}  // namespace gallery
