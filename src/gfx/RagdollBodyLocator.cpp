// Ragdoll-backed GameLogic::BodyLocator (dead-figure HUD marks): see
// InstallRagdollBodyLocator in Ragdoll.h.
#include <algorithm>

#include "game/GameLogic.h"
#include "game/Visibility.h"
#include "gfx/FigureRig.h"
#include "gfx/Ragdoll.h"

namespace gfx {

namespace {

// The colliders the renderer sets each frame (SceneRenderer: obstacles,
// rails, ground, standing figures), from `game`'s scene.
void LoadRagdollWorld(const tactics::GameLogic& game) {
  const tactics::Scene& scene = game.GetScene();
  // In-match world changes keep in-flight falls on their colliders, as the
  // renderer does; a fresh map (empty log) drops them.
  SetRagdollKeepInFlight(!game.WorldLog().empty());
  SetRagdollObstacles(scene.obstacles);
  SetRagdollRails(scene.massing);
  SetRagdollGround(scene.walkSurfaces, scene.ground);
  std::vector<RagdollFigureCollider> figures;
  for (const tactics::Unit& u : scene.units) {
    if (u.alive) figures.push_back({u.position, 0.30f, 1.75f});
  }
  SetRagdollFigures(figures);
}

}  // namespace

void InstallRagdollBodyLocator() {
  tactics::GameLogic::SetBodyLocator([](const tactics::GameLogic& game, const tactics::Unit& body,
                                        tactics::Team viewer,
                                        const tactics::TeamVisibility& visibility) {
    tactics::GameLogic::BodySighting b;
    const bool own = body.team == viewer;
    if (!RagdollActive(body)) {
      b.visible = own || visibility.UnitVisible(body.id);
      b.position = body.position;
      b.shapes = FigureShapes(body);
      return b;
    }
    if (!RagdollCached(body)) LoadRagdollWorld(game);
    const RagdollPose pose = SampleRagdoll(body);
    b.shapes = FigureShapes(body);
    b.position = pose[kRagPelvis];
    for (const glm::vec3& joint : pose) b.position.y = std::min(b.position.y, joint.y);
    b.visible = own;
    const tactics::Scene& scene = game.GetScene();
    for (const RagdollJoint joint : {kRagHead, kRagPelvis, kRagFootL, kRagFootR}) {
      if (b.visible) break;
      b.visible = tactics::IsPointVisibleToTeam(viewer, pose[joint], scene.units, scene.obstacles,
                                                scene.walkSurfaces, scene.ground);
    }
    return b;
  });
}

}  // namespace gfx
