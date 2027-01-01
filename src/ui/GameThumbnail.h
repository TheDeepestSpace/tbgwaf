#pragma once

// Offscreen thumbnails shared by the app and the filming/golden drivers:
// 320x180 textures rendered through the same SceneRenderer pass as gameplay
// (Builder cards, My games cards).

#include <GLES3/gl3.h>
#include <glm/glm.hpp>

#include <algorithm>
#include <cstdio>
#include <string>
#include <utility>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "gfx/Camera.h"
#include "gfx/SceneRenderer.h"
#include "net/GamesClient.h"
#include "net/Protocol.h"

namespace tactics::ui {

using tactics::GameLogic;
using tactics::Team;
using tactics::TeamVisibility;

inline constexpr int kThumbnailWidth = 320;
inline constexpr int kThumbnailHeight = 180;

// Renders into `*texture` (created on first use at thumbnail size) through
// `draw(fbo)`; shared by the Builder cards and the My games cards.
template <typename Draw>
inline void RenderIntoThumbnail(GLuint* texture, Draw draw) {
  if (*texture == 0) {
    glGenTextures(1, texture);
    glBindTexture(GL_TEXTURE_2D, *texture);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, kThumbnailWidth, kThumbnailHeight, 0, GL_RGBA,
                 GL_UNSIGNED_BYTE, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glBindTexture(GL_TEXTURE_2D, 0);
  }
  GLuint fbo = 0, depthStencil = 0;
  // The scene pass uses depth and stencil.
  glGenRenderbuffers(1, &depthStencil);
  glBindRenderbuffer(GL_RENDERBUFFER, depthStencil);
  glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH24_STENCIL8, kThumbnailWidth, kThumbnailHeight);
  glBindRenderbuffer(GL_RENDERBUFFER, 0);
  glGenFramebuffers(1, &fbo);
  glBindFramebuffer(GL_FRAMEBUFFER, fbo);
  glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, *texture, 0);
  glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_STENCIL_ATTACHMENT, GL_RENDERBUFFER,
                            depthStencil);
  const bool complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
  if (complete) {
    draw(fbo);
  } else {
    std::fprintf(stderr, "thumbnail framebuffer incomplete\n");
  }
  glDeleteFramebuffers(1, &fbo);
  glDeleteRenderbuffers(1, &depthStencil);
  glBindFramebuffer(GL_FRAMEBUFFER, 0);
}

// My games card: the stored match's map at its last committed state, as its
// player saw it (a finished game: everyone). Unit poses and the world log come
// from the server's games list (`entry.units` / `entry.world`).
inline void RenderGameThumbnail(gfx::SceneRenderer& renderer, const tactics::net::GamesClient::Entry& entry,
                         GLuint* texture, gfx::RenderDebugOptions options) {
  tactics::Scene scene = tactics::GenerateMapByKind(entry.seed, entry.map);
  // The city past the round map's edge (#397/#398), as in the match itself;
  // without it the ground stops at the square around the circle.
  scene.distantCity = tactics::BuildDistantCityByKind(entry.seed, entry.map, scene.mapHalfExtent);
  tactics::ApplySpawnHints(&scene);
  scene.flag.enabled = entry.ctf;
  GameLogic preview(std::move(scene));
  for (const tactics::net::Json& change : entry.world.AsArray()) {
    tactics::WorldChange decoded;
    if (!tactics::net::DecodeWorldChange(change, &decoded) || !preview.AcceptWorldChange(decoded)) break;
  }
  const Team viewer = entry.team == "red" ? Team::Red : Team::Blue;
  tactics::GameSnapshot snap = preview.ExportState();
  for (auto& u : snap.units) {
    const tactics::net::Json* found = nullptr;
    for (const tactics::net::Json& e : entry.units.AsArray()) {
      if (static_cast<int>(e["id"].AsNumber(-1)) == u.id) found = &e;
    }
    if (!found) {
      // Fogged enemy of an active game: not shown. (No state yet: starting positions.)
      if (!entry.units.AsArray().empty() && !entry.finished && preview.FindUnit(u.id)->team != viewer) {
        u.alive = false;
        u.position = glm::vec3(1.0e4f, -1.0e4f, 1.0e4f);
      }
      continue;
    }
    glm::vec3 pos;
    if (tactics::net::DecodeVec3((*found)["pos"], &pos)) u.position = pos;
    u.facingYaw = static_cast<float>((*found)["yaw"].AsNumber(u.facingYaw));
    u.alive = (*found)["alive"].AsBool(true);
    u.moving = false;
    u.walkBlend = 0.0f;
    u.shootElapsed = -1.0f;
    if (!u.alive) {
      u.knockdownElapsed = tactics::constants::FallWindow(preview.GetScene().ground);
      u.knockdownDrop = std::max(
          0.0f, u.position.y - preview.GetScene().ground.HeightAt(u.position.x, u.position.z));
    }
  }
  preview.ImportState(snap);
  preview.UpdateSightingMemory(0.0f);
  RenderIntoThumbnail(texture, [&](GLuint fbo) {
    gfx::OrbitCamera camera;
    camera.target = glm::vec3(0.0f);
    camera.FitToExtent(preview.GetScene().mapHalfExtent);
    camera.Update(1.0e3f);
    gfx::PaneOverlays overlays = gfx::BuildPaneOverlays(preview, viewer, std::nullopt);
    overlays.spectatorFov = true;
    renderer.RenderPane(preview, viewer, /*fogActive=*/false, TeamVisibility{}, camera, 0, 0,
                        kThumbnailWidth, kThumbnailHeight, overlays, fbo, options);
  });
}

}  // namespace tactics::ui
