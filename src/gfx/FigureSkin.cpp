#include "gfx/FigureSkin.h"

#include <algorithm>
#include <cmath>

#include <glm/gtc/constants.hpp>

#include "gfx/FigureDimensions.h"

namespace gfx {
namespace {
using namespace figure;

using Ring = std::vector<uint16_t>;

// Loft the original ellipsoid profiles. Branches share their opening's
// vertices with the trunk, including the two edges between the thighs.
struct Loft {
  FigureSkin mesh;
  const BoneMatrices bind = FigureBindPose().World();

  uint16_t Point(glm::vec3 p, Bone a, Bone b, float blend) {
    mesh.vertices.push_back({p, glm::vec3(0), {uint8_t(a), uint8_t(b)},
                             {1.0f - blend, blend}, FigureRegion::Team});
    return static_cast<uint16_t>(mesh.vertices.size() - 1);
  }

  Ring Oval(int count, glm::vec3 center, float rx, float rz, Bone a, Bone b,
            float blend, float phase = 0.0f) {
    Ring ring;
    for (int i = 0; i < count; ++i) {
      const float angle = phase + i * glm::two_pi<float>() / count;
      const glm::vec3 radial(rx * std::cos(angle), 0, rz * std::sin(angle));
      ring.push_back(Point(center + radial, a, b, blend));
    }
    return ring;
  }

  void Triangle(uint16_t a, uint16_t b, uint16_t c) {
    mesh.triangles.insert(mesh.triangles.end(), {a, b, c});
    auto& v = mesh.vertices;
    const glm::vec3 normal = glm::cross(v[b].position - v[a].position,
                                        v[c].position - v[a].position);
    for (auto i : {a, b, c}) v[i].normal += normal;
  }

  void Join(const Ring& lo, const Ring& hi, bool parallel, bool shoulders = false) {
    for (size_t i = 0; i < lo.size(); ++i) {
      // Four quads on each side become the arm sockets.
      if (shoulders && i % 10 >= 3 && i % 10 < 7) continue;
      const size_t j = (i + 1) % lo.size();
      Triangle(lo[i], hi[i], lo[j]);
      Triangle(lo[j], hi[i], hi[j]);
      if (parallel) mesh.wire.insert(mesh.wire.end(), {lo[i], lo[j]});
      if (i % 3 == 0) mesh.wire.insert(mesh.wire.end(), {lo[i], hi[i]});
    }
  }

  void Cap(const Ring& ring, uint16_t pole, bool top) {
    for (size_t i = 0; i < ring.size(); ++i) {
      const auto a = ring[i], b = ring[(i + 1) % ring.size()];
      if (top) Triangle(a, pole, b);
      else Triangle(a, b, pole);
      if (i % 3 == 0) mesh.wire.insert(mesh.wire.end(), {a, pole});
    }
  }

  void Limb(Ring socket, float phase, Bone upper, Bone lower, Bone tip, Bone bend,
            float radius, float ball, float endRadius) {
    const glm::vec3 root(bind[upper][3]), joint(bind[lower][3]), end(bind[tip][3]);
    const int count = static_cast<int>(socket.size());
    int row = 0;
    auto add = [&](glm::vec3 center, float r, Bone a, Bone b, float blend) {
      Ring ring = Oval(count, center, r, r, a, b, blend, phase);
      Join(ring, socket, ++row % 3 == 0);
      socket = std::move(ring);
    };
    // Segment radius at fraction t down the old 0.56-length ellipsoid.
    auto profile = [](float t) {
      const float y = (t - 0.5f) / 0.56f;
      return std::sqrt(1.0f - y * y);
    };
    const Bone parent = upper == UpperArmR ? ClavicleR : upper == UpperArmL ? ClavicleL : Pelvis;
    if (parent != Pelvis) {
      // A short collar rolls the side opening into the hanging arm.
      const float side = upper == UpperArmR ? 1.0f : -1.0f;
      Ring collar;
      for (int i = 0; i < count; ++i) {
        const float angle = phase + i * glm::two_pi<float>() / count;
        const glm::vec3 p(0.067f * std::cos(angle), 0.885f + side * 0.056f * std::sin(angle),
                          side * 0.267f);
        collar.push_back(Point(p, parent, upper, 0.25f));
      }
      Join(collar, socket, false);
      socket = std::move(collar);
    }
    for (float t : {0.07f, 0.18f, 0.29f, 0.38f, 0.50f, 0.65f, 0.78f, 0.90f, 1.0f}) {
      const glm::vec3 p = glm::mix(root, joint, t);
      const float d = joint.y - p.y;
      const float r = std::max(radius * profile(t), std::sqrt(std::max(0.0f, ball * ball - d * d)));
      if (t < 0.38f) add(p, r, parent, upper, glm::smoothstep(-0.15f, 0.14f, t));
      else add(p, r, upper, bend, glm::smoothstep(0.55f, 1.0f, t));
    }
    for (float t : {0.12f, 0.24f, 0.36f, 0.5f, 0.64f, 0.77f, 0.88f, 0.97f, 1.03f}) {
      const glm::vec3 p = glm::mix(joint, end, t);
      const float d = joint.y - p.y;
      const float r = std::max(endRadius * profile(t), std::sqrt(std::max(0.0f, ball * ball - d * d)));
      if (t < 0.5f) add(p, r, bend, lower, glm::smoothstep(0.0f, 0.45f, t));
      else add(p, r, lower, tip, glm::smoothstep(0.5f, 1.0f, t));
    }
    Cap(socket, Point(glm::mix(joint, end, 1.06f), tip, tip, 0), false);
  }

  FigureSkin Build() {
    const float mid = kHipHeight + kTorsoHeight * 0.5f;
    auto torso = [&](float y, Bone a, Bone b, float blend) {
      const float h = (y - mid) / (0.56f * kTorsoHeight);
      const float r = 0.5f * std::sqrt(1.0f - h * h);
      return Oval(20, {0, y, 0}, kTorsoDepth * r, kTorsoWidth * r, a, b, blend);
    };
    const Ring waist = torso(0.44f, Pelvis, Spine, 0.08f);
    Ring last = waist;
    for (float y : {0.51f, 0.57f, 0.64f, mid, 0.79f, 0.84f}) {
      Ring next = torso(y, Pelvis, Spine, glm::smoothstep(kHipHeight, mid, y));
      Join(last, next, y == 0.57f || y == 0.79f);
      last = std::move(next);
    }
    const Ring shoulder = torso(0.935f, Chest, Neck, 0.15f);
    Join(last, shoulder, false, true);
    const auto crotch = Point({0, kHipHeight - 0.025f, 0}, Pelvis, Pelvis, 0);
    for (bool right : {false, true}) {
      Ring arm, leg;
      const int start = right ? 0 : 10;
      for (int i = 3; i <= 7; ++i) arm.push_back(shoulder[start + i]);
      for (int i = 7; i >= 3; --i) arm.push_back(last[start + i]);
      for (int i = 0; i <= 10; ++i) leg.push_back(waist[(start + i) % 20]);
      leg.push_back(crotch);
      const float angle = right ? 0.0f : glm::pi<float>();
      Limb(arm, angle + glm::radians(18.0f), right ? UpperArmR : UpperArmL,
           right ? ForearmR : ForearmL, right ? HandR : HandL, right ? ElbowR : ElbowL,
           kArmRadius, kArmRadius, kArmRadius * 0.92f);
      Limb(leg, angle - glm::radians(60.0f), right ? ThighR : ThighL,
           right ? ShinR : ShinL, right ? FootR : FootL, right ? KneeR : KneeL,
           kLegRadius, kLegRadius * 0.96f, kLegRadius * 0.94f);
    }

    last = torso(0.995f, Chest, Neck, 0.8f);
    Join(shoulder, last, true);
    // Keep the sphere's 20 x 14 tessellation, opening its bottom onto the neck.
    for (int i = 1; i < 14; ++i) {
      const float angle = glm::pi<float>() * i / 14;
      const float r = kHeadRadius * std::sin(angle);
      const float y = kHeadCenterHeight - kHeadRadius * std::cos(angle);
      Ring next = Oval(20, {0, y, 0}, r, r, Neck, Head, i == 1 ? 0.65f : 1.0f);
      Join(last, next, i % 3 == 0);
      last = std::move(next);
    }
    Cap(last, Point({0, kHeadCenterHeight + kHeadRadius, 0}, Head, Head, 0), true);
    for (auto& v : mesh.vertices) v.normal = glm::normalize(v.normal);
    return std::move(mesh);
  }
};

}  // namespace

const FigureSkin& GetFigureSkin() {
  static const FigureSkin skin = Loft().Build();
  return skin;
}

BoneMatrices SkinMatrices(const BoneMatrices& world) {
  static const BoneMatrices inverseBind = [] {
    BoneMatrices inverse = FigureBindPose().World();
    for (auto& m : inverse) m = glm::inverse(m);
    return inverse;
  }();
  BoneMatrices skin;
  for (int i = 0; i < BoneCount; ++i) skin[i] = world[i] * inverseBind[i];
  return skin;
}

glm::vec3 SkinPosition(const SkinVertex& vertex, const BoneMatrices& skin) {
  const glm::vec4 p(vertex.position, 1);
  return glm::vec3(skin[vertex.bones[0]] * p) * vertex.weights.x +
         glm::vec3(skin[vertex.bones[1]] * p) * vertex.weights.y;
}

tactics::AABB FigureBounds(const tactics::Unit& unit) {
  const BoneMatrices palette = SkinMatrices(BuildFigurePose(unit).World());
  tactics::AABB bounds{glm::vec3(1e9f), glm::vec3(-1e9f)};
  for (const SkinVertex& vertex : GetFigureSkin().vertices) {
    const glm::vec3 p = SkinPosition(vertex, palette);
    bounds.min = glm::min(bounds.min, p);
    bounds.max = glm::max(bounds.max, p);
  }
  return bounds;
}

}  // namespace gfx
