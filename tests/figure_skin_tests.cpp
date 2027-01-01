#include <algorithm>
#include <cmath>
#include <map>
#include <utility>
#include <vector>

#include "gfx/FigureSkin.h"
#include "test_util.h"

namespace {
using namespace gfx;
using tactics::Unit;
using tactics::WeaponType;

void CheckJoints(const RagdollPose& actual, const RagdollPose& expected) {
  for (int i = 0; i < kRagJointCount; ++i) CHECK(glm::distance(actual[i], expected[i]) < 1e-4f);
}

void TestReferencePoses() {
  // Original Verlet standing reference, in RagdollJoint order.
  const RagdollPose standing{{
      {0, 1.375f, 0}, {0, 1, 0}, {0, 0.42f, 0},
      {0, 0.93f, -0.30f}, {0, 0.93f, 0.30f},
      {0, 0.67f, -0.33f}, {0, 0.67f, 0.33f},
      {0, 0.44f, -0.33f}, {0, 0.44f, 0.33f},
      {0, 0.42f, -0.16f}, {0, 0.42f, 0.16f},
      {0, 0.20f, -0.16f}, {0, 0.20f, 0.16f},
      {0, 0, -0.16f}, {0, 0, 0.16f},
  }};
  CheckJoints(JointPositions(FigureBindPose().World()), standing);

  // Sampled from the previous AnimatedPose at this stride, including IK.
  Unit unit;
  unit.id = 0;
  unit.walkPhase = 1.7f;
  unit.walkBlend = 1;
  unit.weapon = WeaponType::AssaultRifle;
  const RagdollPose running{{
      {0, 1.410133f, 0}, {0, 1.025133f, 0}, {0, 0.455133f, 0},
      {0, 0.965133f, -0.297600f}, {0, 0.965133f, 0.297600f},
      {0.191940f, 0.795136f, -0.254470f}, {0.114111f, 0.763926f, 0.178880f},
      {0.386414f, 0.695487f, -0.182707f}, {0.246810f, 0.760558f, -0.008949f},
      {0, 0.455133f, -0.16f}, {0, 0.455133f, 0.16f},
      {0.052138f, 0.241400f, -0.16f}, {0.051548f, 0.241257f, 0.16f},
      {0.038668f, 0.021813f, -0.16f}, {-0.077056f, 0.062761f, 0.16f},
  }};
  CheckJoints(JointPositions(BuildFigurePose(unit).World()), running);
}

void TestSkin() {
  const auto& skin = GetFigureSkin();
  CHECK(&skin == &GetFigureSkin());
  CHECK(!skin.vertices.empty());
  const auto palette = SkinMatrices(FigureBindPose().World());
  for (const auto& v : skin.vertices) {
    CHECK(v.bones.size() <= 4);
    for (size_t i = 0; i < v.bones.size(); ++i) {
      CHECK(v.bones[i] < BoneCount);
      CHECK(v.weights[i] >= 0);
    }
    CHECK(std::abs(v.weights.x + v.weights.y - 1.0f) < 1e-6f);
    CHECK(std::abs(glm::length(v.normal) - 1.0f) < 1e-5f);
    CHECK(glm::distance(SkinPosition(v, palette), v.position) < 1e-5f);
  }

  // A closed, consistently wound surface with a single connected component.
  std::map<std::pair<int, int>, int> edges;
  std::vector<std::vector<int>> neighbors(skin.vertices.size());
  CHECK(skin.triangles.size() % 3 == 0);
  for (size_t i = 0; i < skin.triangles.size(); i += 3) {
    for (int j = 0; j < 3; ++j) {
      const int a = skin.triangles[i + j], b = skin.triangles[i + (j + 1) % 3];
      CHECK(a != b);
      CHECK(++edges[std::make_pair(a, b)] == 1);
      neighbors.at(a).push_back(b);
    }
  }
  for (auto [edge, count] : edges) CHECK(edges.count({edge.second, edge.first}) == 1);
  for (auto index : skin.wire) CHECK(index < skin.vertices.size());
  std::vector<int> stack{0};
  std::vector<bool> seen(skin.vertices.size());
  while (!stack.empty()) {
    const int index = stack.back();
    stack.pop_back();
    if (seen[index]) continue;
    seen[index] = true;
    for (int next : neighbors[index]) stack.push_back(next);
  }
  CHECK(std::all_of(seen.begin(), seen.end(), [](bool visited) { return visited; }));
}

void TestHandoff() {
  for (auto weapon : {WeaponType::DesertEagle, WeaponType::AssaultRifle, WeaponType::SniperRifle}) {
    for (int state = 0; state < 10; ++state) {
      Unit unit;
      unit.id = state;
      unit.weapon = weapon;
      unit.position = {12, 3, -6};
      unit.facingYaw = 0.7f;
      unit.carryingFlag = true;
      if (state == 1) {
        unit.walkBlend = 1;
        unit.walkPhase = 1.7f;
      } else if (state == 2) {
        unit.shootElapsed = 0.15f;
      } else if (state >= 3 && state <= 5) {
        unit.coverKind = state - 2;
        unit.coverBlend = 1;
        unit.coverYaw = 1.9f;
      } else if (state == 6) {
        unit.throwElapsed = 0.28f;
      } else if (state == 7) {
        unit.peekElapsed = tactics::constants::kPeekOutSeconds;
        unit.peekLean = 0.5f;
      } else if (state == 8) {
        unit.grabElapsed = 0.16f;
      } else if (state == 9) {
        unit.rideLength = 8.0f;
        unit.rideTravel = 3.0f;
      }
      const Figure live = BuildFigure(unit);
      const RagdollPose animated = AnimatedPose(unit);
      CheckJoints(JointPositions(live.world), animated);
      unit.alive = false;
      unit.knockdownRideTravel = unit.rideTravel;
      unit.rideTravel = -1;
      unit.knockdownAxis = {0, 0, -1};
      unit.knockdownElapsed = 0;
      CheckJoints(SampleRagdollStep(unit, 0), animated);
      const Figure down = BuildFigure(unit);
      const auto before = SkinMatrices(live.world), after = SkinMatrices(down.world);
      for (const auto& v : GetFigureSkin().vertices) {
        CHECK(glm::distance(SkinPosition(v, before), SkinPosition(v, after)) < 1e-4f);
      }
      for (Bone b : {Weapon, Back}) {
        for (int c = 0; c < 4; ++c) CHECK(glm::distance(live.world[b][c], down.world[b][c]) < 1e-4f);
      }
    }
  }
}
}  // namespace

int main() {
  TestReferencePoses();
  TestSkin();
  TestHandoff();
  return g_failures ? 1 : 0;
}
