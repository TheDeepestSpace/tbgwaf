// Artifact collection (regular mode): seeded placement, pickup / capacity,
// drop on death, end-of-game score, position-marker visibility rules, and the
// snapshot round trip.

#include <cmath>
#include <cstdio>
#include <map>

#include "game/GameLogic.h"
#include "game/MapGenerator.h"
#include "game/Scene.h"
#include "game/Types.h"

namespace {
int g_failures = 0;
#define CHECK(expr)                                                        \
  do {                                                                     \
    if (!(expr)) {                                                         \
      std::fprintf(stderr, "CHECK FAILED at %s:%d: %s\n", __FILE__, __LINE__, #expr); \
      ++g_failures;                                                        \
    }                                                                      \
  } while (0)

using namespace tactics;

// Generating a city is slow; each seed is built once and shared.
const Scene& UrbanWithBuildings(uint32_t seed) {
  static std::map<uint32_t, Scene> cache;
  auto it = cache.find(seed);
  if (it == cache.end()) it = cache.emplace(seed, GenerateUrbanMap(seed)).first;
  return it->second;
}

bool HasEnterable(const Scene& scene) {
  for (const Building& b : scene.buildings) {
    if (b.enterable && !b.dead) return true;
  }
  return false;
}

Scene FlatScene() {
  Scene scene = BuildDefaultScene();
  return scene;
}

void TestPlacementDeterministic() {
  int checked = 0;
  for (uint32_t seed = 1; seed < 40 && checked < 3; ++seed) {
    const Scene& scene = UrbanWithBuildings(seed);
    if (!HasEnterable(scene)) continue;
    ++checked;
    GameLogic a(scene), b(scene);
    CHECK(a.Artifacts().size() >= 4 && a.Artifacts().size() <= 5);
    CHECK(a.Artifacts().size() == b.Artifacts().size());
    for (size_t i = 0; i < a.Artifacts().size() && i < b.Artifacts().size(); ++i) {
      CHECK(a.Artifacts()[i].position == b.Artifacts()[i].position);
      CHECK(a.Artifacts()[i].building >= 0);
      CHECK(a.Artifacts()[i].carrierId < 0);
    }
    // Reset (same scene, same seed) re-places identically.
    GameLogic c(scene);
    c.Reset(scene);
    CHECK(c.Artifacts().size() == a.Artifacts().size());
    // A different seed moves at least one ball.
    Scene other = scene;
    other.artifacts.seed = seed + 1000;
    GameLogic d(other);
    bool differs = d.Artifacts().size() != a.Artifacts().size();
    for (size_t i = 0; !differs && i < a.Artifacts().size(); ++i) {
      differs = a.Artifacts()[i].position != d.Artifacts()[i].position;
    }
    CHECK(differs);
  }
  CHECK(checked > 0);
}

void TestNoBuildingsNoArtifacts() {
  GameLogic game(FlatScene());
  CHECK(game.Artifacts().empty());
}

void TestPickupCapacityAndScore() {
  GameLogic game(FlatScene());
  const Unit* blue = nullptr;
  for (const Unit& u : game.GetScene().units) {
    if (u.team == Team::Blue) { blue = &u; break; }
  }
  CHECK(blue != nullptr);
  const int id = blue->id;
  const glm::vec3 at = blue->position;
  for (int i = 0; i < 4; ++i) game.AddArtifactForTest(at + glm::vec3(0.1f * i, 0.18f, 0.0f));
  game.Update(0.016f);
  CHECK(game.ArtifactsCarriedBy(id) == constants::kBackpackCapacity);
  CHECK(game.ArtifactsLoose() == 4 - constants::kBackpackCapacity);
  CHECK(game.GetScene().units[0].backpack >= 0);
  CHECK(game.ArtifactScore(Team::Blue) == constants::kBackpackCapacity);
  CHECK(game.ArtifactScore(Team::Red) == 0);
  CHECK(game.FindUnit(id)->grabElapsed >= 0.0f);  // Pickup beat plays.
  // Full backpack: standing there still leaves the 4th on the floor.
  for (int i = 0; i < 20; ++i) game.Update(0.05f);
  CHECK(game.ArtifactsCarriedBy(id) == constants::kBackpackCapacity);

  // Carrier dies: all drop as loose balls, score goes away, they come to rest.
  game.FindUnit(id)->alive = false;
  game.Update(0.016f);
  CHECK(game.ArtifactsCarriedBy(id) == 0);
  CHECK(game.ArtifactsLoose() == 4);
  CHECK(game.ArtifactScore(Team::Blue) == 0);
  for (int i = 0; i < 100; ++i) game.Update(0.05f);
  for (const ArtifactState& a : game.Artifacts()) {
    CHECK(a.carrierId < 0);
    CHECK(glm::length(a.velocity) < 1e-3f);
    CHECK(a.position.y < 1.0f);
  }
}

void TestMarkerRules() {
  int checked = 0;
  for (uint32_t seed = 1; seed < 40 && checked < 1; ++seed) {
    const Scene& scene = UrbanWithBuildings(seed);
    if (!HasEnterable(scene)) continue;
    ++checked;
    GameLogic game(scene);
    CHECK(game.Artifacts()[0].building >= 0);
    CHECK(game.ArtifactMarkerVisible(Team::Blue, 0));
    CHECK(game.ArtifactMarkerVisible(Team::Red, 0));
    CHECK(!game.ArtifactMarkerVisible(Team::Red, game.Artifacts().size()));
    Unit* blue = nullptr;
    for (Unit& u : const_cast<std::vector<Unit>&>(game.GetScene().units)) {
      if (u.team == Team::Blue) { blue = &u; break; }
    }
    CHECK(blue != nullptr);
    // Teleport the figure onto the ball (test only): carried, the marker is
    // hidden for both teams (it would track the carrier through walls).
    blue->position = game.Artifacts()[0].position - glm::vec3(0.0f, constants::kArtifactRestHeight, 0.0f);
    game.Update(0.016f);
    CHECK(game.Artifacts()[0].carrierId == blue->id);
    CHECK(!game.ArtifactMarkerVisible(Team::Blue, 0));
    CHECK(!game.ArtifactMarkerVisible(Team::Red, 0));
    // Dropped (dies) inside a building: the marker is back (unless the team
    // sees the ball, which makes it a ghost); outside (building -1) never.
    blue->alive = false;
    game.Update(0.016f);
    CHECK(game.Artifacts()[0].carrierId < 0);
    for (int i = 0; i < 100; ++i) game.Update(0.05f);
    const int landed = game.Artifacts()[0].building;
    for (Team t : {Team::Blue, Team::Red}) {
      const bool known = game.ArtifactGhost(t, 0, nullptr);
      CHECK(game.ArtifactMarkerVisible(t, 0) == (landed >= 0 && !known));
    }
  }
  CHECK(checked > 0);
}

void TestSeenArtifactStaysAsGhost() {
  GameLogic game(FlatScene());
  Unit* blue = nullptr;
  for (Unit& u : const_cast<std::vector<Unit>&>(game.GetScene().units)) {
    if (u.team == Team::Blue) { blue = &u; break; }
  }
  CHECK(blue != nullptr);
  for (Unit& u : const_cast<std::vector<Unit>&>(game.GetScene().units)) {
    if (u.team == Team::Blue && &u != blue) u.alive = false;  // One pair of eyes.
  }
  // Put the ball 4 m ahead of the figure (facingYaw is measured from +X).
  const glm::vec3 feet = blue->position;
  blue->facingYaw = 0.0f;
  game.AddArtifactForTest(feet + glm::vec3(4.0f, constants::kArtifactRestHeight, 0.0f));
  const bool seen = game.ArtifactVisibleTo(Team::Blue, 0);
  CHECK(seen);
  CHECK(!game.ArtifactGhost(Team::Blue, 0, nullptr));  // Nothing noticed yet.
  game.UpdateSightingMemory(0.0f);
  glm::vec3 ghost(0.0f);
  CHECK(game.ArtifactGhost(Team::Blue, 0, &ghost));
  CHECK(ghost == game.Artifacts()[0].position);
  CHECK(!game.ArtifactGhost(Team::Red, 0, nullptr));
  // Turn away: no longer in FoV, but the ghost stays.
  blue->facingYaw += 3.14159265f;
  game.UpdateSightingMemory(0.0f);
  CHECK(!game.ArtifactVisibleTo(Team::Blue, 0));
  CHECK(game.ArtifactGhost(Team::Blue, 0, nullptr));
  // Picked up: the memory is gone.
  blue->position = game.Artifacts()[0].position - glm::vec3(0.0f, constants::kArtifactRestHeight, 0.0f);
  game.Update(0.016f);
  CHECK(game.Artifacts()[0].carrierId == blue->id);
  game.UpdateSightingMemory(0.0f);
  CHECK(!game.ArtifactGhost(Team::Blue, 0, nullptr));
}

void TestSnapshotRoundTrip() {
  Scene scene;
  for (uint32_t seed = 1; seed < 40; ++seed) {
    scene = UrbanWithBuildings(seed);
    if (HasEnterable(scene)) break;
  }
  GameLogic game(scene);
  CHECK(!game.Artifacts().empty());
  const GameSnapshot snap = game.ExportState();
  GameSnapshot parsed;
  CHECK(DeserializeSnapshot(SerializeSnapshot(snap), &parsed));
  CHECK(parsed.artifacts.size() == snap.artifacts.size());
  CHECK(SerializeSnapshot(parsed) == SerializeSnapshot(snap));
}
}  // namespace

int main() {
  TestPlacementDeterministic();
  TestNoBuildingsNoArtifacts();
  TestPickupCapacityAndScore();
  TestMarkerRules();
  TestSeenArtifactStaysAsGhost();
  TestSnapshotRoundTrip();
  if (g_failures) {
    std::fprintf(stderr, "%d failure(s)\n", g_failures);
    return 1;
  }
  std::puts("artifact tests passed");
  return 0;
}
