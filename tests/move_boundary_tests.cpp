// Property: the move boundary is exactly what a click can reach. Points
// just inside it (ReachField::Admits: frontier nodes on its edge and points
// between them and the nodes just past it) plan on the client, survive the
// wire and the server's re-plan (ActionApply's 5 cm leg-end check), and are
// accepted by the server session; standable points just outside are
// refused by the client's planner. Checked with and without timed
// traversals (window vault, roof jump), for the first leg and for a chained
// full-turn leg that sets off where the first one ends.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "game/GameLogic.h"
#include "net/ActionApply.h"
#include "net/Json.h"
#include "net/Protocol.h"
#include "server/GameSession.h"
#include "test_util.h"

namespace {
using namespace tactics;

Scene Arena(glm::vec3 start) {
  Scene scene;
  scene.mapHalfExtent = 40.0f;
  scene.units.resize(2);
  scene.units[0].id = 0;
  scene.units[0].position = start;
  scene.units[1].id = 1;
  scene.units[1].team = Team::Red;
  scene.units[1].position = {-35, 0, 35};
  return scene;
}

void Slab(Scene& scene, float x0, float x1, float y, float halfZ) {
  WalkSurface surface;
  surface.vertices = {{x0, y, -halfZ}, {x1, y, -halfZ}, {x1, y, halfZ}, {x0, y, halfZ}};
  scene.walkSurfaces.push_back(surface);
  scene.obstacles.push_back(Obstacle{AABB{{x0, 0, -halfZ}, {x1, y, halfZ}}});
}

struct Case {
  const char* name;
  Scene scene;
  // Only samples on a layer the figure can stand on are probed outside.
  std::function<bool(glm::vec3)> standable;
  float y;  // Layer height of the probes.
  bool traversal;
};

std::vector<Case> Cases() {
  std::vector<Case> cases;
  {
    // Open ground, no traversal.
    Case c{"open ground", Arena({0, 0, 0}), nullptr, 0.0f, false};
    c.standable = [](glm::vec3 p) { return std::abs(p.x) < 38 && std::abs(p.z) < 38; };
    cases.push_back(std::move(c));
  }
  {
    // A wall with one window: everything past it is through the vault.
    Case c{"window", Arena({-4, 0, 0}), nullptr, 0.0f, true};
    auto& o = c.scene.obstacles;
    o.push_back(Obstacle{AABB{{-0.15f, 0, -0.6f}, {0.15f, 0.75f, 0.6f}}});
    o.back().leanable = true;
    o.push_back(Obstacle{AABB{{-0.15f, 1.95f, -0.6f}, {0.15f, 3, 0.6f}}});
    o.push_back(Obstacle{AABB{{-0.15f, 0, -40}, {0.15f, 3, -0.6f}}});
    o.push_back(Obstacle{AABB{{-0.15f, 0, 0.6f}, {0.15f, 3, 40}}});
    c.standable = [](glm::vec3 p) {
      return std::abs(p.x) > 0.6f && std::abs(p.x) < 38 && std::abs(p.z) < 38;
    };
    cases.push_back(std::move(c));
  }
  {
    // Two wide roofs across a jumpable gap; the start roof's edge is 12 m
    // away, so the far roof is reached with ~4 m of walk left.
    Case c{"roof jump", Arena({-12.52f, 6, 0}), nullptr, 6.0f, true};
    Slab(c.scene, -30, 0, 6, 12);
    Slab(c.scene, 1.5f, 30, 6, 12);
    c.standable = [](glm::vec3 p) {
      return std::abs(p.z) < 11.9f &&
             ((p.x > -29.5f && p.x < -0.5f) || (p.x > 2.0f && p.x < 29.5f));
    };
    cases.push_back(std::move(c));
  }
  return cases;
}

struct Tally {
  int inside = 0, outside = 0, refused = 0, admitted = 0;
  int traversed = 0;  // Accepted inside samples whose leg takes a crossing.
};

net::Action MoveAction(const std::vector<glm::vec3>& waypoints) {
  net::Action action;
  action.kind = net::ActionKind::Move;
  action.unit = 0;
  action.waypoints = waypoints;
  // Through the wire, as RemoteClient sends a plan to the server.
  net::Action parsed;
  std::string error;
  net::Json json;
  if (!net::Json::Parse(net::EncodeAction(action).Dump(/*exact=*/true), &json) ||
      !net::ParseAction(json, &parsed, &error)) {
    return action;
  }
  return parsed;
}

// Plans `prefix` then `goal` on the client the way the action layer does
// (each click must end its leg within 5 cm), then sends the resulting plan
// through the wire to the server, which re-plans and re-checks it.
bool RoundTrip(GameLogic& client, server::GameSession& server,
               const std::vector<glm::vec3>& prefix, glm::vec3 goal, bool* clientPlanned,
               std::string* reason) {
  std::vector<glm::vec3> waypoints = prefix;
  waypoints.push_back(goal);
  *clientPlanned = net::ApplyPlanAction(client, Team::Blue, MoveAction(waypoints), reason);
  if (!*clientPlanned) return false;
  const net::Action sent = net::PlanToAction(*client.FindUnit(0));
  const auto result = server.Apply(Team::Blue, MoveAction(sent.waypoints));
  *reason = result.error;
  return result.ok;
}

// Probes the boundary of the frontier `game` shows for the next leg after
// `prefix`: every node on either side of its edge, and points between such
// nodes (a quarter, half and three quarters of the way), so a click between
// grid nodes is held to the drawn line too. Returns the farthest accepted
// inside sample (where the chained leg sets off).
glm::vec3 Probe(const Case& c, const std::vector<glm::vec3>& prefix, Tally* tally) {
  GameLogic game(c.scene);
  game.ClickUnit(0, Team::Blue);
  game.ChooseMove();
  for (const glm::vec3& p : prefix) game.ClickGround(p, Team::Blue);
  const ReachField* f = game.MoveFrontier();
  CHECK(f != nullptr && f->nx > 0);
  glm::vec3 farthest = game.MoveChainEnd();
  if (!f || f->nx == 0) return farthest;
  const glm::vec3 origin = game.MoveChainEnd();
  GameLogic client(c.scene);
  server::GameSession server(c.scene);
  const auto reached = [&](int ix, int iz) {
    return ix >= 0 && iz >= 0 && ix < f->nx && iz < f->nz && f->Reached(ix, iz) &&
           std::abs(f->Node(ix, iz).y - c.y) < 0.5f;
  };
  const auto node = [&](float ix, float iz) {
    return glm::vec3(f->minX + ix * f->step, c.y, f->minZ + iz * f->step);
  };
  float far = -1e9f;
  const auto probe = [&](glm::vec3 p) {
    if (!c.standable(p)) return;
    const bool in = f->Admits(p, 0.5f);
    bool planned = false;
    std::string reason;
    const bool accepted = RoundTrip(client, server, prefix, p, &planned, &reason);
    if (in) {
      ++tally->inside;
      if (!accepted) {
        ++tally->refused;
        std::printf("  [%s, leg %zu] inside (%.4f, %.2f, %.4f) refused: %s\n", c.name,
                    prefix.size() + 1, p.x, p.y, p.z, planned ? reason.c_str() : "client");
        return;
      }
      const Unit& planned = *client.FindUnit(0);
      const auto& rides =
          prefix.empty() ? planned.plan.moveRides : planned.plan.queuedLegRides.back();
      for (const PathRide& ride : rides) tally->traversed += ride.traversal.Active();
      const float d = c.traversal ? p.x : glm::distance(glm::vec2(p.x, p.z),
                                                        glm::vec2(origin.x, origin.z));
      if (d > far) {
        far = d;
        farthest = p;
      }
    } else {
      ++tally->outside;
      if (planned) {
        ++tally->admitted;
        std::printf("  [%s, leg %zu] outside (%.4f, %.2f, %.4f) admitted\n", c.name,
                    prefix.size() + 1, p.x, p.y, p.z);
      }
    }
  };
  int ring = 0;
  for (int iz = 0; iz < f->nz; ++iz) {
    for (int ix = 0; ix < f->nx; ++ix) {
      if (!reached(ix, iz)) continue;
      for (const auto& d : {std::pair{1, 0}, std::pair{-1, 0}, std::pair{0, 1}, std::pair{0, -1}}) {
        const int jx = ix + d.first, jz = iz + d.second;
        if (reached(jx, jz)) continue;
        // Thin the ring to keep the test quick.
        if (ring++ % 8) continue;
        probe(node(static_cast<float>(ix), static_cast<float>(iz)));
        probe(node(static_cast<float>(jx), static_cast<float>(jz)));
        for (const float t : {0.25f, 0.5f, 0.75f}) {
          probe(node(ix + t * d.first, iz + t * d.second));
        }
      }
    }
  }
  return farthest;
}

void TestBoundaryMatchesPlanner() {
  for (const Case& c : Cases()) {
    Tally first, chained;
    const glm::vec3 end = Probe(c, {}, &first);
    Probe(c, {end}, &chained);
    std::printf("%s: leg 1 %d/%d inside refused, %d/%d outside admitted; "
                "chained leg from (%.2f, %.2f) %d/%d inside refused, %d/%d outside admitted; "
                "%d + %d accepted legs cross\n",
                c.name, first.refused, first.inside, first.admitted, first.outside, end.x, end.z,
                chained.refused, chained.inside, chained.admitted, chained.outside, first.traversed,
                chained.traversed);
    CHECK(first.inside > 30 && first.outside > 30);
    CHECK(chained.inside > 30 && chained.outside > 30);
    CHECK(!c.traversal || (first.traversed > 0 && chained.traversed > 0));
    CHECK(first.refused == 0 && first.admitted == 0);
    CHECK(chained.refused == 0 && chained.admitted == 0);
  }
}

}  // namespace

int main() {
  TestBoundaryMatchesPlanner();
  return g_failures ? 1 : 0;
}
