// Headless tests for the wire protocol layer: JSON, action parsing, and the
// shared plan-application path (the same validation the server runs).

#include <cmath>
#include <string>

#include "game/GameLogic.h"
#include "game/Scene.h"
#include "net/GamesClient.h"
#include "ui/ThumbnailCache.h"
#include "game/MapGenerator.h"
#include "net/ActionApply.h"
#include "net/DebugBundle.h"
#include "net/Json.h"
#include "net/Protocol.h"
#include "net/RemoteClient.h"
#include "net/SquadCodec.h"
#include "test_util.h"

using namespace tactics;
using tactics::net::Action;
using tactics::net::ActionKind;
using tactics::net::Json;

namespace {

void TestJsonRoundTrip() {
  Json j;
  j.Set("a", 1).Set("s", "he\"llo\n").Set("b", true).Set("n", Json());
  Json arr{Json::Array{}};
  arr.Push(1.5).Push("x");
  j.Set("arr", arr);
  Json back;
  CHECK(Json::Parse(j.Dump(), &back));
  CHECK(back["a"].AsNumber() == 1);
  CHECK(back["s"].AsString() == "he\"llo\n");
  CHECK(back["b"].AsBool());
  CHECK(back["arr"].AsArray().size() == 2);
  CHECK(back["arr"].AsArray()[0].AsNumber() == 1.5);
  CHECK(!back["missing"].IsString());
}

void TestJsonRejectsMalformed() {
  Json out;
  for (const char* bad : {"", "{", "{\"a\":}", "[1,2", "{\"a\" 1}", "nul", "1 2", "\"abc",
                          "{\"a\":1,}", "[1,]", "NaN"}) {
    CHECK(!Json::Parse(bad, &out));
  }
  std::string deep(200, '[');
  deep += std::string(200, ']');
  CHECK(!Json::Parse(deep, &out));  // Depth bomb.
  CHECK(Json::Parse(" { \"a\" : [ 1 , 2 ] } ", &out));
  CHECK(Json::Parse("\"\\u00e9\"", &out) && out.AsString() == "\xC3\xA9");
}

Action Parse(const char* text, bool* ok, std::string* err = nullptr) {
  Json j;
  Action a;
  std::string e;
  *ok = Json::Parse(text, &j) && net::ParseAction(j, &a, &e);
  if (err) *err = e;
  return a;
}

void TestParseAction() {
  bool ok = false;
  Action a = Parse(R"({"t":"move","unit":2,"seq":7,"waypoints":[[1,0,2],[3,0,4]],"facing":1.5})", &ok);
  CHECK(ok && a.kind == ActionKind::Move && a.unit == 2 && a.seq == 7 && a.waypoints.size() == 2);
  CHECK(a.facing && std::fabs(*a.facing - 1.5f) < 1e-6f);
  a = Parse(R"({"t":"shoot","unit":0,"target":4})", &ok);
  CHECK(ok && a.target == 4);
  a = Parse(R"({"t":"commit"})", &ok);
  CHECK(ok && a.kind == ActionKind::Commit);
  a = Parse(R"({"t":"reaction","table":["none","shoot","stop","shoot_continue"]})", &ok);
  CHECK(ok && a.kind == ActionKind::Reaction && a.playbook.At(false, true) == ReactionAction::Shoot &&
        a.playbook.At(true, true) == ReactionAction::ShootContinue &&
        a.playbook.At(true, false) == ReactionAction::Stop);

  // Structural validation.
  for (const char* bad : {
           R"({"t":"move","unit":2})",                                  // no waypoints
           R"({"t":"move","unit":2,"waypoints":[]})",                   // empty
           R"({"t":"move","unit":2,"waypoints":[[1,2]]})",              // bad vec
           R"({"t":"move","unit":2,"waypoints":[[1,2,"x"]]})",          // bad coordinate
           R"({"t":"move","unit":2,"waypoints":[[1e9,0,0]]})",          // out of range
           R"({"t":"move","unit":2,"waypoints":[[1,0,2]],"facing":1e300})",  // inf as float (#554)
           R"({"t":"move","unit":2,"waypoints":[[1,0,2]],"facing":-1e300})",
           R"({"t":"move","unit":2,"waypoints":[[1,0,2]],"pitch":1e300})",
           R"({"t":"move","unit":2,"waypoints":[[1,0,2]],"facing":"0"})",
           R"({"t":"pass","unit":1,"then":[{"t":"move","unit":1,"waypoints":[[1,0,2]],"facing":1e300}]})",
           R"({"t":"shoot","unit":0})",                                 // no target
           R"({"t":"shoot","unit":-1,"target":1})",                     // negative id
           R"({"t":"shoot","unit":1.5,"target":1})",                    // fractional id
           R"({"t":"pass"})",                                           // no unit
           R"({"t":"teleport","unit":1})",                              // unknown
           R"({"t":"reaction","table":["nuke","none","none","none"]})",
           R"({"t":"reaction","table":["none"]})",
           R"({"unit":1})",
           R"([1,2])"}) {
    Parse(bad, &ok);
    CHECK(!ok);
  }
  std::string many = R"({"t":"move","unit":1,"waypoints":[)";
  for (int i = 0; i < 40; ++i) many += (i ? ",[0,0,0]" : "[0,0,0]");
  many += "]}";
  Parse(many.c_str(), &ok);
  CHECK(!ok);  // Too many waypoints.
}

void TestActionEncodeParseRoundTrip() {
  Action a;
  a.kind = ActionKind::Move;
  a.unit = 3;
  a.seq = 9;
  a.waypoints = {glm::vec3(1, 0, 2), glm::vec3(4.25f, 1.2f, -7)};
  a.facing = 0.75f;
  Json j;
  CHECK(Json::Parse(net::EncodeAction(a).Dump(), &j));
  Action b;
  std::string err;
  CHECK(net::ParseAction(j, &b, &err));
  CHECK(b.kind == a.kind && b.unit == 3 && b.seq == 9 && b.waypoints.size() == 2);
  CHECK(glm::distance(b.waypoints[1], a.waypoints[1]) < 1e-4f);
}

Action Make(ActionKind kind, int unit, int target = -1) {
  Action a;
  a.kind = kind;
  a.unit = unit;
  a.target = target;
  return a;
}

void TestThrowAction() {
  bool ok = false;
  Action a = Parse(R"({"t":"throw","unit":1,"aim":[3,0,4]})", &ok);
  CHECK(ok && a.kind == ActionKind::Throw && a.aimPoint && a.aimPoint->x == 3.0f);
  Parse(R"({"t":"throw","unit":1})", &ok);  // Aim point is required.
  CHECK(!ok);
  Parse(R"({"t":"throw","unit":1,"aim":[1,2]})", &ok);
  CHECK(!ok);
  Json j;
  CHECK(Json::Parse(net::EncodeAction(a).Dump(), &j));
  Action b;
  std::string err;
  CHECK(net::ParseAction(j, &b, &err) && b.aimPoint && b.aimPoint->z == 4.0f);

  GameLogic game(BuildDefaultScene());
  const glm::vec3 base = game.FindUnit(0)->position;
  Action t = Make(ActionKind::Throw, 0);
  t.aimPoint = base + glm::vec3(10.0f, 0.0f, 0.0f);
  CHECK(net::ApplyPlanAction(game, Team::Blue, t, &err));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Throw);
  // Round trip through the plan view.
  const Action back = net::PlanToAction(*game.FindUnit(0));
  CHECK(back.kind == ActionKind::Throw && back.aimPoint && glm::distance(*back.aimPoint, *t.aimPoint) < 1e-5f);

  // Airburst fuse (issue #513): on the wire, applied, echoed back.
  {
    Action burst = t;
    burst.fuse = 1.0f;
    Json bj;
    CHECK(Json::Parse(net::EncodeAction(burst).Dump(), &bj));
    Action parsed;
    CHECK(net::ParseAction(bj, &parsed, &err) && parsed.fuse && *parsed.fuse == 1.0f);
    CHECK(net::ApplyPlanAction(game, Team::Blue, parsed, &err));
    CHECK(std::fabs(game.FindUnit(0)->plan.throwFuse - 1.0f) < 1e-4f);
    const Action echo = net::PlanToAction(*game.FindUnit(0));
    CHECK(echo.fuse && std::fabs(*echo.fuse - 1.0f) < 1e-4f);
    // Old messages carry no fuse: the full one.
    CHECK(net::ApplyPlanAction(game, Team::Blue, t, &err));
    CHECK(game.FindUnit(0)->plan.throwFuse == 0.0f);
    CHECK(!net::PlanToAction(*game.FindUnit(0)).fuse);
    Json badFuse;
    CHECK(Json::Parse(R"({"t":"throw","unit":0,"aim":[1,0,1],"fuse":-1})", &badFuse));
    CHECK(!net::ParseAction(badFuse, &parsed, &err));
  }

  // Past the range (issue #513): clamped to the farthest point that way, not nacked.
  Action far = Make(ActionKind::Throw, 0);
  far.aimPoint = base + glm::vec3(constants::kThrowRange + 5.0f, 0.0f, 0.0f);
  CHECK(net::ApplyPlanAction(game, Team::Blue, far, &err));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Throw);
  {
    const glm::vec3 aim = game.FindUnit(0)->plan.aimPoint;
    CHECK(std::fabs(glm::length(glm::vec2(aim.x - base.x, aim.z - base.z)) -
                    constants::kThrowRange) < 0.01f);
  }
  // Rejections are atomic: the earlier throw plan survives.
  CHECK(net::ApplyPlanAction(game, Team::Blue, t, &err));
  game.FindUnit(1)->grenades = 0;
  Action dry = Make(ActionKind::Throw, 1);
  dry.aimPoint = game.FindUnit(1)->position + glm::vec3(5.0f, 0.0f, 0.0f);
  CHECK(!net::ApplyPlanAction(game, Team::Blue, dry, &err));
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
  Action noAim = Make(ActionKind::Throw, 2);
  CHECK(!net::ApplyPlanAction(game, Team::Blue, noAim, &err));
}

void TestApplyPlanActionRules() {
  GameLogic game(BuildDefaultScene());
  std::string err;
  // Units 0..2 Blue, 3..5 Red.
  CHECK(net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Pass, 0), &err));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Pass);
  CHECK(game.Mode() == InputMode::AwaitingSelection);

  // Can't plan someone else's figure, or a nonexistent one.
  CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Pass, 3), &err));
  CHECK(game.FindUnit(3)->plan.type == PlannedActionType::None);
  CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Pass, 99), &err));

  // Fog: the default squads start hidden from each other, so shooting is rejected
  // and the previous plan survives (atomic).
  CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Shoot, 0, 3), &err));
  CHECK(game.FindUnit(0)->plan.type == PlannedActionType::Pass);
  CHECK(game.Mode() == InputMode::AwaitingSelection);
  // Can't shoot a teammate either.
  CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Shoot, 0, 1), &err));

  // Move: unreachable waypoint is rejected and rolls back.
  Action far = Make(ActionKind::Move, 1);
  far.waypoints = {glm::vec3(0.0f, 0.0f, 500.0f)};
  CHECK(!net::ApplyPlanAction(game, Team::Blue, far, &err));
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
  CHECK(game.Mode() == InputMode::AwaitingSelection);

  // Valid move somewhere nearby.
  const glm::vec3 p = game.FindUnit(1)->position;
  bool moved = false;
  for (int i = 0; i < 8 && !moved; ++i) {
    const float ang = i * 0.785398f;
    Action mv = Make(ActionKind::Move, 1);
    mv.waypoints = {p + glm::vec3(std::cos(ang) * 4.0f, 0.0f, std::sin(ang) * 4.0f)};
    mv.facing = 1.0f;
    moved = net::ApplyPlanAction(game, Team::Blue, mv, &err);
  }
  CHECK(moved);
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::Move);
  CHECK(std::fabs(game.FindUnit(1)->plan.endFacingYaw - 1.0f) < 1e-4f);

  // PlanToAction reproduces the plan; replaying it into a fresh game matches.
  GameLogic other(BuildDefaultScene());
  CHECK(net::ApplyPlanAction(other, Team::Blue, net::PlanToAction(*game.FindUnit(1)), &err));
  CHECK(other.FindUnit(1)->plan.type == PlannedActionType::Move);
  CHECK(glm::distance(other.FindUnit(1)->plan.movePath.back(), game.FindUnit(1)->plan.movePath.back()) < 1e-3f);

  CHECK(net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Cancel, 1), &err));
  CHECK(game.FindUnit(1)->plan.type == PlannedActionType::None);
  CHECK(net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Focus, 1), &err));
  CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Commit, 1), &err));

  // Planning is closed once a round is executing / game over.
  for (int id = 0; id < 6; ++id) game.FindUnit(id)->plan.type = PlannedActionType::Pass;
  game.CommitRound();
  if (game.Mode() == InputMode::Executing) {
    CHECK(!net::ApplyPlanAction(game, Team::Blue, Make(ActionKind::Pass, 0), &err));
  }
}

// #295: a plans echo carrying another unit's (non-round-tripping, e.g.
// multi-turn) plan used to be replayed through the click flow, resetting the
// shared selection and closing the action menu of the unit being edited.
void TestPlansEchoKeepsActionMenuOpen() {
  GameLogic game(BuildDefaultScene());
  net::RemoteClient client(&game, "");
  Json start;
  start.Set("t", "start").Set("team", "blue").Set("seed", 1);
  client.OnMessage(start.Dump());
  CHECK(client.status() == net::RemoteClient::Status::Playing);

  int a = -1, b = -1;
  for (const Unit& u : game.GetScene().units) {
    if (u.team != Team::Blue) continue;
    (a < 0 ? a : b) = u.id;
    if (b >= 0) break;
  }
  CHECK(a >= 0 && b >= 0);

  // Server says A has a plan the local replay can't reproduce.
  Action far = Make(ActionKind::Move, a);
  far.waypoints = {glm::vec3(0.0f, 0.0f, 500.0f)};
  Json plans;
  plans.Set("t", "plans").Set("ready", false);
  Json arr{Json::Array{}};
  arr.Push(net::EncodeAction(far));
  plans.Set("plans", arr);

  game.ClickUnit(b, Team::Blue);
  CHECK(game.Mode() == InputMode::ActionMenu);
  for (int i = 0; i < 3; ++i) {  // Echoes keep coming while B's menu is open.
    client.OnMessage(plans.Dump());
    CHECK(game.Mode() == InputMode::ActionMenu);
    CHECK(game.SelectedUnitId() == b);
  }
}

// The squad menu's client: loads the saved squad, autosaves every change,
// keeps unsaved edits over a late load, and re-sends them after a dropped socket.
void TestSquadClientAutosave() {
  net::SquadClient client("device-token-0123456789");
  CHECK(!client.loaded() && client.squad() == DefaultSquad());
  client.OnOpen();
  auto out = client.TakeOutgoing();
  CHECK(out.size() == 1 && out[0].find("squad_get") != std::string::npos &&
        out[0].find("device-token-0123456789") != std::string::npos);
  Squad saved;
  saved.figures = {FigureLoadout{WeaponType::SniperRifle}, FigureLoadout{WeaponType::SniperRifle},
                   FigureLoadout{WeaponType::DesertEagle}};
  Json reply;
  reply.Set("t", "squad").Set("squad", net::EncodeSquad(saved));
  CHECK(client.OnMessage(reply.Dump()) && client.loaded() && client.squad() == saved);

  // Each change is one put with the whole squad; saved() once acknowledged.
  CHECK(client.SetWeapon(0, WeaponType::AssaultRifle));
  CHECK(!client.saved());
  out = client.TakeOutgoing();
  CHECK(out.size() == 1 && out[0].find("squad_put") != std::string::npos);
  Json put;
  CHECK(Json::Parse(out[0], &put));
  Squad sent;
  std::string error;
  CHECK(net::ParseSquad(put["squad"], &sent, &error) && sent == client.squad());
  CHECK(sent.figures[0].weapon == WeaponType::AssaultRifle);
  CHECK(client.SetWeapon(0, WeaponType::AssaultRifle) && client.TakeOutgoing().empty());  // No-op.
  CHECK(!client.SetWeapon(3, WeaponType::AssaultRifle) && !client.SetWeapon(-1, WeaponType::AssaultRifle));
  Json ack;
  ack.Set("t", "squad").Set("saved", Json(true)).Set("squad", net::EncodeSquad(sent));
  CHECK(client.OnMessage(ack.Dump()) && client.saved());

  // A load reply that arrives after a local edit must not undo the edit.
  net::SquadClient fresh("device-token-0123456789");
  fresh.OnOpen();
  fresh.TakeOutgoing();
  CHECK(fresh.SetWeapon(2, WeaponType::SniperRifle));
  fresh.TakeOutgoing();
  CHECK(fresh.OnMessage(reply.Dump()));  // The stale load.
  CHECK(fresh.squad().figures[2].weapon == WeaponType::SniperRifle && !fresh.saved());

  // Edited while the socket was down: the next open sends the edit, not a load.
  net::SquadClient offline("device-token-0123456789");
  CHECK(offline.SetWeapon(1, WeaponType::DesertEagle) && offline.TakeOutgoing().empty());
  offline.OnOpen();
  out = offline.TakeOutgoing();
  CHECK(out.size() == 1 && out[0].find("squad_put") != std::string::npos);
  Json bad;
  bad.Set("t", "error").Set("error", "nope");
  CHECK(!offline.OnMessage(bad.Dump()) && offline.lastError() == "nope");
}

// The server's start message arms each team's figures; no squads = default loadout.
void TestRemoteClientAppliesStartSquads() {
  Squad blue, red;
  blue.figures.fill(FigureLoadout{WeaponType::DesertEagle});
  red.figures = {FigureLoadout{WeaponType::SniperRifle}, FigureLoadout{WeaponType::AssaultRifle},
                 FigureLoadout{WeaponType::SniperRifle}};
  for (bool withSquads : {true, false}) {
    GameLogic game(BuildDefaultScene());
    net::RemoteClient client(&game, "");
    Json start;
    start.Set("t", "start").Set("team", "red").Set("seed", 5);
    if (withSquads) start.Set("squads", net::EncodeSquads(blue, red));
    client.OnMessage(start.Dump());
    CHECK(client.status() == net::RemoteClient::Status::Playing);
    int b = 0, r = 0;
    const Squad wantBlue = withSquads ? blue : DefaultSquad();
    const Squad wantRed = withSquads ? red : DefaultSquad();
    for (const Unit& u : game.GetScene().units) {
      const WeaponType want = u.team == Team::Blue ? wantBlue.figures[b].weapon : wantRed.figures[r].weapon;
      (u.team == Team::Blue ? b : r) += 1;
      CHECK(u.weapon == want);
    }
    CHECK(b == 3 && r == 3);
  }
}

// Confirm delete takes the card at once; the server's answers settle it, and a
// refused or unanswered delete puts it back. Unchanged cards are not redrawn.
void TestGamesDeleteIsOptimisticAndKeepsThumbnails() {
  auto list = [](std::initializer_list<const char*> ids, int round = 2) {
    Json games{Json::Array{}};
    for (const char* id : ids) {
      Json g;
      g.Set("id", id);
      g.Set("round", round);
      games.Push(std::move(g));
    }
    Json m;
    m.Set("t", "games");
    m.Set("games", std::move(games));
    return m.Dump();
  };
  net::GamesClient games("0123456789abcdef");
  tactics::ui::ThumbnailCache thumbs;
  auto draw = [&](int budget) {
    thumbs.Update(games.entries(), 0, budget,
                  [](const net::GamesClient::Entry&, unsigned* texture) { *texture = 1; });
    thumbs.Prune(games, [](unsigned) {});
    return thumbs.renders();
  };
  auto ids = [&] {
    std::string out;
    for (const auto& e : games.entries()) out += e.id;
    return out;
  };

  CHECK(games.OnMessage(list({"a", "b", "c"})));
  CHECK(draw(1) == 1);  // One card per call.
  CHECK(draw(10) == 3);

  games.Delete("a");
  games.Delete("b");
  CHECK(ids() == "c");
  CHECK(draw(10) == 3);
  CHECK(games.OnMessage(list({"b", "c"})));  // Answers the first: b stays hidden.
  CHECK(ids() == "c");
  CHECK(games.OnMessage("{\"t\":\"error\",\"error\":\"no such game\"}"));
  CHECK(ids() == "bc" || ids() == "cb");
  CHECK(!games.AnyDeletePending() && !games.lastError().empty());
  CHECK(draw(10) == 3);  // The restored card still has its picture.

  games.Delete("c");
  CHECK(games.OnClose());  // Never answered: back again.
  CHECK(ids() == "bc" || ids() == "cb");

  CHECK(games.OnMessage(list({"b", "c"})));
  CHECK(draw(10) == 3);  // Unchanged refresh.
  CHECK(games.OnMessage(list({"b"}, 3)));
  CHECK(draw(10) == 4);  // A new round is redrawn.
}

// ---- Debug bundles (issue #532) ----

// A client half as RemoteClient would record it for a match on `seed`.
Json SampleClientHalf(uint32_t seed, const Scene& scene) {
  net::ClientDebugLog log;
  Json match;
  match.Set("game", "gabc");
  match.Set("seed", static_cast<double>(seed));
  match.Set("map", "urban");
  match.Set("ctf", Json(false));
  match.Set("map_fingerprint", net::MapFingerprint(scene));
  log.SetMatch(match);
  log.NoteMessage(false, R"({"t":"start","team":"blue","seed":7})");
  log.NoteMessage(true, R"({"t":"commit","seq":1})");
  log.NoteLine("WARN", "something odd");
  return net::DebugClientHalf(nullptr, Json(Json::Object{{"screen", Json("gameplay")}}))
      .Set("match", log.ToJson()["match"])
      .Set("messages", log.ToJson()["messages"]);
}

Scene ClientScene(uint32_t seed) {
  Scene scene = GenerateMapByKind(seed, "urban");
  ApplySpawnHints(&scene);
  return scene;
}

void TestDebugBundleRoundTrip() {
  net::ClearClientLog();
  net::ClientLogLine("WARN", "world change 3 does not apply");
  const Scene scene = ClientScene(7);
  const Json client = SampleClientHalf(7, scene);
  Json server;
  server.Set("build", "abc1234");
  server.Set("world", Json(Json::Array{}));
  const Json bundle = net::MakeDebugBundle(client, server, "", "2026-12-31T10:00:00Z");
  Json back;
  std::string error;
  CHECK(net::ParseDebugBundle(bundle.Dump(true), &back, &error));
  CHECK(back["format"].AsString() == net::kDebugBundleFormat);
  CHECK(back["version"].AsNumber() == net::kDebugBundleVersion);
  CHECK(back["client"]["match"]["game"].AsString() == "gabc");
  CHECK(back["client"]["messages"].AsArray().size() == 2);
  CHECK(back["client"]["messages"].AsArray()[1]["dir"].AsString() == "out");
  CHECK(back["client"]["messages"].AsArray()[1]["t"].AsString() == "commit");
  CHECK(back["client"]["client_log"].AsArray().size() == 1);
  CHECK(!back["client"]["build"].AsString().empty());
  CHECK(back["server"]["build"].AsString() == "abc1234");
  CHECK(!back.Has("server_missing"));

  // Client only: the reason is recorded.
  const Json alone = net::MakeDebugBundle(client, Json(), "server unreachable", "t");
  CHECK(net::ParseDebugBundle(alone.Dump(), &back, &error));
  CHECK(back["server"].IsNull() && back["server_missing"].AsString() == "server unreachable");

  // Not a bundle / unknown version.
  CHECK(!net::ParseDebugBundle("{}", &back, &error));
  Json future = bundle;
  future.Set("version", 99);
  CHECK(!net::ParseDebugBundle(future.Dump(), &back, &error) && error.find("99") != std::string::npos);

  CHECK(net::DebugBundleFilename("g12ab", "20261231-100000") == "debug-g12ab-20261231-100000.json");
  CHECK(net::DebugBundleFilename("", "x/y") == "debug-nogame-x-y.json");
}

void TestDebugBundleRequestOutcomes() {
  const Json client = Json(Json::Object{{"build", Json("b")}});
  {  // The server answers.
    net::DebugBundleRequest req(client, "g1", 1000);
    Json frame;
    CHECK(Json::Parse(req.RequestFrame("device-token-0123456789"), &frame));
    CHECK(frame["t"].AsString() == "debug_bundle" && frame["game"].AsString() == "g1");
    CHECK(!req.OnMessage(R"({"t":"plans","ready":false})"));  // Passed on to the host.
    Json reply;
    reply.Set("t", "debug_bundle");
    reply.Set("req", frame["req"]);
    reply.Set("ok", Json(true));
    reply.Set("server", Json(Json::Object{{"seed", Json(7)}}));
    Json other = reply;
    other.Set("req", frame["req"].AsNumber() + 1);
    CHECK(!req.OnMessage(other.Dump()));  // Someone else's request.
    CHECK(req.OnMessage(reply.Dump()));
    CHECK(req.Poll(1001) && req.hasServer());
    CHECK(req.Bundle("t")["server"]["seed"].AsNumber() == 7);
  }
  {  // Refused.
    net::DebugBundleRequest req(client, "g1", 0);
    Json frame;
    Json::Parse(req.RequestFrame("tok"), &frame);
    CHECK(req.OnMessage(R"({"t":"debug_bundle","req":)" + std::to_string(int(frame["req"].AsNumber())) +
                        R"(,"ok":false,"error":"no such game"})"));
    CHECK(req.done() && !req.hasServer() && req.serverMissing().find("no such game") != std::string::npos);
  }
  {  // Times out: still a bundle, client only.
    net::DebugBundleRequest req(client, "g1", 0, 4000);
    req.RequestFrame("tok");
    CHECK(!req.Poll(3999));
    CHECK(req.Poll(4000) && req.serverMissing().find("did not answer") != std::string::npos);
    Json back;
    std::string error;
    CHECK(net::ParseDebugBundle(req.Text("t"), &back, &error) && back["client"]["build"].AsString() == "b");
  }
  {  // The socket closes first / there is none.
    net::DebugBundleRequest req(client, "g1", 0);
    req.RequestFrame("tok");
    req.OnClose();
    CHECK(req.done() && req.serverMissing().find("closed") != std::string::npos);
    net::DebugBundleRequest none(client, "", 0);
    none.ServerUnavailable("not connected");
    CHECK(none.Poll(0) && none.Bundle("t")["server_missing"].AsString() == "not connected");
  }
}

void TestClientDebugLogCaps() {
  {  // Device tokens never reach a bundle.
    net::ClientDebugLog redact;
    Json join;
    join.Set("t", "join").Set("room", "AB").Set("token", "device-token-secret-0123");
    redact.NoteMessage(true, join.Dump());
    redact.NoteMessage(true, R"({"t":"my_games","token":"another-secret-token-99"})");
    const std::string dumped = redact.ToJson().Dump();
    CHECK(dumped.find("secret") == std::string::npos);
    const std::string body = redact.ToJson()["messages"].AsArray()[0]["body"].AsString();
    CHECK(body.find("\"token\":\"<redacted>\"") != std::string::npos);
    CHECK(body.find("\"room\":\"AB\"") != std::string::npos);
  }
  net::ClientDebugLog log;
  const std::string big(net::ClientDebugLog::kMaxMessageBodyBytes + 10, 'x');
  log.NoteMessage(false, R"({"t":"round","pad":")" + big + R"("})");
  Json j = log.ToJson();
  CHECK(j["messages"].AsArray()[0]["t"].AsString() == "round");
  CHECK(j["messages"].AsArray()[0].Has("body_truncated") && !j["messages"].AsArray()[0].Has("body"));
  for (size_t i = 0; i < net::ClientDebugLog::kMaxMessages + 5; ++i) log.NoteMessage(true, R"({"t":"pass"})");
  CHECK(log.messageCount() == net::ClientDebugLog::kMaxMessages);
  CHECK(log.ToJson()["dropped"]["messages"].AsNumber() == 6);
  // The byte budget strips the oldest bodies but keeps the entries.
  net::ClientDebugLog small;
  const std::string chunk(60 * 1024, 'y');
  const size_t n = net::ClientDebugLog::kMaxTotalBodyBytes / chunk.size() + 4;
  for (size_t i = 0; i < n; ++i) small.NoteMessage(false, R"({"t":"state","p":")" + chunk + R"("})");
  const Json sj = small.ToJson();
  CHECK(sj["messages"].AsArray().size() == n);
  CHECK(sj["messages"].AsArray()[0]["body_dropped"].AsBool());
  CHECK(sj["messages"].AsArray()[n - 1].Has("body"));
  CHECK(sj["dropped"]["message_bodies"].AsNumber() > 0);
}

// The replay helper: the client's map rebuilt from the bundle + the server's
// world log; an untampered log applies whole, a seeded mismatch is reported
// at the first change that does not apply, with the reason.
void TestDebugBundleReplayFlagsMismatch() {
  const uint32_t seed = 7;
  const Scene scene = ClientScene(seed);
  GameLogic authority(scene);
  int idx = -1;
  for (size_t i = 0; i < scene.obstacles.size() && idx < 0; ++i) {
    if (!scene.obstacles[i].dead && scene.obstacles[i].building < 0) idx = static_cast<int>(i);
  }
  CHECK(idx >= 0);
  CHECK(authority.DebugRemoveObstacle(idx));
  CHECK(authority.WorldLog().size() == 1);
  Json world{Json::Array{}};
  world.Push(net::EncodeWorldChange(authority.WorldLog()[0]));

  const Json client = SampleClientHalf(seed, scene);
  Json server;
  server.Set("world", world);
  server.Set("map_fingerprint", net::MapFingerprint(scene));
  net::DebugReplayReport ok = net::ReplayDebugBundle(net::MakeDebugBundle(client, server, "", "t"));
  CHECK(ok.error.empty());
  CHECK(ok.ok && ok.changes == 1 && ok.applied == 1 && ok.firstRejected < 0);
  CHECK(ok.mapFingerprint == ok.serverFingerprint && ok.mapFingerprint == ok.clientFingerprint);

  // Seeded mismatch: the server's change 1 cuts a roof detail this map lacks.
  WorldChange bad;
  bad.id = 1;
  bad.kind = WorldChangeKind::MassingCut;
  bad.target = static_cast<int>(scene.massing.size()) + 5;
  bad.rect = glm::vec4(-1.0f, -1.0f, 1.0f, 1.0f);
  world.Push(net::EncodeWorldChange(bad));
  server.Set("world", world);
  const net::DebugReplayReport r = net::ReplayDebugBundle(net::MakeDebugBundle(client, server, "", "t"));
  CHECK(!r.ok && r.changes == 2 && r.applied == 1 && r.firstRejected == 1);
  CHECK(r.kind == "MassingCut");
  CHECK(r.reason.find("does not exist on this map") != std::string::npos);
  CHECK(r.Summary().find("first rejected: id 1") != std::string::npos);

  // A map generated from another seed: the fingerprints say so.
  Json wrong = server;
  wrong.Set("map_fingerprint", net::MapFingerprint(ClientScene(seed + 1)));
  const net::DebugReplayReport f = net::ReplayDebugBundle(net::MakeDebugBundle(client, wrong, "", "t"));
  CHECK(f.serverFingerprint != f.mapFingerprint);
  CHECK(f.Summary().find("differs from the server's") != std::string::npos);

  // No server half: the world changes in the client's kept frames are used.
  Json withFrames = client;
  Json frames{Json::Array{}};
  Json msg;
  msg.Set("t", "world");
  msg.Set("world", world);
  frames.Push(Json(Json::Object{{"dir", Json("in")}, {"t", Json("world")}, {"body", Json(msg.Dump())}}));
  withFrames.Set("messages", frames);
  const net::DebugReplayReport c =
      net::ReplayDebugBundle(net::MakeDebugBundle(withFrames, Json(), "server down", "t"));
  CHECK(c.source == "client-messages" && c.changes == 2 && c.firstRejected == 1);
}

}  // namespace

int main() {
  TestJsonRoundTrip();
  TestJsonRejectsMalformed();
  TestParseAction();
  TestActionEncodeParseRoundTrip();
  TestApplyPlanActionRules();
  TestThrowAction();
  TestPlansEchoKeepsActionMenuOpen();
  TestSquadClientAutosave();
  TestRemoteClientAppliesStartSquads();
  TestGamesDeleteIsOptimisticAndKeepsThumbnails();
  TestDebugBundleRoundTrip();
  TestDebugBundleRequestOutcomes();
  TestClientDebugLogCaps();
  TestDebugBundleReplayFlagsMismatch();
  if (g_failures == 0) {
    std::printf("All net tests passed.\n");
    return 0;
  }
  std::fprintf(stderr, "%d check(s) failed.\n", g_failures);
  return 1;
}
