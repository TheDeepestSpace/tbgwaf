#include "net/SceneSpec.h"

#include "game/Ladder.h"

#include <cmath>
#include <string>

#include "game/DemoScenes.h"
#include "game/MapGenerator.h"
#include "game/Weapon.h"
#include "net/Protocol.h"

namespace tactics::net {

namespace {

constexpr float kPi = 3.14159265358979323846f;

bool Fail(std::string* error, const std::string& why) {
  *error = why;
  return false;
}

bool DecodeVec2(const Json& j, glm::vec2* out) {
  if (!j.IsArray() || j.AsArray().size() != 2) return false;
  *out = glm::vec2(j.AsArray()[0].AsNumber(), j.AsArray()[1].AsNumber());
  return true;
}

}  // namespace

bool SceneFromSpec(const Json& spec, tactics::Scene* out, std::string* error) {
  Scene scene;
  bool generated = false;
  const Json& map = spec["map"];
  // `demo_scene: <id>` pins a registered demo scene (issue #240; see
  // game/DemoScenes.h) -- map and units alike. Units come from the registry
  // unless the scenario lists its own.
  if (map["demo_scene"].IsString()) {
    const std::string id = map["demo_scene"].AsString();
    const DemoScene* demo = FindDemoScene(id);
    if (!demo) return Fail(error, "map.demo_scene: unknown demo scene '" + id + "'");
    if (map.Has("generate")) {
      return Fail(error, "map.demo_scene cannot be combined with map.generate");
    }
    scene = demo->build();
    generated = true;
  }
  if (map.Has("generate")) {
    const Json& gen = map["generate"];
    if (!gen["seed"].IsNumber()) return Fail(error, "map.generate requires 'seed'");
    const uint32_t seed = static_cast<uint32_t>(gen["seed"].AsNumber());
    const std::string type = gen["type"].IsString() ? gen["type"].AsString() : "urban";
    if (type == "urban") {
      MapGeneratorConfig config;
      // Scenario coordinates were authored on the pre-#224 4x4 city.
      config.blocksX = config.blocksZ = 4;
      if (gen["blocks"].IsNumber()) {
        config.blocksX = config.blocksZ = static_cast<int>(gen["blocks"].AsNumber());
      }
      if (gen.Has("arteries")) config.arteryCount = static_cast<int>(gen["arteries"].AsNumber());
      if (gen.Has("artery_width")) config.arteryWidth = static_cast<float>(gen["artery_width"].AsNumber());
      if (gen.Has("local_street_width")) {
        config.localStreetWidth = static_cast<float>(gen["local_street_width"].AsNumber());
      }
      // `elevated` forces the overpass on/off; omitted keeps the generator's
      // seed-driven draw. `elevated_layout` pins one of the deck layouts.
      if (gen.Has("elevated")) {
        config.elevatedHighway = gen["elevated"].AsBool() ? OverpassMode::On : OverpassMode::Off;
      }
      if (gen["elevated_layout"].IsString()) {
        const std::string layout = gen["elevated_layout"].AsString();
        if (layout == "ramp-up-ramp-down") config.overpassLayout = OverpassLayout::RampUpRampDown;
        else if (layout == "through") config.overpassLayout = OverpassLayout::Through;
        else if (layout == "enter-ramp-up") config.overpassLayout = OverpassLayout::EnterRampUp;
        else if (layout == "enter-ramp-down") config.overpassLayout = OverpassLayout::EnterRampDown;
        else {
          return Fail(error, "map.generate.elevated_layout must be ramp-up-ramp-down/through/"
                             "enter-ramp-up/enter-ramp-down, got '" + layout + "'");
        }
      }
      // `elevated_branch` pins the branch's map-edge end (`ramp`/`off-map`);
      // scenarios that force the overpass default to a ramp.
      if (gen.Has("elevated")) config.branchEnd = BranchEnd::Ramp;
      if (gen["elevated_branch"].IsString()) {
        const std::string end = gen["elevated_branch"].AsString();
        if (end == "ramp") config.branchEnd = BranchEnd::Ramp;
        else if (end == "off-map") config.branchEnd = BranchEnd::OffMap;
        else {
          return Fail(error, "map.generate.elevated_branch must be ramp/off-map, got '" + end + "'");
        }
      }
      // `roof_access: false` seals every roof (issue #160); omitted keeps the
      // default roof stairs on multi-storey enterable buildings.
      if (gen.Has("roof_access")) config.roofAccess = gen["roof_access"].AsBool(true);
      // `extra_arteries: 0-2` pins the additional arteries; omitted draws per seed.
      if (gen["extra_arteries"].IsNumber()) {
        config.extraArteries = static_cast<int>(gen["extra_arteries"].AsNumber());
      }
      if (gen["terrain_levels"].IsNumber()) {
        config.terrainLevelCount = static_cast<int>(gen["terrain_levels"].AsNumber());
      }
      // `character: downtown|residential|industrial|mixed` forces every
      // block's neighbourhood character (issue #151); omitted keeps the
      // generator's per-block draw.
      if (gen["character"].IsString()) {
        const std::string character = gen["character"].AsString();
        if (!ParseBlockCharacter(character, &config.character)) {
          return Fail(error,
                      "map.generate.character must be auto/mixed/downtown/residential/industrial, "
                      "got '" + character + "'");
        }
      }
      // `features: {lanes: on, curbs: {mode: auto, chance: 0.3}, ...}`
      // sets the optional urban detail layers (see UrbanFeatures).
      if (gen["features"].IsObject()) {
        for (const auto& [name, value] : gen["features"].AsObject()) {
          FeatureToggle* toggle = UrbanFeatureByName(&config.features, name);
          if (!toggle) return Fail(error, "map.generate.features: unknown feature '" + name + "'");
          const std::string mode = value.IsObject()
                                       ? (value["mode"].IsString() ? value["mode"].AsString() : "auto")
                                       : (value.IsString() ? value.AsString() : "");
          if (!ParseFeatureMode(mode, &toggle->mode)) {
            return Fail(error, "map.generate.features." + name + " must be auto/off/on, got '" +
                                   mode + "'");
          }
          if (value.IsObject() && value["chance"].IsNumber()) {
            toggle->chance = static_cast<float>(value["chance"].AsNumber());
          }
        }
      }
      scene = GenerateUrbanMap(seed, config);
    } else if (type == "hilly") {
      scene = GenerateHillyMap(seed);
    } else if (type == "oil-rig") {
      scene = GenerateOilRigMap(seed);
    } else {
      return Fail(error, "map.generate.type must be 'urban', 'hilly' or 'oil-rig', got '" + type + "'");
    }
    generated = true;
  }
  // `half_extent: N` sizes the ground square (default 15); scenarios whose
  // units sit far apart must grow the map so every figure stands on it.
  if (map["half_extent"].IsNumber()) {
    scene.mapHalfExtent = static_cast<float>(map["half_extent"].AsNumber());
  }
  // `radius: R` (issue #398) makes a hand-authored map round like a
  // generated city: the playable disc of radius R inside the square, a ring
  // of nav-only walls just past it, and `buildings` the circle crosses cut
  // in two (full detail inside, a plain indestructible solid outside).
  if (map["radius"].IsNumber()) {
    if (generated) return Fail(error, "map.radius only applies to hand-authored maps");
    scene.mapRadius = static_cast<float>(map["radius"].AsNumber());
    if (!(scene.mapRadius > 0.0f)) return Fail(error, "map.radius must be > 0");
    EmitBoundaryRing(&scene);
  }
  // `ziplines: [{from: [x, y, z], to: [x, y, z]}, ...]`: pre-built two-way
  // ziplines (anchor foot positions), on top of any generated map's own.
  for (const Json& z : map["ziplines"].AsArray()) {
    Zipline zipline;
    if (!DecodeVec3(z["from"], &zipline.a) || !DecodeVec3(z["to"], &zipline.b)) {
      return Fail(error, "map.ziplines[] requires 'from' and 'to' 3-element [x, y, z] lists");
    }
    scene.ziplines.push_back(zipline);
  }
  for (const Json& o : map["obstacles"].AsArray()) {
    glm::vec2 center, half;
    if (!DecodeVec2(o["center"], &center)) return Fail(error, "map.obstacles[].center must be a 2-element [x, z] list");
    if (!DecodeVec2(o["half_extent"], &half)) return Fail(error, "map.obstacles[].half_extent must be a 2-element [x, z] list");
    if (!o["height"].IsNumber()) return Fail(error, "map.obstacles[] requires 'height'");
    Obstacle obstacle;
    // Optional `base`: lifts the box off the ground (window sills/lintels, floating slabs).
    const float base = o["base"].IsNumber() ? static_cast<float>(o["base"].AsNumber()) : 0.0f;
    obstacle.bounds = AABB{glm::vec3(center.x - half.x, base, center.y - half.y),
                           glm::vec3(center.x + half.x, o["height"].AsNumber(), center.y + half.y)};
    scene.obstacles.push_back(obstacle);
    // `ramp: "-x"|"+x"|"-z"|"+z"`: a climbable crate (issue #40): a walkable
    // top plus a ramp leaning on that side of the box.
    if (o["ramp"].IsString()) {
      const std::string side = o["ramp"].AsString();
      glm::vec2 dir(0.0f);
      if (side == "-x") dir = {-1.0f, 0.0f};
      else if (side == "+x") dir = {1.0f, 0.0f};
      else if (side == "-z") dir = {0.0f, -1.0f};
      else if (side == "+z") dir = {0.0f, 1.0f};
      else return Fail(error, "map.obstacles[].ramp must be one of -x, +x, -z, +z");
      AddClimbRamp(&scene, static_cast<int>(scene.obstacles.size()) - 1, dir);
    }
    // `roof_slab: true`: a flat walkable slab on the obstacle's top (a
    // zipline's roof end), reachable only by line.
    if (o["roof_slab"].AsBool()) {
      const AABB& b = obstacle.bounds;
      const float y = b.max.y + 0.05f;
      WalkSurface slab;
      slab.vertices = {{b.min.x, y, b.min.z}, {b.min.x, y, b.max.z}, {b.max.x, y, b.max.z},
                       {b.max.x, y, b.min.z}};
      scene.walkSurfaces.push_back(std::move(slab));
    }
  }

  // `ladders: [{base: [x, z], normal: [nx, nz], roof: y, storey: 3,
  // parapet: 0, caged: false}, ...]` (issue #559): a wall ladder on the wall
  // face at `base` (outward `normal`) from the ground to the roof walk at
  // `roof`, one rigid section per `storey`, over a `parapet` that high
  // above the roof (0: none).
  for (const Json& l : map["ladders"].AsArray()) {
    glm::vec2 base, normal;
    if (!DecodeVec2(l["base"], &base) || !DecodeVec2(l["normal"], &normal) ||
        glm::length(normal) < 1e-4f || !l["roof"].IsNumber()) {
      return Fail(error, "map.ladders[] requires 'base' and 'normal' [x, z] lists and 'roof'");
    }
    const float roof = static_cast<float>(l["roof"].AsNumber());
    const float storey = l["storey"].IsNumber() ? static_cast<float>(l["storey"].AsNumber()) : 3.0f;
    const float parapet = l["parapet"].IsNumber() ? static_cast<float>(l["parapet"].AsNumber()) : 0.0f;
    const glm::vec2 foot = base + glm::normalize(normal) * 0.5f;
    const float ground = scene.ground.HeightAt(foot.x, foot.y);
    std::vector<float> breaks;
    for (float y = ground + storey; storey > 0.5f && y < roof - 0.5f; y += storey) breaks.push_back(y);
    scene.ladders.push_back(MakeWallLadder(base, normal, ground, roof, roof + parapet,
                                           parapet > 0.0f ? 0.25f : 0.0f, breaks,
                                           l["caged"].AsBool(), -1));
  }

  const Json& flag = spec["flag"];
  if (flag.IsObject()) {
    scene.flag.enabled = flag.Has("enabled") ? flag["enabled"].AsBool() : true;
    if (flag.Has("position")) {
      const Json& pos = flag["position"];
      glm::vec2 xz;
      if (pos.IsArray() && pos.AsArray().size() == 2 && DecodeVec2(pos, &xz)) {
        scene.flag.position = glm::vec3(xz.x, 0.0f, xz.y);
      } else {
        glm::vec3 xyz;
        if (!DecodeVec3(pos, &xyz)) return Fail(error, "flag.position must be a 2- or 3-element list");
        scene.flag.position = xyz;
      }
    }
    if (flag.Has("win_on_grab")) scene.flag.winOnGrab = flag["win_on_grab"].AsBool();
  }
  if (spec["round_limit"].IsNumber()) scene.roundLimit = static_cast<int>(spec["round_limit"].AsNumber());

  // `buildings: [{seed: N, center: [x, z], half_extent: [hx, hz]}]`: one
  // generated building per entry (MapGenerator's AppendGeneratedBuilding:
  // hollow enterable shell with floors and stairs when the parcel fits,
  // windows, stoops and roof massing included), appended once the units are
  // in place so its stoops keep clear of them.
  const auto appendBuildings = [&](std::string* err) {
    for (const Json& b : map["buildings"].AsArray()) {
      GeneratedBuildingSpec building;
      glm::vec2 center, half(5.0f, 5.0f);
      if (!b["seed"].IsNumber() || !DecodeVec2(b["center"], &center)) {
        return Fail(err, "map.buildings[] requires 'seed' and a 2-element 'center' [x, z]");
      }
      if (b.Has("half_extent") && !DecodeVec2(b["half_extent"], &half)) {
        return Fail(err, "map.buildings[].half_extent must be a 2-element [hx, hz] list");
      }
      building.seed = static_cast<uint32_t>(b["seed"].AsNumber());
      building.cx = center.x;
      building.cz = center.y;
      building.hx = half.x;
      building.hz = half.y;
      if (!AppendGeneratedBuilding(&scene, building)) {
        return Fail(err, "map.buildings[]: parcel too small (half extents must be >= " +
                             std::to_string(kGeneratedBuildingMinHalfExtent) + ")");
      }
    }
    return true;
  };

  const Json& units = spec["units"];
  if (generated && !units.IsArray()) {
    if (!appendBuildings(error)) return false;
    *out = std::move(scene);
    return true;
  }
  if (generated) scene.units.clear();
  if (!units.IsArray() || units.AsArray().empty()) {
    return Fail(error, "scenario must declare at least one unit under 'units'");
  }
  for (const Json& u : units.AsArray()) {
    if (!u["id"].IsNumber() || !u["team"].IsString() || !u.Has("position")) {
      return Fail(error, "units[] requires 'id', 'team', and 'position'");
    }
    const auto team = ParseTeamName(u["team"].AsString());
    if (!team) return Fail(error, "unknown team '" + u["team"].AsString() + "' in units[].team");
    Unit unit;
    unit.id = static_cast<int>(u["id"].AsNumber());
    unit.team = *team;
    if (!DecodeVec3(u["position"], &unit.position)) {
      return Fail(error, "units[].position must be a 3-element [x, y, z] list");
    }
    unit.facingYaw = static_cast<float>(u["facing_degrees"].AsNumber()) * kPi / 180.0f;
    unit.alive = true;
    if (std::abs(unit.position.x) > scene.mapHalfExtent ||
        std::abs(unit.position.z) > scene.mapHalfExtent) {
      return Fail(error, "units[] id " + std::to_string(unit.id) +
                             " is outside the map; raise map.half_extent (currently " +
                             std::to_string(scene.mapHalfExtent) + ")");
    }
    unit.weapon = DefaultWeaponForUnit(unit.id);
    scene.units.push_back(unit);
  }
  if (!appendBuildings(error)) return false;
  *out = std::move(scene);
  return true;
}

}  // namespace tactics::net
