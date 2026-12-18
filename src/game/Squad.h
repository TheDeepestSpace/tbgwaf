#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "game/Scene.h"
#include "game/Unit.h"
#include "game/Weapon.h"

namespace tactics {

// What one figure of a squad carries. Guns only for now; armor, grenades etc.
// join here (and in the wire/storage encoding, net/SquadCodec) later.
struct FigureLoadout {
  WeaponType weapon = WeaponType::AssaultRifle;
  bool operator==(const FigureLoadout& o) const { return weapon == o.weapon; }
};

constexpr int kSquadSize = 3;

// A team's three figure loadouts, in the team's unit order (the scene's
// units of that team, by position in scene.units).
struct Squad {
  std::array<FigureLoadout, kSquadSize> figures;
  bool operator==(const Squad& o) const { return figures == o.figures; }
};

// Every selectable gun. Order is the menu order.
inline constexpr WeaponType kSelectableWeapons[] = {
    WeaponType::AssaultRifle, WeaponType::SniperRifle, WeaponType::DesertEagle};

inline const char* WeaponId(WeaponType type) {
  switch (type) {
    case WeaponType::DesertEagle: return "desert_eagle";
    case WeaponType::SniperRifle: return "sniper_rifle";
    default: return "assault_rifle";
  }
}
inline const char* WeaponLabel(WeaponType type) {
  switch (type) {
    case WeaponType::DesertEagle: return "Desert Eagle";
    case WeaponType::SniperRifle: return "Sniper Rifle";
    default: return "Assault Rifle";
  }
}
inline std::optional<WeaponType> ParseWeaponId(const std::string& id) {
  for (WeaponType t : kSelectableWeapons) {
    if (id == WeaponId(t)) return t;
  }
  return std::nullopt;
}

// The standard loadout: what every figure of a seed-generated match carried
// before squads existed (Unit's default gun), so a team with no saved squad
// plays exactly as it always did.
inline Squad DefaultSquad() {
  Squad squad;
  for (FigureLoadout& figure : squad.figures) figure.weapon = Unit{}.weapon;
  return squad;
}

// Jev's automatic squad: a pure function of the match seed (and its team, so
// Jev vs Jev fields two different squads), drawn from the selectable guns
// with repeats allowed. Falls back to the default loadout if no gun is
// selectable.
inline Squad PickJevSquad(uint32_t seed, int team) {
  constexpr size_t kCount = sizeof(kSelectableWeapons) / sizeof(kSelectableWeapons[0]);
  if (kCount == 0) return DefaultSquad();
  uint64_t x = (static_cast<uint64_t>(seed) + 1) * 0x9E3779B97F4A7C15ULL ^
               (static_cast<uint64_t>(team) + 1) * 0xD1B54A32D192ED03ULL;
  Squad squad;
  for (int i = 0; i < kSquadSize; ++i) {
    x ^= x >> 30;
    x *= 0xBF58476D1CE4E5B9ULL;
    x ^= x >> 27;
    x *= 0x94D049BB133111EBULL;
    x ^= x >> 31;
    squad.figures[i].weapon = kSelectableWeapons[(x >> 20) % kCount];
  }
  return squad;
}

// Arms `team`'s figures in `scene` from `squad` (the i-th unit of the team,
// in scene order, gets figures[i]; extra units keep their default).
inline void ApplySquad(Scene* scene, Team team, const Squad& squad) {
  int index = 0;
  for (Unit& unit : scene->units) {
    if (unit.team != team) continue;
    if (index < kSquadSize) unit.weapon = squad.figures[index].weapon;
    ++index;
  }
}

}  // namespace tactics
