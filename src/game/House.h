#pragma once

#include "game/MapGenerator.h"

namespace tactics {

// Only the main shell is multi-storey. Its front edge is always edge zero.
// The optional single-storey side wing and the garden share its parcel.
struct HousePlan {
  float wingWidth = 0;
  float wingDepth = 0;
  int preferredStair = 2;
  float stairShift = 0;
};

bool FitHouse(const UrbanParcel& lot, BlockCharacter character, uint32_t seed,
              Building* building, HousePlan* plan);
void FurnishHouse(Scene* scene, int index, const Building& building, const HousePlan& plan);

}  // namespace tactics
