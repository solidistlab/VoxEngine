#pragma once

#include <type_traits>
#include <utility>
#include "voxengine/levelset/field.h"

namespace veng::api {

/// Adds sign and band rules. Callers supply valid distances and halo samples.
template <class View>
auto MakeLevelSet(View view,
                 LevelSetBand<typename std::decay_t<View>::Value> band,
                 LevelSetSign sign = LevelSetSign::NegativeInside) {
  return LevelSetField<View>(std::move(view), band, sign);
}

}  // namespace veng::api
