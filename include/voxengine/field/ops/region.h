#pragma once
#include <array>
#include <cstdint>
#include "voxengine/field/ops/walk.h"

namespace veng {
// One synchronous 3^Dim stencil pass. Read only the source, stopping at
// the first match. New writes cannot spread until the next pass.
template<std::size_t Dim, int Side, class Sample, class Mutable, class Matches,
         class Expanded, class Write>
void ExpandRegionStencil(Sample sample, Mutable mutableCell, Matches matches,
                         Expanded expanded, Write write) {
  static_assert(Dim == 2 || Dim == 3);
  constexpr uint32_t neighbors = Dim == 2 ? 9u : 27u;
  ForEachSweepCell<Dim, Side>(std::array<bool,Dim>{}, [&](const auto& center) {
    auto value = sample(center);
    if (mutableCell(value)) {
      for (uint32_t cell = 0; cell < neighbors; ++cell) {
        uint32_t digits = cell;
        auto at = center;
        for (std::size_t axis = Dim; axis-- > 0;) {
          at[axis] += static_cast<int32_t>(digits % 3u) - 1;
          digits /= 3u;
        }
        if (matches(sample(at))) { value = expanded(value); break; }
      }
    }
    write(center, value);
  });
}
} // namespace veng
