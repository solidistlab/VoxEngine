#pragma once

#include <array>
#include <cstdint>

namespace veng {

template <typename T, uint32_t D>
using Coord = std::array<T, D>;

using Coord2d = Coord<double, 2>;

using Coord3d = Coord<double, 3>;

using Coord2f = Coord<float, 2>;

using Coord3f = Coord<float, 3>;

using Coord3i = Coord<int32_t, 3>;

}  // namespace veng
