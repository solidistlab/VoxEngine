#pragma once
#include <array>
#include <cstdint>

namespace veng {
template <class Integer>
std::array<Integer, 3> MirrorCoordinate3(std::array<Integer, 3> point,
                                         uint32_t axis, Integer maximum) {
  point[axis] = maximum - point[axis];
  return point;
}
template <class Integer>
std::array<Integer, 3> InverseQuarterTurn3(std::array<Integer, 3> point,
                                           uint32_t axis, Integer maximum) {
  const auto original = point;
  if (axis == 0) {
    point[1] = original[2];
    point[2] = maximum - original[1];
  } else if (axis == 1) {
    point[0] = maximum - original[2];
    point[2] = original[0];
  } else {
    point[0] = original[1];
    point[1] = maximum - original[0];
  }
  return point;
}
template <uint32_t Side, class CoordinateMap, class Copy>
void CopyPermutedCube(CoordinateMap map, Copy copy) {
  for (uint32_t x = 0; x < Side; ++x)
    for (uint32_t y = 0; y < Side; ++y)
      for (uint32_t z = 0; z < Side; ++z) {
        std::array<uint32_t, 3> at{x, y, z};
        copy(at, map(at, Side - 1));
      }
}
template <class CoordinateMap, class Child>
auto PermutedOctants(CoordinateMap map, Child child) {
  using Handle = decltype(child(uint32_t{}));
  std::array<Handle, 8> children;
  for (uint32_t c = 0; c < 8; ++c) {
    auto at = map(std::array<uint32_t, 3>{c >> 2, (c >> 1) & 1, c & 1}, 1u);
    children[c] = child((at[0] << 2) | (at[1] << 1) | at[2]);
  }
  return children;
}
}  // namespace veng
