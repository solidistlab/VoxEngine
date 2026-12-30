#pragma once

#include <cstddef>
#include <cstdint>
#include <stdexcept>

#include "voxengine/core/coord_types.h"
#include "voxengine/core/grid_index.h"

namespace veng {

inline constexpr uint32_t DefaultBlockSide = 8;

// The flat leaf index and sample coordinates must fit their respective types.
constexpr bool ValidBlockSide3(uint32_t side) {
  return side && !(side & (side - 1)) && side <= UINT32_MAX / side / side;
}

constexpr unsigned BlockDepth3(uint32_t side) {
  if (!ValidBlockSide3(side)) throw std::invalid_argument("invalid leaf block side");
  unsigned depth = 32;
  while (side > 1) {
    side >>= 1;
    --depth;
  }
  return depth;
}

inline Coord3i BlockOrigin3(Coord3i key, uint32_t side) {
  if (!ValidBlockSide3(side)) throw std::invalid_argument("invalid leaf block side");
  for (auto& x : key) {
    const auto origin = int64_t(x) * side;
    if (origin < INT32_MIN || origin > INT32_MAX)
      throw std::overflow_error("block outside signed grid");
    x = static_cast<int32_t>(origin);
  }
  return key;
}

constexpr Coord3i BlockKey3(Coord3i p, int side) {
  for (auto& x : p) x = FloorDiv(x, side);
  return p;
}

constexpr uint32_t BlockOffset3(Coord3i p, uint32_t side) {
  uint32_t offset = 0;
  for (auto x : p) offset = offset * side + (static_cast<uint32_t>(x) & (side - 1));
  return offset;
}

constexpr Coord3i BlockPoint3(Coord3i origin, int i, int side) {
  return {origin[0] + i / (side * side), origin[1] + i / side % side, origin[2] + i % side};
}

inline int32_t ShiftGridKey(int32_t x, int delta) {
  const int64_t result = int64_t(x) + delta;
  if (result < INT32_MIN || result > INT32_MAX) throw std::overflow_error("block key overflow");
  return static_cast<int32_t>(result);
}

inline bool HaloNeighbor3(Coord3i& key, std::size_t slot) {
  for (int a = 2; a >= 0; --a, slot /= 3) {
    const int64_t value = int64_t(key[a]) + int(slot % 3) - 1;
    if (value < INT32_MIN || value > INT32_MAX) return false;
    key[a] = static_cast<int32_t>(value);
  }
  return true;
}

// Z contiguous. A one-cell halo surrounds all six faces.
template <uint32_t Width = DefaultBlockSide>
struct BlockLayout3 {
  static_assert(ValidBlockSide3(Width), "expected a power of two with a 32-bit cell count");
  static constexpr int Side = Width;
  static constexpr int Plane = Side * Side;
  static constexpr int Cells = Plane * Side;
  static constexpr int Pitch = Side + 2;
  static constexpr int Slice = Pitch * Pitch;
  static constexpr int HaloCells = Slice * Pitch;

  static constexpr int HaloOffset(int x, int y, int z) {
    return (x + 1) * Slice + (y + 1) * Pitch + z + 1;
  }
  static constexpr int HaloOffset(int i) { return HaloOffset(i / Plane, i / Side % Side, i % Side); }
};

}  // namespace veng
