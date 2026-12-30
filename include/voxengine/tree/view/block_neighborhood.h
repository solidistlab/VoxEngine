#pragma once

#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>

namespace veng {

constexpr std::size_t NeighborhoodBlockCount(std::size_t dimension) noexcept {
  return dimension == 0 ? 1 : 3 * NeighborhoodBlockCount(dimension - 1);
}

/// Coordinates span [-BlockSize, 2*BlockSize), last axis fastest.
/// Null blocks return the missing value. Keep it and the blocks alive
/// while using returned references.
template <std::size_t BlockSize, std::size_t Dim, typename Block>
const std::remove_cv_t<std::remove_reference_t<
    decltype(std::declval<const Block&>()[std::size_t{}])>>&
SampleBlockNeighborhood(
    const std::array<const Block*, NeighborhoodBlockCount(Dim)>& blocks,
    const std::array<int32_t, Dim>& coordinate,
    const std::remove_cv_t<std::remove_reference_t<
        decltype(std::declval<const Block&>()[std::size_t{}])>>& missing) {
  static_assert(BlockSize > 0 && (Dim == 2 || Dim == 3));
  static_assert(BlockSize <= 65535);
  static_assert((Dim == 2 ? BlockSize * BlockSize : BlockSize * BlockSize * BlockSize)
                <= (std::numeric_limits<uint32_t>::max)(), "block indices must fit uint32_t");
  std::size_t slot = 0, cell = 0;
  for (std::size_t axis = 0; axis < Dim; ++axis) {
    int64_t local = coordinate[axis];
    constexpr int64_t size = static_cast<int64_t>(BlockSize);
    assert(local >= -size && local < 2 * size);
    std::size_t block = 1;
    if (local < 0) {
      block = 0;
      local += size;
    } else if (local >= size) {
      block = 2;
      local -= size;
    }
    slot = slot * 3 + block;
    cell = cell * BlockSize + static_cast<std::size_t>(local);
  }
  return blocks[slot] != nullptr ? (*blocks[slot])[static_cast<uint32_t>(cell)] : missing;
}

}  // namespace veng
