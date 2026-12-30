#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <type_traits>
#include <utility>
#include "voxengine/tree/view/block_neighborhood.h"

namespace veng {

struct ContiguousBlockData {
  template <typename Block>
  auto operator()(const Block& block) const -> decltype(block.Data().data()) {
    return block.Data().data();
  }
  template <typename Cell, std::size_t Size>
  const Cell* operator()(const std::array<Cell, Size>& block) const {
    return block.data();
  }
};

namespace detail {
constexpr std::size_t HaloCellCount(std::size_t side, std::size_t dim) {
  return dim == 0 ? 1 : side * HaloCellCount(side, dim - 1);
}
}  // namespace detail

// Slot and cell indices use the last axis as the fastest varying axis.
template <std::size_t BlockSize, std::size_t Dim, std::size_t Padding>
struct HaloBlock {
  static_assert(BlockSize > 0 && BlockSize <= 65535);
  static_assert(Dim == 2 || Dim == 3);
  static_assert(Padding <= BlockSize);
  static constexpr std::size_t Side = BlockSize + 2 * Padding;
  static_assert(detail::HaloCellCount(Side, Dim) <= (std::numeric_limits<uint32_t>::max)(),
                "halo indices must fit uint32_t");

  std::array<int, Dim> offset{};

  template <class Visit>
  void ForEachRow(Visit visit) const {
    std::array<std::size_t, Dim> extent{};
    std::size_t from = 0, to = 0;
    for (std::size_t axis = 0; axis < Dim; ++axis) {
      const int d = offset[axis];
      extent[axis] = d == 0 ? BlockSize : Padding;
      from = from * BlockSize + (d < 0 ? BlockSize - Padding : 0);
      to = to * Side + (d < 0 ? 0 : d == 0 ? Padding : Padding + BlockSize);
    }
    if constexpr (Dim == 2) {
      for (std::size_t x = 0; x < extent[0]; ++x)
        visit(from + x * BlockSize, to + x * Side, extent[1]);
    } else {
      for (std::size_t x = 0; x < extent[0]; ++x)
        for (std::size_t y = 0; y < extent[1]; ++y)
          visit(from + (x * BlockSize + y) * BlockSize,
                to + (x * Side + y) * Side, extent[2]);
    }
  }

  template <class Visit>
  void ForEachCell(Visit visit) const {
    ForEachRow([&](std::size_t from, std::size_t to, std::size_t length) {
      for (std::size_t i = 0; i < length; ++i) visit(from + i, to + i);
    });
  }
};

template <std::size_t BlockSize, std::size_t Dim, std::size_t Padding, class Visit>
void ForEachHaloBlock(Visit visit) {
  constexpr auto count = NeighborhoodBlockCount(Dim);
  for (std::size_t slot = 0; slot < count; ++slot) {
    if constexpr (Padding == 0)
      if (slot != count / 2) continue;
    HaloBlock<BlockSize, Dim, Padding> piece;
    std::size_t rest = slot;
    for (std::size_t axis = Dim; axis-- > 0;) {
      piece.offset[axis] = static_cast<int>(rest % 3) - 1;
      rest /= 3;
    }
    visit(slot, piece);
  }
}

// Resolve once per block. Null payloads keep the outside value.
template <std::size_t BlockSize, std::size_t Dim, std::size_t Padding,
          class Cell, std::size_t Count, class Lookup>
void AssembleBlockHaloInto(std::array<Cell, Count>& halo, const Cell& outside, Lookup lookup) {
  static_assert(Count == detail::HaloCellCount(BlockSize + 2 * Padding, Dim));
  halo.fill(outside);
  ForEachHaloBlock<BlockSize, Dim, Padding>([&](std::size_t slot, const auto& piece) {
    const auto* source = lookup(slot);
    if (!source) return;
    piece.ForEachRow([&](std::size_t from, std::size_t to, std::size_t length) {
      std::copy_n(source + from, length, halo.data() + to);
    });
  });
}

template <std::size_t BlockSize, std::size_t Dim, std::size_t Padding,
          typename Block, typename Data = ContiguousBlockData>
auto AssembleBlockHalo(
    const std::array<const Block*, NeighborhoodBlockCount(Dim)>& blocks,
    const std::remove_cv_t<std::remove_pointer_t<
        decltype(std::declval<Data&>()(std::declval<const Block&>()))>>& outside,
    Data data = {}) {
  constexpr auto Count = detail::HaloCellCount(BlockSize + 2 * Padding, Dim);
  using Cell = std::remove_cv_t<std::remove_pointer_t<
      decltype(data(std::declval<const Block&>()))>>;
  std::array<Cell, Count> halo{};
  AssembleBlockHaloInto<BlockSize, Dim, Padding>(halo, outside, [&](std::size_t slot) {
    return blocks[slot] ? data(*blocks[slot]) : nullptr;
  });
  return halo;
}

}  // namespace veng
