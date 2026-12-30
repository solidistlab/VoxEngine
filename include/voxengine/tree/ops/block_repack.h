#pragma once
#include <array>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <utility>

namespace veng {
namespace detail {
// Last axis fastest. First axis uses the high child bit.
template<uint32_t Dim, class Visit>
void ForEachBlockCoordinate(uint32_t side, Visit visit) {
  std::array<uint32_t, Dim> coordinate{};
  const auto walk = [&](auto&& self, uint32_t axis) -> void {
    if (axis == Dim) { visit(coordinate); return; }
    for (uint32_t value = 0; value < side; ++value) {
      coordinate[axis] = value; self(self, axis + 1);
    }
  };
  walk(walk, 0);
}
template<class Block, size_t Dim, size_t... I>
decltype(auto) BlockCell(Block& block, const std::array<uint32_t, Dim>& coordinate,
                         std::index_sequence<I...>) {
  return block.Get(coordinate[I]...);
}
}
// Use distinct blocks, a valid child slot and a pure value conversion.
template<class Large, class Small, class Convert>
void MergeBlockChild(Large& output, const Small& input, uint32_t child, Convert convert) {
  constexpr uint32_t Dim = Large::DIMENSION;
  static_assert(Dim == Small::DIMENSION && Large::BLOCK_SIZE == 2 * Small::BLOCK_SIZE,
                "block merge requires matching dimensions and a 2:1 side ratio");
  assert(child < (uint32_t{1} << Dim));
  detail::ForEachBlockCoordinate<Dim>(Small::BLOCK_SIZE, [&](const auto& local) {
    auto target = local;
    for (uint32_t axis = 0; axis < Dim; ++axis)
      target[axis] += ((child >> (Dim - axis - 1)) & 1u) * Small::BLOCK_SIZE;
    detail::BlockCell(output, target, std::make_index_sequence<Large::DIMENSION>{}) =
        convert(detail::BlockCell(input, local, std::make_index_sequence<Large::DIMENSION>{}));
  });
}
template<class Small, class Large, class Convert>
void SplitBlockChild(Small& output, const Large& input, uint32_t child, Convert convert) {
  constexpr uint32_t Dim = Large::DIMENSION;
  static_assert(Dim == Small::DIMENSION && Large::BLOCK_SIZE == 2 * Small::BLOCK_SIZE,
                "block split requires matching dimensions and a 2:1 side ratio");
  assert(child < (uint32_t{1} << Dim));
  detail::ForEachBlockCoordinate<Dim>(Small::BLOCK_SIZE, [&](const auto& local) {
    auto source = local;
    for (uint32_t axis = 0; axis < Dim; ++axis)
      source[axis] += ((child >> (Dim - axis - 1)) & 1u) * Small::BLOCK_SIZE;
    detail::BlockCell(output, local, std::make_index_sequence<Large::DIMENSION>{}) =
        convert(detail::BlockCell(input, source, std::make_index_sequence<Large::DIMENSION>{}));
  });
}
} // namespace veng
