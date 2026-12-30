#pragma once

#include <limits>
#include <stdexcept>
#include <type_traits>

namespace veng {

template <class Int>
struct GridIndex {
  Int block;
  Int local;
};

// Floor division with a nonnegative remainder, including the minimum index.
template <class Index, class Width>
constexpr auto SplitGridIndex(Index index, Width width) {
  static_assert(std::is_integral_v<Index> && std::is_signed_v<Index>);
  static_assert(std::is_integral_v<Width> && std::is_signed_v<Width>);
  using Int = std::common_type_t<Index, Width, int>;
  if (width <= 0) throw std::invalid_argument("nonpositive grid width");
  if (index < 0) {
    const Int offset = -(static_cast<Int>(index) + 1);
    return GridIndex<Int>{-1 - offset / width, width - 1 - offset % width};
  }
  return GridIndex<Int>{index / width, index % width};
}

template <class Index, class Width>
constexpr auto FloorDiv(Index index, Width width) {
  return SplitGridIndex(index, width).block;
}

template <class Index, class Width>
constexpr auto CeilDiv(Index index, Width width) {
  const auto split = SplitGridIndex(index, width);
  return split.block + (split.local != 0);
}

template <class Index, class Width>
constexpr auto AlignDown(Index index, Width width) {
  using Int = std::common_type_t<Index, Width, int>;
  const Int local = SplitGridIndex(index, width).local;
  if (index < (std::numeric_limits<Int>::min)() + local)
    throw std::overflow_error("grid alignment underflow");
  return index - local;
}

template <class Index, class Width>
constexpr auto AlignUp(Index index, Width width) {
  using Int = std::common_type_t<Index, Width, int>;
  const Int local = SplitGridIndex(index, width).local;
  const Int adjustment = local == 0 ? 0 : width - local;
  if (index > (std::numeric_limits<Int>::max)() - adjustment)
    throw std::overflow_error("grid alignment overflow");
  return index + adjustment;
}

template <class Int>
struct GridBlockRange {
  Int begin;
  Int end;
};

// Both intervals are half-open. Empty intervals touch no blocks.
template <class Begin, class End, class Width>
constexpr auto BlockRange(Begin begin, End end, Width width) {
  using Int = std::common_type_t<Begin, End, Width, int>;
  static_assert(std::is_integral_v<Begin> && std::is_signed_v<Begin>);
  static_assert(std::is_integral_v<End> && std::is_signed_v<End>);
  if (end < begin) throw std::invalid_argument("reversed grid interval");
  const auto first = FloorDiv(static_cast<Int>(begin), width);
  return GridBlockRange<Int>{first, begin == end ? first : CeilDiv(static_cast<Int>(end), width)};
}

}  // namespace veng
