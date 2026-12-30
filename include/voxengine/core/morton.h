#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>

namespace veng {

// The first axis contributes the high bit of each interleaved group.
template <std::size_t Dim, unsigned Bits = 64 / Dim>
constexpr std::uint64_t MortonEncode(const std::array<std::uint32_t, Dim>& point) {
  static_assert(Dim == 2 || Dim == 3);
  static_assert(Bits > 0 && Bits <= 64 / Dim);
  for (auto x : point)
    if (x >= (std::uint64_t{1} << Bits))
      throw std::out_of_range("Morton coordinate out of range");

  std::uint64_t key = 0;
  for (unsigned bit = Bits; bit-- > 0;)
    for (auto x : point)
      key = (key << 1) | ((x >> bit) & 1u);
  return key;
}

template <std::size_t Dim, unsigned Bits = 64 / Dim>
constexpr std::array<std::uint32_t, Dim> MortonDecode(std::uint64_t key) {
  static_assert(Dim == 2 || Dim == 3);
  static_assert(Bits > 0 && Bits <= 64 / Dim);
  std::array<std::uint32_t, Dim> point{};
  for (unsigned bit = 0; bit < Bits; ++bit) {
    for (std::size_t axis = Dim; axis-- > 0;) {
      point[axis] |= static_cast<std::uint32_t>(key & 1u) << bit;
      key >>= 1;
    }
  }
  if (key != 0) throw std::out_of_range("Morton key out of range");
  return point;
}

// Bias signed coordinates before reversing selected axes.
template <std::size_t Dim, unsigned Bits = 64 / Dim>
constexpr std::uint64_t DirectedMortonKey(
    const std::array<std::int32_t, Dim>& point, const std::array<bool, Dim>& reverse) {
  static_assert(Dim == 2 || Dim == 3);
  static_assert(Bits > 0 && Bits <= 64 / Dim);
  constexpr auto bias = std::int64_t{1} << (Bits - 1);
  std::array<std::uint32_t, Dim> encoded{};
  for (std::size_t axis = 0; axis < Dim; ++axis) {
    const auto x = point[axis] + bias;
    if (x < 0 || x >= 2 * bias) throw std::out_of_range("signed Morton coordinate out of range");
    encoded[axis] = static_cast<std::uint32_t>(reverse[axis] ? 2 * bias - 1 - x : x);
  }
  return MortonEncode<Dim, Bits>(encoded);
}

}  // namespace veng
