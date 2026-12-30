#pragma once

#include <array>
#include <cstdint>
#include <stdexcept>

namespace veng {

// A 3^3 window inside a 4^3 buffer. Z is the low bit and fastest axis.
inline constexpr auto kOctreeWindowSlots = [] {
  std::array<std::array<uint8_t, 27>, 8> slots{};
  for (unsigned child = 0; child < 8; ++child) {
    const unsigned base = (child >> 2) * 16 + ((child >> 1) & 1) * 4 + (child & 1);
    for (unsigned i = 0; i < 27; ++i)
      slots[child][i] = static_cast<uint8_t>(base + (i / 9) * 16 + (i / 3 % 3) * 4 + i % 3);
  }
  return slots;
}();

template<class T>
std::array<T, 27> GatherChildWindow(const std::array<T, 64>& buffer, unsigned child) {
  const auto& slots = kOctreeWindowSlots.at(child);
  std::array<T, 27> result{};
  for (unsigned i = 0; i < slots.size(); ++i) result[i] = buffer[slots[i]];
  return result;
}

template<class T, class Store>
void ScatterChildWindow(unsigned child, const std::array<T, 27>& window, Store store) {
  const auto& slots = kOctreeWindowSlots.at(child);
  for (unsigned i = 0; i < slots.size(); ++i) store(slots[i], window[i]);
}

}  // namespace veng
