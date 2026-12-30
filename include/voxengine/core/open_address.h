#pragma once
#include <cstddef>
#include <cstdint>
#include <optional>

namespace veng {
// Linear probing requires zero or a power of two slots. Any engaged result,
// including false or zero, stops probing. Exhaustion returns nullopt.
template <class Result, class Inspect>
std::optional<Result> ProbeOpenAddress(std::size_t count, uint64_t hash,
                                       Inspect inspect) {
  if (count == 0) return std::nullopt;
  const auto mask = count - 1;
  auto slot = static_cast<std::size_t>(hash) & mask;
  for (std::size_t probe = 0; probe < count; ++probe) {
    if (auto result = inspect(slot)) return result;
    slot = (slot + 1) & mask;
  }
  return std::nullopt;
}
// Allocate before mutation. Prepare sees both tables. Insert in old slot order
// without reallocating either table.
template <class Slots, class Prepare, class Occupied, class Insert>
void RehashOpenAddress(Slots& slots, std::size_t capacity, Prepare prepare,
                       Occupied occupied, Insert insert) {
  Slots replacement(capacity);
  prepare(slots, replacement);
  replacement.swap(slots);
  for (const auto& slot : replacement)
    if (occupied(slot)) insert(slot);
}
}  // namespace veng
