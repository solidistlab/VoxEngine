#pragma once

#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>

namespace veng {

/// Identifies one slot generation in an arena. Only the arena checks liveness.
struct GenHandle {
  uint32_t index = std::numeric_limits<uint32_t>::max();
  uint32_t generation = 0;

  static constexpr GenHandle Invalid() noexcept { return {}; }
  constexpr bool IsValid() const noexcept {
    return index != std::numeric_limits<uint32_t>::max();
  }
  constexpr uint32_t GetIndex() const noexcept { return index; }
  constexpr uint32_t GetGeneration() const noexcept { return generation; }
  constexpr uint64_t GetRaw() const noexcept {
    return (static_cast<uint64_t>(generation) << 32u) | index;
  }
  constexpr bool operator==(const GenHandle& other) const noexcept {
    return index == other.index && generation == other.generation;
  }
  constexpr bool operator!=(const GenHandle& other) const noexcept {
    return !(*this == other);
  }
};

struct GenHandleHash {
  std::size_t operator()(GenHandle handle) const noexcept {
    return std::hash<uint64_t>{}(handle.GetRaw());
  }
};

}  // namespace veng

template <>
struct std::hash<veng::GenHandle> : veng::GenHandleHash {};
