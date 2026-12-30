#pragma once

#include <atomic>
#include <cstdint>
#include <exception>

namespace veng {

// Shared by pools with different object sizes. Reads are independent samples.
class MemoryUsage {
 public:
  void Add(std::uint64_t bytes) noexcept {
    const auto current = live_.fetch_add(bytes, std::memory_order_relaxed) + bytes;
    if (current < bytes) std::terminate();
    auto peak = PeakBytes();
    while (peak < current && !peak_.compare_exchange_weak(
               peak, current, std::memory_order_relaxed)) {}
  }

  void Remove(std::uint64_t bytes) noexcept {
    if (live_.fetch_sub(bytes, std::memory_order_relaxed) < bytes)
      std::terminate();
  }

  std::uint64_t LiveBytes() const noexcept {
    return live_.load(std::memory_order_relaxed);
  }

  std::uint64_t PeakBytes() const noexcept {
    return peak_.load(std::memory_order_relaxed);
  }

 private:
  std::atomic<std::uint64_t> live_{0};
  std::atomic<std::uint64_t> peak_{0};
};

}  // namespace veng
