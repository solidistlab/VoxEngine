#include "voxengine/core/memory_usage.h"

#include <atomic>
#include <stdexcept>
#include <thread>
#include <vector>

int main() {
  veng::MemoryUsage usage;
  auto check = [&](std::uint64_t live, std::uint64_t peak) {
    if (usage.LiveBytes() != live || usage.PeakBytes() != peak)
      throw std::runtime_error("unexpected memory usage");
  };
  check(0, 0);
  usage.Add(16);
  usage.Add(128);
  usage.Remove(16);
  check(128, 144);

  constexpr unsigned count = 8;
  std::atomic<unsigned> ready{0};
  std::vector<std::thread> threads;
  for (unsigned i = 1; i <= count; ++i) {
    threads.emplace_back([&, i] {
      const auto bytes = 32u * i;
      usage.Add(bytes);
      ++ready;
      while (ready.load() != count) std::this_thread::yield();
      usage.Remove(bytes);
    });
  }
  for (auto& thread : threads) thread.join();
  constexpr auto peak = 128 + 32 * count * (count + 1) / 2;
  check(128, peak);
  usage.Remove(128);
  usage.Add(64);
  usage.Remove(64);
  check(0, peak);
}
