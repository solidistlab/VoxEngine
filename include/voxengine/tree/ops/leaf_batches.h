#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <exception>
#include <stdexcept>
#include <type_traits>

namespace veng {

struct LeafBatchOptions {
  std::size_t batchSize;
  std::size_t chunkSize;
  std::size_t workerLimit;
};

struct LeafBatchTiming {
  double evaluateMilliseconds = 0;
  double commitMilliseconds = 0;
};

// Schedule must join all workers. Each batch commits in plan order only after
// every evaluation succeeds. Earlier commits survive a later failure.
template <class Scratch = void, class Plan, class Schedule, class Evaluate,
          class Commit>
void EvaluateLeafBatches(Plan& plan, LeafBatchOptions options, Schedule schedule,
                         Evaluate evaluate, Commit commit,
                         LeafBatchTiming* timing = nullptr) {
  using Clock = std::chrono::steady_clock;
  using Milliseconds = std::chrono::duration<double, std::milli>;
  if (!options.batchSize || !options.chunkSize || !options.workerLimit)
    throw std::invalid_argument("zero leaf batch parameter");

  for (std::size_t first = 0; first < plan.LeafCount();) {
    const auto count = (std::min)(options.batchSize, plan.LeafCount() - first);
    const auto chunks = 1 + (count - 1) / options.chunkSize;
    std::atomic<std::size_t> next{0};
    std::atomic<bool> failed{false};
    std::exception_ptr failure;
    const auto worker = [&] {
      try {
        struct Empty {};
        [[maybe_unused]] std::conditional_t<std::is_void_v<Scratch>, Empty,
                                             Scratch> scratch{};
        while (!failed.load(std::memory_order_relaxed)) {
          const auto chunk = next.fetch_add(1, std::memory_order_relaxed);
          if (chunk >= chunks) break;
          const auto begin = chunk * options.chunkSize;
          const auto end = begin + (std::min)(options.chunkSize, count - begin);
          for (auto local = begin; local < end; ++local) {
            const auto& input = plan.Leaf(first + local);
            if constexpr (std::is_void_v<Scratch>)
              evaluate(input, local);
            else
              evaluate(input, local, scratch);
          }
        }
      } catch (...) {
        if (!failed.exchange(true, std::memory_order_relaxed))
          failure = std::current_exception();
      }
    };
    const auto start = timing ? Clock::now() : Clock::time_point{};
    schedule((std::min)(options.workerLimit, chunks), worker);
    if (failure) std::rethrow_exception(failure);
    const auto evaluated = timing ? Clock::now() : Clock::time_point{};
    for (std::size_t local = 0; local < count; ++local) {
      const auto index = first + local;
      plan.CommitLeaf(index, commit(plan.Leaf(index), local));
    }
    if (timing) {
      timing->evaluateMilliseconds += Milliseconds(evaluated - start).count();
      timing->commitMilliseconds += Milliseconds(Clock::now() - evaluated).count();
    }
    first += count;
  }
}

}  // namespace veng
