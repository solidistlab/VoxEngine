#pragma once
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace veng {
// Keep each state valid through child visits. Policies must ensure termination.
template <class State, class Result, class Policy>
class RecursiveTreeDriver {
 public:
  explicit RecursiveTreeDriver(Policy policy) : policy_(std::move(policy)) {}
  class Children {
   public:
    explicit Children(RecursiveTreeDriver& owner) : owner_(owner) {}
    // State is borrowed. Synchronize and join child work before returning or throwing.
    Result Descend(const State& state) { return owner_.Traverse(state); }

    // Keep child counts distinct from continuation predicates.
    template <
        class Count, class Work,
        std::enable_if_t<std::is_same_v<std::decay_t<Count>, bool>, int> = 0>
    void ForEach(Count, Work) = delete;
    template <
        class Count, class Derive, class Accept,
        std::enable_if_t<std::is_same_v<std::decay_t<Count>, bool>, int> = 0>
    void ForEach(Count, Derive, Accept) = delete;
    template <
        class Count, class Work, class Schedule,
        std::enable_if_t<std::is_same_v<std::decay_t<Count>, bool>, int> = 0>
    void Scheduled(Count, Work, Schedule) = delete;
    template <
        class Count, class Derive, class Accept, class Schedule,
        std::enable_if_t<std::is_same_v<std::decay_t<Count>, bool>, int> = 0>
    void Scheduled(Count, Derive, Accept, Schedule) = delete;
    // Return false to stop the ordered scan.
    template <class Work>
    void ForEach(std::size_t count, Work work) {
      CheckCount(count);
      for (uint32_t slot = 0; slot < count; ++slot) {
        auto descend = [&](const State& state) -> Result {
          return owner_.Traverse(state);
        };
        if constexpr (std::is_void_v<decltype(work(slot, descend))>)
          work(slot, descend);
        else if (!work(slot, descend))
          break;
      }
    }
    template <class Work, class Schedule>
    void Scheduled(std::size_t count, Work work, Schedule schedule) {
      CheckCount(count);
      schedule(static_cast<uint32_t>(count), [&](uint32_t slot) {
        auto descend = [&](const State& state) -> Result {
          return owner_.Traverse(state);
        };
        work(slot, descend);
      });
    }
    // Derive before each child, then Accept. A false result stops the scan.
    template <class Derive, class Accept>
    void ForEach(std::size_t count, Derive derive, Accept accept) {
      CheckCount(count);
      for (uint32_t slot = 0; slot < count; ++slot) {
        if constexpr (std::is_void_v<Result>) {
          owner_.Traverse(derive(slot));
          if constexpr (std::is_void_v<decltype(accept(slot))>)
            accept(slot);
          else if (!accept(slot))
            break;
        } else {
          auto value = owner_.Traverse(derive(slot));
          if constexpr (std::is_void_v<decltype(accept(slot, value))>)
            accept(slot, value);
          else if (!accept(slot, value))
            break;
        }
      }
    }
    // Run each slot once and join even on failure. Synchronize shared state.
    template <class Derive, class Accept, class Schedule>
    void Scheduled(std::size_t count, Derive derive, Accept accept,
                   Schedule schedule) {
      CheckCount(count);
      schedule(static_cast<uint32_t>(count), [&](uint32_t slot) {
        if constexpr (std::is_void_v<Result>) {
          owner_.Traverse(derive(slot));
          accept(slot);
        } else {
          auto value = owner_.Traverse(derive(slot));
          accept(slot, value);
        }
      });
    }

   private:
    static void CheckCount(std::size_t count) {
      if (count > (std::numeric_limits<uint32_t>::max)())
        throw std::length_error("tree child count exceeds uint32_t");
    }
    RecursiveTreeDriver& owner_;
  };
  Result Traverse(const State& state) {
    Children children(*this);
    return policy_(state, children);
  }

 private:
  Policy policy_;
};
template <class State, class Result, class Policy>
auto MakeRecursiveTreeDriver(Policy policy) {
  return RecursiveTreeDriver<State, Result, Policy>(std::move(policy));
}
}  // namespace veng
