#pragma once
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>

namespace veng {
struct EmptyTraversalContext {};
template<class Result, class Context = EmptyTraversalContext>
struct TreeTraversalFrame {
  std::optional<Result> result;
  Context context{};
};
struct OrderedChildSchedule {
  template<class State, class Frame, class Work, class Bypass>
  void operator()(const State&, Frame&, uint32_t count, Work work, Bypass) const {
    for (uint32_t child = 0; child < count; ++child) work(child);
  }
};

// Enter returns a result or a frame for postorder assembly. Keep sources stable
// and ensure termination. Schedules must run each slot once, synchronize shared
// data and join before returning or propagating errors.
template<class State, class Result, uint32_t Arity, class Enter, class Descend,
         class Assemble, class Schedule = OrderedChildSchedule>
class TreeStateTraversal {
  static_assert(Arity >= 2, "tree traversal requires at least two children");
 public:
  TreeStateTraversal(Enter enter, Descend descend, Assemble assemble, Schedule schedule = {})
      : enter_(std::move(enter)), descend_(std::move(descend)),
        assemble_(std::move(assemble)), schedule_(std::move(schedule)) {}
  Result Traverse(const State& state) {
    auto frame = enter_(state);
    if (frame.result) return *frame.result;
    std::array<Result, Arity> children{};
    auto work = [&](uint32_t child) -> Result& {
      children[child] = Traverse(descend_(state, frame, child));
      return children[child];
    };
    auto bypass = [&](uint32_t child, const Result& value) {
      children[child] = value;
    };
    schedule_(state, frame, Arity, work, bypass);
    return assemble_(state, frame, children);
  }
 private:
  Enter enter_; Descend descend_; Assemble assemble_; Schedule schedule_;
};
template<class State, class Result, uint32_t Arity, class Enter, class Descend,
         class Assemble, class Schedule = OrderedChildSchedule>
auto MakeTreeStateTraversal(Enter enter, Descend descend, Assemble assemble, Schedule schedule = {}) {
  return TreeStateTraversal<State, Result, Arity, Enter, Descend, Assemble, Schedule>(
      std::move(enter), std::move(descend), std::move(assemble), std::move(schedule));
}
// Pass state from front to back. Skip must fill the untouched child's slot.
template <class Pairs, class Front, class NeedsBack, class Back, class Skip,
          class Complete>
void EvaluateChildPairs(const Pairs& pairs, Front front, NeedsBack needsBack,
                        Back back, Skip skip, Complete complete) {
  for (std::size_t pair = 0; pair < pairs.size() / 2; ++pair) {
    const auto a = pairs[2 * pair], b = pairs[2 * pair + 1];
    const auto first = front(a);
    auto last = first;
    if (needsBack(first))
      last = back(b, first);
    else
      skip(b);
    complete(a, b, last);
  }
}
} // namespace veng
