#pragma once
#include <cstdint>
#include <tuple>
#include <type_traits>
#include <utility>

#include "voxengine/tree/walk/state_traversal.h"

namespace veng {
// Terminals skip Finish. Otherwise accumulate in child order, then call Finish
// once even on early exit. Keep sources stable and ensure descent terminates.
template <class State, class Result, uint32_t Arity, class Enter, class Descend,
          class Accumulate, class Finish>
class OrderedStateFold {
 public:
  OrderedStateFold(Enter enter, Descend descend, Accumulate accumulate,
                   Finish finish)
      : enter_(std::move(enter)),
        descend_(std::move(descend)),
        accumulate_(std::move(accumulate)),
        finish_(std::move(finish)) {}
  Result Fold(const State& state) {
    auto frame = enter_(state);
    if (frame.result) return *frame.result;
    for (uint32_t child = 0; child < Arity; ++child) {
      auto result = Fold(descend_(state, frame, child));
      if (!accumulate_(state, frame, child, std::move(result))) break;
    }
    return finish_(state, frame);
  }

 private:
  Enter enter_;
  Descend descend_;
  Accumulate accumulate_;
  Finish finish_;
};
template <class State, class Result, uint32_t Arity, class Enter, class Descend,
          class Accumulate, class Finish>
auto MakeOrderedStateFold(Enter enter, Descend descend, Accumulate accumulate,
                          Finish finish) {
  return OrderedStateFold<State, Result, Arity, Enter, Descend, Accumulate,
                          Finish>(std::move(enter), std::move(descend),
                                  std::move(accumulate), std::move(finish));
}
// Derive lazy children just before descent. Stop skips remaining children.
// Store only new results. The caller owns the cache and rejects cycles.
template <class Result, uint32_t Arity, class State, class Shortcut,
          class Terminal, class Children, class Combine, class Stop,
          class Store>
Result ReduceDagExternalMemo(const State& root, Shortcut shortcut,
                             Terminal terminal, Children children,
                             Result identity, Combine combine, Stop stop,
                             Store store) {
  const auto visit = [&](auto&& self, const State& at) -> Result {
    if (auto known = shortcut(at)) return *known;
    Result result;
    if (auto leaf = terminal(at))
      result = *leaf;
    else {
      result = identity;
      if constexpr (std::is_invocable_v<Children, const State&, uint32_t>) {
        for (uint32_t child = 0; child < Arity; ++child) {
          result = combine(result, self(self, children(at, child)));
          if (stop(result)) break;
        }
      } else {
        const auto next = children(at);
        static_assert(std::tuple_size<decltype(next)>::value == Arity,
                      "reduction arity mismatch");
        for (uint32_t child = 0; child < Arity; ++child) {
          result = combine(result, self(self, next[child]));
          if (stop(result)) break;
        }
      }
    }
    store(at, result);
    return result;
  };
  return visit(visit, root);
}
}  // namespace veng
