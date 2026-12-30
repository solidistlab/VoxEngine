#pragma once
#include <array>
#include <cstddef>

namespace veng {
// Project the upper child first. A complete result skips the lower child.
// Otherwise merge upper then lower.
template <class Result, std::size_t Arity, class State, class Shortcut,
          class Terminal, class Child, class Complete, class Merge, class Build,
          class Store>
Result ProjectTreeChildPairs(const State& root, Shortcut shortcut,
                             Terminal terminal, Child child, Complete complete,
                             Merge merge, Build build, Store store) {
  const auto visit = [&](auto&& self, const State& at) -> Result {
    if (auto known = shortcut(at)) return *known;
    Result result;
    if (auto leaf = terminal(at))
      result = *leaf;
    else {
      std::array<Result, Arity> projected;
      for (std::size_t c = 0; c < Arity; ++c) {
        auto upper = self(self, child(at, c, true));
        if (!complete(upper))
          upper = merge(upper, self(self, child(at, c, false)));
        projected[c] = upper;
      }
      result = build(at, projected);
    }
    store(at, result);
    return result;
  };
  return visit(visit, root);
}
}  // namespace veng
