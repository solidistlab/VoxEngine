#pragma once

#include <cstdint>
#include <utility>
#include "voxengine/solver/adapt.h"

namespace veng::api {

// Finish each direction before starting the next. Return false to stop.
template <class Index, class Step>
void SweepDirections(Index first, Index end, Step step) {
  for (Index index = first; index < end; ++index)
    if (!step(index)) break;
}

// Finish evaluation, publication and reduction before observing or testing convergence.
template <class State, class Step, class Observe, class Converged>
State Sweep(State state, uint32_t first, uint32_t end, Step sweep, Observe observe,
            Converged converged) {
  for (uint32_t index = first; index < end; ++index) {
    auto next = sweep(state, index);
    state = std::move(next.first);
    observe(state, next.second, index);
    if (converged(next.second)) break;
  }
  return state;
}

// Retry before counting rejections. Callbacks must terminate retries.
// Keep accepted data for the caller to commit in stage two.
template <class Selection, class Attempt, class Accept, class Classify, class Retry, class Rejected>
auto AdaptiveStep(Selection selection, Attempt attempt, Accept accept, Classify classify, Retry retry,
                  Rejected rejected) {
  using Value = decltype(attempt(selection));
  uint32_t count = 0;
  for (;;) {
    auto value = attempt(selection);
    const bool accepted = accept(selection, value);
    const auto disposition = classify(accepted, count);
    if (accepted)
      return AdaptiveFieldAttempt<Value, Selection>{std::move(value), selection, disposition, count,
                                                    true};
    selection = retry(value);
    ++count;
    rejected(count);
    if (disposition != Rk2AttemptDisposition::Retry)
      return AdaptiveFieldAttempt<Value, Selection>{std::move(value), selection, disposition, count,
                                                    false};
  }
}

}  // namespace veng::api
