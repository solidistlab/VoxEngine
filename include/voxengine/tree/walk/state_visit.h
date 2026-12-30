#pragma once
#include <cstdint>
#include <utility>
namespace veng {
// Pop before calling Step. False or an exception leaves pending work intact.
template <class Worklist, class Step>
bool VisitLifoTreeStates(Worklist& pending, Step step) {
  while (!pending.empty()) {
    const auto state = pending.back();
    pending.pop_back();
    if (!step(state)) return false;
  }
  return true;
}

// Push in slot order to visit siblings in reverse. Keep frames valid through
// discovery. The caller tracks visits. Pending work and marks survive exceptions.
template <uint32_t Arity, class Worklist, class Enter, class Discover>
void VisitLifoTreeStates(Worklist& pending, Enter enter, Discover discover) {
  while (!pending.empty()) {
    const auto state = pending.back();
    pending.pop_back();
    auto frame = enter(state);
    if (!frame) continue;
    for (uint32_t slot = 0; slot < Arity; ++slot)
      if (auto child = discover(state, frame, slot)) pending.push_back(*child);
  }
}

// Complete each child in order before starting the next.
template <uint32_t Arity, class State, class Enter, class Descend>
void VisitTreeStates(const State& root, Enter enter, Descend descend) {
  const auto visit = [&](auto&& self, const State& state) -> void {
    auto frame = enter(state);
    if (!frame) return;
    for (uint32_t child = 0; child < Arity; ++child)
      self(self, descend(state, frame, child));
  };
  visit(visit, root);
}
// Count before visiting. A nonzero slot marks an expanded payload.
template <uint32_t Arity, class Handle, class Count, class Slot, class Enter,
          class Child>
void CountTreeReferences(const Handle& root, Count limit, Slot slot,
                         Enter enter, Child child) {
  const auto walk = [&](auto&& self, const Handle& handle) -> void {
    auto* count = slot(handle);
    if (!count) return;
    if (*count) {
      if (*count < limit) ++*count;
      return;
    }
    *count = Count{1};
    auto context = enter(handle);
    if (!context) return;
    for (uint32_t c = 0; c < Arity; ++c) self(self, child(handle, context, c));
  };
  walk(walk, root);
}
}  // namespace veng
