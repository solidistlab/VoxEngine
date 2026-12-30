#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <utility>
#include <vector>

#include "voxengine/tree/data/node_handle.h"

namespace veng {

// Reserve a slot before descending. Register its children on the way back up.
template <class Input, std::size_t Arity, class Handle = NodeHandle>
class TreeBuildPlan {
  static_assert(Arity > 0);
  static constexpr uint32_t kReady = (std::numeric_limits<uint32_t>::max)();

public:
  struct Ref {
    static Ref Ready(Handle value) { return {value, kReady}; }
    static Ref Pending(uint32_t index) {
      if (index == kReady) throw std::out_of_range("invalid plan index");
      return {Handle{}, index};
    }

    Handle handle{};
    uint32_t index = kReady;
  };
  using Children = std::array<Ref, Arity>;

  void Clear() {
    slots_.clear();
    leaves_.clear();
    order_.clear();
    for (auto& level : branches_) level.second.clear();
  }

  void Reserve(std::size_t count) { slots_.reserve(count); }

  uint32_t ReserveNode() {
    if (slots_.size() >= kReady) throw std::length_error("tree plan too large");
    slots_.emplace_back();
    return static_cast<uint32_t>(slots_.size() - 1);
  }

  void SetLeaf(uint32_t index, Input input) {
    auto& slot = Unassigned(index);
    leaves_.push_back({index, std::move(input)});
    order_.push_back(static_cast<uint32_t>(leaves_.size() - 1));
    slot.state = State::Leaf;
  }

  // Equal levels retain registration order. A single level gives postorder.
  void SetChildren(uint32_t index, const Children& children, uint32_t level = 0) {
    auto& slot = Unassigned(index);
    branches_[level].push_back({index, children});
    slot.state = State::Branch;
  }

  std::size_t LeafCount() const noexcept { return leaves_.size(); }

  template <class Less>
  void SortLeaves(Less less) {
    std::stable_sort(order_.begin(), order_.end(), [&](uint32_t a, uint32_t b) {
      return less(leaves_[a].input, leaves_[b].input);
    });
  }

  const Input& Leaf(std::size_t i) const { return leaves_[order_.at(i)].input; }

  void CommitLeaf(std::size_t i, Handle result) {
    auto& slot = slots_[leaves_[order_.at(i)].index];
    if (slot.state != State::Leaf) throw std::logic_error("leaf already committed");
    slot.result = result;
    slot.state = State::Ready;
  }

  template <class Build>
  Handle Assemble(Ref root, Build build) {
    for (const auto& level : branches_) {
      for (const auto& task : level.second) {
        auto& slot = slots_[task.index];
        if (slot.state == State::Ready) continue;
        std::array<Handle, Arity> children{};
        for (std::size_t c = 0; c < Arity; ++c)
          children[c] = Resolve(task.children[c]);
        slot.result = build(children);
        slot.state = State::Ready;
      }
    }
    return Resolve(root);
  }

private:
  enum class State { Empty, Leaf, Branch, Ready };
  struct Slot {
    Handle result{};
    State state = State::Empty;
  };
  struct LeafTask {
    uint32_t index;
    Input input;
  };
  struct Branch {
    uint32_t index;
    Children children;
  };

  Slot& Unassigned(uint32_t index) {
    auto& slot = slots_.at(index);
    if (slot.state != State::Empty) throw std::logic_error("duplicate plan node");
    return slot;
  }

  Handle Resolve(Ref ref) const {
    if (ref.index == kReady) return ref.handle;
    const auto& slot = slots_.at(ref.index);
    if (slot.state != State::Ready) throw std::logic_error("unresolved plan node");
    return slot.result;
  }

  std::vector<Slot> slots_;
  std::vector<LeafTask> leaves_;
  std::vector<uint32_t> order_;
  std::map<uint32_t, std::vector<Branch>> branches_;
};

}  // namespace veng
