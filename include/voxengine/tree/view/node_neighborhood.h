#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/tree/view/block_neighborhood.h"

namespace veng {

/// Borrowed 3^Dim window, last axis fastest. Axis zero uses the high child bit.
template <std::size_t Dim>
struct TreeNodeNeighborhood {
  static_assert(Dim == 2 || Dim == 3);
  static constexpr std::size_t COUNT = NeighborhoodBlockCount(Dim);
  static constexpr std::size_t CENTER = COUNT / 2;
  std::array<NodeHandle, COUNT> handles{};

  template <typename... Coordinate>
  static constexpr uint32_t Index(Coordinate... coordinate) {
    static_assert(sizeof...(Coordinate) == Dim);
    const std::array<uint32_t, Dim> axes{static_cast<uint32_t>(coordinate)...};
    uint32_t result = 0;
    for (auto axis : axes) result = result * 3u + axis;
    return result;
  }
};

struct RejectEarlyNeighborhoodLeaf {
  NodeHandle operator()(NodeHandle, uint32_t) const {
    throw std::runtime_error("neighborhood descent encountered an early leaf");
  }
};
struct RejectMissingNeighborhoodNode {
  NodeHandle operator()(NodeHandle, uint32_t) const {
    throw std::runtime_error("neighborhood descent encountered a missing node");
  }
};
struct SkipMissingNeighborhoodNode {
  NodeHandle operator()(NodeHandle, uint32_t) const noexcept { return NodeHandle::Invalid(); }
};

template <std::size_t Dim>
struct NeighborhoodChildLookup {
  std::array<uint8_t, TreeNodeNeighborhood<Dim>::COUNT> parent{};
  std::array<uint8_t, TreeNodeNeighborhood<Dim>::COUNT> child{};
  std::array<uint8_t, TreeNodeNeighborhood<Dim>::COUNT> parentGroup{};
  std::array<uint8_t, 1u << Dim> uniqueParents{};
};

/// Indexed by center child, then window slot. Groups follow first parent use.
template <std::size_t Dim>
inline constexpr auto kNeighborhoodChildLookups = [] {
  std::array<NeighborhoodChildLookup<Dim>, 1u << Dim> result{};
  for (std::size_t child = 0; child < result.size(); ++child) {
    auto& lookup = result[child];
    uint8_t count = 0;
    for (std::size_t slot = 0; slot < lookup.parent.size(); ++slot) {
      std::size_t parent = 0, selected = 0;
      std::size_t rest = slot;
      std::size_t stride = 1;
      for (std::size_t bit = 0; bit < Dim; ++bit) {
        const auto coordinate = ((child >> bit) & 1u) + rest % 3 + 1;
        parent += (coordinate / 2) * stride;
        selected |= (coordinate % 2) << bit;
        stride *= 3;
        rest /= 3;
      }
      lookup.parent[slot] = static_cast<uint8_t>(parent);
      lookup.child[slot] = static_cast<uint8_t>(selected);
      uint8_t group = 0;
      while (group < count && lookup.uniqueParents[group] != parent) ++group;
      if (group == count) lookup.uniqueParents[count++] = static_cast<uint8_t>(parent);
      lookup.parentGroup[slot] = group;
    }
  }
  return result;
}();

// Resolve each slot once and reuse the borrowed values across sibling visits.
// The caller keeps the backing tree stable for the lifetime of the result.
template<std::size_t Dim, class Parent, class Resolve>
auto PrepareNodeNeighborhood(const Parent& parent, Resolve resolve) {
  using Value = std::decay_t<decltype(resolve(parent[0]))>;
  std::array<Value, TreeNodeNeighborhood<Dim>::COUNT> prepared{};
  for (std::size_t i = 0; i < prepared.size(); ++i) prepared[i] = resolve(parent[i]);
  return prepared;
}

// Gate output slots independently from the mapped parent. Disabled slots
// retain their initial value. Select can substitute a center snapshot.
template<std::size_t Dim, class Prepared, class Enabled, class Select, class Output>
void DescendPreparedNeighborhood(const Prepared& prepared, uint32_t child,
                                 Enabled enabled, Select select, Output& out) {
  const auto& lookup = kNeighborhoodChildLookups<Dim>.at(child);
  for (std::size_t i = 0; i < lookup.parent.size(); ++i) {
    if (!enabled(i)) continue;
    const auto p = lookup.parent[i];
    out[i] = select(prepared[p], p, lookup.child[i]);
  }
}

// A single child needs at most 2^Dim distinct parent slots.
template<std::size_t Dim, class Parent, class Resolve, class Enabled, class Select, class Output>
void DescendGroupedNeighborhood(const Parent& parent, uint32_t child, Resolve resolve,
                                Enabled enabled, Select select, Output& out) {
  const auto& lookup = kNeighborhoodChildLookups<Dim>.at(child);
  using Value = std::decay_t<decltype(resolve(parent[0]))>;
  std::array<Value, 1u << Dim> nodes{};
  std::array<bool, 1u << Dim> ready{};
  for (std::size_t i = 0; i < lookup.parent.size(); ++i) {
    if (!enabled(i)) continue;
    const auto group = lookup.parentGroup[i];
    if (!ready[group]) {
      nodes[group] = resolve(parent[lookup.uniqueParents[group]]);
      ready[group] = true;
    }
    out[i] = select(nodes[group], lookup.parent[i], lookup.child[i]);
  }
}

/// Invalid parents stay invalid. Early leaves and missing nodes fail by default.
/// Policies must return handles in the same stable arena.
template <std::size_t Dim, typename Tree, typename EarlyLeaf = RejectEarlyNeighborhoodLeaf,
          typename MissingNode = RejectMissingNeighborhoodNode>
TreeNodeNeighborhood<Dim> DescendNodeNeighborhood(
    const Tree& tree, const TreeNodeNeighborhood<Dim>& parent, uint32_t child,
    EarlyLeaf earlyLeaf = {}, MissingNode missing = {}) {
  static_assert(Tree::N == (1u << Dim), "neighborhood dimension must match tree arity");
  if (child >= Tree::N) throw std::invalid_argument("neighborhood child index out of range");
  const auto& lookup = kNeighborhoodChildLookups<Dim>[child];
  TreeNodeNeighborhood<Dim> result;
  for (std::size_t slot = 0; slot < result.COUNT; ++slot) {
    const auto handle = parent.handles[lookup.parent[slot]];
    const auto selected = lookup.child[slot];
    if (handle.IsLeaf()) {
      result.handles[slot] = earlyLeaf(handle, selected);
    } else if (handle.IsInternal()) {
      const auto* node = tree.LookupNode(handle);
      result.handles[slot] = node ? node->GetChild(selected) : missing(handle, selected);
    }
  }
  return result;
}

}  // namespace veng
