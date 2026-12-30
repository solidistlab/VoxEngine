#pragma once

#include <limits>
#include <optional>
#include <unordered_map>
#include "voxengine/tree/view/node_neighborhood.h"
#include "voxengine/tree/walk/state_traversal.h"

namespace veng {

struct PairedNeighborhoodStats {
  uint64_t visits = 0, builds = 0, lookups = 0, hits = 0, inserts = 0, clears = 0;
};

template<std::size_t Dim>
struct PairedNeighborhood {
  TreeNodeNeighborhood<Dim> first, second;
  uint32_t remaining;
  uint8_t firstMultiplicity = 1, secondMultiplicity = 1;
};

inline uint8_t SaturatingMultiplicity(uint8_t parent, uint8_t child) {
  if (parent <= 1) return child;
  const unsigned count = unsigned(parent) * child;
  return count > 255 ? uint8_t{255} : static_cast<uint8_t>(count);
}

// Prune before looking up a key. A missing key bypasses both lookup and
// insertion. Keys must distinguish every context that can change the output.
template<std::size_t Dim, class Prune, class CacheKey, class Hash, class Leaf,
         class Descend, class References, class Build>
NodeHandle TransformPairedNeighborhoods(
    const PairedNeighborhood<Dim>& root, Prune prune, CacheKey cacheKey,
    Hash hash, Leaf leaf, Descend descend, References references, Build build,
    PairedNeighborhoodStats& stats,
    std::size_t capacity = std::numeric_limits<std::size_t>::max()) {
  using State = PairedNeighborhood<Dim>;
  using OptionalKey = std::decay_t<decltype(cacheKey(root))>;
  using Frame = TreeTraversalFrame<NodeHandle, OptionalKey>;
  std::unordered_map<typename OptionalKey::value_type, NodeHandle, Hash> memo(0, hash);
  const auto complete = [&](const OptionalKey& key, NodeHandle result) {
    if (key) {
      if (memo.size() >= capacity) {
        memo.clear();
        ++stats.clears;
      }
      memo.emplace(*key, result);
      ++stats.inserts;
    }
    return result;
  };
  auto traversal = MakeTreeStateTraversal<State, NodeHandle, 1u << Dim>(
      [&](const State& at) -> Frame {
        ++stats.visits;
        if (auto result = prune(at)) return {*result, {}};
        OptionalKey key = capacity ? cacheKey(at) : OptionalKey{};
        if (key) {
          ++stats.lookups;
          auto found = memo.find(*key);
          if (found != memo.end()) {
            ++stats.hits;
            return {found->second, {}};
          }
        }
        if (auto result = leaf(at)) return {complete(key, *result), {}};
        if (!at.remaining) throw std::invalid_argument("paired descent below leaf level");
        return {std::nullopt, std::move(key)};
      },
      [&](const State& at, Frame&, uint32_t child) {
        auto pair = descend(at.first, at.second, child);
        constexpr auto center = TreeNodeNeighborhood<Dim>::CENTER;
        const auto counts = references(pair.first.handles[center], pair.second.handles[center]);
        return State{std::move(pair.first), std::move(pair.second), at.remaining - 1,
                     SaturatingMultiplicity(at.firstMultiplicity, counts.first),
                     SaturatingMultiplicity(at.secondMultiplicity, counts.second)};
      },
      [&](const State& at, Frame& frame, const auto& children) {
        ++stats.builds;
        return complete(frame.context, build(at, children));
      });
  return traversal.Traverse(root);
}

}  // namespace veng
