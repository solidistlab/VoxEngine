#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include "voxengine/core/operation_cache.h"
#include "voxengine/tree/data/nary_tree.h"

namespace veng {
namespace detail {
struct TreePairKey {
  uint32_t first, second, level;
  bool operator==(const TreePairKey& other) const noexcept {
    return first == other.first && second == other.second && level == other.level;
  }
};
struct TreePairHash {
  std::size_t operator()(const TreePairKey& key) const noexcept {
    std::size_t hash = key.first;
    hash ^= std::size_t(key.second) + 0x9e3779b9u + (hash << 6) + (hash >> 2);
    return hash ^ (std::size_t(key.level) + 0x9e3779b9u + (hash << 6) + (hash >> 2));
  }
};
}  // namespace detail

struct NoTreeShortcut {
  template <typename Tree>
  std::optional<NodeHandle> operator()(NodeHandle, NodeHandle, uint32_t, Tree&) const {
    return std::nullopt;
  }
};
struct KeepNodeMetadata {
  template <typename Node, typename Tree>
  void operator()(Node&, const Tree&) const {}
};

/// Use position-independent callbacks on aligned trees. Shortcut handles belong
/// to the first arena. Unmatched holes or levels throw unless handled. Finalize
/// metadata after children and synchronize with writers.
template <typename Tree, typename LeafTransform,
          typename FinalizeNode = KeepNodeMetadata,
          typename Shortcut = NoTreeShortcut>
std::shared_ptr<Tree> ZipTrees(const Tree& first, const Tree& second,
                               LeafTransform leafTransform,
                               FinalizeNode finalizeNode = {},
                               Shortcut shortcut = {},
                               std::size_t cacheCapacity = 65536) {
  auto output = first.ForkAppendOnly();
  OperationCache<detail::TreePairKey, NodeHandle, detail::TreePairHash> memo(cacheCapacity);
  const auto visit = [&](auto&& self, NodeHandle a, NodeHandle b, uint32_t level) -> NodeHandle {
    const detail::TreePairKey key{a.GetRaw(), b.GetRaw(), level};
    if (const auto* cached = memo.Find(key)) return *cached;
    NodeHandle result;
    if (const auto known = shortcut(a, b, level, *output)) {
      result = *known;
    } else if (!a.IsValid() && !b.IsValid()) {
      result = NodeHandle::Invalid();
    } else if (a.IsLeaf() && b.IsLeaf()) {
      const auto* left = first.GetLeafBlock(a);
      const auto* right = second.GetLeafBlock(b);
      if (!left || !right) throw std::invalid_argument("ZipTrees missing leaf payload");
      const auto block = leafTransform(*left, *right);
      result = block == *left ? a : output->CreateLeaf(block);
    } else if (a.IsInternal() && b.IsInternal()) {
      const auto* left = first.LookupNode(a);
      const auto* right = second.LookupNode(b);
      if (!left || !right) throw std::invalid_argument("ZipTrees missing internal payload");
      auto node = *left;
      bool changed = false;
      for (uint32_t child = 0; child < Tree::N; ++child) {
        const auto value = self(self, left->GetChild(child), right->GetChild(child), level + 1);
        changed |= value != left->GetChild(child);
        node.SetChild(child, value);
      }
      if (changed) {
        finalizeNode(node, *output);
        result = output->BuildInternal(node);
      } else {
        result = a;
      }
    } else {
      throw std::invalid_argument("ZipTrees requires aligned levels and matching sparse coverage");
    }
    memo.Insert(key, result);
    return result;
  };
  output->topology()->SetRoot(visit(visit, first.GetRoot(), second.GetRoot(), 0));
  return output;
}

/// The unary form follows the same metadata, sparsity and purity rules.
template <typename Tree, typename LeafTransform, typename FinalizeNode = KeepNodeMetadata>
std::shared_ptr<Tree> MapTree(const Tree& source, LeafTransform transform,
                             FinalizeNode finalizeNode = {},
                             std::size_t cacheCapacity = 65536) {
  return ZipTrees(source, source,
                  [&](const auto& block, const auto&) { return transform(block); },
                  finalizeNode, NoTreeShortcut{}, cacheCapacity);
}

}  // namespace veng
