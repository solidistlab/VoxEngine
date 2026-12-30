#pragma once

#include <array>
#include <memory>
#include <stdexcept>
#include "voxengine/tree/ops/sparse_tree_paths.h"
#include "voxengine/tree/ops/tree_import.h"
#include "voxengine/tree/ops/tree_transform.h"

namespace veng {

/// Any non-null prefix activates the path. Visit children in order and return
/// destination handles. Position-dependent edits require occurrence-specific keys.
template <typename Source, typename Destination, typename Context,
          typename Untouched, typename Leaf, typename Descend, typename Node,
          typename Missing = RejectMissingTreePayload, typename Paths = SparseTreePaths<Source::N>>
NodeHandle RewriteTreePaths(const Source& source, Destination& destination,
    NodeHandle root, const Paths* paths, Context context,
    Untouched untouched, Leaf leaf, Descend descend, Node node, Missing missing = {}) {
  static_assert(Source::N == Destination::N);
  const auto visit = [&](auto&& self, NodeHandle handle,
                         const Paths* selected,
                         const Context& position) -> NodeHandle {
    if (!handle.IsValid()) {
      return selected && selected->HasPaths() ? missing(handle) : NodeHandle::Invalid();
    }
    if (!selected) return untouched(handle, position);
    if (handle.IsLeaf()) {
      const auto* block = source.GetLeafBlock(handle);
      return block ? leaf(*block, handle, position, *selected) : missing(handle);
    }
    const auto* old = source.LookupNode(handle);
    if (!old) return missing(handle);
    std::array<NodeHandle, Source::N> children{};
    for (uint32_t child = 0; child < Source::N; ++child) {
      const auto childContext = descend(position, child);
      children[child] = self(self, old->GetChild(child), selected->children[child].get(), childContext);
    }
    return node(*old, handle, children, position, *selected, destination);
  };
  return visit(visit, root, paths, context);
}

/// Mark existing leaves exactly. Reuse unmarked handles and finalize changed
/// ancestors. Keep the selection and shared payloads unchanged. Synchronize
/// writers externally. A failed patch publishes no root.
template <typename Tree, typename LeafTransform, typename FinalizeNode = KeepNodeMetadata>
std::shared_ptr<Tree> PatchTree(const Tree& source, const SparseTreePaths<Tree::N>& paths,
                                LeafTransform transform, FinalizeNode finalizeNode = {}) {
  auto result = source.ForkAppendOnly();
  if (!paths.HasPaths()) return result;
  const auto root = RewriteTreePaths(source, *result, source.GetRoot(), &paths, 0u,
      [](NodeHandle handle, uint32_t) { return handle; },
      [&](const auto& block, NodeHandle handle, uint32_t, const auto& selected) {
        if (!selected.SelectedHere() || selected.HasChildren())
          throw std::invalid_argument("patch path continues below an existing leaf");
        const auto changed = transform(block, selected);
        return changed == block ? handle : result->CreateLeaf(changed);
      },
      [](uint32_t depth, uint32_t) { return depth + 1; },
      [&](const auto& old, NodeHandle handle, const auto& children, uint32_t,
          const auto& selected, auto& output) {
        if (selected.SelectedHere()) throw std::invalid_argument("patch path ends at an internal node");
        bool changed = false;
        auto next = old;
        for (uint32_t child = 0; child < Tree::N; ++child) {
          changed |= children[child] != old.GetChild(child);
          next.SetChild(child, children[child]);
        }
        if (!changed) return handle;
        finalizeNode(next, output);
        return output.BuildInternal(next);
      });
  result->topology()->SetRoot(root);
  return result;
}

}  // namespace veng
