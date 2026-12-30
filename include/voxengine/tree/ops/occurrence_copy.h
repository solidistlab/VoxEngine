#pragma once
#include <cstdint>

namespace veng {
// Copy from the first shared node through the leaf. Depth zero is exclusive.
// Clones own edge counts. ReplaceBoundary publishes once on success.
// The caller handles rollback of partial clones.
template <class References, class CloneLeaf, class CloneParent,
          class ReplaceBoundary>
bool CopySharedOccurrenceSuffix(uint32_t leafDepth, References references,
                                CloneLeaf cloneLeaf, CloneParent cloneParent,
                                ReplaceBoundary replaceBoundary) {
  uint32_t first = leafDepth + 1;
  for (uint32_t depth = 1; depth <= leafDepth; ++depth)
    if (references(depth) > 1) {
      first = depth;
      break;
    }
  if (first > leafDepth) return false;
  auto child = cloneLeaf();
  for (uint32_t depth = leafDepth; depth > first;) {
    --depth;
    child = cloneParent(depth, child);
  }
  replaceBoundary(first - 1, child);
  return true;
}
}  // namespace veng
