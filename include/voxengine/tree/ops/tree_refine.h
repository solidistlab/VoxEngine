#pragma once

#include <array>
#include <cstdint>
#include "voxengine/tree/ops/tree_multi_transform.h"

namespace veng {

/// Intern children in order. Emit Internal before finalizing the parent.
/// The caller sets block metadata. Failure may leave unreferenced blocks.
template <typename Destination, typename Finalize = DefaultMultiTreeMetadata,
          typename Observer = IgnoreMultiTreeEvents>
NodeHandle BuildRefinedLeaf(Destination& destination,
    const std::array<typename Destination::Block, Destination::N>& blocks,
    Finalize finalize = {}, Observer observe = {}) {
  typename Destination::Node node;
  for (uint32_t child = 0; child < Destination::N; ++child)
    node.SetChild(child, destination.CreateLeaf(blocks[child]));
  observe(MultiTreeEvent::Internal);
  finalize(node, destination);
  return destination.BuildInternal(node);
}

}  // namespace veng
