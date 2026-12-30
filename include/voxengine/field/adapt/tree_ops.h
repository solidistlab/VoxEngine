#pragma once
#include <cstdint>
#include <utility>


#include "voxengine/tree/ops/tree_multi_transform.h"
#include "voxengine/tree/ops/tree_import.h"

namespace veng {
// Map aligned fields by value. TreeImporter handles sparse holes and DAG reuse.
// Block metadata starts value-initialized. The caller publishes the root.
template <class Destination, class Input, class ValueOp, class FinalizeNode = DefaultMultiTreeMetadata>
NodeHandle MapSparseFieldValues(Destination& destination, const Input& input,
    NodeHandle root, ValueOp op, FinalizeNode finalize = {}) {
  static_assert(Destination::Block::TOTAL_CELLS == Input::Block::TOTAL_CELLS,
                "field blocks must have matching cell counts");
  auto importer = MakeTreeImporter(input, destination,
      [&](const typename Input::Block& source) {
        typename Destination::Block result;
        for (uint32_t i = 0; i < Destination::Block::TOTAL_CELLS; ++i)
          result[i] = op(source[i]);
        return result;
      },
      [&](const auto&, const auto& children, auto& output) {
        typename Destination::Node node;
        for (uint32_t child = 0; child < Destination::N; ++child)
          node.SetChild(child, children[child]);
        finalize(node, output);
        return node;
      });
  return importer.Import(root);
}


}  // namespace veng
