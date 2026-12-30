#pragma once

#include <utility>
#include "voxengine/field/base/view.h"
#include "voxengine/field/adapt/tree.h"

namespace veng::api {

/// The backend controls the view's lifetime.
template <class Backend>
auto MakeField(Backend backend) {
  return FieldView<Backend>(std::move(backend));
}


/// The snapshot retains shared storage. See TreeFieldView for synchronization.
template <class Block, class Node>
auto MakeField(const SpatialTree<Block, Node>& source,
               GridMetric<Block::DIMENSION> metric,
               typename Block::ValueType outside) {
  return MakeField(TreeFieldView<Block, Node>(source, metric, std::move(outside)));
}

}  // namespace veng::api
