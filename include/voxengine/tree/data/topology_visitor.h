#pragma once

#include <cstdint>
#include <functional>
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/tree/data/topo_node.h"

namespace veng {

template <uint32_t N>
class TopologyVisitor {
public:
  virtual ~TopologyVisitor() = default;

  /// Return false to skip children.
  virtual bool VisitInternal(NodeHandle handle, const TopoNode<N>& node, uint32_t level) = 0;

  virtual void VisitLeaf(NodeHandle handle, uint32_t level) = 0;
};

}  // namespace veng
