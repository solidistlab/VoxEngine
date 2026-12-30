#pragma once

#include <cstdint>
#include <functional>
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/tree/data/topo_node.h"

namespace veng {

template <typename BlockType>
class TreeVisitor {
public:
  static constexpr uint32_t N = (BlockType::DIMENSION == 2)   ? 4
                                : (BlockType::DIMENSION == 3) ? 8
                                                              : 16;

  virtual ~TreeVisitor() = default;

  /// Return false to skip children.
  virtual bool VisitInternal(NodeHandle handle, const TopoNode<N>& node, uint32_t level) = 0;

  virtual void VisitLeaf(NodeHandle handle, const BlockType& block, uint32_t level) = 0;
};

}  // namespace veng
