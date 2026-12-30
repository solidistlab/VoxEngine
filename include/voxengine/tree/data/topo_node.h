#pragma once

#include <array>
#include <cassert>
#include <cstdint>
#include <functional>
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/tree/data/node_header.h"

namespace veng {

/// Child handles are immutable after insertion.
template <uint32_t N, typename HeaderType = NoHeader>
class TopoNode : public HeaderMixin<HeaderType> {
  static_assert(N >= 2, "N must be >= 2");

public:
  static constexpr uint32_t ARITY = N;

  TopoNode() { m_children.fill(NodeHandle::Invalid()); }

  explicit TopoNode(const std::array<NodeHandle, N>& children) : m_children(children) {}

  NodeHandle GetChild(uint32_t i) const {
    assert(i < N);
    return m_children[i];
  }

  void SetChild(uint32_t i, NodeHandle handle) {
    assert(i < N);
    m_children[i] = handle;
  }

  const std::array<NodeHandle, N>& Children() const noexcept { return m_children; }

  /// Only children determine node identity.
  size_t Hash() const {
    size_t h = 0;
    for (uint32_t i = 0; i < N; ++i) {
      size_t child_h = std::hash<NodeHandle>{}(m_children[i]);
      h ^= child_h + 0x9e3779b9 + (h << 6) + (h >> 2);
    }
    return h;
  }

  bool operator==(const TopoNode& o) const { return m_children == o.m_children; }
  bool operator!=(const TopoNode& o) const { return !(*this == o); }

private:
  std::array<NodeHandle, N> m_children;
};

}  // namespace veng

template <uint32_t N, typename H>
struct std::hash<veng::TopoNode<N, H>> {
  size_t operator()(const veng::TopoNode<N, H>& node) const noexcept { return node.Hash(); }
};
