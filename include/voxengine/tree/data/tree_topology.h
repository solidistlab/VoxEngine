#pragma once

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <queue>
#include <memory>
#include <unordered_map>
#include <vector>
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/core/storage.h"
#include "voxengine/tree/data/topo_node.h"

namespace veng {

/// Start without a synthetic root for deferred publication.
struct EmptyTreeTopologyTag {};

/// Interns internal nodes by child handles and tracks subtree heights.
template <uint32_t N, typename InternalNodeType = TopoNode<N>>
class TreeTopology {
public:
  static constexpr uint32_t ARITY = N;
  static_assert(InternalNodeType::ARITY == N, "Internal node arity must match topology arity");

  TreeTopology() : m_depth(0) {
    InternalNodeType root;
    m_root = NodeHandle::Internal(m_nodeStorage->Insert(root));
    m_nodeLevel[m_root] = 0;
  }

  explicit TreeTopology(EmptyTreeTopologyTag) : m_depth(0) {}

  // Ordinary copies own independent storage.
  TreeTopology(const TreeTopology& other)
      : m_nodeStorage(std::make_shared<Storage<InternalNodeType>>(*other.m_nodeStorage)),
        m_nodeLevel(other.m_nodeLevel), m_depth(other.m_depth),
        m_leafCount(std::make_shared<uint32_t>(*other.m_leafCount)), m_root(other.m_root) {}
  TreeTopology& operator=(const TreeTopology& other) {
    if (this == &other) return *this;
    m_nodeStorage = std::make_shared<Storage<InternalNodeType>>(*other.m_nodeStorage);
    m_nodeLevel = other.m_nodeLevel; m_depth = other.m_depth;
    m_leafCount = std::make_shared<uint32_t>(*other.m_leafCount); m_root = other.m_root;
    return *this;
  }
  // Independent root with shared nodes and allocation counter.
  // Append only while sharing. Synchronize writes externally.
  std::shared_ptr<TreeTopology> ForkAppendOnly() const {
    auto result = std::make_shared<TreeTopology>();
    result->m_nodeStorage = m_nodeStorage;
    result->m_leafCount = m_leafCount;
    result->m_nodeLevel = m_nodeLevel;
    result->m_root = m_root; result->m_depth = m_depth;
    return result;
  }

  NodeHandle GetRoot() const noexcept { return m_root; }

  /// Depth counts edges from the root.
  uint32_t GetDepth() const noexcept { return m_depth; }

  uint32_t GetLeafCount() const noexcept { return *m_leafCount; }

  /// Reserve the expected unique node count to limit rehashing.
  void ReserveNodeCapacity(size_t expectedNodes) {
    m_nodeStorage->Reserve(expectedNodes);
  }

  void UseFixedNodeInterner(size_t bucketCount, size_t expectedNodes) {
    m_nodeStorage->UseFixedBucketInterner(bucketCount, expectedNodes);
  }

  void UseOneNodePerAllocation(size_t allocationBytes = 0u) {
    m_nodeStorage->UseOneObjectPerAllocation(allocationBytes);
  }

  /// Height above leaves. Unknown heights read as zero.
  uint32_t GetNodeLevel(NodeHandle h) const {
    return m_nodeLevel.Get(h);
  }

  void SetNodeLevel(NodeHandle h, uint32_t level) { m_nodeLevel[h] = level; }

  const InternalNodeType* LookupNode(NodeHandle h) const {
    if (!h.IsInternal())
      return nullptr;
    return m_nodeStorage->Lookup(h.GetIndex());
  }

  /// When updating metadata, keep child handles unchanged.
  void SetNodeData(NodeHandle h, const InternalNodeType& node) {
    assert(h.IsInternal());
    EnsureUniqueNodeStorage();
    m_nodeStorage->Put(h.GetIndex(), node);
  }

  NodeHandle CreateLeaf() {
    uint32_t idx = (*m_leafCount)++;
    return NodeHandle::Leaf(idx);
  }

  /// Allocate a distinct node even if it matches the empty root.
  NodeHandle CreateInternal() {
    InternalNodeType node;
    uint32_t idx = static_cast<uint32_t>(m_nodeStorage->Capacity());
    m_nodeStorage->Put(idx, node);
    NodeHandle handle = NodeHandle::Internal(idx);
    m_nodeLevel[handle] = 0;
    return handle;
  }

  /// Intern by child handles. Use Invalid for empty slots.
  NodeHandle BuildInternal(const std::array<NodeHandle, N>& children) {
    InternalNodeType node;
    uint32_t maxChildLevel = 0;
    for (uint32_t i = 0; i < N; ++i) {
      node.SetChild(i, children[i]);
      if (children[i].IsValid()) {
        uint32_t cl = GetNodeLevel(children[i]);
        if (cl > maxChildLevel)
          maxChildLevel = cl;
      }
    }

    uint32_t idx = m_nodeStorage->Insert(node);
    NodeHandle handle = NodeHandle::Internal(idx);
    uint32_t myLevel = maxChildLevel + 1;

    m_nodeLevel[handle] = std::max(GetNodeLevel(handle), myLevel);

    if (myLevel > m_depth) {
      m_depth = myLevel;
    }

    return handle;
  }

  /// Compute metadata before insertion. Only children determine identity.
  NodeHandle BuildInternal(const InternalNodeType& node) {
    uint32_t maxChildLevel = 0;
    for (uint32_t i = 0; i < N; ++i) {
      const NodeHandle child = node.GetChild(i);
      if (child.IsValid()) {
        const uint32_t childLevel = GetNodeLevel(child);
        if (childLevel > maxChildLevel) maxChildLevel = childLevel;
      }
    }

    const uint32_t index = m_nodeStorage->Insert(node);
    const NodeHandle handle = NodeHandle::Internal(index);
    const uint32_t level = maxChildLevel + 1;
    m_nodeLevel[handle] = std::max(GetNodeLevel(handle), level);
    if (level > m_depth) m_depth = level;
    return handle;
  }

  /// Reuse the height computed during recursion.
  NodeHandle BuildInternalAtHeight(const InternalNodeType& node,
                                   uint32_t height) {
    assert(height > 0);
#ifndef NDEBUG
    uint32_t expected = 1;
    for (uint32_t i = 0; i < N; ++i) {
      const NodeHandle child = node.GetChild(i);
      if (child.IsValid()) {
        expected = std::max(expected, GetNodeLevel(child) + 1);
      }
    }
    assert(height == expected);
#endif
    const NodeHandle handle = NodeHandle::Internal(m_nodeStorage->Insert(node));
    m_nodeLevel[handle] = std::max(GetNodeLevel(handle), height);
    m_depth = std::max(m_depth, height);
    return handle;
  }

  /// Copy on write. Use the returned parent handle after attachment.
  NodeHandle AttachChild(NodeHandle parent, uint32_t slot, NodeHandle child) {
    assert(parent.IsValid());
    assert(slot < N);

    const InternalNodeType* pNode = m_nodeStorage->Lookup(parent.GetIndex());
    assert(pNode != nullptr);
    InternalNodeType modified = *pNode;
    modified.SetChild(slot, child);

    // Shared children retain their heights across all occurrences.
    const NodeHandle newHandle = BuildInternal(modified);

    if (parent == m_root) {
      m_root = newHandle;
      m_depth = GetNodeLevel(newHandle);
    }

    return newHandle;
  }

  void SetRoot(NodeHandle newRoot) {
    m_root = newRoot;
    RecomputeDepth();
  }

  /// Publish the known root height, ignoring unrelated nodes.
  void SetRootDirect(NodeHandle newRoot) {
    m_root = newRoot;
    m_depth = newRoot.IsValid() ? GetNodeLevel(newRoot) : 0;
  }

  /// Recompute heights after rerooting. Leaves have height zero and parents
  /// add one to the greatest child height.
  void RecomputeDepth() {
    m_depth = 0;
    if (!m_root.IsValid()) return;

    m_nodeLevel.clear();
    std::unordered_map<NodeHandle, uint32_t> heights;
    std::unordered_map<NodeHandle, bool> visiting;
    const auto height = [&](auto&& self, NodeHandle handle) -> uint32_t {
      if (!handle.IsValid() || handle.IsLeaf()) {
        if (handle.IsLeaf()) m_nodeLevel[handle] = 0;
        return 0;
      }
      if (const auto found = heights.find(handle); found != heights.end())
        return found->second;
      // Reject cycles in corrupted input.
      assert(!visiting[handle]);
      visiting[handle] = true;
      uint32_t result = 1;
      if (const InternalNodeType* node = m_nodeStorage->Lookup(handle.GetIndex())) {
        for (uint32_t child = 0; child < N; ++child) {
          const NodeHandle childHandle = node->GetChild(child);
          if (childHandle.IsValid())
            result = std::max(result, self(self, childHandle) + 1);
        }
      }
      visiting.erase(handle);
      heights.emplace(handle, result);
      m_nodeLevel[handle] = result;
      return result;
    };
    m_depth = height(height, m_root);
  }

  void Clear() {
    // Preserve nodes shared by other roots.
    m_nodeStorage = std::make_shared<Storage<InternalNodeType>>();
    m_nodeLevel.clear();
    m_depth = 0;
    m_leafCount = std::make_shared<uint32_t>(0);
    InternalNodeType root;
    m_root = NodeHandle::Internal(m_nodeStorage->Insert(root));
    m_nodeLevel[m_root] = 0;
  }

  const Storage<InternalNodeType>& NodeStorage() const noexcept { return *m_nodeStorage; }

private:
  void EnsureUniqueNodeStorage() {
    if (m_nodeStorage.use_count() != 1) {
      m_nodeStorage =
          std::make_shared<Storage<InternalNodeType>>(*m_nodeStorage);
    }
  }

  std::shared_ptr<Storage<InternalNodeType>> m_nodeStorage = std::make_shared<Storage<InternalNodeType>>();
  // Index heights by node ID. Each root view owns its level table.
  class NodeLevels {
   public:
    uint32_t Get(NodeHandle h) const {
      if (!h.IsValid()) return invalid_;
      const auto& entries = h.IsLeaf() ? leaves_ : internals_;
      return h.GetIndex() < entries.size() ? entries[h.GetIndex()] : 0;
    }
    uint32_t& operator[](NodeHandle h) {
      if (!h.IsValid()) return invalid_;
      auto& entries = h.IsLeaf() ? leaves_ : internals_;
      if (entries.size() <= h.GetIndex()) entries.resize(size_t(h.GetIndex()) + 1);
      return entries[h.GetIndex()];
    }
    void clear() { leaves_.clear(); internals_.clear(); invalid_ = 0; }
   private:
    std::vector<uint32_t> leaves_, internals_;
    uint32_t invalid_ = 0;
  };
  NodeLevels m_nodeLevel;
  uint32_t m_depth;
  std::shared_ptr<uint32_t> m_leafCount = std::make_shared<uint32_t>(0);
  NodeHandle m_root;
};

}  // namespace veng
