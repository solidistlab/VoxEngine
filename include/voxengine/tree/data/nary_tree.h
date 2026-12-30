#pragma once

#include <cassert>
#include <memory>
#include <utility>
#include "voxengine/tree/data/leaf_block.h"
#include "voxengine/tree/data/node_handle.h"
#include "voxengine/core/storage.h"
#include "voxengine/tree/data/topology_visitor.h"
#include "voxengine/tree/data/tree_topology.h"

namespace veng {

/// Combines leaf storage with 2^Dim-way topology.
template <typename BlockType,
          typename InternalNodeType = TopoNode<
              (BlockType::DIMENSION == 2) ? 4 : (BlockType::DIMENSION == 3) ? 8 : 16>>
class NaryTree {
public:
  static constexpr uint32_t DIMENSION = BlockType::DIMENSION;
  static constexpr uint32_t N = (DIMENSION == 2) ? 4 : (DIMENSION == 3) ? 8 : 16;
  static_assert(InternalNodeType::ARITY == N, "Internal node arity must match block dimension");
  using Topology = TreeTopology<N, InternalNodeType>;
  using LeafStorage = Storage<BlockType>;
  using Block = BlockType;
  using Node = InternalNodeType;
  using Handle = NodeHandle;

  NaryTree()
      : m_topology(std::make_shared<Topology>()), m_leafStorage(std::make_shared<LeafStorage>()) {}

  explicit NaryTree(EmptyTreeTopologyTag tag)
      : m_topology(std::make_shared<Topology>(tag)),
        m_leafStorage(std::make_shared<LeafStorage>()) {}

  explicit NaryTree(std::shared_ptr<Topology> topo)
      : m_topology(topo), m_leafStorage(std::make_shared<LeafStorage>()) {}

  /// Deep copy preserving all handles.
  std::shared_ptr<NaryTree> DeepClone() const {
    auto result = std::make_shared<NaryTree>();
    result->m_topology = std::make_shared<Topology>(*m_topology);
    result->m_leafStorage = std::make_shared<LeafStorage>(*m_leafStorage);
    return result;
  }

  // Independent roots share an append-only arena. Editing an existing leaf detaches the writer.
  std::shared_ptr<NaryTree> ForkAppendOnly() const {
    auto result = std::make_shared<NaryTree>();
    result->m_topology = m_topology->ForkAppendOnly();
    result->m_leafStorage = m_leafStorage;
    return result;
  }

  /// Equal handles identify the same payload only in matching arenas.
  bool SharesStorageWith(const NaryTree& other) const noexcept {
    return m_leafStorage == other.m_leafStorage &&
           &m_topology->NodeStorage() == &other.m_topology->NodeStorage();
  }

  std::shared_ptr<Topology> topology() noexcept { return m_topology; }
  std::shared_ptr<const Topology> topology() const noexcept { return m_topology; }

  const LeafStorage& leafStorage() const noexcept { return *m_leafStorage; }

  void ReserveLeafCapacity(size_t expectedLeaves) {
    m_leafStorage->Reserve(expectedLeaves);
  }

  void ReserveInternalCapacity(size_t expectedInternals) {
    m_topology->ReserveNodeCapacity(expectedInternals);
  }

  void UseFixedInternalInterner(size_t bucketCount,
                                size_t expectedInternals) {
    m_topology->UseFixedNodeInterner(bucketCount, expectedInternals);
  }

  void UseOneObjectPerAllocation(size_t leafAllocationBytes = 0u,
                                 size_t nodeAllocationBytes = 0u) {
    m_leafStorage->UseOneObjectPerAllocation(leafAllocationBytes);
    m_topology->UseOneNodePerAllocation(nodeAllocationBytes);
  }

  void UseFixedLeafInterner(size_t bucketCount, size_t expectedLeaves) {
    m_leafStorage->UseFixedBucketInterner(bucketCount, expectedLeaves);
  }

  NodeHandle GetRoot() const noexcept { return m_topology->GetRoot(); }

  uint32_t GetDepth() const noexcept { return m_topology->GetDepth(); }

  /// Allocate a unique leaf for later writes.
  NodeHandle CreateLeaf() {
    NodeHandle handle = m_topology->CreateLeaf();
    uint32_t idx = handle.GetIndex();
    m_leafStorage->Put(idx, BlockType());
    return handle;
  }

  /// Intern by block content.
  NodeHandle CreateLeaf(const BlockType& block) {
    const auto index = m_leafStorage->FindOrInsert(block, [this] {
      return m_topology->CreateLeaf().GetIndex();
    });
    return NodeHandle::Leaf(index);
  }

  /// Supply a hash compatible with std::hash.
  NodeHandle CreateLeafWithHash(const BlockType& block, size_t hash) {
    const auto index = m_leafStorage->FindOrInsertWithHash(
        block, hash, [this] {
          return m_topology->CreateLeaf().GetIndex();
        });
    return NodeHandle::Leaf(index);
  }

  /// A fixed-cache hit leaves the candidate intact.
  NodeHandle CreateLeafWithHash(BlockType&& block, size_t hash) {
    const auto index = m_leafStorage->FindOrInsertWithHash(
        std::move(block), hash, [this] {
          return m_topology->CreateLeaf().GetIndex();
        });
    return NodeHandle::Leaf(index);
  }

  /// Initialize a known-unique leaf in place before hashing.
  template <typename Initialize, typename Hash, typename... ConstructArgs>
  NodeHandle CreateUniqueLeafInPlace(Initialize&& initialize,
                                     Hash&& hashValue,
                                     ConstructArgs&&... constructArgs) {
    const NodeHandle handle = m_topology->CreateLeaf();
    m_leafStorage->EmplaceUniqueAt(
        handle.GetIndex(), std::forward<Initialize>(initialize),
        std::forward<Hash>(hashValue),
        std::forward<ConstructArgs>(constructArgs)...);
    return handle;
  }

  NodeHandle CreateInternal() { return m_topology->CreateInternal(); }

  NodeHandle BuildInternal(const std::array<NodeHandle, N>& children) {
    return m_topology->BuildInternal(children);
  }

  /// Intern with precomputed metadata.
  NodeHandle BuildInternal(const InternalNodeType& node) {
    return m_topology->BuildInternal(node);
  }

  NodeHandle BuildInternalAtHeight(const InternalNodeType& node,
                                   uint32_t height) {
    return m_topology->BuildInternalAtHeight(node, height);
  }

  NodeHandle BuildInternalAtHeight(const std::array<NodeHandle, N>& children,
                                   uint32_t height) {
    InternalNodeType node;
    for (uint32_t i = 0; i < N; ++i) node.SetChild(i, children[i]);
    return m_topology->BuildInternalAtHeight(node, height);
  }

  void SetLeafBlock(NodeHandle handle, const BlockType& block) {
    assert(handle.IsLeaf());
    if (m_leafStorage.use_count() != 1) {
      m_leafStorage = std::make_shared<LeafStorage>(*m_leafStorage);
    }
    m_leafStorage->Put(handle.GetIndex(), block);
  }

  /// Keep children unchanged when updating metadata.
  void SetInternalNode(NodeHandle handle, const InternalNodeType& node) {
    assert(handle.IsInternal());
    m_topology->SetNodeData(handle, node);
  }

  /// Returns nullptr for an invalid handle.
  const BlockType* GetLeafBlock(NodeHandle handle) const {
    if (!handle.IsLeaf())
      return nullptr;
    return m_leafStorage->Lookup(handle.GetIndex());
  }

  NodeHandle AttachChild(NodeHandle parent, uint32_t slot, NodeHandle child) {
    return m_topology->AttachChild(parent, slot, child);
  }

  const InternalNodeType* LookupNode(NodeHandle h) const { return m_topology->LookupNode(h); }

  void Traverse(TopologyVisitor<N>& visitor) const {
    TraverseFrom(m_topology->GetRoot(), 0, visitor);
  }

private:
  void TraverseFrom(NodeHandle h, uint32_t level, TopologyVisitor<N>& visitor) const {
    if (!h.IsValid())
      return;

    if (h.IsLeaf()) {
      visitor.VisitLeaf(h, level);
      return;
    }

    const InternalNodeType* node = m_topology->LookupNode(h);
    if (!node)
      return;

    if (!visitor.VisitInternal(h, *node, level))
      return;

    for (uint32_t i = 0; i < N; ++i) {
      TraverseFrom(node->GetChild(i), level + 1, visitor);
    }
  }

  std::shared_ptr<Topology> m_topology;
  std::shared_ptr<LeafStorage> m_leafStorage;
};

template <typename BlockType, typename InternalNodeType = TopoNode<4>>
using QuadTree = NaryTree<BlockType, InternalNodeType>;
template <typename BlockType, typename InternalNodeType = TopoNode<8>>
using Octree = NaryTree<BlockType, InternalNodeType>;
template <typename BlockType, typename InternalNodeType = TopoNode<16>>
using HexTree = NaryTree<BlockType, InternalNodeType>;

}  // namespace veng
