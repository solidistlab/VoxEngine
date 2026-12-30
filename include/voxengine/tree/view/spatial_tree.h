#pragma once

#include <array>
#include <cassert>
#include <cstdint>
#include <memory>
#include <optional>
#include <limits>
#include <stdexcept>
#include <vector>
#include "voxengine/core/bounding_box.h"
#include "voxengine/tree/data/nary_tree.h"

namespace veng {

/// Half-open cube [min, min + 2^extent). Extent 32 can span the full int32 range.
template <uint32_t Dim>
struct GridDomain {
  Coord<int32_t, Dim> min{};
  uint32_t extent = 0;
};

template <typename BlockType>
struct VoxelLocation {
  NodeHandle leafHandle;
  std::array<uint32_t, BlockType::DIMENSION> localCoord;
};

/// Places a tree on an integer grid. Voxel width is the domain edge divided
/// by BLOCK_SIZE * 2^depth. When cropping, drop matching root levels to keep
/// the same voxel width.
template <typename BlockType,
          typename InternalNodeType = TopoNode<
              (BlockType::DIMENSION == 2) ? 4 : (BlockType::DIMENSION == 3) ? 8 : 16>>
class SpatialTree {
public:
  static constexpr uint32_t DIMENSION = BlockType::DIMENSION;
  static constexpr uint32_t N = (DIMENSION == 2) ? 4 : (DIMENSION == 3) ? 8 : 16;
  static constexpr uint32_t BLOCK_SIZE = BlockType::BLOCK_SIZE;

  using Tree = NaryTree<BlockType, InternalNodeType>;
  using Bounds = BoundingBox<int32_t, DIMENSION>;
  using Coord = veng::Coord<int32_t, DIMENSION>;
  using Domain = GridDomain<DIMENSION>;
  using DomainMax = veng::Coord<int64_t, DIMENSION>;
  using VoxelLoc = VoxelLocation<BlockType>;

  SpatialTree() : m_tree(std::make_shared<Tree>()) {
    m_domain.min.fill(0);
    m_domain.extent = 0;
  }

  /// Expand bounds to a cube of edge BLOCK_SIZE * 2^k and grow to fit.
  explicit SpatialTree(const Bounds& desiredBounds) : m_tree(std::make_shared<Tree>()) {
    m_domain = MakeDomain(ComputeAlignedBounds(desiredBounds));
    uint32_t required = RequiredDepth();
    while (GetDepth() < required) {
      GrowTreeOneLevel();
    }
  }

    SpatialTree(std::shared_ptr<Tree> tree, const Domain& domain)
      : m_tree(tree), m_domain(domain) {}

    SpatialTree(std::shared_ptr<Tree> tree, const Bounds& bounds)
      : m_tree(tree), m_domain(MakeDomain(bounds)) {}

  const Domain& GetDomain() const noexcept { return m_domain; }

  const Coord& GetDomainMin() const noexcept { return m_domain.min; }

  /// Exclusive upper bound. Use int64_t to represent +2^31.
  DomainMax GetDomainMax() const noexcept {
    DomainMax maximum{};
    const int64_t edge = static_cast<int64_t>(DomainSize());
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      maximum[d] = static_cast<int64_t>(m_domain.min[d]) + edge;
    }
    return maximum;
  }

  uint32_t GetDomainExtent() const noexcept { return m_domain.extent; }

  uint64_t DomainSize() const noexcept { return uint64_t{1} << m_domain.extent; }

  std::shared_ptr<Tree> GetTree() noexcept { return m_tree; }
  std::shared_ptr<const Tree> GetTree() const noexcept { return m_tree; }

  std::shared_ptr<Tree> tree() noexcept { return m_tree; }
  std::shared_ptr<const Tree> tree() const noexcept { return m_tree; }

  void SetRoot(NodeHandle newRoot) { m_tree->topology()->SetRootDirect(newRoot); }

  uint32_t GetDepth() const noexcept { return m_tree->GetDepth(); }

  /// Zero for an empty domain.
  uint32_t RequiredDepth() const {
    if (m_domain.extent < CeilLog2(BLOCK_SIZE))
      return 0;
    return m_domain.extent - CeilLog2(BLOCK_SIZE);
  }

  /// Align bounds without growing a tree.
  static Domain ComputeAlignedDomain(const Bounds& desired) {
    return MakeDomain(ComputeAlignedBounds(desired));
  }

  bool IsInDomain(const Coord& pt) const {
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      const int64_t local = static_cast<int64_t>(pt[d]) - m_domain.min[d];
      if (local < 0 || static_cast<uint64_t>(local) >= DomainSize())
        return false;
    }
    return true;
  }

  bool IsRepresentable(const Coord& pt) const {
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      const int64_t local = static_cast<int64_t>(pt[d]) - m_domain.min[d];
      if (local < 0 || static_cast<uint64_t>(local) >= DomainSize())
        return false;
    }
    return true;
  }

  veng::Coord<uint64_t, DIMENSION> Extent() const {
    veng::Coord<uint64_t, DIMENSION> extent{};
    extent.fill(DomainSize());
    return extent;
  }

  /// Counts voxels as if the tree were full.
  uint64_t VoxelCount() const {
    uint32_t depth = m_tree->GetDepth();
    uint64_t cellsPerBlock = BlockType::TOTAL_CELLS;
    uint64_t numLeaves = 1;
    for (uint32_t i = 0; i < depth; ++i) {
      numLeaves *= N;
    }
    return numLeaves * cellsPerBlock;
  }

  /// Returns nullopt outside the domain or on a missing path.
  std::optional<VoxelLoc> FindVoxel(const Coord& gridPos) const {
    uint32_t depth = m_tree->GetDepth();

    for (uint32_t d = 0; d < DIMENSION; ++d) {
      const int64_t local = static_cast<int64_t>(gridPos[d]) - m_domain.min[d];
      if (local < 0 || static_cast<uint64_t>(local) >= DomainSize())
        return std::nullopt;
    }

    std::array<uint64_t, DIMENSION> localIdx;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      localIdx[d] = static_cast<uint64_t>(
          static_cast<int64_t>(gridPos[d]) - m_domain.min[d]);
    }

    const uint64_t totalSize = static_cast<uint64_t>(BLOCK_SIZE) << depth;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      if (localIdx[d] >= totalSize)
        return std::nullopt;
    }

    uint32_t treePathBits = depth;
    uint32_t blockSizeLog2 = CeilLog2(BLOCK_SIZE);

    NodeHandle current = m_tree->GetRoot();
    for (uint32_t level = 0; level < treePathBits; ++level) {
      if (!current.IsInternal())
        break;

      const InternalNodeType* node = m_tree->LookupNode(current);
      if (!node)
        return std::nullopt;

      // Read coordinate bits from most to least significant.
      uint32_t shift = treePathBits - 1 - level;
      uint32_t childIndex = 0;
      for (uint32_t d = 0; d < DIMENSION; ++d) {
        uint32_t bit = static_cast<uint32_t>((localIdx[d] >> (shift + blockSizeLog2)) & 1);
        childIndex |= (bit << (DIMENSION - 1 - d));
      }

      NodeHandle child = node->GetChild(childIndex);
      if (!child.IsValid())
        return std::nullopt;
      current = child;
    }

    if (current.IsInternal()) {
      const InternalNodeType* node = m_tree->LookupNode(current);
      if (!node)
        return std::nullopt;

      uint32_t childIndex = 0;
      for (uint32_t d = 0; d < DIMENSION; ++d) {
        uint32_t bit = static_cast<uint32_t>((localIdx[d] >> blockSizeLog2) & 1);
        childIndex |= (bit << (DIMENSION - 1 - d));
      }

      NodeHandle child = node->GetChild(childIndex);
      if (!child.IsValid())
        return std::nullopt;
      current = child;
    }

    if (!current.IsLeaf())
      return std::nullopt;

    std::array<uint32_t, DIMENSION> localCoord;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      localCoord[d] = static_cast<uint32_t>(localIdx[d] & (BLOCK_SIZE - 1));
    }

    return VoxelLoc{current, localCoord};
  }

  /// Double each edge and keep the old root in child zero.
  void GrowOneLevel() {
    GrowTreeOneLevel();
    ++m_domain.extent;
  }

  /// Grow a unit grid as needed. Rebuild only the edited path and publish the
  /// final root. Coarse leaves require explicit resampling.
  VoxelLoc EnsureLeafAt(const Coord& gridPos) {
    return EnsureLeafAt(gridPos, [](InternalNodeType&, const Tree&) {});
  }

  /// Finalize each changed ancestor. Failure may leave unreachable appends.
  template <typename Finalize>
  VoxelLoc EnsureLeafAt(const Coord& gridPos, Finalize finalize) {
    if (m_domain.extent > 32)
      throw std::invalid_argument("EnsureLeafAt requires an int32 grid domain");
    const uint32_t blockSizeLog2 = CeilLog2(BLOCK_SIZE);
    if (m_domain.extent < blockSizeLog2) {
      if (!IsEmptyRoot())
        throw std::invalid_argument("EnsureLeafAt requires a leaf-sized grid domain");
      m_domain.extent = blockSizeLog2;
    }
    // Shift the origin when growing below the old minimum.
    while (!IsRepresentable(gridPos)) {
      if (m_domain.extent >= 32)
        throw std::out_of_range("EnsureLeafAt cannot grow the grid domain further");
      Coord nextMin = m_domain.min;
      uint32_t oldRootSlot = 0;
      for (uint32_t axis = 0; axis < DIMENSION; ++axis) {
        if (gridPos[axis] < m_domain.min[axis]) {
          const int64_t value = int64_t(m_domain.min[axis]) - int64_t(DomainSize());
          if (value < std::numeric_limits<int32_t>::min())
            throw std::out_of_range("EnsureLeafAt grid origin would overflow");
          nextMin[axis] = static_cast<int32_t>(value);
          oldRootSlot |= 1u << (DIMENSION - 1u - axis);
        }
      }
      GrowTreeOneLevel(oldRootSlot);
      m_domain.min = nextMin;
      ++m_domain.extent;
    }

    std::array<uint64_t, DIMENSION> localIdx;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      localIdx[d] = static_cast<uint64_t>(int64_t(gridPos[d]) - m_domain.min[d]);
    }

    struct Ancestor {
      InternalNodeType node;
      NodeHandle handle;
      uint32_t slot;
      uint32_t height;
    };
    std::vector<Ancestor> ancestors;
    NodeHandle current = m_tree->GetRoot();
    for (uint32_t remaining = RequiredDepth(); remaining > 0; --remaining) {
      if (current.IsLeaf())
        throw std::invalid_argument("EnsureLeafAt cannot resample an early leaf");
      InternalNodeType node;
      if (current.IsInternal()) {
        const auto* source = m_tree->LookupNode(current);
        if (!source) throw std::invalid_argument("EnsureLeafAt missing internal payload");
        node = *source;
      }
      const uint32_t shift = remaining - 1u + blockSizeLog2;
      uint32_t childIndex = 0;
      for (uint32_t d = 0; d < DIMENSION; ++d) {
        const uint32_t bit = static_cast<uint32_t>((localIdx[d] >> shift) & 1u);
        childIndex |= (bit << (DIMENSION - 1 - d));
      }
      ancestors.push_back({node, current, childIndex, remaining});
      current = node.GetChild(childIndex);
    }
    // The empty root adds no spatial level.
    if (current.IsInternal()) {
      const InternalNodeType* node = m_tree->LookupNode(current);
      if (!node) throw std::invalid_argument("EnsureLeafAt missing terminal payload");
      for (uint32_t child = 0; child < N; ++child)
        if (node->GetChild(child).IsValid())
          throw std::invalid_argument("EnsureLeafAt internal node below leaf depth");
      current = NodeHandle::Invalid();
    }
    if (!current.IsValid()) current = m_tree->CreateLeaf();
    if (!m_tree->GetLeafBlock(current))
      throw std::invalid_argument("EnsureLeafAt missing leaf payload");
    const NodeHandle leaf = current;
    for (auto at = ancestors.rbegin(); at != ancestors.rend(); ++at) {
      if (at->node.GetChild(at->slot) == current) {
        current = at->handle;
      } else {
        at->node.SetChild(at->slot, current);
        finalize(at->node, *m_tree);
        current = m_tree->BuildInternalAtHeight(at->node, at->height);
      }
    }
    m_tree->topology()->SetRootDirect(current);
    std::array<uint32_t, DIMENSION> localCoord;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      localCoord[d] = static_cast<uint32_t>(localIdx[d] & (BLOCK_SIZE - 1));
    }
    return VoxelLoc{leaf, localCoord};
  }

private:
  bool IsEmptyRoot() const {
    const auto root = m_tree->GetRoot();
    if (!root.IsValid()) return true;
    const auto* node = m_tree->LookupNode(root);
    if (!node) return false;
    for (uint32_t child = 0; child < N; ++child)
      if (node->GetChild(child).IsValid()) return false;
    return true;
  }
  static constexpr uint32_t CeilLog2(uint32_t v) {
    if (v == 0)
      return 0;
    uint32_t r = 0;
    v--;
    while (v > 0) {
      r++;
      v >>= 1;
    }
    return r;
  }

  static constexpr uint32_t NextPowerOf2(uint32_t v) {
    if (v <= 1)
      return 1;
    v--;
    v |= v >> 1;
    v |= v >> 2;
    v |= v >> 4;
    v |= v >> 8;
    v |= v >> 16;
    return v + 1;
  }

  /// Round down to a signed power of two, e.g. -100 becomes -128.
  static constexpr int32_t LargestPowerOf2LE(int32_t v) {
    if (v == 0)
      return 0;
    if (v < 0) {
      uint32_t absV = static_cast<uint32_t>(-v);
      uint32_t p = NextPowerOf2(absV);
      if (p == absV)
        return v;
      return -static_cast<int32_t>(p);
    }
    uint32_t p = NextPowerOf2(static_cast<uint32_t>(v));
    return (p == static_cast<uint32_t>(v)) ? v : static_cast<int32_t>(p >> 1);
  }

  /// Align the origin to a block and cover the bounds with a power-of-two cube.
  static Bounds ComputeAlignedBounds(const Bounds& desired) {
    Coord alignedMin, alignedMax;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      alignedMin[d] = desired.min[d] & ~(static_cast<int32_t>(BLOCK_SIZE) - 1);
      alignedMax[d] = (desired.max[d] + static_cast<int32_t>(BLOCK_SIZE) - 1) &
                      ~(static_cast<int32_t>(BLOCK_SIZE) - 1);
    }

    int32_t maxExtent = 0;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      int32_t ext = alignedMax[d] - alignedMin[d];
      if (ext > maxExtent)
        maxExtent = ext;
    }

    uint32_t domainSize = BLOCK_SIZE;
    while (domainSize < static_cast<uint32_t>(maxExtent)) {
      domainSize *= 2;
    }

    Coord treeMin;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      treeMin[d] = alignedMin[d];
    }

    Coord treeMax;
    for (uint32_t d = 0; d < DIMENSION; ++d) {
      treeMax[d] = treeMin[d] + static_cast<int32_t>(domainSize);
    }

    return Bounds(treeMin, treeMax);
  }

  static Domain MakeDomain(const Bounds& bounds) {
    Domain domain;
    domain.min = bounds.min;
    const int64_t edge = static_cast<int64_t>(bounds.max[0]) - bounds.min[0];
    domain.extent = CeilLog2(static_cast<uint32_t>(edge));
    return domain;
  }

  std::shared_ptr<Tree> m_tree;
  Domain m_domain;

  /// Grow topology without changing the domain.
  void GrowTreeOneLevel(uint32_t oldRootSlot = 0) {
    auto topo = m_tree->topology();
    NodeHandle oldRoot = m_tree->GetRoot();
    if (m_tree->GetDepth() == 0 && IsEmptyRoot()) oldRoot = NodeHandle::Invalid();

    std::array<NodeHandle, N> children;
    children.fill(NodeHandle::Invalid());
    children[oldRootSlot] = oldRoot;

    NodeHandle newRoot = m_tree->BuildInternal(children);
    // Reuse the depth recorded by BuildInternal.
    topo->SetRootDirect(newRoot);
  }
};

}  // namespace veng
