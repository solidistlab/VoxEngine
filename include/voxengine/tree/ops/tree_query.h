#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include "voxengine/core/operation_cache.h"
#include "voxengine/tree/view/spatial_tree.h"
#include "voxengine/tree/ops/tree_transform.h"

namespace veng {

/// Inclusive bounds. Count occurrences and report overflow at UINT64_MAX.
template <uint32_t Dim>
struct SpatialSelection {
  bool any = false;
  Coord<int64_t, Dim> min{}, max{}, first{};
  uint64_t count = 0;
  bool countOverflow = false;
};

namespace detail {
template <uint32_t Dim>
struct LocalSelection {
  bool any = false;
  std::array<uint64_t, Dim> min{}, max{}, first{};
  uint64_t count = 0;
  bool countOverflow = false;
};

inline void AddCount(uint64_t& count, bool& overflow, uint64_t add, bool addOverflow) {
  overflow |= addOverflow;
  if (add > std::numeric_limits<uint64_t>::max() - count) {
    count = std::numeric_limits<uint64_t>::max();
    overflow = true;
  } else {
    count += add;
  }
}

template <uint32_t Dim>
void Include(LocalSelection<Dim>& target, const LocalSelection<Dim>& child,
             const std::array<uint64_t, Dim>& offset) {
  if (!child.any) return;
  for (uint32_t axis = 0; axis < Dim; ++axis) {
    if (!target.any) {
      target.min[axis] = child.min[axis] + offset[axis];
      target.max[axis] = child.max[axis] + offset[axis];
      target.first[axis] = child.first[axis] + offset[axis];
    } else {
      target.min[axis] = std::min(target.min[axis], child.min[axis] + offset[axis]);
      target.max[axis] = std::max(target.max[axis], child.max[axis] + offset[axis]);
    }
  }
  target.any = true;
  AddCount(target.count, target.countOverflow, child.count, child.countOverflow);
}

template <uint32_t Dim>
LocalSelection<Dim> FullRegion(uint64_t span) {
  LocalSelection<Dim> result;
  if (!span) return result;
  result.any = true;
  result.max.fill(span - 1);
  result.count = 1;
  for (uint32_t axis = 0; axis < Dim; ++axis) {
    if (result.count > std::numeric_limits<uint64_t>::max() / span) {
      result.count = std::numeric_limits<uint64_t>::max();
      result.countOverflow = true;
      break;
    }
    result.count *= span;
  }
  return result;
}

template <uint32_t Dim>
std::array<uint64_t, Dim> ChildOffset(uint32_t child, uint64_t half) {
  std::array<uint64_t, Dim> offset{};
  for (uint32_t axis = 0; axis < Dim; ++axis)
    offset[axis] = (child & (1u << (Dim - 1 - axis))) ? half : 0;
  return offset;
}

template <uint32_t Dim, typename Block>
std::array<uint64_t, Dim> CellPosition(uint32_t cell) {
  std::array<uint64_t, Dim> position{};
  for (uint32_t axis = Dim; axis-- > 0;) {
    position[axis] = cell % Block::BLOCK_SIZE;
    cell /= Block::BLOCK_SIZE;
  }
  return position;
}

template <uint32_t Dim>
SpatialSelection<Dim> AbsoluteSelection(const LocalSelection<Dim>& local,
                                       const Coord<int32_t, Dim>& origin) {
  SpatialSelection<Dim> result;
  result.any = local.any;
  result.count = local.count;
  result.countOverflow = local.countOverflow;
  if (local.any) {
    for (uint32_t axis = 0; axis < Dim; ++axis) {
      result.min[axis] = int64_t(origin[axis]) + int64_t(local.min[axis]);
      result.max[axis] = int64_t(origin[axis]) + int64_t(local.max[axis]);
      result.first[axis] = int64_t(origin[axis]) + int64_t(local.first[axis]);
    }
  }
  return result;
}
}  // namespace detail

struct NoUniformClassification {
  template <typename Node>
  std::optional<bool> operator()(const Node&) const { return std::nullopt; }
};

/// Classify a subtree only if all cells agree. Return nullopt to descend.
/// Skip holes and count each occurrence of a shared subtree.
template <typename Block, typename Node, typename Predicate,
          typename ClassifyNode = NoUniformClassification>
SpatialSelection<Block::DIMENSION> SelectVoxels(
    const SpatialTree<Block, Node>& source, Predicate predicate,
    ClassifyNode classifyNode = {}, std::size_t cacheCapacity = 65536) {
  enum : uint32_t { Dim = Block::DIMENSION };
  if (source.GetDomainExtent() > 32)
    throw std::invalid_argument("SelectVoxels requires an int32 grid domain");
  using Local = detail::LocalSelection<Dim>;
  OperationCache<detail::TreePairKey, Local, detail::TreePairHash> memo(cacheCapacity);
  const auto tree = source.GetTree();
  const auto visit = [&](auto&& self, NodeHandle handle, uint64_t span, uint32_t level) -> Local {
    if (!handle.IsValid()) return {};
    const detail::TreePairKey key{handle.GetRaw(), 0, level};
    if (const auto* cached = memo.Find(key)) return *cached;
    Local result;
    if (handle.IsLeaf()) {
      if (span != Block::BLOCK_SIZE)
        throw std::invalid_argument("SelectVoxels requires unit-grid leaf coverage");
      const auto* block = tree->GetLeafBlock(handle);
      if (!block) throw std::invalid_argument("SelectVoxels missing leaf payload");
      for (uint32_t cell = 0; cell < Block::TOTAL_CELLS; ++cell) {
        if (!predicate((*block)[cell])) continue;
        detail::Include<Dim>(result, detail::FullRegion<Dim>(1),
                             detail::CellPosition<Dim, Block>(cell));
      }
    } else {
      const auto* node = tree->LookupNode(handle);
      if (!node) throw std::invalid_argument("SelectVoxels missing internal payload");
      const auto uniform = classifyNode(*node);
      if (uniform) {
        if (*uniform) result = detail::FullRegion<Dim>(span);
      } else {
        if (span <= Block::BLOCK_SIZE)
          throw std::invalid_argument("SelectVoxels internal node below leaf level");
        const uint64_t half = span / 2;
        for (uint32_t child = 0; child < SpatialTree<Block, Node>::N; ++child)
          detail::Include<Dim>(result, self(self, node->GetChild(child), half, level + 1),
                               detail::ChildOffset<Dim>(child, half));
      }
    }
    memo.Insert(key, result);
    return result;
  };
  return detail::AbsoluteSelection<Dim>(visit(visit, tree->GetRoot(), source.DomainSize(), 0),
                                        source.GetDomainMin());
}

/// Compare all cells of aligned unit grids, using missingValue for holes.
/// Equality must be an equivalence relation. Ignore derived headers.
template <typename Block, typename Node,
          typename Equal = std::equal_to<typename Block::ValueType>>
SpatialSelection<Block::DIMENSION> CompareTreeValues(
    const SpatialTree<Block, Node>& first, const SpatialTree<Block, Node>& second,
    Equal equal = {}, typename Block::ValueType missingValue = {},
    std::size_t cacheCapacity = 65536) {
  enum : uint32_t { Dim = Block::DIMENSION };
  if (first.GetDomainExtent() != second.GetDomainExtent() ||
      first.GetDomainMin() != second.GetDomainMin() || first.GetDomainExtent() > 32)
    throw std::invalid_argument("CompareTreeValues requires aligned int32 grid domains");
  using Local = detail::LocalSelection<Dim>;
  const auto a = first.GetTree();
  const auto b = second.GetTree();
  const bool shared = a->SharesStorageWith(*b);
  OperationCache<detail::TreePairKey, Local, detail::TreePairHash> memo(cacheCapacity);
  const auto visit = [&](auto&& self, NodeHandle ah, NodeHandle bh,
                         uint64_t span, uint32_t level) -> Local {
    if ((!ah.IsValid() && !bh.IsValid()) || (shared && ah == bh)) return {};
    const detail::TreePairKey key{ah.GetRaw(), bh.GetRaw(), level};
    if (const auto* cached = memo.Find(key)) return *cached;
    Local result;
    if (span == Block::BLOCK_SIZE) {
      if (ah.IsInternal() || bh.IsInternal())
        throw std::invalid_argument("CompareTreeValues internal node at leaf level");
      const auto* ab = ah.IsValid() ? a->GetLeafBlock(ah) : nullptr;
      const auto* bb = bh.IsValid() ? b->GetLeafBlock(bh) : nullptr;
      if ((ah.IsValid() && !ab) || (bh.IsValid() && !bb))
        throw std::invalid_argument("CompareTreeValues missing leaf payload");
      for (uint32_t cell = 0; cell < Block::TOTAL_CELLS; ++cell) {
        if (equal(ab ? (*ab)[cell] : missingValue, bb ? (*bb)[cell] : missingValue)) continue;
        detail::Include<Dim>(result, detail::FullRegion<Dim>(1),
                             detail::CellPosition<Dim, Block>(cell));
      }
    } else {
      if (span < Block::BLOCK_SIZE || ah.IsLeaf() || bh.IsLeaf())
        throw std::invalid_argument("CompareTreeValues requires unit-grid leaf coverage");
      const auto* an = ah.IsValid() ? a->LookupNode(ah) : nullptr;
      const auto* bn = bh.IsValid() ? b->LookupNode(bh) : nullptr;
      if ((ah.IsValid() && !an) || (bh.IsValid() && !bn))
        throw std::invalid_argument("CompareTreeValues missing internal payload");
      const uint64_t half = span / 2;
      for (uint32_t child = 0; child < SpatialTree<Block, Node>::N; ++child)
        detail::Include<Dim>(result, self(self, an ? an->GetChild(child) : NodeHandle::Invalid(),
                                        bn ? bn->GetChild(child) : NodeHandle::Invalid(),
                                        half, level + 1),
                             detail::ChildOffset<Dim>(child, half));
    }
    memo.Insert(key, result);
    return result;
  };
  return detail::AbsoluteSelection<Dim>(visit(visit, a->GetRoot(), b->GetRoot(), first.DomainSize(), 0),
                                        first.GetDomainMin());
}

}  // namespace veng
