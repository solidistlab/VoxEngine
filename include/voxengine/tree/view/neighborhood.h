#pragma once

#include <array>
#include <cstdint>
#include <stdexcept>
#include <utility>
#include "voxengine/tree/view/spatial_tree.h"
#include "voxengine/tree/view/tree_read_view.h"

namespace veng {

/// Owns a root snapshot. Missing and outside cells use the supplied value.
/// Domain endpoints can reach +2^31.
template <typename Block, typename Node>
class NeighborhoodSampler {
 public:
  static constexpr uint32_t Dim = Block::DIMENSION;
  using Value = typename Block::ValueType;
  using Tree = NaryTree<Block, Node>;
  using WideCoord = Coord<int64_t, Dim>;
  using Neighborhood = std::array<Value, Dim == 3 ? 27 : 9>;

  explicit NeighborhoodSampler(const SpatialTree<Block, Node>& source, Value outside)
      : view_(*source.GetTree()), min_(source.GetDomainMin()),
        extent_(source.GetDomainExtent()), outside_(std::move(outside)) {
    if (extent_ > 32) throw std::invalid_argument("NeighborhoodSampler requires an int32 grid domain");
  }
  const TreeReadView<Tree>& ReadView() const noexcept { return view_; }
  Value Sample(const WideCoord& position) const {
    uint64_t span = uint64_t{1} << extent_;
    std::array<uint64_t, Dim> local{};
    for (uint32_t axis = 0; axis < Dim; ++axis) {
      if (position[axis] < min_[axis] || position[axis] >= int64_t(min_[axis]) + int64_t(span))
        return outside_;
      local[axis] = uint64_t(position[axis] - int64_t(min_[axis]));
    }
    auto handle = view_.GetRoot();
    while (handle.IsInternal()) {
      if (span <= Block::BLOCK_SIZE)
        throw std::invalid_argument("NeighborhoodSampler internal node below leaf level");
      const auto* node = view_.LookupNode(handle);
      if (!node) throw std::invalid_argument("NeighborhoodSampler missing internal payload");
      span /= 2;
      uint32_t child = 0;
      for (uint32_t axis = 0; axis < Dim; ++axis) {
        if (local[axis] >= span) {
          child |= 1u << (Dim - 1 - axis);
          local[axis] -= span;
        }
      }
      handle = node->GetChild(child);
    }
    if (!handle.IsValid()) return outside_;
    if (span != Block::BLOCK_SIZE)
      throw std::invalid_argument("NeighborhoodSampler requires unit-grid leaf coverage");
    const auto* block = view_.GetLeafBlock(handle);
    if (!block) throw std::invalid_argument("NeighborhoodSampler missing leaf payload");
    uint32_t flat = 0;
    for (uint32_t axis = 0; axis < Dim; ++axis)
      flat = flat * Block::BLOCK_SIZE + uint32_t(local[axis]);
    return (*block)[flat];
  }
  Neighborhood Around(const Coord<int32_t, Dim>& center) const {
    Neighborhood result{};
    for (uint32_t cell = 0; cell < result.size(); ++cell) {
      uint32_t remaining = cell;
      WideCoord position{};
      for (uint32_t axis = Dim; axis-- > 0;) {
        position[axis] = int64_t(center[axis]) + int64_t(remaining % 3) - 1;
        remaining /= 3;
      }
      result[cell] = Sample(position);
    }
    return result;
  }

 private:
  TreeReadView<Tree> view_;
  Coord<int32_t, Dim> min_;
  uint32_t extent_;
  Value outside_;
};

}  // namespace veng
