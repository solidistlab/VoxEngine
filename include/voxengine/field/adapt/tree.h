#pragma once

#include <utility>
#include "voxengine/field/base/metric.h"
#include "voxengine/tree/view/neighborhood.h"

namespace veng {

/// Shared snapshot. Missing and outside cells return the exact supplied bits.
/// Synchronize capture and arena reads externally.
template <typename Block, typename Node = TopoNode<(1u << Block::DIMENSION)>>
class TreeFieldView {
 public:
  static constexpr uint32_t Dim = Block::DIMENSION;
  using Value = typename Block::ValueType;
  using Coordinate = Coord<int64_t, Dim>;
  using Tree = NaryTree<Block, Node>;
  using Spatial = SpatialTree<Block, Node>;
  using Metric = GridMetric<Dim>;

  TreeFieldView(const Spatial& source, Metric metric, Value outside)
      : sampler_(source, outside), domain_(source.GetDomain()),
        metric_(metric), outside_(std::move(outside)) {}

  Value Sample(const Coordinate& coordinate) const { return sampler_.Sample(coordinate); }
  auto Around(const Coord<int32_t, Dim>& center) const { return sampler_.Around(center); }
  const GridDomain<Dim>& Domain() const noexcept { return domain_; }
  const Metric& GetMetric() const noexcept { return metric_; }
  Value OutsideValue() const { return outside_; }
  const TreeReadView<Tree>& ReadView() const noexcept { return sampler_.ReadView(); }
  bool SharesStorageWith(const TreeFieldView& other) const noexcept {
    return ReadView().SharesStorageWith(other.ReadView());
  }

 private:
  NeighborhoodSampler<Block, Node> sampler_;
  GridDomain<Dim> domain_;
  Metric metric_;
  Value outside_;
};

}  // namespace veng
