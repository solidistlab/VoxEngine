#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <type_traits>
#include "voxengine/tree/view/neighborhood.h"

namespace layer_before {
using namespace veng;

enum class LevelSetSign { NegativeInside, PositiveInside };

/// Spacing leaves grid indices unchanged. The caller defines units.
template <uint32_t Dim>
class GridMetric {
 public:
  explicit GridMetric(std::array<double, Dim> spacing) : spacing_(spacing) {
    for (const auto value : spacing_)
      if (!(value > 0.0) || !std::isfinite(value))
        throw std::invalid_argument("grid spacing must be finite and positive");
  }
  const std::array<double, Dim>& Spacing() const noexcept { return spacing_; }
 private:
  std::array<double, Dim> spacing_;
};

/// Far values lie outside the update window. The caller supplies valid halo
/// samples and is responsible for signed-distance quality.
template <typename Scalar>
class LevelSetBand {
  static_assert(std::is_floating_point_v<Scalar>, "level set values must be floating point");
 public:
  LevelSetBand(Scalar negative_width, Scalar positive_width,
               Scalar negative_far, Scalar positive_far)
      : negative_width_(negative_width), positive_width_(positive_width),
        negative_far_(negative_far), positive_far_(positive_far) {
    if (!std::isfinite(negative_width) || !std::isfinite(positive_width) ||
        negative_width < Scalar{0} || positive_width < Scalar{0} ||
        !std::isfinite(negative_far) || !std::isfinite(positive_far) ||
        !(negative_far < -negative_width) || !(positive_far > positive_width))
      throw std::invalid_argument("invalid level set band or far values");
  }
  bool Contains(Scalar value) const noexcept {
    return std::isfinite(value) && value >= -negative_width_ && value <= positive_width_;
  }
  bool IsFar(Scalar value) const noexcept { return value == negative_far_ || value == positive_far_; }
  Scalar NegativeWidth() const noexcept { return negative_width_; }
  Scalar PositiveWidth() const noexcept { return positive_width_; }
  Scalar NegativeFar() const noexcept { return negative_far_; }
  Scalar PositiveFar() const noexcept { return positive_far_; }
 private:
  Scalar negative_width_, positive_width_, negative_far_, positive_far_;
};

/// Independent root with shared storage that outlives the source.
/// Synchronize capture and shared arena access externally.
template <typename Block, typename Node = TopoNode<(1u << Block::DIMENSION)>>
class LevelSetView {
 public:
  using Scalar = typename Block::ValueType;
  static_assert(std::is_floating_point_v<Scalar>, "level set requires a scalar floating field");
  static constexpr uint32_t Dim = Block::DIMENSION;
  using Tree = NaryTree<Block, Node>;
  using Spatial = SpatialTree<Block, Node>;
  using Metric = GridMetric<Dim>;
  using Band = LevelSetBand<Scalar>;
  using WideCoord = Coord<int64_t, Dim>;

  LevelSetView(const Spatial& source, Metric metric, Band band, Scalar outside,
               LevelSetSign sign = LevelSetSign::NegativeInside)
      : sampler_(source, CheckOutside(outside)), domain_(source.GetDomain()),
        metric_(metric), band_(band), outside_(outside), sign_(sign) {}

  Scalar Sample(const WideCoord& coordinate) const { return sampler_.Sample(coordinate); }
  auto Around(const Coord<int32_t, Dim>& coordinate) const { return sampler_.Around(coordinate); }
  const TreeReadView<Tree>& ReadView() const noexcept { return sampler_.ReadView(); }
  const GridDomain<Dim>& Domain() const noexcept { return domain_; }
  const Metric& GetMetric() const noexcept { return metric_; }
  const Band& GetBand() const noexcept { return band_; }
  Scalar OutsideValue() const noexcept { return outside_; }
  LevelSetSign Sign() const noexcept { return sign_; }
  bool IsInside(Scalar value) const noexcept {
    return sign_ == LevelSetSign::NegativeInside ? value < Scalar{0} : value > Scalar{0};
  }
  bool IsInterface(Scalar value) const noexcept { return value == Scalar{0}; }
  bool SharesStorageWith(const LevelSetView& other) const noexcept {
    return ReadView().SharesStorageWith(other.ReadView());
  }
 private:
  static Scalar CheckOutside(Scalar outside) {
    if (!std::isfinite(outside)) throw std::invalid_argument("outside value must be finite");
    return outside;
  }
  NeighborhoodSampler<Block, Node> sampler_;
  GridDomain<Dim> domain_;
  Metric metric_;
  Band band_;
  Scalar outside_;
  LevelSetSign sign_;
};

}  // namespace veng
