#pragma once

#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include "voxengine/levelset/base.h"

namespace veng {

/// Adds sign, band and finite outside values. The field handles sampling.
template <class Field>
class LevelSetField {
 public:
  using View = std::decay_t<Field>;
  using Scalar = typename View::Value;
  using Coordinate = typename View::Coordinate;
  using Band = LevelSetBand<Scalar>;
  static constexpr auto Dim = View::Dim;
  static_assert(std::is_floating_point_v<Scalar>, "level set requires a scalar floating field");

  LevelSetField(View field, Band band,
                LevelSetSign sign = LevelSetSign::NegativeInside)
      : field_(std::move(field)), band_(band), sign_(sign) {
    if (!std::isfinite(field_.OutsideValue()))
      throw std::invalid_argument("outside value must be finite");
  }
  Scalar Sample(const Coordinate& coordinate) const { return field_.Sample(coordinate); }
  template <class Center>
  auto Around(const Center& center) const { return field_.Around(center); }
  decltype(auto) Domain() const { return field_.Domain(); }
  decltype(auto) GetMetric() const { return field_.GetMetric(); }
  Scalar OutsideValue() const { return field_.OutsideValue(); }
  const Band& GetBand() const noexcept { return band_; }
  LevelSetSign Sign() const noexcept { return sign_; }
  bool IsInside(Scalar value) const noexcept {
    return sign_ == LevelSetSign::NegativeInside ? value < Scalar{0} : value > Scalar{0};
  }
  bool IsInterface(Scalar value) const noexcept { return value == Scalar{0}; }

 private:
  View field_;
  Band band_;
  LevelSetSign sign_;
};

}  // namespace veng
