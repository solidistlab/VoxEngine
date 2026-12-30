#pragma once
#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace veng {
enum class LevelSetSign { NegativeInside, PositiveInside };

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

}
