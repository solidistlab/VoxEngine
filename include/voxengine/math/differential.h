#pragma once

#include "voxengine/math/curvature.h"

namespace veng {

template<class Scalar>
struct Differential3 {
  std::array<Scalar, 3> gradient{};
  SymmetricHessian3<Scalar> hessian{};
};

// Unit spacing. Exterior samples mirror the center. Inactive samples allow
// one-sided slopes but cannot contribute to the diagonal second derivative.
template<class Read, class Exterior, class Active>
auto GradientHessian3(Read read, Exterior exterior, Active active) {
  using Offset = std::array<int, 3>;
  const auto center = read(Offset{});
  using T = std::decay_t<decltype(center)>;
  static_assert(std::is_floating_point_v<T>);
  Differential3<T> result;
  const auto slope = [&](Offset p, int axis, T value) {
    --p[axis];
    T minus = read(p);
    p[axis] += 2;
    T plus = read(p);
    if (exterior(minus)) minus = value;
    if (exterior(plus)) plus = value;
    if (active(minus)) return active(plus) ? (plus - minus) * T{0.5} : value - minus;
    return active(plus) ? plus - value : T{0};
  };
  for (int i = 0; i < 3; ++i)
    result.gradient[i] = slope({}, i, center);

  const auto mixed = [&](int i, int j) {
    const auto side = [&](int sign) {
      Offset p{};
      p[j] = sign;
      const T value = read(p);
      if (exterior(value)) return result.gradient[i];
      return active(value) ? slope(p, i, value) : T{0};
    };
    return (side(1) - side(-1)) * T{0.5};
  };
  const auto diagonal = [&](int i) {
    Offset p{};
    p[i] = -1;
    T minus = read(p);
    p[i] = 1;
    T plus = read(p);
    // Ordered comparisons matter for a NaN on the positive side.
    if (!std::isnan(plus) && !exterior(plus)) {
      if (exterior(minus)) minus = center;
    } else if (!std::isnan(minus) && !exterior(minus)) {
      plus = center;
    }
    return active(plus) && active(minus) ? (plus - (center + center)) + minus : T{0};
  };
  result.hessian = {diagonal(0), diagonal(1), diagonal(2),
                    mixed(0, 1), mixed(0, 2), mixed(1, 2)};
  return result;
}

}  // namespace veng
