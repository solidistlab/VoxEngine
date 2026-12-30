#pragma once

#include <array>
#include <cmath>
#include <type_traits>

namespace veng {

template <typename Scalar>
struct SymmetricHessian3 {
  Scalar xx = Scalar{0}, yy = Scalar{0}, zz = Scalar{0};
  Scalar xy = Scalar{0}, xz = Scalar{0}, yz = Scalar{0};
};

/// Computes div(grad(phi)/norm(grad(phi))) without a half factor.
/// Use consistent units and handle zero gradients externally. Wide controls
/// norm precision. Disable reassociation for bitwise replay.
template <typename Scalar, typename Wide = Scalar>
Scalar LevelSetCurvature3D(const std::array<Scalar, 3>& gradient,
                          const std::array<Scalar, 3>& second,
                          const Scalar (&mixed)[3][3]) {
  static_assert(std::is_floating_point_v<Scalar> && std::is_floating_point_v<Wide>);
  const Scalar dx = gradient[0];
  const Scalar dy = gradient[1];
  const Scalar dz = gradient[2];
  const Scalar numerator =
      (((dx * dx) * (second[1] + second[2]) -
        ((Scalar{2} * dy) * dz) * mixed[1][2]) + Scalar{0}) +
      ((dy * dy) * (second[2] + second[0]) -
       ((Scalar{2} * dz) * dx) * mixed[2][0]) +
      ((dz * dz) * (second[0] + second[1]) -
       ((Scalar{2} * dx) * dy) * mixed[0][1]);
  Wide lengthSquared = static_cast<Wide>(dx) * static_cast<Wide>(dx);
  lengthSquared += static_cast<Wide>(dy) * static_cast<Wide>(dy);
  lengthSquared += static_cast<Wide>(dz) * static_cast<Wide>(dz);
  const Scalar length = static_cast<Scalar>(std::sqrt(lengthSquared));
  return numerator / ((length * length) * length);
}

template <typename Scalar, typename Wide = Scalar>
Scalar LevelSetCurvature3D(const std::array<Scalar, 3>& gradient,
                          const SymmetricHessian3<Scalar>& h) {
  const std::array<Scalar, 3> second{h.xx, h.yy, h.zz};
  Scalar mixed[3][3]{};
  mixed[0][1] = mixed[1][0] = h.xy;
  mixed[0][2] = mixed[2][0] = h.xz;
  mixed[1][2] = mixed[2][1] = h.yz;
  return LevelSetCurvature3D<Scalar, Wide>(gradient, second, mixed);
}

}  // namespace veng
