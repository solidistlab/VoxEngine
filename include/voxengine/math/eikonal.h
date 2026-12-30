#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <type_traits>

namespace veng {

/// Solve sum((u-a_i)^2) = step^2 for 1..Dim finite upwind neighbors.
/// Supply a positive finite step. The caller selects neighbors and clamps results.
template <typename Scalar, std::size_t Dim, typename Wide = double>
Scalar SolveIsotropicEikonal(std::array<Scalar, Dim> neighbors,
                            std::size_t count, Scalar step) {
  static_assert(std::is_floating_point_v<Scalar> && std::is_floating_point_v<Wide>);
  static_assert(Dim >= 1 && Dim <= 3);
  if (count == 0 || count > Dim) throw std::invalid_argument("invalid Eikonal neighbor count");
  if (count == 1) return neighbors[0] + step;
  std::sort(neighbors.begin(), neighbors.begin() + count);
  const auto solveTwo = [step](Scalar first, Scalar second) {
    const Wide a = first, b = second, h = step;
    const Wide delta = a - b;
    if (std::fabs(delta) >= h) return static_cast<Scalar>(std::fmin(a, b) + h);
    return static_cast<Scalar>((a + b + std::sqrt((h + h) * h - delta * delta)) * Wide{0.5});
  };
  Scalar candidate = neighbors[0] + step;
  if (candidate > neighbors[1]) candidate = solveTwo(neighbors[0], neighbors[1]);
  if (count == 3 && candidate > neighbors[2]) {
    const Wide a = neighbors[0], b = neighbors[1], c = neighbors[2], h = step;
    const Wide linear = Wide{-2} * (a + b + c);
    const Wide discriminant = linear * linear - Wide{12} * (a * a + b * b + c * c - h * h);
    candidate = discriminant >= Wide{0}
                    ? static_cast<Scalar>((std::sqrt(discriminant) - linear) * Wide{0.5} / Wide{3})
                    : neighbors[0] + step;
  }
  return candidate;
}

}  // namespace veng
