#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace veng {
// Unit step with two finite upwind neighbors and positive axis weights.
inline float SolveWeightedEikonal2(const std::array<float, 2>& neighbors,
                                   const std::array<float, 2>& weights) {
  const double first = neighbors[0];
  const double second = neighbors[1];
  const double delta = first - second;
  if (weights[0] == 1.0F && weights[1] == 1.0F) {
    return std::fabs(delta) >= 1.0
        ? std::min(neighbors[0], neighbors[1]) + 1.0F
        : static_cast<float>((first + second + std::sqrt(2.0 - delta * delta)) * 0.5);
  }
  const double wx = weights[0], wy = weights[1];
  if (first + 1.0 / wx <= second) return static_cast<float>(first + 1.0 / wx);
  if (second + 1.0 / wy <= first) return static_cast<float>(second + 1.0 / wy);
  const double a = wx * wx, b = wy * wy;
  return static_cast<float>((a * first + b * second +
      std::sqrt((a + b) - a * b * delta * delta)) / (a + b));
}

template <class Scalar>
struct WeightedUpwindSample {
  Scalar value;
  Scalar weight;
};
// The caller selects coefficients, repairs the stencil and clips the result.
inline float SolveWeightedEikonal3(
    std::array<WeightedUpwindSample<float>, 3> coefficients, size_t count,
    float center, float step) {
  float candidate = center;
  if (count > 0) {
    if (count >= 2 && coefficients[0].value > coefficients[1].value)
      std::swap(coefficients[0], coefficients[1]);
    if (count == 3) {
      if (coefficients[1].value > coefficients[2].value)
        std::swap(coefficients[1], coefficients[2]);
      if (coefficients[0].value > coefficients[1].value)
        std::swap(coefficients[0], coefficients[1]);
    }
    const float a = coefficients[0].value, wa = coefficients[0].weight;
    candidate = step / wa + a;
    if (count >= 2 && candidate > coefficients[1].value) {
      const float b = coefficients[1].value, wb = coefficients[1].weight;
      if (count == 2) {
        const double aa = static_cast<float>(wa * wa),
                     bb = static_cast<float>(wb * wb),
                     step2 = static_cast<float>(step * step);
        const float delta = a - b;
        candidate = static_cast<float>(
            (aa * a + bb * b +
             std::sqrt(static_cast<double>(step2 * (aa + bb) -
                                           aa * bb * delta * delta))) /
            (aa + bb));
      } else {
        const double aa = static_cast<float>(wa * wa),
                     bb = static_cast<float>(wb * wb);
        const double step2 = static_cast<float>(step * step);
        const float delta = a - b;
        const double cross = delta * (aa * bb * delta);
        const double sum = a * aa + b * bb;
        candidate = static_cast<float>(
            (std::sqrt((aa + bb) * step2 - cross) + sum) / (aa + bb));
        const float c = coefficients[2].value;
        if (candidate > c) {
          const double cc = static_cast<float>(coefficients[2].weight *
                                               coefficients[2].weight);
          const float bc = b - c, ca = c - a;
          candidate = static_cast<float>(
              (sum + cc * c +
               std::sqrt(step2 * (aa + bb + cc) -
                         (cross + bb * cc * bc * bc + aa * cc * ca * ca))) /
              (aa + bb + cc));
        }
      }
    }
  }
  return candidate;
}
inline double SolveWeightedQuadratic3(const std::array<double, 3>& neighbors,
                                      const std::array<double, 3>& rates,
                                      size_t count, double fallback) {
  const double rate0Square = rates[0] * rates[0];
  const double rate1Square = rates[1] * rates[1];
  const double weighted0 = rate0Square * neighbors[0];
  const double weighted1 = rate1Square * neighbors[1];
  double a = rate0Square + rate1Square;
  double weighted = weighted0 + weighted1;
  double constant = neighbors[0] * weighted0 + neighbors[1] * weighted1;
  if (count == 3) {
    const double rate2Square = rates[2] * rates[2];
    const double weighted2 = rate2Square * neighbors[2];
    a += rate2Square;
    weighted += weighted2;
    constant += neighbors[2] * weighted2;
  }
  constant -= 1.0;
  const double b = weighted * -2.0;
  const double discriminant = b * b - 4.0 * a * constant;
  if (discriminant < 0.0) return fallback;
  return (std::sqrt(discriminant) - b) * 0.5 / a;
}
}  // namespace veng
