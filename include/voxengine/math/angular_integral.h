#pragma once

#include <cmath>
#include <stdexcept>
#include <type_traits>

namespace veng {

struct AngularSample {
  double value = 0.0;
  double weight = 0.0;
};

struct AngularTolerance {
  double absolute;
  double relativePercent;
  double minimumAngle;
};

/// Integrate value and weight independently against d(angle)/(2*pi).
/// A negative sweep wraps forward once. Sample angles stay unwrapped.
/// A full turn reuses the first sample at the seam.
/// Only value controls refinement. Partial rounds each term and subtree sum.
template <class Partial = double, class Sample>
AngularSample IntegrateAngle(double begin, double sweep, unsigned intervals,
                             AngularTolerance tolerance, Sample&& sample) {
  static_assert(std::is_same_v<Partial, float> || std::is_same_v<Partial, double>);
  constexpr double turn = 6.283185307179586;
  if (sweep < 0.0) sweep += turn;
  if (!std::isfinite(begin) || !(sweep >= 0.0 && sweep <= turn) || intervals == 0 ||
      !(tolerance.absolute >= 0.0 && tolerance.relativePercent >= 0.0 &&
        tolerance.minimumAngle > 0.0))
    throw std::invalid_argument("invalid angular integration range or tolerance");
  if (sweep == 0.0) return {};

  const auto integrate = [&](auto& self, double a, double b, AngularSample left,
                             AngularSample right) -> AngularSample {
    const double span = b - a;
    const double difference = std::fabs(left.value - right.value);
    const double scale = std::fmax(std::fabs(left.value), std::fabs(right.value));
    const double middle = (a + b) * 0.5;
    if (difference <= tolerance.absolute ||
        100.0 * difference / scale <= tolerance.relativePercent ||
        span < tolerance.minimumAngle || middle <= a || middle >= b) {
      const double factor = span * 0.5 / turn;
      const auto trapezoid = [factor](double x, double y) {
        return static_cast<Partial>(static_cast<Partial>(x * factor) +
                                    static_cast<Partial>(y * factor));
      };
      return {trapezoid(left.value, right.value), trapezoid(left.weight, right.weight)};
    }
    const AngularSample center = sample(middle);
    const auto first = self(self, a, middle, left, center);
    const auto second = self(self, middle, b, center, right);
    return {static_cast<Partial>(first.value + second.value),
            static_cast<Partial>(first.weight + second.weight)};
  };

  const double step = sweep / intervals;
  const AngularSample first = sample(begin);
  AngularSample left = first, total{};
  double a = begin;
  for (unsigned i = 0; i < intervals; ++i) {
    const bool last = i + 1 == intervals;
    const double b = begin + (last ? sweep : (i + 1) * step);
    const AngularSample right = last && sweep == turn ? first : sample(b);
    const auto part = integrate(integrate, a, b, left, right);
    total.value += part.value;
    total.weight += part.weight;
    left = right;
    a = b;
  }
  return total;
}

}  // namespace veng
