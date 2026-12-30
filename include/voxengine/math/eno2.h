#pragma once

#include <cmath>
#include <type_traits>

namespace veng {

template <typename Scalar>
struct OneSidedDerivativePair {
  Scalar minus = Scalar{0};
  Scalar plus = Scalar{0};
};

/// NaN and excluded samples can select different branches.
enum class StencilSampleState { Usable, Excluded, Unordered };
struct AllStencilSamplesUsable {
  template <typename Scalar>
  StencilSampleState operator()(Scalar) const noexcept { return StencilSampleState::Usable; }
};

template <typename Scalar>
struct ScalarStencilArithmetic {
  Scalar Add(Scalar a, Scalar b) const { return a + b; }
  Scalar Sub(Scalar a, Scalar b) const { return a - b; }
  Scalar Mul(Scalar a, Scalar b) const { return a * b; }
  Scalar Min(Scalar a, Scalar b) const { return std::fmin(a, b); }
  Scalar Max(Scalar a, Scalar b) const { return std::fmax(a, b); }
  Scalar Negate(Scalar value) const { return -value; }
};

/// Minmod ENO2 uses five unit-spaced samples. Supply a pure classifier,
/// repair boundaries and rescale derivatives for grid spacing.
template <typename Scalar, typename Classify = AllStencilSamplesUsable,
          typename Arithmetic = ScalarStencilArithmetic<Scalar>>
OneSidedDerivativePair<Scalar> Eno2OneSidedDerivatives(
    Scalar minusTwo, Scalar minusOne, Scalar center, Scalar plusOne,
    Scalar plusTwo, Classify classify = {}, Arithmetic op = {}) {
  static_assert(std::is_floating_point_v<Scalar>);
  const auto minusTwoState = classify(minusTwo);
  const auto minusOneState = classify(minusOne);
  const auto plusOneState = classify(plusOne);
  const auto plusTwoState = classify(plusTwo);
  OneSidedDerivativePair<Scalar> result;
  result.minus = op.Sub(center, minusOne);
  if (plusOneState == StencilSampleState::Usable) {
    if (minusTwoState != StencilSampleState::Excluded) {
      const Scalar rightSecond = op.Add(op.Sub(plusOne, op.Add(center, center)), minusOne);
      const Scalar leftSecond = op.Add(op.Sub(center, op.Add(minusOne, minusOne)), minusTwo);
      if (op.Mul(leftSecond, rightSecond) > Scalar{0}) {
        const Scalar limited = Scalar{0} <= rightSecond ? op.Min(leftSecond, rightSecond) : op.Max(leftSecond, rightSecond);
        result.minus = op.Add(result.minus, op.Mul(limited, Scalar{0.5}));
      }
    }
  } else if (minusTwoState != StencilSampleState::Excluded) {
    result.minus = op.Add(op.Sub(op.Mul(Scalar{1.5}, center), op.Add(minusOne, minusOne)), op.Mul(minusTwo, Scalar{0.5}));
  }
  result.plus = op.Sub(plusOne, center);
  if (minusOneState == StencilSampleState::Usable) {
    if (plusTwoState != StencilSampleState::Excluded) {
      const Scalar leftSecond = op.Add(op.Sub(plusOne, op.Add(center, center)), minusOne);
      const Scalar rightSecond = op.Add(op.Sub(plusTwo, op.Add(plusOne, plusOne)), center);
      if (op.Mul(rightSecond, leftSecond) > Scalar{0}) {
        const Scalar limited = Scalar{0} <= rightSecond ? op.Min(rightSecond, leftSecond) : op.Max(rightSecond, leftSecond);
        result.plus = op.Sub(result.plus, op.Mul(limited, Scalar{0.5}));
      }
    }
  } else if (plusTwoState != StencilSampleState::Excluded) {
    result.plus = op.Negate(op.Add(op.Sub(op.Mul(Scalar{1.5}, center), op.Add(plusOne, plusOne)), op.Mul(plusTwo, Scalar{0.5})));
  }
  if (minusOneState == StencilSampleState::Usable) {
    if (plusOneState == StencilSampleState::Excluded) result.plus = result.minus;
  } else if (plusOneState == StencilSampleState::Usable) {
    result.minus = result.plus;
  } else {
    result = {};
  }
  return result;
}

}  // namespace veng
