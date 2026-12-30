#pragma once

namespace veng {

struct AdvanceEveryValue {
  template <typename Scalar> bool operator()(Scalar) const noexcept { return true; }
};
struct KeepUpdatedValue {
  template <typename Scalar> Scalar operator()(Scalar value) const noexcept { return value; }
};

/// Use equal-length ranges. Only exact in-place overlap is safe.
/// Finalize inactive values too. Preserve grouping for bitwise replay.
template <typename Input, typename Rhs, typename Output, typename Scalar,
          typename Active = AdvanceEveryValue, typename Finalize = KeepUpdatedValue>
void RungeKutta2Stage1(Input first, Input last, Rhs rhs, Scalar timestep,
                     Output output, Active active = {}, Finalize finalize = {}) {
  for (; first != last; ++first, ++rhs, ++output) {
    auto value = *first;
    if (active(value)) value = value + timestep * *rhs;
    *output = finalize(value);
  }
}

template <typename Input, typename Rhs, typename Stage1, typename Output, typename Scalar,
          typename Active = AdvanceEveryValue, typename Finalize = KeepUpdatedValue>
void RungeKutta2Stage2(Input first, Input last, Rhs rhs, Stage1 stage1, Scalar timestep,
                     Output output, Active active = {}, Finalize finalize = {}) {
  for (; first != last; ++first, ++rhs, ++stage1, ++output) {
    auto value = *first;
    if (active(value)) value = ((value + *stage1) + timestep * *rhs) * Scalar{0.5};
    *output = finalize(value);
  }
}

}  // namespace veng
