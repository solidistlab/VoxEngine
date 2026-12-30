#pragma once
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <utility>


namespace veng {

template <class Time, class Scalar> struct AdaptiveStepLimits {
  Time requestedDt{};
  Scalar cfl{};
  bool forceDt = false;
  Time forcedDt{};
};
template <class Time, class Scalar> struct AdaptiveStepSelection {
  Time retainedDt{};
  Scalar leafDt{};
  Scalar acceptanceBound{};
  bool done = false;
};

// Adapters may override rounding, validation, tie handling and acceptance margins.
template <class Time, class Scalar> struct ScalarStepArithmetic {
  void Validate(Scalar cfl) const {
    if (!(cfl > Scalar{0}) || !std::isfinite(cfl))
      throw std::invalid_argument("CFL must be finite and positive");
  }
  bool Stationary(Scalar actual) const { return actual == Scalar{0}; }
  AdaptiveStepSelection<Time, Scalar> Stopped() const { return {Time{}, Scalar{}, Scalar{}, true}; }
  Time Bound(Scalar cfl, Scalar effective) const {
    if (!(effective > Scalar{0}) || !std::isfinite(effective))
      throw std::invalid_argument("effective speed must be finite and positive");
    return Time(cfl) / Time(effective);
  }
  void CheckTime(Time time) const {
    if (!(time > Time{0}) || !std::isfinite(time))
      throw std::invalid_argument("timestep must be finite and positive");
  }
  Time Choose(Time requested, Time bound) const { return requested < bound ? requested : bound; }
  Scalar Leaf(Time time) const { return static_cast<Scalar>(time); }
  Scalar Acceptance(Scalar cfl, Time time) const { return static_cast<Scalar>(Time(cfl) / time); }
};

template <class Time, class Scalar, class Arithmetic = ScalarStepArithmetic<Time, Scalar>>
AdaptiveStepSelection<Time, Scalar> MakeStepSelection(
    Scalar cfl, Time retained, Arithmetic op = {}) {
  op.CheckTime(retained);
  return {retained, op.Leaf(retained), op.Acceptance(cfl, retained), false};
}
template <class Time, class Scalar, class Arithmetic = ScalarStepArithmetic<Time, Scalar>>
AdaptiveStepSelection<Time, Scalar> SelectCflTimestep(
    const AdaptiveStepLimits<Time, Scalar>& limits, Scalar effective, Scalar actual,
    Arithmetic op = {}) {
  op.Validate(limits.cfl);
  if (op.Stationary(actual)) return op.Stopped();
  const Time bound = limits.forceDt ? limits.forcedDt : op.Bound(limits.cfl, effective);
  return MakeStepSelection(limits.cfl, op.Choose(limits.requestedDt, bound), op);
}
template <class Time, class Scalar, class Arithmetic = ScalarStepArithmetic<Time, Scalar>>
bool AcceptCflTimestep(const AdaptiveStepLimits<Time, Scalar>& limits,
                       Time retained, Scalar effective, Arithmetic op = {}) {
  return limits.forceDt || op.Acceptance(limits.cfl, retained) >= effective;
}
template <class Time, class Scalar, class Arithmetic = ScalarStepArithmetic<Time, Scalar>>
AdaptiveStepSelection<Time, Scalar> RetryCflTimestep(
    const AdaptiveStepLimits<Time, Scalar>& limits, Scalar effective, Arithmetic op = {}) {
  op.Validate(limits.cfl);
  return MakeStepSelection(limits.cfl,
      limits.forceDt ? limits.forcedDt : op.Bound(limits.cfl, effective), op);
}


}  // namespace veng
