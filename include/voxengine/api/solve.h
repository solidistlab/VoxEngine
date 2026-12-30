#pragma once

#include <cmath>
#include <cstddef>
#include <stdexcept>

namespace veng::api {

struct SolveOptions {
  std::size_t max_iterations = 1000;
  double absolute_tolerance = 0.0;
  double relative_tolerance = 1.0e-6;
};

enum class SolveStatus { Running, Converged, IterationLimit, NonFiniteResidual, Stopped };

struct SolveInfo {
  SolveStatus status = SolveStatus::Running;
  std::size_t iterations = 0;
  double initial_residual = 0.0;
  double residual = 0.0;
};

struct ContinueIterations {
  bool operator()(const SolveInfo&) const noexcept { return true; }
};

/// Steps start at one. A zero limit or terminal initial residual skips updates.
/// Observe each completed step. Convergence and nonfinite residuals override
/// observer stops. Exceptions preserve completed updates.
template <class Step, class Observe = ContinueIterations>
SolveInfo Solve(const SolveOptions& options, double initial_residual, Step step,
                Observe observe = {}) {
  if (!std::isfinite(options.absolute_tolerance) || options.absolute_tolerance < 0.0 ||
      !std::isfinite(options.relative_tolerance) || options.relative_tolerance < 0.0)
    throw std::invalid_argument("iteration tolerances must be finite and non-negative");
  if (std::isfinite(initial_residual) && initial_residual < 0.0)
    throw std::invalid_argument("iteration residual must be non-negative");

  SolveInfo info{SolveStatus::Running, 0, initial_residual, initial_residual};
  const auto classify = [&] {
    if (!std::isfinite(info.residual)) return SolveStatus::NonFiniteResidual;
    if (info.residual <= options.absolute_tolerance ||
        (options.relative_tolerance > 0.0 &&
         info.residual <= initial_residual * options.relative_tolerance))
      return SolveStatus::Converged;
    return SolveStatus::Running;
  };
  info.status = classify();
  if (info.status != SolveStatus::Running) return info;
  while (info.iterations < options.max_iterations) {
    const double residual = step(info.iterations + 1);
    ++info.iterations;
    info.residual = residual;
    if (std::isfinite(residual) && residual < 0.0)
      throw std::invalid_argument("iteration residual must be non-negative");
    info.status = classify();
    if (info.status == SolveStatus::Running && info.iterations == options.max_iterations)
      info.status = SolveStatus::IterationLimit;
    const bool keep_going = observe(info);
    if (info.status != SolveStatus::Running) {
      if (!keep_going && info.status == SolveStatus::IterationLimit)
        info.status = SolveStatus::Stopped;
      return info;
    }
    if (!keep_going) {
      info.status = SolveStatus::Stopped;
      return info;
    }
  }
  info.status = SolveStatus::IterationLimit;
  return info;
}

}  // namespace veng::api
