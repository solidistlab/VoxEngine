#pragma once

#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <vector>

namespace veng {

enum class PcgStatus { Converged, IterationLimit, Breakdown };

struct PcgResult {
  std::vector<double> solution;
  PcgStatus status = PcgStatus::IterationLimit;
  int iterations = 0;
  double relativeResidual = 1;
};

// Zero initial guess. Apply writes M^-1 r. Multiply writes Ap and returns p^T Ap.
template <class System>
PcgResult SolvePcg(System& system, std::vector<double> r, int maxIterations,
                   double relativeTolerance) {
  if (maxIterations <= 0 || relativeTolerance < 0 || !std::isfinite(relativeTolerance))
    throw std::invalid_argument("invalid PCG stopping criteria");
  const auto dot = [](const auto& a, const auto& b) {
    double sum = 0;
    for (std::size_t i = 0; i < a.size(); ++i)
      sum += a[i] * b[i];
    return sum;
  };
  double initial = dot(r, r);
  PcgResult result;
  auto& x = result.solution;
  x.resize(r.size());
  double scale = 1;
  // Rescale only when the squared norm underflows or overflows.
  if (!std::isnormal(initial)) {
    scale = 0;
    for (const double value : r) {
      if (!std::isfinite(value)) {
        result.status = PcgStatus::Breakdown;
        return result;
      }
      if (std::abs(value) > scale) scale = std::abs(value);
    }
    if (scale == 0) {
      result.status = PcgStatus::Converged;
      result.relativeResidual = 0;
      return result;
    }
    for (auto& value : r) value /= scale;
    initial = dot(r, r);
  }
  std::vector<double> p(r.size()), work(r.size());
  double previous = 0;
  for (int step = 0; step < maxIterations; ++step) {
    system.Apply(r, work);
    if (work.size() != r.size())
      throw std::invalid_argument("PCG preconditioner changed vector size");
    const double rho = dot(r, work);
    const double beta = step ? rho / previous : 0;
    if (!(rho > 0) || !std::isfinite(rho) || !std::isfinite(beta)) {
      result.status = PcgStatus::Breakdown;
      break;
    }
    for (std::size_t i = 0; i < r.size(); ++i)
      p[i] = work[i] + beta * p[i];
    const double curvature = system.Multiply(p, work);
    if (work.size() != r.size())
      throw std::invalid_argument("PCG matrix product changed vector size");
    if (!(curvature > 0) || !std::isfinite(curvature)) {
      result.status = PcgStatus::Breakdown;
      break;
    }
    const double alpha = rho / curvature;
    if (!std::isfinite(alpha)) {
      result.status = PcgStatus::Breakdown;
      break;
    }
    double squared = 0;
    for (std::size_t i = 0; i < r.size(); ++i) {
      x[i] += alpha * p[i];
      r[i] -= alpha * work[i];
      squared += r[i] * r[i];
    }
    result.iterations = step + 1;
    result.relativeResidual = std::sqrt(squared / initial);
    if (!std::isfinite(result.relativeResidual)) {
      result.status = PcgStatus::Breakdown;
      break;
    }
    if (result.relativeResidual <= relativeTolerance) {
      result.status = PcgStatus::Converged;
      break;
    }
    previous = rho;
  }
  if (scale != 1) {
    for (auto& value : x) {
      value *= scale;
      if (!std::isfinite(value)) result.status = PcgStatus::Breakdown;
    }
  }
  return result;
}

}  // namespace veng
