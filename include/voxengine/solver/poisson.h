#pragma once
#include <utility>
#include "voxengine/math/laplacian.h"
#include "voxengine/solver/cartesian.h"
#include "voxengine/solver/multigrid.h"
#include "voxengine/solver/pcg.h"

namespace veng {
// Solve -Laplacian(u) = source. Fixed sites carry prescribed values.
// Missing exterior faces are insulating. Report the recomputed relative residual.
inline PcgResult SolvePoisson3(const CartesianGrid& g, const std::vector<unsigned char>& fixed,
                               const std::vector<double>& prescribed,
                               const std::vector<double>& source, int iterations = 200,
                               double tolerance = 1.e-10) {
  g.Check(fixed);
  g.Check(prescribed);
  g.Check(source);
  if (iterations <= 0 || !(tolerance > 0 && tolerance < 1))
    throw std::invalid_argument("invalid Poisson tolerance");
  const auto map = BuildSelectedIndex<int>(fixed.size(), [&](std::size_t i) {
    if (!std::isfinite(fixed[i] ? prescribed[i] : source[i]))
      throw std::invalid_argument("nonfinite Poisson data");
    return !fixed[i];
  });
  if (map.count == g.count) throw std::invalid_argument("Poisson solve requires a fixed site");
  if (!map.count) return {prescribed, PcgStatus::Converged, 0, 0};
  std::vector<GridStencil3> rows(map.count);
  std::vector<double> rhs(map.count);
  const double w = 1 / (g.dx * g.dx);
  for (int i = 0; i < g.count; ++i) {
    if (fixed[i]) continue;
    const int row = map.index[i];
    rhs[row] = source[i];
    g.Faces(i, [&](int j, int axis, int sign) {
      rows[row].diagonal += w;
      if (fixed[j])
        rhs[row] += w * prescribed[j];
      else if (sign > 0)
        rows[row].positive[axis] = w;
    });
  }
  Multigrid3 matrix({std::size_t(g.nx), std::size_t(g.ny), std::size_t(g.nz)}, map.index,
                    std::move(rows));
  auto result = SolvePcg(matrix, rhs, iterations, tolerance * .5);
  std::vector<double> product(map.count);
  matrix.Multiply(result.solution, product);
  double norm = 0, error = 0;
  for (int i = 0; i < map.count; ++i) {
    norm = std::hypot(norm, rhs[i]);
    error = std::hypot(error, product[i] - rhs[i]);
  }
  result.relativeResidual = norm > 0 ? error / norm : error;
  if (!std::isfinite(result.relativeResidual))
    result.status = PcgStatus::Breakdown;
  else if (result.status == PcgStatus::Converged && result.relativeResidual > tolerance)
    result.status = PcgStatus::IterationLimit;
  auto full = prescribed;
  ScatterIndexedValues(fixed.size(), map.index, result.solution, full);
  result.solution = std::move(full);
  return result;
}
}  // namespace veng
