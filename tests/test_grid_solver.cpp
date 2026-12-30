#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include "voxengine/solver/multigrid.h"
#include "voxengine/solver/pcg.h"

namespace {
void Check(bool condition) {
  if (!condition)
    throw std::runtime_error("grid solver check failed");
}

struct Diagonal {
  void Apply(const std::vector<double>& b, std::vector<double>& x) { x = b; }
  double Multiply(const std::vector<double>& x, std::vector<double>& y) const {
    y = {x[0], factor * x[1]};
    return x[0] * y[0] + x[1] * y[1];
  }
  double factor = 4;
};

void Iteration() {
  Diagonal a;
  const auto zero = veng::SolvePcg(a, {0, 0}, 1, 0);
  Check(zero.status == veng::PcgStatus::Converged && zero.iterations == 0);
  Check(veng::SolvePcg(a, {1, 4}, 1, 1e-12).status == veng::PcgStatus::IterationLimit);
  const auto solved = veng::SolvePcg(a, {1, 4}, 2, 1e-12);
  Check(solved.status == veng::PcgStatus::Converged && solved.iterations == 2);
  Check(std::abs(solved.solution[0] - 1) < 1e-12);
  Check(std::abs(solved.solution[1] - 1) < 1e-12);
  const double nan = std::numeric_limits<double>::quiet_NaN();
  Check(veng::SolvePcg(a, {nan, 0}, 1, 0).status == veng::PcgStatus::Breakdown);
  a.factor = -1;
  Check(veng::SolvePcg(a, {0, 1}, 1, 0).status == veng::PcgStatus::Breakdown);
}

void ExtremeRightHandSides() {
  Diagonal a;
  for (double value : {1e-200, 1e-160, -1e200}) {
    const auto solved = veng::SolvePcg(a, {value, 4 * value}, 2, 1e-12);
    Check(solved.status == veng::PcgStatus::Converged);
    for (double x : solved.solution)
      Check(std::abs(x / value - 1) < 1e-12);
    const auto partial = veng::SolvePcg(a, {value, 4 * value}, 1, 0);
    Check(partial.status == veng::PcgStatus::IterationLimit);
    Check(std::abs(partial.solution[0] / value - 17.0 / 65.0) < 1e-12);
  }
  const auto inf = std::numeric_limits<double>::infinity();
  Check(veng::SolvePcg(a, {inf, 1}, 1, 0).status == veng::PcgStatus::Breakdown);
}

void InvalidCallbacks() {
  enum Failure { Indefinite, ShortPreconditioner, ShortProduct };
  struct System {
    Failure failure;
    bool multiplied = false;
    void Apply(const std::vector<double>& r, std::vector<double>& z) const {
      if (failure == ShortPreconditioner) z.clear();
      else z[0] = failure == Indefinite ? -r[0] : r[0];
    }
    double Multiply(const std::vector<double>&, std::vector<double>& y) {
      multiplied = true;
      y.clear();
      return 1;
    }
  };
  System indefinite{Indefinite};
  Check(veng::SolvePcg(indefinite, {1}, 1, 0).status == veng::PcgStatus::Breakdown);
  Check(!indefinite.multiplied);
  for (auto failure : {ShortPreconditioner, ShortProduct}) {
    System badSize{failure};
    try {
      veng::SolvePcg(badSize, {1}, 1, 0);
      throw std::runtime_error("accepted a mismatched PCG vector");
    } catch (const std::invalid_argument&) {
      Check(badSize.multiplied == (failure == ShortProduct));
    }
  }
}

void UnevenGrid() {
  constexpr int nx = 9, ny = 7, nz = 5;
  std::vector<int> index(nx * ny * nz, -1);
  int count = 0;
  for (int i = 0; i < nx * ny * nz; ++i)
    if (i % 13)
      index[i] = count++;
  std::vector<veng::GridStencil3> rows(count);
  std::vector<double> rhs(count, 1.0);
  for (auto& row : rows)
    row.diagonal = 1;
  for (int cell = 0; cell < nx * ny * nz; ++cell) {
    const int i = index[cell];
    if (i < 0)
      continue;
    const auto connect = [&](int axis, int offset) {
      const int j = index[cell + offset];
      if (j < 0)
        return;
      const double w = axis + 1;
      rows[i].positive[axis] = w;
      rows[i].diagonal += w;
      rows[j].diagonal += w;
    };
    if (cell % nx + 1 < nx)
      connect(0, 1);
    if (cell / nx % ny + 1 < ny)
      connect(1, nx);
    if (cell / (nx * ny) + 1 < nz)
      connect(2, nx * ny);
  }
  veng::Multigrid3 grid({nx, ny, nz}, index, std::move(rows));
  const auto result = veng::SolvePcg(grid, rhs, 100, 1e-12);
  Check(result.status == veng::PcgStatus::Converged);
  for (double value : result.solution)
    Check(std::abs(value - 1) < 1e-10);
  std::vector<double> applied(count);
  grid.Multiply(result.solution, applied);
  for (double value : applied)
    Check(std::abs(value - 1) < 1e-10);
}

void BoundaryFaces() {
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<veng::GridStencil3> rows(8);
    for (auto& row : rows) row.diagonal = 2;
    rows[std::size_t{1} << axis].positive[axis] = 1;
    try {
      veng::Multigrid3 grid({2, 2, 2}, {0, 1, 2, 3, 4, 5, 6, 7}, std::move(rows));
    } catch (const std::invalid_argument&) {
      continue;
    }
    throw std::runtime_error("accepted a face beyond the grid boundary");
  }
}

void InvalidFace() {
  std::vector<veng::GridStencil3> rows(1);
  rows[0].diagonal = 2;
  rows[0].positive[0] = 1;
  try {
    veng::Multigrid3 grid({2, 1, 1}, {0, -1}, std::move(rows));
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("accepted a face to a hole");
}
}  // namespace

int main() {
  Iteration();
  ExtremeRightHandSides();
  InvalidCallbacks();
  UnevenGrid();
  BoundaryFaces();
  InvalidFace();
}
