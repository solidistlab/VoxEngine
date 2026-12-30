#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

namespace veng {
// Symmetric seven-point stencil. Store each face once, at its lower endpoint.
struct GridStencil3 {
  double diagonal = 0;
  std::array<double, 3> positive{};

private:
  friend class Multigrid3;
  int next[3]{};
  int previous[3]{-1, -1, -1};
  double inverse = 0;
};

// Galerkin aggregation in 2x2x2 blocks. Negative indices mark inactive cells.
class Multigrid3 {
public:
  Multigrid3(std::array<std::size_t, 3> shape, const std::vector<int>& index,
             std::vector<GridStencil3> stencil)
      : rows_(std::move(stencil)) {
    std::size_t size = 1;
    for (auto n : shape) {
      if (!n || size > static_cast<std::size_t>((std::numeric_limits<int>::max)()) / n)
        throw std::invalid_argument("invalid grid dimensions");
      size *= n;
    }
    if (index.size() != size)
      throw std::invalid_argument("grid index size mismatch");
    Build(shape, index);
  }

private:
  void Build(std::array<std::size_t, 3> shape, const std::vector<int>& index) {
    const std::array<std::size_t, 3> stride{1, shape[0], shape[0] * shape[1]};
    const std::array<std::size_t, 3> half{(shape[0] + 1) / 2, (shape[1] + 1) / 2,
                                          (shape[2] + 1) / 2};
    const bool coarsen = rows_.size() > 32;
    std::vector<int> coarse_index(coarsen ? half[0] * half[1] * half[2] : 0, -1);
    if (coarsen) parent_.resize(rows_.size());

    std::size_t rowIndex = 0;
    const auto addRow = [&](std::size_t cell, const std::array<std::size_t, 3>& pos) {
      const int i = index[cell];
      if (i < 0) return;
      if (rowIndex >= rows_.size() || static_cast<std::size_t>(i) != rowIndex)
        throw std::invalid_argument("grid rows must follow x-fast order");
      auto& row = rows_[rowIndex++];
      for (int axis = 0; axis < 3; ++axis) {
        const double weight = row.positive[axis];
        if (!weight) continue;
        if (!(weight > 0) || !std::isfinite(weight) || pos[axis] + 1 == shape[axis])
          throw std::invalid_argument("invalid grid face");
        const int j = index[cell + stride[axis]];
        if (j <= i || static_cast<std::size_t>(j) >= rows_.size())
          throw std::invalid_argument("grid face has no active neighbor");
        row.next[axis] = j;
        rows_[j].previous[axis] = i;
      }
      if (!(row.diagonal > 0) || !std::isfinite(row.diagonal))
        throw std::domain_error("invalid grid diagonal");
      row.inverse = 1.0 / row.diagonal;
      if (coarsen) {
        const auto block = pos[0] / 2 + half[0] * (pos[1] / 2 + half[1] * (pos[2] / 2));
        coarse_index[block] = 0;
        parent_[i] = static_cast<int>(block);
      }
    };
    std::size_t cell = 0;
    for (std::size_t z = 0; z < shape[2]; ++z)
      for (std::size_t y = 0; y < shape[1]; ++y)
        for (std::size_t x = 0; x < shape[0]; ++x)
          addRow(cell++, {x, y, z});
    if (rowIndex != rows_.size())
      throw std::invalid_argument("grid row count mismatch");
    if (!coarsen) return;

    int count = 0;
    // Number by coordinate even if an aggregate lacks its first child.
    for (auto& id : coarse_index)
      if (id == 0)
        id = count++;
    for (auto& block : parent_)
      block = coarse_index[block];
    if (static_cast<std::size_t>(count) == rows_.size())
      return;
    std::vector<GridStencil3> coarseRows(count);
    rhs_.resize(count);
    correction_.resize(count);
    for (std::size_t i = 0; i < rows_.size(); ++i) {
      const auto& row = rows_[i];
      const int a = parent_[i];
      double d = row.diagonal;
      for (int axis = 0; axis < 3; ++axis) {
        const double w = row.positive[axis];
        if (!w)
          continue;
        const int b = parent_[row.next[axis]];
        if (a == b)
          d -= 2 * w;
        else
          coarseRows[a].positive[axis] += w;
      }
      coarseRows[a].diagonal += d;
    }
    coarse_ = std::make_unique<Multigrid3>(half, coarse_index, std::move(coarseRows));
  }

public:
  double Multiply(const std::vector<double>& x, std::vector<double>& y) const {
    CheckSize(x, y);
    double dot = 0;
    for (std::size_t i = 0; i < rows_.size(); ++i) {
      const auto& row = rows_[i];
      y[i] = row.diagonal * x[i] - Lower(row, x) - Upper(row, x);
      dot += x[i] * y[i];
    }
    return dot;
  }

  void Apply(const std::vector<double>& b, std::vector<double>& x) {
    CheckSize(b, x);
    // Symmetric Gauss-Seidel sweeps. The forward residual is -U*x.
    for (std::size_t i = 0; i < rows_.size(); ++i)
      x[i] = (b[i] + Lower(rows_[i], x)) * rows_[i].inverse;
    if (coarse_) {
      std::fill(rhs_.begin(), rhs_.end(), 0.0);
      for (std::size_t i = 0; i < rows_.size(); ++i)
        rhs_[parent_[i]] += Upper(rows_[i], x);
      coarse_->Apply(rhs_, correction_);
      // Block-constant interpolation doubles the coarse energy.
      for (std::size_t i = 0; i < rows_.size(); ++i)
        x[i] += 2.0 * correction_[parent_[i]];
    }
    for (std::size_t i = rows_.size(); i-- > 0;)
      x[i] = (b[i] + Lower(rows_[i], x) + Upper(rows_[i], x)) * rows_[i].inverse;
  }

private:
  void CheckSize(const std::vector<double>& x, const std::vector<double>& y) const {
    if (x.size() != rows_.size() || y.size() != rows_.size() || &x == &y)
      throw std::invalid_argument("expected distinct grid vectors of row count");
  }

  double Lower(const GridStencil3& r, const std::vector<double>& x) const {
    double v = 0;
    for (int a = 0; a < 3; ++a) {
      const auto p = r.previous[a];
      if (p >= 0)
        v += rows_[p].positive[a] * x[p];
    }
    return v;
  }
  static double Upper(const GridStencil3& r, const std::vector<double>& x) {
    return r.positive[0] * x[r.next[0]] + r.positive[1] * x[r.next[1]] +
           r.positive[2] * x[r.next[2]];
  }
  std::vector<GridStencil3> rows_;
  std::vector<int> parent_;
  std::unique_ptr<Multigrid3> coarse_;
  std::vector<double> rhs_, correction_;
};

}  // namespace veng
