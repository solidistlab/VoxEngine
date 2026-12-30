#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <type_traits>

#include "voxengine/core/block_layout.h"
#include "voxengine/field/ops/sample.h"

namespace veng {

enum class SparseBoolean { Union, Intersection, Difference };
enum class GridFilter { Nearest, Linear };

namespace detail {
inline int32_t LatticeIndex(double x) {
  if (!(x >= (std::numeric_limits<int32_t>::min)() &&
        x <= (std::numeric_limits<int32_t>::max)()))
    throw std::out_of_range("coordinate outside signed grid");
  return static_cast<int32_t>(x);
}

template<class Visit>
void VisitBox3(Coord3i lo, Coord3i hi, std::size_t& budget, Visit visit) {
  std::size_t size = 1;
  for (int a = 0; a < 3; ++a) {
    if (hi[a] < lo[a]) return;
    const auto count = static_cast<uint64_t>(int64_t(hi[a]) - lo[a]) + 1;
    if (count > budget / size) throw std::length_error("grid work limit exceeded");
    size *= static_cast<std::size_t>(count);
  }
  budget -= size;
  for (int64_t x = lo[0]; x <= hi[0]; ++x)
    for (int64_t y = lo[1]; y <= hi[1]; ++y)
      for (int64_t z = lo[2]; z <= hi[2]; ++z)
        visit(Coord3i{int32_t(x), int32_t(y), int32_t(z)});
}
}  // namespace detail

// Physical coordinates, origin at grid index zero.
template<class Grid>
double SampleGrid3(const Grid& grid, Coord3d world, GridFilter filter = GridFilter::Linear) {
  for (auto& x : world) {
    x /= grid.Spacing();
    if (!std::isfinite(x)) throw std::invalid_argument("nonfinite sample position");
  }
  if (filter == GridFilter::Nearest) {
    Coord3i p{};
    for (int a = 0; a < 3; ++a) p[a] = detail::LatticeIndex(std::floor(world[a] + 0.5));
    return grid.Sample(p);
  }
  for (double x : world) detail::LatticeIndex(std::floor(x));
  const auto loc = LocateGridSample<3>(world, 0.0);
  std::array<double, 8> samples{};
  int index = 0;
  bool exterior = true;
  ForEachMultilinearCorner(loc, [&](const auto& p, double weight) {
    if (weight != 0) {
      samples[index] = grid.Sample({detail::LatticeIndex(double(p[0])),
          detail::LatticeIndex(double(p[1])), detail::LatticeIndex(double(p[2]))});
      exterior &= samples[index] == grid.OutsideValue();
    }
    ++index;
  });
  if (exterior) return grid.OutsideValue();
  return InterpolateTrilinear(samples, loc.fraction);
}

template<class Grid>
Grid ResampleGrid3(const Grid& grid, double spacing, GridFilter filter = GridFilter::Linear,
                   std::size_t maxSamples = 256u * 1024u * 1024u) {
  using T = typename Grid::Value;
  if (spacing == grid.Spacing()) return grid;
  if constexpr (std::is_integral_v<T>)
    if (filter != GridFilter::Nearest) throw std::invalid_argument("labels need nearest filtering");
  Grid result(grid.OutsideValue(), spacing);
  const double ratio = grid.Spacing() / spacing;
  if (!(ratio > 0 && std::isfinite(ratio))) throw std::overflow_error("invalid grid scale");
  std::set<Coord3i> keys;
  grid.ForEachBlock([&](Coord3i key, const auto&) {
    const auto start = Grid::Origin(key);
    Coord3i lo{}, hi{};
    for (int a = 0; a < 3; ++a) {
      lo[a] = detail::LatticeIndex(std::ceil((double(start[a]) - 1) * ratio));
      hi[a] = detail::LatticeIndex(std::floor((double(start[a]) + Grid::Side) * ratio));
      if (hi[a] < lo[a]) return;
    }
    auto limit = maxSamples / Grid::Block::TOTAL_CELLS;
    detail::VisitBox3(Grid::Key(lo), Grid::Key(hi), limit, [&](Coord3i k) {
      keys.insert(k);
      if (keys.size() > maxSamples / Grid::Block::TOTAL_CELLS)
        throw std::length_error("resampling limit exceeded");
    });
  });
  auto block=std::make_unique<typename Grid::Block>();
  for (const auto& key : keys) {
    const auto start = Grid::Origin(key);
    constexpr int side = Grid::Side;
    for (int i = 0; i < side * side * side; ++i) {
      const Coord3d world{(start[0] + i / (side * side)) * spacing,
                          (start[1] + i / side % side) * spacing, (start[2] + i % side) * spacing};
      (*block)[i] = static_cast<T>(SampleGrid3(grid, world, filter));
    }
    result.SetBlock(key, *block);
  }
  return result;
}

// Project the background as well as the stored samples.
template<class Output, class Input, class Project>
Output MapSparse(const Input& input, Project project) {
  Output result(project(input.OutsideValue()), input.Spacing());
  if constexpr (Input::Side == Output::Side) {
    auto mapped = std::make_unique<typename Output::Block>();
    input.ForEachBlock([&](Coord3i key, const auto& block) {
      std::transform(block.Data().begin(), block.Data().end(), mapped->Data().begin(), project);
      result.SetBlock(key, *mapped);
    });
  } else {
    input.ForEachBlock([&](Coord3i key, const auto& block) {
      const auto origin = Input::Origin(key);
      for (int i=0;i<BlockLayout3<Input::Side>::Cells;++i) {
        const auto v=project(block[static_cast<uint32_t>(i)]);
        if (!(v==result.OutsideValue())) result.Set(BlockPoint3(origin,i,Input::Side),v);
      }
    });
  }
  return result;
}

template<class Grid, class Combine>
Grid CombineSparse(const Grid& a, const Grid& b, Combine combine) {
  if (a.Spacing() != b.Spacing()) throw std::invalid_argument("different grid spacing");
  Grid result(combine(a.OutsideValue(), b.OutsideValue()), a.Spacing());
  auto out = std::make_unique<typename Grid::Block>();
  const auto merge = [&](Coord3i key, const auto* left, const auto* right) {
    for (uint32_t i = 0; i < Grid::Block::TOTAL_CELLS; ++i)
      (*out)[i] = combine(left ? (*left)[i] : a.OutsideValue(), right ? (*right)[i] : b.OutsideValue());
    result.SetBlock(key, *out);
  };
  a.ForEachBlock([&](Coord3i key, const auto& left) { merge(key, &left, b.FindBlock(key)); });
  b.ForEachBlock([&](Coord3i key, const auto& right) {
    const auto* left = a.FindBlock(key);
    if (!left) merge(key, left, &right);
  });
  return result;
}

// Nonzero labels are occupied. The output is a binary mask.
template<class Grid>
Grid BooleanMask(const Grid& a, const Grid& b, SparseBoolean op) {
  using T = typename Grid::Value;
  static_assert(std::is_integral_v<T>);
  return CombineSparse(a, b, [op](T x, T y) -> T {
    if (op == SparseBoolean::Union) return x || y;
    if (op == SparseBoolean::Intersection) return x && y;
    return x && !y;
  });
}

// Signed distance convention: negative inside.
template<class Grid>
Grid BooleanSdf(const Grid& a, const Grid& b, SparseBoolean op) {
  using T = typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  return CombineSparse(a, b, [op](T x, T y) {
    if (op == SparseBoolean::Union) return (std::min)(x, y);
    if (op == SparseBoolean::Intersection) return (std::max)(x, y);
    return (std::max)(x, -y);
  });
}

template<class Grid>
Grid SphereSdf(Coord3d center, double radius, double spacing, double band,
               std::size_t maxSamples = 256u * 1024u * 1024u) {
  using T = typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  if (!(radius > 0 && band > 0 && band <= (std::numeric_limits<T>::max)() &&
        std::isfinite(radius + band)))
    throw std::invalid_argument("invalid sphere or band");
  Grid grid(static_cast<T>(band), spacing);
  if (!(grid.OutsideValue() > 0)) throw std::invalid_argument("band too small");
  Coord3i lo{}, hi{};
  for (int a = 0; a < 3; ++a) {
    lo[a] = detail::LatticeIndex(std::ceil((center[a] - radius - band) / spacing));
    hi[a] = detail::LatticeIndex(std::floor((center[a] + radius + band) / spacing));
  }
  detail::VisitBox3(lo, hi, maxSamples, [&](Coord3i p) {
    const double d = std::hypot(p[0] * spacing - center[0], p[1] * spacing - center[1],
                                p[2] * spacing - center[2]) - radius;
    grid.Set(p, static_cast<T>(std::clamp(d, -band, band)));
  });
  return grid;
}

}  // namespace veng
