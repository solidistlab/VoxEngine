#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

#include "voxengine/core/block_layout.h"

namespace veng {

template<class T, uint32_t Width = DefaultBlockSide>
struct MotionTile {
  using Layout = BlockLayout3<Width>;
  using Output = std::array<T, Layout::Cells>;
  std::array<T, Layout::HaloCells> halo;
  Output courant;
};

struct CpuNormalMotion {
  template<class T, uint32_t Width>
  void operator()(const std::vector<MotionTile<T, Width>>& tiles,
                  std::vector<typename MotionTile<T, Width>::Output>& output, T band) const {
    using Layout = BlockLayout3<Width>;
    output.resize(tiles.size());
    for (std::size_t b = 0; b < tiles.size(); ++b) {
      const auto& phi = tiles[b].halo;
      for (int i = 0; i < Layout::Cells; ++i) {
        const int c = Layout::HaloOffset(i);
        const T k = tiles[b].courant[i];
        const T sign = k >= 0 ? T(1) : T(-1);
        T squared = 0;
        for (int stride : {Layout::Slice, Layout::Pitch, 1}) {
          const T left = sign * (phi[c] - phi[c - stride]);
          const T right = sign * (phi[c] - phi[c + stride]);
          const T upwind = (std::max)(T(0), (std::max)(left, right));
          squared += upwind * upwind;
        }
        output[b][i] = std::clamp(phi[c] - k * std::sqrt(squared), -band, band);
      }
    }
  }
};

// First-order Godunov step. The speed callback receives a lattice index and time.
template<class Grid, class Speed, class Backend>
Grid AdvanceLevelSet(Grid field, Speed speed, double maxSpeed, double duration, Backend& backend,
                     std::size_t maxSteps = 100'000, std::size_t batchSize = 128) {
  using T = typename Grid::Value;
  static_assert(std::is_floating_point_v<T>);
  using Layout = BlockLayout3<Grid::Side>;
  using Tile = MotionTile<T, Grid::Side>;
  const T band = field.OutsideValue();
  if (!(maxSpeed >= 0 && duration >= 0 && band > 0) || !std::isfinite(duration) ||
      !std::isfinite(maxSpeed) || !batchSize || batchSize > 4096)
    throw std::invalid_argument("invalid motion bounds");
  if (duration == 0 || maxSpeed == 0 || !field.ActiveCount()) return field;
  const double distance = maxSpeed * duration / field.Spacing();
  const double steps = (std::max)(1.0, std::ceil(distance / 0.45));
  if (!std::isfinite(distance) || steps > double(maxSteps) || steps > 2147483647.0)
    throw std::length_error("motion step limit exceeded");
  const double dt = duration / steps;
  auto block = std::make_unique<typename Grid::Block>();
  std::vector<Tile> tiles;
  std::vector<typename Tile::Output> result;
  std::vector<Coord3i> keys;
  for (int step = 0; step < static_cast<int>(steps); ++step) {
    Grid next(band, field.Spacing());
    std::set<Coord3i> candidates;
    field.ForEachBlock([&](Coord3i key, const auto&) {
      candidates.insert(key);
      for (int a = 0; a < 3; ++a)
        for (int s : {-1, 1}) {
          auto k = key;
          k[a] = ShiftGridKey(k[a],s);
          candidates.insert(k);
        }
    });
    const auto flush = [&] {
      if (tiles.empty()) return;
      backend(tiles, result, band);
      if (result.size() != tiles.size()) throw std::runtime_error("motion tile count mismatch");
      for (std::size_t i = 0; i < result.size(); ++i) {
        block->Data() = result[i];
        next.SetBlock(keys[i], *block);
      }
      tiles.clear();
      keys.clear();
    };
    for (auto key : candidates) {
      const auto start = Grid::Origin(key);
      keys.push_back(key);
      auto& tile = tiles.emplace_back();
      field.ReadHalo(key, tile.halo);
      for (int i = 0; i < Layout::Cells; ++i) {
        const auto p = BlockPoint3(start, i, Grid::Side);
        const double value = speed(p, step * dt);
        if (!(std::abs(value) <= maxSpeed)) throw std::domain_error("speed exceeds bound");
        tile.courant[i] = static_cast<T>(value * dt / field.Spacing());
      }
      if (tiles.size() == batchSize) flush();
    }
    flush();
    field = std::move(next);
  }
  return field;
}

template<class Grid>
Grid EvolveSdf(const Grid& grid, double speed, double duration, std::size_t maxSteps = 100'000) {
  CpuNormalMotion cpu;
  return AdvanceLevelSet(grid, [speed](Coord3i, double) { return speed; },
                         std::abs(speed), duration, cpu, maxSteps);
}

}  // namespace veng
