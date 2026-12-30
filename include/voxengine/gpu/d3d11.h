#pragma once

#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <map>
#include <stdexcept>
#include <memory>
#include <string>
#include <vector>
#include "voxengine/field/adapt/sparse_grid.h"
#include "voxengine/levelset/motion.h"

namespace veng {

// One hardware compute context per instance. Link veng_d3d11 and serialize calls.
class D3D11NormalMotion {
 public:
  D3D11NormalMotion();
  ~D3D11NormalMotion();
  D3D11NormalMotion(const D3D11NormalMotion&) = delete;
  D3D11NormalMotion& operator=(const D3D11NormalMotion&) = delete;
  const std::string& DeviceName() const;
  // Upload once and keep all constant-speed substeps on the device.
  template <uint32_t Width>
  SparseGrid3<float, Width> EvolveResident(const SparseGrid3<float, Width>& input, double speed,
                                           double duration, std::size_t maxBlocks = 65535) {
    using Grid = SparseGrid3<float, Width>;
    const float band = input.OutsideValue();
    if (!std::isfinite(speed) || !std::isfinite(duration) || duration < 0 || !(band > 0))
      throw std::invalid_argument("invalid resident motion parameters");
    if (!input.ActiveCount() || speed == 0 || duration == 0) return input;
    const double n = (std::max)(1., std::ceil(std::abs(speed) * duration / input.Spacing() / 0.45));
    if (n > 100000) throw std::length_error("motion step limit exceeded");
    const auto steps = static_cast<unsigned>(n);
    const float courant = static_cast<float>(speed * (duration / n) / input.Spacing());
    // Include every tile reachable by a face stencil during this call.
    std::map<Coord3i, uint32_t> keys;
    constexpr int side = Grid::Side;
    constexpr uint32_t cells = Grid::Block::TOTAL_CELLS;
    const int pad = speed > 0 ? CeilDiv(int(steps), side) : 0;
    maxBlocks = (std::min)(maxBlocks, std::size_t(65535));
    if (input.BlockCount() > maxBlocks) throw std::length_error("resident tile limit exceeded");
    const auto reach = [](int i) { return i ? 1 + Grid::Side * (std::abs(i) - 1) : 0; };
    const auto padding = [](int remaining) { return CeilDiv(remaining, Grid::Side); };
    input.ForEachBlock([&](Coord3i key, const auto&) {
      for (int x = -pad; x <= pad; ++x) {
        const int left = (speed > 0 ? int(steps) : 0) - reach(x);
        const int ypad = padding(left);
        for (int y = -ypad; y <= ypad; ++y) {
          const int zpad = padding(left - reach(y));
          for (int z = -zpad; z <= zpad; ++z) {
            const Coord3i k{ShiftGridKey(key[0], x), ShiftGridKey(key[1], y),
                            ShiftGridKey(key[2], z)};
            Grid::Origin(k);
            keys.emplace(k, 0u);
            if (keys.size() > maxBlocks) throw std::length_error("resident tile limit exceeded");
          }
        }
      }
    });
    const auto count = static_cast<uint32_t>(keys.size());
    CheckSize(count, cells);
    std::vector<typename Grid::Block> data(count);
    static_assert(sizeof(typename Grid::Block) == cells * sizeof(float));
    uint32_t id = 0;
    for (auto& entry : keys) {
      entry.second = id * cells;
      if (const auto* b = input.FindBlock(entry.first))
        data[id] = *b;
      else
        data[id].Fill(band);
      ++id;
    }
    std::vector<uint32_t> links;
    links.reserve(6 * count);
    for (const auto& entry : keys)
      for (int d = 0; d < 3; ++d)
        for (int delta : {-1, 1}) {
          auto k = entry.first;
          k[d] = ShiftGridKey(k[d], delta);
          const auto found = keys.find(k);
          links.push_back(found == keys.end() ? 0xffffffffu : found->second);
        }
    RunResident(data.data(), links, count, Width, cells, steps, band, courant);
    Grid out(band, input.Spacing());
    for (const auto& entry : keys) out.SetBlock(entry.first, data[entry.second / cells]);
    return out;
  }
  template <uint32_t Width>
  void operator()(const std::vector<MotionTile<float, Width>>& input,
                  std::vector<typename MotionTile<float, Width>::Output>& output, float band) {
    using Tile = MotionTile<float, Width>;
    using Layout = typename Tile::Layout;
    static_assert(sizeof(Tile) == sizeof(float) * (Layout::Cells + Layout::HaloCells));
    static_assert(sizeof(typename Tile::Output) == sizeof(float) * Layout::Cells);
    if (input.size() > 4096 || !(band > 0 && std::isfinite(band)))
      throw std::invalid_argument("invalid D3D11 motion batch");
    CheckSize(input.size(), Layout::Cells);
    if (input.size() > UINT32_MAX / sizeof(Tile))
      throw std::length_error("D3D11 tile upload too large");
    output.resize(input.size());
    if (!input.empty())
      RunBatch(input.data(), output.data(), static_cast<uint32_t>(input.size()), Width, Layout::Cells,
               static_cast<uint32_t>(sizeof(Tile)), band);
  }

 private:
  static void CheckSize(std::size_t count, uint32_t cells);
  void RunBatch(const void* input, void* output, uint32_t n, uint32_t side, uint32_t cells,
                uint32_t tileBytes, float band);
  void RunResident(void* data, const std::vector<uint32_t>& links, uint32_t count, uint32_t side,
                   uint32_t cells, uint32_t steps, float band, float courant);
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace veng
