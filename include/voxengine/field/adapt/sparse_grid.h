#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

#include "voxengine/core/block_layout.h"
#include "voxengine/core/grid_index.h"
#include "voxengine/field/base/metric.h"
#include "voxengine/tree/data/leaf_block.h"
#include "voxengine/tree/view/block_halo.h"

namespace veng {

// Unbounded block map with a constant exterior. Copies share immutable blocks.
template<class T = float, uint32_t Width = DefaultBlockSide>
class SparseGrid3 {
 public:
  using Value = T;
  using Coordinate = Coord3i;
  static constexpr unsigned Dim = 3;
  using Layout = BlockLayout3<Width>;
  static constexpr int Side = Layout::Side;
  using Block = LeafBlock<Side, T, Dim>;
  using Halo = std::array<T, Layout::HaloCells>;

  explicit SparseGrid3(T background = {}, double spacing = 1)
      : background_(Checked(background)), spacing_(spacing) {
    if (!(spacing > 0) || !std::isfinite(spacing))
      throw std::invalid_argument("expected positive finite spacing");
  }

  T OutsideValue() const noexcept { return background_; }
  double Spacing() const noexcept { return spacing_; }
  GridMetric<3> GetMetric() const { return GridMetric<3>({spacing_, spacing_, spacing_}); }
  std::size_t BlockCount() const noexcept { return blocks_.size(); }
  std::size_t ActiveCount() const noexcept { return active_; }

  static Coord3i Key(Coord3i p) { return BlockKey3(p, Side); }
  static Coord3i Origin(Coord3i key) { return BlockOrigin3(key, Side); }
  static uint32_t Offset(Coord3i p) { return BlockOffset3(p, Side); }
  const Block* FindBlock(const Coord3i& key) const {
    const auto it = blocks_.find(key);
    return it == blocks_.end() ? nullptr : &it->second->data;
  }
  T Sample(const Coord3i& p) const {
    const auto* block = FindBlock(Key(p));
    return block ? (*block)[Offset(p)] : background_;
  }
  void Set(Coord3i p, T value) {
    Checked(value);
    const auto key = Key(p);
    auto it = blocks_.find(key);
    if (it == blocks_.end()) {
      if (value == background_) return;
      auto tile = std::make_shared<Tile>();
      tile->data.Fill(background_);
      it = blocks_.emplace(key, std::move(tile)).first;
    }
    const auto offset = Offset(p);
    auto& tile = it->second;
    const T old = tile->data[offset];
    if (old == value) return;
    if (tile.use_count() != 1) tile = std::make_shared<Tile>(*tile);
    tile->data[offset] = value;
    if (old == background_) { ++tile->count; ++active_; }
    if (value == background_) {
      --active_;
      if (--tile->count == 0) blocks_.erase(it);
    }
  }
  void SetBlock(Coord3i key, const Block& data) {
    Origin(key);
    std::size_t count = 0;
    for (const T& x : data.Data()) count += !(Checked(x) == background_);
    auto it = blocks_.find(key);
    if (!count) {
      if (it != blocks_.end()) {
        active_ -= it->second->count;
        blocks_.erase(it);
      }
      return;
    }
    auto tile = std::make_shared<Tile>(data, count);
    const auto old = it == blocks_.end() ? 0 : it->second->count;
    blocks_.insert_or_assign(key, std::move(tile));
    active_ = active_ - old + count;
  }
  template<class Visit>
  void ForEachBlock(Visit visit) const {
    for (const auto& entry : blocks_)
      visit(entry.first, static_cast<const Block&>(entry.second->data));
  }
  template<class Visit>
  void ForEachActive(Visit visit) const {
    ForEachBlock([&](Coord3i key, const Block& data) {
      const auto p = Origin(key);
      for (int i = 0; i < Layout::Cells; ++i) {
        const auto v = data[static_cast<uint32_t>(i)];
        if (!(v == background_))
          visit(BlockPoint3(p, i, Side), v);
      }
    });
  }

  void ReadHalo(Coord3i key, Halo& halo) const {
    Origin(key);
    AssembleBlockHaloInto<Side, 3, 1>(halo, background_, [&](std::size_t slot) {
      Coord3i neighbor = key;
      if (!HaloNeighbor3(neighbor,slot)) return static_cast<const T*>(nullptr);
      const auto* b = FindBlock(neighbor);
      return b ? b->Data().data() : nullptr;
    });
  }

 private:
  static T Checked(T x) {
    if constexpr (std::is_floating_point_v<T>)
      if (!std::isfinite(x)) throw std::invalid_argument("nonfinite grid value");
    return x;
  }
  struct Tile {
    Tile() = default;
    Tile(const Block& block, std::size_t active) : data(block), count(active) {}
    Block data;
    std::size_t count = 0;
  };
  T background_;
  double spacing_;
  std::map<Coord3i, std::shared_ptr<Tile>> blocks_;
  std::size_t active_ = 0;
};

}  // namespace veng
