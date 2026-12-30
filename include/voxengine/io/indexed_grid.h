#pragma once

#include <cstddef>
#include <cstdint>
#include <istream>
#include <list>
#include <map>
#include <memory>
#include <stdexcept>
#include <utility>
#include <vector>

#include "voxengine/io/sparse_grid.h"

namespace veng {

// The stream must be seekable and outlive this reader. Cache by dictionary ID across shared leaves.
template <class Grid>
class IndexedGrid3 {
 public:
  using Value = typename Grid::Value;
  using Coordinate = Coord3i;
  static constexpr unsigned Dim = 3;
  explicit IndexedGrid3(std::istream& in, std::size_t capacity = 64, std::size_t maxBlocks = 1048576)
      : capacity_(capacity), field_(volume_detail::OpenSingleField<Grid>(in)) {
    if (!capacity) throw std::invalid_argument("empty block cache");
    // Count occurrences in topological order without expanding a shared DAG.
    const auto& dag = field_.Topology().dag;
    std::vector<std::size_t> counts(dag.NodeStorage().Capacity());
    const auto size = [&](NodeHandle h) -> std::size_t {
      if (!h.IsValid()) return 0;
      return h.IsLeaf() ? std::size_t(field_.BlockId(h.GetIndex()) != 0) : counts[h.GetIndex()];
    };
    for (uint32_t i = 0; i < counts.size(); ++i) {
      const auto node = dag.LookupNode(NodeHandle::Internal(i));
      for (unsigned slot = 0; slot < 8; ++slot) {
        const auto n = size(node->GetChild(slot));
        if (n > maxBlocks - counts[i]) throw std::length_error("grid expansion limit");
        counts[i] += n;
      }
    }
    count_ = size(dag.GetRoot());
    if (count_ > maxBlocks) throw std::length_error("grid expansion limit");
  }
  IndexedGrid3(const IndexedGrid3&) = delete;
  IndexedGrid3& operator=(const IndexedGrid3&) = delete;
  std::size_t BlockCount() const { return count_; }
  std::size_t CachedBlocks() const { return cache_.size(); }
  std::size_t Reads() const { return reads_; }
  Value OutsideValue() const { return field_.OutsideValue(); }
  double Spacing() const { return field_.Spacing(); }
  auto GetMetric() const { return field_.GetMetric(); }
  Value Sample(Coord3i p) const {
    const auto h = field_.Topology().Find(Grid::Key(p));
    if (!h.IsLeaf()) return OutsideValue();
    const auto id = field_.BlockId(h.GetIndex());
    if (!id) return OutsideValue();
    auto hit = cache_.find(id);
    if (hit == cache_.end()) {
      auto block = std::make_unique<typename Grid::Block>();
      field_.ReadBlock(id, *block);
      ++reads_;
      if (cache_.size() == capacity_) {
        cache_.erase(order_.back());
        order_.pop_back();
      }
      order_.push_front(id);
      try {
        hit = cache_.emplace(id, Entry{std::move(block), order_.begin()}).first;
      } catch (...) {
        order_.pop_front();
        throw;
      }
    } else
      order_.splice(order_.begin(), order_, hit->second.position);
    return (*hit->second.block)[Grid::Offset(p)];
  }

 private:
  struct Entry {
    std::unique_ptr<typename Grid::Block> block;
    std::list<uint32_t>::iterator position;
  };
  std::size_t capacity_, count_;
  VolumeField3<Value, Grid::Side> field_;
  mutable std::list<uint32_t> order_;
  mutable std::map<uint32_t, Entry> cache_;
  mutable std::size_t reads_ = 0;
};

}  // namespace veng
