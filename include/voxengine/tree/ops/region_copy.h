#pragma once
#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <vector>
#include "voxengine/tree/walk/spatial_driver.h"
#include "voxengine/tree/ops/block_repack.h"
#include "voxengine/tree/data/node_handle.h"

namespace veng {
struct IgnoreRegionLeaf {
  template<class... T> void operator()(const T&...) const noexcept {}
};
struct RejectRegionPayload {
  std::runtime_error operator()(NodeHandle) const { return std::runtime_error("region copy: missing tree payload"); }
};
// Repeat early leaf payloads at every block-sized tile.
struct RepeatLeafPayload {
  template<class Block, size_t Dim>
  const typename Block::ValueType& operator()(const Block& block,
      const std::array<int64_t, Dim>& point, const std::array<int64_t, Dim>& origin,
      uint64_t) const {
    std::array<uint32_t, Dim> local{};
    for (size_t axis = 0; axis < Dim; ++axis)
      local[axis] = static_cast<uint32_t>(uint64_t(point[axis] - origin[axis]) % Block::BLOCK_SIZE);
    return detail::BlockCell(block, local, std::make_index_sequence<Dim>{});
  }
};

// Clip inclusive bounds to the half-open root domain. Copy every occurrence,
// skipping holes and writing the last axis fastest. Keep sources and policies
// stable. Synchronize externally. Failures can leave partial writes.
template<class Spatial, size_t Dim, class Sample, class Write,
         class Missing = RejectRegionPayload, class Observe = IgnoreRegionLeaf>
void CopyTreeRegion(const Spatial& source, const std::array<int64_t, Dim>& minimum,
                    const std::array<int64_t, Dim>& maximum, Sample sample,
                    Write write, Missing missing = {}, Observe observe = {}) {
  const auto storage = source.tree();
  static_assert(Dim == Spatial::Tree::Block::DIMENSION, "region dimension mismatch");
  for (size_t axis = 0; axis < Dim; ++axis)
    if (minimum[axis] > maximum[axis]) throw std::invalid_argument("invalid region copy bounds");
  std::array<int64_t, Dim> rootOrigin{};
  for (size_t axis = 0; axis < Dim; ++axis) rootOrigin[axis] = source.GetDomainMin()[axis];
  const auto walk = [&](auto&& self, NodeHandle handle, std::array<int64_t, Dim> origin, uint64_t span) -> void {
    if (!handle.IsValid()) return;
    std::array<int64_t, Dim> low{}, high{};
    for (size_t axis = 0; axis < Dim; ++axis) {
      low[axis] = (std::max)(origin[axis], minimum[axis]);
      high[axis] = (std::min)(origin[axis] + static_cast<int64_t>(span) - 1, maximum[axis]);
      if (low[axis] > high[axis]) return;
    }
    if (handle.IsLeaf()) {
      const auto* block = storage->GetLeafBlock(handle);
      if (!block) throw missing(handle);
      observe(handle, origin, span);
      auto point = low;
      const auto cells = [&](auto&& visit, size_t axis) -> void {
        if (axis == Dim) { write(point, sample(*block, point, origin, span)); return; }
        for (point[axis] = low[axis]; point[axis] <= high[axis]; ++point[axis]) visit(visit, axis + 1);
      };
      cells(cells, 0);
      return;
    }
    const auto* node = storage->LookupNode(handle);
    if (!node) throw missing(handle);
    if (span < 2) throw std::runtime_error("region copy: internal below unit span");
    const auto half = span >> 1;
    for (uint32_t child = 0; child < (uint32_t{1} << Dim); ++child) {
      auto childOrigin = origin;
      for (size_t axis = 0; axis < Dim; ++axis)
        if (child & (uint32_t{1} << (Dim - axis - 1))) childOrigin[axis] += static_cast<int64_t>(half);
      self(self, node->GetChild(child), childOrigin, half);
    }
  };
  walk(walk, storage->GetRoot(), rootOrigin, source.DomainSize());
}

enum class DenseAxisOrder { FirstFastest, LastFastest };

struct DenseIdentity {
  template <class T>
  const T& operator()(const T& value) const { return value; }
};

// Import a root-relative window. Intern equal blocks and branches in the
// supplied builders. Background subtrees are shared at each height.
template <class Block, class MakeLeaf, class MakeInternal>
auto CopyDenseToTree(
    uint32_t height, const std::array<uint64_t, Block::DIMENSION>& origin,
    const std::array<uint32_t, Block::DIMENSION>& extent,
    const std::vector<typename Block::ValueType>& input,
    const typename Block::ValueType& background, MakeLeaf makeLeaf,
    MakeInternal makeInternal, DenseAxisOrder order = DenseAxisOrder::FirstFastest) {
  constexpr auto dim = Block::DIMENSION;
  constexpr uint64_t side = Block::BLOCK_SIZE;
  using Key = std::array<uint64_t, dim>;
  if (height >= 64 || side > ((std::numeric_limits<uint64_t>::max)() >> height))
    throw std::overflow_error("dense import domain overflow");
  const auto span = side << height;
  const bool empty = std::find(extent.begin(), extent.end(), 0u) != extent.end();
  std::array<std::size_t, dim> stride{};
  std::size_t size = empty ? 0 : 1;
  for (std::size_t i = 0; i < dim; ++i) {
    const auto axis = order == DenseAxisOrder::FirstFastest ? i : dim - 1 - i;
    if (origin[axis] > span || extent[axis] > span - origin[axis])
      throw std::out_of_range("dense window outside tree");
    if (!empty && size > input.size() / extent[axis])
      throw std::length_error("dense input too small");
    stride[axis] = size;
    size *= extent[axis];
  }
  if (size != input.size()) throw std::length_error("dense input size mismatch");

  Block block;
  block.Fill(background);
  using Handle = decltype(makeLeaf(block));
  using Children = std::array<Handle, 1u << dim>;
  std::vector<Handle> uniform{makeLeaf(block)};
  for (uint32_t level = 0; level < height; ++level) {
    Children children;
    children.fill(uniform.back());
    uniform.push_back(makeInternal(children));
  }
  if (empty) return uniform.back();

  std::map<Key, Handle> current;
  Key tile{};
  const auto visit = [&](auto&& self, std::size_t axis) -> void {
    if (axis < dim) {
      const auto last = (origin[axis] + extent[axis] - 1) / side;
      for (tile[axis] = origin[axis] / side; tile[axis] <= last; ++tile[axis])
        self(self, axis + 1);
      return;
    }
    block.Fill(background);
    detail::ForEachBlockCoordinate<Block::DIMENSION>(Block::BLOCK_SIZE, [&](const auto& local) {
      std::size_t index = 0;
      for (std::size_t d = 0; d < dim; ++d) {
        const auto x = tile[d] * side + local[d];
        if (x < origin[d] || x - origin[d] >= extent[d]) return;
        index += static_cast<std::size_t>(x - origin[d]) * stride[d];
      }
      detail::BlockCell(block, local, std::make_index_sequence<Block::DIMENSION>{}) = input[index];
    });
    const auto leaf = makeLeaf(block);
    if (!(leaf == uniform.front())) current.emplace_hint(current.end(), tile, leaf);
  };
  visit(visit, 0);

  for (uint32_t level = 0; level < height && !current.empty(); ++level) {
    Children defaults;
    defaults.fill(uniform[level]);
    std::map<Key, Children> parents;
    for (const auto& entry : current) {
      Key parent{};
      std::size_t slot = 0;
      for (std::size_t d = 0; d < dim; ++d) {
        parent[d] = entry.first[d] / 2;
        slot = 2 * slot + static_cast<std::size_t>(entry.first[d] % 2);
      }
      parents.try_emplace(parent, defaults).first->second[slot] = entry.second;
    }
    current.clear();
    for (const auto& entry : parents) {
      const auto node = makeInternal(entry.second);
      if (!(node == uniform[level + 1]))
        current.emplace_hint(current.end(), entry.first, node);
    }
  }
  return current.empty() ? uniform.back() : current.begin()->second;
}

// Root-relative window. Keep holes unchanged and copy each early leaf once.
template <class Tree, class T, class Convert = DenseIdentity>
void CopyTreeToDense(const Tree& tree, int domainSize,
                     const std::array<int, Tree::Block::DIMENSION>& extent,
                     std::vector<T>& output, Convert convert = {},
                     DenseAxisOrder order = DenseAxisOrder::FirstFastest) {
  using Block = typename Tree::Block;
  constexpr auto dim = Block::DIMENSION;
  if (domainSize < 0) throw std::invalid_argument("negative tree span");
  for (int n : extent)
    if (n < 0) throw std::invalid_argument("negative dense extent");
  if (std::find(extent.begin(), extent.end(), 0) != extent.end()) return;
  std::array<std::size_t, dim> stride{};
  std::size_t size = 1;
  for (std::size_t i = 0; i < dim; ++i) {
    const auto axis = order == DenseAxisOrder::FirstFastest ? i : dim - 1 - i;
    const int n = extent[axis];
    if (size > output.size() / static_cast<std::size_t>(n))
      throw std::length_error("dense buffer too small");
    stride[axis] = size;
    size *= static_cast<std::size_t>(n);
  }
  VisitSpatialTreeOccurrences<dim>(
      tree.GetRoot(), std::array<int, dim>{}, domainSize,
      [&](NodeHandle h, const auto& region) {
        if (!h.IsValid() || !region.span) return false;
        for (std::size_t axis = 0; axis < dim; ++axis)
          if (region.minimum[axis] >= extent[axis]) return false;
        if (!h.IsLeaf()) return tree.LookupNode(h) != nullptr;
        const auto* block = tree.GetLeafBlock(h);
        if (!block) return false;
        const auto side = (std::min)(static_cast<uint32_t>(region.span),
                                     static_cast<uint32_t>(Block::BLOCK_SIZE));
        detail::ForEachBlockCoordinate<Block::DIMENSION>(side, [&](const auto& local) {
          std::size_t index = 0;
          for (std::size_t axis = 0; axis < dim; ++axis) {
            const int x = region.minimum[axis] + static_cast<int>(local[axis]);
            if (x >= extent[axis]) return;
            index += static_cast<std::size_t>(x) * stride[axis];
          }
          output[index] = convert(detail::BlockCell(
              *block, local, std::make_index_sequence<Block::DIMENSION>{}));
        });
        return false;
      },
      [&](NodeHandle h, uint32_t slot) { return tree.LookupNode(h)->GetChild(slot); });
}
}  // namespace veng
