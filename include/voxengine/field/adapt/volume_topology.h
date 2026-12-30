#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>

#include "voxengine/core/block_layout.h"
#include "voxengine/tree/data/tree_topology.h"

namespace veng {

using VolumeMetadata = std::map<std::string, std::string>;

// Maps local physical coordinates to world space, after grid spacing.
class Affine3 {
 public:
  using Matrix = std::array<double, 12>;
  Affine3() = default;
  explicit Affine3(const Matrix& m) : matrix_(m) {
    for (double x : m)
      if (!std::isfinite(x)) throw std::invalid_argument("nonfinite transform");
    // Pivoted inversion also handles small physical units.
    for (int i = 0; i < 3; ++i) {
      int p = i;
      for (int j = i + 1; j < 3; ++j)
        if (std::abs(matrix_[4 * j + i]) > std::abs(matrix_[4 * p + i])) p = j;
      if (matrix_[4 * p + i] == 0) throw std::invalid_argument("singular transform");
      for (int k = 0; k < 4; ++k) {
        std::swap(matrix_[4 * i + k], matrix_[4 * p + k]);
        std::swap(inverse_[4 * i + k], inverse_[4 * p + k]);
      }
      const double pivot = matrix_[4 * i + i];
      for (int k = 0; k < 4; ++k) {
        matrix_[4 * i + k] /= pivot;
        inverse_[4 * i + k] /= pivot;
      }
      for (int j = 0; j < 3; ++j)
        if (j != i) {
          const double factor = matrix_[4 * j + i];
          for (int k = 0; k < 4; ++k) {
            matrix_[4 * j + k] -= factor * matrix_[4 * i + k];
            inverse_[4 * j + k] -= factor * inverse_[4 * i + k];
          }
        }
    }
    for (int i = 0; i < 3; ++i) inverse_[4 * i + 3] = -matrix_[4 * i + 3];
    for (double x : inverse_)
      if (!std::isfinite(x)) throw std::invalid_argument("invalid inverse");
    matrix_ = m;
  }
  const Matrix& Data() const { return matrix_; }
  Coord3d Apply(Coord3d v) const { return Map(matrix_, v); }
  Coord3d Inverse(Coord3d v) const { return Map(inverse_, v); }
  Coord3d Normal(Coord3d v) const {
    Coord3d result{};
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) result[i] += inverse_[4 * j + i] * v[j];
    return result;
  }

 private:
  static Coord3d Map(const Matrix& m, Coord3d v) {
    Coord3d result{};
    for (int i = 0; i < 3; ++i)
      result[i] = m[4 * i] * v[0] + m[4 * i + 1] * v[1] + m[4 * i + 2] * v[2] + m[4 * i + 3];
    return result;
  }
  Matrix matrix_{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
  Matrix inverse_{1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0};
};

// Immutable snapshots use dense local handles, children before parents.
struct VolumeTopology3 {
  TreeTopology<8> dag{EmptyTreeTopologyTag{}};
  uint32_t blockSide = DefaultBlockSide;
  Coord3i blockOrigin{};
  double spacing = 1;
  Affine3 transform;
  VolumeMetadata metadata;

  Coord3d IndexToWorld(Coord3d p) const {
    for (auto& x : p) x *= spacing;
    return transform.Apply(p);
  }
  Coord3d WorldToIndex(Coord3d p) const {
    p = transform.Inverse(p);
    for (auto& x : p) x /= spacing;
    return p;
  }
  NodeHandle Find(Coord3i key) const {
    const auto depth = dag.GetDepth();
    std::array<uint32_t, 3> local{};
    for (int i = 0; i < 3; ++i) {
      const auto offset = int64_t(key[i]) - blockOrigin[i];
      if (offset < 0 || offset >= (int64_t{1} << depth)) return {};
      local[i] = static_cast<uint32_t>(offset);
    }
    auto h = dag.GetRoot();
    for (auto d = depth; d > 0 && h.IsInternal(); --d) {
      uint32_t slot = 0;
      for (auto x : local) slot = (slot << 1) | ((x >> (d - 1)) & 1);
      h = dag.LookupNode(h)->GetChild(slot);
    }
    return h;
  }
  template <class Visit>
  void ForEachLeaf(Visit visit, std::size_t limit) const {
    const auto walk = [&](auto&& self, NodeHandle h, Coord3i key) -> void {
      if (!h.IsValid()) return;
      if (h.IsLeaf()) {
        if (!limit) throw std::length_error("volume expansion limit");
        --limit;
        visit(key, h.GetIndex());
        return;
      }
      const int64_t step = int64_t{1} << (dag.GetNodeLevel(h) - 1);
      auto node = dag.LookupNode(h);
      for (unsigned i = 0; i < 8; ++i) {
        const auto ref = node->GetChild(i);
        if (!ref.IsValid()) continue;
        auto child = key;
        for (int a = 0; a < 3; ++a)
          if (i & (4u >> a)) child[a] = static_cast<int32_t>(child[a] + step);
        self(self, ref, child);
      }
    };
    walk(walk, dag.GetRoot(), blockOrigin);
  }
};

namespace volume_detail {
using Children = std::array<NodeHandle, 8>;

// Build from signed block coordinates, without allocating the bounding cube.
inline void BuildLevels(VolumeTopology3& topo, std::map<Coord3i, NodeHandle> leaves) {
  if (leaves.empty()) return;
  auto& base = topo.blockOrigin;
  base = leaves.begin()->first;
  for (const auto& item : leaves)
    for (int i = 0; i < 3; ++i) base[i] = (std::min)(base[i], item.first[i]);
  using Relative = std::array<uint32_t, 3>;
  std::map<Relative, NodeHandle> level;
  for (const auto& item : leaves) {
    Relative key{};
    for (int i = 0; i < 3; ++i) key[i] = uint32_t(int64_t(item.first[i]) - base[i]);
    level.emplace(key, item.second);
  }
  while (level.size() > 1) {
    std::map<Relative, Children> parents;
    for (const auto& item : level) {
      auto key = item.first;
      unsigned slot = 0;
      for (auto& x : key) {
        slot = (slot << 1) | (x & 1);
        x >>= 1;
      }
      parents[key][slot] = item.second;
    }
    level.clear();
    for (const auto& item : parents) level.emplace(item.first, topo.dag.BuildInternal(item.second));
  }
  topo.dag.SetRootDirect(level.begin()->second);
}

// Only full-resolution leaves are valid. Shared nodes are checked once.
inline void Validate(const VolumeTopology3& topo) {
  const auto& dag = topo.dag;
  BlockOrigin3(topo.blockOrigin, topo.blockSide);
  const auto maxDepth = BlockDepth3(topo.blockSide);
  if (!(topo.spacing > 0 && std::isfinite(topo.spacing)) || dag.GetDepth() > maxDepth)
    throw std::runtime_error("invalid volume domain");
  std::vector<std::array<int64_t, 3>> maxima(dag.NodeStorage().Capacity());
  std::vector<bool> referenced(maxima.size() + dag.GetLeafCount());
  const auto mark = [&](NodeHandle h) {
    referenced.at(h.IsLeaf() ? maxima.size() + h.GetIndex() : h.GetIndex()) = true;
  };
  for (uint32_t id = 0; id < maxima.size(); ++id) {
    const auto h = NodeHandle::Internal(id);
    const auto depth = dag.GetNodeLevel(h);
    if (!depth || depth > maxDepth) throw std::runtime_error("invalid node depth");
    const auto node = dag.LookupNode(h);
    bool any = false;
    for (unsigned slot = 0; slot < 8; ++slot) {
      auto child = node->GetChild(slot);
      if (!child.IsValid()) continue;
      if (dag.GetNodeLevel(child) + 1 != depth || (child.IsInternal() && child.GetIndex() >= id))
        throw std::runtime_error("inconsistent VSG1 tree levels");
      mark(child);
      any = true;
      for (int a = 0; a < 3; ++a) {
        const int64_t offset = (slot & (4u >> a)) ? (int64_t{1} << (depth - 1)) : 0;
        const int64_t upper = offset + (child.IsLeaf() ? 0 : maxima[child.GetIndex()][a]);
        maxima[id][a] = (std::max)(maxima[id][a], upper);
      }
    }
    if (!any) throw std::runtime_error("empty VSG1 node");
  }
  const auto root = dag.GetRoot();
  if (root.IsValid()) mark(root);
  if (std::find(referenced.begin(), referenced.end(), false) != referenced.end())
    throw std::runtime_error("unreachable VSG1 node");
  if (root.IsInternal()) {
    for (int a = 0; a < 3; ++a)
      if (topo.blockOrigin[a] + maxima[root.GetIndex()][a] > INT32_MAX / int64_t(topo.blockSide))
        throw std::overflow_error("volume exceeds signed lattice");
  }
}
}  // namespace volume_detail
}  // namespace veng
