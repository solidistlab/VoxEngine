#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <unordered_map>
#include "voxengine/tree/ops/payload_paths.h"
#include "voxengine/tree/ops/tree_patch.h"
#include "voxengine/tree/walk/sweep.h"

namespace veng {

struct SparseSweepStats {
  uint64_t recursiveNodesVisited = 0, inactiveSubtreesSkipped = 0;
  uint64_t activeLeafPlacements = 0, leafSweeps = 0, resultCacheHits = 0;
  uint64_t haloBlockLookups = 0, changedLeaves = 0, rebuiltInternalNodes = 0;
  uint64_t clonedSharedNodes = 0, wavefrontBarriers = 0, voxelUpdates = 0;
};

namespace sweep_detail {
using Position = std::array<uint32_t, 3>;
struct ArrayHash {
  template<class T, std::size_t N>
  std::size_t operator()(const std::array<T, N>& values) const noexcept {
    std::size_t seed = 0;
    for (auto value : values)
      seed ^= std::hash<T>{}(value) + 0x9e3779b9u + (seed << 6) + (seed >> 2);
    return seed;
  }
};

inline unsigned ChildAt(const Position& p, uint32_t bit) {
  return (((p[0] >> bit) & 1u) << 2) | (((p[1] >> bit) & 1u) << 1) | ((p[2] >> bit) & 1u);
}

struct LeafRef {
  NodeHandle leaf = NodeHandle::Invalid();
  bool updated = false;
};

struct LeafResult {
  LeafRef change{};
  double residual = 0;
  uint32_t updates = 0;
};
}  // namespace sweep_detail

// One periodic Gauss-Seidel sweep. Control selects active blocks. The leaf
// kernel must depend only on the 27 input blocks and the control block.
// Return a new tree if any placements changed, otherwise return nullptr.
template<class Tree, class Control, class Active, class Update>
std::shared_ptr<Tree> OrderedSparseSweep3(
    const Tree& source, const Control& control, uint32_t depth,
    const OctantOrder& order, Active active, Update update,
    double& maxResidual, SparseSweepStats& stats) {
  static_assert(Tree::N == 8 && Control::N == 8);
  if (depth >= 32) throw std::invalid_argument("block depth exceeds 31 bits");
  using namespace sweep_detail;
  using Block = typename Tree::Block;
  using Key = std::array<uint64_t, 28>;
  const auto mask = (uint32_t{1} << depth) - 1;
  Tree updated;
  std::unordered_map<Position, LeafRef, ArrayHash> changes;
  std::unordered_map<Key, LeafResult, ArrayHash> cache;
  std::unordered_map<uint64_t, bool> activity;
  maxResidual = 0;

  const auto hasActive = [&](auto& self, NodeHandle h, uint32_t levels) -> bool {
    if (!h.IsValid()) return false;
    const auto key = (uint64_t{levels} << 32) | h.GetRaw();
    auto it = activity.find(key);
    if (it != activity.end()) return it->second;
    bool found = false;
    if (!levels) {
      const auto* block = h.IsLeaf() ? control.GetLeafBlock(h) : nullptr;
      if (!block) throw std::runtime_error("invalid sweep control leaf");
      found = active(*block);
    } else {
      const auto* node = h.IsInternal() ? control.LookupNode(h) : nullptr;
      if (!node) throw std::runtime_error("invalid sweep control node");
      for (unsigned child = 0; child < 8; ++child)
        found |= self(self, node->GetChild(child), levels - 1);
    }
    activity.emplace(key, found);
    return found;
  };

  const auto lookup = [&](const Position& p) -> LeafRef {
    const auto found = changes.find(p);
    if (found != changes.end()) return found->second;
    auto h = source.GetRoot();
    for (auto level = depth; level && h.IsInternal(); --level) {
      const auto* node = source.LookupNode(h);
      if (!node) return {};
      h = node->GetChild(ChildAt(p, level - 1));
    }
    return h.IsLeaf() ? LeafRef{h, false} : LeafRef{};
  };
  const auto blockAt = [&](LeafRef ref) {
    return ref.updated ? updated.GetLeafBlock(ref.leaf) : source.GetLeafBlock(ref.leaf);
  };
  const auto apply = [&](const Position& p, NodeHandle data) {
    ++stats.activeLeafPlacements;
    std::array<const Block*, 27> blocks{};
    Key key{};
    for (uint32_t i = 0; i < 27; ++i) {
      Position neighbor{(p[0] + i / 9 - 1) & mask,
                        (p[1] + i / 3 % 3 - 1) & mask,
                        (p[2] + i % 3 - 1) & mask};
      const auto ref = lookup(neighbor);
      blocks[i] = blockAt(ref);
      key[i] = (uint64_t{ref.updated} << 32) | ref.leaf.GetRaw();
    }
    stats.haloBlockLookups += 27;
    const auto* controlBlock = control.GetLeafBlock(data);
    if (!blocks[13] || !controlBlock) throw std::runtime_error("missing sweep center");
    key[27] = data.GetRaw();
    auto entry = cache.try_emplace(key);
    auto& result = entry.first->second;
    if (!entry.second) {
      ++stats.resultCacheHits;
    } else {
      ++stats.leafSweeps;
      const auto next = update(blocks, *controlBlock, result.residual, result.updates);
      if (!next) throw std::runtime_error("missing sweep output");
      if (*next != *blocks[13]) {
        auto old = source.leafStorage().Find(*next);
        result.change = old ? LeafRef{NodeHandle::Leaf(*old), false}
                            : LeafRef{updated.CreateLeaf(*next), true};
        ++stats.changedLeaves;
      }
    }
    if (result.change.leaf.IsValid()) changes.insert_or_assign(p, result.change);
    maxResidual = std::fmax(maxResidual, result.residual);
    stats.voxelUpdates += result.updates;
  };

  const auto visit = [&](auto& self, NodeHandle field, NodeHandle data,
                         uint32_t levels, const Position& p) -> void {
    ++stats.recursiveNodesVisited;
    if (!hasActive(hasActive, data, levels)) {
      ++stats.inactiveSubtreesSkipped;
      return;
    }
    if (!levels) {
      if (!field.IsLeaf() || !data.IsLeaf()) throw std::runtime_error("invalid sweep leaf");
      apply(p, data);
      return;
    }
    const auto* a = field.IsInternal() ? source.LookupNode(field) : nullptr;
    const auto* b = data.IsInternal() ? control.LookupNode(data) : nullptr;
    if (!a || !b) throw std::runtime_error("mismatched sweep topology");
    ForEachOctantWave(order, [&](OctantWave wave) {
      for (unsigned i = 0; i < wave.size; ++i) {
        const unsigned c = wave.children[i];
        const Position q{p[0] * 2 + (c >> 2), p[1] * 2 + ((c >> 1) & 1), p[2] * 2 + (c & 1)};
        self(self, a->GetChild(c), b->GetChild(c), levels - 1, q);
      }
      ++stats.wavefrontBarriers;
    });
  };
  visit(visit, source.GetRoot(), control.GetRoot(), depth, Position{});
  if (changes.empty()) return {};

  struct Patch { const Block* block = nullptr; };
  PayloadPaths<8, Patch> paths;
  for (const auto& entry : changes) {
    auto* path = &paths;
    for (auto level = depth; level; --level)
      path = &path->EnsureChild(ChildAt(entry.first, level - 1));
    path->block = blockAt(entry.second);
  }
  auto output = std::make_shared<Tree>();
  auto clone = MakeTreeImporter(source, *output, CopyImportedLeaf{},
      [](const auto&, const auto& children, const auto&) { return typename Tree::Node(children); },
      RejectMissingTreePayload{}, IgnoreImportEvents{},
      [&](NodeHandle, NodeHandle) { ++stats.clonedSharedNodes; });
  const auto root = RewriteTreePaths(source, *output, source.GetRoot(), &paths, depth,
      [&](NodeHandle h, uint32_t) { return clone.Import(h); },
      [&](const auto&, NodeHandle, uint32_t, const auto& path) {
        return output->CreateLeaf(*path.block);
      },
      [](uint32_t level, uint32_t) { return level - 1; },
      [&](const auto&, NodeHandle, const auto& children, uint32_t, const auto&, auto& out) {
        ++stats.rebuiltInternalNodes;
        return out.BuildInternal(children);
      });
  output->topology()->SetRootDirect(root);
  return output;
}

}  // namespace veng
