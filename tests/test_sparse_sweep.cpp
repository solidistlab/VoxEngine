#include <voxengine/tree/data/nary_tree.h>
#include <voxengine/tree/ops/ordered_sweep.h>
#include <voxengine/tree/ops/paired_neighborhood.h>
#include <iostream>
#include <stdexcept>

namespace {
using Block = veng::LeafBlock<2, int, 3>;
using Tree = veng::NaryTree<Block>;
using Handle = veng::NodeHandle;

void Check(bool ok) {
  if (!ok) throw std::runtime_error("sparse sweep mismatch");
}

void Fill(Tree& tree, int base, bool uniform) {
  std::array<Handle, 8> children{};
  for (int i = 0; i < 8; ++i) {
    Block b;
    b.Fill(uniform ? base : base + i);
    children[i] = tree.CreateLeaf(b);
  }
  tree.topology()->SetRoot(tree.BuildInternal(children));
}

int At(const Tree& tree, int child) {
  const auto leaf = tree.LookupNode(tree.GetRoot())->GetChild(child);
  return tree.GetLeafBlock(leaf)->Data()[0];
}

void Sweep(unsigned corner) {
  Tree source, control;
  Fill(source, 1, false);
  Fill(control, 0, false);
  const auto order = veng::MakeOctantOrder(static_cast<uint8_t>(corner));
  veng::SparseSweepStats stats;
  double residual = -1;
  const auto next = veng::OrderedSparseSweep3(source, control, 1, order,
      [](const Block& b) { return b.Data()[0] != 0; },
      [](const auto& blocks, const Block&, double& change, uint32_t& count) {
        const int updated = blocks[12]->Data()[0] + 10;
        Check(blocks[12] == blocks[14]);
        change = std::abs(updated - blocks[13]->Data()[0]);
        count = 1;
        auto block = std::make_unique<Block>();
        block->Fill(updated);
        return block;
      }, residual, stats);
  std::array<int, 8> expected{1, 2, 3, 4, 5, 6, 7, 8};
  double maximum = 0;
  for (const auto i : order) {
    if (i == 0) continue;
    const int value = expected[i ^ 1] + 10;
    maximum = std::fmax(maximum, double(std::abs(value - expected[i])));
    expected[i] = value;
  }
  Check(next && residual == maximum && stats.wavefrontBarriers == 4);
  Check(stats.voxelUpdates == 7 && stats.inactiveSubtreesSkipped == 1);
  Check(stats.rebuiltInternalNodes == 1 && stats.clonedSharedNodes == 1);
  for (int i = 0; i < 8; ++i) {
    Check(At(*next, i) == expected[i]);
    Check(At(source, i) == i + 1);
  }
}

void Cache() {
  Tree source, control;
  Fill(source, 1, true);
  Fill(control, 1, true);
  veng::SparseSweepStats stats;
  double residual = -1;
  const auto same = veng::OrderedSparseSweep3(source, control, 1, veng::MakeOctantOrder(0),
      [](const Block&) { return true; },
      [](const auto& blocks, const Block&, double& r, uint32_t& count) {
        r = 0.25;
        count = 2;
        return std::make_unique<Block>(*blocks[13]);
      }, residual, stats);
  Check(!same && stats.resultCacheHits == 7 && stats.leafSweeps == 1);
  Check(residual == 0.25 && stats.voxelUpdates == 16 && stats.changedLeaves == 0);
}

void RootLeaf() {
  Tree source, control;
  Block b;
  b.Fill(2);
  source.topology()->SetRoot(source.CreateLeaf(b));
  b.Fill(3);
  control.topology()->SetRoot(control.CreateLeaf(b));
  const auto order = veng::MakeOctantOrder(0);
  const auto step = [](const auto& blocks, const Block& data, double& r, uint32_t& count) {
    for (const auto* block : blocks) Check(block == blocks[13]);
    r = 1;
    count = 1;
    return std::make_unique<Block>(data);
  };
  veng::SparseSweepStats stats;
  double residual = -1;
  const auto skipped = veng::OrderedSparseSweep3(source, control, 0, order,
      [](const Block&) { return false; }, step, residual, stats);
  Check(!skipped && stats.inactiveSubtreesSkipped == 1 && residual == 0);
  const auto next = veng::OrderedSparseSweep3(source, control, 0, order,
      [](const Block&) { return true; }, step, residual, stats);
  Check(next && *next->GetLeafBlock(next->GetRoot()) == b);
  Check(stats.changedLeaves == 1 && stats.rebuiltInternalNodes == 0 && residual == 1);
}

void Pair(std::size_t capacity) {
  Tree a, b, out;
  Fill(a, 2, true);
  Fill(b, 5, true);
  using State = veng::PairedNeighborhood<3>;
  State root{};
  root.first.handles.fill(a.GetRoot());
  root.second.handles.fill(b.GetRoot());
  root.remaining = 1;
  veng::PairedNeighborhoodStats stats;
  auto result = veng::TransformPairedNeighborhoods(root,
      [](const State&) -> std::optional<Handle> { return std::nullopt; },
      [](const State& s) -> std::optional<unsigned> {
        if (!s.remaining) Check(s.firstMultiplicity == 8 && s.secondMultiplicity == 8);
        return s.remaining;
      }, std::hash<unsigned>{},
      [&](const State& s) -> std::optional<Handle> {
        if (s.remaining) return std::nullopt;
        Block block;
        block.Fill(a.GetLeafBlock(s.first.handles[13])->Data()[0] +
                   b.GetLeafBlock(s.second.handles[13])->Data()[0]);
        return out.CreateLeaf(block);
      },
      [&](const auto& first, const auto& second, uint32_t c) {
        return std::pair{veng::DescendNodeNeighborhood<3>(a, first, c),
                         veng::DescendNodeNeighborhood<3>(b, second, c)};
      },
      [](Handle, Handle) { return std::pair{uint8_t{8}, uint8_t{8}}; },
      [&](const State&, const auto& children) { return out.BuildInternal(children); },
      stats, capacity);
  out.topology()->SetRoot(result);
  for (int i = 0; i < 8; ++i) Check(At(out, i) == 7);
  Check(stats.visits == 9 && stats.builds == 1);
  Check(stats.hits == (capacity ? 7u : 0u) && stats.inserts == (capacity ? 2u : 0u));
  Check(stats.clears == (capacity == 1 ? 1u : 0u));
  Check(veng::SaturatingMultiplicity(128, 2) == 255);
}
}

int main() {
  for (unsigned i = 0; i < 8; ++i) Sweep(i);
  Cache();
  RootLeaf();
  Pair(0);
  Pair(1);
  Pair(2);
  std::cout << "Sparse updates and paired descent passed\n";
}
