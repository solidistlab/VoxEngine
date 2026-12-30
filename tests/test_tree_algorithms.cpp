#include <voxengine/core/operation_cache.h>
#include <voxengine/tree/data/leaf_block.h>
#include <voxengine/tree/data/nary_tree.h>
#include <voxengine/tree/data/node_handle.h>
#include <voxengine/tree/data/tree_topology.h>
#include <voxengine/tree/ops/tree_query.h>
#include <voxengine/tree/ops/tree_transform.h>
#include <voxengine/tree/view/neighborhood.h>
#include <voxengine/tree/view/spatial_tree.h>
#include <voxengine/tree/view/tree_read_view.h>

#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
void Check(bool value, const char* message) {
  if (!value) throw std::runtime_error(message);
}
template <typename Function>
void Throws(Function function) {
  bool rejected = false;
  try { function(); } catch (const std::invalid_argument&) { rejected = true; }
  Check(rejected, "invalid input was accepted");
}
using Block = veng::LeafBlock<2, int, 3>;
using Tree = veng::NaryTree<Block>;
using Spatial = veng::SpatialTree<Block>;
using Handle = veng::NodeHandle;

template <typename T>
std::shared_ptr<T> Uniform(int value, uint32_t depth) {
  auto tree = std::make_shared<T>(veng::EmptyTreeTopologyTag{});
  typename T::Block block;
  block.Fill(value);
  auto root = tree->CreateLeaf(block);
  for (uint32_t level = 0; level < depth; ++level) {
    std::array<Handle, T::N> children;
    children.fill(root);
    root = tree->BuildInternal(children);
  }
  tree->topology()->SetRoot(root);
  return tree;
}

void CacheCapacity() {
  veng::OperationCache<int, std::string> cache(2);
  cache.Insert(1, "one"); cache.Insert(2, "two");
  cache.Insert(1, "changed");
  Check(cache.Size() == 2 && *cache.Find(1) == "changed", "cache replacement");
  cache.Insert(3, "three");
  Check(cache.Size() <= 2 && *cache.Find(3) == "three", "cache capacity");
  cache.Clear(); Check(cache.Size() == 0, "cache clear");
  veng::OperationCache<int, int> disabled(0);
  disabled.Insert(1, 2); Check(!disabled.Find(1), "disabled cache");
}

void SnapshotLifetime() {
  const auto make = [] {
    auto tree = Uniform<Tree>(3, 1);
    veng::TreeReadView<Tree> snapshot(*tree);
    const auto leaf = tree->LookupNode(tree->GetRoot())->GetChild(0);
    Block replacement; replacement.Fill(9);
    tree->SetLeafBlock(leaf, replacement);
    Check((*snapshot.GetLeafBlock(leaf))[0] == 3, "leaf snapshot changed");
    auto changed = *tree->LookupNode(tree->GetRoot());
    changed.SetChild(0, Handle::Invalid());
    tree->SetInternalNode(tree->GetRoot(), changed);
    Check(snapshot.LookupNode(snapshot.GetRoot())->GetChild(0) == leaf, "node snapshot changed");
    tree->topology()->Clear();
    return snapshot;
  };
  auto view = make();
  auto fork = view.ForkMutable();
  veng::TreeReadView<Tree> sibling(*fork);
  Check(view.SharesStorageWith(sibling), "snapshot arena sharing");
  Check(view.GetDepth() == 1 && view.LookupNode(view.GetRoot()), "snapshot lost storage lifetime");
}

void MapAndZip() {
  auto a = Uniform<Tree>(2, 3);
  unsigned calls = 0;
  auto same = veng::MapTree(*a, [&](Block block) { ++calls; return block; });
  Check(calls == 1 && same->GetRoot() == a->GetRoot(), "unchanged subtree reuse / memoization");
  auto b = Uniform<Tree>(7, 3);
  Check(a->GetRoot() == b->GetRoot() && !a->SharesStorageWith(*b), "test needs independent equal IDs");
  auto sum = veng::ZipTrees(*a, *b, [](Block left, const Block& right) {
    for (uint32_t cell = 0; cell < Block::TOTAL_CELLS; ++cell) left[cell] += right[cell];
    return left;
  });
  Spatial spatial(sum, Spatial::Domain{{0, 0, 0}, 4});
  const auto selected = veng::SelectVoxels(spatial, [](int value) { return value == 9; });
  Check(selected.count == 4096 && selected.min[0] == 0 && selected.max[2] == 15, "zip values");
  const auto original = veng::SelectVoxels(Spatial(a, spatial.GetDomain()), [](int value) { return value == 2; });
  Check(original.count == 4096, "zip mutated its input");
  auto noCache = veng::MapTree(*a, [](Block block) { block.Fill(9); return block; },
                              veng::KeepNodeMetadata{}, 0);
  Check(!veng::CompareTreeValues(spatial, Spatial(noCache, spatial.GetDomain())).any,
        "cache capacity changed result");
}

void ChangedAncestorsOnly() {
  auto tree = Uniform<Tree>(0, 1);
  auto node = *tree->LookupNode(tree->GetRoot());
  Block special; special.Fill(4);
  const auto selected = tree->CreateLeaf(special);
  node.SetChild(5, selected);
  tree->topology()->SetRoot(tree->BuildInternal(node));
  auto changed = veng::MapTree(*tree, [](Block block) {
    for (auto& value : block.Data()) if (value == 4) value = 8;
    return block;
  });
  const auto* after = changed->LookupNode(changed->GetRoot());
  for (uint32_t child = 0; child < Tree::N; ++child)
    Check((after->GetChild(child) == node.GetChild(child)) == (child != 5), "unaffected child was rebuilt");
  Check(changed->GetDepth() == 1, "transform root depth");
}

void SparsePolicyAndInvalidLevels() {
  auto empty = std::make_shared<Tree>(veng::EmptyTreeTopologyTag{});
  auto mapped = veng::MapTree(*empty, [](Block block) { return block; });
  Check(!mapped->GetRoot().IsValid(), "sparse root changed");
  auto leaf = Uniform<Tree>(1, 0);
  auto inner = Uniform<Tree>(1, 1);
  Throws([&] { veng::ZipTrees(*leaf, *inner, [](Block a, const Block&) { return a; }); });
  Throws([&] { veng::ZipTrees(*leaf, *empty, [](Block a, const Block&) { return a; }); });
}

void InteriorDiffAndIndependentIds() {
  auto a = Uniform<Tree>(0, 0);
  auto b = Uniform<Tree>(0, 0);
  const auto root = b->GetRoot();
  Block changed = *b->GetLeafBlock(root);
  changed.Get(1, 0, 1) = 8;
  b->SetLeafBlock(root, changed);
  const Spatial::Domain domain{{-3, 10, -2}, 1};
  auto diff = veng::CompareTreeValues(Spatial(a, domain), Spatial(b, domain));
  Check(diff.count == 1 && diff.any, "independent handle identity hid difference");
  Check(diff.min == Spatial::DomainMax{-2, 10, -1} && diff.first == diff.min,
        "difference coordinates");
  auto semantic = veng::CompareTreeValues(Spatial(a, domain), Spatial(b, domain),
                                         [](int left, int right) { return left % 8 == right % 8; });
  Check(!semantic.any, "semantic equality was ignored");
  auto shifted = domain; ++shifted.min[0];
  Throws([&] { veng::CompareTreeValues(Spatial(a, domain), Spatial(b, shifted)); });
}

void SparseComparison() {
  auto tree = Uniform<Tree>(4, 1);
  auto sparse = tree->ForkAppendOnly();
  auto node = *tree->LookupNode(tree->GetRoot());
  node.SetChild(3, Handle::Invalid());
  sparse->topology()->SetRoot(sparse->BuildInternal(node));
  const Spatial::Domain domain{{0, 0, 0}, 2};
  auto diff = veng::CompareTreeValues(Spatial(tree, domain), Spatial(sparse, domain));
  Check(diff.count == 8 && diff.min == Spatial::DomainMax{0, 2, 2} &&
        diff.max == Spatial::DomainMax{1, 3, 3}, "sparse difference bounds");
  auto ignored = veng::CompareTreeValues(Spatial(tree, domain), Spatial(sparse, domain),
                                        std::equal_to<int>{}, 4);
  Check(!ignored.any, "sparse fill policy");
}

void RepeatedDagOccurrences() {
  auto a = Uniform<Tree>(1, 3);
  auto b = Uniform<Tree>(2, 3);
  const Spatial::Domain domain{{-16, -16, -16}, 4};
  auto diff = veng::CompareTreeValues(Spatial(a, domain), Spatial(b, domain));
  Check(diff.count == 4096 && diff.max[0] == -1 && diff.min[0] == -16, "DAG occurrences undercounted");
  auto same = veng::CompareTreeValues(Spatial(a, domain), Spatial(a, domain));
  Check(!same.any && same.count == 0, "shared identity mismatch");
}

void GlobalGridAndOverflow() {
  auto a = Uniform<Tree>(1, 31);
  auto b = Uniform<Tree>(2, 31);
  const int32_t low = std::numeric_limits<int32_t>::min();
  const Spatial::Domain domain{{low, low, low}, 32};
  auto diff = veng::CompareTreeValues(Spatial(a, domain), Spatial(b, domain));
  Check(diff.countOverflow && diff.count == std::numeric_limits<uint64_t>::max(), "difference count overflow");
  Check(diff.min[0] == low && diff.max[2] == std::numeric_limits<int32_t>::max(), "global grid bounds");
  auto selected = veng::SelectVoxels(Spatial(a, domain), [](int value) { return value == 1; },
                                    [](const auto&) -> std::optional<bool> { return true; });
  Check(selected.countOverflow && selected.max == diff.max, "uniform selection overflow");
  veng::NeighborhoodSampler<Block, Tree::Node> sampler(Spatial(a, domain), -1);
  Check(sampler.Sample({2147483647LL, low, low}) == 1 &&
        sampler.Sample({2147483648LL, low, low}) == -1, "global boundary sampling");
}

void NeighborhoodAndSnapshot() {
  auto tree = Uniform<Tree>(1, 1);
  auto node = *tree->LookupNode(tree->GetRoot());
  Block special; special.Fill(7);
  node.SetChild(7, tree->CreateLeaf(special));
  tree->topology()->SetRoot(tree->BuildInternal(node));
  const Spatial::Domain domain{{-2, -2, -2}, 2};
  veng::NeighborhoodSampler<Block, Tree::Node> sampler(Spatial(tree, domain), -99);
  const auto values = sampler.Around({0, 0, 0});
  Check(values[0] == 1 && values[13] == 7 && values[26] == 7, "cross-block neighborhood");
  Check(sampler.Sample({2, 0, 0}) == -99 && sampler.Sample({-3, 0, 0}) == -99,
        "outside policy");
  Block replacement; replacement.Fill(9);
  tree->SetLeafBlock(node.GetChild(7), replacement);
  Check(sampler.Sample({0, 0, 0}) == 7, "sampler snapshot changed");
  auto sparse = *tree->LookupNode(tree->GetRoot());
  sparse.SetChild(0, Handle::Invalid());
  tree->topology()->SetRoot(tree->BuildInternal(sparse));
  veng::NeighborhoodSampler<Block, Tree::Node> missing(Spatial(tree, domain), -99);
  Check(missing.Sample({-2, -2, -2}) == -99, "missing child policy");
}

void DenseOracle2D() {
  using B = veng::LeafBlock<2, int, 2>;
  using T = veng::NaryTree<B>;
  using S = veng::SpatialTree<B>;
  auto a = Uniform<T>(0, 1);
  auto b = Uniform<T>(0, 1);
  typename T::Node node;
  std::array<int, 16> dense{};
  for (uint32_t child = 0; child < 4; ++child) {
    B block;
    for (uint32_t x = 0; x < 2; ++x) for (uint32_t y = 0; y < 2; ++y) {
      const auto gx = ((child >> 1) & 1) * 2 + x;
      const auto gy = (child & 1) * 2 + y;
      const int value = int((gx * 7 + gy * 3) % 5);
      block.Get(x, y) = value;
      dense[gx * 4 + gy] = value;
    }
    node.SetChild(child, b->CreateLeaf(block));
  }
  b->topology()->SetRoot(b->BuildInternal(node));
  const S::Domain domain{{-7, 21}, 2};
  const auto selected = veng::SelectVoxels(S(b, domain), [](int value) { return value != 0; });
  const auto diff = veng::CompareTreeValues(S(a, domain), S(b, domain));
  uint64_t count = 0;
  veng::NeighborhoodSampler<B, T::Node> sample(S(b, domain), -1);
  for (int x = 0; x < 4; ++x) for (int y = 0; y < 4; ++y) {
    count += dense[uint32_t(x * 4 + y)] != 0;
    Check(sample.Sample({x - 7, y + 21}) == dense[uint32_t(x * 4 + y)], "dense sampler oracle");
  }
  Check(selected.count == count && diff.count == count && selected.min == diff.min &&
        selected.max == diff.max, "dense selection/difference oracle");
  Check(sample.Around({-7, 21})[0] == -1, "2D neighborhood boundary");
}

void InvalidGridCoverage() {
  auto leaf = Uniform<Tree>(1, 0);
  Spatial wrong(leaf, Spatial::Domain{{0, 0, 0}, 2});
  Throws([&] { veng::SelectVoxels(wrong, [](int) { return true; }); });
  Throws([&] { veng::CompareTreeValues(wrong, Spatial(Uniform<Tree>(2, 0), wrong.GetDomain())); });
  veng::NeighborhoodSampler<Block, Tree::Node> sample(wrong, 0);
  Throws([&] { sample.Sample({0, 0, 0}); });
}
}  // namespace

int main() {
  unsigned failed = 0;
  const auto run = [&](const char* name, auto test) {
    try { test(); std::cout << "PASS " << name << '\n'; }
    catch (const std::exception& error) { ++failed; std::cerr << "FAIL " << name << ": " << error.what() << '\n'; }
  };
  run("cache capacity and disabled policy", CacheCapacity);
  run("snapshot COW and owner lifetime", SnapshotLifetime);
  run("map zip identity memoization", MapAndZip);
  run("changed ancestors only", ChangedAncestorsOnly);
  run("sparse policy and invalid levels", SparsePolicyAndInvalidLevels);
  run("interior diff and independent arena IDs", InteriorDiffAndIndependentIds);
  run("sparse comparison fill policy", SparseComparison);
  run("repeated DAG geometric occurrences", RepeatedDagOccurrences);
  run("global int32 grid and count overflow", GlobalGridAndOverflow);
  run("cross-block neighborhood and snapshot", NeighborhoodAndSnapshot);
  run("2D dense oracle", DenseOracle2D);
  run("invalid grid coverage", InvalidGridCoverage);
  return failed ? 1 : 0;
}
